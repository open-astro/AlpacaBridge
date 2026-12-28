#!/usr/bin/env python3
"""The ci-hold label (.github/scripts/ci-hold.sh and ci-resume.sh) against a fake gh.

Run from the repo root:

    python3 -I -m unittest discover -s scripts/tests -p test_ci_hold.py -v

The gh stub answers from a fixture and applies --jq with the real jq.
"""

from __future__ import annotations

import json
import os
import subprocess
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
SCRIPTS = REPO_ROOT / ".github" / "scripts"
WORKFLOWS = REPO_ROOT / ".github" / "workflows"
SHA = "a" * 40

# Answers each api path from $FAKE_GH/api.json and logs each re-run. A run in "going" finishes after one read.
GH_STUB = r"""#!/usr/bin/env python3
import json, os, subprocess, sys
d = os.environ["FAKE_GH"]
a = sys.argv[1:]
if a[:2] == ["run", "rerun"]:
    open(os.path.join(d, "reruns"), "a").write(" ".join(x for x in a[2:] if x not in ("--repo", "o/r")) + "\n")
    sys.exit(0)
path = os.path.join(d, "api.json")
api = json.load(open(path))
key = a[1].split("?")[0]
if key not in api:
    sys.exit("HTTP 404: " + key)
answer = api[key]
if isinstance(answer, dict) and answer.get("status") == "in_progress":
    api[key] = {"status": "completed", "conclusion": "failure"}
    json.dump(api, open(path, "w"))
sys.exit(subprocess.run(["jq", "-r", a[a.index("--jq") + 1]], input=json.dumps(answer), text=True).returncode)
"""


class CiHoldTest(unittest.TestCase):
    def script(self, name, api, *args, **env):
        with tempfile.TemporaryDirectory() as d:
            stub = Path(d) / "bin" / "gh"
            stub.parent.mkdir()
            stub.write_text(GH_STUB, encoding="utf-8")
            stub.chmod(0o755)
            (Path(d) / "api.json").write_text(json.dumps(api), encoding="utf-8")
            event = Path(d) / "event.json"
            event.write_text('{"pull_request": {"number": 7}}', encoding="utf-8")
            p = subprocess.run(["bash", str(SCRIPTS / name), *args], capture_output=True, text=True, timeout=10,
                               env={**os.environ, "FAKE_GH": d, "GITHUB_REPOSITORY": "o/r", "GITHUB_EVENT_PATH": str(event),
                                    "CI_RESUME_POLL_SECONDS": "0",
                                    "PATH": f"{stub.parent}{os.pathsep}{os.environ['PATH']}", **env})
            log = Path(d) / "reruns"
            return p.returncode, log.read_text(encoding="utf-8").splitlines() if log.exists() else [], p.stdout + p.stderr

    def hold(self, labels, base="main"):
        api = {} if labels is None else {"repos/o/r/issues/7/labels": [{"name": n} for n in labels]}
        return self.script("ci-hold.sh", api, GITHUB_BASE_REF=base)[0]

    def test_only_the_ci_hold_label_holds(self):
        self.assertEqual(self.hold(["bug", "ci-hold"]), 1)
        self.assertEqual(self.hold([]), 0)
        self.assertEqual(self.hold(["on hold", "ci-hold-later"]), 0)

    def test_a_failed_lookup_does_not_hold(self):
        self.assertEqual(self.hold(None), 0)

    def test_only_a_pull_request_into_main_is_held(self):
        self.assertEqual(self.hold(["ci-hold"], base="stable/8.0"), 0)
        self.assertEqual(self.hold(["ci-hold"], base=""), 0)

    def resume(self, runs, head=SHA):
        api = {"repos/o/r/pulls/7": {"head": {"sha": head}}}
        for i, w in enumerate(("ci", "codeql", "conformu-fake", "suite-install", "claude-review"), 1):
            found = [{"id": 99, "event": "workflow_dispatch"}] + ([{"id": i, "event": "pull_request"}] if w in runs else [])
            api[f"repos/o/r/actions/workflows/{w}.yml/runs"] = {"workflow_runs": found}
            if w in runs:
                status = "in_progress" if runs[w] is None else "completed"
                api[f"repos/o/r/actions/runs/{i}"] = {"status": status, "conclusion": runs[w]}
        return self.script("ci-resume.sh", api, "o/r", "7", SHA)

    def test_resume_reruns_the_failed_runs_and_the_review_last(self):
        code, reruns, out = self.resume({"claude-review": "failure", "ci": "failure", "codeql": "success", "conformu-fake": "failure"})
        self.assertEqual((code, reruns), (0, ["1 --failed", "3 --failed", "5 --failed"]), out)

    def test_resume_reruns_a_cancelled_run_whole(self):
        code, reruns, out = self.resume({"ci": "cancelled", "claude-review": "cancelled"})
        self.assertEqual((code, reruns), (0, ["1", "5"]), out)

    def test_resume_waits_for_a_run_that_is_still_going(self):
        code, reruns, out = self.resume({"ci": None})
        self.assertEqual((code, reruns), (0, ["1 --failed"]), out)

    def test_resume_leaves_an_old_head_alone(self):
        code, reruns, out = self.resume({"ci": "failure"}, head="b" * 40)
        self.assertEqual((code, reruns), (0, []), out)

    def test_a_failed_run_lookup_fails_the_resume(self):
        self.assertNotEqual(self.script("ci-resume.sh", {}, "o/r", "7", SHA)[0], 0)
        runs = {"workflow_runs": [{"id": 1, "event": "pull_request"}]}  # the run itself cannot be read
        api = {"repos/o/r/actions/workflows/ci.yml/runs": runs}
        self.assertNotEqual(self.script("ci-resume.sh", api, "o/r", "7", SHA, CI_RESUME_POLL_SECONDS="100")[0], 0)

    def test_each_held_workflow_runs_the_hold(self):
        for w in ("ci", "codeql", "conformu-fake", "suite-install", "claude-review"):
            self.assertIn(".github/scripts/ci-hold.sh", (WORKFLOWS / f"{w}.yml").read_text(encoding="utf-8"), w)


if __name__ == "__main__":
    unittest.main()
