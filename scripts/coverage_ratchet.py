#!/usr/bin/env python3
"""Coverage ratchet: report each file whose missed lines grew against the PR base (#2906).

Compares two gcovr JSON files, the ones the coverage job writes
(`coverage/combined-raw.json` in the `coverage` artifact) or that
scripts/coverage.sh writes locally. A file is reported when its missed line
count (lines gcov saw minus lines that ran) grew, or when it is new and below
100%. Missed lines rather than a percentage: deleting a covered line lowers
the percentage without losing any reach. Lines are matched by gcovr's md5 of
the source line (and its occurrence in the file), so a line that only moved
is the same line; the report lists the base-covered lines that no longer run
and the new lines that never ran.

In CI (`--find-base`) the base is the nearest first-parent ancestor of the
given commit, at most MAX_WALK commits back, with a successful push run of ci.yml
that still has its `coverage` artifact: many commits have none
(a newer push cancels the run, and a merge-queue group pushes once). The
script names the commit it used. Older stable branches publish per-file counts
without per-line hashes, so their existing files have counts-only findings.

--mode fail (CI's setting) exits 1 if a file loses coverage or a partial head
cannot be compared because the base is unavailable. --mode report writes findings as warnings and exits 0.

--branch-mode report|fail (#2958) adds the same comparison for branches, after the line one: a file is
reported when its missed non-exception branches grew (gcov `throw` branches never count). Branches are
matched by their line's hash and their index on that line. A new file is not reported, and a base without
per-branch data (none, or a stable counts-only summary) is a note in report mode and a failure in fail mode.
CI gives --pr-branches: the PR's report collected before the [stress] cases, whose branches depend on thread
timing (#3371). The branch comparison then reads only that file and the base artifact's file of the same name.

Usage:
    coverage_ratchet.py --pr PR.json --base BASE.json [--only REGEX] [--mode report|fail]
    coverage_ratchet.py --pr PR.json --find-base SHA --repo OWNER/NAME [--mode report|fail]
                         [--branch-mode report|fail [--pr-branches PR-BRANCHES.json]]
    coverage_ratchet.py --pr PR.json --require-full
    coverage_ratchet.py --self-test
"""
import argparse
import json
import os
import re
import subprocess
import sys
import tempfile

MAX_WALK = 20
WORKFLOW = "ci.yml"
ARTIFACT = "coverage"
ARTIFACT_FILE = "combined-raw.json"
BRANCHES_FILE = "combined-branches-raw.json"
MAX_LINES_LISTED = 15
WORDS = {
    "line": {"title": "Coverage ratchet", "unit": "lines", "lost": "no longer run: lines",
             "new": "new lines never run:", "lost_col": "Lines no longer run", "new_col": "New lines never run"},
    "branch": {"title": "Branch coverage ratchet", "unit": "branches", "lost": "branches no longer taken on lines",
               "new": "new branches never taken on lines", "lost_col": "Lines with branches no longer taken",
               "new_col": "Lines with new branches never taken"},
}


def file_lines(entry):
    """{line_number: (md5, count)} for one gcovr JSON file entry, code lines only."""
    lines = {}
    for line in entry.get("lines", []):
        if line.get("gcovr/noncode") or line.get("gcovr/excluded"):
            continue
        number = line["line_number"]
        md5, count = lines.get(number, (line.get("gcovr/md5", ""), 0))
        lines[number] = (md5, count + line["count"])
    return lines


def keyed(lines):
    """{(md5, occurrence): (line_number, count)}: a line keeps its key when it only moves."""
    seen = {}
    out = {}
    for number in sorted(lines):
        md5, count = lines[number]
        seen[md5] = seen.get(md5, 0) + 1
        out[(md5, seen[md5])] = (number, count)
    return out


def load(doc):
    """{path: {line_number: (md5, count)}} from a parsed gcovr JSON document."""
    if "files" not in doc:
        raise ValueError("not a gcovr JSON report (no 'files')")
    out = {}
    for entry in doc["files"]:
        merged = out.setdefault(entry["file"], {})
        for number, (md5, count) in file_lines(entry).items():
            old = merged.get(number, (md5, 0))
            merged[number] = (md5, old[1] + count)
    return out


def load_branches(doc):
    """{path: {(line_number, index): (md5#index, count)}}: non-exception branches only (#2958).

    The coverage job drops exception branches (gcovr --exclude-throw-branches), but older base reports still hold
    them; leaving them out here first gives both the same index for each remaining branch of a line.
    """
    if "files" not in doc:
        raise ValueError("not a gcovr JSON report (no 'files')")
    out = {}
    for entry in doc["files"]:
        merged = out.setdefault(entry["file"], {})
        for line in entry.get("lines", []):
            if line.get("gcovr/noncode") or line.get("gcovr/excluded"):
                continue
            taken = [b["count"] for b in line.get("branches", []) if not b.get("throw")]
            for index, count in enumerate(taken):
                key = (line["line_number"], index)
                md5, old = merged.get(key, ("%s#%d" % (line.get("gcovr/md5", ""), index), 0))
                merged[key] = (md5, old + count)
    return out


def missed(lines):
    return sum(1 for _, count in lines.values() if count == 0)


def compare(base, pr, only=None, base_counts=None):
    """Findings, one dict per file whose missed lines grew or which is new below 100%."""
    if base_counts is None:
        base_counts = {path: (len(lines) - missed(lines), len(lines)) for path, lines in base.items()}
    findings = []
    for path in sorted(pr):
        if only and not re.search(only, path):
            continue
        now = pr[path]
        total = len(now)
        now_missed = missed(now)
        if path not in base_counts:
            if now_missed:
                findings.append({"file": path, "new": True, "before": None,
                                 "after": (total - now_missed, total),
                                 "lost": [], "new_uncovered": sorted(n for n, (_, c) in now.items() if c == 0)})
            continue
        before = base_counts[path]
        was_missed = before[1] - before[0]
        if now_missed <= was_missed:
            continue
        lost = []
        new_uncovered = []
        if path in base:
            was_keyed = keyed(base[path])
            for key, (number, count) in keyed(now).items():
                if count:
                    continue
                if key not in was_keyed:
                    new_uncovered.append(number)
                elif was_keyed[key][1]:
                    lost.append(number)
        findings.append({"file": path, "new": False,
                         "before": before,
                         "after": (total - now_missed, total),
                         "lost": sorted(lost), "new_uncovered": sorted(new_uncovered)})
    return findings


def numbers(lines):
    shown = ", ".join(str(n) for n in lines[:MAX_LINES_LISTED])
    return shown + (", ..." if len(lines) > MAX_LINES_LISTED else "")


def describe(f, kind="line"):
    w = WORDS[kind]
    covered, total = f["after"]
    if f["new"]:
        text = "new file at %d/%d %s covered (%d missed)" % (covered, total, w["unit"], total - covered)
    else:
        b_covered, b_total = f["before"]
        text = "missed %s grew from %d to %d (%d/%d covered before, %d/%d now)" % (
            w["unit"], b_total - b_covered, total - covered, b_covered, b_total, covered, total)
    if f["lost"]:
        text += "; %s %s" % (w["lost"], numbers(f["lost"]))
    if f["new_uncovered"]:
        text += "; %s %s" % (w["new"], numbers(f["new_uncovered"]))
    return text


def summary(findings, base_label, mode, kind="line"):
    w = WORDS[kind]
    out = ["## %s (%s mode)\n" % (w["title"], mode), "Compared with %s.\n" % base_label]
    if kind == "branch":
        out.append("Exception branches (gcov `throw`) are not counted.\n")
    if not findings:
        out.append("No file lost %s coverage.\n" % kind)
        return "\n".join(out)
    out.append("| File | Before (covered/total) | Now | %s | %s |" % (w["lost_col"], w["new_col"]))
    out.append("|---|---:|---:|---|---|")
    for f in findings:
        before = "new" if f["new"] else "%d/%d" % f["before"]
        out.append("| `%s` | %s | %d/%d | %s | %s |" % (
            f["file"], before, f["after"][0], f["after"][1],
            numbers(f["lost"]) or "-", numbers(f["new_uncovered"]) or "-"))
    if mode == "report":
        out.append("\nReport mode records findings without failing the comparison.")
    return "\n".join(out) + "\n"


def annotation(f, level, kind="line"):
    lines = f["lost"] or f["new_uncovered"]
    location = "file=%s" % f["file"]
    if lines:
        location += ",line=%d" % lines[0]
    return "::%s %s,title=%s::%s %s" % (level, location, WORDS[kind]["title"], f["file"], describe(f, kind))


# --- base lookup -------------------------------------------------------------

def gh_json(args):
    out = subprocess.run(["gh", "api"] + args, capture_output=True, text=True, check=True).stdout
    return json.loads(out)


def first_parents(sha, count):
    out = subprocess.run(["git", "rev-list", "--first-parent", "--max-count=%d" % count, sha],
                         capture_output=True, text=True, check=True).stdout
    return out.split()


def coverage_run(repo, sha):
    """The id of a successful push run of ci.yml at sha with an unexpired coverage artifact, or None."""
    runs = gh_json(["repos/%s/actions/workflows/%s/runs?head_sha=%s&event=push&status=success"
                    % (repo, WORKFLOW, sha)])
    for run in runs.get("workflow_runs", []):
        arts = gh_json(["repos/%s/actions/runs/%d/artifacts?name=%s" % (repo, run["id"], ARTIFACT)])
        if any(not a.get("expired") for a in arts.get("artifacts", [])):
            return run["id"]
    return None


def pick_base(shas, lookup):
    """(sha, run id) of the first sha lookup() finds a run for, or None."""
    for sha in shas:
        run = lookup(sha)
        if run is not None:
            return sha, run
    return None


def read_base_artifact(directory):
    raw = os.path.join(directory, ARTIFACT_FILE)
    if os.path.isfile(raw):
        with open(raw) as fh:
            return json.load(fh)
    # stable/5.0 push runs predate combined-raw.json. Their gcovr summary preserves exact per-file counts.
    with open(os.path.join(directory, "combined.json")) as fh:
        summary_doc = json.load(fh)
    if "gcovr/summary_format_version" not in summary_doc:
        raise ValueError("combined.json is not a gcovr per-file summary")
    return summary_doc


def read_base_branches(directory):
    """The base report without the [stress] cases, or None: artifacts from before #3371 have no such file."""
    path = os.path.join(directory, BRANCHES_FILE)
    if not os.path.isfile(path):
        return None
    with open(path) as fh:
        return json.load(fh)


def fetch_base(repo, sha):
    """(label, base report, base branch report), or (reason, None, None) when no ancestor has an artifact."""
    shas = first_parents(sha, MAX_WALK + 1)
    found = pick_base(shas, lambda s: coverage_run(repo, s))
    if found is None:
        return ("no %s artifact on the %d first-parent commits from %s" % (ARTIFACT, len(shas), sha[:12]), None, None)
    base_sha, run = found
    with tempfile.TemporaryDirectory() as tmp:
        subprocess.run(["gh", "run", "download", str(run), "--repo", repo, "-n", ARTIFACT, "-D", tmp],
                       check=True, capture_output=True)
        doc, branches = read_base_artifact(tmp), read_base_branches(tmp)
    steps = shas.index(base_sha)
    label = "`%s` (push run %d%s)" % (
        base_sha[:12], run,
        "" if steps == 0 else ", %d first-parent commit%s before the base" % (steps, "" if steps == 1 else "s"))
    return label, doc, branches


# --- driver ------------------------------------------------------------------

def run(pr_doc, base_doc, base_label, mode, only=None, out=None, summary_path=None):
    """Print the report and return the exit status."""
    out = sys.stdout if out is None else out
    if base_doc is None:
        # Stable pushes do not retain combined reports and even main artifacts expire. A nonempty, fully
        # covered head has zero missed lines in every file, so a missed-line increase is impossible.
        measured = load(pr_doc)
        if any(measured.values()) and all(missed(lines) == 0 for lines in measured.values()):
            text = "Every measured head line is covered. No file can have gained a missed line. Base: %s" % base_label
            print(text, file=out)
            if summary_path:
                with open(summary_path, "a") as fh:
                    print(text, file=fh)
            return 0
        level = "error" if mode == "fail" else "warning"
        print("::%s title=Coverage ratchet::no base coverage to compare with: %s" % (level, base_label), file=out)
        return 1 if mode == "fail" else 0
    if "gcovr/summary_format_version" in base_doc:
        counts = {f["filename"]: (f["line_covered"], f["line_total"]) for f in base_doc["files"]}
        findings = compare({}, load(pr_doc), only, counts)
        base_label += " (per-file counts only)"
    else:
        findings = compare(load(base_doc), load(pr_doc), only)
    level = "error" if mode == "fail" else "warning"
    for f in findings:
        print(annotation(f, level), file=out)
    text = summary(findings, base_label, mode)
    print(text, file=out)
    if summary_path:
        with open(summary_path, "a") as fh:
            fh.write(text)
    return 1 if findings and mode == "fail" else 0


def run_branches(pr_doc, base_doc, base_label, mode, only=None, out=None, summary_path=None):
    """The branch ratchet (#2958): files whose missed non-exception branches grew. Returns the exit status.

    A new file is not reported: branch coverage has no fixed target, only per-file numbers that must not fall.
    """
    out = sys.stdout if out is None else out
    if base_doc is None or "gcovr/summary_format_version" in base_doc:
        text = "## %s (%s mode)\n\nNo per-branch base to compare with: %s\n" % (
            WORDS["branch"]["title"], mode, base_label)
        findings = None
    else:
        findings = [f for f in compare(load_branches(base_doc), load_branches(pr_doc), only) if not f["new"]]
        for f in findings:
            f["lost"] = sorted({number for number, _ in f["lost"]})
            f["new_uncovered"] = sorted({number for number, _ in f["new_uncovered"]})
            print(annotation(f, "error" if mode == "fail" else "warning", "branch"), file=out)
        text = summary(findings, base_label, mode, "branch")
    print(text, file=out)
    if summary_path:
        with open(summary_path, "a") as fh:
            fh.write(text)
    return 1 if mode == "fail" and (findings is None or findings) else 0


def require_full(doc, out=sys.stdout, summary_path=None):
    """Enforce the final per-file threshold using exact line counts."""
    files = load(doc)
    if not any(files.values()):
        print("::error title=Coverage threshold::coverage report contains no measured lines", file=out)
        return 1
    findings = []
    for path, lines in sorted(files.items()):
        uncovered = sorted(n for n, (_, count) in lines.items() if count == 0)
        if uncovered:
            detail = f"{path}: {len(lines) - len(uncovered)}/{len(lines)} lines covered, missed {numbers(uncovered)}"
            print(f"::error file={path},line={uncovered[0]},title=Coverage threshold::{detail}", file=out)
            findings.append(detail)
    text = "## Full line coverage\n\n" + ("\n".join("- " + row for row in findings)
                                          if findings else "Every measured file has 100% line coverage.") + "\n"
    print(text, file=out)
    if summary_path:
        with open(summary_path, "a") as fh:
            fh.write(text)
    return int(bool(findings))


def report(files):
    """A gcovr JSON document from {path: [(line, md5, count[, [(branch count, throw), ...]]), ...]}."""
    return {"files": [{"file": p, "lines": [
        {"line_number": n, "gcovr/md5": m, "count": c,
         "branches": [{"count": b, "throw": t} for b, t in (rest[0] if rest else [])]}
        for n, m, c, *rest in ls]} for p, ls in files.items()]}


def self_test():
    import io
    failures = []

    def check(name, cond):
        if not cond:
            failures.append(name)

    base = report({
        "a.cpp": [(1, "x", 3), (2, "y", 1), (3, "z", 0), (4, "w", 2)],
        "b.cpp": [(10, "p", 1), (11, "q", 1)],
        "gone.cpp": [(1, "g", 0)],
    })

    def findings(pr, only=None):
        return compare(load(base), load(pr), only)

    out = io.StringIO()
    check("full threshold reports an existing uncovered line", require_full(base, out) == 1
          and "a.cpp: 3/4 lines covered, missed 3" in out.getvalue())
    check("full threshold passes complete files", require_full(report({"a.cpp": [(1, "x", 1)]}), io.StringIO()) == 0)
    check("empty measurement fails full threshold", require_full(report({"a.cpp": []}), io.StringIO()) == 1)

    # A test case removed: line 2 of a.cpp no longer runs.
    dropped = report({"a.cpp": [(1, "x", 3), (2, "y", 0), (3, "z", 0), (4, "w", 2)],
                      "b.cpp": [(10, "p", 1), (11, "q", 1)]})
    f = findings(dropped)
    check("a removed covered line is reported", len(f) == 1 and f[0]["file"] == "a.cpp" and f[0]["lost"] == [2])
    check("its counts", f and f[0]["before"] == (3, 4) and f[0]["after"] == (2, 4))
    check("the message names the file and counts",
          f and "missed lines grew from 1 to 2 (3/4 covered before, 2/4 now)" in describe(f[0])
          and "lines 2" in describe(f[0]))
    out = io.StringIO()
    check("report mode exits 0 on a drop", run(dropped, base, "base", "report", out=out) == 0)
    check("report mode writes a warning annotation", "::warning file=a.cpp,line=2" in out.getvalue())
    out = io.StringIO()
    check("fail mode exits 1 on a drop", run(dropped, base, "base", "fail", out=out) == 1)
    check("fail mode writes an error annotation", "::error file=a.cpp,line=2" in out.getvalue())

    # Raise only: line 3 now runs.
    raised = report({"a.cpp": [(1, "x", 3), (2, "y", 1), (3, "z", 5), (4, "w", 2)],
                     "b.cpp": [(10, "p", 1), (11, "q", 1)]})
    check("a raise-only change has no finding", findings(raised) == [])
    check("a raise-only change passes in fail mode", run(raised, base, "base", "fail", out=io.StringIO()) == 0)

    # Unchanged, and a file deleted in the PR.
    same = report({"a.cpp": [(1, "x", 1), (2, "y", 1), (3, "z", 0), (4, "w", 1)],
                   "b.cpp": [(10, "p", 9), (11, "q", 9)]})
    check("unchanged coverage and a deleted file have no finding", findings(same) == [])

    # Lines moved down by an added covered line: same reach, no finding.
    moved = report({"a.cpp": [(1, "x", 3), (2, "new", 1), (3, "y", 1), (4, "z", 0), (5, "w", 2)],
                    "b.cpp": [(10, "p", 1), (11, "q", 1)]})
    check("a moved line keeps its coverage", findings(moved) == [])
    moved_lost = report({"a.cpp": [(1, "x", 3), (2, "new", 1), (3, "y", 0), (4, "z", 0), (5, "w", 2)],
                         "b.cpp": [(10, "p", 1), (11, "q", 1)]})
    f = findings(moved_lost)
    check("a moved line that stops running is named by its new number", f and f[0]["lost"] == [3])

    # A covered line deleted: the percentage falls, missed lines do not grow.
    deleted = report({"a.cpp": [(1, "x", 3), (3, "z", 0), (4, "w", 2)], "b.cpp": [(10, "p", 1), (11, "q", 1)]})
    check("deleting a covered line is not a drop", findings(deleted) == [])

    # A new uncovered line in an existing file.
    added = report({"a.cpp": [(1, "x", 3), (2, "y", 1), (3, "z", 0), (4, "w", 2), (5, "v", 0)],
                    "b.cpp": [(10, "p", 1), (11, "q", 1)]})
    f = findings(added)
    check("a new line that never runs is reported", f and f[0]["new_uncovered"] == [5] and f[0]["lost"] == [])

    # Duplicate source text: the occurrence keeps the two lines apart.
    dup_base = report({"d.cpp": [(1, "r", 1), (2, "r", 0)]})
    dup_pr = report({"d.cpp": [(1, "r", 0), (2, "r", 0)]})
    f = compare(load(dup_base), load(dup_pr))
    check("the first of two identical lines is the one lost", f and f[0]["lost"] == [1])

    # New files.
    new_full = report({"a.cpp": [(1, "x", 3), (2, "y", 1), (3, "z", 0), (4, "w", 2)],
                       "b.cpp": [(10, "p", 1), (11, "q", 1)], "c.cpp": [(1, "c", 1)]})
    check("a new file at 100% passes", findings(new_full) == [])
    new_part = report({"a.cpp": [(1, "x", 3), (2, "y", 1), (3, "z", 0), (4, "w", 2)],
                       "b.cpp": [(10, "p", 1), (11, "q", 1)], "c.cpp": [(1, "c", 1), (2, "e", 0)]})
    f = findings(new_part)
    check("a new file below 100% is reported", f and f[0]["file"] == "c.cpp" and f[0]["new"]
          and f[0]["after"] == (1, 2) and f[0]["new_uncovered"] == [2])
    check("--only skips files it does not match", findings(new_part, only=r"^a\.cpp$") == [])

    # Non-code and excluded lines do not count; split entries for one file add up.
    noise = {"files": [
        {"file": "a.cpp", "lines": [{"line_number": 1, "gcovr/md5": "x", "count": 3},
                                    {"line_number": 2, "gcovr/md5": "y", "count": 0, "gcovr/noncode": True},
                                    {"line_number": 3, "gcovr/md5": "z", "count": 0, "gcovr/excluded": True}]},
        {"file": "a.cpp", "lines": [{"line_number": 1, "gcovr/md5": "x", "count": 2}]}]}
    loaded = load(noise)
    check("non-code and excluded lines are dropped", loaded["a.cpp"] == {1: ("x", 5)})

    # Older stable pushes only contain a gcovr per-file summary. Preserve the same threshold and flag new files.
    legacy = {"gcovr/summary_format_version": "0.6", "files": [
        {"filename": path, "line_covered": len(lines) - missed(lines), "line_total": len(lines)}
        for path, lines in load(base).items()]}
    out = io.StringIO()
    check("an old stable summary catches a dropped line by its exact counts",
          run(dropped, legacy, "stable", "fail", out=out) == 1
          and "missed lines grew from 1 to 2 (3/4 covered before, 2/4 now)" in out.getvalue()
          and "::error file=a.cpp,title=Coverage ratchet" in out.getvalue()
          and "no longer run: lines" not in out.getvalue())
    check("a raise against an old stable summary passes", run(raised, legacy, "stable", "fail", out=io.StringIO()) == 0)
    out = io.StringIO()
    check("a new uncovered file is located even against an old stable summary",
          run(new_part, legacy, "stable", "fail", out=out) == 1 and "::error file=c.cpp,line=2" in out.getvalue())
    with tempfile.TemporaryDirectory() as directory:
        with open(os.path.join(directory, "combined.json"), "w") as fh:
            json.dump(legacy, fh)
        check("stable/5.0 aggregate artifact is read", read_base_artifact(directory) == legacy)
        with open(os.path.join(directory, ARTIFACT_FILE), "w") as fh:
            json.dump(base, fh)
        check("an available per-line artifact takes precedence", read_base_artifact(directory) == base)
        check("an artifact without a branch report has no branch base", read_base_branches(directory) is None)
        with open(os.path.join(directory, BRANCHES_FILE), "w") as fh:
            json.dump(dropped, fh)
        check("the branch report is read from its own file", read_base_branches(directory) == dropped)

    # The workflow asks for a successful push at the base SHA. A main-only query would exclude stable pushes.
    from unittest import mock
    from urllib.parse import parse_qs, urlsplit
    with mock.patch(__name__ + ".gh_json", side_effect=[
        {"workflow_runs": [{"id": 4}, {"id": 7}]},
        {"artifacts": [{"expired": True}]},
        {"artifacts": [{"expired": False}]},
    ]) as api:
        check("the first unexpired push artifact wins", coverage_run("owner/repo", "abc") == 7)
        query = parse_qs(urlsplit(api.call_args_list[0].args[0][0]).query)
        check("lookup accepts stable pushes but excludes pull request and incomplete runs",
              query == {"head_sha": ["abc"], "event": ["push"], "status": ["success"]})

    # Base lookup: the first commit with a run wins, and none found is reported.
    check("the walk skips a commit with no run", pick_base(["s0", "s1", "s2"], {"s1": 7, "s2": 9}.get) == ("s1", 7))
    check("the walk returns None when no commit has a run", pick_base(["s0"], {}.get) is None)
    out = io.StringIO()
    check("no base is a warning in report mode", run(dropped, None, "none", "report", out=out) == 0
          and "::warning" in out.getvalue())
    check("no base fails in fail mode", run(dropped, None, "none", "fail", out=io.StringIO()) == 1)

    all_covered = report({"a.cpp": [(1, "a", 1), (2, "b", 3)]})
    check("zero misses in every measured file proves no drop despite an expired base",
          run(all_covered, None, "expired", "fail", out=io.StringIO()) == 0)
    check("an empty report cannot pass an unavailable base",
          run(report({}), None, "expired", "fail", out=io.StringIO()) == 1)
    check("a filter cannot hide an incomplete head from the no-base proof",
          run(dropped, None, "expired", "fail", only="b.cpp", out=io.StringIO()) == 1)

    # Branches (#2958): missed non-exception branches per file, matched like lines; exception branches are left out.
    br_base = report({"e.cpp": [(1, "if", 4, [(3, False), (0, True), (1, False)]),
                                (2, "x", 4, [(0, False), (4, False)])]})

    def branch_findings(pr, base_doc=br_base):
        out = io.StringIO()
        return run_branches(pr, base_doc, "base", "report", out=out), out.getvalue()

    lost = report({"e.cpp": [(1, "if", 4, [(3, False), (0, True), (0, False)]), (2, "x", 4, [(0, False), (4, False)])]})
    status, text = branch_findings(lost)
    check("a branch no longer taken is reported with its line", status == 0
          and "::warning file=e.cpp,line=1,title=Branch coverage ratchet::" in text
          and "missed branches grew from 1 to 2 (3/4 covered before, 2/4 now)" in text
          and "branches no longer taken on lines 1" in text)
    check("fail mode exits 1 on a lost branch",
          run_branches(lost, br_base, "base", "fail", out=io.StringIO()) == 1)
    status, text = branch_findings(br_base, report({"e.cpp": [
        (1, "if", 4, [(3, False), (5, True), (1, False)]), (2, "x", 4, [(0, False), (4, False)])]}))
    check("an exception branch no longer taken does not count", "No file lost branch coverage." in text)
    no_throw = report({"e.cpp": [(1, "if", 4, [(3, False), (1, False)]), (2, "x", 4, [(0, False), (4, False)])]})
    status, text = branch_findings(no_throw)
    check("a head without exception branches matches a base with them", "No file lost branch coverage." in text)
    moved_br = report({"e.cpp": [(1, "new", 1), (2, "if", 4, [(3, False), (1, False)]),
                                 (3, "x", 4, [(0, False), (4, False)])]})
    check("a moved line keeps its branches", "No file lost branch coverage." in branch_findings(moved_br)[1])
    moved_lost_br = report({"e.cpp": [(1, "new", 1), (2, "if", 4, [(3, False), (0, False)]),
                                      (3, "x", 4, [(0, False), (4, False)])]})
    check("a moved line's branch no longer taken is named by its new number",
          "branches no longer taken on lines 2" in branch_findings(moved_lost_br)[1])
    added_br = report({"e.cpp": [(1, "new", 1, [(0, False), (0, False)]), (2, "if", 4, [(3, False), (1, False)]),
                                 (3, "x", 4, [(0, False), (4, False)])]})
    text = branch_findings(added_br)[1]
    check("an added line's branches are new, not lost",
          "new branches never taken on lines 1" in text and "no longer taken on" not in text)
    new_br = report({"e.cpp": [(1, "if", 4, [(3, False), (1, False)]), (2, "x", 4, [(0, False), (4, False)])],
                     "f.cpp": [(1, "f", 1, [(1, False), (0, False)])]})
    check("a new file below 100% branches is not reported (no fixed target)",
          "No file lost branch coverage." in branch_findings(new_br)[1])
    excluded_br = {"files": [{"file": "e.cpp", "lines": [
        {"line_number": 1, "gcovr/md5": "if", "count": 4, "gcovr/excluded": True,
         "branches": [{"count": 0, "throw": False}]}]}]}
    check("branches on excluded lines do not count", load_branches(excluded_br) == {"e.cpp": {}})
    status, text = branch_findings(lost, None)
    check("no base is a note in report mode", status == 0 and "No per-branch base" in text)
    check("an old stable summary has no per-branch base",
          run_branches(lost, legacy, "stable", "fail", out=io.StringIO()) == 1)
    import contextlib
    with tempfile.TemporaryDirectory() as directory:
        paths = {}
        for name, doc in (("base", br_base), ("pr", lost)):
            paths[name] = os.path.join(directory, name + ".json")
            with open(paths[name], "w") as fh:
                json.dump(doc, fh)
        out = io.StringIO()
        with mock.patch.dict(os.environ, {"GITHUB_STEP_SUMMARY": ""}), contextlib.redirect_stdout(out):
            status = main(["--pr", paths["pr"], "--base", paths["base"], "--branch-mode", "report"])
        check("--branch-mode runs the branch ratchet after the line ratchet", status == 0
              and "No file lost line coverage." in out.getvalue()
              and "## Branch coverage ratchet (report mode)" in out.getvalue())

        def with_branches(base_branches):
            """CI's call: the line reports lost a branch, the PR's branch report did not."""
            out = io.StringIO()
            with mock.patch.dict(os.environ, {"GITHUB_STEP_SUMMARY": ""}), contextlib.redirect_stdout(out), \
                    mock.patch(__name__ + ".fetch_base", return_value=("base", br_base, base_branches)):
                status = main(["--pr", paths["pr"], "--pr-branches", paths["base"], "--find-base", "HEAD",
                               "--repo", "owner/repo", "--branch-mode", "fail"])
            return status, out.getvalue()

        status, text = with_branches(br_base)
        check("--pr-branches replaces the line report in the branch ratchet",
              status == 0 and "No file lost branch coverage." in text)
        status, text = with_branches(None)
        check("a base without a branch report is not replaced by its line report",
              status == 1 and "No per-branch base" in text)

    try:
        load({"nope": []})
        check("a document without files is refused", False)
    except ValueError:
        pass

    print("coverage_ratchet self-test %s (%d failures)" % ("FAILED" if failures else "OK", len(failures)))
    for name in failures:
        print("  FAIL: " + name)
    return 1 if failures else 0


def main(argv):
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--require-full", action="store_true", help="require every measured line to run, without a base")
    p.add_argument("--self-test", action="store_true")
    p.add_argument("--pr", help="the PR's gcovr JSON (coverage/combined-raw.json)")
    p.add_argument("--base", help="the base's gcovr JSON")
    p.add_argument("--find-base", metavar="SHA", help="walk first parents from SHA to a push run's artifact")
    p.add_argument("--repo", default=os.environ.get("GITHUB_REPOSITORY"), help="OWNER/NAME for --find-base")
    p.add_argument("--only", metavar="REGEX", help="compare only files whose path matches")
    p.add_argument("--mode", choices=("report", "fail"), default="fail")
    p.add_argument("--branch-mode", choices=("report", "fail"),
                   help="also compare missed non-exception branches per file, in this mode")
    p.add_argument("--pr-branches", metavar="FILE",
                   help="the PR's report without the [stress] cases, for --branch-mode with --find-base")
    args = p.parse_args(argv)
    if args.self_test:
        return self_test()
    if not args.pr or sum(map(bool, (args.base, args.find_base, args.require_full))) != 1:
        p.error("give --pr and exactly one of --base, --find-base or --require-full")
    if args.require_full and (args.only or args.mode == "report"):
        p.error("--require-full always enforces the threshold across all files")
    if args.pr_branches and not (args.branch_mode and args.find_base):
        p.error("--pr-branches needs --branch-mode and --find-base")
    with open(args.pr) as fh:
        pr_doc = json.load(fh)
    if args.require_full:
        return require_full(pr_doc, summary_path=os.environ.get("GITHUB_STEP_SUMMARY"))
    if args.base:
        with open(args.base) as fh:
            base_doc = json.load(fh)
        label, base_branches = "`%s`" % args.base, None
    else:
        if not args.repo:
            p.error("--find-base needs --repo or GITHUB_REPOSITORY")
        try:
            label, base_doc, base_branches = fetch_base(args.repo, args.find_base)
        except (subprocess.CalledProcessError, OSError, ValueError, KeyError) as e:
            label, base_doc, base_branches = "base lookup failed: %s" % e, None, None
    summary_path = os.environ.get("GITHUB_STEP_SUMMARY")
    status = run(pr_doc, base_doc, label, args.mode, args.only, summary_path=summary_path)
    if args.branch_mode:
        if args.pr_branches:
            with open(args.pr_branches) as fh:
                pr_doc, base_doc = json.load(fh), base_branches
        status = max(status, run_branches(pr_doc, base_doc, label, args.branch_mode, args.only,
                                          summary_path=summary_path))
    return status


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
