#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Run fresh sequences of one mount. Replay a downloaded failure on the same revision:

python3 scripts/nightly_mount_sequences.py PATH/TO/alpacacore_tests --replay failure.json
"""
import argparse
import json
import os
from pathlib import Path
import re
import secrets
import subprocess
import tempfile
import xml.etree.ElementTree as ET


def shrink(steps, reproduces):
    """Keep the failing action. Restart after each deletion, down to single commands.

    >>> shrink(["Jog", "Pulse", "Abort", "Jog", "Stop"], lambda xs: "Jog" in xs)
    ['Jog', 'Stop']
    >>> seq = ["GoTo", "AbortSlew", "Park", "MoveAxis axis=1"]
    >>> shrink(seq, lambda xs: xs in (seq, seq[2:]))
    ['Park', 'MoveAxis axis=1']
    >>> shrink(["Park", "Unpark"], lambda xs: False)
    ['Park', 'Unpark']
    """
    for width in range(len(steps) - 1, 0, -1):
        for start in range(len(steps) - width):
            candidate = steps[:start] + steps[start + width:]
            if reproduces(candidate):
                return shrink(candidate, reproduces)
    return steps


def run(binary, mount, seed, steps=None):
    env = dict(os.environ, MOUNT_SEQUENCE_SEED=str(seed))
    env.pop("MOUNT_SEQUENCE_STEPS", None)
    if steps is not None:
        env["MOUNT_SEQUENCE_STEPS"] = "\n".join(steps)
    with tempfile.TemporaryDirectory() as tmp:
        report = Path(tmp) / "result.xml"
        result = subprocess.run([binary, f"[{mount}-sequence]", "-r", "xml", "-o", report],
                                env=env, capture_output=True, timeout=90)
        root = ET.parse(report)
        if result.returncode == 0:
            if len(root.findall(".//TestCase")) != 1:
                raise RuntimeError(f"Expected exactly one {mount} sequence case")
            return None, []
        # Catch2's Info contains the exact commands through the failing step.
        trace = [step for info in root.iter("Info")
                 for step in re.findall(r"^\d+ (.+)$", info.text or "", re.M)]
        for node in root.iter():
            if node.tag in {"Failure", "Exception", "FatalErrorCondition"} or (
                    node.tag == "Expression" and node.get("success") == "false"):
                rule = [Path(node.get("filename", "")).name, node.get("line"), node.tag,
                        (node.findtext("Original") or node.text or "").strip()]
                return rule, trace
        raise RuntimeError(f"Unexpected Catch2 failure for seed {seed}: {result.stderr!r}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--mount", help="the vendor in the case's [<vendor>-sequence] tag")
    source.add_argument("--replay", type=Path)
    parser.add_argument("--output", type=Path, default=Path("failure.json"))
    args = parser.parse_args()
    binary = args.binary.resolve()
    if args.replay:
        failure = json.loads(args.replay.read_text())
        # Artifacts from before #3548 have no "mount" key: every one of them came from the ZWO sequences.
        rule, trace = run(binary, failure.get("mount", "zwo"), failure["seed"], failure["steps"])
        if not rule:
            print("Replay passed")
            return 0
        print(rule, trace)
        if failure["steps"] and (rule, trace) != (failure["rule"], failure["steps"]):
            print("Replay failed at a different check or step")
            return 2
        return 1

    if args.output.exists():
        parser.error(f"Refusing to overwrite {args.output}")
    start = secrets.randbits(32)
    for index in range(128):
        seed = (start + index) % (1 << 32)
        print(f"{index + 1}/128 {args.mount} MOUNT_SEQUENCE_SEED={seed}", flush=True)
        # Keep a seed even if a crash or timeout prevents Catch2 from completing the report.
        data = dict(mount=args.mount, seed=seed, steps=None, rule=None, revision=os.getenv("GITHUB_SHA"))

        def save(steps):
            data["steps"] = steps
            args.output.write_text(json.dumps(data, indent=2) + "\n")

        save(None)
        rule, trace = run(binary, args.mount, seed)
        if not rule:
            continue
        data["rule"] = rule

        def reproduces(candidate):
            if run(binary, args.mount, seed, candidate) != (rule, candidate):
                return False
            save(candidate)
            return True

        save(trace or None)
        if trace and reproduces(trace):
            shrink(trace, reproduces)
        else:
            print("Could not reproduce the failure. Keeping the original trace.")
        print(args.output.read_text())
        return 1
    args.output.unlink()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
