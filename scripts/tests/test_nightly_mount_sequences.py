# Copyright (c) 2025-2026 Joey Troy and contributors
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Check the reducer in static CI and replay against the built fake mounts on one vendor shard."""
import contextlib
import doctest
import importlib.util
import io
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

spec = importlib.util.spec_from_file_location("sequences", Path(__file__).parents[1] / "nightly_mount_sequences.py")
sequences = importlib.util.module_from_spec(spec)
spec.loader.exec_module(sequences)


def load_tests(loader, tests, pattern):
    tests.addTests(doctest.DocTestSuite(sequences))
    return tests


class NightlySequences(unittest.TestCase):
    def test_catch_report(self):
        def report(args, **kwargs):
            self.assertEqual(args[1], "[zwo-sequence]")
            self.assertEqual(kwargs["env"]["MOUNT_SEQUENCE_STEPS"], "Reconnect\nGoTo fault=late")
            Path(args[-1]).write_text("""<Catch2TestRun><TestCase>
                <Info>MOUNT_SEQUENCE_SEED=2097</Info><Info>1 Reconnect
2 GoTo fault=late</Info>
                <Expression success="false" filename="/build/sequence.cpp" line="42">
                    <Original>count &gt; 0</Original><Expanded>0 &gt; 0</Expanded>
                </Expression></TestCase></Catch2TestRun>""")
            return subprocess.CompletedProcess(args, 1, stderr=b"")

        steps = ["Reconnect", "GoTo fault=late"]
        with patch.object(subprocess, "run", report):
            self.assertEqual(sequences.run("binary", "zwo", 2097, steps),
                             (["sequence.cpp", "42", "Expression", "count > 0"], steps))

    def test_reduction_requires_same_rule_and_exact_trace(self):
        steps = ["Reconnect", "MoveAxis axis=0", "AbortSlew"]
        rule = ["sequence.cpp", "42", "Expression", "stopped"]
        results = [(rule, steps), (rule, steps), (rule, steps[1:]),  # deleting two gave a different trace
                   (rule, steps[1:]), (["another rule"], steps[2:])]
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp) / "failure.json"
            with patch.object(sequences, "run", side_effect=results), \
                    patch("sys.argv", ["runner", "binary", "--mount", "bisque", "--output", str(output)]), \
                    contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(sequences.main(), 1)
            failure = json.loads(output.read_text())
            self.assertEqual((failure["mount"], failure["steps"]), ("bisque", steps[1:]))

    def test_replay_of_a_failure_before_the_mount_key_uses_zwo(self):
        # Nightly artifacts written before #3548 have no "mount": they all came from the ZWO sequences.
        calls = []

        def replay(binary, mount, seed, steps):
            calls.append((mount, seed, steps))
            return None, []

        with tempfile.TemporaryDirectory() as tmp:
            failure = Path(tmp) / "failure.json"
            failure.write_text(json.dumps(dict(seed=7, steps=["Reconnect"], rule=None, revision=None)))
            with patch.object(sequences, "run", replay), \
                    patch("sys.argv", ["runner", "binary", "--replay", str(failure)]), \
                    contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(sequences.main(), 0)
        self.assertEqual(calls, [("zwo", 7, ["Reconnect"])])

    @unittest.skipUnless("MOUNT_SEQUENCE_BINARY" in os.environ, "requires the arm64 all-vendors test binary")
    def test_replay(self):
        binary = os.environ["MOUNT_SEQUENCE_BINARY"]
        jog = "MoveAxis axis=0"
        for mount in ("zwo", "onstep", "ioptron", "bisque", "synscan", "celestron", "skywatcher"):
            with self.subTest(mount=mount):
                self.assertEqual(
                    sequences.run(binary, mount, 2097, [jog, "PulseGuide direction=2 fault=repeated"]), (None, []))
        for steps, reason in [
            ([jog, "PulseGuide direction=0"], "Invalid replay step"),
            (["AbortSlew (ignored, lost status)"], "Invalid replay step"),
            (["GoTo fault=unknown"], "found != std::end(labels)"),
            (["PulseGuide direction=2 fault=late"], "eligible"),
            ([" fault=repeated"], "action.empty()"),
            (["Reconnect"] * 18 + ["AbortSlew"], "Invalid replay step"),  # a replay runs every step, past 18 too
        ]:
            with self.subTest(steps=steps):
                rule, _ = sequences.run(binary, "zwo", 2097, steps)
                self.assertIsNotNone(rule)
                self.assertIn(reason, rule[-1])


if __name__ == "__main__":
    unittest.main()
