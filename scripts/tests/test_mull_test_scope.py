#!/usr/bin/env python3
"""The Mull test wrapper (.github/scripts/mull-test-scope.sh), run 51933180844.

Run from the repo root:

    python3 -I -m unittest discover -s scripts/tests -v

A stub sudo, first on PATH, prints the command line the wrapper would run.
"""

from __future__ import annotations

import os
import subprocess
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
WRAPPER = REPO_ROOT / ".github" / "scripts" / "mull-test-scope.sh"


def command_line(*args: str, **env: str) -> list[str]:
    with tempfile.TemporaryDirectory() as tmp:
        stub = Path(tmp) / "sudo"
        stub.write_text('#!/bin/sh\nprintf "%s\\n" "$@"\n', encoding="utf-8")
        stub.chmod(0o755)
        full_env = {**os.environ, "MULL_TEST_BINARY": "/build/tests", **env,
                    "PATH": f"{tmp}{os.pathsep}{os.environ['PATH']}"}
        r = subprocess.run(["bash", str(WRAPPER), *args], env=full_env, capture_output=True, text=True, check=True)
        return r.stdout.splitlines()


class MullTestScope(unittest.TestCase):
    def test_the_binary_stops_at_the_first_failure_and_keeps_mulls_arguments(self):
        line = command_line("one", "two words")
        self.assertEqual(line[line.index("--") + 1:], ["/build/tests", "--abort", "one", "two words"])

    def test_the_memory_cap_is_the_rows_or_3G(self):
        self.assertIn("MemoryMax=768M", command_line(MULL_TEST_MEMORY_MAX="768M"))
        self.assertIn("MemoryMax=3G", command_line(MULL_TEST_MEMORY_MAX=""))


if __name__ == "__main__":
    unittest.main()
