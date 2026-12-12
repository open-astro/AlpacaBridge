#!/usr/bin/env python3
"""The Mull row memory check (.github/scripts/mull-memory-check.sh), issue #3516.

Run from the repo root:

    python3 -I -m unittest discover -s scripts/tests -v

The check reads MemTotal from the file named by MEMINFO (a fake /proc/meminfo here),
the row's workers and memory_max from the environment, and fails with an ::error::
line when workers times memory_max is over MemTotal less a margin for Mull itself.
"""

from __future__ import annotations

import os
import subprocess
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
CHECK = REPO_ROOT / ".github" / "scripts" / "mull-memory-check.sh"
# Estimated MemTotal of the hosted ubuntu-24.04-arm runner (16 GB less ~400 MiB for the kernel; not measured), in kB as /proc/meminfo writes it.
RUNNER_KB = 16 * 1024 * 1024 - 400 * 1024


def check(workers: str, memory_max: str, mem_total_kb: int = RUNNER_KB, nproc: int = 4):
    with tempfile.TemporaryDirectory() as tmp:
        # A stub nproc first on PATH: the host's core count must not decide the result (macOS has none).
        stub = Path(tmp) / "nproc"
        stub.write_text(f"#!/bin/sh\necho {nproc}\n", encoding="utf-8")
        stub.chmod(0o755)
        meminfo = Path(tmp) / "meminfo"
        meminfo.write_text(f"MemTotal:       {mem_total_kb} kB\nMemFree:         1 kB\n", encoding="utf-8")
        env = {**os.environ, "ROW": "synscan wire", "WORKERS": workers,
               "MEMORY_MAX": memory_max, "MEMINFO": str(meminfo),
               "PATH": f"{tmp}{os.pathsep}{os.environ['PATH']}"}
        return subprocess.run(["bash", str(CHECK)], env=env, capture_output=True, text=True, check=False)


class MullMemoryCheck(unittest.TestCase):
    def test_16_workers_at_the_default_cap_fail_naming_the_row_and_both_values(self):
        r = check("16", "")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("::error::", r.stdout)
        for text in ("synscan wire", "16", "3G"):
            self.assertIn(text, r.stdout)

    def test_16_workers_at_768M_pass(self):
        self.assertEqual(check("16", "768M").returncode, 0)

    def test_4_workers_at_the_default_cap_pass(self):
        self.assertEqual(check("4", "").returncode, 0)

    def test_empty_workers_default_to_nproc(self):
        self.assertEqual(check("", "3G", nproc=4).returncode, 0)
        self.assertNotEqual(check("", "3G", nproc=16).returncode, 0)

    def test_size_suffixes_K_M_G_T_and_plain_bytes(self):
        kb = 1024 * 1024  # 1 GiB of MemTotal in kB, plus margin room below
        self.assertEqual(check("2", "524288K", mem_total_kb=4 * kb).returncode, 0)
        self.assertEqual(check("2", "1024M", mem_total_kb=4 * kb).returncode, 0)
        self.assertEqual(check("2", "1073741824", mem_total_kb=4 * kb).returncode, 0)
        self.assertNotEqual(check("8", "1G", mem_total_kb=4 * kb).returncode, 0)
        self.assertNotEqual(check("1", "1T").returncode, 0)

    def test_leading_zeros_read_as_decimal_as_systemd_does(self):
        kb = 1024 * 1024
        # 010G is 10 GiB to systemd; read as octal it would be 8 GiB and fit the 8 GiB left after the margin.
        self.assertNotEqual(check("1", "010G", mem_total_kb=10 * kb).returncode, 0)
        r = check("16", "0768M")  # octal has no 8: bash would abort without an ::error:: line
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)

    def test_malformed_memory_max_fails_with_an_error(self):
        for bad in ("lots", "3GB", "-1G", "50%", "infinity"):
            with self.subTest(memory_max=bad):
                r = check("4", bad)
                self.assertNotEqual(r.returncode, 0)
                self.assertIn("::error::", r.stdout)

    def test_malformed_workers_fails_with_an_error(self):
        r = check("many", "3G")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("::error::", r.stdout)


if __name__ == "__main__":
    unittest.main()
