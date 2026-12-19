# Copyright (c) 2025-2026 Joey Troy and contributors
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Resource trends from the weekly fake-server run."""

import importlib.util
from pathlib import Path
import unittest

SCRIPT = Path(__file__).resolve().parents[1] / "server_leak.py"
spec = importlib.util.spec_from_file_location("server_leak", SCRIPT)
leak = importlib.util.module_from_spec(spec)
spec.loader.exec_module(leak)


class ServerLeak(unittest.TestCase):
    def test_sustained_growth_fails_for_each_resource(self):
        for metric, step in (("rss_kib", 1024), ("threads", 1), ("fds", 1)):
            with self.subTest(metric=metric):
                samples = [i * step for i in (0, 0, 1, 2, 2, 3) for _ in range(5)]
                self.assertTrue(leak.growing(metric, samples))

    def test_warmup_does_not_turn_two_steps_into_three(self):
        self.assertFalse(leak.growing("fds", [0, 10, 10, 12, 12, 14]))

    def test_spikes_do_not_change_the_window_median(self):
        samples = [n for i in range(6) for n in (10, 10, 10 + 3 * i)]
        self.assertFalse(leak.growing("threads", samples))

    def test_small_rss_increases_pass(self):
        self.assertFalse(leak.growing("rss_kib", [1023 * i for i in range(6)]))

    def test_three_rises_with_no_net_growth_pass(self):
        self.assertFalse(leak.growing("threads", [10, 10, 12, 14, 8, 10]))
