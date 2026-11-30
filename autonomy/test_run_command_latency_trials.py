# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import unittest


class MatrixTests(unittest.TestCase):
    def test_pairs_differ_only_by_delay_and_repeats_reverse_order(self):
        from run_command_latency_trials import configurations
        pairs = configurations()
        self.assertEqual(len(pairs),5)
        for configs in pairs:
            first,second = (vars(c).copy() for c in configs)
            self.assertEqual({first.pop("command_delay_ms"),second.pop("command_delay_ms")},{0,50})
            self.assertEqual(first,second)
        self.assertEqual([pair[0].command_delay_ms for pair in pairs],[0,50,0,50,0])
