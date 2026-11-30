# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import json
from pathlib import Path
import tempfile
import unittest

from report import summarize


class DisplayCadence(unittest.TestCase):
    def test_time_spent_in_another_view_does_not_reduce_the_display_rate(self):
        packet = dict(view="raw", status="ok", acquisition_ns=1)
        with tempfile.TemporaryDirectory() as temp:
            run = Path(temp)
            # The two time windows each contain one 40 ms display interval.
            with (run / "display.jsonl").open("w") as stream:
                for seq, epoch, ms in [(1, 0, 10), (2, 0, 50), (81, 2, 3200), (82, 2, 3240)]:
                    stream.write(json.dumps(dict(packet, sequence=seq, view_epoch=epoch, drawn_ns=ms*1_000_000)) + "\n")
            report = summarize(run, 30)
        self.assertEqual(report["display"]["raw"]["cadence"]["hz"], 25)
        self.assertEqual(report["display"]["raw"]["source_mismatches"], 4)
