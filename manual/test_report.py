# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import json
from pathlib import Path
import tempfile
import unittest

from report import summarize


class DisplayCadence(unittest.TestCase):
    def test_reset_to_start_does_not_count_as_distance_driven(self):
        with tempfile.TemporaryDirectory() as temp:
            run = Path(temp)
            points = [(0., 0), (4., 0), (0., 1), (.5, 1)]
            rows = [dict(sequence=i, acquisition_ns=i*100, camera_ready_ns=i*100+9,
                         simulation_time_s=i*1e-7, x_m=x, y_m=0., steering_rad=.02,
                         manual_reset_epoch=epoch) for i,(x,epoch) in enumerate(points,1)]
            (run/"render.jsonl").write_text("".join(json.dumps(r)+"\n" for r in rows))
            self.assertEqual(summarize(run, 30)["distance_m"], 4.5)

    def test_filtered_view_still_reports_what_was_drawn_during_tracking_loss(self):
        with tempfile.TemporaryDirectory() as temp:
            run = Path(temp)
            packet = dict(view="filtered", view_epoch=1, sequence=1, acquisition_ns=10,
                          drawn_ns=20, status="tracking_lost", points=0)
            (run / "display.jsonl").write_text(json.dumps(packet) + "\n")
            display = summarize(run, 30)["display"]["filtered"]
            self.assertEqual(display["frames"], 0)
            self.assertEqual(display["status"], {"tracking_lost": 1})
            self.assertEqual(display["nonempty"], 0)

    def test_counts_filtered_paints_with_confirmed_cones(self):
        with tempfile.TemporaryDirectory() as temp:
            run = Path(temp)
            rows = [dict(view="filtered", view_epoch=0, sequence=i, acquisition_ns=10 * i,
                         drawn_ns=10 * i + 5, status="ok", points=n)
                    for i, n in enumerate((0, 3, 7), start=1)]
            (run / "display.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
            data = summarize(run, 30)["display"]["filtered"]
            self.assertEqual(data["frames"], 3)
            self.assertEqual(data["nonempty"], 2)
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
