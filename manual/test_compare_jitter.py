# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from compare_jitter import compare
from courses import get_course


class OfflineJitter(unittest.TestCase):
    def test_vehicle_translation_is_removed_and_predictions_are_excluded(self):
        with TemporaryDirectory() as tmp:
            run = Path(tmp)
            run.joinpath("setup.json").write_text(json.dumps({"settings": {"pipeline": "filtered", "course": "technical-scaled"}}))
            cone = get_course("technical-scaled").cones[0]
            poses, packets = [], []
            for seq in (1, 2, 3):
                poses.append(dict(sequence=seq, acquisition_ns=seq, x_m=seq*.1, y_m=0., yaw_rad=0.))
                ref = dict(sequence=seq, acquisition_ns=seq, status="ok")
                x = cone.x-seq*.1
                packets.append(dict(ref, event="raw", points=[[x, cone.y+.003*seq]]))
                packets.append(dict(ref, event="filtered", points=[[x, cone.y+.001*seq]],
                                    predicted=[seq==3], track_ids=[4]))
            for name, data in (("render", poses), ("perception", packets)):
                run.joinpath(name+".jsonl").write_text("".join(json.dumps(p)+"\n" for p in data))
            result = compare(run)
            self.assertEqual(result["matched_consecutive_pairs"], 1)
            self.assertEqual(result["unique_surveyed_cones"], 1)
            self.assertAlmostEqual(result["raw_world_displacement_mm"]["median"], 3.)
            self.assertAlmostEqual(result["filtered_world_displacement_mm"]["median"], 1.)
