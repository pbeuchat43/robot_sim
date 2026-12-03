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
            for seq in (1, 2, 3, 4, 5):
                poses.append(dict(sequence=seq, acquisition_ns=seq, x_m=seq*.1, y_m=0., yaw_rad=0.))
                if seq == 4:
                    poses[-1].update(pickup_phase="carry", pickup_id=1)
                elif seq == 5:
                    poses[-1].update(pickup_id=1)
                ref = dict(sequence=seq, acquisition_ns=seq, status="ok")
                x = cone.x-seq*.1
                packets.append(dict(ref, event="raw", points=[[x, cone.y+.003*seq]]))
                packets.append(dict(ref, event="filtered", points=[[x, cone.y+.001*seq]],
                                    predicted=[seq==3], cone_ids=[4]))
            for name, data in (("render", poses), ("perception", packets)):
                run.joinpath(name+".jsonl").write_text("".join(json.dumps(p)+"\n" for p in data))
            result = compare(run)
            self.assertEqual(result["matched_consecutive_pairs"], 1)
            self.assertEqual(result["unique_surveyed_cones"], 1)
            self.assertAlmostEqual(result["raw_world_displacement_mm"]["median"], 3.)
            self.assertAlmostEqual(result["filtered_world_displacement_mm"]["median"], 1.)

    def test_only_cones_on_the_loaded_rows_can_match_and_a_layout_change_breaks_pairs(self):
        with TemporaryDirectory() as tmp:
            run = Path(tmp)
            (run / "setup.json").write_text(json.dumps({"settings": {"pipeline": "filtered", "course": "circuit"}}))
            right = next(c for c in get_course("circuit").cones if c.side == "right")
            poses, packets = [], []
            for seq, cone_rows in enumerate(("left", "left", "both", "right", "right"), 1):
                poses.append(dict(sequence=seq, acquisition_ns=seq, x_m=0., y_m=0., yaw_rad=0., cone_rows=cone_rows))
                ref = dict(sequence=seq, acquisition_ns=seq, points=[[right.x, right.y]], status="ok")
                packets.extend((dict(ref, event="raw"), dict(ref, event="filtered", cone_ids=[1])))
            for name, data in (("render", poses), ("perception", packets)):
                (run / (name + ".jsonl")).write_text("".join(json.dumps(row) + "\n" for row in data))
            self.assertEqual(compare(run)["matched_consecutive_pairs"], 1)

    def test_course_and_odometry_changes_start_new_consecutive_pairs(self):
        with TemporaryDirectory() as tmp:
            run = Path(tmp)
            run.joinpath("setup.json").write_text(json.dumps({"settings": {"pipeline":"filtered", "course":"circuit"}}))
            poses, packets = [], []
            for seq, course, epoch in ((1,"circuit",0), (2,"circuit",0), (3,"s-bend",0), (4,"s-bend",1),
                                       (5,"s-bend",1)):
                poses.append(dict(sequence=seq, acquisition_ns=seq, x_m=0., y_m=0., yaw_rad=0.,
                                  course=course, odometry_epoch=epoch))
                cone = get_course(course).cones[0]
                ref = dict(sequence=seq, acquisition_ns=seq, points=[[cone.x, cone.y]], status="ok")
                packets.extend((dict(ref,event="raw"), dict(ref,event="filtered",cone_ids=[1])))
            for name, data in (("render",poses), ("perception",packets)):
                (run/(name+".jsonl")).write_text("".join(json.dumps(p)+"\n" for p in data))
            result = compare(run)
            self.assertEqual(result["courses"], ["circuit","s-bend"])
            self.assertEqual(result["matched_consecutive_pairs"], 2)
            self.assertEqual(result["unique_surveyed_cones"], 2)
