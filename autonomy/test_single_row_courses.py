# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import math
import unittest
from tempfile import TemporaryDirectory
from pathlib import Path
import json

from courses import get_course
from variable_s import DRIVE_COURSES, course_scene, drive_cone_layout, start_pose

NAMES = ("single-row-left", "single-row-right", "single-row-irregular")


class SingleRowCourses(unittest.TestCase):
    def test_new_drives_start_with_only_the_named_row_through_the_entire_course(self):
        for name, side in zip(NAMES, ("left", "right", "right")):
            with self.subTest(course=name):
                self.assertIn(name, DRIVE_COURSES)
                self.assertEqual(drive_cone_layout(name), "authored")
                course = get_course(name)
                self.assertFalse(course.closed)
                self.assertEqual(start_pose(name, None, 0., 0.), (0., 0., 0.))
                self.assertEqual({c.side for c in course.cones}, {side})
                self.assertLess(course.cones[0].station_m, .35)
                self.assertGreater(course.cones[-1].station_m, course.completion_station_m+1.5)
                self.assertTrue(12 <= course.length_m <= 18)
                self.assertGreaterEqual(len({math.copysign(1, s.curvature) for s in course.segments if s.curvature}), 2)
                self.assertEqual(course_scene(name), course.scene_path)

    def test_matched_reflections_share_every_cone_and_finish(self):
        left, right = map(get_course, NAMES[:2])
        self.assertEqual(left.completion_station_m, right.completion_station_m)
        self.assertEqual([(x,-y) for x,y in left.centerline], list(right.centerline))
        self.assertEqual([(c.x,-c.y) for c in left.cones], [(c.x,c.y) for c in right.cones])

    def test_isolated_interior_omissions_preserve_start_end_and_source_ids(self):
        for name, count in zip(NAMES, (20,20,18)):
            ordinals = [int(c.id[1:]) for c in get_course(name).cones]
            omitted = sorted(set(range(1,count+1))-set(ordinals))
            self.assertTrue(2 <= len(omitted) <= 3)
            self.assertEqual(ordinals[:2], [1,2])
            self.assertEqual(ordinals[-2:], [count-1,count])
            self.assertTrue(all(5 <= b-a <= 10 for a,b in zip(omitted,omitted[1:])))

    def test_camera_scenes_contain_exactly_the_surveyed_blue_instances(self):
        try:
            from pxr import Usd, UsdGeom
        except ImportError:
            self.skipTest("OpenUSD required")
        from render_drive import make_scene
        for name in NAMES:
            course = get_course(name)
            stage = Usd.Stage.CreateInMemory()
            _, _, cameras = make_scene(stage, name, camera_model="d455")
            self.assertEqual(len(cameras), 3)
            self.assertFalse(stage.GetCompositionErrors())
            children = stage.GetPrimAtPath("/World/Cones").GetChildren()
            self.assertEqual({p.GetName() for p in children}, {c.id for c in course.cones})
            for c in course.cones:
                prim = stage.GetPrimAtPath("/World/Cones/"+c.id)
                self.assertTrue(prim.IsInstance())
                self.assertEqual(prim.GetMetadata("references").GetAppliedItems()[0].assetPath, "../models/blue_cone.usda")
                xyz = UsdGeom.Xformable(prim).GetLocalTransformation().ExtractTranslation()
                self.assertLess(math.dist(xyz, (c.x, c.y, 0)), 1e-9)


class SingleRowScore(unittest.TestCase):
    def test_finish_requires_all_turns_then_a_forward_crossing_near_the_intended_line(self):
        from test_evaluate import progress, samples
        course = get_course(NAMES[0])
        rows = samples(course, [i*.05 for i in range(265)])
        checks, detail = progress(course, rows)
        self.assertIn("open_finish_crossing", detail)
        self.assertTrue(all(checks.values()), checks)
        self.assertEqual(len(detail["gates"]), 4)
        self.assertAlmostEqual(detail["open_finish_crossing"]["elapsed_s"], course.completion_station_m/.5)
        self.assertIsNone(progress(course, rows[:240])[1]["open_finish_crossing"])
        # Crossing the infinite finish plane far out on the open side cannot earn a finish.
        for row in rows[220:]:
            x, y, yaw = row["truth_xy_yaw"]
            row["truth_xy_yaw"] = [x+1.2*math.sin(yaw),y-1.2*math.cos(yaw),yaw]
        self.assertIsNone(progress(course, rows)[1]["open_finish_crossing"])

    def test_geometry_checks_open_side_segment_interior_and_wrong_side(self):
        from evaluate import evaluate
        from test_evaluate import samples
        course = get_course(NAMES[0])
        poses = samples(course, [0., 0.])
        with TemporaryDirectory() as scratch:
            folder = Path(scratch)
            for y, clear in ((-.7, True), (.5, False), (.95, False)):
                for i, row in enumerate(poses):
                    # At X=.55 the rectangle fits between the first two flange disks.
                    row.update(truth_xy_yaw=[.55,y,0.], generation="test", acquisition_ns=(i+1)*100_000_000,
                               vo={"valid":False,"delta":None}, detector_matched=True,
                               command={"speed_m_per_s":0., "steering_rad":0.},
                               policy={"cone_estimates":[],"state":"stopped","reason":"test","target":None,"path":[],
                                       "gate_cone_ids":[],"speed_m_per_s":0.,"steering_rad":0.})
                (folder/"frames.jsonl").write_text("".join(json.dumps(r)+"\n" for r in poses))
                report = evaluate(folder, 2, 10, course.name)
                self.assertEqual(report["checks"]["inside_boundary"], clear, (y, report))
                self.assertEqual(report["first_departure"] is None, clear)
                self.assertTrue(report["checks"]["cone_clearance"])
                self.assertFalse(report["checks"]["bounded_center_tracking"])
                self.assertFalse(report["passed"])  # A parked car never completes a course.
