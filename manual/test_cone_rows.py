# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
from pathlib import Path
import tempfile
import unittest

import tracks


class ConeRows(unittest.TestCase):
    def test_each_row_uses_the_original_survey_in_driving_direction(self):
        for name in (*tracks.MANUAL_COURSES, "random-35"):
            with self.subTest(name=name):
                course = tracks.get_track(name)
                for side in ("left", "right"):
                    self.assertEqual(tracks.cones_for_rows(course, side),
                                     tuple(cone for cone in course.cones if cone.side == side))
                self.assertEqual(tracks.cones_for_rows(course, "both"), course.cones)
                with self.assertRaises(ValueError):
                    tracks.cones_for_rows(course, "missing")

    def test_map_row_choices_share_the_same_bounds_including_off_course(self):
        for pose in (None, (45., -5., .3)):
            with self.subTest(pose=pose):
                def markers(rows):
                    image = tracks.draw_track("s-bend", pose, (500, 250), cone_rows=rows)
                    return {i for i, pixel in enumerate(image.getdata()) if pixel == (99, 188, 242)}

                left, right = markers("left"), markers("right")
                self.assertTrue(left-right)
                self.assertTrue(right-left)
                self.assertEqual(left | right, markers("both"))

    def test_composed_scene_has_exact_requested_cones_and_original_environment(self):
        try:
            from pxr import Usd, UsdGeom
        except ImportError:
            self.skipTest("requires OpenUSD")
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            for name in ("s-bend", "random-35"):
                road = tracks.get_track(name)
                full_source = tracks.scene_for_drive(name, folder)
                full_contents = full_source.read_bytes()
                full = Usd.Stage.Open(str(full_source))
                for rows in ("left", "right", "both", "left"):
                    with self.subTest(course=name, rows=rows):
                        source = tracks.scene_for_drive(name, folder, rows)
                        stage = Usd.Stage.Open(str(source))
                        self.assertEqual(stage.GetDefaultPrim().GetPath(), full.GetDefaultPrim().GetPath())
                        self.assertEqual(UsdGeom.GetStageUpAxis(stage), UsdGeom.GetStageUpAxis(full))
                        self.assertEqual(UsdGeom.GetStageMetersPerUnit(stage), UsdGeom.GetStageMetersPerUnit(full))
                        active = {p.GetName(): p for p in stage.GetPrimAtPath("/World/Cones").GetChildren()}
                        expected = [c for c in road.cones if rows == "both" or c.side == rows]
                        self.assertEqual(set(active), {c.id for c in expected})
                        for cone in expected:
                            self.assertEqual(tuple(active[cone.id].GetAttribute("xformOp:translate").Get()),
                                             (cone.x, cone.y, 0.))
                        for child in ("Floor", "Aggregate/Stone0", "Robot/front_camera_mount", "Overview"):
                            path = "/World/" + child
                            self.assertEqual(stage.GetPrimAtPath(path).GetPrimStack(),
                                             full.GetPrimAtPath(path).GetPrimStack())
                        self.assertEqual(source == full_source, rows == "both")
                self.assertEqual(full_source.read_bytes(), full_contents)
