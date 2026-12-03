import math
import unittest


class MatchedFixtureCLI(unittest.TestCase):
    def test_new_drive_layout_and_explicit_historical_choices(self):
        from variable_s import DRIVE_COURSES, SINGLE_ROW_COURSES, drive_cone_layout
        for name in DRIVE_COURSES:
            with self.subTest(name=name):
                if name in SINGLE_ROW_COURSES or name == "classroom-handover":
                    expected = "paired" if name == "classroom-handover" else "authored"
                    self.assertEqual(drive_cone_layout(name), expected)
                    self.assertEqual(drive_cone_layout(name, "authored"), "authored")
                    with self.assertRaises(ValueError):
                        drive_cone_layout(name, "missing")
                    continue
                expected = "smooth-outer" if name.startswith("double-turnaround-") else "missing"
                self.assertEqual(drive_cone_layout(name), expected)
                for requested in ("authored", "missing"):
                    self.assertEqual(drive_cone_layout(name, requested), requested)

    def test_inputs_resolve_in_the_normal_drive(self):
        from variable_s import DRIVE_COURSES, course_archive, course_scene, fixtures, start_pose
        from run import default_frames
        self.assertEqual(len(fixtures.COURSES), 18)
        for course in fixtures.COURSES:
            self.assertIn(course, DRIVE_COURSES)
            self.assertTrue(course_scene(course).is_file())
            level = course.rsplit("-",1)[1]
            self.assertTrue(course_archive(course)["placements"][level]["cones"])
            self.assertTrue(all(map(math.isfinite, start_pose(course, 2., .15, 0.))))
        self.assertGreater(default_frames("double-turnaround-j12",30,1.,False,"limited"),3600)

    def test_swept_score_charges_motion_to_both_flange_and_row_margins(self):
        import numpy as np
        from split_sensor import fixture_clearances
        from stress_series.shuttle import RowClearance
        positions = np.array([[0.,0.,0.], [.04,0.,0.]])
        directions = np.array([[1.,0.],[1.,0.]])
        # Straight motion parallel to a wall. A 1 mm sampled flange gap cannot
        # earn a positive general-purpose swept certificate with a 20 mm bound.
        walls = RowClearance([np.array([[-1.,.1885],[1.,.1885]])])
        result = fixture_clearances(positions, directions, np.array([.02]), walls, np.array([[0.,.1885]]))
        self.assertAlmostEqual(result["minimum_swept_body_to_cone_flange_m"], -.019)
        self.assertAlmostEqual(result["minimum_swept_row_margin_m"], .0235)

    def test_smooth_outer_replaces_only_the_two_outer_arcs(self):
        from variable_s import SHUTTLE
        for name in SHUTTLE:
            with self.subTest(name=name):
                self.check_outer_arcs(name)

    def check_outer_arcs(self, name):
        from variable_s import course_archive, course_scene
        variant = name.rsplit("-", 1)[1]
        baseline = course_archive(name, "missing")
        marked = course_archive(name, "smooth-outer")
        self.assertTrue(course_scene(name, "smooth-outer").is_file())
        self.assertEqual(baseline["geometry"], marked["geometry"])
        geometry = marked["geometry"]
        radius = geometry["dimensions_m"]["outer_bulb_radius"]
        for key in ("cones", "wall_cones"):
            by_id = {r.get("source_index", i): r for i, r in enumerate(baseline["placements"][variant][key])}
            new_by_id = {r["source_index"]: r for r in marked["placements"][variant][key]}
            self.assertEqual(len(new_by_id), len(marked["placements"][variant][key]))
            added = new_by_id.keys() - by_id.keys()
            self.assertEqual(len(added), 28)
            touched = (by_id.keys() - new_by_id.keys()) | added
            classified = set()
            for end in ("west", "east"):
                center = geometry["landmarks"][end + "_center"]
                mouth = geometry["landmarks"][end + "_mouth"]
                axis = [(x-y)/math.dist(center, mouth) for x,y in zip(center, mouth)]
                angles = []
                for ident in by_id.keys() | new_by_id.keys():
                    r = new_by_id[ident] if ident in added else by_id[ident]
                    delta = [x-y for x,y in zip(r["nominal"], center)]
                    parallel = sum(x*y for x,y in zip(delta, axis))
                    if (r["row"] not in ("left outer", "right outer") or
                            parallel < 0 or math.hypot(*delta) > radius + 1e-6):
                        continue
                    self.assertNotIn(ident, classified)
                    classified.add(ident)
                    if ident in added:
                        self.assertAlmostEqual(math.hypot(*delta), radius)
                        self.assertEqual(r["xy"], r["nominal"])
                        angles.append(math.atan2(delta[1]*axis[0] - delta[0]*axis[1], parallel))
                self.assertEqual(len(angles), 14)
                for i, angle in enumerate(sorted(angles)):
                    self.assertAlmostEqual(angle, -math.pi/2 + (i+.5)*math.pi/14)
            self.assertEqual(classified, touched)
            for ident in by_id.keys() & new_by_id.keys():
                self.assertEqual(by_id[ident]["xy"], new_by_id[ident]["xy"])
                self.assertEqual(by_id[ident]["long_gap_before"], new_by_id[ident]["long_gap_before"])
