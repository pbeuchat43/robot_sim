# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import unittest

try:
    from pxr import Usd
except ImportError:
    Usd = None

from courses import get_course
from variable_s import DRIVE_COURSES, course_scene, drive_cone_layout, start_pose


class ClassroomHandoverTest(unittest.TestCase):
    def test_layout_and_spawn(self):
        name = "classroom-handover"
        self.assertIn(name, DRIVE_COURSES)
        self.assertEqual(drive_cone_layout(name), "paired")
        self.assertEqual(start_pose(name, None, 0., 0.), (0., 0., 0.))
        base = get_course(name, "authored")
        marked = get_course(name, "paired")
        self.assertEqual(base.centerline, marked.centerline)
        self.assertEqual(base.cones, marked.cones[:len(base.cones)])
        self.assertEqual((len(base.cones), len(marked.cones)), (35, 47))
        self.assertTrue(course_scene(name, "authored").is_file())
        self.assertTrue(course_scene(name, "paired").is_file())
        self.assertAlmostEqual(marked.completion_station_m, 11.3486212999)
        with self.assertRaises(ValueError):
            drive_cone_layout(name, "missing")
        with self.assertRaises(ValueError):
            drive_cone_layout("bend", "paired")

    @unittest.skipIf(Usd is None, "OpenUSD unavailable")
    def test_composed_stages_match_the_scoring_survey(self):
        for layout in ("authored", "paired"):
            with self.subTest(layout=layout):
                stage = Usd.Stage.Open(str(course_scene("classroom-handover", layout)))
                cones = get_course("classroom-handover", layout).cones
                children = stage.GetPrimAtPath("/World/Cones").GetChildren()
                positions = {p.GetName(): tuple(p.GetAttribute("xformOp:translate").Get()) for p in children}
                self.assertEqual(positions, {c.id: (c.x, c.y, 0.) for c in cones})
                self.assertTrue(stage.GetPrimAtPath("/World/Robot/front_camera_mount"))

    def test_finish_before_later_departure_and_stall_by_elapsed_captures(self):
        from classroom_handover import score
        course = get_course("classroom-handover", "paired")
        def row(i, pose, speed):
            return dict(sequence=i+1, simulation_time_s=i/10, truth_xy_yaw=pose,
                        command=dict(speed_m_per_s=speed))
        rows = [row(i, course.pose(i*.1), 1.) for i in range(116)]
        rows.append(row(116, (0., 10., 0.), 0.))
        report, offsets = score(course, rows, 10)
        self.assertEqual(report["outcome"], "finish")
        self.assertEqual(report["scored_through_sequence"], 115)
        self.assertEqual(len(offsets), 115)
        for fps in (5, 10):
            stopped = [row(i, (0., 0., 0.), 0.) for i in range(7*fps+2)]
            report, _ = score(course, stopped, fps)
            self.assertEqual((report["outcome"], report["scored_through_sequence"]), ("stalled", 7*fps))
        report, _ = score(course, [row(0, (0., 0., 0.), 0.), row(1, (0., 2., 0.), 1.)], 10)
        self.assertEqual((report["outcome"], report["scored_through_sequence"]), ("departure", 2))

if __name__ == "__main__":
    unittest.main()
