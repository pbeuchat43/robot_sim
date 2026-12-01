# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from courses import SEEDS, get_course
from evaluate import SurveyProjection, course_progress, evaluate


def samples(course, distances):
    rows = []
    for i, distance in enumerate(distances):
        x, y, yaw = course.pose(distance)
        tangent_change = math.remainder(course.pose(distance+.005)[2]-yaw, math.tau)
        rows.append(dict(sequence=i+1, simulation_time_s=i*.1, truth_xy_yaw=[x,y,yaw],
                         command={"speed_m_per_s":.5, "steering_rad":math.atan(.320*tangent_change/.005)}))
    return rows


def progress(course, rows):
    survey = SurveyProjection(course)
    stations = [survey.project(*row["truth_xy_yaw"][:2])[0] for row in rows]
    return course_progress(course, rows, stations)


class CourseEvaluation(unittest.TestCase):
    def test_project_lateral_station_on_every_segment(self):
        for name in SEEDS:
            course = get_course(name)
            projection = SurveyProjection(course)
            for i in range(1, 100):
                station = i*course.length_m/100
                x, y, yaw = course.pose(station)
                for left in (-.34, .31):
                    projected = projection.project(x-left*math.sin(yaw), y+left*math.cos(yaw))
                    self.assertAlmostEqual(projected[0], station)
                    self.assertAlmostEqual(projected[1], left)

    def test_s_bend_needs_both_turns_and_exit(self):
        course = get_course("s-bend")
        rows = samples(course, [i*.05 for i in range(230)])
        checks, detail = progress(course, rows)
        self.assertTrue(all(checks.values()), detail)
        self.assertEqual([leg["direction"] for leg in detail["turns"]], ["left", "right"])
        self.assertFalse(progress(course, rows[:175])[0]["ordered_course_gates"])
        for row in rows:
            row["command"]["steering_rad"] = abs(row["command"]["steering_rad"])
        self.assertFalse(progress(course, rows)[0]["opposing_turns"])

    def test_lap_requires_forward_crossing_after_ordered_sectors(self):
        for name in ("circuit", "technical", "technical-scaled"):
            course = get_course(name)
            rows = samples(course, [i*.05 for i in range(math.ceil(course.length_m/.05)+3)])
            checks, detail = progress(course, rows)
            self.assertTrue(all(checks.values()), detail)
            self.assertEqual(len(detail["gates"]), 7)
            self.assertAlmostEqual(detail["lap_crossing"]["simulation_time_s"], course.length_m/.5, places=3)
            self.assertFalse(progress(course, rows[:-4])[0]["forward_lap_crossing"])
            # Reappearing at the origin after half a lap does not complete the sectors.
            shortcut = rows[:len(rows)//2] + rows[-4:]
            self.assertFalse(progress(course, shortcut)[0]["ordered_course_gates"])
            # Skipping most of each sector with a single fabricated displacement violates continuity.
            jumps = [rows[0]] + [rows[math.ceil(len(rows)*i/8)] for i in range(1,8)] + rows[-4:]
            for i, row in enumerate(jumps):
                row["simulation_time_s"] = i*.1
            self.assertFalse(progress(course, jumps)[0]["continuous_survey_progress"])

    def test_parked_at_start_fails_integrated_evaluation(self):
        with TemporaryDirectory() as scratch:
            folder = Path(scratch)
            rows = []
            for i in range(4):
                rows.append(dict(sequence=i+1, generation="test", acquisition_ns=(i+1)*100_000_000,
                                 simulation_time_s=i/10, truth_xy_yaw=[0.,0.,0.], detector_matched=True,
                                 command={"speed_m_per_s":0., "steering_rad":0.},
                                 vo={"valid":i>0,"delta":[0.,0.,0.]},
                                 policy={"cone_estimates":[],"state":"stopped","reason":"test","target":None,"path":[],
                                         "gate_cone_ids":[],"speed_m_per_s":0.,"steering_rad":0.}))
            (folder/"frames.jsonl").write_text("".join(json.dumps(r)+"\n" for r in rows))
            report = evaluate(folder, 4, 10, "circuit")
            self.assertTrue(report["checks"]["motion_from_commands"])
            self.assertFalse(report["passed"])
            self.assertFalse(report["checks"]["forward_lap_crossing"])
            self.assertEqual(report["course_completion"]["gates"], [])


if __name__ == "__main__":
    unittest.main()
