# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import render_drive
import run
from variable_s import SReference, evaluate_variable_s


class VariableSDrive(unittest.TestCase):
    def test_fixed_search_verifies_renderer_receipts_from_the_run_directory(self):
        name, fps = "variable-s-clean", 10
        cfg = dict(odometry="off", camera_model="generic", speed_m_per_s=.5, adaptive=False,
                   plant="ideal", pan_rule="fixed", pan_enabled=True)
        rows, receipts = [], []
        for i in (1, 2):
            elapsed = (i-1)*100_000_000
            stamp = elapsed+2_000_000_000
            schedule = dict(source_sequence=i, capture_sim_ns=elapsed, apply_sim_ns=elapsed,
                            speed_m_per_s=0., steering_rad=0.)
            rows.append(dict(sequence=i, odometry_mode="off", truth_xy_yaw=[.16, 0., 0.],
                simulation_time_s=(i-1)/fps, detector_matched=True, input_fresh=True,
                vo=dict(backend="disabled", valid=False, reason="odometry_disabled", delta=None),
                policy=dict(state="stopped", reason="no_cones", path_mode="none", cone_estimates=[], path=[],
                            ego_compensation=False, vo_speed_m_per_s=None, speed_m_per_s=0., steering_rad=0.),
                command=dict(sequence=i, speed_m_per_s=0., steering_rad=0., pan_command=0.),
                command_schedule=schedule, applied_commands=[rows[0]["command_schedule"]] if rows else [],
                active_command_sequence=i-1, pending_command_count=0, stereo_timestamp_ns=stamp,
                pan=dict(rule="fixed", command=0., estimated_angle_rad=0.)))
            receipts.append(dict(sequence=i, stereo_timestamp_ns=stamp, apply_stereo_ns=stamp,
                                 pan_command=0., pan_angle_rad=0.))
        with TemporaryDirectory() as tmp:
            folder = Path(tmp)
            (folder/"setup.json").write_text(json.dumps(dict(settings=cfg, policy_sha256="test")))
            truth_path = folder/"pan-truth.jsonl"
            truth_path.write_text("".join(json.dumps(r)+"\n" for r in receipts))
            def score():
                return evaluate_variable_s(folder, len(rows), fps, name, rows=rows, write_result=False)
            verified = score()
            self.assertTrue(verified["checks"]["odometry_inputs"], verified["odometry_input_evidence"])
            self.assertEqual(verified["odometry_input_evidence"]["pan"]["renderer_exposures"], 2)
            truth_path.unlink()
            self.assertFalse(score()["checks"]["odometry_inputs"])

    def test_launcher_selects_matching_scene_and_body_pose(self):
        for name in ("variable-s-clean", "variable-s-regular"):
            self.assertIn(name, run.DRIVE_COURSES)
            scene = render_drive.course_scene(name)
            self.assertTrue(scene.is_file())
            self.assertEqual(scene.stem, name.replace("variable-s-", "variable_width_s_"))
            x,y,yaw = run.start_pose(name, None, 0., 0.)
            self.assertAlmostEqual(x, 17.81967206)
            self.assertAlmostEqual(y, 6.24164838)
            self.assertAlmostEqual(yaw, -.85274781)
            x,y,yaw = run.start_pose(name, 0., 0., 0.)
            self.assertAlmostEqual(x, .16*math.cos(yaw))
            self.assertAlmostEqual(y, .16*math.sin(yaw))
        self.assertEqual(run.start_pose("circuit", None, .2, .1), (0., .2, .1))

    def test_validates_physical_rows_independently_of_policy_side_labels(self):
        survey=SReference("variable-s-clean")
        left=[c["xy"] for c in survey.cones if c["row"].startswith("left ")]
        right=[c["xy"] for c in survey.cones if c["row"].startswith("right ")]
        policy=dict(path_mode="bilateral_delaunay",
                    cone_estimates=[{"cone_id":i,"xy":p} for i,p in enumerate([left[0],left[1],right[0],[-10.,-10.]])],
                    gate_cone_ids=[[0,1],[0,2],[1,3]])
        self.assertEqual(survey.cross_row_gates(dict(truth_xy_yaw=[0.,0.,0.],policy=policy)),1)
        self.assertAlmostEqual(survey.left_row_distance(*left[0]),0.)

if __name__ == "__main__":
    unittest.main()
