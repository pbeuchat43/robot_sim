# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import math
from types import SimpleNamespace
import unittest

from evaluate import footprint_clearance, follows_command, score_speed_trial, speed_trial_outcome
from plant import Actuators, Pose, step
from test_verify_policy import driving_row
from verify_policy import validate_decision


class SpeedEvaluation(unittest.TestCase):
    def test_limited_replay_matches_motion_and_actuator_state(self):
        a = {"command":{"speed_m_per_s":7., "steering_rad":.43}, "truth_xy_yaw":[0.,.12,.2],
             "plant":Actuators(5.,-.05).telemetry("limited"), "simulation_time_s":0.}
        pose,state = step(Pose(*a["truth_xy_yaw"]),Actuators(5.,-.05),7.,.43,1/12,"limited")
        b = {"truth_xy_yaw":[pose.x,pose.y,pose.yaw],"plant":state.telemetry("limited"),"simulation_time_s":1/12}
        self.assertTrue(follows_command(a,b,12,"limited"))
        b["plant"]["curvature_m_inv"] += .1
        self.assertFalse(follows_command(a,b,12,"limited"))

    def test_between_capture_cone_contact_and_strict_lap_cutoff(self):
        road = SimpleNamespace(project=lambda x,y:(x,y))
        course = SimpleNamespace(length_m=50.,cones=[SimpleNamespace(x=0.,y=0.,id="R1")])
        checks = dict.fromkeys(("complete","generation","motion_from_commands","steering_from_cones",
                                "boundary_history","speed_bound","stopped_on_missing_input"),True)
        def row(i,x):
            return {"sequence":i,"simulation_time_s":(i-1)/12,"truth_xy_yaw":[x,0.,0.],
                    "plant":{"speed_m_per_s":9.,"steering_rad":0.}, "command":{"speed_m_per_s":9.,"steering_rad":0.},
                    "policy":{"path_mode":"bilateral_delaunay"}}
        rows = [row(1,-.375),row(2,.375)]
        for r in rows:
            self.assertGreater(footprint_clearance(r["truth_xy_yaw"],road,course.cones)[2],0)
        for cutoff,outcome in [(None,"left_course"),(.002,"completed_lap")]:
            crossing = {"simulation_time_s":cutoff} if cutoff else None
            report = {"course_completion":{"lap_crossing":crossing},"trailing_stop_frames":0,"checks":checks.copy()}
            score_speed_trial(report, rows, len(rows),12,course,road,9.,False)
            self.assertEqual(report["trial_outcome"],outcome)
            if cutoff is None:
                self.assertEqual(report["first_departure"]["sample"],"plant_substep")
                self.assertEqual(report["first_departure"]["kind"],"cone_flange")
                self.assertIsNone(report["speed_trial"]["first_boundary_exit"])

    def test_conservative_warning_is_not_observed_departure(self):
        road = SimpleNamespace(project=lambda x,y:(x,y))
        cones = [SimpleNamespace(x=0.,y=2.,id="R1")]
        measured, bound, cone, _ = footprint_clearance((0.,.4547,0.), road, cones)
        self.assertGreater(measured,0.)
        self.assertLess(bound,0.)
        view = dict(first_departure=None,certified_lane_margin_m=bound,certified_cone_clearance_m=cone,
                    lap_completed=False,settled_stop=True)
        keys = ("complete","generation","motion_from_commands","steering_from_cones",
                "boundary_history","speed_bound","stopped_on_missing_input")
        checks = dict.fromkeys(keys,True)
        self.assertEqual(speed_trial_outcome(view,checks),"clearance_unresolved")
        view["certified_lane_margin_m"] = .1
        self.assertEqual(speed_trial_outcome(view,checks),"safe_stop")
        view["settled_stop"] = False
        self.assertEqual(speed_trial_outcome(view,checks),"incomplete")

    def test_independent_adaptive_speed_and_target(self):
        row = driving_row()
        p = row["policy"]
        dt = 1/12
        velocity = .4
        lookahead = .75+.38*velocity
        cap = velocity+1.5*dt
        row["vo"]["delta"] = [velocity*dt,0.,0.]
        row["command"]["speed_m_per_s"] = cap
        p.update(adaptive=True,cruise_speed_m_per_s=3.,speed_m_per_s=cap,control_dt_s=dt,
                 target=[lookahead-.16,0.],lookahead_m=lookahead,vo_speed_m_per_s=velocity,
                 path_length_m=1.46,preview_curvature_per_m=0.,pursuit_curvature_per_m=0.,
                 curve_speed_limit_m_per_s=math.sqrt(1000),horizon_speed_limit_m_per_s=math.sqrt(3.2*.91),
                 accel_speed_limit_m_per_s=cap)
        self.assertTrue(validate_decision(row,3.,True,dt))
        p["curve_speed_limit_m_per_s"]=1.1
        self.assertFalse(validate_decision(row,3.,True,dt))


if __name__=="__main__":
    unittest.main()
