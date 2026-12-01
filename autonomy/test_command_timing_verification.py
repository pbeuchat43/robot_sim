# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import unittest

import evaluate
from plant import Actuators, Pose, step


def recording():
    rows = []
    for i, (capture, speed, x) in enumerate([
        (0, 1., 0.), (33_333_333, 2., 0.), (66_666_667, 0., 1/60),
        (100_000_000, 0., 1/15)
    ], 1):
        command = dict(sequence=i, speed_m_per_s=speed, steering_rad=0.)
        schedule = dict(source_sequence=i, capture_sim_ns=capture, apply_sim_ns=capture+50_000_000,
                        speed_m_per_s=speed, steering_rad=0.)
        rows.append(dict(sequence=i, simulation_time_s=(i-1)/30, truth_xy_yaw=[x,0.,0.],
                         command=command, command_schedule=schedule,
                         applied_commands=[rows[i-3]["command_schedule"].copy()] if i >= 3 else [],
                         active_command_sequence=max(0,i-2), pending_command_count=min(i-1,1)))
    return rows


class CommandTimingVerification(unittest.TestCase):
    def test_repeated_target_does_not_refine_the_grid_while_actuators_are_slewing(self):
        target = dict(speed_m_per_s=.04,steering_rad=.05)
        a = dict(command=target, truth_xy_yaw=[0.,0.,0.],simulation_time_s=0.,
                 plant=Actuators().telemetry("limited"),
                 _applied_segments=[(0.,1/60,dict(target,sequence=1)),(1/60,1/30,dict(target,sequence=2))])
        pose, state = step(Pose(0.,0.,0.),Actuators(),.04,.05,1/30,"limited")
        b = dict(truth_xy_yaw=[pose.x,pose.y,pose.yaw],simulation_time_s=1/30,plant=state.telemetry("limited"))
        self.assertTrue(evaluate.follows_command(a,b,30,"limited"))

    def test_independent_replay_of_targets_that_change_mid_frame(self):
        rows = recording()
        ok, evidence = evaluate.audit_command_timing(rows, 30, 50)
        self.assertTrue(ok, evidence)
        self.assertEqual((evidence["applied_count"],evidence["pending_at_end"]), (2,2))
        for a,b in zip(rows,rows[1:]):
            self.assertTrue(evaluate.follows_command(a,b,30), a["sequence"])
        rows[2]["truth_xy_yaw"][0] = 1/30
        self.assertFalse(evaluate.follows_command(rows[1],rows[2],30))

    def test_rejects_an_early_or_missing_application_or_wrong_target(self):
        for change in ("early", "missing", "wrong_target", "pending", "active", "missing_schedule"):
            with self.subTest(change=change):
                rows = recording()
                if change == "early":
                    rows[2]["applied_commands"][0]["apply_sim_ns"] -= 1
                elif change == "missing":
                    rows[2]["applied_commands"] = []
                elif change == "wrong_target":
                    rows[2]["applied_commands"][0]["speed_m_per_s"] = 2.
                elif change == "pending":
                    rows[2]["pending_command_count"] += 1
                elif change == "active":
                    rows[2]["active_command_sequence"] = 2
                else:
                    del rows[-1]["command_schedule"]
                ok, evidence = evaluate.audit_command_timing(rows,30,50)
                self.assertFalse(ok)
                self.assertIn("error",evidence)
