# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Same-course manual restart with hand-authored, stationary chassis observations."""
import math
import unittest

from command_output import finalize_command
from pan_policy import PanPolicy
from pan_servo import PAN_PIVOT_M, PanServo
from policy import Policy


def replay_from_start(observations):
    """Each manual launch starts new planner, pan policy and command-only servo state."""
    planner = Policy(speed_m_per_s=1., adaptive=False, offset_mode="remembered")
    pan = PanPolicy("pursuit-preview")
    servo = PanServo()
    motion = {"valid": True, "delta": (0., 0., 0.)}
    for sequence, points in enumerate(observations, 1):
        exposure_ns = sequence * 125_000_000
        decision = planner.step(motion["delta"], points, dt=.125)
        output = finalize_command(
            sequence, decision, motion, odometry_mode="vio", detector_age_ns=lambda: 0,
            max_age_ns=500_000_000, pan=pan, pan_inputs=dict(
                dt_s=.125, pan_rad=servo.angle_at(exposure_ns), rgb_half_fov_rad=math.radians(40),
                pivot_xy=PAN_PIVOT_M[:2], ego_delta=motion["delta"]))
        pan = output.pan
        servo.submit(exposure_ns, output.command["pan_command"])
        yield decision, output.command


class PolicyRestartReplay(unittest.TestCase):
    def test_same_course_restart_uses_nominal_offset_until_width_is_measured_again(self):
        # A 1.60 m straight with different spacing on each side. Keeping only the
        # left row on both sides of the restart isolates the effect of session memory.
        left = [(.40 + .55*i, .80) for i in range(7)]
        right = [(.52 + .86*i, -.80) for i in range(5)]
        first_run = list(replay_from_start([left + right]*4 + [left]*4))
        self.assertEqual(first_run[0][0]["path_mode"], "bilateral_delaunay")
        last, command = first_run[-1]
        self.assertEqual(last["path_mode"], "single_boundary")
        self.assertAlmostEqual(last["remembered_width_m"], 1.60)
        self.assertAlmostEqual(last["boundary_offset_m"], .80)
        self.assertGreater(len(last["cone_estimates"]), len(left))
        self.assertGreater(command["speed_m_per_s"], 0.)
        self.assertAlmostEqual(command["steering_rad"], 0.)
        self.assertAlmostEqual(command["pan_command"], 0.)

        (first, stopped), (confirmed, driving) = replay_from_start([left, left])
        self.assertIsNone(first["remembered_width_m"])
        self.assertEqual(len(first["cone_estimates"]), len(left))
        self.assertTrue(all(cone_estimate["observation_count"] == 1 for cone_estimate in first["cone_estimates"]))
        self.assertEqual((stopped["speed_m_per_s"], stopped["steering_rad"]), (0., 0.))
        self.assertEqual(confirmed["path_mode"], "single_boundary")
        self.assertIsNone(confirmed["remembered_width_m"])
        self.assertAlmostEqual(confirmed["boundary_offset_m"], .60)
        # Width is unknown again. The new target sits 0.20 m left of the
        # chassis, on the 1 m pursuit circle of a 0.32 m wheelbase car.
        self.assertAlmostEqual(confirmed["target"][1], .20)
        self.assertAlmostEqual(driving["steering_rad"], math.atan(2 * .32 * .20))
        self.assertGreater(driving["speed_m_per_s"], 0.)
        self.assertGreater(driving["pan_command"], 0.)


if __name__ == "__main__":
    unittest.main()
