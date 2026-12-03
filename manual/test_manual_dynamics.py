# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "autonomy"))
from plant import Pose, WHEELBASE_M, arc
from test_imu import body, sensor
import imu


class ManualDynamicsTests(unittest.TestCase):
    def test_front_tread_travel_tracks_acceleration_braking_and_parking(self):
        from manual_dynamics import MotionState, step_motion

        for grip in (.8, 1.):
            pose, state = Pose(0., 0., 0.), MotionState()
            for speed, steer, dt in ((1., 0., .5), (1., 0., .3), (0., 0., 1.), (0., .45, .5)):
                pose, state = step_motion(pose, state, speed, steer, dt, grip)
                self.assertAlmostEqual(state.front_left_travel_m, pose.x)
                self.assertAlmostEqual(state.front_right_travel_m, pose.x)
            self.assertEqual(state.speed_m_per_s, 0.)
            self.assertAlmostEqual(state.steering_rad, .45)

    def test_outer_front_tire_rolls_farther_on_a_constant_radius_turn(self):
        from manual_dynamics import MotionState, step_motion

        # One metre of rear-axle travel at a 1 m turn radius turns the chassis one radian.
        steer = math.atan(.320)
        for sign in (-1, 1):
            pose, state = step_motion(Pose(.5, -.3, 1.2), MotionState(1., sign * steer),
                                      1., sign * steer, 1., 1.)
            self.assertAlmostEqual(pose.yaw, 1.2 + sign)
            center_travel = math.hypot(1., .320)
            half_difference = sign * .1225 * math.cos(steer)
            self.assertAlmostEqual(state.front_left_travel_m, center_travel - half_difference, places=5)
            self.assertAlmostEqual(state.front_right_travel_m, center_travel + half_difference, places=5)

    def test_linked_turn_limit_is_where_the_rear_axle_first_runs_out_of_grip(self):
        from manual_dynamics import corner_accel_limit, REAR_LATERAL_GRIP, tire_impulse, traction_limit

        for grip, expected in ((0., .8), (.5, 2.56), (.8, 7.84)):
            limit = corner_accel_limit(grip)
            self.assertAlmostEqual(limit, expected)
            # In a balanced turn each axle supplies half the lateral acceleration.
            _, rear = tire_impulse(0., limit*.5, traction_limit(grip)*.5, REAR_LATERAL_GRIP)
            self.assertAlmostEqual(2*rear, limit)
            _, clipped = tire_impulse(0., limit*.55, traction_limit(grip)*.5, REAR_LATERAL_GRIP)
            self.assertAlmostEqual(2*clipped, limit)
        self.assertEqual(corner_accel_limit(1.), math.inf)

    def test_high_grip_matches_a_kinematic_arc_at_full_speed(self):
        from manual_dynamics import MotionState, step_motion
        start = Pose(.2, -.5, .4)
        curvature = math.tan(.3)/WHEELBASE_M
        expected = arc(start, 2.5, curvature)
        actual, state = step_motion(start, MotionState(5., .3), 5., .3, .5, 1.)
        self.assertLess(math.dist((actual.x,actual.y,actual.yaw), (expected.x,expected.y,expected.yaw)),1e-11)
        self.assertEqual(state.rear_lateral_m_per_s, 0.)
        self.assertAlmostEqual(state.yaw_rate_rad_per_s, 5.*curvature)

    def test_low_grip_preserves_world_momentum_and_can_recover_after_turn(self):
        from manual_dynamics import MotionState, step_motion
        start, moving = Pose(0.,0.,0.), MotionState(5.,0.)
        left, state = step_motion(start,moving,5.,.45,.65,0.)
        right, other = step_motion(start,moving,5.,-.45,.65,0.)
        self.assertGreater(abs(state.rear_lateral_m_per_s), .1)
        self.assertGreater(left.yaw, .1)
        self.assertAlmostEqual(right.y,-left.y)
        self.assertAlmostEqual(other.yaw_rate_rad_per_s,-state.yaw_rate_rad_per_s)
        # Even with the wheel turned, 1 m/s² of total tire force cannot
        # deflect the midpoint more than half a*t² from the original straight.
        self.assertLessEqual(math.hypot(left.x-5.*.65,left.y), .5*.65**2 + 1e-9)
        _,recovered = step_motion(left,state,0.,0.,8.,0.)
        self.assertEqual((recovered.speed_m_per_s,recovered.lateral_m_per_s,recovered.yaw_rate_rad_per_s), (0.,0.,0.))

    def test_straight_braking_and_grip_change_are_dissipative(self):
        from manual_dynamics import MotionState, step_motion
        x0 = Pose(0.,0.,0.)
        low, slow = step_motion(x0, MotionState(5.,0.),0.,0.,1.,0.)
        nominal, normal = step_motion(x0, MotionState(5.,0.),0.,0.,1.,.5)
        self.assertAlmostEqual(low.x,4.5)
        self.assertAlmostEqual(slow.speed_m_per_s,4.)
        self.assertAlmostEqual(nominal.x,3.5)
        self.assertAlmostEqual(normal.speed_m_per_s,2.)
        rest,stopped = step_motion(low,slow,0.,0.,6.,1.)
        parked,_ = step_motion(rest,stopped,0.,.45,1.,.5)
        self.assertEqual(parked, rest)

    def test_reverse_after_a_forward_turn_brakes_and_changes_direction(self):
        from manual_dynamics import MotionState, step_motion

        pose,state = step_motion(Pose(0.,0.,0.), MotionState(), 2.,.45,3.,.8)
        self.assertGreater(state.speed_m_per_s,1.)
        pose,state = step_motion(pose,state,-1.,.45,3.,.8)
        self.assertLess(state.speed_m_per_s,-.9)

    def test_reverse_accelerates_and_brakes_symmetrically_and_steers_backwards(self):
        from manual_dynamics import MotionState, step_motion
        for grip in (.8, 1.):
            for sign in (-1., 1.):
                with self.subTest(grip=grip, sign=sign):
                    start = Pose(0., 0., 0.)
                    pose, state = step_motion(start, MotionState(), sign*2., 0., .4, grip)
                    self.assertAlmostEqual(state.speed_m_per_s, sign)
                    self.assertAlmostEqual(state.front_left_travel_m, sign*.2)
                    _, slowed = step_motion(pose, state, 0., 0., .1, grip)
                    self.assertAlmostEqual(slowed.speed_m_per_s, sign*.7)
                    turned, _ = step_motion(pose, state, sign, .2, .3, grip)
                    self.assertGreater(sign*turned.yaw, 0.)

    def test_sliding_imu_captures_lateral_acceleration_and_actual_angular_velocity(self):
        from manual_dynamics import sample_imu
        model = sensor(rate_hz=200)
        model.stationary_preroll()
        start = imu.INITIAL_IMAGE_NS
        # Known rigid-body motion: leftward speed falls 50 mm/s in 50 ms with
        # no forward or angular motion. The IMU should see the lateral deceleration.
        trace = [(0.,0.,0.,1.,0.),(.05,0.,0.,.95,0.)]
        samples = sample_imu(model,trace,start,start+50_000_000)
        self.assertEqual(len(samples),10)
        # The model's preceding sample came from stationary preroll. All
        # following samples have both endpoints on the prescribed trajectory.
        for row in samples[1:]:
            self.assertAlmostEqual(body(row["specific_force_m_per_s2"])[1], -1., places=7)
            self.assertEqual(row["angular_velocity_rad_per_s"],[0.,0.,0.])


if __name__ == "__main__":
    unittest.main()
