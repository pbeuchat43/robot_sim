# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import io
import math
import unittest

from plant import Actuators, Pose, step
from render_drive import read_command


class PlantTests(unittest.TestCase):
    def test_accelerate_from_rest_brake_and_hold_zero(self):
        start = Pose(-.2, .3, .4)
        pose, state = step(start, Actuators(), 10., 0., 1., "limited")
        self.assertAlmostEqual(state.speed_m_per_s, 2.5)
        distance = 1.25
        self.assertAlmostEqual(pose.x, start.x + distance*math.cos(start.yaw))
        self.assertAlmostEqual(pose.y, start.y + distance*math.sin(start.yaw))
        self.assertEqual(pose.yaw, start.yaw)
        before_brake = pose
        pose, state = step(pose, state, 0., 0., .5, "limited")
        self.assertAlmostEqual(state.speed_m_per_s, 1.)
        self.assertAlmostEqual(math.dist((pose.x,pose.y),(before_brake.x,before_brake.y)), .875)
        pose, state = step(pose, state, 0., 0., 1., "limited")
        self.assertEqual(state.speed_m_per_s, 0.)
        self.assertEqual(step(pose, state, 0., 0., .5, "limited"), (pose,state))

    def test_steering_slew_and_lateral_cap_are_independent(self):
        base = Pose(.16,0,0)  # rear axle is the origin
        for sign in (-1,1):
            pose, state = step(base, Actuators(), 0., sign*.55, .1, "limited")
            self.assertEqual(pose,base)
            self.assertAlmostEqual(state.steering_rad, sign*.30)
            self.assertEqual(state.telemetry("limited")["lateral_accel_m_per_s2"],0.)
            # At constant 5 m/s the requested radius is inside the traction limit.
            pose, state = step(base, Actuators(5., sign*.5), 5., sign*.5, .4, "limited")
            k = sign*3.2/25.
            self.assertAlmostEqual(state.steering_rad, sign*.5)
            self.assertAlmostEqual(state.telemetry("limited")["curvature_m_inv"], k)
            self.assertAlmostEqual(state.telemetry("limited")["lateral_accel_m_per_s2"], sign*3.2)
            self.assertAlmostEqual(pose.yaw, k*2.)
            self.assertAlmostEqual(pose.x-.16*math.cos(pose.yaw), math.sin(pose.yaw)/k)
            self.assertAlmostEqual(pose.y-.16*math.sin(pose.yaw), (1.-math.cos(pose.yaw))/k)

    def test_constant_command_composes_at_substep_boundaries_and_ideal_is_unchanged(self):
        base, state = Pose(0,.12,-.2), Actuators()
        full, endpoint = step(base, state, 9., -.35, 1., "limited")
        piece = base
        for _ in range(20):
            piece, state = step(piece, state, 9., -.35, .05, "limited")
        for a,b in zip((full.x,full.y,full.yaw),(piece.x,piece.y,piece.yaw)):
            self.assertAlmostEqual(a,b)
        self.assertEqual(endpoint,state)
        pose, ideal = step(Pose(0,0,0), Actuators(), 5., .5, .05, "ideal")
        self.assertEqual(ideal,Actuators(5.,.5))
        self.assertAlmostEqual(pose.yaw, .25*math.tan(.5)/.320)
        self.assertGreater(ideal.telemetry("ideal")["lateral_accel_m_per_s2"], 3.2)
        for value, accepted in ((10.,True),(10.01,False)):
            wire=io.BytesIO(f'{{"sequence":1,"speed_m_per_s":{value},"steering_rad":0}}\n'.encode())
            if accepted:
                self.assertEqual(read_command(wire,1)[0],10.)
            else:
                with self.assertRaises(ValueError):
                    read_command(wire,1)


if __name__ == "__main__":
    unittest.main()
