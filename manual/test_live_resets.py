# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from render import Command, MotionState, PaceBody, PaceCar, Pose, WallVehicle, imu, read_command


class LiveResets(unittest.TestCase):
    def setUp(self):
        self.start = 20_000_000_000
        self.pace = PaceCar("technical-scaled")
        self.car = WallVehicle(self.start, Pose(0., 0., 0.), pace=self.pace)

    def send(self, seconds, speed, steer=0., **updates):
        stamp = self.start + round(seconds*1e9)
        self.car.apply(stamp, Command(stamp, speed, steer, **updates))

    def test_home_is_idempotent_and_requires_a_fresh_trigger(self):
        self.send(0., 2., .3)
        self.send(.2, 2., .3)
        self.assertGreater(self.car.pose.x, 0.)
        self.send(.3, 2., .3, reset_car_id=1)
        self.send(.4, 2., .3, reset_car_id=1)
        self.assertEqual(self.car.pose, Pose(0.,0.,0.))
        self.assertEqual(self.car.actuators, MotionState())
        self.assertFalse(self.car.pace_started)
        self.assertEqual(self.pace.pose, Pose(2.,0.,0.))
        self.send(.5, 0., reset_car_id=1)
        self.send(.6, 2., reset_car_id=1)
        self.send(.7, 2., reset_car_id=1)
        self.assertGreater(self.car.pose.x, 0.)
        self.assertGreater(self.pace.distance_m, 0.)
        self.send(.8, 2., reset_car_id=2)
        self.assertEqual(self.car.pose, Pose(0.,0.,0.))
        self.assertEqual(self.car.pace_snapshot()[1]["manual_reset_epoch"], 2)

    def test_pace_reset_preserves_chassis_state_and_waits_through_held_throttle(self):
        self.send(0., 2.)
        self.send(.2, 2.)
        self.send(.3, 2., reset_pace_id=1)
        drop = self.pace.station_m
        self.assertAlmostEqual(drop, self.car.pose.x + 2.)
        before = self.car.pose.x
        self.send(.45, 2., reset_pace_id=1)
        self.assertGreater(self.car.pose.x, before)
        self.assertEqual(self.pace.station_m, drop)
        self.send(.5, 0., reset_pace_id=1)
        self.send(.6, 1., reset_pace_id=1)
        self.send(.7, 1., reset_pace_id=1)
        self.assertGreater(self.pace.station_m, drop)

    def test_changing_the_limit_or_brake_with_a_held_trigger_does_not_rearm(self):
        self.send(0., 2., throttle_pressed=True)
        self.send(.1, 0., reset_car_id=1, throttle_pressed=True)
        self.send(.2, 2., reset_car_id=1, throttle_pressed=True)
        self.car.advance(self.start+250_000_000)
        self.assertFalse(self.car.pace_started)
        self.assertEqual(self.car.pose, Pose(0.,0.,0.))
        self.send(.3, 0., reset_car_id=1, throttle_pressed=False)
        self.send(.4, 2., reset_car_id=1, throttle_pressed=True)
        self.assertTrue(self.car.pace_started)

    def test_solo_can_add_remove_and_readd_without_resetting_driver(self):
        car = self.car = WallVehicle(self.start, Pose(2.,.5,math.pi/2), pace=self.pace, pace_enabled=False)
        self.assertIsNone(car.pace_snapshot()[1]["pace_reference"])
        self.send(0., 0., pace_enabled=True)
        self.assertEqual(car.pace_snapshot()[1]["pace_enabled"], True)
        ref = car.pace_snapshot()[1]["pace_reference"]
        self.assertAlmostEqual(ref["xy"][0], -.5)
        self.assertAlmostEqual(ref["xy"][1], -2.)
        self.assertAlmostEqual(ref["yaw_rad"], -math.pi/2)
        self.send(.1, 1., pace_enabled=True)
        self.send(.2, 1., pace_enabled=False)
        self.assertIsNone(car.pace_snapshot()[0])
        self.assertIsNone(car.pace_snapshot()[1]["pace_reference"])
        self.send(.3, 1., pace_enabled=True)
        self.send(.4, 1., pace_enabled=True)
        self.assertFalse(car.pace_started)
        self.assertEqual(self.pace.speed_m_per_s, 0.)
        self.assertGreater(car.pose.y, .5)

    def test_ahead_projects_onto_arc_wraps_on_circuit_and_clamps_at_open_end(self):
        for name, station in (("technical-scaled",8.5), ("circuit",-1.), ("s-bend",-1.)):
            pace = PaceCar(name)
            road = pace.course
            station = station if station >= 0. else road.length_m+station
            x,y,h = road.pose(station)
            pace.reset_ahead(Pose(x-.24*math.sin(h), y+.24*math.cos(h),h))
            expect = (station+2.) % road.length_m if road.closed else min(station+2., road.length_m)
            self.assertAlmostEqual(pace.station_m, expect, places=8)
            self.assertEqual(pace.speed_m_per_s, 0.)

    def test_home_clears_old_imu_motion_and_preserves_monotonic_sampling(self):
        sensor = imu.CameraIMU(imu.profile(), ((1.,0.,0.),(0.,1.,0.),(0.,0.,1.)), (0.,0.,0.), .065)
        self.car = WallVehicle(self.start, Pose(0.,0.,0.), sensor, self.pace)
        self.send(0., 2., .3)
        self.send(.2, 2., .3)
        old = self.car.take_samples()[-1]["timestamp_ns"]
        self.send(.3, 2., .3, reset_car_id=1)
        self.car.advance(self.start+350_000_000)
        samples = self.car.take_samples()
        self.assertGreater(samples[0]["timestamp_ns"], old)
        self.assertGreater(samples[0]["timestamp_ns"], self.car.stereo_stamp(self.start+300_000_000))
        self.assertLess(max(math.hypot(*s["angular_velocity_rad_per_s"]) for s in samples), .1)
        self.assertLess(max(abs(math.hypot(*s["specific_force_m_per_s2"]) - 9.81) for s in samples), 1.)

    def test_invalid_reset_fields_cannot_turn_into_driving_commands(self):
        data = dict(stamp_ns=1, speed_m_per_s=0., steering_rad=0.)
        with TemporaryDirectory() as tmp:
            p = Path(tmp)/"command.json"
            for change in ({"reset_car_id":-1},{"reset_pace_id":True},{"pace_enabled":0}):
                p.write_text(json.dumps(dict(data, **change)))
                self.assertIsNone(read_command(p))

    def test_usd_body_can_be_added_and_removed_after_solo_start(self):
        try:
            from pxr import Usd, UsdGeom
        except ImportError:
            self.skipTest("requires OpenUSD")
        stage = Usd.Stage.CreateInMemory()
        body = PaceBody(stage)
        body.update(None)
        self.assertFalse(stage.GetPrimAtPath("/World/PaceCar"))
        for pose in (Pose(2.,0.,0.), None, Pose(3.,1.,.2)):
            body.update(pose)
            prim = stage.GetPrimAtPath("/World/PaceCar")
            self.assertEqual(UsdGeom.Imageable(prim).ComputeVisibility() != UsdGeom.Tokens.invisible, pose is not None)
            if pose:
                position = UsdGeom.XformCache().GetLocalToWorldTransform(prim).ExtractTranslation()
                self.assertEqual(tuple(position), (pose.x,pose.y,0.))
