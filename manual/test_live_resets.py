# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import time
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

    def test_same_track_reloads_requested_cone_rows_in_the_live_stage(self):
        try:
            from pxr import Usd
        except ImportError:
            self.skipTest('requires OpenUSD')
        from render import COURSE_ROOT, Driver, load_requested_course, make_scene
        from tracks import get_track, scene_for_drive

        course = "circuit"
        with TemporaryDirectory() as tmp:
            folder = Path(tmp)
            stage = Usd.Stage.CreateInMemory()
            make_scene(stage, course, "d455", scene_source=scene_for_drive(course, folder), course_root=COURSE_ROOT)
            car = WallVehicle(time.monotonic_ns(), Pose(0., 0., 0.), pace=PaceCar(course))
            driver = Driver(car, folder)
            for index, side in enumerate(("left", "right", "invalid", "both"), 1):
                request = dict(course=course, cone_rows=side, request_id=index, reset_car_id=index)
                (folder / "course-request.json").write_text(json.dumps(request))
                ack = load_requested_course(stage, folder, folder, driver)
                self.assertEqual(ack["success"], side != "invalid")
                if side == "invalid":
                    self.assertEqual(car.reset_car_id, 2)
                else:
                    self.assertEqual((ack["cone_rows"], car.reset_car_id), (side, index))
                expected_side = "right" if side == "invalid" else side
                expected = {c.id for c in get_track(course).cones if expected_side in ("both", c.side)}
                visible = {c.GetName() for c in stage.GetPrimAtPath(COURSE_ROOT + "/Cones").GetChildren()}
                self.assertEqual(visible, expected)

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
            for change in ({"reset_car_id":-1},{"reset_pace_id":True},{"pace_enabled":0},
                           {"pickup_id":True},{"pickup_id":-1},{"policy_acquisition_ns":2}):
                p.write_text(json.dumps(dict(data, **change)))
                self.assertIsNone(read_command(p))

    def test_pickup_feeds_camera_and_imu_continuously_and_preserves_manual_throttle_interlock(self):
        identity = ((1.,0.,0.),(0.,1.,0.),(0.,0.,1.))
        config = imu.profile()
        sensor = imu.CameraIMU(config, identity, (.12,0.,.2), .065)
        self.car = WallVehicle(self.start, Pose(1.,1.,0.), sensor, self.pace)
        self.car.take_samples()
        self.send(0., .6, throttle_pressed=True)
        self.send(.1, .6, pickup_id=1, throttle_pressed=True)
        self.assertEqual(self.car.pickup_snapshot()["pickup_phase"], "brake")
        self.send(.33, .8, pickup_id=1, throttle_pressed=True, pan_command=.4)
        path = self.car.pickup
        lift_start = (self.car.pickup_start_ns-self.start)/1e9
        release = lift_start + path.duration
        self.assertEqual(self.car.pickup_snapshot()["pickup_phase"], "lift")
        self.car.advance(self.start + 1_000_000_000)
        pose = path.pose(1.-lift_start)
        self.assertAlmostEqual(self.car.pose.pitch, pose.pitch)
        self.assertGreater(self.car.pose.pitch, .4)
        self.assertGreater(self.car.pose.z, .3)
        self.assertGreater(self.pace.distance_m, 0.)
        self.assertGreater(self.car.pan.angle_at(self.car.stereo_stamp(self.car.last_ns)), 0.)
        self.send(release+.1, .8, pickup_id=1, throttle_pressed=True)
        self.assertEqual(self.car.pickup_snapshot(), dict(pickup_id=1, pickup_phase=None,
                         pickup_release_ns=self.start+round(release*1e9), z_m=0., pitch_rad=0., pan_command=0.))
        self.assertAlmostEqual(self.car.pose.x, path.target.x)
        self.assertAlmostEqual(self.car.pose.y, path.target.y)
        self.assertAlmostEqual(self.car.pose.yaw, path.target.yaw)
        self.assertEqual(self.car.actuators.speed_m_per_s, 0.)
        self.assertEqual(self.car.reset_car_id, 0)
        samples = self.car.take_samples()
        self.assertEqual([s["timestamp_ns"] for s in samples],
                         [imu.INITIAL_IMAGE_NS + round(i*1e9/config["rate_hz"]) for i in range(1,len(samples)+1)])
        self.assertGreater(max(abs(s["angular_velocity_rad_per_s"][1]) for s in samples), .4)
        self.assertGreater(max(abs(s["specific_force_m_per_s2"][0]) for s in samples), 2.)
        self.send(release+.15, 0., pickup_id=1, throttle_pressed=False)
        self.send(release+.2, .8, pickup_id=1, throttle_pressed=True)
        self.car.advance(self.start+round((release+.3)*1e9))
        self.assertGreater(self.car.actuators.speed_m_per_s, 0.)

    def test_late_airborne_policy_command_cannot_move_released_car(self):
        self.send(0, 1., pickup_id=1, autonomous=True, pan_command=.2, policy_acquisition_ns=self.start,
                  policy_deadline_ns=self.start+200_000_000)
        duration = self.car.pickup.duration
        release = self.start+round(duration*1e9)
        self.send(duration+.01, 1., pickup_id=1, autonomous=True, pan_command=-.7, policy_acquisition_ns=release-1,
                  policy_deadline_ns=release+100_000_000)
        self.assertEqual(self.car.command.speed_m_per_s, 0.)
        self.assertEqual(self.car.pickup_snapshot()['pan_command'], .2)
        self.send(duration+.02, 1., pickup_id=1, autonomous=True, policy_acquisition_ns=release+1,
                  policy_deadline_ns=release+150_000_000)
        self.car.advance(release+100_000_000)
        self.assertGreater(self.car.actuators.speed_m_per_s, 0.)

    def test_manual_trigger_read_before_landing_is_still_held_when_delivered_afterwards(self):
        self.send(0., 0., pickup_id=1)
        release = self.start+round(self.car.pickup.duration*1e9)
        self.car.advance(release+1)
        self.car.apply(release+2, Command(release-1, 0., 0., pickup_id=1, throttle_pressed=True))
        self.car.apply(release+3, Command(release+3, 1., 0., pickup_id=1, throttle_pressed=True))
        self.assertTrue(self.car.driver_wait_release)
        self.assertFalse(self.car.pace_started)
        self.assertEqual(self.car.command.speed_m_per_s, 0.)

    def test_reset_supersedes_pickup_and_consumes_pending_requests(self):
        self.send(0., 0., pickup_id=1)
        self.send(.2, 0., pickup_id=2, reset_car_id=1)
        self.assertEqual(self.car.pose, Pose(0.,0.,0.))
        self.assertEqual(self.car.pickup_id, 2)
        self.send(.3, 0., pickup_id=2, reset_car_id=1)
        self.assertIsNone(self.car.pickup)
        self.send(.4, 0., pickup_id=3, reset_car_id=1)
        self.assertIsNotNone(self.car.pickup)

    def test_parked_at_full_lock_centers_front_wheels_before_lifting(self):
        self.send(0., 0., .45)
        self.send(.2, 0., .45, pickup_id=1)
        self.assertGreater(self.car.actuators.steering_rad, 0.)
        self.assertEqual(self.car.pickup_snapshot()['pickup_phase'], 'brake')
        self.send(.6, 0., .45, pickup_id=1)
        self.assertEqual(self.car.actuators.steering_rad, 0.)
        self.assertEqual(self.car.pickup_snapshot()['pickup_phase'], 'lift')

    def test_moving_pickup_stops_on_its_tires_before_raising_the_camera(self):
        identity = ((1.,0.,0.),(0.,1.,0.),(0.,0.,1.))
        sensor = imu.CameraIMU(imu.profile(), identity, (.12,0.,.2), .065)
        self.car = WallVehicle(self.start, Pose(0.,1.,0.), sensor, self.pace)
        for step in range(24):
            self.send(step*.1, 5., grip=1.)
        self.assertAlmostEqual(self.car.actuators.speed_m_per_s, 5.)
        self.car.take_samples()
        self.send(2.4, 5., grip=1., pickup_id=1, throttle_pressed=True)
        grabbed = self.car.pose
        self.assertIsNone(self.car.pickup)
        self.assertEqual(self.car.pickup_snapshot()['pickup_phase'], 'brake')
        self.assertAlmostEqual(self.car.actuators.speed_m_per_s, 5.)
        self.send(3.4, 5., grip=1., pickup_id=1, throttle_pressed=True)
        self.assertAlmostEqual(self.car.actuators.speed_m_per_s, 2.)
        self.assertEqual(self.car.pickup_snapshot()['z_m'], 0.)
        self.send(4.5, 5., grip=1., pickup_id=1, throttle_pressed=True)
        self.assertEqual(self.car.pickup_snapshot()['pickup_phase'], 'lift')
        self.assertAlmostEqual(self.car.pickup.source.x-grabbed.x, 5.**2/(2*3.), places=3)
        self.assertGreater(self.car.pickup_snapshot()['z_m'], 0.)
        stamps = self.car.take_samples()
        # At 240 Hz an instantaneous catch from 5 m/s causes a >100 g spike.
        # Braking at 3 m/s² and lifting by hand keep measured force below 2 g.
        self.assertLess(max(math.hypot(*s['specific_force_m_per_s2']) for s in stamps), 2*9.81)

    def test_reset_can_cancel_pickup_during_braking(self):
        self.send(0, 3.)
        self.send(.2, 3., pickup_id=1)
        self.assertTrue(self.car.pickup_braking)
        self.send(.21, 0., pickup_id=1, reset_car_id=1)
        self.car.advance(self.start+2_000_000_000)
        self.assertFalse(self.car.pickup_active)
        self.assertEqual(self.car.pose, Pose(0.,0.,0.))

    def test_pickup_waits_for_a_sideways_skid_with_zero_forward_speed(self):
        self.car.actuators = MotionState(lateral_m_per_s=.5, yaw_rate_rad_per_s=.25)
        self.send(0., 0., pickup_id=1)
        self.assertEqual(self.car.pickup_snapshot()['pickup_phase'], 'brake')
        self.car.advance(self.start+400_000_000)
        self.assertEqual(self.car.pickup_snapshot()['pickup_phase'], 'lift')
        self.assertGreater(self.car.pickup.source.y, 0.)
        self.assertGreater(self.car.pickup.source.yaw, 0.)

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
