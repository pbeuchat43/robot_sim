# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

from render import Command, Driver, PaceCar, Pose, WallVehicle, imu, read_command


class ManualMotionTests(unittest.TestCase):
    def test_first_snapshot_restores_camera_and_pace_settings_without_old_driving_actions(self):
        start = 30_000_000_000
        issued = start + 5_000_000
        acquired = start + 55_000_000
        old = dict(stamp_ns=start-2_000_000_000, speed_m_per_s=2., steering_rad=.4, grip=.3,
                   pan_command=.8, external_view=True, observer_height_m=2., observer_forward_m=-3.,
                   observer_pitch_deg=30., pace_enabled=False, pace_speed_m_per_s=1.5,
                   pace_corner_accel_m_per_s2=.8, odometry_mode="vo", odometry_epoch=2,
                   autonomous=True, authority_epoch=3, throttle_pressed=True, reset_car_id=2, reset_pace_id=1,
                   pickup_id=3, policy_reset_id=4, policy_deadline_ns=start-1_970_000_000,
                   policy_acquisition_ns=start-2_020_000_000)
        sensor = imu.CameraIMU(imu.profile(), ((1,0,0),(0,1,0),(0,0,1)), (0,0,0), .065)
        origin = Pose(0., 0., 0.)
        vehicle = WallVehicle(start, origin, sensor, pace=PaceCar("circuit"))
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            (folder/"command.json").write_text(json.dumps(old))
            driver = Driver(vehicle, folder)
            # Hold the background poller back: the first exposure must already have the new settings.
            with patch.object(driver, "worker", Mock()), patch("render.time.monotonic_ns", return_value=issued):
                with driver, patch("render.time.monotonic_ns", return_value=acquired):
                    now, pose, state, command, samples, (pace, _), (angle, events), _ = driver.snapshot()
        self.assertEqual((now, pose, state.speed_m_per_s), (acquired, origin, 0.))
        self.assertEqual((command.speed_m_per_s, command.steering_rad, vehicle.pickup_active,
                          command.policy_deadline_ns, command.policy_acquisition_ns), (0., 0., False, 0, 0))
        self.assertEqual((command.autonomous, command.authority_epoch, command.odometry_epoch), (True, 3, 2))
        self.assertEqual((vehicle.reset_car_id, vehicle.reset_pace_id, vehicle.pickup_id, command.policy_reset_id),
                         (0, 0, 0, 0))
        self.assertEqual((command.external_view, command.observer_height_m, command.observer_forward_m,
                          command.observer_pitch_deg, command.grip, command.odometry_mode), (True, 2., -3., 30., .3, "vo"))
        self.assertEqual((pace, command.pace_speed_m_per_s, command.pace_corner_accel_m_per_s2), (None, 1.5, .8))
        self.assertEqual(events, [dict(timestamp_ns=imu.INITIAL_IMAGE_NS+5_000_000, pan_command=.8)])
        self.assertGreater(angle, 0.)
        self.assertLess(angle, math.radians(48.))
        stamps = [row["timestamp_ns"] for row in samples]
        self.assertEqual(stamps, [imu.INITIAL_IMAGE_NS-1_000_000_000+round(i*1e9/240) for i in range(1,254)])

    def test_elapsed_motion_across_an_absent_camera_and_command_expiry(self):
        start = 10_000_000_000
        car = WallVehicle(start, Pose(0., 0., 0.))
        car.apply(start, Command(start, 1., 0.))
        # One second without a camera. The command expires at 250 ms.
        car.advance(start + 1_000_000_000)
        self.assertAlmostEqual(car.actuators.speed_m_per_s, 0.)
        peak = 2.5 * .25
        expected = .5 * peak * .25 + .5 * peak**2 / 3.0
        self.assertAlmostEqual(car.pose.x, expected, places=4)

    def test_new_input_applies_only_after_its_timestamp(self):
        start = 20_000_000_000
        car = WallVehicle(start, Pose(0., 0., 0.))
        halfway = start + 50_000_000
        car.apply(start + 100_000_000, Command(halfway, 1., 0.))
        self.assertAlmostEqual(car.pose.x, .5 * 2.5 * .05**2)
        car.apply(start + 150_000_000, Command(start, 0., 0.))
        self.assertAlmostEqual(car.pose.x, .5 * 2.5 * .1**2)
        self.assertEqual(car.command.stamp_ns, halfway)

    def test_motion_imu_samples_and_stereo_share_elapsed_time_across_irregular_frames(self):
        start = 30_000_000_000
        rotation = ((1,0,0),(0,1,0),(0,0,1))
        sensor = imu.CameraIMU(imu.profile(), rotation, (0,0,0), .065)
        car = WallVehicle(start, Pose(0,0,0), sensor)
        preroll = car.take_samples()
        self.assertEqual(len(preroll), 240)
        car.apply(start, Command(start, .5, .15))
        stamps = []
        for offset in (9_000_000, 33_000_000, 57_000_000, 101_000_000, 560_000_000):
            car.advance(start + offset)
            frame_batch = car.take_samples()
            stamps.extend(s["timestamp_ns"] for s in frame_batch)
            self.assertLessEqual(stamps[-1], car.stereo_stamp(start + offset))
        expected = [imu.INITIAL_IMAGE_NS + round(i*1e9/240) for i in range(1, 135)]
        self.assertEqual(stamps, expected)
        self.assertGreater(car.pose.yaw, 0.)
        self.assertEqual(car.actuators.speed_m_per_s, 0.)

    def test_corrupt_out_of_range_or_nonfinite_commands_cannot_drive(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "command.json"
            self.assertIsNone(read_command(path))
            for speed, steer in [(False, 0.),(-5.01,0.),(5.01,0.),(.5,float("nan")),(.5,.6)]:
                path.write_text(json.dumps(dict(stamp_ns=160, speed_m_per_s=speed, steering_rad=steer)))
                self.assertIsNone(read_command(path))
            path.write_text(json.dumps(dict(stamp_ns=160, speed_m_per_s=.5, steering_rad=-.3)))
            self.assertEqual(read_command(path), Command(160,.5,-.3))

    def test_signed_drive_and_observer_settings_round_trip(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "command.json"
            settings = dict(stamp_ns=160, speed_m_per_s=-5., steering_rad=0.,
                            pan_command=-.5, external_view=True, observer_height_m=1.5,
                            observer_forward_m=-2., observer_pitch_deg=30., odometry_mode="off", odometry_epoch=3)
            path.write_text(json.dumps(settings))
            command = read_command(path)
            self.assertEqual(command.speed_m_per_s, -5.)
            self.assertEqual(command.pan_command, -.5)
            self.assertEqual(command.observer_height_m, 1.5)
            self.assertEqual((command.odometry_mode, command.odometry_epoch), ("off", 3))
            self.assertTrue(command.external_view)
            for bad in (dict(pan_command=-1.1), dict(observer_pitch_deg=float("nan")),
                        dict(external_view="yes"), dict(autonomous=1), dict(authority_epoch=-1),
                        dict(odometry_mode="unknown"), dict(odometry_epoch=-1), dict(odometry_epoch=True)):
                path.write_text(json.dumps(settings | bad))
                self.assertIsNone(read_command(path))

    def test_auto_wheel_target_expires_before_heartbeat(self):
        start = 1_000_000_000
        car = WallVehicle(start, Pose(0., 0., 0.))
        car.apply(start, Command(start, -1., 0., autonomous=True, authority_epoch=2,
                                 policy_deadline_ns=start+50_000_000))
        car.advance(start+200_000_000)
        self.assertAlmostEqual(car.actuators.speed_m_per_s, 0.)
        self.assertLess(car.pose.x, 0.)
        self.assertGreater(car.pose.x, -.01)

    def test_slew_events_share_stereo_clock_and_move_the_camera_imu_on_parked_chassis(self):
        start = 30_000_000_000
        rotation = ((1,0,0),(0,1,0),(0,0,1))
        sensor = imu.CameraIMU(imu.profile(), rotation, (0,0,0), .065)
        car = WallVehicle(start, Pose(0,0,0), sensor)
        car.take_samples()
        car.apply(start+10_000_000, Command(start+10_000_000, 0., 0., pan_command=.5))
        car.advance(start+45_000_000)
        stamp = car.stereo_stamp(start+45_000_000)
        angle, changes = car.take_pan(stamp)
        self.assertGreater(angle, 0.)
        self.assertEqual(changes, [dict(timestamp_ns=car.stereo_stamp(start+10_000_000), pan_command=.5)])
        self.assertEqual(car.take_pan(stamp), (angle, []))
        self.assertGreater(max(math.hypot(*row["angular_velocity_rad_per_s"]) for row in car.take_samples()), 1.)

    def test_five_mps_and_grip_round_trip_and_corrupt_grip_is_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "command.json"
            value = dict(stamp_ns=160, speed_m_per_s=5., steering_rad=-.3, grip=0.)
            path.write_text(json.dumps(value))
            command = read_command(path)
            self.assertIsNotNone(command)
            self.assertEqual((command.speed_m_per_s, command.grip), (5.,0.))
            for invalid in (-.01,1.01,None,float("nan"),True):
                path.write_text(json.dumps(dict(value,grip=invalid)))
                self.assertIsNone(read_command(path))

    def test_wall_vehicle_changes_grip_live_during_a_full_speed_turn(self):
        start = 10_000_000_000
        car = WallVehicle(start, Pose(0.,0.,0.))
        for frame in range(53):
            stamp = start+frame*50_000_000
            car.apply(stamp,Command(stamp,5.,0.,1.))
        self.assertAlmostEqual(car.actuators.speed_m_per_s,5.)
        peak_slip = 0.
        for _ in range(20):
            stamp += 50_000_000
            car.apply(stamp,Command(stamp,5.,.45,0.))
            peak_slip = max(peak_slip,abs(car.actuators.rear_lateral_m_per_s))
        self.assertGreater(peak_slip,.1)
        stamp += 50_000_000
        car.apply(stamp,Command(stamp,5.,.45,1.))
        car.advance(stamp+100_000_000)
        self.assertAlmostEqual(car.actuators.rear_lateral_m_per_s,0.,places=8)

    def test_input_expiry_brakes_on_the_selected_surface(self):
        start = 10_000_000_000
        car = WallVehicle(start, Pose(0.,0.,0.))
        for frame in range(51):
            stamp = start+frame*50_000_000
            car.apply(stamp,Command(stamp,5.,0.,1.))
        stamp += 50_000_000
        car.apply(stamp,Command(stamp,5.,0.,0.))
        car.advance(stamp+350_000_000)
        # No-new-input deadline at 250 ms, then 100 ms of braking at 1 m/s².
        self.assertAlmostEqual(car.actuators.speed_m_per_s,4.9)
