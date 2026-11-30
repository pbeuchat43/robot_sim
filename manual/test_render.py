# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import json
from pathlib import Path
import tempfile
import unittest

from render import Command, Pose, WallVehicle, imu, read_command


class ManualMotionTests(unittest.TestCase):
    def test_elapsed_motion_across_an_absent_camera_and_command_expiry(self):
        start = 10_000_000_000
        car = WallVehicle(start, Pose(0., 0., 0.))
        car.apply(start, Command(start, 1., 0.))
        # One second without a camera. The command expires at 250 ms.
        car.advance(start + 1_000_000_000)
        self.assertAlmostEqual(car.actuators.speed_m_s, 0.)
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
        self.assertEqual(car.actuators.speed_m_s, 0.)

    def test_corrupt_out_of_range_or_nonfinite_commands_cannot_drive(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "command.json"
            self.assertIsNone(read_command(path))
            for speed, steer in [(False, 0.),(-.5,0.),(2.6,0.),(.5,float("nan")),(.5,.6)]:
                path.write_text(json.dumps(dict(stamp_ns=160, speed_m_s=speed, steering_rad=steer)))
                self.assertIsNone(read_command(path))
            path.write_text(json.dumps(dict(stamp_ns=160, speed_m_s=.5, steering_rad=-.3)))
            self.assertEqual(read_command(path), Command(160,.5,-.3))
