# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import unittest

import numpy as np

from imu import image_stamp
from pan_imu import ChassisIMU
from pan_servo import PanServo
from plant import Actuators, Pose, step
from test_imu import sensor


class PanningHousingTests(unittest.TestCase):
    def test_reversal_delayed_command_and_held_accel_keep_stationary_chassis_quiet(self):
        for accel_rate in (60, 240):
            with self.subTest(accel_rate=accel_rate):
                housing = sensor(rate_hz=240, accel_rate_hz=accel_rate, mount_offset_m=[.043, -.017, .026],
                                 mount_rpy_deg=[13., -9., 27.])
                rotation = np.asarray(housing.calibration["base_from_imu"])[:3, :3]
                chassis = Pose(0., 0., .28)
                housing.previous_yaw = chassis.yaw
                housing.accel_yaw = chassis.yaw
                actual, estimated = PanServo(), PanServo()
                screen = ChassisIMU(housing.calibration, estimated)
                screen.samples(housing.stationary_preroll())
                max_raw_accel, max_raw_gyro = 0., 0.
                for i, command in enumerate((.7, .7, -.6, -.6, -.6, 0., 0., 0.), start=1):
                    start, end = image_stamp(i,31), image_stamp(i+1,31)
                    for servo in (actual, estimated):
                        servo.submit(start+8_000_000, command)
                    trace = []
                    step(chassis, Actuators(), 0., 0., 1/31, "limited", trace)
                    raw = housing.sample_motion(trace, start, end, "limited", pan=actual)
                    corrected = screen.samples(raw)
                    for source, corrected_sample in zip(raw, corrected):
                        expected = [0., 0., 9.80665]
                        max_raw_gyro = max(max_raw_gyro, np.linalg.norm(source["angular_velocity_rad_per_s"]))
                        max_raw_accel = max(max_raw_accel, np.linalg.norm(rotation@source["specific_force_m_per_s2"]-expected))
                        np.testing.assert_allclose(corrected_sample["angular_velocity_rad_per_s"], 0., atol=1e-9)
                        np.testing.assert_allclose(rotation@corrected_sample["specific_force_m_per_s2"], expected, atol=1e-9)
                self.assertGreater(max_raw_accel, 5.)
                self.assertGreater(max_raw_gyro, 10.)
