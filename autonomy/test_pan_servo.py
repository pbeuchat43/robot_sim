# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import io
import math
import tempfile
import unittest
from pathlib import Path

import imu
from handling_fixture import BodyPose
from plant import Pose
from test_imu import body, sensor
from pan_servo import PAN_LIMIT_RAD, PAN_PIVOT_M, PAN_RATE_RAD_PER_S, PanServo, panned_transform


def optical_transform(camera):
    from render_drive import optical_pose
    origin, axes = optical_pose(camera)
    return [[*(axis[i] for axis in axes), origin[i]] for i in range(3)] + [[0, 0, 0, 1]]


class PanServoTests(unittest.TestCase):
    def test_delayed_slew_reversal_and_bounds(self):
        pan = PanServo()
        pan.submit(100_000_000, 1.)
        pan.submit(150_000_000, -1.)
        self.assertEqual(pan.angle_at(50_000_000), 0.)
        self.assertAlmostEqual(math.degrees(pan.angle_at(150_000_000)), 34.5)
        self.assertAlmostEqual(math.degrees(pan.angle_at(200_000_000)), 0.)
        self.assertEqual(pan.angle_at(400_000_000), -PAN_LIMIT_RAD)
        self.assertEqual(pan.rate_at(400_000_000), 0.)
        self.assertEqual(pan.rate_at(151_000_000), -PAN_RATE_RAD_PER_S)
        for invalid in (1.1, -1.01, float("nan"), True):
            with self.assertRaises(ValueError):
                pan.submit(500_000_000, invalid)
        with self.assertRaises(ValueError):
            pan.submit(120_000_000, 0.)
        pan.submit(600_000_000, -1.)  # an unchanged setpoint still advances the command clock
        with self.assertRaises(ValueError):
            pan.submit(550_000_000, 0.)

    def test_protocol_requires_finite_normalized_pan_only_when_enabled(self):
        import render_drive
        def reply(value):
            return io.BytesIO(('{"sequence":1,"speed_m_per_s":0,"steering_rad":0'+value+'}\n').encode())
        self.assertEqual(render_drive.read_command(reply(',"pan_command":-0.7'), 1, pan_enabled=True),
                         (0., 0., -.7))
        for invalid in ('',' ,"pan_command":true', ',"pan_command":1.01', ',"pan_command":NaN'):
            with self.assertRaises(ValueError):
                render_drive.read_command(reply(invalid), 1, pan_enabled=True)

    def test_native_imu_and_camera_velocity_at_nonzero_pivot_offset(self):
        # The stationary chassis carries an IMU 4 cm left of the stereo midpoint.
        stamp = imu.INITIAL_IMAGE_NS
        pan = PanServo()
        pan.submit(stamp, 1.)
        p = sensor(rate_hz=200, accel_rate_hz=100, mount_offset_m=[0., .04, 0.])
        p.stationary_preroll()
        rows = p.sample_motion([(0.,0.,0.,0.),(.2,0.,0.,0.)], stamp,
                               stamp+200_000_000, "limited", pan=pan)
        steady = rows[5]
        self.assertLess(math.dist(body(steady["angular_velocity_rad_per_s"]), (0,0,PAN_RATE_RAD_PER_S)), 1e-9)
        # Acceleration is averaged over the 10 ms native accelerometer interval.
        dt = .01
        radial_accel = 2*PAN_RATE_RAD_PER_S*math.sin(PAN_RATE_RAD_PER_S*dt/2)/dt
        expected = ((PAN_PIVOT_M[0] + .08)*radial_accel,
                    (PAN_PIVOT_M[1] - .04)*radial_accel, 9.80665)
        self.assertLess(math.dist(body(steady["specific_force_m_per_s2"]), expected), 1e-8)
        self.assertEqual(steady["accel_timestamp_ns"], rows[6]["accel_timestamp_ns"])
        self.assertLess(math.dist(body(rows[-1]["specific_force_m_per_s2"]), (0,0,9.80665)), 1e-10)
        self.assertLess(math.dist(rows[-1]["angular_velocity_rad_per_s"], (0,0,0)), 1e-10)

    def test_tilted_body_lift_and_pan_compose_on_native_imu_clock(self):
        stamp = imu.INITIAL_IMAGE_NS
        pan = PanServo()
        pan.submit(stamp, -1.)
        p = sensor(rate_hz=200)
        p.stationary_preroll()
        roll, pitch = .2, -.15
        batch = p.sample_prescribed(lambda t: BodyPose(0.,0.,0., max(0.,t)**2, roll, pitch),
                                    stamp, stamp+50_000_000, pan=pan)
        row = batch[-1]
        self.assertLess(math.dist(body(row["angular_velocity_rad_per_s"]), (0.,0.,-PAN_RATE_RAD_PER_S)), 1e-9)
        mid = (pan.angle_at(row["timestamp_ns"])+pan.angle_at(row["timestamp_ns"]-5_000_000))/2
        world_R = imu.compose(imu.rot_rpy(roll,pitch,0),imu.rot_rpy(0,0,mid))
        gx, gy, gz = imu.rotate(tuple(zip(*world_R)), (0,0,9.80665+2.))
        dt = .005
        radial_accel = 2*PAN_RATE_RAD_PER_S*math.sin(PAN_RATE_RAD_PER_S*dt/2)/dt
        expected = (gx + (PAN_PIVOT_M[0] + .08)*radial_accel,
                    gy + PAN_PIVOT_M[1]*radial_accel, gz)
        self.assertLess(math.dist(body(row["specific_force_m_per_s2"]), expected), 1e-7)

    def test_authored_oak_shaft_matches_drive_and_sensor_kinematics(self):
        import render_drive as drive
        try:
            from pxr import Usd, UsdGeom
        except ImportError:
            self.skipTest("requires OpenUSD")
        model = Usd.Stage.Open(str(drive.ROOT/"models"/"slash_campus.usda"))
        model.SetEditTarget(model.GetSessionLayer())
        mount = model.GetPrimAtPath("/Robot/front_camera_mount")
        mount.GetVariantSet("cameraModel").SetVariantSelection("oak-d-pro-ff")
        runtime = Usd.Stage.CreateInMemory()
        _, _, (_, left, right) = drive.make_scene(runtime, "circuit", "oak-d-pro-ff")
        runtime_mount = runtime.GetPrimAtPath(drive.ROBOT + "/front_camera_mount")
        eyes = [UsdGeom.Camera.Get(model, f"{mount.GetPath()}/front_camera_{side}_optical/Camera")
                for side in ("left", "right")]
        shaft = model.GetPrimAtPath(mount.GetPath().AppendPath("PanHardware/Shaft"))
        self.assertTrue(shaft)
        midpoint = UsdGeom.XformCache().GetLocalToWorldTransform(mount).ExtractTranslation()
        self.assertGreater(midpoint[0]-PAN_PIVOT_M[0], .04)
        neutral = [optical_transform(eye) for eye in eyes]
        for degrees in (-60., 0., 38.):
            mount.GetAttribute("xformOp:rotateZ:pan").Set(degrees)
            runtime_mount.GetAttribute("xformOp:rotateZ:pan").Set(degrees)
            center = UsdGeom.XformCache().GetLocalToWorldTransform(shaft).ExtractTranslation()
            self.assertLess(math.dist(tuple(center)[:2], PAN_PIVOT_M[:2]), 1e-7)
            for eye, rendered, zero in zip(eyes, (left, right), neutral, strict=True):
                expected = panned_transform(zero, math.radians(degrees))
                for actual in (optical_transform(eye), optical_transform(rendered)):
                    for row, goal in zip(actual, expected, strict=True):
                        self.assertLess(math.dist(row, goal), 1e-7)

    def test_usd_stereo_eyes_pan_before_tilt_and_play_back(self):
        import render_drive as drive
        from camera_setup import CAMERA_MODELS
        try:
            from pxr import Usd
        except ImportError:
            self.skipTest("requires OpenUSD")
        for model in CAMERA_MODELS:
            with self.subTest(model=model), tempfile.TemporaryDirectory() as temp:
                stage = Usd.Stage.CreateInMemory()
                translate, rotate, cameras = drive.make_scene(stage, camera_model=model)
                mount = stage.GetPrimAtPath(drive.ROBOT + "/front_camera_mount")
                angle = mount.GetAttribute("xformOp:rotateZ:pan")
                self.assertTrue(angle)
                neutral = [optical_transform(camera) for camera in cameras]
                angle.Set(38.)
                for camera, zero in zip(cameras, neutral):
                    expected = panned_transform(zero, math.radians(38.))
                    for row, goal in zip(optical_transform(camera), expected):
                        self.assertLess(math.dist(row,goal), 1e-7)
                out = Path(temp)/"pan.usda"
                poses = [Pose(0.,0.,0.), Pose(0.,0.,0.)]
                pan = PanServo()
                pan.submit(imu.INITIAL_IMAGE_NS+8_000_000, 38./60.)
                drive.save_replay(stage, translate, rotate, poses, 15, out, pan=pan)
                replay = Usd.Stage.Open(str(out))
                replay_mount = replay.GetPrimAtPath(mount.GetPath())
                pivot_attr = replay_mount.GetAttribute("xformOp:translate:panPivot")
                self.assertEqual(pivot_attr.GetPropertyStack()[0].layer, replay.GetRootLayer())
                value = replay_mount.GetAttribute("xformOp:rotateZ:pan")
                self.assertEqual((value.Get(0), value.Get(1)), (0.,38.))
                self.assertEqual(value.Get(.1), 0.)  # still before the delayed command onset
                self.assertAlmostEqual(value.Get(.55), 690*(.55/15.-.008), places=5)
                self.assertEqual(value.Get(.99), 38.)

    def test_offset_shaft_keeps_calibration_at_zero_and_rotates_about_configured_point(self):
        import render_drive as drive
        try:
            from pxr import Usd
        except ImportError:
            self.skipTest("requires OpenUSD")
        neutral_stage = Usd.Stage.CreateInMemory()
        _, _, neutral_cameras = drive.make_scene(neutral_stage, camera_model="d455")
        stage = Usd.Stage.CreateInMemory()
        shaft = (-.15, .03, .34)
        _, _, cameras = drive.make_scene(stage, camera_model="d455", pan_pivot_m=shaft)
        angle = stage.GetPrimAtPath(drive.ROBOT + "/front_camera_mount").GetAttribute("xformOp:rotateZ:pan")
        for degrees in (0., 38., -25.):
            angle.Set(degrees)
            for camera, neutral in zip(cameras, neutral_cameras):
                expected = panned_transform(optical_transform(neutral), math.radians(degrees), shaft)
                for row, goal in zip(optical_transform(camera), expected):
                    self.assertLess(math.dist(row,goal), 1e-7)


if __name__ == "__main__":
    unittest.main()
