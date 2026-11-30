# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Check the composed camera models against both USD and the original calibrations."""
import json
from pathlib import Path
import unittest

from pxr import Gf, Usd, UsdGeom

from camera_profiles import CAMERA_MODELS, load_profile
from camera_rig import select_camera_model

MODELS = Path(__file__).resolve().parent
MOUNT = "/Robot/front_camera_mount"
RGB = "front_camera_optical"
LEFT = "front_camera_left_optical"
RIGHT = "front_camera_right_optical"
IMU = "front_camera_imu"


def usd_matrix(column_transform):
    return Gf.Matrix4d(*(component for row in zip(*column_transform) for component in row))


def source_rgb_from_imu(name):
    root = MODELS / "cameras" / name
    if name == "zed-2i":
        geometry = json.loads((root / "native-stationary-40s/geometry.json").read_text())
        return usd_matrix(geometry["camera_imu_transform"])
    packet = json.loads((root / "tested-profile.json").read_text())["recorded_fields"]
    if name.startswith("oak"):
        return usd_matrix(packet["extrinsics"]["imu -> color"])
    # RealSense exports R in column-major order, already transposed for row-vector Gf.
    source = packet["extrinsics"]["gyro -> color"]
    rotation = Gf.Matrix3d(*source["rotation"])
    return Gf.Matrix4d(rotation, Gf.Vec3d(*source["translation"]))


class CameraRigTests(unittest.TestCase):
    def test_vehicle_swaps_housing_and_sensor_frames_together(self):
        stage = Usd.Stage.Open(str(MODELS / "slash_campus.usda"))
        mount = stage.GetPrimAtPath(MOUNT)
        variants = mount.GetVariantSet("cameraModel")
        self.assertEqual(variants.GetVariantSelection(), "generic")
        self.assertEqual(set(variants.GetVariantNames()), set(CAMERA_MODELS))
        for name in (*CAMERA_MODELS, "generic"):
            with self.subTest(model=name):
                profile = select_camera_model(stage, MOUNT, name)
                cache = UsdGeom.XformCache()
                self.assertEqual(mount.GetAttribute("cameraModel:id").Get(), name)
                self.assertEqual(bool(mount.GetChild("LeftLens")), name == "generic")
                if name != "generic":
                    housing = mount.GetChild("Housing")
                    self.assertTrue(any(prim.IsA(UsdGeom.Mesh) for prim in Usd.PrimRange(housing)))
                    self.assertEqual(mount.GetAttribute("cameraModel:serial").Get(), profile.metadata["serial"])
                if name == "zed-2i":
                    self.assertEqual(mount.GetAttribute("cameraModel:productLabel").Get(), "ZED 2i - P")
                    self.assertTrue(mount.GetAttribute("cameraModel:factoryPolarizer").Get())
                frames = ((RGB, profile.rgb.mount_from_optical),
                          (LEFT, profile.left.mount_from_optical),
                          (RIGHT, profile.right.mount_from_optical),
                          (IMU, profile.mount_from_imu))
                for key, expected in frames:
                    actual = cache.ComputeRelativeTransform(mount.GetChild(key), mount)[0]
                    self.assertTrue(Gf.IsClose(actual, usd_matrix(expected), 1e-7), key)

    def test_rectified_stereo_axes_and_factory_imu_to_rgb(self):
        for name in CAMERA_MODELS[1:]:
            with self.subTest(model=name):
                stage = Usd.Stage.Open(str(MODELS / "cameras" / name / "sensor.usda"))
                cache = UsdGeom.XformCache()
                root = stage.GetDefaultPrim()
                left, right, rgb, imu = [cache.GetLocalToWorldTransform(root.GetChild(frame))
                                         for frame in (LEFT, RIGHT, RGB, IMU)]
                midpoint = .5 * (left.ExtractTranslation() + right.ExtractTranslation())
                self.assertLess(midpoint.GetLength(), 1e-8)
                right_in_left = right * left.GetInverse()
                baseline = load_profile(name).baseline_m
                parallel = Gf.Matrix4d().SetTranslate(Gf.Vec3d(baseline, 0, 0))
                self.assertTrue(Gf.IsClose(right_in_left, parallel, 1e-7))
                self.assertTrue(Gf.IsClose(imu * rgb.GetInverse(), source_rgb_from_imu(name), 1e-7))

    def test_usd_frustum_and_rtx_projection_agree_with_intrinsics(self):
        stage = Usd.Stage.Open(str(MODELS / "slash_campus.usda"))
        for name in CAMERA_MODELS:
            profile = select_camera_model(stage, MOUNT, name)
            for key, eye in ((RGB, profile.rgb), (LEFT, profile.left), (RIGHT, profile.right)):
                with self.subTest(model=name, frame=key):
                    camera = UsdGeom.Camera.Get(stage, f"{MOUNT}/{key}/Camera")
                    prim = camera.GetPrim()
                    self.assertEqual(prim.GetAttribute("cameraModel:width").Get(), eye.width)
                    projection = camera.GetCamera(0).frustum.ComputeProjectionMatrix()
                    for x, y in ((0, 0), (.25, -.18), (-.31, .16)):
                        clip = Gf.Vec4d(x, -y, -1, 1) * projection
                        u = .5 * eye.width * (1 + clip[0] / clip[3])
                        v = .5 * eye.height * (1 - clip[1] / clip[3])
                        self.assertAlmostEqual(u, eye.fx * x + eye.cx, places=4)
                        self.assertAlmostEqual(v, eye.fy * y + eye.cy, places=4)
                    if name == "generic":
                        continue
                    prefix = "omni:lensdistortion:opencvPinhole:"
                    self.assertEqual(tuple(prim.GetAttribute(prefix + "imageSize").Get()), (eye.width, eye.height))
                    for field in ("fx", "fy", "cx", "cy"):
                        actual = prim.GetAttribute(prefix + field).Get()
                        self.assertAlmostEqual(actual, getattr(eye, field), places=3)


if __name__ == "__main__":
    unittest.main()
