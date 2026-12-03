# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import tempfile
from pathlib import Path
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np

import render


class CameraCaptures(unittest.TestCase):
    def test_external_snapshot_carries_its_raster(self):
        from manual_ipc import CAMERA_HEADER, write_camera
        pixels = np.arange(18, dtype=np.uint8).reshape(2,3,3)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)
            write_camera(path, 2, 15, pixels, name="external.rgb")
            packet = (path / "external.rgb").read_bytes()
            self.assertEqual(CAMERA_HEADER.unpack_from(packet), (2,15,3,2))
            self.assertEqual(packet[CAMERA_HEADER.size:], pixels.tobytes())
            self.assertFalse((path/"camera.rgb").exists())

    def test_observer_follows_heading_while_onboard_optics_pan_and_tilt(self):
        try:
            from pxr import Gf, Usd, UsdGeom
        except ImportError:
            self.skipTest("requires OpenUSD")
        stage = Usd.Stage.CreateInMemory()
        translate, rotate, (rgb, left, right) = render.make_scene(stage, "circuit", "d455", full_attitude=True)
        origin = render.Pose(0., 0., 0.)
        render.place(translate, rotate, origin)
        for camera, expected in ((rgb, (1280,720)), (left, (640,480)), (right, (640,480))):
            header = render.stream_header(camera, expected)
            self.assertEqual((header["width"], header["height"]), expected)
        mount = stage.GetPrimAtPath(render.ROBOT+"/front_camera_mount")
        pan = mount.GetAttribute("xformOp:rotateZ:pan")
        observer = render.ObserverCamera(stage, Mock())
        command = render.Command(1, 0., 0., external_view=True)
        observer.update(command, origin)
        def world(prim):
            return UsdGeom.XformCache().GetLocalToWorldTransform(prim)
        relative = world(observer.camera.GetPrim())
        self.assertTrue(Gf.IsClose(relative.ExtractTranslation(), Gf.Vec3d(-1.8, 0., 1.1), 1e-10))
        ray = relative.TransformDir(Gf.Vec3d(0.,0.,-1.))
        self.assertGreater(ray[0], .9)
        self.assertLess(ray[2], -.3)
        optics_before, housing_before = world(rgb.GetPrim()), world(mount)
        pan.Set(35.)
        self.assertEqual(world(observer.camera.GetPrim()), relative)
        self.assertNotEqual(world(rgb.GetPrim()), optics_before)
        self.assertNotEqual(world(mount), housing_before)
        ground = render.Pose(3., 2., 1.)
        render.place(translate, rotate, ground)
        observer.update(command, ground)
        robot = world(stage.GetPrimAtPath(render.ROBOT))
        self.assertTrue(Gf.IsClose(world(observer.camera.GetPrim())*robot.GetInverse(), relative, 1e-10))
        ground_observer, ground_rgb = world(observer.camera.GetPrim()), world(rgb.GetPrim())
        from handling_fixture import BodyPose
        lifted = BodyPose(ground.x, ground.y, ground.yaw, z=.45, pitch=np.deg2rad(30))
        render.place(translate, rotate, lifted)
        observer.update(command, lifted)
        self.assertEqual(world(observer.camera.GetPrim()), ground_observer)
        self.assertNotEqual(world(rgb.GetPrim()), ground_rgb)
        observer.update(render.Command(2, 0., 0., external_view=False), lifted)
        observer.product.hydra_texture.set_updates_enabled.assert_called_with(False)

    def test_views_read_one_rigid_pose_after_two_subframes(self):
        orchestrator = SimpleNamespace(step=Mock())
        rep = SimpleNamespace(orchestrator=orchestrator)
        size = (3, 2)
        pixels = np.arange(24, dtype=np.uint8).reshape(2, 3, 4)
        z = np.ones((2, 3), dtype=np.float32)
        color = SimpleNamespace(get_data=lambda: pixels)
        for depth in (None, SimpleNamespace(get_data=lambda: z)):
            with self.subTest(depth=depth is not None):
                rgb, reported_depth = render.capture_camera(rep, color, depth, size)
                orchestrator.step.assert_called_once_with(rt_subframes=2, delta_time=0., wait_for_render=True)
                orchestrator.step.reset_mock()
                np.testing.assert_array_equal(rgb, pixels[:, :, :3])
                if depth is None:
                    self.assertIsNone(reported_depth)
                else:
                    np.testing.assert_array_equal(reported_depth, z)
