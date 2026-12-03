# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
from concurrent.futures import ThreadPoolExecutor
from contextlib import nullcontext, redirect_stderr
import io
import json
from pathlib import Path
import runpy
import sys
import tempfile
from threading import Event
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch
from uuid import UUID

import numpy as np

import render


def kit_buffers(stage):
    """Stand in for the workstation RTX render products while using a real USD stage."""
    def annotator(name):
        result = Mock()
        def attach(size):
            width, height = size
            result.get_data.return_value = (np.zeros((height, width, 4), np.uint8) if name == "rgb"
                                            else np.ones((height, width), np.float32))
        result.attach.side_effect = attach
        return result
    rep = Mock()
    rep.create.render_product.side_effect = lambda path, size: size
    rep.annotators.get.side_effect = annotator
    usd = Mock()
    usd.get_context.return_value.get_stage.return_value = stage
    omni = SimpleNamespace(replicator=SimpleNamespace(core=rep), usd=usd)
    return {"omni": omni, "omni.replicator": omni.replicator, "omni.replicator.core": rep, "omni.usd": usd}


class CameraCaptures(unittest.TestCase):
    def test_renderer_cli_selects_session_rig_layout_and_initial_odometry(self):
        for pipeline, model, options, expected in (
            ("camera", "oak-d-pro-ff", [], ("both", "off")),
            ("raw", "oak-d-pro-ff-97", [], ("both", "off")),
            ("filtered", "zed-2i", [], ("both", "vio")),
            ("filtered", "generic", ["--cone-rows", "right", "--odometry-mode", "off"], ("right", "off")),
        ):
            argv = [render.__file__, "--ipc", ".", "--run", ".", "--pipeline", pipeline, "--camera-model", model,
                    *options]
            with self.subTest(model=model), patch.object(sys, "argv", argv), patch("render_drive.run_headless") as launch:
                runpy.run_path(render.__file__, run_name="__main__")
                args = launch.call_args.args[1]
                self.assertEqual((args.camera_model, args.cone_rows, args.odometry_mode), (model, *expected))

        argv = [render.__file__, "--ipc", ".", "--run", ".", "--pipeline", "raw", "--odometry-mode", "vio"]
        with patch.object(sys, "argv", argv), patch("render_drive.run_headless"), redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit) as raised:
                runpy.run_path(render.__file__, run_name="__main__")
            self.assertEqual(raised.exception.code, 2)

    def test_new_sessions_render_selected_rig_and_rows_before_first_driver_command(self):
        try:
            from pxr import Usd
        except ImportError:
            self.skipTest("requires OpenUSD")
        from adapter import read_capture, read_exact
        from camera_setup import stereo_pair
        from manual_ipc import CAMERA_HEADER
        from tracks import get_track

        generations = set()
        cases = (("d455", 640, 480, 200), ("oak-d-pro-ff", 640, 400, 200),
                 ("oak-d-pro-ff-97", 640, 400, 200), ("zed-2i", 1280, 720, 400), ("generic", 640, 480, 240))
        for model, eye_width, eye_height, rate in cases:
            with self.subTest(model=model), tempfile.TemporaryDirectory() as tmp:
                root = Path(tmp)
                rgb_size = (640, 480) if model == "generic" else (1280, 720)
                stage = Usd.Stage.CreateInMemory()
                packets = []
                peer = SimpleNamespace(sendall=packets.append)
                args = SimpleNamespace(run=root, ipc=root, course="circuit", camera_model=model, cone_rows="left",
                                       pipeline="filtered", odometry_mode="vo", fps=30, frames=2, no_pace_car=True)
                with patch.dict(sys.modules, kit_buffers(stage)), patch.object(render, "connect", return_value=nullcontext(peer)):
                    render.stream(SimpleNamespace(is_running=lambda: True), args)
                left_cones = {cone.id for cone in get_track("circuit").cones if cone.side == "left"}
                self.assertEqual({c.GetName() for c in stage.GetPrimAtPath(render.COURSE_ROOT + "/Cones").GetChildren()},
                                 left_cones)
                rows = [json.loads(line) for line in (root/"render.jsonl").read_text().splitlines()]
                self.assertEqual(len(packets), len(rows))
                self.assertEqual(len(rows), 2)
                generation = UUID(rows[0]["generation"])
                self.assertNotIn(generation, generations)
                generations.add(generation)
                prev = None
                for seq, (row, packet) in enumerate(zip(rows, packets), 1):
                    wire = io.BytesIO(packet)
                    capture = read_capture(wire, 1_048_576)
                    meta = capture.meta
                    self.assertEqual((row["sequence"], row["camera_model"], row["generation"], row["cone_rows"],
                                      row["odometry_mode"]), (seq, model, str(generation), "left", "vo"))
                    self.assertEqual((meta["sequence"], meta["camera_model"], meta["generation"], meta["odometry_mode"]),
                                     (seq, model, str(generation), "vo"))
                    self.assertEqual((meta["width"], meta["height"]), rgb_size)
                    left, right = stereo_pair(wire, capture, read_exact)
                    self.assertEqual((left.shape, right.shape), ((eye_height, eye_width),) * 2)
                    self.assertFalse(wire.read(1))
                    stamps = [sample["timestamp_ns"] for sample in meta["imu_samples"]]
                    self.assertEqual(meta["imu_calibration"]["rate_hz"], rate)
                    self.assertLessEqual(stamps[-1], meta["stereo_timestamp_ns"])
                    if prev:
                        self.assertEqual(meta["stereo_timestamp_ns"] - prev["stereo_timestamp_ns"],
                                         meta["acquisition_ns"] - prev["acquisition_ns"])
                        stamps.insert(0, prev["imu_samples"][-1]["timestamp_ns"])
                    self.assertTrue(all(abs(interval - 1e9/rate) < 1 for interval in np.diff(stamps)))
                    prev = meta
                self.assertEqual(CAMERA_HEADER.unpack_from((root/"camera.rgb").read_bytes()),
                                 (2, prev["acquisition_ns"], *rgb_size))

    def test_finish_run_drains_in_flight_and_queued_captures_before_marking_done(self):
        try:
            from pxr import Usd
        except ImportError:
            self.skipTest("requires OpenUSD")
        from adapter import read_capture

        with tempfile.TemporaryDirectory() as tmp, ThreadPoolExecutor(1) as executor:
            root = Path(tmp)
            finish_requested = Event()
            allow_send = Event()
            delivered = []

            def sendall(packet):
                if not allow_send.wait(5):
                    raise TimeoutError("capture delivery remained blocked")
                self.assertFalse((root/"render.done").exists())
                delivered.append(packet)

            boundaries = 0
            def is_running():
                nonlocal boundaries
                boundaries += 1
                if boundaries == 3:
                    (root/"finish-run").touch()
                    finish_requested.set()
                return True

            args = SimpleNamespace(run=root, ipc=root, course="circuit", camera_model="generic", cone_rows="both",
                                   pipeline="raw", odometry_mode="off", fps=60, frames=4, no_pace_car=True)
            peer = SimpleNamespace(sendall=sendall)
            with patch.dict(sys.modules, kit_buffers(Usd.Stage.CreateInMemory())), patch.object(
                    render, "connect", return_value=nullcontext(peer)):
                run = executor.submit(render.stream, SimpleNamespace(is_running=is_running), args)
                try:
                    self.assertTrue(finish_requested.wait(5))
                    self.assertFalse((root/"render.done").exists())
                finally:
                    allow_send.set()
                run.result(timeout=5)
            self.assertTrue((root/"render.done").exists())
            self.assertEqual([json.loads(row)["sequence"] for row in (root/"render.jsonl").read_text().splitlines()],
                             [1, 2])
            captures = []
            for packet in delivered:
                wire = io.BytesIO(packet)
                captures.append(read_capture(wire).meta["sequence"])
                self.assertFalse(wire.read(1))
            self.assertEqual(captures, [1, 2])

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
