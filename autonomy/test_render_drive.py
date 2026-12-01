# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import io
from contextlib import ExitStack
import json
import math
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

import render_drive as drive

try:
    from pxr import Gf, Usd
except ImportError:
    Usd = None


class DriveKinematics(unittest.TestCase):
    def test_render_loop_reports_actual_switch_in_second_interval(self):
        args = SimpleNamespace(course="bend", camera_model="generic", initial_x_m=0., initial_y_m=0.,
                               initial_yaw_rad=0., imu=False, socket="/unused", socket_timeout=1,
                               frames=3, fps=30, plant="ideal", command_delay_ms=50.,
                               rt_subframes=1, scene_output=None)
        # Retain the real capture/command loop and vehicle model, replacing only Isaac and I/O.
        omni = MagicMock()
        peer = MagicMock()
        peer.__enter__.return_value = peer
        replies = [dict(sequence=i, speed_m_per_s=1., steering_rad=0.) for i in range(1, 4)]
        peer.makefile.return_value = io.BytesIO("".join(json.dumps(cmd)+"\n" for cmd in replies).encode())
        headers = []
        with ExitStack() as stack:
            stack.enter_context(patch.dict(sys.modules, {"omni": omni, "omni.usd": omni.usd,
                "omni.replicator": omni.replicator, "omni.replicator.core": omni.replicator.core}))
            for name, value in dict(make_scene=(None,None,[MagicMock(),MagicMock()]), place=None,
                                    stream_header={}, optical_pose=([],[]), capture_pair=(1,b"",b""),
                                    mono8=b"", connect=peer).items():
                stack.enter_context(patch.object(drive, name, return_value=value))
            stack.enter_context(patch.object(drive, "send_capture", side_effect=lambda _,m,*payload: headers.append(m)))
            drive.stream(MagicMock(), args)
        self.assertEqual([m["base_xyz_m"][0] for m in headers[:2]], [0.,0.])
        self.assertEqual([m["active_command_sequence"] for m in headers], [0,0,1])
        self.assertEqual([m["pending_command_count"] for m in headers], [0,1,1])
        self.assertEqual([m["applied_commands"] for m in headers[:2]], [[],[]])
        [event] = headers[2]["applied_commands"]
        self.assertEqual((event["source_sequence"], event["capture_sim_ns"], event["apply_sim_ns"]), (1,0,50_000_000))
        self.assertEqual(headers[2]["command_schedule"], dict(source_sequence=3, capture_sim_ns=66_666_667,
                                                               apply_sim_ns=116_666_667))
        self.assertAlmostEqual(headers[2]["base_xyz_m"][0], 1/60)

    def test_rear_axle_arc_and_midpoint_placement(self):
        # A 2 m rear-axle turning circle, starting at heading zero.
        base = drive.Pose(.16, 0, 0)
        steer = math.atan(.32 / 2)
        for _ in range(50):
            base = drive.advance(base, .8, steer, .05)
        self.assertAlmostEqual(base.yaw, 1.)
        self.assertAlmostEqual(base.x - .16*math.cos(base.yaw), 2*math.sin(1.))
        self.assertAlmostEqual(base.y - .16*math.sin(base.yaw), 2*(1-math.cos(1.)))
        straight = drive.advance(drive.Pose(1, .3, math.pi / 2), .5, 0, 1)
        self.assertAlmostEqual(straight.x, 1.)
        self.assertAlmostEqual(straight.y, .8)
        self.assertEqual(drive.advance(base, 0, -.3, .1), base)

    def test_commands_require_current_frame_and_bounded_finite_inputs(self):
        cmd = b'{"sequence":2,"speed_m_per_s":0.4,"steering_rad":-0.12}\n'
        self.assertEqual(drive.read_command(io.BytesIO(cmd), 2), (.4, -.12))
        for bad in (cmd.replace(b'2,', b'1,'), cmd.replace(b'0.4', b'Infinity'),
                    cmd.replace(b'0.4', b'-1'), cmd.replace(b'-0.12', b'0.56'), cmd[:-1]):
            with self.assertRaises(ValueError):
                drive.read_command(io.BytesIO(bad), 2)


@unittest.skipUnless(Usd, "requires OpenUSD")
class DriveStereo(unittest.TestCase):
    def test_parallel_mounts_and_driven_replay(self):
        stage = Usd.Stage.CreateInMemory()
        translation, rotation, (left, right) = drive.make_scene(stage)
        history = [drive.Pose(.1, -.04, .12), drive.Pose(.21, -.015, .20)]
        for base in history:
            drive.place(translation, rotation, base)
            origin, axes = drive.optical_pose(left)
            right_origin, right_axes = drive.optical_pose(right)
            self.assertEqual(axes, right_axes)
            expected = (base.x - .08*math.cos(base.yaw) - .0325*math.sin(base.yaw),
                        base.y - .08*math.sin(base.yaw) + .0325*math.cos(base.yaw), .34)
            self.assertLess(math.dist(origin, expected), 1e-8)
            forward = (math.cos(math.radians(20))*math.cos(base.yaw),
                       math.cos(math.radians(20))*math.sin(base.yaw), -math.sin(math.radians(20)))
            self.assertLess(math.dist(axes[2], forward), 1e-7)
            baseline = Gf.Vec3d(*right_origin) - Gf.Vec3d(*origin)
            for axis, value in zip(axes, (.065, 0, 0)):
                self.assertAlmostEqual(Gf.Dot(baseline, Gf.Vec3d(*axis)), value)
            for accessor in ("GetFocalLengthAttr", "GetHorizontalApertureAttr", "GetVerticalApertureAttr"):
                self.assertEqual(getattr(left, accessor)().Get(), getattr(right, accessor)().Get())
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "drive.usda"
            drive.save_replay(stage, translation, rotation, history, 15, path)
            replay = Usd.Stage.Open(str(path))
            self.assertFalse(replay.GetCompositionErrors())
            self.assertEqual(replay.GetEndTimeCode(), 1)
            base = replay.GetPrimAtPath(drive.ROBOT)
            self.assertEqual(list(base.GetAttribute("xformOpOrder").Get()),
                             ["xformOp:translate:drive", "xformOp:rotateZ:drive"])
            for i,p in enumerate(history):
                self.assertLess(math.dist(base.GetAttribute("xformOp:translate:drive").Get(i), (p.x,p.y,0)), 1e-8)
            self.assertTrue(replay.GetPrimAtPath("/World/Aggregate/Stone0"))


if __name__ == "__main__":
    unittest.main()
