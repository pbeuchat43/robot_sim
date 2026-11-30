"""Calibrated camera checks through the routed sign and cone capture interfaces."""
from pathlib import Path
import unittest
from unittest.mock import patch

from cone_verifier import ConeVerifier
import render_cones
import render_route
from render_sign import raster_size, stream_header
from route_fixture import CAMERA_MODELS
from route_verifier import RouteVerifier

try:
    from builtin_interfaces.msg import Time
    from pxr import Gf, Usd
    from rclpy.time import Time as RosTime
    from route_tf import RouteTF, load_camera_mount
    from tf2_py import BufferCore
except ImportError:
    Usd = None


@unittest.skipUnless(Usd, "requires OpenUSD and the Jazzy detector workspace")
class PhysicalRouteTests(unittest.TestCase):
    @patch("route_tf.TransformBroadcaster")
    @patch("route_tf.StaticTransformBroadcaster")
    def test_ros_tf_resolves_each_optical_basis_and_lens_offset_at_capture(self, static, dynamic):
        for name in CAMERA_MODELS[1:]:
            with self.subTest(camera=name):
                stage = Usd.Stage.CreateInMemory()
                camera, tr, rot = render_route.make_route_scene(stage, scenario="campus", camera_model=name)
                _, xyz, yaw = render_route.set_pose(tr, rot, 57)
                origin, axes = render_route.optical_pose(camera)
                stamp = Time(sec=19, nanosec=213)
                RouteTF(object(), load_camera_mount("campus", name)).publish(stamp, xyz, yaw)
                tf = BufferCore()
                for t in static.return_value.sendTransform.call_args.args[0]:
                    tf.set_transform_static(t, "test")
                tf.set_transform(dynamic.return_value.sendTransform.call_args.args[0], "test")
                pose = tf.lookup_transform_core("world", "front_camera_optical", RosTime.from_msg(stamp)).transform
                t, q = pose.translation, pose.rotation
                for actual, expected in zip((t.x, t.y, t.z), origin):
                    self.assertAlmostEqual(actual, expected, places=7)
                rotation = Gf.Rotation(Gf.Quatd(q.w, Gf.Vec3d(q.x, q.y, q.z)))
                for i, axis in enumerate(axes):
                    self.assertLess((rotation.TransformDir(Gf.Vec3d.Axis(i)) - Gf.Vec3d(*axis)).GetLength(), 1e-7)

    def test_live_verifiers_check_world_pose_and_measured_rgb_grid(self):
        for name in CAMERA_MODELS[1:]:
            mount = load_camera_mount("campus", name)
            for scenario in ("campus", "cones"):
                with self.subTest(camera=name, scenario=scenario):
                    stage = Usd.Stage.CreateInMemory()
                    if scenario == "campus":
                        plan = render_route.RoutePlan(4)
                        camera, tr, rot = render_route.make_route_scene(stage, scenario="campus", camera_model=name)
                        phase, xyz, yaw = render_route.set_pose(tr, rot, 14, plan=plan)
                        verifier = RouteVerifier(dict(camera_model=name), mount, plan, scenario)
                    else:
                        camera, tr, rot = render_cones.make_scene(
                            stage, render_cones.CAMPUS_MODEL, render_cones.CONE_MODEL, 4, name)
                        xyz, yaw = render_cones.set_pose(tr, rot, 14, 4)
                        phase = "cone_track"
                        verifier = ConeVerifier(dict(camera_model=name), mount, 4, Path("unused"))
                    origin, axes = render_route.optical_pose(camera)
                    header = dict(stream_header(camera, raster_size(camera)), phase=phase,
                                  sequence=14, route_sequence_count=len(verifier.rows),
                                  base_xyz_m=xyz, base_yaw_rad=yaw, optical_frame="front_camera_optical",
                                  usd_optical_origin_world_m=origin, usd_optical_axes_world=axes,
                                  acquisition_ns=1234, route_time_s=13/4)
                    verifier.validate_capture(header)
                    for field in ("width", "height", "fx", "fy", "cx", "cy"):
                        with self.assertRaisesRegex(ValueError, "RGB calibration"):
                            verifier.validate_capture(dict(header, **{field:header[field]+1}))
                    with self.assertRaisesRegex(ValueError, "optical pose|camera differs"):
                        verifier.validate_capture(dict(header, usd_optical_origin_world_m=[0, 0, 0]))


if __name__ == "__main__":
    unittest.main()
