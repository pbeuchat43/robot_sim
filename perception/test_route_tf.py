"""Check the exact transforms delivered to the ROS broadcasters with a tf2 buffer."""
import math
import unittest
from unittest.mock import patch

from builtin_interfaces.msg import Time
from tf2_py import BufferCore
from rclpy.time import Time as RosTime

from route_tf import RouteTF, load_camera_mount


class RouteFrameTree(unittest.TestCase):
    @patch("route_tf.TransformBroadcaster")
    @patch("route_tf.StaticTransformBroadcaster")
    def test_campus_tf_uses_rear_optical_midpoint_and_aims_twenty_degrees_down(self, static, dynamic):
        publisher = RouteTF(object(), load_camera_mount("campus"))
        stamp = Time(sec=13, nanosec=41)
        publisher.publish(stamp, [1., 2., 0.], math.pi/2)
        buffer = BufferCore()
        for t in static.return_value.sendTransform.call_args.args[0]:
            buffer.set_transform_static(t, "campus_test")
        buffer.set_transform(dynamic.return_value.sendTransform.call_args.args[0], "campus_test")
        pose = buffer.lookup_transform_core("world", "front_camera_optical", RosTime.from_msg(stamp)).transform
        self.assertAlmostEqual(pose.translation.x, 1.)
        self.assertAlmostEqual(pose.translation.y, 1.92)
        self.assertAlmostEqual(pose.translation.z, .34)
        q = pose.rotation
        self.assertAlmostEqual(2*(q.x*q.z + q.w*q.y), 0.)
        self.assertAlmostEqual(2*(q.y*q.z - q.w*q.x), math.cos(math.radians(20)))
        self.assertAlmostEqual(1 - 2*(q.x*q.x + q.y*q.y), -math.sin(math.radians(20)))

    @patch("route_tf.TransformBroadcaster")
    @patch("route_tf.StaticTransformBroadcaster")
    def test_lookup_uses_capture_stamp_and_optical_axes(self, static, dynamic):
        publisher = RouteTF(object())
        buffer = BufferCore()
        pose1, pose2 = Time(sec=12, nanosec=100), Time(sec=12, nanosec=200)
        publisher.publish(pose1, [0., 0., 0.], 0.)
        publisher.publish(pose2, [1., 2., 0.], math.pi / 2)
        for t in static.return_value.sendTransform.call_args.args[0]:
            buffer.set_transform_static(t, "test")
        for call in dynamic.return_value.sendTransform.call_args_list:
            buffer.set_transform(call.args[0], "test")

        def pose_at(stamp):
            return buffer.lookup_transform_core("world", "front_camera_optical", RosTime.from_msg(stamp)).transform

        a = pose_at(pose1)
        b = pose_at(pose2)
        self.assertAlmostEqual(a.translation.x, .12)
        self.assertAlmostEqual(b.translation.x, 1.)
        self.assertAlmostEqual(b.translation.y, 2.12)
        self.assertAlmostEqual(b.translation.z, .18)
        # Rotate the optical +Z unit vector by the recovered quaternion.
        q = b.rotation
        self.assertAlmostEqual(2*(q.x*q.z + q.w*q.y), 0.)
        self.assertAlmostEqual(2*(q.y*q.z - q.w*q.x), 1.)
        self.assertAlmostEqual(1 - 2*(q.x*q.x + q.y*q.y), 0.)
