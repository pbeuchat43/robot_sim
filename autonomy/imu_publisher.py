# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Publish rectified stereo and camera-housing IMU measurements on their shared sensor clock."""
from array import array

from geometry_msgs.msg import Quaternion, TransformStamped, Vector3
from rclpy.qos import QoSProfile, ReliabilityPolicy
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, Imu
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


def set_stamp(stamp, ns):
    stamp.sec, stamp.nanosec = divmod(ns, 10**9)


def transform(parent, child, stamp_ns, xyz, xyzw):
    msg = TransformStamped()
    msg.header.frame_id, msg.child_frame_id = parent, child
    set_stamp(msg.header.stamp, stamp_ns)
    msg.transform.translation = Vector3(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))
    msg.transform.rotation = Quaternion(x=float(xyzw[0]), y=float(xyzw[1]), z=float(xyzw[2]), w=float(xyzw[3]))
    return msg


def camera_messages(meta, frame_id, stamp_ns, pixels, baseline):
    image = Image()
    image.header.frame_id = frame_id
    set_stamp(image.header.stamp, stamp_ns)
    image.height, image.width = meta["height"], meta["width"]
    image.encoding, image.step = "mono8", image.width
    image.data = array("B", pixels.tobytes())
    info = CameraInfo()
    info.header, info.height, info.width = image.header, image.height, image.width
    fx,fy,cx,cy = (float(meta[k]) for k in ("fx","fy","cx","cy"))
    info.distortion_model, info.d = "plumb_bob", [0.]*5
    info.k = [fx,0.,cx,0.,fy,cy,0.,0.,1.]
    info.r = [1.,0.,0.,0.,1.,0.,0.,0.,1.]
    info.p = [fx,0.,cx,-fx*baseline,0.,fy,cy,0.,0.,0.,1.,0.]
    return image, info


def publish_rig_tf(node, profile, mount, stamp_ns, calibrated_imu):
    from camera_setup import FRAMES, base_from_mount
    import numpy as np

    broadcaster = StaticTransformBroadcaster(node)
    frames = [(mount["parent_frame"], mount["child_frame"], base_from_mount(mount))]
    for side in ("rgb", "left", "right"):
        frames.append((mount["child_frame"], FRAMES[side], getattr(profile,side).mount_from_optical))
    frames.append((mount["child_frame"], FRAMES["imu"], calibrated_imu))
    messages = []
    for parent, child, matrix in frames:
        pose = np.asarray(matrix,dtype=float)
        quat = Rotation.from_matrix(pose[:3,:3]).as_quat()
        messages.append(transform(parent, child, stamp_ns, pose[:3,3], quat))
    broadcaster.sendTransform(messages)
    return broadcaster


class PanRigPublisher:
    """Broadcast the estimated rig pose at each topic's actual ROS timestamp.

    Detector RGB-D headers use host acquisition time. Stereo/IMU headers preserve
    native sensor intervals independently of render speed. Distinct optical frame
    names allow both time lines to coexist in the same TF tree.
    """
    def __init__(self, node, mount, neutral_rgb, neutral_left, baseline, left_from_imu,
                 first_sensor_ns, first_ros_ns):
        import numpy as np
        from camera_setup import FRAMES, base_from_mount

        self.base = mount["parent_frame"]
        self.mount = mount["child_frame"]
        self.left = FRAMES["left"]
        self.base_from_mount = base_from_mount(mount)
        self.base_from_left = neutral_left
        self.epoch = first_ros_ns - first_sensor_ns
        self.static = StaticTransformBroadcaster(node)
        self.moving = TransformBroadcaster(node)
        mount_from_rgb = np.linalg.solve(self.base_from_mount, neutral_rgb)
        left_from_right = np.eye(4)
        left_from_right[0, 3] = baseline
        fixed = [(self.mount, FRAMES["rgb"], mount_from_rgb), (self.left, FRAMES["right"], left_from_right)]
        if left_from_imu is not None:
            fixed.append((self.left, FRAMES["imu"], np.asarray(left_from_imu)))
        self.static.sendTransform([self.message(p, c, first_ros_ns, m) for p, c, m in fixed])

    @staticmethod
    def message(parent, child, stamp, pose):
        return transform(parent, child, stamp, pose[:3,3], Rotation.from_matrix(pose[:3,:3]).as_quat())

    def publish(self, servo, host_stamp_ns, exposure_ns, samples):
        from pan_servo import panned_transform

        mount = panned_transform(self.base_from_mount, servo.angle_at(exposure_ns))
        messages = [self.message(self.base, self.mount, host_stamp_ns, mount)]
        stamps = [s["timestamp_ns"] for s in samples]
        if not stamps or stamps[-1] != exposure_ns:
            stamps.append(exposure_ns)
        for stamp in stamps:
            left = panned_transform(self.base_from_left, servo.angle_at(stamp))
            messages.append(self.message(self.base, self.left, self.epoch+stamp, left))
        self.moving.sendTransform(messages)


class CameraImuPublisher:
    def __init__(self, node, namespace, publish_relative_tf=True):
        qos = QoSProfile(depth=256, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = node.create_publisher(Imu, namespace + "/camera/imu/combined", qos)
        camera_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.stereo = {}
        for side in ("left","right"):
            prefix = f"{namespace}/camera/stereo/{side}"
            self.stereo[side] = (node.create_publisher(Image,prefix+"/image",camera_qos),
                                 node.create_publisher(CameraInfo,prefix+"/camera_info",camera_qos))
        self.tf = StaticTransformBroadcaster(node) if publish_relative_tf else None
        self.sensor_epoch_ns = None

    def publish(self, meta, unix_offset_ns, left_gray, right_gray):
        sensor_ns = meta["stereo_timestamp_ns"]
        left_frame = "front_camera_left_optical"
        right_frame = "front_camera_right_optical"
        baseline = meta["stereo_baseline_m"]
        cal = meta["imu_calibration"]
        if self.sensor_epoch_ns is None:
            # Use Unix epochs for compatibility; preserve every physical sensor interval.
            first_ros_stamp = meta["acquisition_ns"] + unix_offset_ns
            self.sensor_epoch_ns = first_ros_stamp - sensor_ns
            if self.tf:
                matrix = cal["left_from_imu"]
                imu_rotation = Rotation.from_matrix([row[:3] for row in matrix[:3]]).as_quat()
                self.tf.sendTransform([
                    transform(left_frame,cal["frame_id"],first_ros_stamp,[row[3] for row in matrix[:3]],imu_rotation),
                    transform(left_frame,right_frame,first_ros_stamp,[baseline,0.,0.],[0.,0.,0.,1.]),
                ])
        for sample in meta["imu_samples"]:
            msg = Imu()
            set_stamp(msg.header.stamp, self.sensor_epoch_ns+sample["timestamp_ns"])
            msg.header.frame_id = cal["frame_id"]
            msg.orientation_covariance[0] = -1.
            msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = sample["angular_velocity_rad_s"]
            msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = sample["specific_force_m_s2"]
            self.pub.publish(msg)
        stamp = self.sensor_epoch_ns+sensor_ns
        for side, frame_id, pixels, offset in (("left",left_frame,left_gray,0.),("right",right_frame,right_gray,baseline)):
            image, info = camera_messages(meta.get("stereo_"+side,meta),frame_id,stamp,pixels,offset)
            image_pub, info_pub = self.stereo[side]
            info_pub.publish(info)
            image_pub.publish(image)
