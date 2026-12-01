# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Publish rectified stereo and camera-housing IMU measurements on their shared sensor clock."""
from array import array
from hashlib import sha256
import json
from time import monotonic_ns

from camera_setup import FRAMES, GRID, OPTICAL_FROM_BODY, STEREO_BODY
from rgbd_camera_interfaces.msg import Status, StereoCapture
from policy_parameters import PARAMS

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


def camera_messages(meta, frame_id, stamp_ns, pixels, baseline, crop_at_480=0):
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
    # The rectified NVIDIA wrapper reads the feature border from CameraInfo.roi.
    # Pixels, principal point, and the projection grid remain at full resolution.
    info.roi.width = image.width
    info.roi.height = image.height-round(image.height*crop_at_480/480)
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
                 first_sensor_ns, first_ros_ns, left_from_right=None):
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
        if left_from_right is None:
            left_from_right = np.eye(4)
            left_from_right[0, 3] = baseline
        else:
            left_from_right = np.asarray(left_from_right, dtype=float)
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
    """Publish the render and its identity on the camera contract accepted by visual_odometry."""

    def __init__(self, node, namespace, publish_relative_tf=True, inertial=True, publish_body_tf=False):
        qos = QoSProfile(depth=256, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = node.create_publisher(Imu, namespace + "/camera/imu/combined", qos) if inertial else None
        camera_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.stereo = {}
        for side in ("left","right"):
            prefix = f"{namespace}/camera/stereo/{side}"
            self.stereo[side] = (node.create_publisher(Image,prefix+"/image",camera_qos),
                                 node.create_publisher(CameraInfo,prefix+"/camera_info",camera_qos))
        self.capture_pub = node.create_publisher(StereoCapture, namespace+"/camera/stereo/capture", camera_qos)
        self.status_pub = node.create_publisher(Status, namespace+"/camera/status", camera_qos)
        self.crop_at_480 = PARAMS.odometry.bottom_crop_px_at_480
        self.publish_relative_tf = publish_relative_tf
        self.publish_body_tf = publish_body_tf
        self.tf = StaticTransformBroadcaster(node) if publish_relative_tf or publish_body_tf else None
        self.sensor_epoch_ns = None
        self.calibration_id = None
        self.imu_count = 0
        self.stereo_count = 0
        self.last_imu_host_ns = 0

    def discovered(self):
        inputs = [self.capture_pub, *(p for pair in self.stereo.values() for p in pair)]
        if self.pub is not None:
            inputs.append(self.pub)
        return all(pub.get_subscription_count() for pub in inputs)

    def status(self, generation, boot_id, unix_offset_ns, acquisition_ns=0):
        status = Status()
        status.source_id, status.generation = "isaac-sim:rgbd", generation
        status.backend, status.clock_domain = "isaac_sim_rtx", "linux_monotonic:"+boot_id
        status.clock_state = "locked"
        status.timestamp_policy = "render_host_acquisition_fixed_sim_exposure_epoch"
        status.state = "streaming" if acquisition_ns else "initializing"
        status.stereo_enabled = True
        status.stereo_state = "streaming" if acquisition_ns else "starting"
        status.stereo_pairs = self.stereo_count
        status.frames = status.pairs_received = self.stereo_count
        status.imu_enabled = status.combined_imu_enabled = self.pub is not None
        status.imu_state = status.combined_imu_state = (
            ("streaming" if self.imu_count else "starting") if status.imu_enabled else "disabled")
        status.combined_imu_samples = self.imu_count
        status.last_combined_imu_ns = self.last_imu_host_ns
        status.observed_ns = monotonic_ns()
        status.last_stereo_ns = status.last_acquisition_ns = acquisition_ns
        status.last_pair_received_ns = status.observed_ns if acquisition_ns else 0
        status.expires_after_ns = 1_000_000_000
        status.max_frame_age_ns = 500_000_000
        status.pairing_tolerance_ns = 1_000_000
        set_stamp(status.header.stamp, status.observed_ns+unix_offset_ns)
        self.status_pub.publish(status)

    def publish(self, meta, unix_offset_ns, left_gray, right_gray, *, left_from_right=None):
        sensor_ns = meta["stereo_timestamp_ns"]
        acquired = meta["acquisition_ns"]
        baseline = meta["stereo_baseline_m"]
        cal = meta.get("imu_calibration", {})
        if self.sensor_epoch_ns is None:
            first_ros_stamp = acquired + unix_offset_ns
            self.sensor_epoch_ns = first_ros_stamp - sensor_ns
            # Renderer calibration is fixed for this session. Exclude the moving vehicle mount.
            grids = [{k: meta.get("stereo_"+side,meta)[k] for k in GRID} for side in ("left","right")]
            settings = dict(model=meta.get("camera_model","generic"), grids=grids, baseline_m=baseline,
                            left_from_right=left_from_right, left_from_imu=cal.get("left_from_imu"),
                            frames=FRAMES, rectified=True, bottom_crop_px_at_480=self.crop_at_480)
            self.calibration_id = "isaac-stereo-sha256:"+sha256(json.dumps(settings, sort_keys=True,
                separators=(",",":"), allow_nan=False).encode()).hexdigest()
            transforms = []
            if self.publish_relative_tf:
                right_offset, right_rotation = [baseline,0.,0.], [0.,0.,0.,1.]
                if left_from_right is not None:
                    right_rotation = Rotation.from_matrix([row[:3] for row in left_from_right[:3]]).as_quat()
                    right_offset = [row[3] for row in left_from_right[:3]]
                transforms.append(transform(FRAMES["left"],FRAMES["right"],first_ros_stamp,right_offset,right_rotation))
                if self.pub is not None:
                    matrix = cal["left_from_imu"]
                    imu_rotation = Rotation.from_matrix([row[:3] for row in matrix[:3]]).as_quat()
                    transforms.append(transform(FRAMES["left"],cal["frame_id"],first_ros_stamp,
                                                [row[3] for row in matrix[:3]],imu_rotation))
            if self.publish_body_tf:
                quat = Rotation.from_matrix([row[:3] for row in OPTICAL_FROM_BODY[:3]]).as_quat()
                transforms.append(transform(FRAMES["left"],STEREO_BODY,first_ros_stamp,[0.,0.,0.],quat))
            if transforms:
                self.tf.sendTransform(transforms)
        for sample in meta.get("imu_samples", []):
            msg = Imu()
            set_stamp(msg.header.stamp, self.sensor_epoch_ns+sample["timestamp_ns"])
            msg.header.frame_id = cal["frame_id"]
            msg.orientation_covariance[0] = -1.
            msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = sample["angular_velocity_rad_per_s"]
            msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = sample["specific_force_m_per_s2"]
            self.pub.publish(msg)
            self.imu_count += 1
            self.last_imu_host_ns = acquired
        stamp = self.sensor_epoch_ns+sensor_ns
        capture = StereoCapture()
        capture.calibration_id = self.calibration_id
        capture.rectified, capture.pairing_tolerance_ns = True, 1_000_000
        set_stamp(capture.header.stamp, stamp)
        capture.header.frame_id = FRAMES["left"]
        received = monotonic_ns()
        images = []
        for side, pixels, offset in (("left",left_gray,0.),("right",right_gray,baseline)):
            image, info = camera_messages(meta.get("stereo_"+side,meta),FRAMES[side],stamp,pixels,offset,self.crop_at_480)
            image_pub, info_pub = self.stereo[side]
            info_pub.publish(info)
            images.append((image_pub,image))
            ref = getattr(capture, side)
            ref.source_id, ref.generation, ref.stream_id = "isaac-sim:rgbd", meta["generation"], "stereo_"+side
            ref.sequence, ref.acquisition_ns, ref.received_ns = meta["sequence"], acquired, received
            ref.clock_domain, ref.unix_offset_ns = "linux_monotonic:"+meta["boot_id"], unix_offset_ns
            ref.exposure_midpoint_ns = stamp-unix_offset_ns
        for publisher, image in images:
            publisher.publish(image)
        self.capture_pub.publish(capture)
        self.stereo_count += 1
        self.status(meta["generation"], meta["boot_id"], unix_offset_ns, acquired)
        return capture
