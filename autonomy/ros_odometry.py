# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Prepare the installed Isaac ROS wrapper and consume its atomic camera-body estimates."""
from collections import deque
import hashlib
import json
from pathlib import Path
import time

from camera_setup import FRAMES, OPTICAL_FROM_BODY, STEREO_BODY

ROOT = Path(__file__).resolve().parents[1]


def prepare_ros(prefix, output_folder, namespace, mode, imu_calibration=None):
    prefix = Path(prefix).resolve()
    setup, manifest = prefix/"setup.bash", prefix/"manifest.json"
    if not setup.is_file() or not manifest.is_file():
        raise ValueError(f"ROS odometry prefix {prefix} requires setup.bash and an exact build manifest.json")
    preset = ROOT.parent/"visual_odometry/visual_odometry/config/estimator.yaml"
    config = dict(schema_version=1, mode=mode, camera_backend="isaac", namespace=namespace,
                  camera_node=namespace+"/camera", executor="multi", gravity_source="native",
                  frames=dict(odom="odom", body=STEREO_BODY, **{k: FRAMES[k] for k in ("left","right","imu")}),
                  preset_sha256=hashlib.sha256(preset.read_bytes()).hexdigest(),
                  backend_identity="sha256:"+hashlib.sha256(manifest.read_bytes()).hexdigest())
    if mode == "vio":
        if imu_calibration is None:
            raise ValueError("Isaac ROS VIO requires the actual render's IMU calibration")
        config["imu_calibration"] = {key: float(imu_calibration[key]) for key in
            ("gyro_noise_density", "gyro_random_walk", "accel_noise_density", "accel_random_walk")}
        config["imu_calibration"]["calibration_frequency"] = float(imu_calibration["rate_hz"])
    identity = hashlib.sha256(json.dumps(config, sort_keys=True, separators=(",",":")).encode()).hexdigest()
    path = (Path(output_folder)/"odometry-config.json").resolve()
    path.write_text(json.dumps(config,indent=2)+"\n")
    (path.parent/"odometry-build.json").write_bytes(manifest.read_bytes())
    command = [ROOT.parent/"rgbd_camera/tools/with_local_frames.sh", ROOT/"setup/with-detector.sh", "bash", "-c",
               'source "$1" && shift && exec "$@"', "bash", setup,
               "ros2", "launch", "visual_odometry", "odometry.launch.py", "config_file:="+str(path)]
    return path, identity, command


def motion_history(mode, configuration_id):
    """Use the simulator's camera-body frame convention for the shared ROS consumer."""
    from odometry import RosMotion
    return RosMotion(mode, configuration_id, odom_frame="odom", body_frame=STEREO_BODY,
                     left_optical_from_body=OPTICAL_FROM_BODY)


class RosOdometry:
    def __init__(self, node, namespace, mode, configuration_id):
        from visual_odometry_interfaces.msg import Estimate, Status
        from rclpy.qos import QoSProfile, ReliabilityPolicy

        self.node = node
        self.history = motion_history(mode,configuration_id)
        self.estimates = deque(maxlen=32)
        self.status = None
        qos = QoSProfile(depth=32,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.estimate_sub = node.create_subscription(Estimate,namespace+"/odometry/estimate",lambda message: self.estimates.append(message),qos)
        self.status_sub = node.create_subscription(Status,namespace+"/odometry/status",self.observe_status,qos)

    def observe_status(self, status):
        if self.status is None or status.observed_ns > self.status.observed_ns:
            self.status = status

    def discovered(self):
        return self.estimate_sub.get_publisher_count() == self.status_sub.get_publisher_count() == 1

    def receive(self, capture, base_from_left, sensor_ns, deadline_ns):
        import rclpy
        estimate = None
        reason = "estimate_timeout"
        while (now := time.monotonic_ns()) < deadline_ns:
            status = self.status
            if not self.discovered():
                reason = "estimator_publishers_unavailable"
                break
            if status is not None and (status.configuration_id != self.history.configuration_id or
                                       status.clock_domain != capture.left.clock_domain or status.state == "error"):
                reason = "estimator_health_error"
                break
            matched = [e for e in self.estimates if e.capture == capture]
            if matched and status is not None and 0 <= now-status.observed_ns <= min(status.expires_after_ns,1_000_000_000):
                if len(matched) != 1:
                    reason = "duplicate_estimate"
                    break
                candidate = matched[0]
                if not capture.left.acquisition_ns <= candidate.published_ns <= now:
                    reason = "invalid_estimate_time"
                    break
                # Status is periodic and can lag the atomic pose across a restart.
                # Only newer loss or a newer generation invalidates a matched output.
                if status.observed_ns >= candidate.published_ns and (
                        status.state != "tracking" or
                        (status.estimator_generation,status.association_epoch) !=
                        (candidate.estimator_generation,candidate.association_epoch)):
                    reason = status.reason or "estimator_health_lost"
                    break
                estimate = candidate
                break
            rclpy.spin_once(self.node,timeout_sec=min(.005,(deadline_ns-now)/1e9))
        return self.history.update(capture,estimate,base_from_left,sensor_ns,reason)
