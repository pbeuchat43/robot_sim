#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Drive using the Jazzy cone detector and the selected ego-motion mode."""
import argparse
import json
import math
import os
from pathlib import Path
import socket
import sys
import time

import numpy as np
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rgbd_camera_interfaces.msg import Frame
from rgbd_object_detector_interfaces.msg import CaptureDetections

ROOT = Path(__file__).resolve().parents[1]
isaac = Path(os.getenv("ISAAC_SIM_ROOT", ROOT / ".local/isaac-sim-6.2.0"))
sys.path.append(str(isaac / "exts/omni.pip.compute/pip_prebundle"))
import cv2
sys.path.insert(0, str(ROOT / "perception"))
from adapter import Verification, key, make_frame, read_capture, read_exact, require
from route_tf import load_camera_mount
from camera_setup import CAMERA_MODELS, base_from_mount, check_grids, from_left, load_profile, mount_from_imu, stereo_pair
from imu import profile as imu_profile
from odometry import StereoVO, base_from_left_camera
from policy import Policy


def observations(result, frame, base_from_camera):
    """Transform the detector's valid blue cone surface points to the car's FLU frame."""
    points = []
    for idx, (det, estimate) in enumerate(zip(result.detections.detections, result.spatial)):
        require(estimate.detection_index == idx and det.header == frame.rgb.header and len(det.results) == 1,
                "detector spatial estimate differs from source detection")
        if det.results[0].hypothesis.class_id != "blue_cone" or not estimate.valid:
            continue
        u, v, z = estimate.position.x, estimate.position.y, estimate.position.z
        x, y, h, _ = base_from_camera @ [u, v, z, 1.]
        # An 80 mm cone is close to the floor. Background ROIs and hits on the
        # vehicle body can produce a valid raster depth with implausible height.
        if all(map(math.isfinite, (x, y, h))) and x > 0 and -.025 <= h <= .14:
            points.append([x, y])
    return points


def main(args):
    run = args.run
    if args.record_camera:
        (run / "camera").mkdir()
    rclpy.init(args=[])
    physical = load_profile(args.camera_model) if args.camera_model != "generic" else None
    remaps = ["--ros-args", "-r", f"/tf_static:={args.namespace}/tf_static"] if physical else None
    node = rclpy.create_node("sim_cone_autonomy", cli_args=remaps)
    qos = QoSProfile(depth=4, reliability=ReliabilityPolicy.BEST_EFFORT)
    publisher = node.create_publisher(Frame, args.namespace + "/camera/frames", qos)
    if args.odometry == "vio":
        from imu_publisher import CameraImuPublisher
        imu_publisher = CameraImuPublisher(node, args.namespace, publish_relative_tf=not physical)
    received = {}
    def collect(msg):
        observed_ns = time.monotonic_ns()
        received[key(msg.capture)] = (msg, observed_ns)
        if len(received) > 4:
            received.pop(next(iter(received)))
    subscription = node.create_subscription(CaptureDetections, args.namespace + "/detector/capture_detections", collect, qos)
    verification = Verification(ROOT / ".local/models/cones.engine", ROOT.parent / "rgbd_object_detector/models/cones.json",
                                {}, run, model_key="cones")
    boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    epoch_offset = time.time_ns() - time.monotonic_ns()
    mount = load_camera_mount("campus")
    policy, vo, previous_meta = Policy(speed_m_s=args.speed_m_s, adaptive=args.adaptive), None, None
    # The no-odometry controller can use its own last issued speed, including when
    # command delivery is delayed. Application records and plant state are for evaluation.
    previous_speed = 0.
    try:
        deadline = time.monotonic() + 40
        while not publisher.get_subscription_count() or not subscription.get_publisher_count():
            require(time.monotonic() < deadline, "timed out discovering detector endpoints")
            rclpy.spin_once(node, timeout_sec=.05)
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as listener:
            listener.bind(str(args.socket))
            listener.listen(1)
            listener.settimeout(120)
            conn, _ = listener.accept()
            with conn, conn.makefile("rb", buffering=0) as stream, (run / "frames.jsonl").open("w") as log:
                conn.settimeout(30)
                for seq in range(1, args.frames + 1):
                    capture = read_capture(stream, 1_048_576 if args.odometry == "vio" else 16384)
                    require(capture is not None, "renderer closed before last capture")
                    m = capture.meta
                    require(m["sequence"] == seq, "unexpected capture sequence")
                    require(m.get("camera_model", "generic") == args.camera_model, "unexpected camera model")
                    if physical:
                        check_grids(m, physical)
                    baseline = m["stereo_baseline_m"]
                    require(.001 < baseline < .5, "invalid stereo baseline")
                    if previous_meta:
                        for field in ("generation", "width", "height", "fx", "fy", "cx", "cy", "stereo_baseline_m"):
                            require(m[field] == previous_meta[field], "changed stereo identity or calibration")
                        require(m["acquisition_ns"] > previous_meta["acquisition_ns"], "non-increasing capture timestamp")
                        if args.odometry == "vio":
                            require(m["imu_calibration"] == previous_meta["imu_calibration"], "changed IMU calibration")
                    previous_meta = m
                    left_gray, right = stereo_pair(stream, capture, read_exact)
                    input_ready_ns = time.monotonic_ns()
                    frame = make_frame(capture, boot, epoch_offset, "autonomy")
                    publish_start_ns = time.monotonic_ns()
                    publisher.publish(frame)
                    publish_end_ns = time.monotonic_ns()
                    if seq == 1:
                        if physical:
                            from imu_publisher import publish_rig_tf

                            base_mount = base_from_mount(mount)
                            base_from_camera = base_mount @ physical.rgb.mount_from_optical
                            rig = dict(baseline_m=baseline, base_from_left=base_mount @ physical.left.mount_from_optical,
                                       left_from_right=from_left(physical.left.mount_from_optical, physical.right.mount_from_optical),
                                       right_intrinsics=m["stereo_right"])
                            stereo = m["stereo_left"]
                            config = m.get("imu_calibration") or imu_profile(camera_model=args.camera_model)
                            # Keep the transient-local writer alive for late joining tf2 consumers.
                            rig_tf = publish_rig_tf(node, physical, mount, m["acquisition_ns"]+epoch_offset,
                                                    mount_from_imu(physical, config))
                        else:
                            rig = dict(midpoint_xyz=mount["translation_m"], pitch_rad=mount["rotation_rpy_rad"][1],
                                       baseline_m=baseline)
                            base_from_camera = base_from_left_camera(**rig)
                            stereo = m
                        if args.odometry != "off":
                            inertial = dict(inertial=True, imu_calibration=m["imu_calibration"]) if args.odometry == "vio" else {}
                            vo = StereoVO(fx=stereo["fx"], fy=stereo["fy"], cx=stereo["cx"], cy=stereo["cy"], **rig, **inertial)
                    odometry_start_ns = time.monotonic_ns() if vo is not None else None
                    if args.odometry == "off":
                        motion = dict(valid=False, delta=None, backend="disabled", reason="odometry_disabled")
                    elif args.odometry == "vio":
                        motion = vo.update(left_gray,right,m["stereo_timestamp_ns"],imu_samples=m["imu_samples"])
                    else:
                        motion = vo.update(left_gray, right, m["acquisition_ns"])
                    odometry_end_ns = time.monotonic_ns() if vo is not None else None
                    identity = key(frame.capture)
                    until = m["acquisition_ns"] / 1e9 + .5
                    while identity not in received and time.monotonic() < until:
                        rclpy.spin_once(node, timeout_sec=.01)
                    msg, callback_ns = received.pop(identity, (None, None))
                    points = []
                    if msg is not None:
                        verification.check_result(frame, msg)
                        points = observations(msg, frame, base_from_camera)
                    delta = motion["delta"] if motion["valid"] else None
                    policy_start_ns = time.monotonic_ns()
                    decision = policy.step(delta=delta, observations=points, dt=m["dt_s"],
                                           uncompensated_speed_m_s=previous_speed if args.odometry=="off" else None)
                    policy_end_ns = time.monotonic_ns()
                    speed, steer = decision["speed_m_s"], decision["steering_rad"]
                    age_ns = time.monotonic_ns() - m["acquisition_ns"]
                    fresh = msg is not None and age_ns <= msg.max_frame_age_ns
                    if not fresh or (args.odometry != "off" and not motion["valid"]):
                        speed = steer = 0.
                    previous_speed = speed
                    command = dict(sequence=seq, speed_m_s=speed, steering_rad=steer)
                    conn.sendall((json.dumps(command, allow_nan=False) + "\n").encode())
                    command_sent_ns = time.monotonic_ns()
                    # All instants use host CLOCK_MONOTONIC. The detector reports its three
                    # stage durations. Its callback runs when this controller next spins.
                    timing = dict(rgbd_ready_ns=m["rgbd_ready_ns"], render_ready_ns=m["render_ready_ns"],
                                  controller_input_ready_ns=input_ready_ns, frame_publish_start_ns=publish_start_ns,
                                  frame_publish_end_ns=publish_end_ns, detector_callback_ns=callback_ns,
                                  odometry_start_ns=odometry_start_ns, odometry_end_ns=odometry_end_ns,
                                  policy_start_ns=policy_start_ns, policy_end_ns=policy_end_ns, command_sent_ns=command_sent_ns)
                    for field in ("started_ns","completed_ns","preprocess_ns","inference_ns","postprocess_ns"):
                        timing["detector_"+field] = getattr(msg,field) if msg is not None else None
                    # Simulator truth is logged only after the command has been issued.
                    row = dict(sequence=seq, acquisition_ns=m["acquisition_ns"], generation=m["generation"], timing=timing,
                               simulation_time_s=m["simulation_time_s"], truth_xy_yaw=[*m["base_xyz_m"][:2], m["base_yaw_rad"]],
                               detector_matched=msg is not None, input_fresh=fresh, command_age_ms=age_ns/1e6,
                               detections=len(msg.spatial) if msg else 0,
                               detector_age_ms=msg.source_age_ns/1e6 if msg else None, observations=points,
                               odometry_mode=args.odometry, vo=motion, policy=decision, command=command, plant=m["plant"],
                               command_schedule=dict(m["command_schedule"], speed_m_s=speed, steering_rad=steer),
                               applied_commands=m["applied_commands"], active_command_sequence=m["active_command_sequence"],
                               pending_command_count=m["pending_command_count"])
                    if physical and seq == 1:
                        row["camera_calibration"] = dict(model=args.camera_model, rgb={k:m[k] for k in ("width","height","fx","fy","cx","cy")},
                            left=m["stereo_left"], right=m["stereo_right"], baseline_m=baseline, optical_frame=m["optical_frame"],
                            base_from_rgb=base_from_camera.tolist(), base_from_left=rig["base_from_left"].tolist(),
                            left_from_right=rig["left_from_right"], usd_rgb_origin_world_m=m["usd_optical_origin_world_m"],
                            usd_rgb_axes_world=m["usd_optical_axes_world"])
                    if args.odometry == "vio":
                        row.update(stereo_timestamp_ns=m["stereo_timestamp_ns"], imu_samples=m["imu_samples"])
                        if seq == 1:
                            row["imu_calibration"] = m["imu_calibration"]
                        imu_publisher.publish(m, epoch_offset, left_gray, right)
                    log.write(json.dumps(row, allow_nan=False, separators=(",", ":")) + "\n")
                    if seq in (1, args.frames//2, args.frames):
                        cv2.imwrite(str(run / f"{'rgb' if physical else 'left'}-{seq:04}.png"), capture.bgr)
                    if args.record_camera:
                        stride = max(1, math.ceil(1. / (6 * m["dt_s"])))
                        if (seq - 1) % stride == 0:
                            saved = cv2.imwrite(str(run / "camera" / f"{seq:06}.jpg"), capture.bgr,
                                                [cv2.IMWRITE_JPEG_QUALITY, 90])
                            require(saved, "could not save the camera sample")
                    if seq % 20 == 0:
                        print(f"Frame {seq}, {len(points)} observations, speed {speed:.2f}, steering {steer:.3f}", flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--socket", type=Path, required=True)
    parser.add_argument("--run", type=Path, required=True)
    parser.add_argument("--frames", type=int, required=True)
    parser.add_argument("--namespace", required=True)
    parser.add_argument("--record-camera", action="store_true")
    parser.add_argument("--speed-m-s", type=float, default=.5)
    parser.add_argument("--adaptive", action="store_true")
    parser.add_argument("--camera-model", choices=CAMERA_MODELS, default="generic")
    parser.add_argument("--odometry", choices=("vo","vio","off"), default="vo")
    main(parser.parse_args())
