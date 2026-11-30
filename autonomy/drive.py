#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Drive using the Jazzy cone detector and the selected ego-motion mode."""
import argparse
from copy import copy
import importlib.util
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
from cone_geometry import flat_floor_box
from stereo_recording import save_pair
from route_tf import load_camera_mount
from camera_setup import CAMERA_MODELS, base_from_mount, check_grids, from_left, load_profile, mount_from_imu, stereo_pair
from imu import profile as imu_profile
from odometry import StereoVO, base_from_left_camera
from motion_filter import FILTER_VERSIONS, MotionFilter
from pan_imu import ChassisIMU
from pan_policy import PAN_RULES, PanPolicy
from pan_servo import PAN_PIVOT_M, PanServo, pan_enabled, panned_transform
from policy import Policy
from policy_parameters import PARAMS
from reposition_recovery import RepositionRecovery, estimate_floor


def observations(result, frame, base_from_camera, evidence=None):
    """Transform admitted cone surface points to the car's FLU frame."""
    obs = PARAMS.observation
    points = []
    depth = np.frombuffer(frame.depth.data,dtype="<u2").reshape(frame.depth.height,frame.depth.step//2)[:, :frame.depth.width]
    for idx, (det, estimate) in enumerate(zip(result.detections.detections, result.spatial)):
        require(estimate.detection_index == idx and det.header == frame.rgb.header and len(det.results) == 1,
                "detector spatial estimate differs from source detection")
        if det.results[0].hypothesis.class_id != obs.class_id or not estimate.valid:
            continue
        u, v, z = estimate.position.x, estimate.position.y, estimate.position.z
        x, y, h, _ = base_from_camera @ [u, v, z, 1.]
        # An 80 mm cone is close to the floor. Background ROIs and hits on the
        # vehicle body can produce a valid raster depth with implausible height.
        if (all(map(math.isfinite, (x, y, h))) and x > obs.min_forward_m
                and obs.min_height_m <= h <= obs.max_height_m):
            box = det.bbox
            bounds = [box.center.position.x,box.center.position.y,box.size_x,box.size_y]
            floor = bool(z <= obs.floor_check_max_depth_m and h <= obs.floor_check_max_height_m and
                         flat_floor_box(depth,frame.rgb_info.k,base_from_camera[2,:3],bounds))
            if not floor:
                points.append([x, y])
            if evidence is not None:
                evidence.append(dict(xyz_m=[x,y,h],score=det.results[0].hypothesis.score,flat_floor=floor,
                                     bbox_xywh=bounds,
                                     optical_depth_m=z))
    return points


def main(args):
    run = args.run
    if args.record_camera:
        (run / "camera").mkdir()
    if getattr(args, "record_stereo", False):
        (run / "stereo").mkdir()
    rclpy.init(args=[])
    pan_rule = getattr(args, "pan_rule", PARAMS.modes.pan_rule)
    pan = PanPolicy(pan_rule) if pan_enabled(pan_rule, PARAMS.pan.search_cycles) else None
    servo = PanServo() if pan else None
    chassis_imu = None
    delay_ns = round(args.command_delay_ms * 1e6) if pan else 0
    if delay_ns < 0:
        raise ValueError("Negative capture-to-command delay")
    physical = load_profile(args.camera_model) if args.camera_model != "generic" else None
    remaps = ["--ros-args", "-r", f"/tf_static:={args.namespace}/tf_static"] if physical or pan else None
    if pan:
        remaps.extend(["-r", f"/tf:={args.namespace}/tf"])
    node = rclpy.create_node("sim_cone_autonomy", cli_args=remaps)
    qos = QoSProfile(depth=PARAMS.capture.result_cache_depth, reliability=ReliabilityPolicy.BEST_EFFORT)
    publisher = node.create_publisher(Frame, args.namespace + "/camera/frames", qos)
    if args.odometry == "vio":
        from imu_publisher import CameraImuPublisher
        imu_publisher = CameraImuPublisher(node, args.namespace, publish_relative_tf=not (physical or pan))
    received = {}
    def collect(msg):
        observed_ns = time.monotonic_ns()
        received[key(msg.capture)] = (msg, observed_ns)
        if len(received) > PARAMS.capture.result_cache_depth:
            received.pop(next(iter(received)))
    subscription = node.create_subscription(CaptureDetections, args.namespace + "/detector/capture_detections", collect, qos)
    verification = Verification(ROOT / ".local/models/cones.engine", ROOT.parent / "rgbd_object_detector/models/cones.json",
                                {}, run, model_key="cones")
    boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    epoch_offset = time.time_ns() - time.monotonic_ns()
    mount = load_camera_mount("campus")
    policy_args = dict(speed_m_s=args.speed_m_s, adaptive=args.adaptive)
    if args.policy_version != "original":
        policy_args["offset_mode"] = args.offset_mode
    policy_class = Policy
    if args.policy_version != "current":
        spec = importlib.util.spec_from_file_location("original_policy", run/"original_policy.py")
        module = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = module
        spec.loader.exec_module(module)
        policy_class = module.Policy
    policy = policy_class(**policy_args)
    vo, previous_meta = None, None
    motion_filter = None
    recovery = None
    if args.auto_recover:
        require(args.odometry == "vio" and args.vio_motion == "screened" and args.policy_version == "current",
                "automatic recovery requires current policy and screened VIO")
    previous_command = dict(speed_m_s=0.,steering_rad=0.)
    # The no-odometry controller can use its own last issued speed, including when
    # command delivery is delayed. Application records and plant state are for evaluation.
    previous_speed = 0.
    try:
        deadline = time.monotonic() + PARAMS.capture.discovery_timeout_s
        while not publisher.get_subscription_count() or not subscription.get_publisher_count():
            require(time.monotonic() < deadline, "timed out discovering detector endpoints")
            rclpy.spin_once(node, timeout_sec=PARAMS.capture.discovery_poll_s)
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
                            if not pan:
                                rig_tf = publish_rig_tf(node, physical, mount, m["acquisition_ns"]+epoch_offset,
                                                        mount_from_imu(physical, config))
                        else:
                            rig = dict(midpoint_xyz=mount["translation_m"], pitch_rad=mount["rotation_rpy_rad"][1],
                                       baseline_m=baseline)
                            base_from_camera = base_from_left_camera(**rig)
                            stereo = m
                        if pan:
                            from imu_publisher import PanRigPublisher

                            neutral_rgb = base_from_camera
                            neutral_left = rig.get("base_from_left", neutral_rgb)
                            left_from_imu = m.get("imu_calibration", {}).get("left_from_imu")
                            if left_from_imu is None and physical:
                                left_from_imu = from_left(physical.left.mount_from_optical, mount_from_imu(physical, config))
                            rig_tf = PanRigPublisher(node, mount, neutral_rgb, neutral_left, baseline, left_from_imu,
                                                     m["stereo_timestamp_ns"], m["acquisition_ns"]+epoch_offset)
                            half_fov = math.atan(m["width"]/(2*m["fx"]))
                            if args.odometry == "vio":
                                chassis_imu = ChassisIMU(m["imu_calibration"], servo)
                        if args.odometry != "off":
                            inertial = dict(inertial=True, imu_calibration=m["imu_calibration"]) if args.odometry == "vio" else {}
                            vo = StereoVO(fx=stereo["fx"], fy=stereo["fy"], cx=stereo["cx"], cy=stereo["cy"], **rig, **inertial)
                    exposure_extrinsic = {}
                    samples = m.get("imu_samples", [])
                    if pan:
                        exposure_ns = m["stereo_timestamp_ns"]
                        pan_rad = servo.angle_at(exposure_ns)
                        base_from_camera = panned_transform(neutral_rgb, pan_rad)
                        current_left = panned_transform(neutral_left, pan_rad)
                        exposure_extrinsic["base_from_left"] = current_left
                        rig_tf.publish(servo, m["acquisition_ns"]+epoch_offset, exposure_ns, samples)
                        if chassis_imu:
                            samples = chassis_imu.samples(samples)
                    odometry_start_ns = time.monotonic_ns() if vo is not None else None
                    if args.odometry == "off":
                        motion = dict(valid=False, delta=None, backend="disabled", reason="odometry_disabled")
                    elif args.odometry == "vio":
                        motion = vo.update(left_gray,right,m["stereo_timestamp_ns"],imu_samples=m["imu_samples"],
                                           **exposure_extrinsic)
                    else:
                        motion = vo.update(left_gray, right, exposure_ns if pan else m["acquisition_ns"], **exposure_extrinsic)
                    measured_before_dropout = None
                    if args.test_vio_dropout_frame is not None and 0 <= seq-args.test_vio_dropout_frame < 8:
                        measured_before_dropout = motion
                        motion = dict(motion, valid=False, delta=None, reason="test_vio_dropout")
                    odometry_end_ns = time.monotonic_ns() if vo is not None else None
                    identity = key(frame.capture)
                    until = m["acquisition_ns"] / 1e9 + PARAMS.detector.max_frame_age_ms / 1000
                    while identity not in received and time.monotonic() < until:
                        rclpy.spin_once(node, timeout_sec=PARAMS.capture.result_poll_s)
                    msg, callback_ns = received.pop(identity, (None, None))
                    points, point_evidence = [], []
                    if msg is not None:
                        verification.check_result(frame, msg)
                        points = observations(msg, frame, base_from_camera, point_evidence)
                    used = motion
                    if args.odometry == "vio" and args.vio_motion != "raw":
                        if motion_filter is None:
                            motion_filter = MotionFilter(m["dt_s"], m["imu_calibration"], mode=args.vio_motion)
                        if args.auto_recover:
                            if recovery is None:
                                recovery = RepositionRecovery(m["dt_s"], m["imu_calibration"]["rate_hz"])
                            floor = estimate_floor(capture.depth_mm, frame.rgb_info.k, base_from_camera)
                            if recovery.observe(m["stereo_timestamp_ns"], motion, samples, floor):
                                motion_filter.reanchor()
                                policy = policy_class(**policy_args)
                                if pan:
                                    pan.reset_scene()
                        screening_ns = time.monotonic_ns()
                        usable = msg is not None and screening_ns-m["acquisition_ns"] <= msg.max_frame_age_ns
                        used = motion_filter.update(motion, m["stereo_timestamp_ns"], previous_command,
                                                    samples, points if usable else [])
                        used.update(fresh_cones=usable, screening_start_ns=screening_ns,
                                    max_frame_age_ns=msg.max_frame_age_ns if msg else None)
                    delta = used["delta"] if used["valid"] else None
                    policy_start_ns = time.monotonic_ns()
                    decision = policy.step(delta=delta, observations=[] if recovery and not usable else points, dt=m["dt_s"],
                                           uncompensated_speed_m_s=previous_speed if args.odometry=="off" else None)
                    policy_end_ns = time.monotonic_ns()
                    speed, steer = decision["speed_m_s"], decision["steering_rad"]
                    age_ns = time.monotonic_ns() - m["acquisition_ns"]
                    fresh = msg is not None and age_ns <= msg.max_frame_age_ns
                    if recovery is not None:
                        speed, steer, recovery_record = recovery.command(decision, used, fresh, len(points))
                        age_ns = time.monotonic_ns() - m["acquisition_ns"]
                        fresh = msg is not None and age_ns <= msg.max_frame_age_ns
                        if not fresh:
                            recovery.expire_input()
                    if pan:
                        # If the input expires during scoring, the scene must still receive
                        # exactly one no-path update. Retain the pre-capture state until then.
                        candidate = copy(pan) if fresh else pan
                        pan_args = dict(pivot_xy=PAN_PIVOT_M[:2], ego_delta=delta)
                        pan_record = candidate.update(decision, m["dt_s"], pan_rad, half_fov, fresh=fresh, **pan_args)
                        age_ns = time.monotonic_ns() - m["acquisition_ns"]
                        fresh = msg is not None and age_ns <= msg.max_frame_age_ns
                        if fresh:
                            pan = candidate
                        elif candidate is not pan:
                            pan_record = pan.update(decision, m["dt_s"], pan_rad, half_fov, fresh=False, **pan_args)
                            age_ns = time.monotonic_ns() - m["acquisition_ns"]
                        if recovery is not None and not fresh:
                            recovery.expire_input()
                    if not fresh or (args.odometry != "off" and not used["valid"]):
                        speed = steer = 0.
                    previous_speed = speed
                    if speed == 0. and getattr(policy, "continuation_enabled", False):
                        policy.supported_path = None  # A held or expired command cannot seed a restart.
                    command = dict(sequence=seq, speed_m_s=speed, steering_rad=steer)
                    if pan:
                        command["pan_command"] = pan_record["command"]
                    previous_command = command
                    conn.sendall((json.dumps(command, allow_nan=False) + "\n").encode())
                    command_sent_ns = time.monotonic_ns()
                    if pan:
                        servo.submit(exposure_ns + delay_ns, command["pan_command"])
                        # The slower native accelerometer can retain a sample across captures.
                        oldest = min(chassis_imu.accel_stamp, chassis_imu.gyro_stamp) if chassis_imu else exposure_ns
                        servo.discard_before(oldest)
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
                               observation_details=point_evidence,
                               odometry_mode=args.odometry, vo=motion, policy=decision, command=command, plant=m["plant"],
                               command_schedule=dict(m["command_schedule"], speed_m_s=speed, steering_rad=steer),
                               applied_commands=m["applied_commands"], active_command_sequence=m["active_command_sequence"],
                               pending_command_count=m["pending_command_count"])
                    if motion_filter is not None:
                        row["motion_used"] = used
                    if pan:
                        row["pan"] = dict(pan_record, estimated_angle_rad=pan_rad, base_from_rgb=base_from_camera.tolist(),
                                          base_from_left=current_left.tolist())
                        row["stereo_timestamp_ns"] = exposure_ns
                        if chassis_imu:
                            row["chassis_imu_samples"] = samples
                    if recovery is not None:
                        row["recovery"] = recovery_record
                    if measured_before_dropout is not None:
                        row["vo_before_test_dropout"] = measured_before_dropout
                    if args.record_detection_boxes or args.auto_recover:
                        boxes = (det.bbox for det in msg.detections.detections) if msg else ()
                        row["detection_boxes_xywh"] = [[b.center.position.x,b.center.position.y,b.size_x,b.size_y]
                                                       for b in boxes]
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
                    if getattr(args, "record_stereo", False):
                        save_pair(run / "stereo", seq, left_gray, right)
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
    parser.add_argument("--record-stereo", action="store_true")
    parser.add_argument("--speed-m-s", type=float, default=PARAMS.modes.cruise_speed_m_s)
    parser.add_argument("--adaptive", action=argparse.BooleanOptionalAction, default=PARAMS.modes.adaptive)
    parser.add_argument("--camera-model", choices=CAMERA_MODELS, default=PARAMS.modes.camera_model)
    parser.add_argument("--pan-rule", choices=PAN_RULES, default=PARAMS.modes.pan_rule)
    parser.add_argument("--command-delay-ms", type=float, default=PARAMS.modes.command_delay_ms)
    parser.add_argument("--policy-version", choices=("original","before-split","before-unified","current"), default="current")
    parser.add_argument("--offset-mode", choices=("fixed","remembered"), default=PARAMS.modes.offset_mode)
    parser.add_argument("--vio-motion", choices=FILTER_VERSIONS, default=PARAMS.modes.vio_motion)
    parser.add_argument("--odometry", choices=("vo","vio","off"), default=PARAMS.modes.odometry)
    parser.add_argument("--auto-recover", action=argparse.BooleanOptionalAction, default=PARAMS.modes.auto_recover)
    parser.add_argument("--record-detection-boxes", action="store_true")
    parser.add_argument("--test-vio-dropout-frame", type=int)
    main(parser.parse_args())
