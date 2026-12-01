#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Replay an original D455 sim drive through a desktop or ROS estimator. Compare by exact exposure."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import time

from recorded_schema import decode_record, recorded_object, recorded_tree

import numpy as np

from stereo_recording import read_pair


def encoded(obj):
    return json.dumps(obj, sort_keys=True, allow_nan=False, separators=(",", ":")).encode()


def file_digest(path):
    with Path(path).open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def publisher_transport():
    import os
    from xml.etree.ElementTree import parse
    from ament_index_python.packages import get_package_share_directory
    from rclpy.utilities import get_rmw_implementation_identifier

    rmw = get_rmw_implementation_identifier()
    version = parse(Path(get_package_share_directory(rmw)) / "package.xml").findtext("version")
    identity = dict(rmw=rmw, rmw_version=version)
    if rmw.startswith("rmw_fastrtps"):
        profile = os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE")
        local_xml = Path("DEFAULT_FASTRTPS_PROFILES.xml")
        read_local = os.environ.get("SKIP_DEFAULT_XML") != "1" and local_xml.is_file()
        identity.update(profile=profile, profile_sha256=file_digest(profile) if profile and Path(profile).is_file() else None,
                        cwd_profile=str(local_xml.resolve()) if read_local else None,
                        cwd_profile_sha256=file_digest(local_xml) if read_local else None,
                        builtin_transports=os.getenv("FASTDDS_BUILTIN_TRANSPORTS", "DEFAULT"))
    return identity


class Recording:
    """Stream original mono8 pixels and housing IMU. Expose truth only to the scorer."""
    def __init__(self, folder, occlusion=None, repeat_after_gap=False):
        self.folder = folder
        self.setup = decode_record((folder / "setup.json").read_text())
        cfg = self.setup["settings"]
        if cfg.get("camera_model") != "d455" or cfg.get("odometry") != "vio" or not cfg.get("record_stereo"):
            raise ValueError("expected an original D455 drive with --odometry vio --record-stereo")
        self.count = cfg["frames"]
        self.repeat_after_gap = repeat_after_gap
        self.occlusion = occlusion
        if any(not 1 <= first <= last <= self.count*(2 if repeat_after_gap else 1) for first,last in (occlusion or [])):
            raise ValueError("occlusion bounds must lie within the source recording")
        if sum(1 for _ in (folder / "stereo").glob("*.npy")) != self.count:
            raise ValueError("recorded pair count differs from setup")
        with (folder / "frames.jsonl").open() as log:
            first = json.loads(next(log))
        self.camera = recorded_tree(first["camera_calibration"])
        self.imu = recorded_tree(first["imu_calibration"])
        self.generation = first["generation"]
        self.moving = "pan" in first
        self.digest = hashlib.sha256()
        self.imu_count = 0
        self.digest.update(encoded([first["camera_calibration"], first["imu_calibration"]]))
        self.first_stamp = first["stereo_timestamp_ns"]

    def _source_pass(self):
        from odometry import imu_extrinsic_quaternion
        from pan_servo import PanServo, panned_transform, recorded_pan_pivot
        servo = PanServo() if self.moving else None
        delay = round(self.setup["settings"].get("command_delay_ms", 0.)*1e6)
        pivot = recorded_pan_pivot(self.folder,self.setup) if servo else None
        last_stamp = last_imu = seq = 0
        with (self.folder / "frames.jsonl").open() as stream:
            for seq, line in enumerate(stream, 1):
                original = json.loads(line)
                row = recorded_tree(original)
                stamp, samples = row["stereo_timestamp_ns"], row["imu_samples"]
                if (seq != row["sequence"] or type(stamp) is not int or stamp <= last_stamp
                        or self.generation != row["generation"] or self.moving != ("pan" in row)
                        or self.camera != row.get("camera_calibration", self.camera)
                        or self.imu != row.get("imu_calibration", self.imu)):
                    raise ValueError(f"capture or calibration discontinuity at {seq}")
                tolerance = 1e9/self.imu["rate_hz"] + 2
                if not samples:
                    raise ValueError(f"missing housing IMU at {seq}")
                for sample in samples:
                    t = sample["timestamp_ns"]
                    if (type(t) is not int or not max(last_stamp, last_imu) < t <= stamp
                            or last_imu and t-last_imu > tolerance):
                        raise ValueError(f"IMU discontinuity at {seq}")
                    for key in ("angular_velocity_rad_per_s", "specific_force_m_per_s2"):
                        vec = sample[key]
                        if len(vec) != 3 or not all(map(math.isfinite, vec)):
                            raise ValueError(f"invalid housing IMU at {seq}")
                    last_imu = t
                if stamp-last_imu > tolerance:
                    raise ValueError(f"IMU does not reach exposure {seq}")
                pan = row.get("pan", {})
                base = pan.get("base_from_left", self.camera["base_from_left"])
                imu_extrinsic_quaternion(np.asarray(base))
                command = row["command"].get("pan_command")
                if self.moving and (command is None or not -1 <= command <= 1 or command != pan["command"]):
                    raise ValueError(f"missing or inconsistent issued pan command at {seq}")
                if servo is not None:
                    angle = servo.angle_at(stamp)
                    recomputed = panned_transform(self.camera["base_from_left"],angle,pivot)
                    if (not math.isclose(angle,pan["estimated_angle_rad"],abs_tol=1e-8)
                            or not np.allclose(recomputed,base,rtol=0.,atol=1e-8)):
                        raise ValueError(f"recorded pan extrinsic differs from issued command history at {seq}")
                    servo.submit(stamp+delay,command)
                eye = self.camera["left"]
                left, right = read_pair(self.folder / "stereo", seq, width=eye["width"], height=eye["height"])
                last_stamp = stamp
                yield row, original["imu_samples"], base, left, right
        if seq != self.count:
            raise ValueError(f"expected {self.count} captures, found {seq}")


    def exposures(self):
        # In the controlled two-cycle trial the second run starts after two seconds without images.
        # Preserve the original preroll IMU, all within-cycle sensor intervals and camera motion.
        end_stamp = 0
        cycles = 2 if self.repeat_after_gap else 1
        for cycle in range(cycles):
            shift = end_stamp+2_000_000_000-self.first_stamp if cycle else 0
            for row, source_samples, base, left, right in self._source_pass():
                seq = row["sequence"] + cycle*self.count
                stamp = row["stereo_timestamp_ns"] + shift
                if cycle:
                    source_samples = [dict(sample) for sample in source_samples]
                    for sample in source_samples:
                        sample["timestamp_ns"] += shift
                        if "accel_timestamp_ns" in sample:
                            sample["accel_timestamp_ns"] += shift
                    row = dict(row, sequence=seq, stereo_timestamp_ns=stamp,
                               imu_samples=[recorded_object(sample) for sample in source_samples])
                if any(first <= seq <= last for first,last in (self.occlusion or [])):
                    left = np.zeros_like(left)
                    right = np.zeros_like(right)
                command = row["command"].get("pan_command")
                # The digest describes the original sensor input, including its recorded field names.
                self.digest.update(encoded([seq, self.generation, stamp, source_samples, command, base]))
                self.digest.update(left)
                self.digest.update(right)
                self.imu_count += len(source_samples)
                end_stamp = stamp
                yield row,base,left,right


def score_row(row, result):
    stamp, seq = row["stereo_timestamp_ns"], row["sequence"]
    if result["timestamp_ns"] != stamp or result.get("capture_sequence", seq) != seq:
        raise ValueError(f"estimator associated output to the wrong capture {seq}")
    return dict(sequence=seq, exposure_ns=stamp, generation=row["generation"],
                pan_rad=row.get("pan", {}).get("estimated_angle_rad", 0.),
                issued_pan=row["command"].get("pan_command"),
                truth_xy_yaw=row["truth_xy_yaw"], valid=result["valid"], reason=result["reason"],
                delta=result["delta"] if result["valid"] else None,
                tracking_epoch=result["tracking_epoch"], association_epoch=result.get("association_epoch"),
                estimator_generation=result.get("estimator_generation"),
                gravity_state=result["gravity_state"], first_gravity_sequence=result.get("first_gravity_sequence"),
                visual_support_known=result.get("visual_support_known"),
                native_warming_up=result.get("native_warming_up"))


def statistics(rows):
    if not rows:
        raise ValueError("empty run")
    segments, changes, handoffs, errors, yaw_errors = [], [], [], [], []
    segment = previous = state = None
    for r in rows:
        seq = r["sequence"]
        observed = (r["reason"], r["tracking_epoch"], r["gravity_state"], r.get("association_epoch"),
                    r.get("estimator_generation"))
        if observed != state:
            changes.append(dict(sequence=seq, exposure_ns=r["exposure_ns"], reason=observed[0],
                                tracking_epoch=observed[1], gravity_state=observed[2],
                                association_epoch=observed[3], estimator_generation=observed[4]))
        state = observed
        if r["valid"]:
            if (not previous or seq != previous["sequence"]+1
                    or previous["generation"] != r["generation"]
                    or previous["tracking_epoch"] != r["tracking_epoch"]):
                raise ValueError(f"valid delta crosses capture or tracking epoch at {seq}")
            if segment is None:
                segment = dict(from_sequence=seq-1, endpoint_xy_yaw=[0.,0.,0.], peak_distance_from_anchor_m=0.)
                segments.append(segment)
            dx, dy, dyaw = r["delta"]
            if not all(map(math.isfinite, (dx,dy,dyaw))):
                raise ValueError(f"invalid chassis delta at {seq}")
            x,y,yaw = segment["endpoint_xy_yaw"]
            c,s = math.cos(yaw), math.sin(yaw)
            end = [x+c*dx-s*dy, y+s*dx+c*dy, yaw+dyaw]
            segment.update(to_sequence=seq, endpoint_xy_yaw=end,
                           peak_distance_from_anchor_m=max(segment["peak_distance_from_anchor_m"], math.hypot(*end[:2])))
            a,b = previous["truth_xy_yaw"], r["truth_xy_yaw"]
            tx,ty = b[0]-a[0], b[1]-a[1]
            c,s = math.cos(a[2]), math.sin(a[2])
            translation_error = math.hypot(dx-c*tx-s*ty, dy+s*tx-c*ty)
            errors.append(translation_error)
            yaw_errors.append(abs(math.remainder(dyaw-b[2]+a[2], math.tau)))
            if r["first_gravity_sequence"] == seq-1:
                handoffs.append(dict(sequence=seq, exposure_ns=r["exposure_ns"], reported_chassis=r["delta"],
                                     truth_forward_m=c*tx+s*ty, planar_error_m=translation_error))
        else:
            segment = None
        previous = r
    return dict(frames=len(rows), valid_increments=len(errors), reasons=dict(Counter(r["reason"] for r in rows)),
                segments=segments, state_changes=changes, gravity_following_increments=handoffs,
                pan_range_deg=[math.degrees(f(r["pan_rad"] for r in rows)) for f in (min,max)],
                max_translation_increment_error_m=max(errors,default=None),
                max_yaw_increment_error_rad=max(yaw_errors,default=None),
                peak_truth_displacement_m=max(math.dist(r["truth_xy_yaw"][:2],rows[0]["truth_xy_yaw"][:2])
                                              for r in rows))


def compare(a,b):
    if {a["backend"], b["backend"]} != {"desktop","ros"}:
        raise ValueError("pair must contain a desktop and a ROS estimator")
    if a.get("estimator_mode","vio") != b.get("estimator_mode","vio"):
        raise ValueError("estimator modes differ")
    if a["input_sha256"] != b["input_sha256"]:
        raise ValueError("recording input digest differs")
    differences, yaw, disagreements = [], [], []
    for x,y in zip(a["captures"],b["captures"],strict=True):
        if any(x[k] != y[k] for k in ("sequence","generation","exposure_ns")):
            raise ValueError("mismatched capture identity")
        if x["valid"] != y["valid"]:
            disagreements.append(x["sequence"])
        elif x["valid"]:
            differences.append(math.dist(x["delta"][:2],y["delta"][:2]))
            yaw.append(abs(math.remainder(x["delta"][2]-y["delta"][2], math.tau)))
    return dict(input_sha256=a["input_sha256"], captures=len(a["captures"]), joint_valid=len(differences),
                validity_disagreements=disagreements, maximum_planar_delta_difference_m=max(differences,default=None),
                median_planar_delta_difference_m=float(np.median(differences)) if differences else None,
                maximum_yaw_delta_difference_rad=max(yaw,default=None))


def desktop(stream,mode):
    from odometry import StereoVO
    from visual_odometry_backends import desktop as implementation
    import cuvslam
    c = stream.camera
    tracker = StereoVO(**{k:c["left"][k] for k in ("fx","fy","cx","cy")}, baseline_m=c["baseline_m"],
                       base_from_left=c["base_from_left"], left_from_right=c["left_from_right"],
                       right_intrinsics=c["right"], inertial=mode=="vio", imu_calibration=stream.imu)
    rows = []
    for r, base, left, right in stream.exposures():
        res = tracker.update(left,right,r["stereo_timestamp_ns"],r["imu_samples"] if mode=="vio" else None,base_from_left=base,
                             capture_sequence=r["sequence"], camera_generation=r["generation"],
                             clock_domain="isaac_simulation:"+r["generation"])
        rows.append(score_row(r,res))
    identity = dict(version=tracker.version, mode="Multisensor" if mode=="vio" else "Stereo", parameters=tracker.settings._asdict(),
                    implementation_sha256=file_digest(implementation.__file__),
                    binary_sha256=file_digest(Path(cuvslam.__file__).with_name("libcuvslam.so")),
                    adapter_sha256=file_digest(Path(__file__).with_name("odometry.py")))
    return rows, identity


def run_ros(stream, prefix, output, mode, *, delivery_trace=False):
    import os
    import queue
    import secrets
    import signal
    import subprocess
    import threading

    import rclpy
    from imu_publisher import CameraImuPublisher
    from visualization_msgs.msg import Marker
    from visual_odometry_interfaces.msg import TrackingStatus
    from ros_odometry import prepare_ros, RosOdometry

    # An isolated namespace and a new replay generation separate delayed DDS messages across runs.
    work = output.with_name(output.name+".ros")
    work.mkdir()
    ns = "/replay_" + secrets.token_hex(6)
    generation = secrets.token_hex(16)
    boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    unix_offset = time.time_ns()-time.monotonic_ns()
    path, config_id, launch = prepare_ros(prefix, work, ns, mode, stream.imu)
    config = json.loads(path.read_text())
    manifest = json.loads((work/"odometry-build.json").read_text())
    identity = dict(configuration=config, configuration_id=config_id, build_manifest=manifest,
                    replay_generation=generation, unix_offset_ns=unix_offset, namespace=ns,
                    mode=mode, clock_domain="linux_monotonic:"+boot)
    captures = queue.Queue()
    stop = threading.Event()
    rows = []
    rclpy.init()
    identity["publisher_transport"] = publisher_transport()
    node = rclpy.create_node("replay_camera",namespace=ns,
                             cli_args=["--ros-args","-r",f"/tf:={ns}/tf","-r",f"/tf_static:={ns}/tf_static"])
    sensor = CameraImuPublisher(node, ns, inertial=mode=="vio", publish_body_tf=True)
    consumer = RosOdometry(node,ns,mode,config_id)
    trace = None
    if delivery_trace:
        from vo_delivery_trace import DeliveryTrace
        trace = DeliveryTrace(ns, sensor)

    native = {}
    markers = set()

    def key(msg):
        stamp = msg.header.stamp
        return stamp.sec*10**9+stamp.nanosec

    def observe_native(msg):
        native[key(msg)] = dict(vo_state=msg.vo_state, gravity_state=msg.gravity_state,
                                tracking_start_stamp_ns=msg.tracking_start_stamp_ns,
                                first_gravity_stamp_ns=msg.first_gravity_stamp_ns)

    node.create_subscription(TrackingStatus,ns+"/vslam/capture_status",observe_native,256)
    marker_sub = node.create_subscription(Marker,ns+"/visual_slam/vis/gravity",
                                          lambda msg: markers.add(key(msg)),256)

    def publish():
        try:
            # Only translate epochs. Preserve sample values and spacing even when a callback runs late.
            origin = time.monotonic_ns()+100_000_000-stream.first_stamp
            identity["sensor_to_monotonic_offset_ns"] = origin
            c = stream.camera
            for row,base,left,right in stream.exposures():
                stamp = row["stereo_timestamp_ns"]
                target = origin+stamp
                if stop.wait(max(0.,(target-time.monotonic_ns())*1e-9)):
                    break
                # Reference midpoint uses the first acquisition to set its epoch. Use the exact scheduled
                # replay acquisition, and retain actual publish latency separately in capture.received_ns.
                meta = dict(sequence=row["sequence"], generation=generation, boot_id=boot, acquisition_ns=target,
                            stereo_timestamp_ns=stamp, imu_calibration=stream.imu, imu_samples=row["imu_samples"] if mode=="vio" else [],
                            camera_model="d455", stereo_baseline_m=c["baseline_m"], stereo_left=c["left"],
                            stereo_right=c["right"])
                cap = sensor.publish(meta,unix_offset,left,right,left_from_right=c["left_from_right"])
                if trace:
                    trace.finish_pair()
                captures.put((cap,row,base))
        except Exception as exc:
            captures.put(exc)
        finally:
            captures.put(None)

    worker = threading.Thread(target=publish)
    try:
        with (work/"launch.log").open("w") as log:
            proc = subprocess.Popen(launch, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            try:
                ready_by = time.monotonic()+45.
                while not (consumer.discovered() and sensor.discovered() and marker_sub.get_publisher_count()):
                    if proc.poll() is not None or time.monotonic() > ready_by:
                        raise RuntimeError(f"estimator did not discover replay inputs and outputs; see {log.name}")
                    sensor.status(generation,boot,unix_offset)
                    rclpy.spin_once(node,timeout_sec=.05)
                worker.start()
                while True:
                    task = captures.get(timeout=5.)
                    if task is None:
                        break
                    if isinstance(task, Exception):
                        raise task
                    cap,r,base = task
                    deadline = cap.left.acquisition_ns+400_000_000
                    entered = time.monotonic_ns() if trace else None
                    res = consumer.receive(cap,base,r["stereo_timestamp_ns"],deadline)
                    if trace:
                        trace.decision(cap, consumer, res["reason"], entered, deadline)
                    entry = score_row(r,res)
                    entry.update(replay_generation=cap.left.generation,clock_domain=cap.left.clock_domain,
                                 replay_acquisition_ns=cap.left.acquisition_ns,ros_midpoint_ns=cap.left.exposure_midpoint_ns,
                                 ros_header_ns=cap.header.stamp.sec*10**9+cap.header.stamp.nanosec,
                                 calibration_id=cap.calibration_id, published_ns=res.get("published_ns"))
                    rows.append(entry)
                drain_by = time.monotonic()+.35
                while time.monotonic()<drain_by:
                    rclpy.spin_once(node,timeout_sec=.01)
                for entry in rows:
                    stamp = entry["ros_header_ns"]
                    entry.update(native_status=native.get(stamp), gravity_marker_received=stamp in markers)
                if proc.poll() is not None:
                    raise RuntimeError(f"estimator exited during replay; see {log.name}")
            finally:
                stop.set()
                if worker.is_alive():
                    worker.join()
                if proc.poll() is None:
                    os.killpg(proc.pid,signal.SIGINT)
                    try:
                        proc.wait(timeout=8.)
                    except subprocess.TimeoutExpired:
                        os.killpg(proc.pid,signal.SIGKILL)
                        proc.wait()
    finally:
        if trace:
            trace.close(work/"delivery-trace.json")
        node.destroy_node()
        rclpy.shutdown()
    return rows, identity


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    cmd = parser.add_subparsers(dest="mode", required=True)
    for name in ("desktop","ros"):
        play = cmd.add_parser(name)
        play.add_argument("recording",type=Path)
        play.add_argument("output",type=Path)
        play.add_argument("--repeat-after-gap",action="store_true",
                          help="controlled two-cycle trial: restart the source after a 2 s exposure gap")
        play.add_argument("--estimator-mode", choices=("vio","vo"), default="vio")
        play.add_argument("--occlude",type=int,nargs=2,action="append",metavar=("FIRST","LAST"),
                          help="controlled perturbation: replace both eyes with zero from FIRST through LAST")
        if name == "ros":
            play.add_argument("--prefix",type=Path,required=True)
            play.add_argument("--delivery-trace", action="store_true",
                              help="record per-capture transport, adapter and consumer observations for VO diagnostics")
    pair = cmd.add_parser("compare")
    pair.add_argument("desktop",type=Path)
    pair.add_argument("ros",type=Path)
    pair.add_argument("output",type=Path)
    args = parser.parse_args()
    if args.mode == "compare":
        report = compare(decode_record(args.desktop.read_text()),decode_record(args.ros.read_text()))
    else:
        from policy_parameters import select_recorded_profile_for_cli
        select_recorded_profile_for_cli(args.recording)
        stream = Recording(args.recording,args.occlude,args.repeat_after_gap)
        if args.mode == "desktop":
            rows,identity = desktop(stream,args.estimator_mode)
        else:
            rows,identity = run_ros(stream,args.prefix,args.output,args.estimator_mode,delivery_trace=args.delivery_trace)
        report = dict(backend=args.mode, estimator_mode=args.estimator_mode, identity=identity, recording=args.recording.name, zero_image_window=args.occlude, repeated_after_gap=args.repeat_after_gap,
                      input_sha256=stream.digest.hexdigest(), original_setup_sha256=file_digest(args.recording/"setup.json"),
                      recorded_camera=stream.camera, recorded_imu=stream.imu, imu_samples=stream.imu_count,
                      summary=statistics(rows), captures=rows)
    with args.output.open("x") as output:
        json.dump(report,output,allow_nan=False,indent=2)
        output.write("\n")


if __name__ == "__main__":
    main()
