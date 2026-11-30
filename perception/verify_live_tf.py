#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Independently verify world-space stop-sign positions using live, capture-stamped ROS TF."""
import argparse
import json
import math
from pathlib import Path
import sys
import time

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rgbd_object_detector_interfaces.msg import CaptureDetections
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener


TOLERANCE_M = 1e-6


def check_match(buffer, row, sample):
    point, source, stream, acquired = sample
    capture = row["capture"]
    stamp = Time.from_msg(point.header.stamp)
    if (source, stream, acquired, point.header.frame_id, stamp.nanoseconds) != (
        capture["source_id"], capture["stream_id"], capture["acquisition_ns"], row["optical_frame"], row["header_unix_ns"]
    ):
        raise ValueError("observed source/header differs from the adapter match")
    if stamp.nanoseconds == 0 or row["world_frame"] != "world":
        raise ValueError("invalid acquisition stamp or target frame")
    transform = buffer.lookup_transform("world", point.header.frame_id, stamp)
    result = do_transform_point(point, transform).point
    xyz = [result.x, result.y, result.z]
    error = math.dist(xyz, row["world_xyz_m"])
    if not math.isfinite(error):
        raise ValueError("nonfinite world-space point or position error")
    return dict(generation=capture["generation"], sequence=capture["sequence"], detection_index=row["detection_index"],
                header_unix_ns=stamp.nanoseconds, tf_world_xyz_m=xyz, error_m=error)


def observe(args, report):
    ns = args.namespace.rstrip("/")
    if not ns.startswith("/") or not math.isfinite(args.timeout) or args.timeout <= 0:
        raise ValueError("an absolute run namespace and positive finite timeout are required")
    tf_topic, static_topic = ns + "/tf", ns + "/tf_static"
    detection_topic = ns + "/detector/capture_detections"
    report.update(tf_topics=[tf_topic, static_topic], detector_topic=detection_topic, checked=[])
    rclpy.init(args=[])
    node = rclpy.create_node("campus_live_tf_probe", cli_args=[
        "--ros-args", "-r", "/tf:=" + tf_topic, "-r", "/tf_static:=" + static_topic])
    try:
        # Retain the whole route so a late verification report can use the original capture stamps.
        buffer = Buffer(cache_time=Duration(seconds=args.timeout + 2))
        listener = TransformListener(buffer, node)
        samples = {}

        def receive(msg):
            for index, (det, spatial) in enumerate(zip(msg.detections.detections, msg.spatial)):
                if not spatial.valid or not det.results or det.results[0].hypothesis.class_id != "stop sign":
                    continue
                key = (msg.capture.generation, msg.capture.sequence, index)
                if key in samples or spatial.detection_index != index:
                    raise ValueError(f"duplicate or misindexed detector output {key}")
                samples[key] = (PointStamped(header=det.header, point=spatial.position), msg.capture.source_id,
                                msg.capture.stream_id, msg.capture.acquisition_ns)

        qos = QoSProfile(depth=64, reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(CaptureDetections, detection_topic, receive, qos)
        print(f"Listening for {detection_topic} and run-local TF", flush=True)
        deadline = time.monotonic() + args.timeout
        next_read = 0.0
        pending = None
        report_issue = "adapter report has not appeared"
        lookup_issues = {}
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.025)
            if pending is None:
                if time.monotonic() < next_read:
                    continue
                next_read = time.monotonic() + .15
                try:
                    adapter = json.loads((args.report_dir / "verification.json").read_bytes())
                except (FileNotFoundError, json.JSONDecodeError) as error:
                    report_issue = str(error)
                    continue
                if adapter.get("passed") is not True:
                    raise ValueError("adapter failed: " + str(adapter.get("error", "unspecified error")))
                if adapter.get("detections_topic") != detection_topic:
                    raise ValueError("adapter report belongs to a different detector topic")
                pending = {(row["capture"]["generation"], row["capture"]["sequence"], row["detection_index"]): row
                           for row in adapter["matches"]}
                report["expected_matches"] = len(pending)
                if not pending or len(pending) != len(adapter["matches"]):
                    raise ValueError("adapter has zero verified matches or duplicate match identities")
                # Messages may still be queued after the adapter independently wrote its report.
                deadline = min(deadline, time.monotonic() + 3.0)
            for key in list(pending):
                if key not in samples:
                    continue
                try:
                    item = check_match(buffer, pending[key], samples[key])
                except TransformException as error:
                    lookup_issues[key] = str(error)
                    continue
                report["checked"].append(item)
                del pending[key]
            if not pending:
                break
        report["observed_positive_detections"] = len(samples)
        report["checked_matches"] = len(report["checked"])
        report["max_error_m"] = max((d["error_m"] for d in report["checked"]), default=None)
        if pending is None:
            raise TimeoutError("no complete adapter report by deadline: " + report_issue)
        if pending:
            report["missing"] = [dict(generation=g, sequence=s, detection_index=i,
                                      detail=lookup_issues.get((g,s,i), "no matching detector observation"))
                                 for g,s,i in pending]
            raise ValueError(f"{len(pending)} adapter matches lack a live capture-time TF position")
        if report["max_error_m"] >= TOLERANCE_M:
            raise ValueError(f"world-space error {report['max_error_m']} m exceeds the sub-micrometre requirement")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--namespace", required=True)
    parser.add_argument("--report-dir", required=True, type=Path)
    parser.add_argument("--timeout", required=True, type=float, help="maximum seconds including waiting for the adapter report")
    args = parser.parse_args()
    report = dict(passed=False, tolerance_m=TOLERANCE_M)
    try:
        observe(args, report)
        report["passed"] = True
    except (Exception, KeyboardInterrupt) as error:
        report["error"] = f"{type(error).__name__}: {error}"
        print(report["error"], file=sys.stderr)
    args.report_dir.mkdir(parents=True, exist_ok=True)
    temporary = args.report_dir / "live-tf.json.tmp"
    temporary.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    temporary.replace(args.report_dir / "live-tf.json")
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
