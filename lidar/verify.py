#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Observe C1 LaserScan + TF on DDS and check them against the stationary target survey."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import time

import rclpy
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


# Measurements in the world frame. This checker does not import the scene or raycaster.
BASE_IN_WORLD = (0.0, 0.0, 0.0)
LIDAR_IN_BASE = (.20, 0.0, .14)
WALL_X = 2.20
POSTS = {"left": (1.30, .50, .075), "right": (1.60, -.70, .100)}
RANGE_TOLERANCE = .020


def require(value, message):
    if not value:
        raise ValueError(message)


def check_pose(message, parent, child, expected_xyz):
    tr, q = message.transform.translation, message.transform.rotation
    require(message.header.frame_id == parent and message.child_frame_id == child,
            f"wrong transform frames: {message.header.frame_id} -> {message.child_frame_id}")
    require(math.dist((tr.x, tr.y, tr.z), expected_xyz) < 1e-5 and
            abs(abs(q.w) - 1) < 1e-6 and max(abs(q.x),abs(q.y),abs(q.z)) < 1e-6,
            f"unexpected {parent} -> {child} placement or orientation")
    return [tr.x, tr.y, tr.z]


def check_scan(scan, origin):
    """Fit center bearings from foreground silhouettes; intersect interior rays independently."""
    n = len(scan.ranges)
    step, start = scan.angle_increment, scan.angle_min
    require(scan.header.frame_id == "lidar_link", "wrong scan frame")
    require(n == 500 and math.isclose(step, -math.tau/n, abs_tol=1e-7) and
            math.isclose(start, math.pi, abs_tol=1e-6) and
            math.isclose(scan.angle_max, start + (n-1)*step, abs_tol=1e-6),
            "expected 500 chronological clockwise ray bins starting at +pi")
    require(math.isclose(scan.range_min, .05, abs_tol=1e-6) and math.isclose(scan.range_max, 12, abs_tol=1e-6),
            "unexpected C1 measuring limits")
    require(math.isclose(scan.scan_time, .1, abs_tol=1e-4) and
            scan.time_increment > 0 and math.isclose(scan.time_increment*n, scan.scan_time, abs_tol=1e-4),
            "inconsistent revolution or ray timing")
    require(len(scan.intensities) in (0,n), "unexpected intensity array length")
    rays = [(start+i*step, r) for i,r in enumerate(scan.ranges)]
    for _,r in rays:
        require(r == math.inf or (math.isfinite(r) and scan.range_min <= r <= scan.range_max),
                "return outside range limits or invalid miss encoding")
    bearing = lambda deg: scan.ranges[round((math.radians(deg)-start) / step)]
    wall_errors = []
    for angle,r in rays:
        if abs(angle) <= math.radians(12) or math.radians(35) <= abs(angle) <= math.radians(40):
            distance = (WALL_X-origin[0]) / math.cos(angle)
            wall_errors.append(abs(r-distance))
    require(max(wall_errors) <= RANGE_TOLERANCE, f"wall range differs by {max(wall_errors):.4f} m")
    requires_miss = [r for angle,r in rays if math.radians(72) <= abs(angle) <= math.radians(78)]
    require(all(r == math.inf for r in requires_miss), "expected clear lateral sector at +/-75 degrees")
    post_evidence = {}
    for name, (x,y,radius) in POSTS.items():
        dx,dy = x-origin[0], y-origin[1]
        expected_bearing = math.atan2(dy,dx)
        silhouette = []
        errors = []
        for angle, distance in rays:
            if abs(angle-expected_bearing) > math.radians(8):
                continue
            if distance < (WALL_X-origin[0])/math.cos(angle) - .25:
                silhouette.append(angle)
            # At grazing incidence, polygon tessellation and sub-bin alignment
            # dominate the range error. Use the interior 65% for the surface test.
            normal = abs(dx*math.sin(angle) - dy*math.cos(angle))
            if normal < radius * .65:
                along = dx*math.cos(angle) + dy*math.sin(angle)
                predicted = along - math.sqrt(radius*radius-normal*normal)
                errors.append(abs(distance-predicted))
        require(silhouette and len(errors) >= 3, f"missing distinct {name} post")
        observed_bearing = (min(silhouette) + max(silhouette)) / 2
        require(abs(observed_bearing-expected_bearing) <= abs(step)*1.5,
                f"{name} bearing {math.degrees(observed_bearing):.3f} degrees differs from survey")
        require(max(errors) <= RANGE_TOLERANCE, f"{name} range differs by {max(errors):.4f} m")
        post_evidence[name] = dict(expected_bearing_deg=math.degrees(expected_bearing),
                                   measured_bearing_deg=math.degrees(observed_bearing), interior_rays=len(errors),
                                   measured_nearest_m=min(r for a,r in rays if a in silhouette),
                                   max_range_error_m=max(errors))
    return dict(forward_wall_m=bearing(0), wall_rays=len(wall_errors), wall_max_error_m=max(wall_errors),
                finite_beams=sum(math.isfinite(r) for _,r in rays), clear_sector_beams=len(requires_miss),
                miss_beams=sum(r==math.inf for _,r in rays), posts=post_evidence)


def observe(args, report):
    node = rclpy.create_node("c1_survey_observer")
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    pending = []
    received = []
    def on_scan(message):
        pending.append((message, time.monotonic_ns(), time.time_ns()))
    subscription = node.create_subscription(LaserScan, args.topic, on_scan, qos_profile_sensor_data)
    report.update(topic=args.topic, scans=received, survey_range_tolerance_m=RANGE_TOLERANCE)
    try:
        deadline = time.monotonic() + args.timeout
        while len(received) < args.scans:
            if time.monotonic() > deadline:
                raise TimeoutError(f"received {len(received)} verified ROS scans, {len(pending)} awaiting TF")
            rclpy.spin_once(node, timeout_sec=.02)
            while pending:
                scan, arrival, receipt_unix = pending[0]
                stamp = Time.from_msg(scan.header.stamp)
                if not buffer.can_transform("world", scan.header.frame_id, stamp, timeout=Duration()):
                    break
                base = buffer.lookup_transform("world", "base_link", stamp)
                mount = buffer.lookup_transform("base_link", scan.header.frame_id, stamp)
                world = buffer.lookup_transform("world", scan.header.frame_id, stamp)
                check_pose(base,"world","base_link",BASE_IN_WORLD)
                check_pose(mount,"base_link","lidar_link",LIDAR_IN_BASE)
                origin = check_pose(world,"world","lidar_link",LIDAR_IN_BASE)
                require(stamp.nanoseconds > (received[-1]["stamp_ns"] if received else 0),
                        "duplicate or nonmonotonic ROS header stamps")
                record = check_scan(scan, origin)
                last_ray_ns = stamp.nanoseconds + round((len(scan.ranges)-1) * scan.time_increment * 1e9)
                require(receipt_unix >= last_ray_ns, "complete scan arrived before its final ray stamp")
                record.update(last_ray_stamp_ns=last_ray_ns, receipt_after_last_ray_ns=receipt_unix-last_ray_ns,
                              stamp_ns=stamp.nanoseconds, arrival_monotonic_ns=arrival,
                              ranges_sha256=hashlib.sha256(scan.ranges.tobytes()).hexdigest())
                if not received:
                    report.update(world_lidar_at_scan_stamp_m=origin, frames=["world","base_link",scan.header.frame_id],
                                  scan_type="sensor_msgs/msg/LaserScan", angle_min_rad=scan.angle_min,
                                  angle_max_rad=scan.angle_max, angle_increment_rad=scan.angle_increment,
                                  range_min_m=scan.range_min, range_max_m=scan.range_max, scan_time_s=scan.scan_time,
                                  time_increment_s=scan.time_increment, beams=len(scan.ranges))
                    report["first_received_ranges_m"] = [v if math.isfinite(v) else None for v in scan.ranges]
                received.append(record)
                pending.pop(0)
        report["header_rate_hz"] = (len(received)-1)*1e9/(received[-1]["stamp_ns"]-received[0]["stamp_ns"])
        report["receipt_rate_hz"] = (len(received)-1)*1e9/(received[-1]["arrival_monotonic_ns"]-received[0]["arrival_monotonic_ns"])
    finally:
        listener.unregister()
        node.destroy_subscription(subscription)
        node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--report", required=True, type=Path)
    parser.add_argument("--topic", default="/scan")
    parser.add_argument("--scans", type=int, required=True)
    parser.add_argument("--timeout", type=float, default=180)
    args = parser.parse_args()
    report = {"passed": False}
    rclpy.init()
    try:
        observe(args,report)
        report["passed"] = True
    except Exception as exc:
        report["failure"] = str(exc)
        raise
    finally:
        args.report.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
