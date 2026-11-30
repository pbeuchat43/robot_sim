#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Publish completed Isaac C1 revolutions as ROS LaserScan messages and measured mount TF."""

import argparse
from array import array
import hashlib
import json
import math
from pathlib import Path
import socket
import time

from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster


def laser_scan(source, unix_offset_ns):
    """Preserve source bin order and geometry; represent missing returns as positive infinity."""
    scan = LaserScan()
    scan.header.frame_id = source["frame_id"]
    scan.header.stamp = Time(nanoseconds=source["acquisition_ns"] + unix_offset_ns).to_msg()
    scan.angle_min, scan.angle_increment = source["angle_min"], source["angle_increment"]
    ranges = source["ranges"]
    if not ranges or not math.isfinite(scan.angle_increment) or scan.angle_increment == 0:
        raise ValueError("expected a nonempty angular grid with a finite nonzero step")
    scan.angle_max = source["angle_min"] + (len(ranges) - 1) * source["angle_increment"]
    scan.range_min, scan.range_max = source["range_min"], source["range_max"]
    scan.scan_time, scan.time_increment = source["scan_time"], source["time_increment"]
    if not (0 < scan.range_min < scan.range_max and scan.scan_time > 0 and scan.time_increment >= 0):
        raise ValueError("invalid source range or timing limits")
    values = []
    for r in ranges:
        if r is None:
            values.append(math.inf)
        elif math.isfinite(r) and source["range_min"] <= r <= source["range_max"]:
            values.append(r)
        else:
            raise ValueError(f"invalid source return: {r}")
    scan.ranges = array("f", values)
    return scan


def transform(parent, child, xyz, xyzw, stamp):
    if len(xyz) != 3 or not all(map(math.isfinite, xyz)) or len(xyzw) != 4 or not math.isclose(
            sum(v*v for v in xyzw), 1.0, abs_tol=1e-6):
        raise ValueError(f"invalid transform for {child}")
    message = TransformStamped()
    message.header.frame_id, message.child_frame_id = parent, child
    message.header.stamp = stamp
    t, q = message.transform.translation, message.transform.rotation
    t.x, t.y, t.z = map(float, xyz)
    q.x, q.y, q.z, q.w = map(float, xyzw)
    return message


def publish(args, report):
    node = rclpy.create_node("isaac_c1_bridge")
    pub = node.create_publisher(LaserScan, args.topic, qos_profile_sensor_data)
    static = StaticTransformBroadcaster(node)
    boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    # All source stamps share this one epoch offset. CLOCK_MONOTONIC comes
    # from the first-ray acquisition boundary in the local producer process.
    offset = time.time_ns() - time.monotonic_ns()
    report.update(topic=args.topic, unix_minus_monotonic_ns=offset, boot_id=boot, scans=[])
    mount = None
    previous = 0
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as server:
            server.settimeout(args.timeout)
            server.bind(str(args.socket))
            server.listen(1)
            peer, _ = server.accept()
            with peer, peer.makefile("rb") as stream:
                peer.settimeout(args.timeout)
                deadline = time.monotonic() + args.timeout
                while pub.get_subscription_count() == 0:
                    if time.monotonic() >= deadline:
                        raise TimeoutError("independent ROS scan subscriber was not discovered")
                    rclpy.spin_once(node, timeout_sec=.05)
                for seq in range(1, args.scans + 1):
                    line = stream.readline(1_000_000)
                    if not line.endswith(b"\n"):
                        raise ValueError(f"missing or incomplete source scan {seq}")
                    source = json.loads(line)
                    acquired = source["acquisition_ns"]
                    if not (source["sequence"] == seq and source["boot_id"] == boot and
                            previous < acquired <= time.monotonic_ns() and source["frame_id"] == "lidar_link"):
                        raise ValueError(f"invalid source scan identity or acquisition time at {seq}")
                    previous = acquired
                    scan = laser_scan(source, offset)
                    poses = [source[k] for k in ("base_xyz_in_world_m", "base_xyzw_in_world",
                                                 "lidar_xyz_in_base_m", "lidar_xyzw_in_base")]
                    if mount is None:
                        mount = poses
                        report.update(generation=source["generation"], backend=source["backend"], mount=mount)
                        static.sendTransform([transform("world", "base_link", *poses[:2], scan.header.stamp),
                                              transform("base_link", "lidar_link", *poses[2:], scan.header.stamp)])
                    elif poses != mount or source["generation"] != report["generation"] or source["backend"] != report["backend"]:
                        raise ValueError("static C1 scene, backend, or capture generation changed")
                    # The C1 first-ray header and per-ray spacing describe a sweep;
                    # do not release a completed message ahead of its final ray.
                    sweep_ns = round((len(scan.ranges)-1) * scan.time_increment * 1e9)
                    if sweep_ns > round(scan.scan_time * 1e9) + 1000:
                        raise ValueError("ray times exceed the revolution period")
                    last_ray_ns = acquired + sweep_ns
                    remaining = last_ray_ns - time.monotonic_ns()
                    if remaining > 0:
                        time.sleep(remaining / 1e9)
                    published = time.monotonic_ns()
                    actual_last_ns = source["last_firing_ns"]
                    lateness = source["max_firing_lateness_ns"]
                    if not acquired <= actual_last_ns <= published or lateness < 0:
                        raise ValueError("source ray timing is outside the acquisition/publication interval")
                    pub.publish(scan)
                    report["scans"].append(dict(sequence=seq, acquisition_ns=acquired, stamp_ns=acquired+offset,
                        nominal_last_ray_monotonic_ns=last_ray_ns, actual_last_firing_ns=actual_last_ns,
                        max_firing_lateness_ns=lateness, published_monotonic_ns=published,
                        ranges_sha256=hashlib.sha256(scan.ranges.tobytes()).hexdigest()))
                if stream.readline(1):
                    raise ValueError("producer sent more scans than requested")
        interval = (previous - report["scans"][0]["acquisition_ns"]) / 1e9
        report["source_rate_hz"] = (len(report["scans"]) - 1) / interval
    finally:
        node.destroy_node()
        args.socket.unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--socket", required=True, type=Path)
    parser.add_argument("--report", required=True, type=Path)
    parser.add_argument("--topic", default="/scan")
    parser.add_argument("--scans", required=True, type=int)
    parser.add_argument("--timeout", type=float, default=180)
    args = parser.parse_args()
    report = {"passed": False}
    rclpy.init()
    try:
        publish(args, report)
        report["passed"] = True
    except Exception as exc:
        report["failure"] = str(exc)
        raise
    finally:
        args.report.write_text(json.dumps(report, indent=2) + "\n")
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
