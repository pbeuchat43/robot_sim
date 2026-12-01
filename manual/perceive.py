#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Publish exact source RGB-D frames and produce independent raw and estimated cone positions."""
import argparse
from collections import OrderedDict
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import socket
import sys
from threading import Lock, Thread
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "autonomy"))
sys.path.insert(0, str(ROOT / "perception"))
isaac = Path(os.environ.get("ISAAC_SIM_ROOT", ROOT / ".local/isaac-sim-6.2.0"))
sys.path.append(str(isaac / "exts/omni.pip.compute/pip_prebundle"))

from adapter import key, make_frame, read_capture, read_exact, require, Verification
from camera_setup import FRAMES, GRID, stereo_pair
from odometry import StereoVO, base_from_left_camera
from policy import Policy, WHEELBASE
from manual_ipc import MAX_SPEED_M_PER_S, MAX_STEERING_RAD, write_json


@dataclass
class Pending:
    frame: object
    dt: float
    display_context: dict
    raw: dict | None = None
    motion: dict | None = None
    vio_ready_ns: int | None = None


class LiveViews:
    """Bound the source/result join and apply each relative motion in source order."""
    def __init__(self, ipc, log, filtered, verification, project):
        self.ipc, self.log = ipc, log
        self.verification, self.project = verification, project
        # Wall-clock captures can be delayed while the car continues at full
        # throttle. Allow the full-lock bicycle rates plus margin for slip and
        # odometry noise. Both the native tracker and the map use this gate.
        max_speed = 1.25 * MAX_SPEED_M_PER_S
        rates = (max_speed, max_speed * math.tan(MAX_STEERING_RAD) / WHEELBASE)
        self.cone_estimator = Policy(max_motion_rates=rates) if filtered else None
        self.pending = OrderedDict()
        self.last_raw = self.last_filtered = 0
        self.reset_epoch = 0
        self.lock = Lock()

    def record(self, event, **fields):
        self.log.write(json.dumps(dict(event=event, **fields), separators=(",", ":"), allow_nan=False) + "\n")

    def register(self, frame, dt, *, manual_reset_epoch=0, pace_reset_epoch=0, pace_reference=None):
        with self.lock:
            require(manual_reset_epoch >= self.reset_epoch, "regressed manual reset counter")
            reset = manual_reset_epoch != self.reset_epoch
            if reset:
                self.pending.clear()
                if self.cone_estimator is not None:
                    self.cone_estimator.step(None, [], estimation_only=True)
                self.reset_epoch = manual_reset_epoch
            # UI metadata stays with this capture through the detector and VIO joins.
            context = dict(manual_reset_epoch=manual_reset_epoch, pace_reset_epoch=pace_reset_epoch,
                           pace_reference=pace_reference)
            self.pending[key(frame.capture)] = Pending(frame, dt, context)
            # More than the detector freshness interval at 30 Hz. An absent
            # result cannot accumulate image buffers during an interactive session.
            if len(self.pending) > 20:
                _, old = self.pending.popitem(last=False)
                self.record("expired", sequence=old.frame.capture.sequence, acquisition_ns=old.frame.capture.acquisition_ns)
            return reset

    def publish(self, name, packet):
        packet["ready_ns"] = time.monotonic_ns()
        write_json(self.ipc / (name + ".json"), packet)
        self.record(name, **packet)

    def detection(self, result, base_from_camera):
        with self.lock:
            identity = key(result.capture)
            item = self.pending.get(identity)
            seq = result.capture.sequence
            if item is None or seq <= self.last_raw:
                self.record("unmatched", sequence=seq, acquisition_ns=result.capture.acquisition_ns)
                return
            self.verification.check_result(item.frame, result)
            # The detector emits increasing capture sequences. Missing results
            # cannot update either live view after this frame has overtaken them.
            while next(iter(self.pending)) != identity:
                _, old = self.pending.popitem(last=False)
                self.record("superseded", sequence=old.frame.capture.sequence,
                            acquisition_ns=old.frame.capture.acquisition_ns)
            fresh = time.monotonic_ns() - result.capture.acquisition_ns <= result.max_frame_age_ns
            points = self.project(result, item.frame, base_from_camera) if fresh else []
            item.raw = dict(sequence=seq, acquisition_ns=result.capture.acquisition_ns,
                            status="ok" if fresh else "stale", exact=True, point_count=len(points),
                            detector_completed_ns=result.completed_ns, max_age_ns=result.max_frame_age_ns,
                            points=points, **item.display_context)
            self.publish("raw", item.raw)
            self.last_raw = seq
            self.finish(identity, item)

    def motion(self, identity, motion):
        with self.lock:
            item = self.pending.get(identity)
            if item is not None:
                item.motion = motion
                item.vio_ready_ns = time.monotonic_ns()
                self.finish(identity, item)

    def finish(self, identity, item):
        seq, acq = item.frame.capture.sequence, item.frame.capture.acquisition_ns
        if self.cone_estimator is None:
            del self.pending[identity]
            return
        if item.motion is None:
            return
        m, raw = item.motion, item.raw
        # Clear a lost VIO view immediately, even if the detector is still working.
        if seq > self.last_filtered and (not m["valid"] or raw is not None):
            if self.last_filtered != seq - 1:
                # We have no chained ego displacement bridging an omitted capture.
                self.cone_estimator.step(None, [], estimation_only=True)
            status = "ok"
            if not m["valid"]:
                status = "initializing" if m["reason"].startswith(("initializing", "awaiting")) else "tracking_lost"
            elif raw["status"] != "ok" or time.monotonic_ns() - acq > raw["max_age_ns"]:
                status = "stale"
            reply = self.cone_estimator.step(
                m["delta"] if status == "ok" else None,
                raw["points"] if status == "ok" else [], item.dt, estimation_only=True)
            if status == "ok" and reply["reason"] == "missing_or_discontinuous_vo":
                status = "discontinuous"
            # A filter that has only one observation still equals that raw point.
            # Retain confirmed predictions, identifying them for hollow rendering.
            cone_estimates = [t for t in reply["cone_estimates"] if t["observation_count"] >= 2]
            self.publish("filtered", dict(
                sequence=seq, acquisition_ns=acq, status=status, points=[t["xy"] for t in cone_estimates],
                point_count=len(cone_estimates), cone_ids=[t["cone_id"] for t in cone_estimates],
                predicted=[t["unseen_s"] > 0 for t in cone_estimates], unseen_s=[t["unseen_s"] for t in cone_estimates],
                vio_valid=m["valid"], vio_reason=m["reason"], vio_backend=m["backend"],
                vio_delta=m["delta"] if m["valid"] else None, rejected_delta=m.get("rejected_delta"),
                native_tracker_restarted=m.get("native_tracker_restarted", False), dt_s=item.dt,
                observations_left=m.get("observations_left"), observations_right=m.get("observations_right"),
                imu_count=m["imu"]["registered_count"], vio_ready_ns=item.vio_ready_ns,
                stereo_timestamp_ns=m["image_timestamp_ns"], raw_ready_ns=raw["ready_ns"] if raw else None,
                **item.display_context))
            self.last_filtered = seq
        if raw is not None:
            del self.pending[identity]

    def drained(self):
        with self.lock:
            return not self.pending


def main(args):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rgbd_camera_interfaces.msg import Frame
    from rgbd_object_detector_interfaces.msg import CaptureDetections
    from route_tf import load_camera_mount
    from drive import observations

    filtered = args.pipeline == "filtered"
    verification = Verification(ROOT / ".local/models/cones.engine", ROOT.parent / "rgbd_object_detector/models/cones.json",
                                {}, args.run, model_key="cones")
    boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    offset = time.time_ns() - time.monotonic_ns()
    mount = load_camera_mount("campus")
    qos = QoSProfile(depth=4, reliability=ReliabilityPolicy.BEST_EFFORT)
    rclpy.init(args=[])
    node = rclpy.create_node("sim_manual_perception")
    base_from_camera = None
    errors = []
    try:
        with (args.run / "perception.jsonl").open("w", buffering=1) as log:
            views = LiveViews(args.ipc, log, filtered, verification, observations)
            pub = node.create_publisher(Frame, args.namespace + "/camera/frames", qos)
            sub = node.create_subscription(CaptureDetections, args.namespace + "/detector/capture_detections",
                                           lambda msg: views.detection(msg, base_from_camera), qos)
            deadline = time.monotonic() + 45
            while not pub.get_subscription_count() or not sub.get_publisher_count():
                require(time.monotonic() < deadline, "timed out discovering local cone detector")
                rclpy.spin_once(node, timeout_sec=.02)

            def sensor_loop(stream):
                nonlocal base_from_camera
                vo = calibration = None
                previous = None
                while capture := read_capture(stream, 1_048_576 if filtered else 16_384):
                    meta = capture.meta
                    seq = meta["sequence"]
                    require(seq == (previous["sequence"] + 1 if previous else 1), "non-contiguous capture sequence")
                    require(not previous or previous["acquisition_ns"] < meta["acquisition_ns"], "regressed acquisition")
                    require(meta["optical_frame"] == FRAMES["left"] and (meta["width"], meta["height"]) == (640, 480),
                            "manual view requires the 640 × 480 stereo left camera")
                    current = [meta[k] for k in ("generation", *GRID, "stereo_baseline_m")]
                    if filtered:
                        current.append(meta["imu_calibration"])
                        left, right = stereo_pair(stream, capture, read_exact)
                    if calibration is None:
                        calibration = current
                        baseline = meta["stereo_baseline_m"]
                        require(.001 < baseline < .5, "invalid stereo baseline")
                        rig = dict(midpoint_xyz=mount["translation_m"], pitch_rad=mount["rotation_rpy_rad"][1],
                                   baseline_m=baseline)
                        base_from_camera = base_from_left_camera(**rig)
                    require(current == calibration, "sensor identity or calibration changed")
                    frame = make_frame(capture, boot, offset, "manual")
                    reset = views.register(frame, meta["dt_s"], manual_reset_epoch=meta.get("manual_reset_epoch", 0),
                                           pace_reset_epoch=meta.get("pace_reset_epoch", 0),
                                           pace_reference=meta.get("pace_reference"))
                    pub.publish(frame)
                    with views.lock:
                        views.record("published", sequence=seq, acquisition_ns=meta["acquisition_ns"],
                                     ready_ns=time.monotonic_ns())
                    if filtered:
                        if reset:
                            vo = None
                        if reset and not meta["imu_samples"]:
                            # Exposure can precede the first 240 Hz sample at the starting pose.
                            motion = dict(valid=False, reason="awaiting_imu_after_reset", delta=None,
                                          backend="nvidia_cuvslam_stereo_inertial", imu={"registered_count": 0},
                                          image_timestamp_ns=meta["stereo_timestamp_ns"])
                        else:
                            if vo is None:
                                vo = StereoVO(**{k: meta[k] for k in ("fx", "fy", "cx", "cy")}, **rig,
                                              inertial=True, imu_calibration=meta["imu_calibration"],
                                              accepts_delta=views.cone_estimator.accepts_delta)
                            motion = vo.update(left, right, meta["stereo_timestamp_ns"], imu_samples=meta["imu_samples"])
                        views.motion(key(frame.capture), motion)
                    previous = meta

            with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as listener:
                listener.bind(str(args.ipc / "sensor.sock"))
                listener.listen(1)
                conn, _ = listener.accept()
                with conn, conn.makefile("rb", buffering=0) as stream:
                    def read_sensors():
                        try:
                            sensor_loop(stream)
                        except Exception as exc:
                            errors.append(exc)
                    # The detector callback can publish raw cones while this worker
                    # is reading the next image or running the native stereo/IMU update.
                    worker = Thread(target=read_sensors, name="manual-sensor-reader")
                    worker.start()
                    try:
                        while worker.is_alive():
                            rclpy.spin_once(node, timeout_sec=.01)
                        if errors:
                            raise errors[0]
                        deadline = time.monotonic() + .55
                        while not views.drained() and time.monotonic() < deadline:
                            rclpy.spin_once(node, timeout_sec=.01)
                    finally:
                        if worker.is_alive():
                            conn.shutdown(socket.SHUT_RDWR)
                        worker.join()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ipc", type=Path, required=True)
    parser.add_argument("--run", type=Path, required=True)
    parser.add_argument("--namespace", required=True)
    parser.add_argument("--pipeline", required=True, choices=("raw", "filtered"))
    main(parser.parse_args())
