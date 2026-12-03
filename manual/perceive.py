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
from camera_setup import CAMERA_MODELS, GRID, stereo_pair
from odometry import StereoVO
from policy import Policy, WHEELBASE
from manual_ipc import MAX_SPEED_M_PER_S, MAX_STEERING_RAD, ODOMETRY_MODES, write_json
from policy_view import CaptureRig, Exposure, new_session, policy_packet


@dataclass
class Pending:
    frame: object
    dt: float
    display_context: dict
    meta: dict
    exposure: Exposure
    filtered: dict | None = None
    raw: dict | None = None
    motion: dict | None = None
    vio_ready_ns: int | None = None


class CaptureOdometry:
    """One native tracker for consecutive exposures in the selected mode."""
    def __init__(self, rig, accepts_delta):
        self.rig = rig
        self.accepts_delta = accepts_delta
        self.tracker = None

    def update(self, meta, mode, left, right, exposure, *, restart):
        if restart:
            self.tracker = None
        if mode == "off":
            return dict(valid=False, delta=None, reason="odometry_disabled", backend="disabled")
        inertial = mode == "vio"
        samples = meta["imu_samples"] if inertial else None
        if inertial and self.tracker is None and not samples:
            return dict(valid=False, reason="awaiting_imu_after_reset", delta=None,
                        backend="nvidia_cuvslam_stereo_inertial")
        if self.tracker is None:
            intrinsics = {k: self.rig.stereo[k] for k in ("fx", "fy", "cx", "cy")}
            self.tracker = StereoVO(**intrinsics, **self.rig.stereo_geometry, inertial=inertial,
                                    imu_calibration=meta["imu_calibration"] if inertial else None,
                                    accepts_delta=self.accepts_delta)
        return self.tracker.update(left, right, meta["stereo_timestamp_ns"], imu_samples=samples,
                                   base_from_left=exposure.base_from_left, capture_sequence=meta["sequence"],
                                   camera_generation=meta["generation"], clock_domain="isaac_simulation:" + meta["generation"])


class LiveViews:
    """Bound the source/result join and apply each relative motion in source order."""
    def __init__(self, ipc, log, filtered, verification, project):
        self.ipc, self.log = ipc, log
        self.verification, self.project = verification, project
        # Wall-clock captures can be delayed while the car continues at full
        # throttle. Allow the full-lock bicycle rates plus margin for slip and
        # odometry noise. Both the native tracker and the map use this gate.
        max_speed = 1.25 * MAX_SPEED_M_PER_S
        self.rates = (max_speed, max_speed * math.tan(MAX_STEERING_RAD) / WHEELBASE)
        self.mode = "vio" if filtered else "off"
        self.odometry_epoch = 0
        self.cone_estimator = Policy(max_motion_rates=self.rates) if filtered else None
        self.session = new_session(self.rates, self.mode) if filtered else None
        self.pending = OrderedDict()
        self.last_raw = self.last_filtered = 0
        self.reset_epoch = self.policy_reset_id = 0
        self.policy_authority_epoch = None
        self.lock = Lock()

    def record(self, event, **fields):
        self.log.write(json.dumps(dict(event=event, **fields), separators=(",", ":"), allow_nan=False) + "\n")

    def register(self, frame, meta, exposure):
        manual_reset_epoch = meta.get("manual_reset_epoch", 0)
        with self.lock:
            require(manual_reset_epoch >= self.reset_epoch, "regressed manual reset counter")
            mode = meta.get("odometry_mode", "vio") if self.session else "off"
            mode_epoch = meta.get("odometry_epoch", 0)
            require(mode in ODOMETRY_MODES and mode_epoch >= self.odometry_epoch, "invalid odometry selection")
            switched = (mode, mode_epoch) != (self.mode, self.odometry_epoch)
            reset = manual_reset_epoch != self.reset_epoch or switched
            restart_id = meta.get("policy_reset_id", 0)
            require(restart_id >= self.policy_reset_id, "regressed policy restart counter")
            if reset or restart_id != self.policy_reset_id:
                if self.session is not None:
                    if reset:
                        self.cone_estimator.step(None, [], estimation_only=True)
                    else:
                        # Finish any unapplied displacements before retiring their
                        # detector callbacks. The manual map remains in the current frame.
                        for pending in self.pending.values():
                            seq = pending.frame.capture.sequence
                            if seq > self.last_filtered:
                                motion = pending.motion
                                continuous = seq == self.last_filtered + 1 and motion and motion["valid"]
                                off = self.mode == "off" and seq == self.last_filtered + 1
                                self.cone_estimator.step(motion["delta"] if continuous else None, [], pending.dt,
                                                         estimation_only=True, uncompensated_speed_m_per_s=0. if off else None)
                                self.last_filtered = seq
                    if switched:
                        self.session = new_session(self.rates, mode)
                    else:
                        self.session.reset()
                self.pending.clear()
                self.reset_epoch = manual_reset_epoch
                self.policy_reset_id = restart_id
                self.mode, self.odometry_epoch = mode, mode_epoch
            # UI metadata stays with this capture through the detector and VIO joins.
            ref = frame.capture
            projection = {k: meta[k] for k in GRID}
            projection["base_from_camera"] = exposure.base_from_rgb.tolist()
            context = dict(source_id=ref.source_id, stream_id=ref.stream_id, generation=ref.generation,
                           manual_reset_epoch=manual_reset_epoch, policy_reset_id=restart_id,
                           odometry_mode=mode, odometry_epoch=mode_epoch,
                           pace_reset_epoch=meta.get("pace_reset_epoch", 0),
                           pace_reference=meta.get("pace_reference"), authority_epoch=meta["authority_epoch"],
                           autonomous=meta["autonomous"], projection=projection, pan_rad=exposure.pan_rad)
            self.pending[key(ref)] = Pending(frame, meta["dt_s"], context, meta, exposure)
            # More than the detector freshness interval at 30 Hz. An absent
            # result cannot accumulate image buffers during an interactive session.
            if len(self.pending) > 20:
                _, old = self.pending.popitem(last=False)
                self.missing(old)
                self.record("expired", sequence=old.frame.capture.sequence, acquisition_ns=old.frame.capture.acquisition_ns)
            return reset

    def publish(self, name, packet):
        packet["ready_ns"] = time.monotonic_ns()
        write_json(self.ipc / (name + ".json"), packet)
        self.record(name, **packet)

    def run_policy(self, item):
        # A new operator takeover can restart a latched drive where it stands.
        # Consecutive autonomous captures retain the safety latch and healthy
        # handoffs retain the planner, matching history and camera search.
        epoch = item.meta["authority_epoch"]
        screen = self.session.motion_filter
        if (self.policy_authority_epoch is not None and epoch > self.policy_authority_epoch
                and item.meta["autonomous"] and screen is not None and screen.latched):
            self.session.reset()
        self.policy_authority_epoch = epoch
        return policy_packet(self.session, item)

    def missing(self, item):
        # A detector drop still advances the native clock and the command interlocks.
        if self.session is not None and item.motion is not None:
            self.run_policy(item)

    def detection(self, result):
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
                self.missing(old)
                self.record("superseded", sequence=old.frame.capture.sequence,
                            acquisition_ns=old.frame.capture.acquisition_ns)
            fresh = 0 <= time.monotonic_ns() - result.capture.acquisition_ns <= result.max_frame_age_ns
            points = self.project(result, item.frame, item.exposure.base_from_rgb) if fresh else []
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
        # A lost tracker clears immediately. Off intentionally has no motion
        # estimate and still updates its map from the matched detector result.
        off = self.mode == "off"
        lost = not off and not m["valid"]
        if seq > self.last_filtered and (lost or raw is not None):
            if self.last_filtered != seq - 1:
                # We have no chained ego displacement bridging an omitted capture.
                self.cone_estimator.step(None, [], estimation_only=True)
            status = "ok"
            if lost:
                status = "initializing" if m["reason"].startswith(("initializing", "awaiting")) else "tracking_lost"
            elif raw["status"] != "ok" or time.monotonic_ns() - acq > raw["max_age_ns"]:
                status = "stale"
            reply = self.cone_estimator.step(
                m["delta"] if status == "ok" else None,
                raw["points"] if status == "ok" else [], item.dt, estimation_only=True,
                uncompensated_speed_m_per_s=0. if off and status == "ok" else None)
            if status == "ok" and reply["reason"] == "missing_or_discontinuous_vo":
                status = "discontinuous"
            cone_estimates = reply["cone_estimates"]
            if not off:
                cone_estimates = [t for t in cone_estimates if t["observation_count"] >= 2]
            item.filtered = dict(
                sequence=seq, acquisition_ns=acq, status=status, points=[t["xy"] for t in cone_estimates],
                point_count=len(cone_estimates), cone_ids=[t["cone_id"] for t in cone_estimates],
                predicted=[t["unseen_s"] > 0 for t in cone_estimates], unseen_s=[t["unseen_s"] for t in cone_estimates],
                vio_valid=m["valid"], vio_reason=m["reason"], vio_backend=m["backend"],
                vio_delta=m["delta"] if m["valid"] else None, rejected_delta=m.get("rejected_delta"),
                native_tracker_restarted=m.get("native_tracker_restarted", False), dt_s=item.dt,
                observations_left=m.get("observations_left"), observations_right=m.get("observations_right"),
                imu_count=m.get("imu", {}).get("registered_count", 0), vio_ready_ns=item.vio_ready_ns,
                stereo_timestamp_ns=item.meta["stereo_timestamp_ns"], raw_ready_ns=raw["ready_ns"] if raw else None,
                **item.display_context)
            self.last_filtered = seq
            if raw is None:
                # Invalidate the displayed roll-forward immediately. A matched detector
                # may still let the policy bridge this native VIO loss at the same exposure.
                self.publish("filtered", dict(item.filtered, max_age_ns=None))
        if raw is not None:
            policy = self.run_policy(item)
            if seq == self.last_filtered and item.filtered is not None:
                self.publish("filtered", dict(item.filtered, raw_ready_ns=raw["ready_ns"],
                                              max_age_ns=raw["max_age_ns"], policy=policy))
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
    errors = []
    try:
        with (args.run / "perception.jsonl").open("w", buffering=1) as log:
            views = LiveViews(args.ipc, log, filtered, verification, observations)
            pub = node.create_publisher(Frame, args.namespace + "/camera/frames", qos)
            sub = node.create_subscription(CaptureDetections, args.namespace + "/detector/capture_detections",
                                           views.detection, qos)
            deadline = time.monotonic() + 45
            while not pub.get_subscription_count() or not sub.get_publisher_count():
                require(time.monotonic() < deadline, "timed out discovering local cone detector")
                rclpy.spin_once(node, timeout_sec=.02)

            def sensor_loop(stream):
                rig = odometry = calibration = None
                previous = None
                while capture := read_capture(stream, 1_048_576 if filtered else 16_384):
                    meta = capture.meta
                    seq = meta["sequence"]
                    require(seq == (previous["sequence"] + 1 if previous else 1), "non-contiguous capture sequence")
                    require(not previous or previous["acquisition_ns"] < meta["acquisition_ns"], "regressed acquisition")
                    model = meta.get("camera_model", "generic")
                    require(args.camera_model is None or model == args.camera_model, "unexpected camera model")
                    current = [meta.get(k) for k in ("generation", "camera_model", "optical_frame", *GRID,
                                                       "stereo_baseline_m", "stereo_left", "stereo_right",
                                                       "imu_calibration")]
                    if calibration is None:
                        calibration = current
                        rig = CaptureRig(meta, mount)
                        if filtered:
                            odometry = CaptureOdometry(rig, views.cone_estimator.accepts_delta)
                    require(current == calibration, "sensor identity or calibration changed")
                    if filtered:
                        left, right = stereo_pair(stream, capture, read_exact)
                    exposure = rig.exposure(meta)
                    frame = make_frame(capture, boot, offset, "manual")
                    reset = views.register(frame, meta, exposure)
                    pub.publish(frame)
                    with views.lock:
                        views.record("published", sequence=seq, acquisition_ns=meta["acquisition_ns"],
                                     ready_ns=time.monotonic_ns())
                    if filtered:
                        motion = odometry.update(meta, views.mode, left, right, exposure, restart=reset)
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
    parser.add_argument("--camera-model", choices=CAMERA_MODELS)
    main(parser.parse_args())
