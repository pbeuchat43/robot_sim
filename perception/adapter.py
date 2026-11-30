#!/usr/bin/env python3
"""Publish Isaac Sim RGB/optical-Z pairs as Jazzy Frames and verify the detector output."""

import argparse
from array import array
from collections import OrderedDict
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
import select
import socket
import struct
import sys
import time
import uuid
import zlib

import numpy as np


TARGET_DEPTHS = {2.0, 2.5}
TOLERANCE_M = 0.01


def require(condition, detail):
    if not condition:
        raise ValueError(detail)


def digest(data):
    return hashlib.sha256(data).hexdigest()


def save_rgb_png(path, bgr):
    """Save RGB8 pixels losslessly using PNG's unfiltered scanline format."""
    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))

    h, w = bgr.shape[:2]
    pixels = bgr[:, :, ::-1].reshape(h, w * 3)
    rows = np.zeros((h, 1 + w * 3), dtype=np.uint8)
    rows[:, 1:] = pixels
    header = struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0)
    path.write_bytes(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", header) +
                     chunk(b"IDAT", zlib.compress(rows, level=1)) + chunk(b"IEND", b""))


@dataclass
class Capture:
    meta: dict
    bgr: np.ndarray
    rendered_z: np.ndarray
    depth_mm: np.ndarray


def quantize_depth(z):
    """Round representable positive metres to millimetres; zero is invalid."""
    represented = np.isfinite(z) & (z > 0) & (z <= 65.535)
    mm = np.zeros(z.shape, dtype="<u2")
    mm[represented] = np.rint(z[represented].astype(np.float64) * 1000).astype("<u2")
    return mm


def read_exact(stream, size, allow_eof=False):
    data = bytearray(size)
    count = 0
    while count < size:
        received = stream.readinto(memoryview(data)[count:])
        if not received:
            if allow_eof and count == 0:
                return None
            raise ValueError("truncated capture stream")
        count += received
    return data


def read_capture(stream, max_metadata_bytes=16384):
    prefix = read_exact(stream, 4, allow_eof=True)
    if prefix is None:
        return None
    length, = struct.unpack(">I", prefix)
    require(0 < length <= max_metadata_bytes, "invalid capture metadata size")
    meta = json.loads(read_exact(stream, length))
    width, height = meta["width"], meta["height"]
    require(type(width) is int and type(height) is int and 0 < width <= 1920 and 0 < height <= 1080,
            "invalid capture dimensions")
    rgb = np.frombuffer(read_exact(stream, 3 * width * height), np.uint8).reshape(height, width, 3)
    z = np.frombuffer(read_exact(stream, 4 * width * height), "<f4").reshape(height, width)
    return Capture(meta, np.ascontiguousarray(rgb[:, :, ::-1]), z, quantize_depth(z))


def make_frame(capture, boot_id, unix_offset_ns, scenario="static"):
    from rgbd_camera_interfaces.msg import Frame
    from sensor_msgs.msg import CameraInfo, Image

    m = capture.meta
    require(m["boot_id"] == boot_id, "renderer and ROS must share the Linux boot clock")
    uuid.UUID(m["generation"])
    now = time.monotonic_ns()
    require(type(m["acquisition_ns"]) is int and 0 < m["acquisition_ns"] <= now, "invalid acquisition time")
    require(type(m["sequence"]) is int and m["sequence"] >= 1, "invalid capture sequence")
    if scenario == "static":
        require(m["expected_z_m"] in TARGET_DEPTHS, "unexpected target depth")
    w, h = m["width"], m["height"]
    fx, fy, cx, cy = (float(m[field]) for field in ("fx", "fy", "cx", "cy"))
    require(all(map(math.isfinite, (fx, fy, cx, cy))) and fx > 0 and fy > 0 and
            0 <= cx < w and 0 <= cy < h, "invalid camera intrinsics")
    frame = Frame()
    ref = frame.capture
    ref.schema_version = 2
    ref.source_id, ref.generation, ref.stream_id = "isaac-sim:rgbd", m["generation"], "rgbd"
    ref.sequence, ref.acquisition_ns, ref.received_ns = m["sequence"], m["acquisition_ns"], now
    ref.clock_domain, ref.unix_offset_ns = "linux_monotonic:" + boot_id, unix_offset_ns
    frame.depth_sequence, frame.depth_acquisition_ns = ref.sequence, ref.acquisition_ns
    # RGB and depth share a render. Exposure is unknown (zero), and acquisition skew is zero.
    frame.skew_ns, frame.pairing_tolerance_ns = 0, 1
    frame.calibration_id = "pinhole-sha256:" + digest(struct.pack(">II4d", w, h, fx, fy, cx, cy))
    frame.backend = "isaac_sim_rtx"
    frame.alignment, frame.depth_convention = "aligned_to_rgb", "optical_z"
    frame.depth_unit_m, frame.invalid_depth_value = 0.001, 0
    for field, encoding, data, stride in (
        ("rgb", "bgr8", capture.bgr, w * 3), ("depth", "16UC1", capture.depth_mm, w * 2)
    ):
        image = Image()
        image.header.frame_id = "sim_camera_optical_frame" if scenario == "static" else m["optical_frame"]
        sec, nsec = divmod(ref.acquisition_ns + unix_offset_ns, 10**9)
        image.header.stamp.sec, image.header.stamp.nanosec = sec, nsec
        image.height, image.width, image.step = h, w, stride
        image.encoding = encoding
        image.data = array("B", data.tobytes())
        info = CameraInfo()
        info.header, info.height, info.width = image.header, h, w
        info.distortion_model, info.d = "plumb_bob", [0.0] * 5
        info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        setattr(frame, field, image)
        setattr(frame, field + "_info", info)
    return frame


def measure_depth(capture, box, result, spatial):
    h, w = capture.rendered_z.shape
    u, v = box.center.position.x, box.center.position.y
    half_w = box.size_x * result.roi_fraction / 2
    half_h = box.size_y * result.roi_fraction / 2
    x1, x2 = max(0, math.ceil(u-half_w)), min(w, math.ceil(u+half_w))
    y1, y2 = max(0, math.ceil(v-half_h)), min(h, math.ceil(v+half_h))
    raw = capture.depth_mm[y1:y2, x1:x2]
    z = capture.rendered_z[y1:y2, x1:x2]
    metres = raw.astype(np.float64) * 0.001
    valid = (raw != 0) & (metres >= result.min_depth_m) & (metres <= result.max_depth_m)
    require(spatial.valid and spatial.roi_pixels == raw.size and spatial.valid_pixels == int(valid.sum())
            and spatial.valid_pixels > 0, "detector and source depth samples disagree")
    decoded = float(np.median(metres[valid]))
    rendered = float(np.median(z[valid]))
    reported = float(spatial.position.z)
    require(math.isclose(reported, decoded, abs_tol=1e-7, rel_tol=0.0),
            f"detector Z {reported} differs from same-frame decoded depth {decoded}")
    require(abs(reported-rendered) <= TOLERANCE_M, "reported optical Z differs from the same rendered ROI")
    return dict(roi=[x1, y1, x2, y2], roi_pixels=int(raw.size), valid_pixels=spatial.valid_pixels,
                rendered_roi_median_m=rendered, decoded_roi_median_m=decoded,
                detector_z_m=reported, tolerance_m=TOLERANCE_M), z


def check_depth(capture, box, result, spatial):
    evidence, z = measure_depth(capture, box, result, spatial)
    target = capture.meta["expected_z_m"]
    surface_pixels = int(np.count_nonzero(np.isfinite(z) & (np.abs(z - target) <= TOLERANCE_M)))
    require(surface_pixels * 2 > z.size, "known sign face does not cover the majority of the central ROI")
    require(abs(evidence["detector_z_m"]-target) <= TOLERANCE_M and
            abs(evidence["rendered_roi_median_m"]-target) <= TOLERANCE_M, "optical Z differs from the known sign plane")
    return dict(evidence, surface_pixels=surface_pixels, expected_z_m=target)


def key(ref):
    return (ref.source_id, ref.generation, ref.stream_id, ref.sequence)


def record_match(report, match):
    matches = report["matches"]
    previous = matches[-1] if matches else None
    matches.append(match)
    if previous is None or report["depth_transition"] is not None:
        return
    before, after = previous["capture"], match["capture"]
    same_stream = all(before[field] == after[field] for field in ("source_id", "generation", "stream_id"))
    if (same_stream and after["sequence"] == before["sequence"] + 1 and
            {previous["expected_z_m"], match["expected_z_m"]} == TARGET_DEPTHS):
        report["depth_transition"] = [
            dict(sequence=row["capture"]["sequence"], expected_z_m=row["expected_z_m"],
                 rendered_z_m=row["rendered_roi_median_m"], detector_z_m=row["detector_z_m"])
            for row in (previous, match)
        ]


class Verification:
    def __init__(self, engine, profile, report, report_dir, route=None, model_key="coco"):
        self.report = report
        self.report_dir = report_dir
        self.sources = OrderedDict()
        self.route = route
        self.found = set()
        self.last_sequence = self.last_acquisition = 0
        self.generation = None
        self.boot_id = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
        self.offset = time.time_ns() - time.monotonic_ns()
        manifest = json.loads(Path(str(engine) + ".json").read_text())
        descriptor = json.loads(profile.read_text())
        # run.sh checks this working manifest against the selected deployment revision.
        sources = Path(__file__).resolve().parents[2] / "robot_deployment" / "sources.json"
        self.model_hash = json.loads(sources.read_text())["models"][model_key]["onnx_sha256"]
        self.model_id = descriptor["model_id"]
        self.profile_hash = digest(profile.read_bytes())
        self.engine_hash = digest(engine.read_bytes())
        if model_key == "cones":
            pinned = sources.parent.parent / "rgbd_object_detector/models/cones.json"
            require(profile.read_bytes() == pinned.read_bytes() and descriptor["classes"] == ["yellow_cone", "blue_cone"],
                    "expected pinned cone profile and classes")
        require(manifest["engine_sha256"] == self.engine_hash and manifest["profile_sha256"] == self.profile_hash
                and manifest["model_sha256"] == descriptor["onnx_sha256"] == self.model_hash
                and "4090" in manifest["gpu_name"], f"expected pinned {model_key} model and a 4090 engine manifest")
        self.cones = model_key == "cones"
        report.update(engine_manifest=manifest, frames_published=0, results_received=0, matches=[],
                      observed_labels={}, depth_transition=None)

    def publish(self, capture, publisher, transforms=None):
        if self.route:
            route_metadata = self.route.validate_capture(capture.meta)
        frame = make_frame(capture, self.boot_id, self.offset, "route" if self.route else "static")
        ref = frame.capture
        require(self.generation in (None, ref.generation) and ref.sequence > self.last_sequence and
                ref.acquisition_ns > self.last_acquisition, "regressed frame identity or acquisition time")
        self.generation, self.last_sequence, self.last_acquisition = ref.generation, ref.sequence, ref.acquisition_ns
        self.sources[key(ref)] = (capture, frame)
        if len(self.sources) > 32:
            self.sources.popitem(last=False)
        if transforms:
            transforms.publish(frame.rgb.header.stamp, capture.meta["base_xyz_m"], capture.meta["base_yaw_rad"])
        publisher.publish(frame)
        if self.route:
            route_metadata.update(adapter_received_ns=ref.received_ns, published_ns=time.monotonic_ns())
            self.route.rows[ref.sequence].update(route_metadata)
            if self.cones:
                self.route.keep_source(capture, frame)
        self.report["frames_published"] += 1

    def check_result(self, frame, result):
        """Validate the actual input identity, detector artifacts, geometry and freshness."""
        ref = frame.capture
        require(result.capture == ref and result.schema_version == 2, "capture reference differs from published frame")
        for field in ("depth_sequence", "depth_acquisition_ns", "depth_exposure_midpoint_ns",
                      "depth_exposure_duration_ns", "skew_ns", "pairing_tolerance_ns", "calibration_id"):
            require(getattr(result, field) == getattr(frame, field), "mismatched " + field)
        header = frame.rgb.header
        require(result.detections.header == header and result.camera_backend == frame.backend and
                (result.source_width, result.source_height) == (frame.rgb.width, frame.rgb.height),
                "result header or source geometry differs from published frame")
        require((result.engine_sha256, result.model_profile_sha256, result.model_sha256, result.model_id) ==
                (self.engine_hash, self.profile_hash, self.model_hash, self.model_id) and
                result.inference_backend == "tensorrt_cuda:fp16_with_fp32_fallback", "unexpected detector backend or artifact")
        require(ref.acquisition_ns <= result.started_ns <= result.completed_ns and
                result.source_age_ns == result.completed_ns - ref.acquisition_ns and
                result.source_age_ns <= result.max_frame_age_ns, "invalid source age or detector timestamps")
        detections = result.detections.detections
        require(len(detections) == len(result.spatial), "detection/spatial count mismatch")
        return detections

    def receive(self, result):
        received_ns = time.monotonic_ns()
        self.report["results_received"] += 1
        require(key(result.capture) in self.sources, "unknown, duplicate, or expired result capture identity")
        capture, frame = self.sources.pop(key(result.capture))
        detections = self.check_result(frame, result)
        ref = frame.capture
        header = frame.rgb.header
        if self.cones:
            for index, (det, spatial) in enumerate(zip(detections, result.spatial)):
                require(spatial.detection_index == index and det.header == header and len(det.results) == 1,
                        "invalid spatial/detection association")
                label = det.results[0].hypothesis.class_id
                labels = self.report["observed_labels"]
                labels[label] = labels.get(label, 0) + 1
            self.route.receive_cones(capture, result, received_ns)
            return
        if self.route:
            self.route.receive(result, received_ns)
        for index, (det, spatial) in enumerate(zip(detections, result.spatial)):
            require(spatial.detection_index == index and det.header == header and len(det.results) == 1,
                    "invalid spatial/detection association")
            hypothesis = det.results[0].hypothesis
            labels = self.report["observed_labels"]
            labels[hypothesis.class_id] = labels.get(hypothesis.class_id, 0) + 1
            if hypothesis.class_id != "stop sign":
                continue
            box = det.bbox
            u, v = box.center.position.x, box.center.position.y
            if not self.route and (abs(u - capture.meta["cx"]) > box.size_x / 2 or abs(v - capture.meta["cy"]) > box.size_y / 2):
                continue
            require(math.isfinite(hypothesis.score) and result.score_threshold <= hypothesis.score <= 1.0,
                    "invalid stop-sign confidence")
            evidence = dict(capture={field: getattr(ref, field) for field in ref.get_fields_and_field_types()},
                            depth_sequence=frame.depth_sequence, depth_acquisition_ns=frame.depth_acquisition_ns,
                            calibration_id=frame.calibration_id, optical_frame=header.frame_id,
                            header_unix_ns=header.stamp.sec * 10**9 + header.stamp.nanosec,
                            class_id=hypothesis.class_id, score=hypothesis.score, threshold=result.score_threshold,
                            bbox_center_xywh=[u, v, box.size_x, box.size_y], detection_index=index,
                            position_xyz_m=[spatial.position.x, spatial.position.y, spatial.position.z] if spatial.valid else None,
                            width=frame.rgb.width, height=frame.rgb.height, camera_k=list(frame.rgb_info.k),
                            source_bgr8_sha256=digest(capture.bgr), source_z_float32_le_sha256=digest(capture.rendered_z),
                            source_depth_16uc1_le_sha256=digest(capture.depth_mm), inference_ns=result.inference_ns,
                            source_age_ns=result.source_age_ns, max_frame_age_ns=result.max_frame_age_ns,
                            inference_backend=result.inference_backend)
            if self.route:
                try:
                    require(spatial.valid, "invalid stop-sign spatial estimate: " + spatial.invalid_reason)
                    depth, rendered = measure_depth(capture, box, result, spatial)
                    evidence.update(depth)
                    sample = self.route.measure(capture, box, spatial, evidence, rendered)
                    if sample and sample not in self.route.samples:
                        filename = f"source-rgb-{sample}-seq-{ref.sequence}.png"
                        self.report_dir.mkdir(parents=True, exist_ok=True)
                        save_rgb_png(self.report_dir / filename, capture.bgr)
                        evidence["source_rgb_image"] = filename
                        self.route.samples.add(sample)
                except ValueError as error:
                    self.route.record_invalid(ref.sequence, evidence, str(error))
                continue
            evidence.update(check_depth(capture, box, result, spatial))
            if evidence["expected_z_m"] not in self.found:
                filename = f"source-rgb-{evidence['expected_z_m']:.1f}m-seq-{ref.sequence}.png"
                self.report_dir.mkdir(parents=True, exist_ok=True)
                save_rgb_png(self.report_dir / filename, capture.bgr)
                evidence["source_rgb_image"] = filename
            record_match(self.report, evidence)
            self.found.add(evidence["expected_z_m"])
            print(f"matched stop sign, sequence {ref.sequence}, optical Z {spatial.position.z:.3f} m", flush=True)


def run(args, report):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rgbd_camera_interfaces.msg import Frame
    from rgbd_object_detector_interfaces.msg import CaptureDetections, Status

    route = None
    cli_args = []
    if args.scenario != "static":
        from route_tf import RouteTF, load_camera_mount

        if args.scenario == "cones":
            from cone_verifier import ConeVerifier
            route = ConeVerifier(report, load_camera_mount("campus", args.camera_model), args.fps, args.report.parent)
        else:
            import render_route
            from route_verifier import RouteVerifier
            route = RouteVerifier(report, load_camera_mount(args.scenario, args.camera_model), render_route.RoutePlan(args.fps), args.scenario)
        require(args.frames_topic.startswith("/") and args.frames_topic.endswith("/camera/frames"),
                "route frames topic must be an absolute .../camera/frames path")
        namespace = args.frames_topic.removesuffix("/camera/frames")
        report["tf_topics"] = [namespace + "/tf", namespace + "/tf_static"]
        cli_args = ["--ros-args", "-r", "/tf:=" + report["tf_topics"][0], "-r", "/tf_static:=" + report["tf_topics"][1]]
    verification = Verification(args.engine, args.profile, report, args.report.parent, route,
                                model_key="cones" if args.scenario == "cones" else "coco")
    rclpy.init(args=[])
    node = rclpy.create_node("isaac_rgbd_adapter", cli_args=cli_args)
    transforms = RouteTF(node, route.mount) if route else None
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    publisher = node.create_publisher(Frame, args.frames_topic, qos)
    node.create_subscription(CaptureDetections, args.detections_topic, verification.receive, qos)
    if route:
        status_topic = args.detections_topic.rsplit("/", 1)[0] + "/status"
        report["detector_status_topic"] = status_topic
        node.create_subscription(Status, status_topic, route.detector_status, qos)
    deadline = time.monotonic() + args.timeout
    bound = False
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as listener:
            listener.bind(str(args.socket))
            bound = True
            listener.listen(1)
            print(f"listening on {args.socket}", flush=True)
            listener.settimeout(args.timeout)
            connection, _ = listener.accept()
            with connection, connection.makefile("rb", buffering=0) as stream:
                while time.monotonic() < deadline:
                    # Service detector status and result callbacks even when captures arrive continuously.
                    for _ in range(3):
                        rclpy.spin_once(node, timeout_sec=0)
                    if report["depth_transition"]:
                        break
                    if not select.select([connection], [], [], 0.005)[0]:
                        continue
                    connection.settimeout(max(0.001, deadline - time.monotonic()))
                    capture = read_capture(stream)
                    if capture is None:
                        break
                    verification.publish(capture, publisher, transforms)
                else:
                    raise TimeoutError("timed out before capture stream met its completion condition")
            drain_start = time.monotonic()
            drain_until = drain_start + 2.0
            while (not report["depth_transition"] and time.monotonic() < drain_until and
                   (verification.sources or (route and time.monotonic() < drain_start + .6))):
                rclpy.spin_once(node, timeout_sec=0.02)
            if route:
                route.finish()
            else:
                require(verification.found == TARGET_DEPTHS,
                        f"missing matched stop sign at {sorted(TARGET_DEPTHS - verification.found)} metres")
                require(report["depth_transition"], "no consecutive verified captures across a sign depth transition")
    finally:
        if route:
            route.summarize()
        if bound:
            args.socket.unlink(missing_ok=True)
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--socket", type=Path, required=True)
    parser.add_argument("--report", type=Path, required=True)
    parser.add_argument("--engine", type=Path, required=True)
    parser.add_argument("--profile", type=Path, required=True)
    parser.add_argument("--scenario", choices=("static", "route", "campus", "cones"), default="static")
    from route_fixture import CAMERA_MODELS
    parser.add_argument("--camera-model", choices=CAMERA_MODELS, default="generic")
    parser.add_argument("--fps", type=int, default=4, help="nominal moving-route capture rate in Hz")
    parser.add_argument("--frames-topic", default="/sim/camera/frames")
    parser.add_argument("--detections-topic", default="/sim/detector/capture_detections")
    parser.add_argument("--timeout", type=float, default=240.0, help="total seconds including renderer connection")
    args = parser.parse_args()
    report = dict(passed=False, scenario=args.scenario, camera_model=args.camera_model, frames_topic=args.frames_topic, detections_topic=args.detections_topic)
    try:
        require(math.isfinite(args.timeout) and args.timeout > 0, "timeout must be positive and finite")
        run(args, report)
        report["passed"] = True
    except (Exception, KeyboardInterrupt) as error:
        report["error"] = f"{type(error).__name__}: {error}"
        print(report["error"], file=sys.stderr)
    finally:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
