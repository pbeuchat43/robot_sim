# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Score the cone detector against a surveyed course and its exact rendered depth."""
from collections import Counter
import math

import numpy as np

from adapter import digest, measure_depth, require, save_rgb_png
import cone_track as track
from route_verifier import CameraPose, check_rgb_calibration, milliseconds, rgb_calibration


MIN_WIDTH_PX = 8
MIN_HEIGHT_PX = 10
MIN_BODY_PIXELS = 8
MIN_VISIBLE_FRACTION = .60
BODY_DEPTH_TOLERANCE_M = .012
MIN_IOU = .25
BODY_BASE_Z = .002
SLOPE = (track.TIP_RADIUS_M - track.BODY_RADIUS_M) / (track.HEIGHT_M - BODY_BASE_Z)
AZIMUTH = np.arange(64) * (2 * np.pi / 64)
OUTLINE = np.concatenate([
    np.column_stack((radius * np.cos(AZIMUTH), radius * np.sin(AZIMUTH), np.full(64, z)))
    for z, radius in ((0., track.FLANGE_RADIUS_M), (track.FLANGE_HEIGHT_M, track.FLANGE_RADIUS_M),
                      (BODY_BASE_Z, track.BODY_RADIUS_M), (track.HEIGHT_M, track.TIP_RADIUS_M))
])


def world_rays(camera, bounds):
    """Unnormalised directions; a ray parameter of one metre is one optical Z metre."""
    left, top, right, bottom = bounds
    v, u = np.ogrid[top:bottom, left:right]
    k = camera.meta
    u, v = (u + .5 - k["cx"]) / k["fx"], (v + .5 - k["cy"]) / k["fy"]
    return [axis[0]*u + axis[1]*v + axis[2] for axis in camera.rotation]


def nominal_body_depth(camera, cone, bounds):
    """First ideal frustum-side hit in the middle 15–85% of its height, in optical metres."""
    dx, dy, dz = world_rays(camera, bounds)
    ox, oy, oz = camera.origin - (cone.x, cone.y, 0)
    radius = track.BODY_RADIUS_M + (oz - BODY_BASE_Z) * SLOPE
    # Solve (ox+t*dx)^2 + (oy+t*dy)^2 = (radius+t*dz*SLOPE)^2.
    a = dx*dx + dy*dy - (SLOPE*dz)**2
    b = ox*dx + oy*dy - radius*SLOPE*dz
    c = ox*ox + oy*oy - radius*radius
    with np.errstate(invalid="ignore", divide="ignore"):
        root = np.sqrt(b*b-a*c)
        near, far = (-b-root)/a, (-b+root)/a
        valid = [np.where((t > .025) & (oz+t*dz >= BODY_BASE_Z) & (oz+t*dz <= track.HEIGHT_M), t, np.inf)
                 for t in (near, far)]
        t = np.minimum(*valid)
        z = oz + t*dz
    return np.where((z > .15*track.HEIGHT_M) & (z < .85*track.HEIGHT_M), t, np.inf)


def project_cone(camera, cone, depth):
    """Project the surveyed outer envelope; rendered optical Z gates body visibility."""
    k = camera.meta
    optical = (OUTLINE + (cone.x, cone.y, 0.) - camera.origin) @ camera.rotation
    # Surveyed cones stay at least 0.6 m lateral from the trajectory. None can
    # cross the near plane while in the camera's field of view on this course.
    if np.min(optical[:, 2]) <= .025 or np.min(optical[:, 2]) >= 60.:
        return None
    u = optical[:, 0] * k["fx"] / optical[:, 2] + k["cx"]
    v = optical[:, 1] * k["fy"] / optical[:, 2] + k["cy"]
    left, right, top, bottom = float(u.min()), float(u.max()), float(v.min()), float(v.max())
    box = [max(0., left), max(0., top), min(float(k["width"]), right), min(float(k["height"]), bottom)]
    if box[0] >= box[2] or box[1] >= box[3]:
        return None
    bounds = [math.floor(box[0]), math.floor(box[1]), math.ceil(box[2]), math.ceil(box[3])]
    x1, y1, x2, y2 = bounds
    expected = nominal_body_depth(camera, cone, bounds)
    raw = depth[y1:y2, x1:x2]
    mask = np.isfinite(expected)
    near = np.abs(raw[mask] - expected[mask]) <= BODY_DEPTH_TOLERANCE_M
    body, seen = int(mask.sum()), int(near.sum())
    reason = "eligible"
    if [left, top, right, bottom] != box:
        reason = "clipped"
    elif right-left < MIN_WIDTH_PX or bottom-top < MIN_HEIGHT_PX or body < MIN_BODY_PIXELS:
        reason = "small"
    elif seen < MIN_VISIBLE_FRACTION * body:
        reason = "occluded_or_depth_inconsistent"
    center = np.array([cone.x, cone.y, track.HEIGHT_M / 2])
    return dict(id=cone.id, side=cone.side, expected_label="blue_cone", bbox_xyxy=box,
                visibility=reason, body_pixels=body, visible_body_pixels=seen,
                distance_m=float(np.linalg.norm(center-camera.origin)))


def iou(a, b):
    overlap = max(0., min(a[2], b[2])-max(a[0], b[0])) * max(0., min(a[3], b[3])-max(a[1], b[1]))
    return overlap/((a[2]-a[0])*(a[3]-a[1]) + (b[2]-b[0])*(b[3]-b[1]) - overlap)


def associate(truth, detections):
    """One-to-one class-blind greedy IoU; eligible truth has first claim."""
    used = set()
    for eligible in (True, False):
        candidates = []
        for t in truth:
            if (t["visibility"] == "eligible") != eligible or (not eligible and t["visible_body_pixels"] == 0):
                continue
            for i, d in enumerate(detections):
                overlap = iou(t["bbox_xyxy"], d["bbox_xyxy"])
                if overlap >= MIN_IOU:
                    candidates.append((-overlap, -d["score"], t["id"], i, t))
        for neg_iou, _, _, i, t in sorted(candidates):
            if i in used or "detection_index" in t:
                continue
            used.add(i)
            d = detections[i]
            t["detection_index"] = i
            outcome = ("correct" if d["label"] == t["expected_label"] else "wrong_label") if eligible else "matched_ineligible"
            t["outcome"] = outcome
            d.update(cone_id=t["id"], side=t["side"], iou=-neg_iou, outcome=outcome)
    for i, d in enumerate(detections):
        if i not in used:
            d["outcome"] = "false_positive"
    for t in truth:
        if "outcome" not in t:
            t["outcome"] = "miss" if t["visibility"] == "eligible" else "ineligible"


def surface_pixels(camera, cone, bounds, raw_depth, depth_range):
    """Back-project the exact detector ROI and count valid returns inside the cone."""
    x1, y1, x2, y2 = bounds
    z = raw_depth[y1:y2, x1:x2]
    valid = np.isfinite(z) & (np.rint(z*1000) * .001 >= depth_range[0]) & (np.rint(z*1000) * .001 <= depth_range[1])
    with np.errstate(invalid="ignore"):
        x, y, h = [o + axis*z for o, axis in zip(camera.origin, world_rays(camera, bounds))]
        radius = np.where(h <= BODY_BASE_Z, track.FLANGE_RADIUS_M, track.BODY_RADIUS_M + SLOPE*(h-BODY_BASE_Z))
        # 3 mm allows rounded lips and a subpixel angular difference. Reject
        # the floor under the flange by requiring positive elevation.
        inside = ((h > .0005) & (h < track.HEIGHT_M+.003) &
                  ((x-cone.x)**2+(y-cone.y)**2 <= (radius+.003)**2))
    return int(np.count_nonzero(valid & inside))


def distance_bin(distance):
    if distance < 1.5:
        return "under_1.5m"
    if distance < 3:
        return "1.5_to_3m"
    return "3m_and_over"


def stats(values):
    if not values:
        return None
    return {"min": min(values), "median": float(np.median(values)), "max": max(values)}


class ConeVerifier:
    def __init__(self, report, mount, fps, report_dir):
        require(type(fps) is int and fps >= 1, "invalid cone route FPS")
        self.mount, self.fps, self.report_dir = mount, fps, report_dir
        count = track.DURATION_S * fps
        self.rows = {i: dict(sequence=i) for i in range(1, count+1)}
        self.sample_sequences = {1, (count+1)//2, count}
        self.sources = {}
        self.photos = {}
        self.cones = {c.id: c for c in track.CONES}
        self.data = report["cones"] = dict(
            rgb_calibration=rgb_calibration(report.get("camera_model", "generic")),
            expected_fps=fps, expected_label="blue_cone", planned_captures=count, camera_mount=mount,
            acceptance="complete delivery, exact source and valid depth arithmetic, and at least one correct eligible blue cone on each boundary",
            truth_criteria=dict(min_bbox_width_px=MIN_WIDTH_PX, min_bbox_height_px=MIN_HEIGHT_PX,
                                full_envelope_in_frame=True, min_middle_body_pixels=MIN_BODY_PIXELS,
                                min_visible_fraction=MIN_VISIBLE_FRACTION, body_depth_tolerance_m=BODY_DEPTH_TOLERANCE_M,
                                body_height_fraction=[.15,.85], min_iou=MIN_IOU,
                                assignment="highest IoU first, class independent, one-to-one; visible ineligible matches reported separately",
                                spatial="foreground when >50% of valid central ROI pixels back-project within the cone, including 3 mm tolerance"),
            survey=[dict(id=c.id, side=c.side, xyz_m=[c.x, c.y, 0.]) for c in self.cones.values()],
            frames=list(self.rows.values()))
        self.scored = False

    def validate_capture(self, m):
        check_rgb_calibration(m, self.data["rgb_calibration"])
        seq = m["sequence"]
        require(seq in self.rows and m["route_sequence_count"] == len(self.rows), "invalid cone course length or sequence")
        xyz, yaw = track.route_pose(seq, self.fps)
        require(m["phase"] == "cone_track" and m["optical_frame"] == self.mount["optical_frame"] and
                abs(m["route_time_s"]-(seq-1)/self.fps) <= 1e-6 and
                np.allclose(m["base_xyz_m"], xyz, atol=1e-6, rtol=0) and abs(m["base_yaw_rad"]-yaw) <= 1e-6,
                "cone course capture differs from the surveyed trajectory")
        camera = CameraPose(m, self.mount)
        require(np.allclose(m["usd_optical_origin_world_m"], camera.origin, atol=1e-5, rtol=0) and
                np.allclose(m["usd_optical_axes_world"], camera.rotation.T, atol=1e-5, rtol=0),
                "composed USD camera differs from capture-time ROS mount")
        return {k:m[k] for k in ("acquisition_ns", "route_time_s", "base_xyz_m", "base_yaw_rad",
                                 "usd_optical_origin_world_m", "usd_optical_axes_world")}

    def keep_source(self, capture, frame):
        seq = frame.capture.sequence
        self.sources[seq] = (CameraPose(capture.meta, self.mount), capture.rendered_z)
        row = self.rows[seq]
        row.update(capture={k:getattr(frame.capture, k) for k in frame.capture.get_fields_and_field_types()},
                   calibration_id=frame.calibration_id, optical_frame=frame.rgb.header.frame_id,
                   header_unix_ns=frame.rgb.header.stamp.sec*10**9+frame.rgb.header.stamp.nanosec)
        if seq in self.sample_sequences:
            self.photos[seq] = capture.bgr
            row.update(source_bgr8_sha256=digest(capture.bgr), source_z_float32_le_sha256=digest(capture.rendered_z),
                       source_depth_16uc1_le_sha256=digest(capture.depth_mm), camera_k=list(frame.rgb_info.k),
                       width=frame.rgb.width, height=frame.rgb.height)

    def receive_cones(self, capture, result, received_ns):
        seq = result.capture.sequence
        k = capture.meta
        row = self.rows[seq]
        require(received_ns >= result.completed_ns, "detector completed after its ROS result arrived")
        detections = []
        row["result"] = dict(started_ns=result.started_ns, completed_ns=result.completed_ns, received_ns=received_ns,
                             source_age_ns=result.source_age_ns, max_frame_age_ns=result.max_frame_age_ns,
                             inference_ns=result.inference_ns, score_threshold=result.score_threshold,
                             depth_range_m=[result.min_depth_m, result.max_depth_m], detections=detections)
        for i, (det, spatial) in enumerate(zip(result.detections.detections, result.spatial)):
            hyp, box = det.results[0].hypothesis, det.bbox
            u, v, w, h = box.center.position.x, box.center.position.y, box.size_x, box.size_y
            bounds = [u-w/2, v-h/2, u+w/2, v+h/2]
            require(hyp.class_id in ("blue_cone", "yellow_cone") and result.score_threshold <= hyp.score <= 1.,
                    "invalid cone class or confidence")
            require(w > 0 and h > 0 and 0 <= bounds[0] < bounds[2] <= k["width"] and
                    0 <= bounds[1] < bounds[3] <= k["height"], "cone detection outside source raster")
            entry = dict(detection_index=i, label=hyp.class_id, score=hyp.score, bbox_xyxy=bounds,
                         spatial_valid=spatial.valid)
            detections.append(entry)
            if spatial.valid:
                evidence, _ = measure_depth(capture, box, result, spatial)
                z = evidence["decoded_roi_median_m"]
                xyz = [spatial.position.x, spatial.position.y, spatial.position.z]
                require(np.allclose(xyz, [(u-k["cx"])*z/k["fx"], (v-k["cy"])*z/k["fy"], z], atol=1e-6, rtol=0),
                        "detector optical XYZ differs from same-source box-center ray")
                entry.update(evidence, optical_xyz_m=xyz)
            else:
                entry.update(invalid_reason=spatial.invalid_reason, valid_pixels=spatial.valid_pixels,
                             roi_pixels=spatial.roi_pixels)

    def detector_status(self, status):
        fields = ("observed_ns", "generation", "state", "detail", "backend_ready", "received", "processed",
                  "rejected", "replaced", "stale", "superseded", "failures", "processing", "pending")
        self.data["detector_status"] = {f:getattr(status, f) for f in fields}

    def score_frames(self):
        # Defer projection and PNG compression until after the live detector window.
        for seq, (camera, depth) in self.sources.items():
            row = self.rows[seq]
            truth = [t for cone in self.cones.values() if (t := project_cone(camera, cone, depth)) is not None]
            row["projected_cones"] = truth
            if seq in self.photos:
                self.report_dir.mkdir(parents=True, exist_ok=True)
                filename = f"source-rgb-cones-seq-{seq}.png"
                save_rgb_png(self.report_dir / filename, self.photos[seq])
                row["source_rgb_image"] = filename
            if "result" not in row:
                continue
            result = row["result"]
            associate(truth, result["detections"])
            for d in result["detections"]:
                if "cone_id" not in d or not d["spatial_valid"]:
                    continue
                cone = self.cones[d["cone_id"]]
                count = surface_pixels(camera, cone, d["roi"], depth, result["depth_range_m"])
                world = camera.origin + camera.rotation @ d["optical_xyz_m"]
                d.update(world_xyz_m=world.tolist(), cone_center_error_m=float(np.linalg.norm(
                    world - [cone.x, cone.y, track.HEIGHT_M/2])), cone_surface_pixels=count,
                    cone_fraction_of_valid_roi=count/d["valid_pixels"], depth_association=(
                        "cone_majority" if 2*count > d["valid_pixels"] else "background_or_mixed"))
        self.sources.clear()
        self.photos.clear()

    def summarize(self):
        if self.scored:
            return
        self.score_frames()
        self.scored = True
        rows = list(self.rows.values())
        published = [r for r in rows if "published_ns" in r]
        delivered = [r for r in published if "result" in r]
        labels, outcomes, spatial = Counter(), Counter(), Counter()
        sides = {s:Counter() for s in ("left", "right")}
        bins = {s:Counter() for s in ("under_1.5m", "1.5_to_3m", "3m_and_over")}
        unique = {s:set() for s in sides}
        confidences = {}
        visibility = Counter()
        for r in delivered:
            for t in r["projected_cones"]:
                visibility[t["visibility"]] += 1
                if t["visibility"] == "eligible":
                    for counter in (sides[t["side"]], bins[distance_bin(t["distance_m"])]):
                        counter["eligible"] += 1
                        counter[t["outcome"]] += 1
                    if t["outcome"] == "correct":
                        unique[t["side"]].add(t["id"])
            for d in r["result"]["detections"]:
                labels[d["label"]] += 1
                confidences.setdefault(d["label"], []).append(d["score"])
                outcomes[d["outcome"]] += 1
                spatial[d.get("depth_association", "unassociated" if d["spatial_valid"] else "invalid")] += 1
        for counter in [*sides.values(), *bins.values()]:
            for k in ("eligible", "correct", "wrong_label", "miss"):
                counter.setdefault(k, 0)
            counter["correct_recall"] = counter["correct"]/counter["eligible"] if counter["eligible"] else None
        acqs = [r["acquisition_ns"] for r in published]
        arrivals = sorted(r["result"]["received_ns"] for r in delivered)
        def rate(times):
            return (len(times)-1)*1e9/(times[-1]-times[0]) if len(times) >= 2 and times[-1] > times[0] else None
        self.data.update(
            coverage=dict(planned=len(rows), published=len(published), results=len(delivered),
                          unpublished_sequences=[r["sequence"] for r in rows if "published_ns" not in r],
                          missing_result_sequences=[r["sequence"] for r in published if "result" not in r],
                          empty_sequences=[r["sequence"] for r in delivered if not r["result"]["detections"]],
                          frames_with_both_sides_correct=sum({d.get("side") for d in r["result"]["detections"]
                              if d["outcome"] == "correct"} == set(sides) for r in delivered)),
            visibility_on_delivered_frames=dict(visibility), by_side=sides, by_distance_m=bins,
            unique_correct_cones={s:sorted(ids) for s, ids in unique.items()},
            detection_outcomes={k:outcomes[k] for k in ("correct", "wrong_label", "false_positive", "matched_ineligible")},
            labels={k:dict(count=labels[k], confidence=stats(confidences.get(k))) for k in ("yellow_cone","blue_cone")},
            spatial_estimates=dict(spatial), timing=dict(capture_hz=rate(acqs), result_hz=rate(arrivals),
                capture_interval_ms=milliseconds(np.diff(acqs)), receipt_interval_ms=milliseconds(np.diff(arrivals)),
                inference_ms=milliseconds([r["result"]["inference_ns"] for r in delivered]),
                source_age_ms=milliseconds([r["result"]["source_age_ns"] for r in delivered]),
                acquisition_to_receive_ms=milliseconds([r["result"]["received_ns"]-r["acquisition_ns"] for r in delivered])))

    def finish(self):
        self.summarize()
        cov = self.data["coverage"]
        require(cov["published"] == cov["results"] == cov["planned"], "cone route missing source frames or detector results")
        require(all(v["correct"] for v in self.data["by_side"].values()),
                "no correctly classified eligible blue cone on one or both boundaries")
