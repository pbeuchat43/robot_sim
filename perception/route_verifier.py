# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Geometry and full-route evidence for a nominal robot passing a fixed octagonal sign."""

import math
import time

import numpy as np

from route_fixture import get_fixture, load_profile


DEFAULT_FIXTURE = get_fixture("route")
SIGN_CENTER = np.array(DEFAULT_FIXTURE.center)
FACE_HALF_WIDTH = DEFAULT_FIXTURE.face_half_width
PLATE_HALF_WIDTH = DEFAULT_FIXTURE.plate_half_width
PLANE_TOLERANCE = .02
CENTER_TOLERANCE = .10


def require(condition, message):
    if not condition:
        raise ValueError(message)


def rgb_calibration(model):
    rgb = load_profile(model).rgb
    return {key: getattr(rgb, key) for key in ("width", "height", "fx", "fy", "cx", "cy")}


def check_rgb_calibration(meta, expected):
    for key in ("width", "height"):
        require(type(meta[key]) is int and meta[key] == expected[key], f"RGB calibration differs at {key}")
    for key in ("fx", "fy", "cx", "cy"):
        require(math.isclose(meta[key], expected[key], rel_tol=0, abs_tol=.001), f"RGB calibration differs at {key}")


def rpy(roll, pitch, yaw):
    cr, cp, cy = map(math.cos, (roll, pitch, yaw))
    sr, sp, sy = map(math.sin, (roll, pitch, yaw))
    return np.array([[cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
                     [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
                     [-sp, cp*sr, cp*cr]])


def face_contains(y, z, fixture=DEFAULT_FIXTURE):
    dy, dz = np.abs(y - fixture.center[1]), np.abs(z - fixture.center[2])
    half = fixture.face_half_width
    return (dy <= half) & (dz <= half) & (dy + dz <= math.sqrt(2) * half)


class CameraPose:
    """Camera optical to world computed from the source frame's base pose and deployment mount."""
    def __init__(self, meta, mount, fixture=DEFAULT_FIXTURE):
        base = rpy(0, 0, meta["base_yaw_rad"])
        self.origin = np.asarray(meta["base_xyz_m"]) + base @ mount["translation_m"]
        mount_rotation = base @ rpy(*mount["rotation_rpy_rad"])
        self.origin += mount_rotation @ mount.get("optical_translation_m", [0., 0., 0.])
        self.rotation = mount_rotation @ rpy(*mount["optical_rotation_rpy_rad"])
        self.meta = meta
        self.fixture = fixture

    def visibility(self):
        # Clip the 3-D outer silhouette to the rectified optical frustum. This also
        # handles intersections where no original vertex lies inside the raster.
        a = self.fixture.plate_half_width
        b = a * (math.sqrt(2) - 1)
        corners = np.array([(0, y, z) for y, z in ((a,b), (b,a), (-b,a), (-a,b),
                                                    (-a,-b), (-b,-a), (b,-a), (a,-b))])
        polygon = (corners + self.fixture.center - self.origin) @ self.rotation
        k = self.meta
        planes = (([0,0,1], -.025), ([0,0,-1], 60), ([k["fx"],0,k["cx"]], 0), ([-k["fx"],0,k["width"]-k["cx"]], 0),
                  ([0,k["fy"],k["cy"]], 0), ([0,-k["fy"],k["height"]-k["cy"]], 0))
        full = True
        for normal, offset in planes:
            distances = polygon @ normal + offset
            if np.all(distances >= 0):
                continue
            if np.all(distances < 0):
                return "out"
            full = False
            clipped = []
            for i, vertex in enumerate(polygon):
                previous, current = distances[i-1], distances[i]
                if (previous >= 0) != (current >= 0):
                    clipped.append(polygon[i-1] + previous / (previous-current) * (vertex-polygon[i-1]))
                if current >= 0:
                    clipped.append(vertex)
            polygon = np.array(clipped)
        return "full" if full else "partial"

    def point_metrics(self, optical):
        world = self.origin + self.rotation @ optical
        error = world - self.fixture.center
        return dict(world_xyz_m=world.tolist(), error_xyz_m=error.tolist(),
                    normal_error_m=abs(float(error[0])), center_error_m=float(np.linalg.norm(error)),
                    inside_face=bool(face_contains(world[1], world[2], self.fixture)))

    def check_point(self, optical, visibility):
        metrics = self.point_metrics(optical)
        require(metrics["normal_error_m"] <= PLANE_TOLERANCE, "reported point misses the fixed sign plane")
        require(metrics["inside_face"], "reported point lies outside the fixed sign face")
        require(visibility != "out", "stop sign detected beyond the camera frustum")
        require(visibility != "full" or metrics["center_error_m"] <= CENTER_TOLERANCE,
                "fully visible detection misses the fixed sign center")
        return metrics

    def surface_pixels(self, bounds, rendered):
        x1, y1, x2, y2 = bounds
        ys, xs = np.ogrid[y1:y2, x1:x2]
        u = (xs - self.meta["cx"]) / self.meta["fx"]
        v = (ys - self.meta["cy"]) / self.meta["fy"]
        with np.errstate(invalid="ignore"):
            world = [o + rendered * (axis[0]*u + axis[1]*v + axis[2])
                     for o, axis in zip(self.origin, self.rotation)]
        return int(np.count_nonzero(np.isfinite(rendered) & (np.abs(world[0] - self.fixture.center[0]) <= PLANE_TOLERANCE)
                                    & face_contains(world[1], world[2], self.fixture)))


def longest_run(sequences):
    longest = length = 0
    previous = None
    for sequence in sequences:
        length = length + 1 if previous == sequence-1 else 1
        previous, longest = sequence, max(length, longest)
    return longest


def milliseconds(samples_ns):
    if len(samples_ns) == 0:
        return None
    values = np.asarray(samples_ns, dtype=np.float64) / 1e6
    return dict(min=float(values.min()), median=float(np.median(values)),
                p95=float(np.percentile(values, 95)), max=float(values.max()))


def coverage(rows, fps):
    def sequences(predicate):
        return [r["sequence"] for r in rows if predicate(r)]
    unpublished = sequences(lambda r: "acquisition_ns" not in r)
    missing = sequences(lambda r: "acquisition_ns" in r and "result" not in r)
    gaps = sequences(lambda r: "acquisition_ns" in r and not r.get("verified_detections"))
    visible_gaps = sequences(lambda r: r.get("visibility") in ("full", "partial") and not r.get("verified_detections"))
    times = [r["acquisition_ns"] for r in rows if "result" in r]
    published = sequences(lambda r: "acquisition_ns" in r)
    delivered = sequences(lambda r: "result" in r)
    empty = sequences(lambda r: r.get("result", {}).get("detections") == 0)
    out = sequences(lambda r: r.get("visibility") == "out")
    results = [r["result"] for r in rows if "result" in r]
    arrivals = [t + result["received_age_ns"] for t, result in zip(times, results)]
    arrivals.sort()
    result_span = (arrivals[-1] - arrivals[0]) / 1e9 if arrivals else None
    acquisitions = [r["acquisition_ns"] for r in rows if "acquisition_ns" in r]
    span = (acquisitions[-1]-acquisitions[0])/1e9 if acquisitions else None
    publications = [r["published_ns"] for r in rows if "published_ns" in r]
    publish_span = (publications[-1]-publications[0])/1e9 if publications else None
    return dict(planned=len(rows), published=len(published), results=len(delivered), empty_results=len(empty),
                expected_out_of_view=len(out), missing_results=len(missing), verified_sign_results=len(published)-len(gaps),
                unpublished_sequences=unpublished, capture_span_s=span,
                achieved_capture_hz=(len(acquisitions)-1)/span if span else None,
                capture_interval_ms=milliseconds(np.diff(acquisitions)),
                publish_span_s=publish_span, achieved_publish_hz=(len(publications)-1)/publish_span if publish_span else None,
                publish_interval_ms=milliseconds(np.diff(publications)),
                observed_result_span_s=result_span,
                observed_result_hz=(len(arrivals)-1)/result_span if result_span else None,
                observed_result_interval_ms=milliseconds(np.diff(arrivals)),
                results_per_published_frame=len(delivered)/len(published) if published else None,
                capture_to_adapter_ms=milliseconds([r["adapter_received_ns"]-r["acquisition_ns"]
                                                    for r in rows if "adapter_received_ns" in r]),
                capture_to_publish_ms=milliseconds([r["published_ns"]-r["acquisition_ns"]
                                                    for r in rows if "published_ns" in r]),
                source_age_ms=milliseconds([r["source_age_ns"] for r in results]),
                capture_to_result_receipt_ms=milliseconds([r["received_age_ns"] for r in results]),
                result_completion_to_receipt_ms=milliseconds([r["received_age_ns"]-r["source_age_ns"] for r in results]),
                inference_ms=milliseconds([r["inference_ns"] for r in results]),
                published_sequences=published, result_sequences=delivered, empty_sequences=empty,
                expected_out_of_view_sequences=out,
                partially_visible_sequences=sequences(lambda r: r.get("visibility") == "partial"),
                fully_visible_sequences=sequences(lambda r: r.get("visibility") == "full"),
                matched_sequences=sequences(lambda r: r.get("verified_detections")),
                invalid_stop_sign_sequences=sequences(lambda r: r.get("invalid_stop_signs")),
                visible_empty_sequences=sequences(lambda r: r.get("visibility") in ("full", "partial") and r["sequence"] in empty),
                missing_result_sequences=missing, longest_missing_result_frames=longest_run(missing),
                longest_missing_result_route_seconds=longest_run(missing)/fps,
                max_observed_interval_between_result_acquisitions_s=max((b-a for a,b in zip(times,times[1:])), default=0)/1e9,
                unmatched_sequences=gaps, longest_unmatched_frames=longest_run(gaps),
                visible_without_verified_sign_sequences=visible_gaps, longest_visible_unmatched_frames=longest_run(visible_gaps))


class RouteVerifier:
    def __init__(self, report, mount, plan, scenario="route"):
        self.mount, self.plan = mount, plan
        self.fixture = get_fixture(scenario)
        self.require_complete_results = scenario == "campus" and plan.FPS == 30
        self.report = report
        self.rows = {}
        for phase, count in plan.PHASE_COUNTS.items():
            for _ in range(count):
                seq = len(self.rows) + 1
                self.rows[seq] = dict(sequence=seq, phase=phase)
        self.samples = set()
        self.data = dict(rgb_calibration=rgb_calibration(report.get("camera_model", "generic")),
                         sign_world_xyz_m=list(self.fixture.center), face_half_width_m=self.fixture.face_half_width,
                         plate_half_width_m=self.fixture.plate_half_width,
                         require_one_result_per_capture=self.require_complete_results,
                         plane_tolerance_m=PLANE_TOLERANCE, full_face_center_tolerance_m=CENTER_TOLERANCE,
                         partial_face_center_policy="record error; require point on and inside visible sign face",
                         expected_fps=plan.FPS, planned_phase_counts=plan.PHASE_COUNTS, camera_mount=mount,
                         frames=list(self.rows.values()), geometry_failures=[])
        report["route"] = self.data

    def validate_capture(self, meta):
        check_rgb_calibration(meta, self.data["rgb_calibration"])
        seq = meta["sequence"]
        row = self.rows.get(seq)
        require(row is not None and meta["route_sequence_count"] == len(self.rows), "unexpected route length or sequence")
        phase, xyz, yaw = self.plan.route_pose(seq)
        require(meta["phase"] == row["phase"] == phase and meta["optical_frame"] == self.mount["optical_frame"],
                "route phase or optical frame differs from plan")
        xyz_input = np.asarray(meta["base_xyz_m"])
        require(xyz_input.shape == (3,) and np.allclose(xyz_input, xyz, atol=1e-6, rtol=0) and
                abs(yaw - meta["base_yaw_rad"]) <= 1e-6 and
                abs(meta["route_time_s"] - (seq-1)/self.plan.FPS) <= 1e-6, "base pose or route time differs from plan")
        camera = CameraPose(meta, self.mount, self.fixture)
        require(np.allclose(meta["usd_optical_origin_world_m"], camera.origin, atol=1e-5, rtol=0) and
                np.allclose(meta["usd_optical_axes_world"], camera.rotation.T, atol=1e-5, rtol=0),
                "composed USD optical pose differs from capture-time ROS camera mount")
        return dict(acquisition_ns=meta["acquisition_ns"], route_time_s=meta["route_time_s"], base_xyz_m=xyz_input.tolist(),
                   base_yaw_rad=meta["base_yaw_rad"], visibility=camera.visibility(),
                   usd_optical_origin_world_m=meta["usd_optical_origin_world_m"],
                   usd_optical_axes_world=meta["usd_optical_axes_world"], verified_detections=0)

    def receive(self, result, received_ns=None):
        row = self.rows[result.capture.sequence]
        row["result"] = dict(detections=len(result.spatial), source_age_ns=result.source_age_ns,
                             inference_ns=result.inference_ns,
                             received_age_ns=(received_ns if received_ns is not None else time.monotonic_ns())-result.capture.acquisition_ns)

    def detector_status(self, status):
        fields = ("observed_ns", "generation", "state", "detail", "backend_ready", "received", "processed",
                  "rejected", "replaced", "stale", "superseded", "failures", "processing", "pending",
                  "last_received_ns", "last_input_acquisition_ns", "last_processed_acquisition_ns")
        self.data["detector_status"] = {field: getattr(status, field) for field in fields}

    def measure(self, capture, box, spatial, evidence, rendered):
        m = capture.meta
        row = self.rows[m["sequence"]]
        camera = CameraPose(m, self.mount, self.fixture)
        optical = [spatial.position.x, spatial.position.y, spatial.position.z]
        u, v = box.center.position.x, box.center.position.y
        decoded = evidence["decoded_roi_median_m"]
        ray_point = [(u-m["cx"])*decoded/m["fx"], (v-m["cy"])*decoded/m["fy"], decoded]
        evidence.update(camera.point_metrics(optical), phase=row["phase"], visibility=row["visibility"],
                        base_xyz_m=m["base_xyz_m"], base_yaw_rad=m["base_yaw_rad"], world_frame="world",
                        horizontal_offset_px=u-m["cx"], surface_pixels=camera.surface_pixels(evidence["roi"], rendered))
        camera.check_point(optical, row["visibility"])
        require(np.allclose(optical, ray_point, rtol=0, atol=1e-6), "optical XYZ differs from the source box-center ray")
        require(evidence["surface_pixels"] * 2 > evidence["roi_pixels"], "fixed sign is not the central ROI majority")
        evidence["geometry_status"] = "verified"
        self.report.setdefault("matches", []).append(evidence)
        row["verified_detections"] += 1
        off_axis = abs(u-m["cx"]) >= .05 * m["width"] and abs(m["base_yaw_rad"]) >= .03
        row["off_axis_verified"] = row.get("off_axis_verified", False) or off_axis
        if row["visibility"] == "full" and (row["phase"] == "approach" or (row["phase"] == "turn" and off_axis)):
            return row["phase"]
        return None

    def record_invalid(self, sequence, evidence, detail):
        row = self.rows[sequence]
        row["invalid_stop_signs"] = row.get("invalid_stop_signs", 0) + 1
        evidence.update(geometry_status="invalid", geometry_error=detail, phase=row["phase"], visibility=row["visibility"])
        self.data["geometry_failures"].append(evidence)

    def summarize(self):
        matches = self.report.get("matches", [])
        self.data["peak_normal_error_m"] = max((e["normal_error_m"] for e in matches), default=None)
        self.data["peak_center_error_m"] = {
            vis: max((e["center_error_m"] for e in matches if e["visibility"] == vis), default=None)
            for vis in ("full", "partial")
        }
        for row in self.rows.values():
            if "acquisition_ns" not in row:
                outcome = "unpublished"
            elif "result" not in row:
                outcome = "published_no_result_observed"
            elif row.get("invalid_stop_signs"):
                outcome = "verified_and_invalid_stop_signs" if row.get("verified_detections") else "invalid_stop_sign"
            elif row.get("verified_detections"):
                outcome = "verified_stop_sign"
            else:
                outcome = "other_classes_only" if row["result"]["detections"] else "empty_result"
            row["outcome"] = outcome
        phases = self.plan.PHASE_COUNTS
        self.data["coverage"] = {"all": coverage(list(self.rows.values()), self.plan.FPS)}
        status = self.data.get("detector_status")
        publications = [row["published_ns"] for row in self.rows.values() if "published_ns" in row]
        if status and publications:
            status["sample_after_last_publish_ms"] = (status["observed_ns"] - publications[-1]) / 1e6
            total = self.data["coverage"]["all"]
            if status["sample_after_last_publish_ms"] >= 500 and not status["processing"] and status["pending"] == 0:
                status["published_minus_detector_received"] = total["published"] - status["received"]
                status["detector_processed_minus_observed_results"] = status["processed"] - total["results"]
        for phase in phases:
            rows = [r for r in self.rows.values() if r["phase"] == phase]
            self.data["coverage"][phase] = coverage(rows, self.plan.FPS)

    def finish(self):
        self.summarize()
        rows = list(self.rows.values())
        require(all("acquisition_ns" in r for r in rows), "incomplete route capture stream")
        if self.require_complete_results:
            require(all("result" in r for r in rows), "30 Hz campus route requires a detector result for every capture")
        require(not self.data["geometry_failures"], "one or more stop-sign results failed geometry verification")
        end = rows[-1]
        require(end["base_xyz_m"][0] > self.fixture.center[0] and abs(end["base_xyz_m"][1]) > .8 and
                abs(end["base_yaw_rad"]-rows[0]["base_yaw_rad"]) > .15, "missing turn or pass beyond the sign")
        for phase in ("approach", "turn"):
            matches = [r for r in rows if r["phase"] == phase and r["visibility"] == "full" and r["verified_detections"]]
            require(len(matches) >= 2, f"fewer than two fully visible verified captures in {phase}")
        require("turn" in self.samples, "missing a verified fully visible off-axis turn detection")
        require(any(r["phase"] == "pass" and r["base_xyz_m"][0] > self.fixture.center[0] and r["visibility"] == "out"
                    and r.get("result", {}).get("detections") == 0 for r in rows), "missing empty result past the sign")
