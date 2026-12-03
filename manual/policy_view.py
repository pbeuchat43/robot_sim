# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Capture-calibrated camera geometry and the shared policy's live decisions."""
from collections.abc import Sequence
from dataclasses import dataclass
from functools import partial
import math

import numpy as np

from camera_setup import FRAMES, base_from_mount, check_grids, from_left, load_profile
from odometry import base_from_left_camera
from policy import GATES, HORIZON, Policy, delaunay
from cone_policy import Capture, PolicySession
from cone_policy.pan_imu import ChassisIMU
from cone_policy.policy_parameters import PARAMS
from cone_policy.pan_servo import PAN_LIMIT_RAD, PanServo, panned_transform


class CaptureRig:
    """Calibrated RGB/stereo transforms and the command-estimated shaft across exposures."""

    def __init__(self, meta, mount):
        name = meta.get("camera_model", "generic")
        baseline = meta["stereo_baseline_m"]
        if not .001 < baseline < .5:
            raise ValueError("Invalid stereo baseline")
        profile = load_profile(name) if name != "generic" else None
        if profile is None:
            if meta["optical_frame"] != FRAMES["left"] or (meta["width"], meta["height"]) != (640, 480):
                raise ValueError("Expected the generic 640 × 480 left optical frame")
            self.stereo_geometry = dict(midpoint_xyz=mount["translation_m"], pitch_rad=mount["rotation_rpy_rad"][1],
                            baseline_m=baseline)
            self.neutral_rgb = self.neutral_left = base_from_left_camera(**self.stereo_geometry)
            self.stereo = meta
        else:
            check_grids(meta, profile)
            mount_transform = base_from_mount(mount)
            self.neutral_rgb = mount_transform @ profile.rgb.mount_from_optical
            self.neutral_left = mount_transform @ profile.left.mount_from_optical
            self.stereo_geometry = dict(baseline_m=baseline, base_from_left=self.neutral_left,
                            left_from_right=from_left(profile.left.mount_from_optical,
                                                      profile.right.mount_from_optical),
                            right_intrinsics=meta["stereo_right"])
            self.stereo = meta["stereo_left"]
        self.servo = PanServo()
        self.calibration = meta.get("imu_calibration")
        self.chassis_imu = None
        self.pan_target = 0.
        self.reset_epoch = None

    def exposure(self, meta):
        stamp = meta["stereo_timestamp_ns"]
        for event in meta["pan_commands"]:
            self.pan_target = event["pan_command"]
            self.servo.submit(event["timestamp_ns"], self.pan_target)
        angle = self.servo.angle_at(stamp)
        epoch = meta.get("manual_reset_epoch", 0)
        if self.calibration and self.reset_epoch != epoch:
            self.chassis_imu = ChassisIMU(self.calibration, self.servo)
        self.reset_epoch = epoch
        samples = self.chassis_imu.samples(meta["imu_samples"]) if self.chassis_imu else ()
        oldest = stamp
        if self.chassis_imu and self.chassis_imu.accel_stamp is not None:
            oldest = min(self.chassis_imu.accel_stamp, self.chassis_imu.gyro_stamp)
        self.servo.discard_before(oldest)
        return Exposure(panned_transform(self.neutral_rgb, angle), panned_transform(self.neutral_left, angle),
                        angle, self.pan_target, samples)


@dataclass
class Exposure:
    base_from_rgb: np.ndarray
    base_from_left: np.ndarray
    pan_rad: float
    pan_target: float
    chassis_samples: Sequence[dict]


def new_session(rates, mode):
    return PolicySession(odometry_mode=mode, auto_recover=False,
                         planner_factory=partial(Policy, max_motion_rates=rates))


def policy_packet(session, item):
    """Step once with feedback from the actuators that the operator actually controlled."""
    meta = item.meta
    raw = item.raw
    optics = item.exposure
    # PolicySession remembers its own proposal by default. Operator overrides, the
    # UI heartbeat and watchdog can all choose a different target before this exposure.
    feedback = meta["issued_drive_command"]
    speed = feedback["speed_m_per_s"]
    if session.odometry_mode == "off":
        # Without a measured displacement the forward planner budgets distance
        # from unsigned speed. Manual controls can also command reverse.
        speed = min(abs(speed), PARAMS.vehicle.max_command_speed_m_per_s)
    session.previous_command.update(speed_m_per_s=speed, steering_rad=feedback["steering_rad"])
    if session.pan is not None:
        session.pan.command_angle = optics.pan_target * PAN_LIMIT_RAD
    # WallVehicle measures each host acquisition interval independently of the
    # stereo sensor clock. The desktop renderer has variable cadence; retaining
    # the startup period would reject a delayed but intact image/IMU interval.
    # The motion screen still checks actual sensor timing and the absolute ceiling.
    period = min(item.dt, PARAMS.motion.max_capture_interval_s)
    if session.motion_filter is not None:
        session.motion_filter.configure(period, meta["imu_calibration"])
    result = session.step(Capture(
        sequence=item.frame.capture.sequence, acquisition_ns=item.frame.capture.acquisition_ns,
        exposure_ns=meta["stereo_timestamp_ns"], dt_s=period,
        observations=raw["points"] if raw else (), max_age_ns=raw["max_age_ns"] if raw else None,
        motion=item.motion, imu_calibration=meta["imu_calibration"] if session.odometry_mode == "vio" else None,
        imu_samples=optics.chassis_samples if session.odometry_mode == "vio" else (),
        pan_rad=optics.pan_rad, rgb_half_fov_rad=math.atan(meta["width"] / (2 * meta["fx"]))))
    decision = result.decision
    xy = {e["cone_id"]: e["xy"] for e in decision["cone_estimates"]}
    edges = []
    if decision["triangle_count"]:
        # The pinned planner triangulates this local subset, in estimate order.
        # Its public result records the count, path and gate IDs but omits the mesh.
        local = [p for p in xy.values() if GATES.local_min_x_m < p[0] < HORIZON + GATES.local_horizon_extension_m
                 and abs(p[1]) < GATES.local_max_abs_y_m]
        unique = set()
        for a, b, c in delaunay(local):
            unique.update(tuple(sorted(pair)) for pair in ((a, b), (b, c), (c, a)))
        edges = [[local[a], local[b]] for a, b in sorted(unique)]
    return dict(edges=edges, gates=[[xy[a], xy[b]] for a, b in decision["gate_cone_ids"]],
                boundary=[xy[i] for i in decision.get("boundary_cone_ids", ())],
                points=list(xy.values()), path=decision["path"], target=decision["target"],
                path_mode=decision["path_mode"], state=decision["state"], reason=decision["reason"],
                fresh=result.output.fresh, motion_valid=result.motion["valid"], motion_reason=result.motion["reason"],
                motion_source=result.motion.get("source"), prior_command=result.motion.get("prior_command"),
                pan_mode=(result.output.pan_record or {}).get("mode"), command=result.output.command)
