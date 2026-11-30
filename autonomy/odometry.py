# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Metric stereo visual odometry for the rectified campus Slash camera pair."""
from math import atan2, cos, isfinite, radians, sin
from time import monotonic_ns, perf_counter_ns

import numpy as np
from policy_parameters import PARAMS

ODOMETRY = PARAMS.odometry


def base_from_left_camera(midpoint_xyz, pitch_rad, baseline_m):
    """Left optical (+right, +down, +forward) to vehicle (+forward, +left, +up)."""
    c, s = cos(pitch_rad), sin(pitch_rad)
    transform = np.eye(4)
    transform[:3, :3] = [[0, -s, c], [-1, 0, 0], [0, -c, -s]]
    transform[:3, 3] = np.asarray(midpoint_xyz) + [0, baseline_m / 2, 0]
    return transform


def pose_matrix(pose):
    """Convert cuVSLAM's optical pose in xyzw quaternion convention to SE(3)."""
    q = np.asarray(pose.rotation, dtype=float)
    norm = np.linalg.norm(q)
    xyz = np.asarray(pose.translation, dtype=float)
    if q.shape != (4,) or xyz.shape != (3,) or not np.isfinite(xyz).all() or not isfinite(norm) or norm < 1e-8:
        raise ValueError("Non-finite or degenerate cuVSLAM pose")
    x, y, z, w = q / norm
    transform = np.eye(4)
    transform[:3, :3] = [
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ]
    transform[:3, 3] = xyz
    return transform


def imu_extrinsic_quaternion(transform):
    """Convert a calibrated IMU-to-left-optical rigid transform to cuVSLAM xyzw."""
    if (transform.shape != (4,4) or not np.isfinite(transform).all() or
        not np.allclose(transform[3], [0,0,0,1], atol=1e-8, rtol=0)):
        raise ValueError("Invalid homogeneous IMU extrinsic")
    r = transform[:3,:3]
    if not np.allclose(r.T@r,np.eye(3),atol=1e-7,rtol=0) or abs(np.linalg.det(r)-1.)>1e-7:
        raise ValueError("Invalid IMU rotation")
    # Symmetric quaternion eigensystem also covers half-turns (zero trace + 1).
    skew = [r[2,1]-r[1,2],r[0,2]-r[2,0],r[1,0]-r[0,1]]
    k = np.empty((4,4))
    k[:3,:3] = r+r.T-np.eye(3)*r.trace()
    k[3,:3] = k[:3,3] = skew
    k[3,3] = r.trace()
    return np.linalg.eigh(k)[1][:,-1].tolist()


def imu_measurements(api, batch, stamp, previous_image, previous_imu, rate_hz):
    """Preflight a batch before mutating the native tracker; sensor times are not host wall time."""
    if not isinstance(batch,(list,tuple)) or not batch:
        raise ValueError("Native VIO requires a nonempty IMU batch")
    period_ns = 1e9/rate_hz
    previous = previous_imu
    measurements = []
    for item in batch:
        ts = item["timestamp_ns"]
        gyro = np.asarray(item["angular_velocity_rad_s"],dtype=float)
        force = np.asarray(item["specific_force_m_s2"],dtype=float)
        if (type(ts) is not int or ts<=0 or ts>stamp or
            (previous_image is not None and ts<=previous_image) or
            (previous is not None and not 0<ts-previous<=period_ns+2) or
            gyro.shape!=(3,) or force.shape!=(3,) or not np.isfinite(gyro).all() or not np.isfinite(force).all()):
            raise ValueError("Invalid or discontinuous sensor-clock IMU measurement")
        measurements.append(api.ImuMeasurement(timestamp_ns=ts,angular_velocities=gyro.tolist(),
                                               linear_accelerations=force.tolist()))
        previous = ts
    if stamp-previous > period_ns+2:
        raise ValueError("IMU batch does not reach the stereo exposure")
    return measurements


class StereoVO:
    """Report the new base in the preceding base using stereo, optionally fused with a calibrated IMU.

    cuVSLAM's rig origin is the left optical camera. The world frame it chooses
    on initialization cancels when taking relative poses. Each exposure's
    extrinsic accounts for the camera pitch, pan and rotating lever arm.
    """

    def __init__(self, fx=580., fy=580., cx=320., cy=240., baseline_m=.065,
                 midpoint_xyz=(-.080, 0., .340), pitch_rad=radians(20), inertial=False, imu_calibration=None,
                 base_from_left=None, left_from_right=None, right_intrinsics=None, accepts_delta=None):
        import cuvslam

        if not all(map(isfinite, (fx, fy, cx, cy, baseline_m, pitch_rad, *midpoint_xyz))) or min(fx, fy, baseline_m) <= 0:
            raise ValueError("Invalid stereo calibration")
        self.vslam = cuvslam
        self.version = cuvslam.get_version()[0]
        self.focal, self.principal = [fx, fy], [cx, cy]
        self.baseline = baseline_m
        if base_from_left is None:
            base_from_left = base_from_left_camera(midpoint_xyz, pitch_rad, baseline_m)
        base_from_left = np.asarray(base_from_left, dtype=float)
        imu_extrinsic_quaternion(base_from_left)
        self.left_from_base = np.linalg.inv(base_from_left)
        self.right_pose = ([0,0,0,1], [baseline_m,0,0])
        if left_from_right is not None:
            stereo_transform = np.asarray(left_from_right,dtype=float)
            # The rectified native API requires exactly equal eye rotations.
            # Validate the composed calibration before removing matrix roundoff.
            canonical = np.eye(4)
            canonical[0,3] = baseline_m
            if stereo_transform.shape != (4,4) or not np.allclose(stereo_transform,canonical,rtol=0.,atol=1e-9):
                raise ValueError("Selected cuVSLAM eye transforms are not a parallel positive horizontal stereo pair")
        self.right_focal, self.right_principal = self.focal, self.principal
        if right_intrinsics:
            self.right_focal = [right_intrinsics[k] for k in ("fx","fy")]
            self.right_principal = [right_intrinsics[k] for k in ("cx","cy")]
        self.inertial = inertial
        self.imu_model = None
        self.last_imu_timestamp = None
        self.registered_total = 0
        if inertial:
            if not isinstance(imu_calibration,dict):
                raise ValueError("Native VIO requires IMU calibration")
            transform = np.asarray(imu_calibration["left_from_imu"],dtype=float)
            orientation = imu_extrinsic_quaternion(transform)
            noise = {key:float(imu_calibration[key]) for key in ("rate_hz","gyro_noise_density","gyro_random_walk",
                                                                 "accel_noise_density","accel_random_walk")}
            if not all(isfinite(v) and v>0 for v in noise.values()):
                raise ValueError("Invalid IMU rate or noise calibration")
            self.imu_rate_hz = noise["rate_hz"]
            self.imu_model = cuvslam.ImuCalibration(
                rig_from_imu=cuvslam.Pose(orientation,transform[:3,3].tolist()),frequency=self.imu_rate_hz,
                gyroscope_noise_density=noise["gyro_noise_density"],gyroscope_random_walk=noise["gyro_random_walk"],
                accelerometer_noise_density=noise["accel_noise_density"],accelerometer_random_walk=noise["accel_random_walk"])
        self.tracker = None
        self.shape = None
        self.previous_base = None
        self.last_timestamp = None
        self.accepts_delta = accepts_delta

    def _start(self, height, width):
        # Exclude the lower image band containing the vehicle in the neutral
        # view. The same conservative crop is used throughout camera panning.
        bottom = round(height * ODOMETRY.bottom_crop_px_at_480 / 480)
        cameras = [self.vslam.Camera(
            size=[width, height], focal=focal, principal=principal,
            rig_from_camera=self.vslam.Pose(*pose),
            border_bottom=bottom,
        ) for focal,principal,pose in [(self.focal,self.principal,([0,0,0,1],[0,0,0])),
                                       (self.right_focal,self.right_principal,self.right_pose)]]
        settings = dict(
            rectified_stereo_camera=True, async_sba=False, use_motion_model=False,
            enable_observations_export=True, enable_landmarks_export=False,
        )
        if self.inertial:
            # In the pinned 17.0.1 release legacy Inertial explicitly disables
            # fusion except gravity. Multisensor enables the full IMU pipeline.
            settings.update(odometry_mode=self.vslam.Tracker.OdometryMode.Multisensor,use_motion_model=True,
                            multisensor_settings=self.vslam.Tracker.OdometryMultisensorSettings(depth_camera_ids=[]))
        rig = self.vslam.Rig(cameras,[self.imu_model]) if self.inertial else self.vslam.Rig(cameras)
        self.tracker = self.vslam.Tracker(rig,self.vslam.Tracker.OdometryConfig(**settings))
        self.previous_base = None
        self.shape = (height, width)

    def update(self, left_gray, right_gray, timestamp_ns=None, imu_samples=None, *, base_from_left=None):
        """Track a synchronized image pair, returning a JSON-safe base SE(2) delta."""
        start = perf_counter_ns()
        if self.inertial and (type(timestamp_ns) is not int or timestamp_ns<=0):
            raise ValueError("Native VIO requires a positive camera exposure time in its IMU clock")
        if not self.inertial and imu_samples is not None:
            raise ValueError("IMU measurements require native VIO mode")
        stamp = monotonic_ns() if timestamp_ns is None else int(timestamp_ns)
        if self.last_timestamp is not None and stamp <= self.last_timestamp:
            raise ValueError("Non-increasing stereo timestamp")
        if (left_gray.ndim != 2 or left_gray.shape != right_gray.shape
                or left_gray.dtype != np.uint8 or right_gray.dtype != np.uint8):
            raise ValueError("Expected matching rectified uint8 grayscale images")
        if self.shape and left_gray.shape != self.shape:
            raise ValueError("Stereo image dimensions changed during tracking")
        interval_ns = stamp - self.last_timestamp if self.last_timestamp is not None else None
        gap = interval_ns is not None and interval_ns > ODOMETRY.tracker_reset_gap_ns
        measurements = []
        if self.inertial:
            measurements = imu_measurements(self.vslam,imu_samples,stamp,self.last_timestamp,
                                            None if gap else self.last_imu_timestamp,self.imu_rate_hz)
        restarting = self.shape is not None and (self.tracker is None or gap)
        if self.tracker is None or gap:
            self._start(*left_gray.shape)
        for sample in measurements:
            self.tracker.register_imu_measurement(0,sample)
            self.last_imu_timestamp = sample.timestamp_ns
            self.registered_total += 1
        self.last_timestamp = stamp
        estimate, _ = self.tracker.track(stamp, [np.ascontiguousarray(left_gray),
                                                 np.ascontiguousarray(right_gray)])
        # The right-camera observations are exported on stereo keyframes.
        left_count = len(self.tracker.get_last_observations(0))
        right_count = len(self.tracker.get_last_observations(1))
        valid, reason, delta = False, "tracking_lost", [0., 0., 0.]
        reset_reason = None
        rejected_delta = None
        measured = estimate.world_from_rig
        world_from_rig = None
        if measured is not None:
            try:
                world_from_rig = pose_matrix(measured.pose)
            except ValueError:
                # A poisoned tracker can report bad poses even while waiting
                # for a keyframe. Drop it independently of the features gate.
                reset_reason = "invalid_native_pose"
        if world_from_rig is None or left_count < ODOMETRY.min_left_observations:
            self.previous_base = None
        elif estimate.timestamp_ns != stamp:
            raise ValueError("cuVSLAM returned a pose for a different capture")
        elif self.previous_base is None and right_count < ODOMETRY.min_right_observations:
            reason = "awaiting_stereo_keyframe"
        else:
            left_from_base = self.left_from_base if base_from_left is None else np.linalg.inv(base_from_left)
            current_base = world_from_rig @ left_from_base
            if self.previous_base is None:
                reason = "initializing_after_gap" if gap else "initializing"
            else:
                relative = np.linalg.solve(self.previous_base, current_base)
                delta = [float(relative[0, 3]), float(relative[1, 3]),
                         atan2(relative[1, 0], relative[0, 0])]
                if not all(map(isfinite, delta)):
                    reset_reason = "invalid_native_pose"
                elif self.accepts_delta is not None and not self.accepts_delta(delta, interval_ns / 1e9):
                    reset_reason = "implausible_native_delta"
                    rejected_delta = delta
                else:
                    valid, reason = True, "tracked"
            self.previous_base = current_base
        row = dict(valid=valid, reason=reason, delta=delta, backend="nvidia_cuvslam_stereo",
                   version=self.version, timestamp_ns=stamp, observations_left=left_count,
                   observations_right=right_count)
        if restarting:
            row["native_tracker_restarted"] = True
        if self.inertial:
            gravity = None if reset_reason else self.tracker.get_last_gravity()
            if gravity is not None:
                gravity = np.asarray(gravity,dtype=float)
                if gravity.shape != (3,) or not np.isfinite(gravity).all():
                    reset_reason, gravity = "invalid_native_gravity", None
                else:
                    gravity = gravity.tolist()
            row.update(backend="nvidia_cuvslam_stereo_inertial",native_mode="Multisensor",
                       image_timestamp_ns=stamp,gravity_rig_m_s2=gravity,
                       native_warming_up=bool(self.tracker.odom.get_state().warming_up),
                       imu=dict(registered_count=len(measurements),registered_total=self.registered_total,
                                first_timestamp_ns=measurements[0].timestamp_ns,
                                last_timestamp_ns=self.last_imu_timestamp))
        if reset_reason:
            # Preserve input clock/IMU continuity, but never compute a delta
            # between independent native world frames after reconstruction.
            self.tracker = self.previous_base = None
            row.update(valid=False, reason=reset_reason, delta=[0.,0.,0.])
            if rejected_delta is not None:
                row["rejected_delta"] = rejected_delta
        row["elapsed_ms"] = (perf_counter_ns()-start)/1e6
        return row
