# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Regenerate renderer-ready geometry from the checked-in unit records."""
import json
import math

import cv2
import numpy as np

from camera_profiles import ROOT

# Columns are the mount FLU vectors of the optical right/down/forward axes.
FLU_FROM_OPTICAL = np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])


def transform(rotation=None, translation=None):
    result = np.eye(4)
    if rotation is not None:
        result[:3, :3] = rotation
    if translation is not None:
        result[:3, 3] = translation
    return result


def rigid(rows):
    """Remove the published float32 rotation's rounding error before composition."""
    result = np.asarray(rows, dtype=float).copy()
    if result.shape != (4, 4) or not np.isfinite(result).all() or not np.allclose(result[3], [0, 0, 0, 1]):
        raise ValueError("Expected a finite homogeneous 4x4 factory transform")
    u, _, vt = np.linalg.svd(result[:3, :3])
    rotation = u @ vt
    if np.linalg.det(rotation) < 0 or not np.allclose(rotation, result[:3, :3], atol=2e-5):
        raise ValueError("Expected a rigid right-handed factory transform")
    result[:3, :3] = rotation
    return result


def eye(intrinsics, pose):
    projection = {k: intrinsics[k] for k in ("width", "height", "fx", "fy", "cx", "cy")}
    return {**projection, "mount_from_optical": pose.tolist()}


def imu_settings(accel_hz, gyro_hz):
    return dict(accel_rate_hz=accel_hz, gyro_rate_hz=gyro_hz, rate_hz=gyro_hz,
                gyro_noise_density=None, accel_noise_density=None,
                gyro_random_walk=None, accel_random_walk=None)


def generic():
    pin = dict(width=640, height=480, fx=580., fy=580., cx=320., cy=240.)
    nominal = json.loads((ROOT.parents[1] / "autonomy/imu_profile.json").read_text())
    imu = imu_settings(nominal["rate_hz"], nominal["rate_hz"])
    imu.update({key: nominal[key] for key in imu if key in nominal})
    return dict(rgb=eye(pin, transform(FLU_FROM_OPTICAL)),
                left=eye(pin, transform(FLU_FROM_OPTICAL, [0, .0325, 0])),
                right=eye(pin, transform(FLU_FROM_OPTICAL, [0, -.0325, 0])),
                mount_from_imu=np.eye(4).tolist(), baseline_m=.065, imu=imu,
                metadata=dict(description="Nominal rectified camera at stereo midpoint.", serial=None,
                              housing=None, rgb_grid="ideal rectified pinhole", depth_grid="RGB grid"))


def mid_mount_from_left(left_from_right):
    """Preserve the left-eye axes and move the origin to the physical midpoint."""
    offset = -FLU_FROM_OPTICAL @ left_from_right[:3, 3] / 2
    return transform(FLU_FROM_OPTICAL, offset)


def realsense_transform(record):
    rotation = np.asarray(record["rotation"]).reshape(3, 3, order="F")
    return rigid(transform(rotation, record["translation"]))


def oak_projections(intrinsics, right_from_left):
    eyes = [intrinsics[key] for key in ("ir_left", "ir_right")]
    left_k, right_k = (np.array(v["K_px"]) for v in eyes)
    left_d, right_d = (np.array(v["coeffs"]) for v in eyes)
    size = (eyes[0]["width"], eyes[0]["height"])
    left_rect, right_rect, left_p, right_p, *_ = cv2.stereoRectify(
        left_k, left_d, right_k, right_d, size, right_from_left[:3, :3], right_from_left[:3, 3],
        flags=cv2.CALIB_ZERO_DISPARITY, alpha=0,
    )
    pins = [dict(width=size[0], height=size[1], fx=p[0, 0], fy=p[1, 1], cx=p[0, 2], cy=p[1, 2])
            for p in (left_p, right_p)]
    return left_rect, right_rect, pins


def packet_camera(name):
    source = f"{name}/tested-profile.json"
    record = json.loads((ROOT / source).read_text())["recorded_fields"]
    intrinsics = record["intrinsics"]
    extrinsics = record["extrinsics"]
    if name == "d455":
        left_from_right = realsense_transform(extrinsics["ir_right -> ir_left"])
        left_from_rgb = realsense_transform(extrinsics["color -> ir_left"])
        left_from_imu = realsense_transform(extrinsics["gyro -> ir_left"])
        if not np.allclose(realsense_transform(extrinsics["accel -> ir_left"]), left_from_imu):
            raise ValueError("A distinct accelerometer frame needs its own mount")
        left_rect, right_rect = np.eye(3), np.eye(3)
        left_pin, right_pin = intrinsics["ir_left"], intrinsics["ir_right"]
        imu = imu_settings(record["profiles"]["accel"]["fps"], record["profiles"]["gyro"]["fps"])
        notes = dict(serial=record["device"]["serial_number"], housing="d455",
                     rgb_grid="Ideal undistorted color pinhole at the saved RGB K and pose. The source RGB uses inverse Brown-Conrady.",
                     depth_grid="Physical native Z16 depth shares left IR. Rendered RGB-aligned optical Z is registered to the color grid.")
    else:
        # Use the same measured forward transform for reprojection and the physical eye centres.
        right_from_left = rigid(extrinsics["ir_left -> ir_right"])
        left_from_right = np.linalg.inv(right_from_left)
        left_from_rgb = rigid(extrinsics["color -> ir_left"])
        left_from_imu = rigid(extrinsics["imu -> ir_left"])
        left_rect, right_rect, (left_pin, right_pin) = oak_projections(intrinsics, right_from_left)
        rate = record["settings"]["requested_imu_hz"]
        imu = imu_settings(rate, rate)
        notes = dict(serial=record["device"]["mxid"], housing="oak-d-pro",
                     rgb_grid="Native undistorted CAM_A color grid. Rectified CAM_B/C use the saved raw intrinsics and distortion with OpenCV stereoRectify, zero disparity, alpha=0.",
                     depth_grid="DepthAI aligned depth and RGB share the CAM_A grid.")

    mount_from_left = mid_mount_from_left(left_from_right)
    notes.update(source=source, rgb_sensor_distortion=intrinsics["color"]["model"],
                 rgb_sensor_distortion_coefficients=intrinsics["color"]["coeffs"],
                 origin="Physical stereo-center midpoint; nominal forward axis follows raw left optical +Z.",
                 imu_noise_source="Unit records do not provide calibrated noise density and random walk.")
    return dict(rgb=eye(intrinsics["color"], mount_from_left @ left_from_rgb),
                left=eye(left_pin, mount_from_left @ transform(left_rect.T)),
                right=eye(right_pin, mount_from_left @ left_from_right @ transform(right_rect.T)),
                baseline_m=float(np.linalg.norm(left_from_right[:3, 3])),
                mount_from_imu=(mount_from_left @ left_from_imu).tolist(), imu=imu, metadata=notes)


def zed():
    source = "zed-2i/native-stationary-40s/geometry.json"
    record = json.loads((ROOT / source).read_text())
    rectified = record["rectified"]
    left_from_right = rigid(rectified["stereo_transform"])
    mount_from_left = mid_mount_from_left(left_from_right)
    imu = imu_settings(record["accelerometer"]["sampling_rate"], record["gyroscope"]["sampling_rate"])
    for sensor, prefix, scale in (("accelerometer", "accel", 1.), ("gyroscope", "gyro", math.pi / 180.)):
        for key in ("noise_density", "random_walk"):
            imu[f"{prefix}_{key}"] = record[sensor][key] * scale
    notes = dict(serial=str(record["serial"]), housing="zed-2i", source=source,
                 rgb_grid="Native SDK rectified left color image; left gray and color share the projection and optical center.",
                 depth_grid="Native SDK optical Z on rectified left grid.",
                 origin="Rectified stereo midpoint, aligned to the native SDK left eye.",
                 product_label="ZED 2i - P", factory_polarizer=True,
                 photometry="The physical unit has a factory polarizer. The standard RTX RGB output does not model its polarization response.",
                 imu_noise_source="SDK SensorParameters, SI per square-root Hz.")
    return dict(rgb=eye(rectified["left"], mount_from_left), left=eye(rectified["left"], mount_from_left),
                right=eye(rectified["right"], mount_from_left @ left_from_right),
                baseline_m=rectified["baseline_m"],
                mount_from_imu=(mount_from_left @ rigid(record["camera_imu_transform"])).tolist(),
                imu=imu, metadata=notes)


def build():
    profiles = {"generic": generic()}
    for name in ("d455", "oak-d-pro-ff", "oak-d-pro-ff-97"):
        profiles[name] = packet_camera(name)
    profiles["zed-2i"] = zed()
    (ROOT / "rigs.json").write_text(json.dumps(profiles, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    build()
