"""Independent check of exposure angle and chassis yaw rate from issued pan commands."""
from bisect import bisect_right
import math

from recorded_schema import decode_record

from pan_servo import recorded_pan_enabled
from policy_parameters import PARAMS


def renderer_angle_error(row, truth, delay_ns):
    """Compare the renderer's receipt and physical angle with the capture-time estimate."""
    stamp = row["stereo_timestamp_ns"]
    error = abs(truth["pan_angle_rad"] - row["pan"]["estimated_angle_rad"])
    if (truth["sequence"] != row["sequence"] or truth["stereo_timestamp_ns"] != stamp
            or truth["apply_stereo_ns"] != stamp + delay_ns
            or truth["pan_command"] != row["command"]["pan_command"] or not error <= 1e-8):
        raise ValueError(f"renderer pan receipt or angle disagrees at exposure {row['sequence']}")
    return error


def check_pan_inputs(rows, config, fps, truth_path=None):
    rule = config.get("pan_rule", "fixed")
    enabled = recorded_pan_enabled(config)
    delay = round(config.get("command_delay_ms", 0.) * 1_000_000)
    limit = math.radians(PARAMS.pan.limit_deg)
    rate = math.radians(PARAMS.pan.servo_rate_rpm * 360. / 60.)
    starts, angles, targets = [], [], []
    previous_imu_ns = None
    neutral_axis = None
    checked = 0

    def angle_at(stamp):
        i = bisect_right(starts, stamp) - 1
        if i < 0:
            return 0.
        span = (stamp - starts[i]) * 1e-9 * rate
        return angles[i] + max(-span, min(span, targets[i] - angles[i]))

    for row in rows:
        sent = row["command"].get("pan_command", 0.)
        if not enabled:
            if "pan_command" in row["command"] or "chassis_imu_samples" in row or "pan" in row:
                raise ValueError("moving-camera data supplied with the shaft disabled")
            continue
        stamp = 2_000_000_000 + round((row["sequence"]-1)*1e9/fps)
        actual = row["pan"]
        if (row["stereo_timestamp_ns"] != stamp or row["command"]["pan_command"] != actual["command"] or actual["rule"] != rule
                or not -1 <= sent <= 1 or not math.isclose(actual["estimated_angle_rad"], angle_at(stamp), abs_tol=1e-8)):
            raise ValueError("exposure pan or command does not match the command history")
        if row.get("imu_samples") and ("pan_enabled" in config or row.get("motion_used") or row.get("chassis_imu_samples")):
            if neutral_axis is None:
                neutral_axis = row["imu_calibration"]["base_from_imu"][2][:3]
            corrected = row.get("chassis_imu_samples", ())
            if len(corrected) != len(row["imu_samples"]):
                raise ValueError("chassis gyro sample count differs from the raw housing sensor")
            def yaw(sample):
                return sum(a*b for a,b in zip(neutral_axis, sample["angular_velocity_rad_per_s"]))
            for raw, chassis in zip(row["imu_samples"], corrected):
                t = raw["timestamp_ns"]
                if t != chassis["timestamp_ns"]:
                    raise ValueError("chassis gyro timestamp differs from the raw sensor")
                dq_dt = 0. if previous_imu_ns is None else (angle_at(t)-angle_at(previous_imu_ns))/((t-previous_imu_ns)*1e-9)
                if not math.isclose(yaw(raw) - dq_dt, yaw(chassis), abs_tol=1e-7):
                    raise ValueError("chassis gyro did not remove commanded pan motion")
                checked += 1
                previous_imu_ns = t
        start = stamp+delay
        angles.append(angle_at(start))
        starts.append(start)
        targets.append(sent*limit)
    evidence = dict(rule=rule, enabled=enabled, checked_exposures=len(rows), checked_chassis_gyro_samples=checked)
    if truth_path is not None:
        if truth_path.is_file() != enabled:
            raise ValueError("renderer pan truth file disagrees with the recorded shaft setting")
        if enabled:
            with truth_path.open() as stream:
                for row, line in zip(rows, stream, strict=True):
                    renderer_angle_error(row, decode_record(line), delay)
            evidence["renderer_exposures"] = len(rows)
    return evidence
