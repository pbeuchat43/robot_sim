import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from audit_pan import check_pan_inputs


def captures():
    config = dict(pan_rule="preview", command_delay_ms=20.)
    def sample(stamp, deg_s):
        return dict(timestamp_ns=stamp, angular_velocity_rad_per_s=[0.,0.,math.radians(deg_s)])
    def row(i, target, angle, raw):
        return dict(sequence=i, stereo_timestamp_ns=2_000_000_000+(i-1)*100_000_000,
                    command=dict(pan_command=target), imu_samples=raw, motion_used={"valid":True},
                    chassis_imu_samples=[sample(x["timestamp_ns"],2.) for x in raw],
                    pan=dict(rule="preview",command=target,estimated_angle_rad=math.radians(angle)))
    first = row(1, 1., 0., [sample(2_000_000_000, 2.)])
    first["imu_calibration"] = dict(base_from_imu=[[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]])
    second = row(2, -.5, 55.2, [sample(2_050_000_000, 416.),sample(2_100_000_000, 692.)])
    return config, [first, second]


class PanAuditTests(unittest.TestCase):
    def test_renderer_truth_must_match_controller_receipts_at_every_exposure(self):
        config, rows = captures()
        config.update(pan_enabled=True)
        truth = [dict(sequence=r["sequence"], stereo_timestamp_ns=r["stereo_timestamp_ns"],
                      apply_stereo_ns=r["stereo_timestamp_ns"]+20_000_000,
                      pan_angle_rad=r["pan"]["estimated_angle_rad"],
                      pan_command=r["command"]["pan_command"]) for r in rows]
        with TemporaryDirectory() as tmp:
            path = Path(tmp)/"pan-truth.jsonl"
            for change in ("none", "angle", "target", "time", "missing"):
                with self.subTest(change=change):
                    altered = [dict(r) for r in truth]
                    if change == "angle":
                        altered[1]["pan_angle_rad"] += .05
                    elif change == "target":
                        altered[1]["pan_command"] *= -1.
                    elif change == "time":
                        altered[1]["apply_stereo_ns"] -= 1
                    elif change == "missing":
                        altered.pop()
                    path.write_text("".join(json.dumps(r)+"\n" for r in altered))
                    if change == "none":
                        self.assertEqual(check_pan_inputs(rows, config, 10, truth_path=path)["renderer_exposures"], 2)
                    else:
                        with self.assertRaises(ValueError):
                            check_pan_inputs(rows, config, 10, truth_path=path)

    def test_fixed_rule_with_search_replays_exposure_and_housing_gyro(self):
        config, rows = captures()
        config.update(pan_rule="fixed", pan_enabled=True)
        for row in rows:
            row["pan"]["rule"] = "fixed"
        evidence = check_pan_inputs(rows, config, 10)
        self.assertEqual(evidence["checked_chassis_gyro_samples"], 3)
        rows[1]["chassis_imu_samples"] = rows[1]["imu_samples"]
        with self.assertRaises(ValueError):
            check_pan_inputs(rows, config, 10)

    def test_fixed_without_search_reads_legacy_rows_and_rejects_mounted_streams(self):
        rows = [dict(sequence=1, command={})]
        for settings in ({}, {"pan_rule": "fixed", "pan_enabled": False}):
            self.assertEqual(check_pan_inputs(rows, settings, 10)["checked_chassis_gyro_samples"], 0)
            with self.assertRaises(ValueError):
                check_pan_inputs([dict(rows[0], pan={"estimated_angle_rad": 0.})], settings, 10)

    def test_raw_vio_requires_compensated_stream_when_shaft_enabled(self):
        config, rows = captures()
        config.update(pan_enabled=True)
        for row in rows:
            del row["motion_used"]
            del row["chassis_imu_samples"]
        with self.assertRaises(ValueError):
            check_pan_inputs(rows, config, 10)

    def test_exposure_and_integrated_gyro_use_prior_delayed_target(self):
        config, rows = captures()
        self.assertEqual(check_pan_inputs(rows,config,10)["checked_chassis_gyro_samples"],3)

    def test_wrong_angle_uncorrected_gyro_and_early_application_are_rejected(self):
        for change in ("angle","gyro","delay","stamp"):
            with self.subTest(change=change):
                config, rows = captures()
                if change == "angle":
                    rows[1]["pan"]["estimated_angle_rad"] = math.pi/3.
                elif change == "gyro":
                    rows[1]["chassis_imu_samples"] = rows[1]["imu_samples"]
                elif change == "stamp":
                    rows[1]["stereo_timestamp_ns"] += 500_000
                else:
                    config["command_delay_ms"] = 0.
                with self.assertRaises(ValueError):
                    check_pan_inputs(rows,config,10)
