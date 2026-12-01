# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import compare_command_latency as comparison


def put(path, data):
    path.write_text(json.dumps(data))


def make_run(folder, delay_ms):
    folder.mkdir()
    settings = dict(course="bend", fps=30, frames=4, camera_model="generic", plant="limited",
                    speed_m_per_s=1.5, adaptive=False, odometry="vio", initial_y_m=0,
                    initial_yaw_deg=0, command_delay_ms=delay_ms)
    put(folder / "setup.json", dict(settings=settings, isaac_version="6.2.0",
        effective_imu_profile_sha256="imu-profile", engine={"engine_sha256":"engine"},
        source_sha256={"autonomy/policy.py":"policy"}))
    events = []
    rows = []
    for i, offset in enumerate((0., .1, .2, .4), 1):
        t = round((i-1)*1e9/30)
        command = dict(source_sequence=i, capture_sim_ns=t, apply_sim_ns=t+delay_ms*1_000_000,
                       speed_m_per_s=1.5 if i > 1 else 0., steering_rad=0.)
        applied = [event for event in events if round((i-2)*1e9/30) <= event["apply_sim_ns"] < t]
        events.append(command)
        rows.append(dict(sequence=i, simulation_time_s=(i-1)/30, truth_xy_yaw=[0., offset, 0.],
                         acquisition_ns=i*50_000_000, timing={"command_sent_ns":i*50_000_000+42_000_000},
                         command={"speed_m_per_s": command["speed_m_per_s"]}, applied_commands=applied,
                         plant={"speed_m_per_s":(i-1)*.5},
                         detector_matched=i!=3, vo={"valid":i>1}, input_fresh=i!=3))
    total = sum(len(r["applied_commands"]) for r in rows)
    (folder/"frames.jsonl").write_text("".join(json.dumps(r)+"\n" for r in rows))
    put(folder/"verification.json", dict(frames=3, passed=False, checks={"command_timing":True},
        command_timing=dict(scope="entire_recording",delay_ms=delay_ms,submitted_count=4,
                            applied_count=total,pending_at_end=4-total),
        course_completion={},rms_center_offset_m=.129,min_body_to_boundary_margin_m=.119,
        min_body_to_cone_clearance_m=.085,course_progress_m=1.,distance_travelled_m=1.))


class CompareCommandLatency(unittest.TestCase):
    def test_scored_prefix_versus_entire_command_recording(self):
        with TemporaryDirectory() as temp:
            root = Path(temp)
            make_run(root/"zero", 0)
            make_run(root/"delayed", 50)
            output = comparison.compare_pair(root/"zero", root/"delayed")
        trial = output["delayed"]
        self.assertEqual((trial["scored_frames"], trial["detector_matches"], trial["valid_odometry_deltas"]), (3,2,2))
        self.assertEqual((trial["recorded_frames"],trial["applications"]["applied_count"]), (4,2))
        self.assertEqual(trial["recorded_sensor_coverage"],
                         dict(captures=4,exact_detections=3,fresh_frames=3,valid_odometry_deltas=3,imu_samples=0))
        self.assertAlmostEqual(trial["p95_abs_center_offset_m"], .19)
        self.assertAlmostEqual(trial["max_abs_center_offset_m"], .2)
        self.assertEqual(trial["applications"]["max_age_ms"], 50)
        first = trial["applications"]["first_applications"][0]
        self.assertEqual((first["source_sequence"],first["reported_at_sequence"],first["apply_sim_ns"]), (1,3,50_000_000))
        self.assertEqual(trial["zero_target_frames"], 1)
        self.assertAlmostEqual(trial["first_capture_at_1_m_per_s_s"],2/30)
        self.assertAlmostEqual(trial["host_capture_hz"],20.)
        self.assertAlmostEqual(trial["host_capture_to_command_p95_ms"],42.)
        self.assertEqual(trial["zero_target_frames_after_first_drive"], 0)
        self.assertIsNone(output["delayed_minus_zero"]["lap_time_s"])

    def test_reject_mismatched_speed_and_engine(self):
        with TemporaryDirectory() as temp:
            root = Path(temp)
            make_run(root/"a",0)
            make_run(root/"b",50)
            path = root/"b"/"setup.json"
            settings = json.loads(path.read_text())
            settings["settings"]["speed_m_per_s"] = 2.
            settings["engine"]["engine_sha256"] = "other"
            put(path,settings)
            with self.assertRaisesRegex(ValueError,"speed_m_per_s"):
                comparison.compare_pair(root/"a",root/"b")

    def test_reject_incomplete_evidence(self):
        with TemporaryDirectory() as temp:
            root = Path(temp)
            make_run(root/"a",0)
            make_run(root/"b",50)
            with (root/"b"/"frames.jsonl").open("a") as out:
                out.write('{"sequence":')
            with self.assertRaises(ValueError):
                comparison.compare_pair(root/"a",root/"b")

    def test_index_resolves_basenames_and_sorts_delayed_first_runs(self):
        with TemporaryDirectory() as temp:
            root = Path(temp)
            make_run(root/"zero",0)
            make_run(root/"delayed",50)
            index = root/"index.json"
            put(index,[dict(pair=1,command_delay_ms=50,run="delayed"),
                       dict(pair=1,command_delay_ms=0,run="zero")])
            output = root/"output.json"
            comparison.main(["--index",str(index),"--output",str(output)])
            pair = json.loads(output.read_text())["pairs"][0]
            self.assertEqual((pair["pair"],pair["zero"]["run"],pair["delayed"]["run"]), (1,"zero","delayed"))

    def test_index_rejects_missing_or_duplicate_members(self):
        with TemporaryDirectory() as temp:
            root = Path(temp)
            make_run(root/"zero",0)
            index = root/"index.json"
            entry = dict(pair=1,command_delay_ms=0,run="zero")
            for entries in ([entry], [entry,entry]):
                put(index,entries)
                with self.assertRaises(ValueError):
                    comparison.indexed_pairs(index)

    def test_select_completed_course_while_another_course_is_in_progress(self):
        with TemporaryDirectory() as temp:
            root = Path(temp)
            make_run(root/"zero",0)
            make_run(root/"delayed",50)
            index = root/"index.json"
            put(index,[dict(course="circuit",pair=4,command_delay_ms=0,run="zero"),
                       dict(course="circuit",pair=4,command_delay_ms=50,run="delayed"),
                       dict(course="technical-scaled",run="still-driving",passed=None)])
            self.assertEqual(comparison.indexed_pairs(index, course="circuit"),
                             [(root/"zero",root/"delayed")])


if __name__ == "__main__":
    unittest.main()
