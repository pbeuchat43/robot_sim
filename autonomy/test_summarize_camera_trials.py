"""Regression checks for recorded versus scored denominators and timing/stop interpretation."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from summarize_camera_trials import CourseLocation, cadence, departure_details, episodes, main, stop_causes, summarize, timing_summary


def row(seq, valid=True, speed=.5, policy="supported_gate_path"):
    return dict(sequence=seq, acquisition_ns=seq*40_000_000, command_age_ms=15.,
                simulation_time_s=(seq-1)/30, truth_xy_yaw=[.1*seq, 0., 0.], observations=[[1., .5]],
                command=dict(speed_m_per_s=speed, steering_rad=0.), detector_matched=True, input_fresh=True, detections=1,
                policy=dict(reason=policy, speed_m_per_s=speed), vo=dict(valid=valid, reason="tracked" if valid else "tracking_lost"))


class CameraTrialSummary(unittest.TestCase):
    def test_departure_identifies_the_applied_target_with_command_delay(self):
        rows = [row(i) for i in range(1,5)]
        # At 70 ms, frame 3's decision is still pending. Frame 1 drives the car.
        event = dict(sequence=4, simulation_time_s=.07, x_m=.1, y_m=0., yaw_rad=0.,
                     previous_command={"sequence":1})
        detail = departure_details(event, rows, CourseLocation("bend"))
        self.assertEqual(detail["preceding_control"]["sequence"], 1)
        event["previous_command"] = {"sequence":0}
        self.assertNotIn("preceding_control", departure_details(event,rows,CourseLocation("bend")))

    def test_overlapping_indices_preserve_startup_failure_and_link_its_retry(self):
        with TemporaryDirectory() as temp:
            root = Path(temp)
            timeout, retry = "launch-one", "launch-two"
            for name in (timeout, retry):
                folder = root/name
                folder.mkdir()
                if name == retry:
                    (folder/"setup.json").write_text(json.dumps(dict(settings=dict(camera_model="d455", course="s-bend", odometry="vio"))))
                (folder/"verification.json").write_text(json.dumps(dict(passed=name == retry)))
            (root/retry/"frames.jsonl").write_text(json.dumps(row(1))+"\n")
            index = root/"index.json"
            index.write_text(json.dumps([{"course":"s-bend", "camera":"d455", "run": retry, "startup_timeout": timeout, "passed": True}]))
            output = root/"summary.json"
            main(["--index", str(index), "--index", str(index), "--runs-root", str(root), "--output", str(output)])
            runs = json.loads(output.read_text())["runs"]
        self.assertEqual([r["run"] for r in runs], [timeout, retry])
        self.assertEqual(runs[0]["recorded_frames"], 0)
        self.assertFalse(runs[0]["verified"])
        self.assertEqual((runs[0]["camera"], runs[0]["course"]), ("d455", "s-bend"))
        self.assertIsNone(runs[0]["timing"]["control_socket_send"]["hz"])
        self.assertEqual(runs[0]["retried_as"], retry)
        self.assertEqual(runs[1]["retry_of"], timeout)
        self.assertEqual(runs[1]["recorded_frames"], 1)

    def test_clock_intervals_and_percentile_include_only_observed_samples(self):
        stamps = [1, 33_333_334, 66_666_668]
        rate = cadence(stamps)
        self.assertEqual(rate["intervals_over_30hz_period"], 1)
        self.assertEqual(rate["intervals"], 2)
        self.assertIsNone(cadence([stamps[0], None, stamps[-1]])["hz"])
        rows = [row(i+1) for i in range(2)]
        for record, latency in zip(rows, (20, 40)):
            record["timing"] = {"command_sent_ns":record["acquisition_ns"]+latency*1_000_000,
                                "detector_inference_ns":2_000_000}
        summary = timing_summary(rows)
        durations = summary["latency_ms"]
        self.assertAlmostEqual(durations["capture_to_command_sent"]["p95"], 39.)
        self.assertEqual(durations["detector_inference"]["p95"], 2.)
        self.assertAlmostEqual(summary["control_socket_send"]["hz"], 1/.06)
        self.assertIsNone(durations["detector_work"]["p95"])
        self.assertEqual(durations["detector_work"]["n"], 0)

    def test_count_scored_prefix_and_separate_loss_from_no_path(self):
        rows = [row(1, False, 0., "missing_or_discontinuous_vo"), row(2),
                row(3, True, 0., "insufficient_forward_corridor"),
                row(4, False, 0., "missing_or_discontinuous_vo"), row(5)]
        rows[0]["vo"]["reason"] = "initializing"
        rows[3]["input_fresh"] = False
        reasons = [stop_causes(r,"vio") for r in rows]
        event = episodes(rows, reasons, CourseLocation("circuit"))
        self.assertEqual([r["reason"] for r in event], ["odometry:initializing","policy:insufficient_forward_corridor",
                                                        "detector_stale+odometry:tracking_lost"])
        with TemporaryDirectory() as temp:
            folder = Path(temp)
            (folder/"frames.jsonl").write_text("".join(json.dumps(r)+"\n" for r in rows))
            (folder/"setup.json").write_text(json.dumps(dict(settings=dict(odometry="vio", course="s-bend", camera_model="zed-2i"))))
            (folder/"verification.json").write_text(json.dumps(dict(frames=4, passed=False, course_completion={
                "required_station_m":11.194,"gates":[dict(station_m=11.194, sequence=4, simulation_time_s=.099)]})))
            r = summarize(folder)
        self.assertEqual(r["timing"]["capture"]["n"], 5)
        self.assertEqual(r["geometry"]["exit_gate"], dict(station_m=11.194, reached=True, sequence=4, simulation_time_s=.099))
        self.assertEqual(r["tracking"]["valid_deltas"], 2)
        self.assertEqual(r["tracking"]["intervals"], 3)
        self.assertEqual(r["tracking"]["loss_after_first_valid"][0]["start"]["sequence"], 4)
        self.assertEqual(r["first_stop_after_driving_sequence"], 3)
        self.assertIsNone(r["tracking"]["native_gravity_frames"])
        self.assertIsNone(r["timing"]["control_socket_send"]["hz"])

    def test_failed_startup_does_not_report_measured_latency_or_drift(self):
        with TemporaryDirectory() as temp:
            folder = Path(temp)
            (folder/"setup.json").write_text(json.dumps(dict(settings=dict(odometry="vio", course="circuit", frames=80))))
            (folder/"verification.json").write_text(json.dumps(dict(passed=False,error="renderer timeout")))
            r = summarize(folder)
        self.assertFalse(r["verified"])
        self.assertEqual(r["recorded_frames"], 0)
        self.assertIsNone(r["tracking"]["valid_deltas"])
        self.assertIsNone(r["timing"]["capture"]["hz"])
        self.assertIsNone(r["timing"]["latency_ms"]["command_age"]["p95"])


if __name__ == "__main__":
    unittest.main()
