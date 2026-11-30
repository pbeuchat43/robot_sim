from types import SimpleNamespace
import unittest

import numpy as np

import render_route
import route_verifier as rv
from route_fixture import get_fixture


MOUNT = dict(translation_m=[.12, 0, .18], rotation_rpy_rad=[0, 0, 0],
             optical_rotation_rpy_rad=[-np.pi/2, 0, -np.pi/2], optical_frame="front_camera_optical")


class RouteGeometryTests(unittest.TestCase):
    def setUp(self):
        self.meta = dict(base_xyz_m=[0.0, 0.0, 0.0], base_yaw_rad=0.0, width=640, height=480,
                         fx=580., fy=580., cx=320., cy=240., sequence=1, phase="approach",
                         optical_frame="front_camera_optical")

    def test_known_world_point_rejects_stale_pose_and_optical_axis_mixup(self):
        # A point forward by 3.08 m and above the optical center by 0.4 m.
        optical = [0, -.4, 3.08]
        camera = rv.CameraPose(self.meta, MOUNT)
        self.assertEqual(camera.visibility(), "full")
        point = camera.check_point(optical, "full")
        np.testing.assert_allclose(point["world_xyz_m"], [3.2, 0, .58], atol=1e-12)
        stale = rv.CameraPose(dict(self.meta, base_xyz_m=[.3, 0, 0]), MOUNT)
        with self.assertRaisesRegex(ValueError, "sign plane"):
            stale.check_point(optical, "full")
        with self.assertRaisesRegex(ValueError, "sign plane"):
            camera.check_point([3.08, -.4, 0], "full")
        with self.assertRaisesRegex(ValueError, "center"):
            camera.check_point([.15, -.4, 3.08], "full")
        self.assertTrue(camera.check_point([.15, -.4, 3.08], "partial")["inside_face"])
        self.assertEqual(rv.CameraPose(dict(self.meta, base_xyz_m=[4.3, 0, 0]), MOUNT).visibility(), "out")

    def test_campus_geometry_reconstructs_low_sign_from_pitched_optical_frame(self):
        mount = dict(MOUNT, translation_m=[-.080, 0, .340], rotation_rpy_rad=[0, np.deg2rad(20), 0])
        camera = rv.CameraPose(self.meta, mount, get_fixture("campus"))
        # World displacement (3.28, 0, -.14), in a camera pitched down about vehicle +Y.
        c, s = np.cos(np.deg2rad(20)), np.sin(np.deg2rad(20))
        optical = [0., -3.28*s + .14*c, 3.28*c + .14*s]
        self.assertEqual(camera.visibility(), "full")
        measured = camera.check_point(optical, "full")
        np.testing.assert_allclose(measured["world_xyz_m"], [3.2, 0, .2], atol=1e-12)
        with self.assertRaisesRegex(ValueError, "outside"):
            camera.check_point([-.16, optical[1], optical[2]], "partial")
        self.assertEqual(rv.CameraPose(self.meta, MOUNT).visibility(), "full")

    def test_partial_visibility_with_corner_beyond_top_image_edge(self):
        pose = rv.CameraPose(dict(self.meta, base_xyz_m=[1.5, 0, 0]), MOUNT)
        self.assertEqual(pose.visibility(), "partial")
        near = rv.CameraPose(dict(self.meta, base_xyz_m=[3.05, 0, .4]), MOUNT)
        self.assertEqual(near.visibility(), "partial")  # sign is 30 mm in front of the lens

    def test_partial_route_fails_and_includes_trailing_sequences_in_gaps(self):
        plan = SimpleNamespace(PHASE_COUNTS={"approach": 24, "turn": 24, "pass": 32}, FPS=4)
        report = {}
        verifier = rv.RouteVerifier(report, MOUNT, plan)
        with self.assertRaisesRegex(ValueError, "complete"):
            verifier.finish()
        self.assertEqual(report["route"]["coverage"]["all"]["longest_missing_result_frames"], 0)
        self.assertEqual(report["route"]["coverage"]["pass"]["missing_result_sequences"], [])
        self.assertEqual(report["route"]["coverage"]["pass"]["unpublished_sequences"], list(range(49, 81)))

    def test_thirty_hz_campus_rejects_one_missing_result_even_if_all_600_were_published(self):
        verifier = rv.RouteVerifier({}, MOUNT, render_route.RoutePlan(30), "campus")
        for seq, row in verifier.rows.items():
            row.update(acquisition_ns=seq*33333333, published_ns=seq*33333333+12000000)
            if seq != 73:
                row["result"] = dict(detections=0, inference_ns=1000000, source_age_ns=20000000, received_age_ns=21000000)
        with self.assertRaisesRegex(ValueError, "result for every capture"):
            verifier.finish()
        self.assertEqual(verifier.data["coverage"]["all"]["published"], 600)
        self.assertEqual(verifier.data["coverage"]["all"]["missing_result_sequences"], [73])

    def test_full_route_counts_empty_results_and_a_lost_capture_in_the_correct_phase(self):
        report = {}
        verifier = rv.RouteVerifier(report, MOUNT, render_route)
        for seq in range(1, 81):
            phase, xyz, yaw = render_route.route_pose(seq)
            meta = dict(self.meta, sequence=seq, phase=phase, base_xyz_m=xyz, base_yaw_rad=yaw,
                        acquisition_ns=seq*250000000, route_time_s=(seq-1)/4, route_sequence_count=80)
            cam = rv.CameraPose(meta, MOUNT)
            meta.update(usd_optical_origin_world_m=cam.origin.tolist(), usd_optical_axes_world=cam.rotation.T.tolist())
            verifier.rows[seq].update(verifier.validate_capture(meta))
            if seq == 24:
                continue
            detect = seq in (9, 16, 34, 39)
            verifier.receive(SimpleNamespace(capture=SimpleNamespace(sequence=seq, acquisition_ns=meta["acquisition_ns"]),
                                            spatial=[None] if detect else [], source_age_ns=1000, inference_ns=300))
            if detect:
                optical = cam.rotation.T @ (rv.SIGN_CENTER - cam.origin)
                u = meta["fx"] * optical[0] / optical[2] + meta["cx"]
                v = meta["fy"] * optical[1] / optical[2] + meta["cy"]
                bounds = [int(u)-1, int(v)-1, int(u)+2, int(v)+2]
                box = SimpleNamespace(center=SimpleNamespace(position=SimpleNamespace(x=u, y=v)))
                spatial = SimpleNamespace(position=SimpleNamespace(x=optical[0], y=optical[1], z=optical[2]))
                ev = dict(decoded_roi_median_m=optical[2], roi=bounds, roi_pixels=9)
                sampled = verifier.measure(SimpleNamespace(meta=meta), box, spatial, ev, np.full((3,3), optical[2]))
                if sampled:
                    verifier.samples.add(sampled)
        verifier.finish()
        coverage = report["route"]["coverage"]
        self.assertEqual(coverage["all"]["published"], 80)
        self.assertEqual(coverage["all"]["results"], 79)
        self.assertEqual(coverage["all"]["empty_results"], 75)
        self.assertEqual(coverage["approach"]["missing_result_sequences"], [24])
        self.assertIn(80, coverage["pass"]["expected_out_of_view_sequences"])
        self.assertEqual(coverage["turn"]["matched_sequences"], [34, 39])
        self.assertEqual(coverage["all"]["capture_span_s"], 19.75)
        self.assertEqual(coverage["all"]["achieved_capture_hz"], 4.)
        self.assertAlmostEqual(report["route"]["peak_normal_error_m"], 0, places=10)
        self.assertAlmostEqual(report["route"]["peak_center_error_m"]["full"], 0, places=10)
        self.assertIsNone(report["route"]["peak_center_error_m"]["partial"])
        self.assertEqual(verifier.rows[24]["outcome"], "published_no_result_observed")
        self.assertEqual(verifier.rows[80]["outcome"], "empty_result")
        failed = dict(position_xyz_m=None)
        verifier.record_invalid(34, failed, "insufficient_depth")
        with self.assertRaisesRegex(ValueError, "failed geometry"):
            verifier.finish()
        self.assertEqual(verifier.rows[34]["outcome"], "verified_and_invalid_stop_signs")
        self.assertEqual(len(report["matches"]), 4)
        self.assertEqual(report["route"]["geometry_failures"][0]["geometry_error"], "insufficient_depth")

    def test_measured_cadences_and_latencies_use_their_own_event_clocks(self):
        rows = []
        for i, (capture, arrival) in enumerate(((0, 12), (30, None), (70, 95), (120, 137)), 1):
            row = dict(sequence=i, acquisition_ns=capture*10**6, adapter_received_ns=(capture+6)*10**6,
                       published_ns=(capture+i+6)*10**6)
            if arrival is not None:
                row["result"] = dict(detections=0, source_age_ns=8*10**6, inference_ns=3*10**6,
                                     received_age_ns=(arrival-capture)*10**6)
            rows.append(row)
        stats = rv.coverage(rows, 30)
        self.assertEqual(stats["capture_interval_ms"]["median"], 40)
        self.assertEqual(stats["capture_interval_ms"]["p95"], 49)
        self.assertEqual(stats["capture_interval_ms"]["max"], 50)
        self.assertAlmostEqual(stats["achieved_publish_hz"], 3/.123)
        self.assertEqual(stats["publish_interval_ms"]["median"], 41)
        self.assertAlmostEqual(stats["observed_result_hz"], 16.)
        self.assertEqual(stats["observed_result_span_s"], .125)
        self.assertEqual(stats["capture_to_adapter_ms"]["median"], 6)
        self.assertEqual(stats["capture_to_result_receipt_ms"]["median"], 17)
        self.assertEqual(stats["result_completion_to_receipt_ms"]["max"], 17)
        self.assertEqual(stats["missing_result_sequences"], [2])

    def test_idle_status_after_drain_distinguishes_input_and_result_discrepancies(self):
        plan = render_route.RoutePlan(30)
        verifier = rv.RouteVerifier({}, MOUNT, plan)
        self.assertEqual(len(verifier.rows), 600)
        for seq in (1, 2, 3):
            verifier.rows[seq].update(acquisition_ns=seq*33000000, published_ns=seq*33000000+12000000)
        verifier.rows[1]["result"] = dict(detections=0, source_age_ns=17000000, received_age_ns=20000000, inference_ns=1000000)
        status = SimpleNamespace(observed_ns=1000000000, generation="run", state="unavailable", detail="idle",
                                 backend_ready=True, received=2, processed=2, rejected=0, replaced=0, stale=0,
                                 superseded=0, failures=0, processing=False, pending=0, last_received_ns=0,
                                 last_input_acquisition_ns=0, last_processed_acquisition_ns=0)
        verifier.detector_status(status)
        verifier.summarize()
        self.assertEqual(verifier.data["detector_status"]["published_minus_detector_received"], 1)
        self.assertEqual(verifier.data["detector_status"]["detector_processed_minus_observed_results"], 1)
        self.assertEqual(verifier.data["coverage"]["all"]["missing_results"], 2)


if __name__ == "__main__":
    unittest.main()
