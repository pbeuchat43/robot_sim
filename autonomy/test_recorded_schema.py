# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
from pathlib import Path
import tempfile
import unittest

from recorded_schema import current_profile_bytes, decode_record, replay_profile_path


class RecordedSchema(unittest.TestCase):
    def test_original_and_current_records_decode_to_the_same_units_and_counts(self):
        original = b'{"policy":{"triangles":8,"speed_m_s":0.3},"motion_used":{"capture_index":81,"gravity_first_capture":80}}'
        current = b'{"policy":{"triangle_count":8,"speed_m_per_s":0.3},"motion_used":{"capture_sequence":81,"first_gravity_sequence":80}}'
        self.assertEqual(decode_record(original), decode_record(current))
        self.assertEqual(decode_record('{"triangles":[[0,1,2]]}'), {"triangles": [[0, 1, 2]]})
        with self.assertRaises(ValueError):
            decode_record('{"speed_m_s":0,"speed_m_per_s":1}')

    def test_archived_cone_ids_are_scoped_to_filter_state(self):
        original = ('{"tracks":[{"id":7,"hits":3,"xy":[1,0]}],"gate_track_ids":[[2,7]],'
                    '"boundary_track_id":7,"boundary_track_ids":[7],"new_tracks":1,'
                    '"scored_track_count":2,"continuation_observations":[{"id":7,"xy":[1,0]}],'
                    '"other_currently_observed_tracks":[{"id":8,"xy_m":[0,1]}],'
                    '"chain":[{"track":7,"index":13}],"course":{"id":"course","cones":[{"id":"L1"}]},'
                    '"vo":{"track_id":8,"hits":2,"tracks":[{"id":1}],"tracking_epoch":3},'
                    '"native":{"tracks":12,"capture_index":42},"rays":{"hits":2},"summary":{"detected_cones":2,"tracks":4}}')
        row = decode_record(original)
        self.assertEqual(row["cone_estimates"], [{"cone_id": 7, "observation_count": 3, "xy": [1, 0]}])
        self.assertEqual(row["gate_cone_ids"], [[2, 7]])
        self.assertEqual(row["boundary_cone_id"], 7)
        self.assertEqual(row["boundary_cone_ids"], [7])
        self.assertEqual((row["new_cone_estimate_count"], row["scored_cone_estimate_count"]), (1, 2))
        self.assertEqual(row["continuation_observations"][0]["cone_id"], 7)
        self.assertEqual(row["other_currently_observed_cone_estimates"][0]["cone_id"], 8)
        self.assertEqual(row["chain"], [{"cone_id": 7, "index": 13}])
        self.assertEqual(row["summary"], {"detected_cones": 2, "cone_estimate_count": 4})
        self.assertEqual(row["course"], {"id": "course", "cones": [{"id": "L1"}]})
        self.assertEqual(row["vo"], {"track_id": 8, "hits": 2, "tracks": [{"id": 1}], "tracking_epoch": 3})
        self.assertEqual(row["native"], {"tracks": 12, "capture_sequence": 42})
        self.assertEqual(row["rays"]["hits"], 2)
        with self.assertRaises(ValueError):
            decode_record('{"tracks":[{"id":7,"cone_id":42}]}')

    def test_cone_confirmation_settings_and_support_evidence(self):
        old = (b"[tracking]\nconfirmed_hits = 2\n[pan]\ntrack_confirm_hits = 3\n"
               b"[odometry]\ntracker_reset_gap_ns = 20 # Start a new track.\n")
        self.assertEqual(current_profile_bytes(old),
                         b"[cone_estimation]\nmin_confirmed_observation_count = 2\n"
                         b"[pan]\ncone_estimate_min_confirmed_observation_count = 3\n"
                         b"[odometry]\ntracker_reset_gap_ns = 20 # Start a new track.\n")
        row = decode_record('{"capture_evidence":{"selected_ego_delta":[0,0,0],'
                            '"support":[{"id":7,"hits":2}]},'
                            '"survey_only":{"hypothetical_arc_from_capture":{},'
                            '"support":[{"id":7,"index":3}]}}')
        self.assertEqual(row["capture_evidence"]["support"], [{"cone_id": 7, "observation_count": 2}])
        self.assertEqual(row["survey_only"]["support"], [{"cone_id": 7, "index": 3}])
        with self.assertRaises(ValueError):
            decode_record('{"tracks":[{"id":7,"hits":8,"observation_count":12}]}')

    def test_recorded_argv_preserves_values_and_paths(self):
        row = decode_record('{"arguments":["--speed-m-s=0.7","--input","input_m_s.json","--speed-m-s","0.8"]}')
        self.assertEqual(row["arguments"], ["--speed-m-per-s=0.7", "--input", "input_m_s.json",
                                            "--speed-m-per-s", "0.8"])

    def test_materialize_profile_without_changing_the_archived_bytes(self):
        original = b'[modes]\ncruise_speed_m_s = 0.65 # Original speed\n'
        with tempfile.TemporaryDirectory() as folder:
            source = Path(folder, 'settings.toml')
            source.write_bytes(original)
            active = replay_profile_path(source)
            self.assertEqual(active.read_bytes(), b'[modes]\ncruise_speed_m_per_s = 0.65 # Original speed\n')
            self.assertEqual(source.read_bytes(), original)
            self.assertEqual(replay_profile_path(active), active)
            self.assertEqual(current_profile_bytes(active.read_bytes()), active.read_bytes())
