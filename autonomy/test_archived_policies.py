# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Historical comparisons must work from the packaged sources in a dev-only clone."""
import gzip
import hashlib
import json
from pathlib import Path
import unittest


class ArchivedPolicies(unittest.TestCase):
    root = Path(__file__).resolve().parents[1]
    designs = root / 'scenarios/course_designs/long_irregular'

    def test_original_policy_matches_published_diagnostic(self):
        source = gzip.decompress((self.designs/'policy-original.py.gz').read_bytes())
        diagnostic = json.loads((self.designs/'planner-diagnostic.json').read_text())
        self.assertEqual(hashlib.sha256(source).hexdigest(), diagnostic['method']['policy_sha256'])

    def test_default_shuttle_policy_matches_published_evidence(self):
        from audit_shuttle_memory import SHUTTLE_BASELINE, digest
        evidence = json.loads((self.root/'docs/path-continuation-study/shuttle-evidence.json').read_text())
        self.assertEqual(digest(SHUTTLE_BASELINE), evidence['policy_sha256'])

    def test_frozen_planner_accepts_current_command_and_diagnostic_names(self):
        from variable_s import DESIGNS
        from split_loop import load_policy
        planner = load_policy(DESIGNS / "policy-before-split.py.gz")(speed_m_per_s=0.8)
        decision = planner.step([0., 0., 0.], [[1., 0.]], 1 / 30)
        self.assertEqual(decision["speed_m_per_s"], 0.)
        self.assertEqual(decision["best_path_update_count"], 0)
        estimate = decision["cone_estimates"][0]
        self.assertEqual(decision["gate_cone_ids"], [])
        self.assertEqual(decision["new_cone_estimate_count"], 1)
        self.assertEqual(estimate["observation_count"], 1)
        repeated = planner.step([0., 0., 0.], [[1., 0.]], 1 / 30, estimation_only=True)
        self.assertEqual(repeated["cone_estimates"][0]["cone_id"], estimate["cone_id"])
        self.assertEqual(repeated["cone_estimates"][0]["observation_count"], 2)
        self.assertEqual(planner.cone_estimates[0].cone_id, estimate["cone_id"])

    def test_legacy_policy_path_runs_and_hashes_the_installed_planner(self):
        from _installed_policy import policy_source
        import policy
        from cone_policy import policy as installed
        from variable_s import DESIGNS
        import closed_loop
        import split_loop

        legacy = self.root / 'autonomy/policy.py'
        self.assertIs(policy, installed)
        self.assertEqual(policy_source(legacy), Path(installed.__file__).resolve())
        self.assertIs(closed_loop.policy_class(str(legacy)), installed.Policy)
        archived = DESIGNS / 'policy-before-split.py.gz'
        self.assertEqual(policy_source(archived), archived)
        self.assertIsNot(split_loop.load_policy(archived), installed.Policy)


if __name__ == '__main__':
    unittest.main()
