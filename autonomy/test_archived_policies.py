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
