# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Independent evidence checks for commands that retain a previously supported path."""
from copy import deepcopy
import math
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from test_verify_policy import driving_row
import verify_policy


def sequence():
    source = driving_row()
    source.update(simulation_time_s=0., sequence=1, generation=0)
    source["vo"]["delta"] = [.02, 0., 0.]
    source["policy"].update(path_mode="bilateral_delaunay", reason="supported_gate_path",
                            control_dt_s=.05, preferred_lookahead_m=1., lookahead_m=1.)
    for t in source["policy"]["cone_estimates"]:
        t.update(observation_count=8, unseen_s=0., covariance=[[.0004,0.],[0.,.0004]])
    rows = [source]
    for step in (1, 2):
        row = deepcopy(source)
        row.update(sequence=1+step, simulation_time_s=.05*step)
        row["command"]["speed_m_per_s"] = .4
        p = row["policy"]
        for t in p["cone_estimates"]:
            t["xy"][0] -= .02*step
            t.update(observation_count=8+step if t["cone_id"]<=2 else 8, unseen_s=0. if t["cone_id"]<=2 else .05*step)
        obs = [list(t["xy"]) for t in p["cone_estimates"][:2]]
        row["observations"] = obs
        p.update(path_mode="path_continuation", reason="supported_path_continuation",
                 path=[[-.16,0.],[.30-.02*step,0.],[.80-.02*step,0.],[1.30-.02*step,0.]],
                 gate_cone_ids=[], speed_m_per_s=.4, adaptive=False, cruise_speed_m_per_s=.5,
                 vo_speed_m_per_s=.4, speed_reference_m_per_s=.4, ego_compensation=True,
                 lookahead_speed_limit_m_per_s=.5, pursuit_curvature_per_m=0.,
                 target_speed_limit_m_per_s=math.sqrt(1000.), footprint_sweep_m=.30,
                 continuation_speed_limit_m_per_s=.4, continuation_age_s=.05*step, continuation_current_ids=[1,2],
                 continuation_source_mode="bilateral_delaunay", continuation_support_ids=[1,2,3,4],
                 continuation_observations=[dict(cone_id=k+1,xy=point) for k,point in enumerate(obs)],
                 continuation_match_residual_m=0., continuation_max_sigma_m=.02)
        rows.append(row)
    return rows


class ContinuationVerification(unittest.TestCase):
    def setUp(self):
        profile = SimpleNamespace(enabled=True, max_duration_s=2., max_speed_m_per_s=.4,
                                  max_sigma_m=.08, max_residual_m=.10)
        self.profile = patch.object(verify_policy, "CONTINUATION", profile, create=True)
        self.profile.start()
        self.addCleanup(self.profile.stop)

    def test_verifies_transport_and_repeated_current_observations(self):
        rows = sequence()
        self.assertTrue(verify_policy.validate_boundary_history(rows))
        for row in rows[1:]:
            self.assertTrue(verify_policy.validate_decision(row, cruise_speed=.5))

    def test_rejects_forged_or_interrupted_origin(self):
        for reason in ("new endpoint","new interior vertex","renewed clock","wrong source","recycled ID",
                       "uncertain origin","intervening stop","zero prior command","omitted original","forged observation pair","one side only"):
            with self.subTest(reason=reason):
                rows = sequence()
                p = rows[-1]["policy"]
                if reason == "new endpoint":
                    p["path"][-1][0] += .05
                elif reason == "new interior vertex":
                    p["path"][2][1] += .05
                elif reason == "renewed clock":
                    p["continuation_age_s"] = .05
                elif reason == "wrong source":
                    p["continuation_source_mode"] = "single_boundary"
                elif reason == "recycled ID":
                    rows[-1]["generation"] += 1
                elif reason == "uncertain origin":
                    rows[0]["policy"]["cone_estimates"][3]["covariance"][0][0] = .01
                elif reason == "intervening stop":
                    rows[1]["policy"].update(state="stopped",path_mode="none",path=[])
                elif reason == "zero prior command":
                    rows[1]["command"]["speed_m_per_s"] = 0.
                elif reason == "omitted original":
                    p["continuation_support_ids"].pop()
                elif reason == "forged observation pair":
                    # The record invents a close-by measurement for this ID, while its
                    # filtered cone estimate never shifts toward that measurement.
                    rows[-1]["observations"][0][1] += .01
                    p["continuation_match_residual_m"] = .01
                elif reason == "one side only":
                    p["cone_estimates"][1].update(unseen_s=.05)
                    p["cone_estimates"][3].update(unseen_s=0.)
                    p["continuation_current_ids"] = [1,4]
                    rows[-1]["observations"][1] = list(p["cone_estimates"][3]["xy"])
                    p["continuation_observations"][1] = dict(cone_id=4,xy=rows[-1]["observations"][1])
                self.assertFalse(verify_policy.validate_boundary_history(rows))

    def test_rejects_forged_corroboration_and_rechecks_clearance(self):
        for reason in ("disabled","raw data absent","high covariance","stale anchor","duplicate assignment",
                       "fictitious residual","sensor motion invalid","obstacle","excess speed","wrong cap"):
            with self.subTest(reason=reason):
                rows = sequence()
                row = rows[-1]
                p = row["policy"]
                if reason == "disabled":
                    with patch.object(verify_policy.CONTINUATION, "enabled", False):
                        self.assertFalse(verify_policy.validate_decision(row, cruise_speed=.5))
                    continue
                if reason == "raw data absent":
                    row["observations"] = [row["observations"][0]]
                elif reason == "high covariance":
                    p["cone_estimates"][0]["covariance"][0][0] = .01
                elif reason == "stale anchor":
                    p["cone_estimates"][0]["unseen_s"] = .02
                elif reason == "duplicate assignment":
                    p["continuation_observations"][1]["xy"] = p["continuation_observations"][0]["xy"]
                elif reason == "fictitious residual":
                    p["continuation_match_residual_m"] = .001
                    self.assertFalse(verify_policy.validate_boundary_history(rows))
                    continue
                elif reason == "sensor motion invalid":
                    row["vo"]["valid"] = False
                elif reason == "obstacle":
                    p["cone_estimates"].append(dict(cone_id=5,xy=[1.1,.05],covariance=[[.0001,0.],[0.,.0001]],
                                            observation_count=2,unseen_s=0.))
                elif reason == "wrong cap":
                    p["continuation_speed_limit_m_per_s"] = .5
                elif reason == "excess speed":
                    p["speed_m_per_s"] = row["command"]["speed_m_per_s"] = .5
                self.assertFalse(verify_policy.validate_decision(row, cruise_speed=.5))


if __name__ == "__main__":
    unittest.main()
