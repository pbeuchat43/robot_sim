# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
from copy import deepcopy
import math
import unittest

from verify_policy import fitted_boundary_supported, validate_decision


def driving_row():
    path = [[-.16,0.],[.3,0.],[.8,0.],[1.3,0.]]
    cone_estimates = [dict(cone_id=i+1,xy=[x,y],covariance=[[.001,.0001],[.0001,.001]])
              for i,(x,y) in enumerate(((.3,.6),(.3,-.6),(1.3,-.6),(1.3,.6)))]
    return dict(vo={"valid":True}, detector_matched=True,
                command=dict(speed_m_per_s=.5,steering_rad=0.),
                policy=dict(speed_m_per_s=.5,steering_rad=0.,state="driving",cone_estimates=cone_estimates,path=path,
                            gate_cone_ids=[[1,2],[1,3],[3,4]],target=[.84,0.],best_path_update_count=1))


class VerifyPolicy(unittest.TestCase):
    def test_current_capture_row_requires_three_distinct_measurements_in_off(self):
        points = [[.6,.6],[1.2,.6],[1.8,.6]]
        ids = [1,2,3]
        positions = dict(zip(ids,points))
        decision = dict(ego_compensation=False, boundary_cone_ids=ids, boundary_side="left",
                        boundary_offset_m=.6, gate_cone_ids=[], side_anchor_ids=[], fresh_boundary_ids=ids,
                        boundary_source="cold_geometry", boundary_fit_points=points, boundary_tangents_rad=[0.]*3,
                        inferred_centers=[[x,0.] for x,y in points],
                        path=[[-.16,0.], *[[x,0.] for x,y in points]],
                        cone_estimates=[dict(cone_id=i, observation_count=1, unseen_s=0.) for i in ids])
        self.assertTrue(fitted_boundary_supported(decision, positions))
        self.assertFalse(fitted_boundary_supported(dict(decision,ego_compensation=True), positions))
        self.assertFalse(fitted_boundary_supported(dict(decision,side_anchor_ids=[1],boundary_source="history"), positions))
        points.append([2.4,.6])
        ids.append(4)
        positions[4] = points[-1]
        decision["boundary_tangents_rad"].append(0.)
        decision["inferred_centers"].append([2.4,0.])
        decision["path"].append([2.4,0.])
        decision["cone_estimates"].append(dict(cone_id=4, observation_count=1, unseen_s=.02))
        decision["fresh_boundary_ids"] = ids[:-1]
        self.assertFalse(fitted_boundary_supported(decision, positions))

    def test_valid_command(self):
        row = driving_row()
        self.assertTrue(validate_decision(row, cruise_speed=.5))
        # Before speed/adaptive settings were logged, the only controller used 0.5 m/s.
        row["policy"]["speed_m_per_s"] = row["command"]["speed_m_per_s"] = 1.
        self.assertFalse(validate_decision(row, cruise_speed=1.))

    def test_fixed_speed_and_steering_use_supported_endpoint(self):
        # Four staggered cones support three gate midpoints on this short diagonal.
        row = driving_row()
        p = row["policy"]
        for cone_estimate, (x,y) in zip(p["cone_estimates"], ((.16,.84),(.16,-.36),(.48,-.12),(.48,1.08))):
            cone_estimate["xy"] = [x,y]
        p.update(path=[[-.16,0.],[.16,.24],[.32,.36],[.48,.48]], target=[.48,.48],
                 preferred_lookahead_m=1., lookahead_m=.8, cruise_speed_m_per_s=2., adaptive=False,
                 pursuit_curvature_per_m=1.5, target_speed_limit_m_per_s=math.sqrt(1/1.5),
                 lookahead_speed_limit_m_per_s=1.6, speed_m_per_s=math.sqrt(1/1.5), steering_rad=math.atan(.48))
        row["command"].update(speed_m_per_s=p["speed_m_per_s"], steering_rad=p["steering_rad"])
        self.assertTrue(validate_decision(row,2.))
        for key,value in (("lookahead_m",1.),("preferred_lookahead_m",.8),("target",[.32,.36]),
                          ("pursuit_curvature_per_m", .96),("target_speed_limit_m_per_s",2.),
                          ("lookahead_speed_limit_m_per_s",2.)):
            altered = deepcopy(row)
            altered["policy"][key] = value
            self.assertFalse(validate_decision(altered,2.), key)
        row["policy"]["speed_m_per_s"] = row["command"]["speed_m_per_s"] = 1.6
        self.assertFalse(validate_decision(row,2.))

    def test_short_straight_endpoint_reduces_fixed_speed(self):
        row = driving_row()
        p = row["policy"]
        for cone_estimate in p["cone_estimates"]:
            cone_estimate["xy"][0] = .20 if cone_estimate["xy"][0] == .3 else .64
        p.update(path=[[-.16,0.],[.20,0.],[.42,0.],[.64,0.]], target=[.64,0.],
                 preferred_lookahead_m=1., lookahead_m=.8, lookahead_speed_limit_m_per_s=.4,
                 pursuit_curvature_per_m=0., target_speed_limit_m_per_s=math.sqrt(1000.), speed_m_per_s=.4)
        row["command"]["speed_m_per_s"] = .4
        self.assertTrue(validate_decision(row, cruise_speed=.5))
        # Erasing the new schema marker cannot legitimize a short historical target.
        del p["preferred_lookahead_m"]
        self.assertFalse(validate_decision(row, cruise_speed=.5))

    def test_endpoint_cannot_replace_an_available_preferred_target(self):
        row = driving_row()
        p = row["policy"]
        p.update(preferred_lookahead_m=1., lookahead_m=.96, target=[.8,0.],
                 lookahead_speed_limit_m_per_s=.48, pursuit_curvature_per_m=0.,
                 target_speed_limit_m_per_s=math.sqrt(1000.), speed_m_per_s=.48)
        row["command"]["speed_m_per_s"] = .48
        self.assertFalse(validate_decision(row, cruise_speed=.5))

    def test_short_target_still_requires_progress_beyond_first_gate(self):
        row = driving_row()
        p = row["policy"]
        for cone_estimate in p["cone_estimates"]:
            cone_estimate["xy"][0] = .20 if cone_estimate["xy"][0] == .3 else .52
        p.update(path=[[-.16,0.],[.20,0.],[.36,0.],[.52,0.]], target=[.52,0.],
                 preferred_lookahead_m=1., lookahead_m=.68, lookahead_speed_limit_m_per_s=.34,
                 pursuit_curvature_per_m=0., target_speed_limit_m_per_s=math.sqrt(1000.), speed_m_per_s=.34)
        row["command"]["speed_m_per_s"] = .34
        self.assertFalse(validate_decision(row, cruise_speed=.5))

    def test_wide_gate_recovery_needs_open_gates_and_path(self):
        for width, obstacle in ((1.90, (.30, .35)), (1.20, (-.10, .08))):
            with self.subTest(width=width, obstacle=obstacle):
                row = driving_row()
                decision = row["policy"]
                decision.update(wide_gate_recovery=True, relaxed_gate_width=True)
                for cone_estimate in decision["cone_estimates"]:
                    cone_estimate["xy"][1] *= width / 1.20
                self.assertTrue(validate_decision(row, cruise_speed=.5))
                decision["cone_estimates"].append(dict(cone_id=5, xy=list(obstacle), covariance=[[.001,0.],[0.,.001]]))
                self.assertFalse(validate_decision(row, cruise_speed=.5))

    def test_tampered_geometry_control_or_covariance(self):
        for key in ("steering","midpoint","target","missing","duplicate","covariance","nan","stop"):
            with self.subTest(key=key):
                r=driving_row()
                if key=="steering":
                    r["command"]["steering_rad"] = r["policy"]["steering_rad"] = .2
                if key=="midpoint":
                    r["policy"]["path"][1][0] += .08
                if key=="target":
                    r["policy"]["target"]=[.64,.6]
                if key=="missing":
                    r["policy"]["gate_cone_ids"][1][1]=99
                if key=="duplicate":
                    r["policy"]["cone_estimates"].append(deepcopy(r["policy"]["cone_estimates"][0]))
                if key=="covariance":
                    r["policy"]["cone_estimates"][0]["covariance"]=[[.01,.05],[.05,.01]]
                if key=="nan":
                    r["policy"]["cone_estimates"][0]["xy"][1] = float("nan")
                if key=="stop":
                    r["detector_matched"]=False
                self.assertFalse(validate_decision(r, cruise_speed=.5))

    def test_stop_and_interlock(self):
        r=driving_row()
        r["command"]=dict(speed_m_per_s=0.,steering_rad=0.)
        r["detector_matched"]=False
        self.assertTrue(validate_decision(r, cruise_speed=.5))
        r["policy"].update(speed_m_per_s=0.,steering_rad=0.,state="stopped",target=None,gate_cone_ids=[],path=[])
        self.assertTrue(validate_decision(r, cruise_speed=.5))
        r["vo"]["valid"]=True
        r["detector_matched"]=True
        self.assertTrue(validate_decision(r, cruise_speed=.5))
        r["command"]["steering_rad"]=.02
        self.assertFalse(validate_decision(r, cruise_speed=.5))

    def test_stale_delivered_input_interlock(self):
        row = driving_row()
        row["input_fresh"] = False
        self.assertFalse(validate_decision(row, cruise_speed=.5))
        row["command"] = dict(speed_m_per_s=0.,steering_rad=0.)
        self.assertTrue(validate_decision(row, cruise_speed=.5))

    def test_recovery_inhibit_and_acceleration_limit_apply_after_planning(self):
        r=driving_row()
        r["recovery"]=dict(state="handling",floor={"grounded":False},speed_cap_m_per_s=None)
        self.assertFalse(validate_decision(r, cruise_speed=.5))
        r["command"]=dict(speed_m_per_s=0.,steering_rad=0.)
        self.assertTrue(validate_decision(r, cruise_speed=.5))
        r["recovery"].update(state="ramping",floor={"grounded":True},speed_cap_m_per_s=.2)
        r["command"].update(speed_m_per_s=.2,steering_rad=r["policy"]["steering_rad"])
        self.assertTrue(validate_decision(r, cruise_speed=.5))
        r["command"]["speed_m_per_s"]=.3
        self.assertFalse(validate_decision(r, cruise_speed=.5))


if __name__ == "__main__":
    unittest.main()
