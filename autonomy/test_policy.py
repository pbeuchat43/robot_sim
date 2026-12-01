# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
from copy import deepcopy
import json
import math
import unittest

import numpy as np

from policy import Policy, ConeEstimate, associate, delaunay, predict, pursuit, select_path, single_boundary
from verify_policy import validate_boundary_history, validate_decision


def corridor(radius=None):
    points = []
    for side_y, stagger in ((.60, 0.), (-.60, .18)):
        for s in np.arange(1., 5., .5) + stagger:
            if radius is None:
                points.append((s, side_y))
            else:
                heading = s/radius
                points.append(((radius-side_y)*math.sin(heading), radius-(radius-side_y)*math.cos(heading)))
    return points


class PolicyTests(unittest.TestCase):
    def test_inverse_se2_prediction_and_yaw_uncertainty(self):
        z, p = predict(np.array([2., 1.]), np.diag([.01,.02]), (1., 0., math.pi/2), np.diag([0.,0.,.04]))
        np.testing.assert_allclose(z, [1., -1.], atol=1e-12)
        np.testing.assert_allclose(p, [[.06, .04], [.04, .05]], atol=1e-12)

    def test_assignment_maximizes_pairs_within_both_gates(self):
        # Greedy nearest choice of cone estimate 1 for observation 0 would lose a pair.
        cone_estimates = [(np.array([0.,0.]),np.eye(2)*.015),(np.array([.24,0.]),np.eye(2)*.015)]
        obs = [(np.array([.10,0.]),np.eye(2)*.005),(np.array([-.14,0.]),np.eye(2)*.005)]
        self.assertEqual(set(associate(cone_estimates,obs)), {(0,1),(1,0)})
        self.assertEqual(associate(cone_estimates[:1],[(np.array([.31,0.]),np.eye(2)*1.)]), [])
        self.assertEqual(associate([(np.zeros(2),np.eye(2)*1e-5)],[(np.array([.1,0]),np.eye(2)*1e-5)]), [])

    def test_delaunay_square_and_collinear(self):
        self.assertEqual(len(delaunay(np.array([(0,0),(1,0),(1,1),(0,1)],dtype=float))), 2)
        self.assertEqual(delaunay(np.array([(0,0),(1,0),(2,0),(3,0)],dtype=float)), [])
        pts = np.asarray(corridor(6.))
        tris = delaunay(pts)
        self.assertGreater(len(tris), 15)
        for a,b,c in tris:
            rows = 2*(pts[[b,c]]-pts[a])
            center = np.linalg.solve(rows,(pts[[b,c]]**2).sum(axis=1)-(pts[a]**2).sum())
            radius = np.linalg.norm(pts[a]-center)
            self.assertTrue(np.all(np.linalg.norm(pts-center,axis=1) >= radius-1e-8))

    def test_straight_and_curved_have_signed_steering_and_speed(self):
        for radius, sign in ((None,0),(4.,1),(-4.,-1)):
            p = Policy(speed_m_per_s=.5)
            pts=corridor(radius)
            reply=p.step((0.,0.,0.),pts)
            self.assertEqual(reply["speed_m_per_s"],.5,reply)
            self.assertGreaterEqual(len(reply["path"]),3)
            self.assertGreater(reply["best_path_update_count"],0)
            if sign:
                self.assertGreater(reply["steering_rad"]*sign,.01)
            else:
                self.assertAlmostEqual(reply["steering_rad"],0.,places=7)
            self.assertEqual(reply["path"][0],[-.16,0.])

    def test_odometry_preserves_ids_then_stops_and_recovers(self):
        p=Policy(speed_m_per_s=.5)
        obs=np.asarray(corridor())
        first=p.step((0.,0.,0.),obs)
        ids={r["cone_id"] for r in first["cone_estimates"]}
        second=p.step((.05,0.,0.),obs-(.05,0.))
        self.assertEqual({r["cone_id"] for r in second["cone_estimates"]},ids)
        self.assertEqual(second["matched_observation_count"],len(obs))
        for _ in range(10):
            lost=p.step((.05,0.,0.),[],dt=.1)
        self.assertEqual(lost["speed_m_per_s"],0.)
        self.assertEqual(p.step((0.,0.,0.),obs)["speed_m_per_s"],.5)
        self.assertEqual(p.step(None,obs)["speed_m_per_s"],0.)
        self.assertEqual(p.step((0.,0.,0.),obs)["speed_m_per_s"],.5)

    def test_single_side_and_end_stop(self):
        p=Policy()
        self.assertEqual(p.step((0.,0.,0.),[(x,.6) for x in (1.,1.5,2.,2.5)])["speed_m_per_s"],0.)
        self.assertEqual(p.step((0.,0.,0.),[])["speed_m_per_s"],0.)

    def test_stationary_restart_on_either_side_of_an_irregular_row(self):
        # Signed offsets are measured from the row. An offset on the far side
        # would send the car through the line of cones.
        for sign in (-1, 1):
            policy = Policy()
            observations = [(x, sign*y) for x, y in
                            ((.45,.78), (1.,.79), (1.55,.98), (2.11,.80), (2.70,.81), (3.28,.79))]
            for _ in range(6):
                result = policy.step((0.,0.,0.), observations)
            self.assertEqual(result["path_mode"], "single_boundary")
            self.assertEqual(result["boundary_side"], "left" if sign>0 else "right")
            self.assertAlmostEqual(sign*result["target"][1], .20, delta=.08)
            for _ in range(10):
                result = policy.step((0.,0.,0.), [])
            self.assertEqual(result["speed_m_per_s"], 0.)

    def test_width_modes_and_manual_restart(self):
        left = [(x,.8) for x in np.arange(.40,4.,.55)]
        right = [(x,-.8) for x in np.arange(.52,4.,.86)]
        for mode, expected_y in (("fixed",.20), ("remembered",0.)):
            def observe(policy, points, frames):
                for _ in range(frames):
                    result = policy.step((0.,0.,0.),points)
                return result
            policy = Policy(offset_mode=mode)
            self.assertEqual(observe(policy, left+right, 15)["path_mode"], "bilateral_delaunay")
            one_row = observe(policy, left, 40)
            self.assertEqual(one_row["path_mode"], "single_boundary")
            self.assertAlmostEqual(one_row["target"][1], expected_y, delta=.065)
            reacquired = observe(policy, left+right, 5)
            self.assertEqual(reacquired["path_mode"], "bilateral_delaunay")
            self.assertAlmostEqual(reacquired["target"][1], 0., delta=.065)
            fresh_start = observe(Policy(offset_mode=mode), left, 6)
            self.assertAlmostEqual(fresh_start["target"][1], .20, delta=.065)

    def test_single_row_restart_requires_observed_boundary_support(self):
        # A pair can be a gate or part of either boundary. Seeing the same
        # pair repeatedly does not resolve its geometry.
        for observations in ([(.6,.8), (1.45,.8)], [(.6, .8)], []):
            policy = Policy()
            for _ in range(7):
                result = policy.step((0.,0.,0.), observations)
                self.assertIsNone(result["target"])
                self.assertEqual(result["speed_m_per_s"], 0.)

    def test_isolated_near_root_does_not_hide_supported_corridor(self):
        # Rounded ego estimates from the stopped frame, independent of its
        # surveyed course or global pose. A new near return breaks the first
        # triangles, leaving the next connected series of gates at x~1 m.
        points = [(.51,.61),(.02,.57),(-.52,-.59),(-.01,-.59),(1.03,.69),
                  (.45,-.56),(1.47,.82),(.95,-.50),(1.42,-.41),(1.93,-.29),
                  (1.97,.98),(2.42,-.12),(2.43,1.16),(2.86,1.39),(.35,.274)]
        cone_estimates = [ConeEstimate(i,np.array(pos),np.eye(2)*.001) for i,pos in enumerate(points,1)]
        path, gates, _ = select_path(cone_estimates,np.empty((0,2)))
        self.assertGreaterEqual(len(gates),3)
        # Width is continuously scored, so a supported nearer gate may now
        # connect to the same distant series. Check forward reach and target.
        self.assertGreater(path[-1][0],2.)
        self.assertGreater(pursuit(path)[1][0],.75)
        # The same turn cannot be entered by jumping past a cone directly
        # between the rear axle and the distant gate.
        cone_estimates.append(ConeEstimate(16,np.array([.55,.04]),np.eye(2)*.001))
        self.assertFalse(select_path(cone_estimates,np.empty((0,2)))[0])


    def test_visible_boundary_persists_beyond_thirty_seconds_and_commands_verify(self):
        for radius in (2.8,-2.8):
            def boundary(side):
                result = []
                for station in np.arange(.2 if side>0 else -.1,4.,.62):
                    h = station/radius
                    result.append(((radius-side*.6)*math.sin(h),radius-(radius-side*.6)*math.cos(h)))
                return result
            side = -1 if radius>0 else 1
            outer = boundary(side)
            self.assertEqual(Policy().step((0,0,0),outer)["state"],"stopped")
            p = Policy()
            observations = [outer+boundary(-side)]+[outer]*65
            rows = []
            for i,points in enumerate(observations):
                d = p.step((0,0,0),points,.5)
                r = dict(policy=d,command={k:d[k] for k in ("speed_m_per_s","steering_rad")},
                         detector_matched=True,simulation_time_s=i*.5,vo=dict(valid=True,delta=[0,0,0]))
                self.assertTrue(validate_decision(r))
                rows.append(r)
            self.assertEqual(rows[0]["policy"]["path_mode"],"bilateral_delaunay")
            self.assertEqual(rows[16]["policy"]["path_mode"],"single_boundary")
            self.assertEqual(rows[16]["policy"]["boundary_side"],"right" if side<0 else "left")
            self.assertEqual(rows[-1]["policy"]["path_mode"],"single_boundary")
            self.assertTrue(validate_boundary_history(rows))
            json.dumps(rows,allow_nan=False)
            changed = deepcopy(rows[16])
            changed["policy"]["inferred_centers"][0][0] += .08
            self.assertFalse(validate_decision(changed))
            changed = deepcopy(rows[16])
            changed["policy"]["boundary_tangents_rad"][0] += .10
            self.assertFalse(validate_decision(changed))
            tampered = deepcopy(rows)
            tampered[16]["policy"]["side_anchor_ids"] = []
            self.assertFalse(validate_boundary_history(tampered))
            tampered = deepcopy(rows)
            tampered[16]["policy"]["remembered_width_m"] += .20
            self.assertFalse(validate_boundary_history(tampered))

    def test_no_ambiguous_or_sparse_one_sided_continuation(self):
        cone_estimates = []
        anchors = {}
        for side,radius in ((1,-3.0),(-1,3.0)):
            anchors[len(cone_estimates)+1]=side
            for s in (.25,.9,1.56,2.3,3.05):
                h=s/radius
                xy = np.array([(radius-side*.6)*math.sin(h),radius-(radius-side*.6)*math.cos(h)])
                cone_estimates.append(ConeEstimate(len(cone_estimates)+1,xy,np.eye(2)*.001,observation_count=4))
        first = cone_estimates[:5]
        self.assertIsNotNone(single_boundary(first,anchors))
        self.assertIsNone(single_boundary(cone_estimates,anchors))
        self.assertIsNone(single_boundary(first[:2],anchors))
        self.assertIsNone(single_boundary(first,{}))
        for t in first:
            t.unseen=.5
        self.assertIsNone(single_boundary(first,anchors))


if __name__=="__main__":
    unittest.main()
