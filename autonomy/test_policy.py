# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import math
import unittest

import numpy as np

from policy import Policy, Track, associate, delaunay, predict, select_path, single_boundary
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
        # Greedy nearest choice of track 1 for observation 0 would lose a pair.
        tracks = [(np.array([0.,0.]),np.eye(2)*.015),(np.array([.24,0.]),np.eye(2)*.015)]
        obs = [(np.array([.10,0.]),np.eye(2)*.005),(np.array([-.14,0.]),np.eye(2)*.005)]
        self.assertEqual(set(associate(tracks,obs)), {(0,1),(1,0)})
        self.assertEqual(associate(tracks[:1],[(np.array([.31,0.]),np.eye(2)*1.)]), [])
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
            p = Policy()
            pts=corridor(radius)
            reply=p.step((0.,0.,0.),pts)
            self.assertEqual(reply["speed_m_s"],.5,reply)
            self.assertGreaterEqual(len(reply["path"]),3)
            self.assertGreater(reply["candidate_paths"],0)
            if sign:
                self.assertGreater(reply["steering_rad"]*sign,.01)
            else:
                self.assertAlmostEqual(reply["steering_rad"],0.,places=7)
            self.assertEqual(reply["path"][0],[-.16,0.])

    def test_odometry_preserves_ids_then_stops_and_recovers(self):
        p=Policy()
        obs=np.asarray(corridor())
        first=p.step((0.,0.,0.),obs)
        ids={r["id"] for r in first["tracks"]}
        second=p.step((.05,0.,0.),obs-(.05,0.))
        self.assertEqual({r["id"] for r in second["tracks"]},ids)
        self.assertEqual(second["matched_observations"],len(obs))
        for _ in range(10):
            lost=p.step((.05,0.,0.),[],dt=.1)
        self.assertEqual(lost["speed_m_s"],0.)
        self.assertEqual(p.step((0.,0.,0.),obs)["speed_m_s"],.5)
        self.assertEqual(p.step(None,obs)["speed_m_s"],0.)
        self.assertEqual(p.step((0.,0.,0.),obs)["speed_m_s"],.5)

    def test_single_side_and_end_stop(self):
        p=Policy()
        self.assertEqual(p.step((0.,0.,0.),[(x,.6) for x in (1.,1.5,2.,2.5)])["speed_m_s"],0.)
        self.assertEqual(p.step((0.,0.,0.),[])["speed_m_s"],0.)

    def test_isolated_near_root_does_not_hide_supported_corridor(self):
        # Rounded ego estimates from the stopped frame, independent of its
        # surveyed course or global pose. A new near return breaks the first
        # triangles, leaving the next connected series of gates at x~1 m.
        points = [(.51,.61),(.02,.57),(-.52,-.59),(-.01,-.59),(1.03,.69),
                  (.45,-.56),(1.47,.82),(.95,-.50),(1.42,-.41),(1.93,-.29),
                  (1.97,.98),(2.42,-.12),(2.43,1.16),(2.86,1.39),(.35,.274)]
        tracks = [Track(i,np.array(pos),np.eye(2)*.001) for i,pos in enumerate(points,1)]
        path, gates, _ = select_path(tracks,np.empty((0,2)))
        self.assertGreaterEqual(len(gates),3)
        self.assertGreater(path[1][0],.8)
        # The same turn cannot be entered by jumping past a cone directly
        # between the rear axle and the distant gate.
        tracks.append(Track(16,np.array([.55,.04]),np.eye(2)*.001))
        self.assertFalse(select_path(tracks,np.empty((0,2)))[0])


    def test_outer_boundary_requires_real_anchors_and_expires(self):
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
                r = dict(policy=d,command={k:d[k] for k in ("speed_m_s","steering_rad")},
                         detector_matched=True,simulation_time_s=i*.5,vo=dict(valid=True,delta=[0,0,0]))
                self.assertTrue(validate_decision(r))
                rows.append(r)
            self.assertEqual(rows[0]["policy"]["path_mode"],"bilateral_delaunay")
            self.assertEqual(rows[16]["policy"]["path_mode"],"single_boundary")
            self.assertEqual(rows[16]["policy"]["boundary_side"],"right" if side<0 else "left")
            self.assertEqual(rows[-1]["policy"]["state"],"stopped")
            self.assertTrue(validate_boundary_history(rows))
            self.assertFalse(validate_boundary_history(rows[15:]))
            r = rows[16]
            r["policy"]["inferred_centers"][0][0] += .08
            self.assertFalse(validate_decision(r))
            r["policy"]["since_bilateral_m"] = .10
            self.assertFalse(validate_boundary_history(rows))

    def test_no_ambiguous_or_sparse_one_sided_continuation(self):
        tracks = []
        anchors = {}
        for side,radius in ((1,-3.0),(-1,3.0)):
            anchors[len(tracks)+1]=side
            for s in (.25,.9,1.56,2.3,3.05):
                h=s/radius
                xy = np.array([(radius-side*.6)*math.sin(h),radius-(radius-side*.6)*math.cos(h)])
                tracks.append(Track(len(tracks)+1,xy,np.eye(2)*.001,hits=4))
        first = tracks[:5]
        self.assertIsNotNone(single_boundary(first,anchors))
        self.assertIsNone(single_boundary(tracks,anchors))
        self.assertIsNone(single_boundary(first[:2],anchors))
        self.assertIsNone(single_boundary(first,{}))
        for t in first:
            t.unseen=.5
        self.assertIsNone(single_boundary(first,anchors))


if __name__=="__main__":
    unittest.main()
