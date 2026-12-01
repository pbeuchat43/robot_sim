# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import unittest
from unittest.mock import patch

import numpy as np

import policy


class UnifiedGates(unittest.TestCase):
    def test_open_lane_can_be_wider_than_the_previous_two_metre_limit(self):
        for width in (2.7, 3.8):
            xs = np.arange(.32,4.5,.61)
            rows = [(x,width/2) for x in xs]+[(x+.21,-width/2) for x in xs]
            controller = policy.Policy(offset_mode='remembered')
            with patch.object(policy,'delaunay',wraps=policy.delaunay) as triangulate:
                reply = controller.step((0,0,0),rows)
            self.assertEqual(triangulate.call_count,1)
            self.assertEqual(reply['path_mode'],'bilateral_delaunay')
            self.assertAlmostEqual(reply['measured_width_m'],width,places=5)
            self.assertAlmostEqual(reply['steering_rad'],0.,places=5)

    def test_sparse_visible_divider_and_parallel_return_lane(self):
        # The inner row belongs to both adjacent passages. Two strong outer
        # rows alone would give a smoother, longer 2.8m gate across it.
        for mirror in (-1,1):
            xs = np.arange(.15,4.7,.52)
            home = [(x, mirror*.70) for x in xs]
            divider = [(x, -mirror*.70) for x in (.32,1.52,2.79,4.02)]
            returning = [(x+.18,-mirror*2.10) for x in xs]
            observations = home+divider+returning
            result = policy.Policy().step((0,0,0),observations)
            self.assertEqual(result['path_mode'],'bilateral_delaunay')
            self.assertLess(abs(result['target'][1]),.15)
            self.assertTrue(all(min(g)<=len(home)<max(g)<=len(home)+len(divider)
                                for g in result['gate_cone_ids']))

    def test_visible_return_on_curved_hairpin_is_not_an_entrance_row(self):
        import math

        for sign in (-1,1):
            points, labels = [], []
            for radius,stagger in ((1.55,.11),(.45,.30)):
                for x in np.arange(.1+stagger,2.2,.45):
                    points.append((x,sign*(radius-1)))
                    labels.append('approach')
                for angle in np.arange(0.,math.pi+.001,.38):
                    points.append((2.4+radius*math.sin(angle),sign*(-1+radius*math.cos(angle))))
                    labels.append('near arc' if angle<math.pi/2 else 'far arc')
                for x in np.arange(.15+stagger,2.31,.49):
                    points.append((x,sign*(-1-radius)))
                    labels.append('return')
            result = policy.Policy().step((0,0,0),points)
            self.assertEqual(result['path_mode'],'bilateral_delaunay')
            self.assertAlmostEqual(result['target'][1],0.,places=5)
            selected = {labels[i-1] for gate in result['gate_cone_ids'] for i in gate}
            self.assertEqual(selected,{'approach','near arc'})

    def test_outer_front_corner_can_hit_beyond_centerline_margin(self):
        import math
        from verify_policy import swept_body_clear

        # Place a cone at the turning front-right corner after 0.40 m of rear
        # axle travel. Its radial distance to that axle arc exceeds 0.25 m.
        steering = .42
        curvature = math.tan(steering)/.32
        angle = .40*curvature
        cos,sin = math.cos(angle),math.sin(angle)
        cone = (policy.REAR_X+sin/curvature+.44*cos+.145*sin,
                (1-cos)/curvature+.44*sin-.145*cos)
        radial_distance = abs(math.dist(cone,(policy.REAR_X,1/curvature))-1/curvature)
        self.assertGreater(radial_distance,.25)
        for turn,clear in ((steering,False),(0.,True)):
            self.assertEqual(policy.clear_pursuit_arc(turn,.50,np.array([cone])),clear)
            self.assertEqual(swept_body_clear(turn,.50,[cone]),clear)

    def test_independent_checker_rejects_provisional_endpoint_and_false_horizon(self):
        from copy import deepcopy
        from verify_policy import validate_decision

        observations = [(x,y) for x in (.38,1.12,1.87,2.61,3.35) for y in (-.70,.70)]
        driver = policy.Policy()
        for _ in range(2):
            result = driver.step((0,0,0),observations)
        row = dict(vo=dict(valid=True,delta=[0.,0.,0.]),detector_matched=True,policy=result,
                   command={k:result[k] for k in ('speed_m_per_s','steering_rad')})
        self.assertTrue(validate_decision(row))
        for changed in ('one_observation','horizon'):
            copy = deepcopy(row)
            result = copy['policy']
            if changed=='one_observation':
                endpoint = result['gate_cone_ids'][0][0]
                next(t for t in result['cone_estimates'] if t['cone_id']==endpoint)['observation_count']=1
            else:
                result['footprint_sweep_m']+=.1
            self.assertFalse(validate_decision(copy))

    def test_occluded_divider_ends_before_a_spurious_far_outer_gate(self):
        from verify_policy import unified_path_clear

        # Rounded ego estimates at capture 2 of the regular fork. No survey
        # information enters the planner. Cone estimates 6 and 3 form the divider;
        # id 12 is on the opposite outer row, beyond a gap in that divider.
        points = [(3.461,.579),(2.652,.672),(2.411,-.243),(1.785,.795),
                  (4.302,.431),(1.820,-.215),(1.512,-1.147),(2.056,-1.196),
                  (.972,.803),(2.555,-1.296),(3.679,-1.464),(3.112,-1.389),
                  (4.219,-1.575)]
        archived_gates = [(9,6),(4,6),(4,3),(2,3),(1,3),(1,12)]
        previous_hash = '25366060b7d3b63611d11fb69eee00fd17c697af1b39583ec5636aa48f779fb9'
        for sign in (-1,1):
            local = [(x,y*sign) for x,y in points]
            planner = policy.Policy()
            planner.step((0,0,0),local)
            decision = planner.step((0,0,0),local)
            self.assertEqual(decision['path_mode'],'bilateral_delaunay')
            self.assertGreater(decision['target'][1]*sign,.1)
            self.assertTrue(all({3,6}.intersection(pair) for pair in decision['gate_cone_ids']))
            old_path = [[policy.REAR_X,0.]]+[np.mean([local[a-1],local[b-1]],axis=0).tolist()
                                              for a,b in archived_gates]
            self.assertTrue(unified_path_clear(old_path,archived_gates,decision['cone_estimates'],
                                               policy_sha256=previous_hash))
            self.assertFalse(unified_path_clear(old_path,archived_gates,decision['cone_estimates']))
