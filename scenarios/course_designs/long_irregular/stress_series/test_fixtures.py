import math
import unittest

import numpy as np
from scipy.spatial import cKDTree

import fixtures
from shuttle import RowClearance, ShuttleProgress, gap_points


class MatchedFixtures(unittest.TestCase):
    def test_missing_curved_boundary_and_chord_differ(self):
        curve=[[0.,0.],[1.,1.],[2.,0.]]
        a=dict(xy=[0.,.1],nominal=curve[0],station_m=0.)
        b=dict(xy=[2.,-.1],nominal=curve[-1],station_m=2.*math.sqrt(2.))
        physical=gap_points(a,b,curve)
        np.testing.assert_allclose(physical,[[0.,.1],[1.,1.],[2.,-.1]])
        pos=np.array([[1.,0.]])
        direction=np.array([[1.,0.]])
        self.assertEqual(RowClearance([physical[[0,2]]]).wall_distances(pos,direction)[0],0.)
        self.assertGreater(RowClearance([physical]).wall_distances(pos,direction)[0],.3)

    def test_quantiles_and_single_gap_variable(self):
        for key in fixtures.PREFIX:
            course=fixtures.archive(key)
            mid=course['placements']['j08']
            master={c['source_index']:c for c in mid['cones']}
            for level,amp in fixtures.JITTER.items():
                scene=course['placements'][level]
                current={c['source_index']:c for c in scene['cones']}
                xy=np.array([c['xy'] for c in current.values()])
                self.assertGreater(cKDTree(xy).query(xy,k=2)[0][:,1].min(),.085)
                self.assertEqual(set(current), set(master)-set(scene['placement']['expanded_gap']['removed_source_indices']))
                for i,c in current.items():
                    self.assertAlmostEqual(c['jitter_m']/amp,master[i]['jitter_m']/.08)
                    self.assertEqual(c['knock_m'],master[i]['knock_m'])
                    self.assertEqual(c['nominal'],master[i]['nominal'])
                    if level in fixtures.TARGET:
                        self.assertEqual(c['xy'],master[i]['xy'])
                if level in fixtures.TARGET:
                    self.assertGreaterEqual(scene['placement']['expanded_gap']['gap_m'],fixtures.TARGET[level])

    def test_real_complementary_turns_and_shortcut(self):
        g=fixtures.archive('shuttle')['geometry']
        points=np.array(g['paths']['shuttle'])
        for route in (points,points[::-1]):
            progress=ShuttleProgress(g)
            for a,b in zip(route[:-1:4],route[1::4]):
                heading=math.atan2(*(b-a)[::-1])
                center=a+.16*np.array([math.cos(heading),math.sin(heading)])
                progress.update(*center,heading)
            self.assertTrue(progress.summary()['completed_round_trip'])
            self.assertEqual(progress.summary()['completed_turns'],2)
            self.assertTrue(all(v['entry_arm']!=v['exit_arm'] for v in progress.visits))
        progress=ShuttleProgress(g)
        mouth,axis=progress.ends['east']
        theta=math.atan2(axis[1],axis[0])
        for outward,heading in [(0,theta),(4,theta),(0,theta+math.pi)]:
            pos=mouth+outward*axis+.16*np.array([math.cos(heading),math.sin(heading)])
            progress.update(*pos,heading)
        self.assertFalse(progress.summary()['completed_round_trip'])
        self.assertEqual(progress.summary()['completed_turns'],0)


if __name__=='__main__':
    unittest.main()
