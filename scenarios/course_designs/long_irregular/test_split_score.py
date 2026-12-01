"""Unit checks on truth scoring, independent from the driving policy."""
import math
import unittest

import numpy as np

import closed_loop as drive
from split_score import Scene, crosses_polyline, relative_branch


class SplitTruth(unittest.TestCase):
    def test_divider_has_finite_length(self):
        wall = [[1, -1], [1, 1]]
        self.assertTrue(crosses_polyline([[0, 0], [2, 0]], wall))
        self.assertTrue(crosses_polyline([[0, 1], [2, 1]], wall))
        self.assertTrue(crosses_polyline([[1, .5], [1, 2]], wall))
        self.assertFalse(crosses_polyline([[0, 2], [2, 2]], wall))

    def test_mirrored_offsets_row_width_and_gate_matching(self):
        for orientation, hand in [('authored', 1), ('mirrored', -1)]:
            with self.subTest(orientation=orientation):
                scene = Scene('clean', orientation)
                pose = scene.spawn(28., .4 * hand)
                centers = np.array([[pose.x, pose.y]])
                directions = drive.unit_vector([pose.yaw])
                station, offset, margin = scene.branch_samples(centers,directions)
                self.assertAlmostEqual(station[0], 28., places=2)
                self.assertGreater(hand * offset[0], .35)
                self.assertGreater(hand * margin[0], .20)
                self.assertEqual(relative_branch('upper', hand), 'left' if hand == 1 else 'right')
                self.assertAlmostEqual(scene.width_at(28., 'upper'), 1., delta=.02)
                endpoints = [row[np.argmin(np.linalg.norm(row-centers[0],axis=1))]
                             for row in (scene.rows['left outer'],scene.rows['right outer'],scene.divider)]
                c,s = math.cos(pose.yaw),math.sin(pose.yaw)
                local=(np.array(endpoints)-centers[0])@[[c,-s],[s,c]]
                gates=dict(cone_estimates=[dict(cone_id=i,xy=xy) for i,xy in enumerate(local)],
                           gate_cone_ids=[(0,1),(0,2),(1,2)])
                outer,upper,lower = scene.gates(gates,pose)
                self.assertEqual(outer[2:], ('both_outer',True))
                self.assertEqual(upper[2:], ('upper',False))
                self.assertEqual(lower[2:], ('lower',False))
                gates['cone_estimates'][0]['xy'] = local[0]+[.25,.25]
                self.assertEqual(scene.gates(gates,pose)[0][2], 'unmatched')


if __name__ == '__main__':
    unittest.main()
