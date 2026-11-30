# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import math
import unittest

import numpy as np

from policy import Policy, path_preview, pursuit


def track(radius=None):
    points = []
    for y,start in ((.6,.3),(-.6,.46)):
        for s in np.arange(start,5.,.57):
            if radius is None:
                points.append((s,y))
            else:
                a=s/radius
                points.append(((radius-y)*math.sin(a),radius-(radius-y)*math.cos(a)))
    return points


class AdaptiveSpeed(unittest.TestCase):
    def test_preview_curvature_resamples_polyline(self):
        straight = [[-.16,0.],[.02,0.],[.7,0.],[3.2,0.]]
        self.assertAlmostEqual(path_preview(straight)[1],0.)
        for radius in (-2.5,2.5):
            s=np.linspace(0,3.5,241)
            arc=np.column_stack((radius*np.sin(s/radius)-.16,radius*(1.-np.cos(s/radius))))
            length,curvature=path_preview(arc)
            self.assertAlmostEqual(length,3.5,places=3)
            self.assertAlmostEqual(curvature,.4,places=3)

    def test_fixed_speed_retains_one_metre_lookahead(self):
        for speed in (.5,1.5,3.):
            r=Policy(speed_m_s=speed).step((0,0,0),track(2.8))
            self.assertEqual(r["speed_m_s"],speed)
            self.assertEqual(r["lookahead_m"],1.)
            self.assertFalse(r["adaptive"])

    def test_adaptive_uses_motion_preview_and_brakes_for_both_turns(self):
        dt=.10
        for radius in (2.8,-2.8):
            # Give matched simulated ego observations and a previously moving base.
            straight=Policy(speed_m_s=3.,adaptive=True).step((.23,0,0),track(),dt=dt)
            bend=Policy(speed_m_s=3.,adaptive=True).step((.23,0,0),track(radius),dt=dt)
            self.assertAlmostEqual(bend["vo_speed_m_s"],2.3)
            self.assertEqual(bend["lookahead_m"],1.6)
            self.assertEqual(bend["state"],"driving")
            self.assertLess(bend["speed_m_s"],straight["speed_m_s"]-.4)
            self.assertAlmostEqual(math.dist([-.16,0],bend["target"]),bend["lookahead_m"])
            self.assertAlmostEqual(bend["speed_m_s"],bend["curve_speed_limit_m_s"])
            self.assertGreater(bend["steering_rad"]*radius,0.)
        ramp=Policy(3.,True).step((0,0,0),track(),dt=.1)
        self.assertAlmostEqual(ramp["speed_m_s"],.15)
        self.assertEqual(ramp["lookahead_m"],.75)

    def test_short_path_and_safe_stop(self):
        path=[[-.16,0.],[.18,0.],[.69,0.]]
        self.assertIsNotNone(pursuit(path,.75)[1])
        self.assertIsNone(pursuit(path,1.)[1])
        for adaptive in (False,True):
            p=Policy(4.,adaptive)
            self.assertEqual(p.step(None,track())["speed_m_s"],0)
            self.assertEqual(p.step((0,0,0),[])["speed_m_s"],0)
        for speed in (0.,-1.,float("nan"),10.01):
            with self.assertRaises(ValueError):
                Policy(speed_m_s=speed)


if __name__=="__main__":
    unittest.main()
