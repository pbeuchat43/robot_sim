# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import math
from types import SimpleNamespace as Data
import unittest

from inspect_stop_observations import associate,command_evidence


class StopObservations(unittest.TestCase):
    def test_wrap_deduplicate_and_reject_ambiguous_points(self):
        # At station 19 on a 20 m lap, a cone at station 1 is 2 m ahead.
        # Vehicle is yawed +90 deg, so its left and forward axes differ from world XY.
        course = Data(closed=True,length_m=20.,cones=[
            Data(id="L1",x=0.,y=1.,station_m=1.,side="left"),
            Data(id="R2",x=0.,y=2.,station_m=2.,side="right"),
            Data(id="L2",x=.06,y=2.,station_m=9.,side="left")])
        projection = Data(project=lambda x,y:(19.,0.))
        row = dict(sequence=10,truth_xy_yaw=[0,0,math.pi/2],
                   observations=[[1.02,0],[1.,0],[2.,-.03],[3.,0]])
        result = associate(row,course,projection)
        self.assertEqual(result["rejected"],{"duplicate":1,"ambiguous":1,"outside_radius":1})
        self.assertEqual([a["id"] for a in result["cones"]],["L1"])
        self.assertAlmostEqual(result["cones"][0]["residual_m"],0.)
        self.assertEqual(result["cones"][0]["delta_station_m"],2.)
        row.update(detector_matched=True,input_fresh=True,vo={"valid":True},
                   policy=dict(cone_estimates=[dict(cone_id=5,xy=[1,0],unseen_s=.1),dict(cone_id=7,xy=[3,0],unseen_s=0.)],
                               gate_cone_ids=[[5,7]],path_mode="bilateral_delaunay"))
        result = command_evidence(row,course,projection)
        self.assertEqual(result["cone_estimate_associations"][5]["survey_cone"]["id"],"L1")
        self.assertIsNone(result["cone_estimate_associations"][7]["survey_cone"])
