# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
from copy import deepcopy
import unittest

from verify_policy import validate_decision


def driving_row():
    path = [[-.16,0.],[.3,0.],[.8,0.],[1.3,0.]]
    tracks = [dict(id=i+1,xy=[x,y],covariance=[[.001,.0001],[.0001,.001]])
              for i,(x,y) in enumerate(((.3,.6),(.3,-.6),(1.3,-.6),(1.3,.6)))]
    return dict(vo={"valid":True}, detector_matched=True,
                command=dict(speed_m_s=.5,steering_rad=0.),
                policy=dict(speed_m_s=.5,steering_rad=0.,state="driving",tracks=tracks,path=path,
                            gate_track_ids=[[1,2],[1,3],[3,4]],target=[.84,0.],candidate_paths=1))


class VerifyPolicy(unittest.TestCase):
    def test_valid_command(self):
        self.assertTrue(validate_decision(driving_row()))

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
                    r["policy"]["gate_track_ids"][1][1]=99
                if key=="duplicate":
                    r["policy"]["tracks"].append(deepcopy(r["policy"]["tracks"][0]))
                if key=="covariance":
                    r["policy"]["tracks"][0]["covariance"]=[[.01,.05],[.05,.01]]
                if key=="nan":
                    r["policy"]["tracks"][0]["xy"][1] = float("nan")
                if key=="stop":
                    r["detector_matched"]=False
                self.assertFalse(validate_decision(r))

    def test_stop_and_interlock(self):
        r=driving_row()
        r["command"]=dict(speed_m_s=0.,steering_rad=0.)
        r["detector_matched"]=False
        self.assertTrue(validate_decision(r))
        r["policy"].update(speed_m_s=0.,steering_rad=0.,state="stopped",target=None,gate_track_ids=[],path=[])
        self.assertTrue(validate_decision(r))
        r["vo"]["valid"]=True
        r["detector_matched"]=True
        self.assertTrue(validate_decision(r))
        r["command"]["steering_rad"]=.02
        self.assertFalse(validate_decision(r))

    def test_stale_delivered_input_interlock(self):
        row = driving_row()
        row["input_fresh"] = False
        self.assertFalse(validate_decision(row))
        row["command"] = dict(speed_m_s=0.,steering_rad=0.)
        self.assertTrue(validate_decision(row))


if __name__ == "__main__":
    unittest.main()
