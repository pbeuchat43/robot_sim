# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
from copy import deepcopy
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS
import unittest

import numpy as np

from adapter import quantize_depth
from cone_track import BODY_RADIUS_M, Cone, HEIGHT_M, TIP_RADIUS_M
from cone_verifier import associate, ConeVerifier, nominal_body_depth, project_cone, surface_pixels


class ConeGeometry(unittest.TestCase):
    def setUp(self):
        self.cone = Cone("L03", "left", 1., 0.)
        # Optical right = world -Y, down = -Z, forward = +X.
        self.cam = NS(origin=np.array([0., 0., .04]),
                      rotation=np.array([[0.,0.,1.],[-1.,0.,0.],[0.,-1.,0.]]),
                      meta=dict(width=120, height=120, fx=300., fy=300., cx=59.5, cy=59.5))
        self.depth = nominal_body_depth(self.cam, self.cone, (0, 0, 120, 120)).astype("float32")

    def test_visible_blocked_and_clipped_truth(self):
        # The horizontal on-axis ray hits the front generator exactly at z=.04.
        radius = BODY_RADIUS_M + (.04-.002)*(TIP_RADIUS_M-BODY_RADIUS_M)/(HEIGHT_M-.002)
        self.assertAlmostEqual(self.depth[59, 59], 1.-radius, places=6)
        truth = project_cone(self.cam, self.cone, self.depth)
        self.assertEqual(truth["visibility"], "eligible")
        self.assertEqual(truth["body_pixels"], truth["visible_body_pixels"])
        obstacle = np.full(self.depth.shape, .5)
        self.assertEqual(project_cone(self.cam, self.cone, obstacle)["visibility"], "occluded_or_depth_inconsistent")
        self.assertEqual(project_cone(self.cam, Cone("R","right",1.,-.19), obstacle)["visibility"], "clipped")
        self.assertIsNone(project_cone(self.cam, Cone("R","right",-1.,0.), obstacle))

    def test_cone_surface_majority_checks_world_returns(self):
        bounds = [57, 57, 62, 62]
        self.assertEqual(surface_pixels(self.cam, self.cone, bounds, self.depth, [.1, 5.]), 25)
        farther = np.full(self.depth.shape, 2.)
        self.assertEqual(surface_pixels(self.cam, self.cone, bounds, farther, [.1, 5.]), 0)

    def test_class_independent_assignment_duplicate_and_ineligible(self):
        def truth(id_, left, visibility):
            return dict(id=id_, side="left", expected_label="blue_cone", bbox_xyxy=[left,0,left+10,10],
                        visible_body_pixels=20, visibility=visibility)
        def detection(x, label, score):
            return dict(label=label, score=score, bbox_xyxy=[x,0,x+10,10])
        expected = [truth("L1",0,"eligible"), truth("L2",20,"eligible"), truth("L3",40,"clipped")]
        boxes = [detection(0,"yellow_cone",.9), detection(1,"blue_cone",.98), detection(40,"blue_cone",.7)]
        associate(expected, boxes)
        self.assertEqual([b["outcome"] for b in boxes], ["wrong_label", "false_positive", "matched_ineligible"])
        self.assertEqual([t["outcome"] for t in expected], ["wrong_label", "miss", "matched_ineligible"])
        self.assertEqual(expected[0]["detection_index"], 0)

    def test_empty_result_counts_misses_and_absent_result_separately(self):
        with TemporaryDirectory() as tmp:
            verifier = ConeVerifier({}, {}, 1, Path(tmp))
            verifier.cones = {self.cone.id:self.cone}
            for seq in (1,2):
                verifier.sources[seq] = self.cam, self.depth
                verifier.rows[seq].update(acquisition_ns=seq*10**9, published_ns=seq*10**9+1)
            verifier.rows[1]["result"] = dict(received_ns=10**9+3, source_age_ns=2, inference_ns=1, detections=[])
            verifier.summarize()
        self.assertEqual(verifier.data["by_side"]["left"]["miss"], 1)
        self.assertEqual(verifier.data["coverage"]["empty_sequences"], [1])
        self.assertEqual(verifier.data["coverage"]["missing_result_sequences"], [2])
        self.assertNotIn("outcome", verifier.rows[2]["projected_cones"][0])
        with self.assertRaisesRegex(ValueError, "missing source frames"):
            verifier.finish()

    def test_same_frame_background_depth_and_incorrect_source_xyz(self):
        # Correct box/ROI arithmetic can still place the estimate behind its cone.
        depth = self.depth.copy()
        depth[56:64,56:64] = 2.
        x, y = 59.5, 59.5
        frame = NS(meta=self.cam.meta, depth_mm=quantize_depth(depth), rendered_z=depth)
        box = NS(center=NS(position=NS(x=x,y=y)), size_x=19., size_y=22.)
        det = NS(results=[NS(hypothesis=NS(class_id="blue_cone", score=.8))], bbox=box)
        spatial = NS(valid=True, position=NS(x=0.,y=0.,z=2.), roi_pixels=16, valid_pixels=16)
        result = NS(capture=NS(sequence=1), started_ns=11, completed_ns=12, source_age_ns=2, max_frame_age_ns=20,
                    score_threshold=.5, roi_fraction=.2, inference_ns=1, min_depth_m=.1, max_depth_m=5.,
                    detections=NS(detections=[det]), spatial=[spatial])
        with TemporaryDirectory() as tmp:
            v = ConeVerifier({}, {}, 1, Path(tmp))
            v.cones = {self.cone.id:self.cone}
            v.sources[1] = self.cam, depth
            v.rows[1].update(acquisition_ns=10, published_ns=11)
            v.receive_cones(frame, result, 13)
            v.summarize()
            found = v.rows[1]["result"]["detections"][0]
            self.assertEqual(found["outcome"], "correct")
            self.assertEqual(found["detector_z_m"], 2.)
            self.assertEqual(found["depth_association"], "background_or_mixed")
            self.assertGreater(found["cone_center_error_m"], .99)
            bad = deepcopy(result)
            bad.spatial[0].position.z = 1.8
            with self.assertRaisesRegex(ValueError, "same-frame decoded depth"):
                v.receive_cones(frame, bad, 13)


if __name__ == "__main__":
    unittest.main()
