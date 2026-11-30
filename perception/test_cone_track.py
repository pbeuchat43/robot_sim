# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Verify measured cone dimensions, unpaired boundary surveys and the saved campus-camera route."""
import math
from pathlib import Path
import unittest

from cone_track import CONES, route_pose

try:
    from pxr import Usd, UsdGeom
except ImportError:
    Usd = None

ROOT = Path(__file__).resolve().parents[1]


class ConeFixtureTests(unittest.TestCase):
    def test_stagger_and_spacing_are_measured_on_each_boundary(self):
        angles = {}
        self.assertEqual(len({c.id for c in CONES}), len(CONES))
        for side, radius in (("left", 6.4), ("right", 7.6)):
            points = [c for c in CONES if c.side == side]
            self.assertEqual(len(points), 17)
            self.assertTrue(all(abs(math.hypot(c.x, 7 - c.y) - radius) < 1e-9 for c in points))
            angles[side] = [math.atan2(c.x, 7 - c.y) for c in points]
            arc_gaps = [radius * (b - a) for a, b in zip(angles[side], angles[side][1:])]
            self.assertTrue(all(.469 <= gap <= .531 for gap in arc_gaps))
        self.assertGreater(abs(angles["left"][0] - angles["right"][0]), .03)
        # A layout of aligned gates would have a near-zero opposing angle
        # difference for every member. Count offsets of at least 70 mm.
        unaligned = [a for a in angles["left"] if min(abs(a-b) for b in angles["right"]) * 7 > .07]
        self.assertGreater(len(unaligned), len(angles["left"]) // 2)

    @unittest.skipUnless(Usd, "requires OpenUSD")
    def test_mesh_reproduces_measured_diameters_and_height(self):
        stage = Usd.Stage.Open(str(ROOT / "models/blue_cone.usda"))
        self.assertEqual(UsdGeom.GetStageMetersPerUnit(stage), 1)
        points = UsdGeom.Mesh.Get(stage, "/BlueCone/Moulding").GetPointsAttr().Get()
        self.assertAlmostEqual(min(p[2] for p in points), 0)
        self.assertAlmostEqual(max(p[2] for p in points), .080)
        for z, diameter in ((.00105, .085), (.002, .070), (.080, .012)):
            radii = [math.hypot(x,y) for x,y,h in points if abs(h - z) < 1e-7]
            self.assertAlmostEqual(2 * max(radii), diameter, places=6)

    @unittest.skipUnless(Usd, "requires OpenUSD")
    def test_saved_scene_references_and_robot_camera(self):
        stage = Usd.Stage.Open(str(ROOT / "scenarios/blue_cone_track.usda"))
        self.assertFalse(stage.GetCompositionErrors())
        self.assertEqual((stage.GetTimeCodesPerSecond(), stage.GetStartTimeCode(), stage.GetEndTimeCode()),
                         (30, 0, 239))
        for cone in CONES:
            prim = stage.GetPrimAtPath("/World/Cones/" + cone.id)
            refs = prim.GetMetadata("references").GetAppliedItems()
            self.assertEqual([ref.assetPath for ref in refs], ["../models/blue_cone.usda"])
            self.assertTrue(prim.IsInstance())
            self.assertLess(math.dist(prim.GetAttribute("xformOp:translate").Get(), (cone.x, cone.y, 0)), 1e-9)
        robot = stage.GetPrimAtPath("/World/Robot")
        self.assertEqual(robot.GetMetadata("references").GetAppliedItems()[0].assetPath,
                         "../models/slash_campus.usda")
        camera = UsdGeom.Camera.Get(stage, "/World/Robot/front_camera_mount/front_camera_optical/Camera")
        self.assertTrue(camera)
        for seq in (1, 120, 240):
            xyz, yaw = route_pose(seq)
            origin = camera.ComputeLocalToWorldTransform(Usd.TimeCode(seq-1)).ExtractTranslation()
            expected = (xyz[0] - .08*math.cos(yaw), xyz[1] - .08*math.sin(yaw), .34)
            self.assertLess(math.dist(origin, expected), 1e-6)


if __name__ == "__main__":
    unittest.main()
