# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import math
from pathlib import Path
import unittest

try:
    from pxr import Gf, Usd, UsdGeom
except ImportError:
    Usd = None


@unittest.skipIf(Usd is None, "requires OpenUSD")
class FrontWheelAnimationTests(unittest.TestCase):
    def setUp(self):
        from front_wheels import FrontWheels

        self.stage = Usd.Stage.CreateInMemory()
        robot = UsdGeom.Xform.Define(self.stage, "/World/Robot")
        model = Path(__file__).resolve().parents[1] / "models" / "slash_campus.usda"
        robot.GetPrim().GetReferences().AddReference(str(model))
        self.rest = {name: self.matrix(name) for name in ("FrontLeft", "FrontRight", "RearLeft", "RearRight")}
        self.front = FrontWheels(self.stage, robot.GetPath())

    def matrix(self, wheel):
        prim = self.stage.GetPrimAtPath("/World/Robot/Wheels/" + wheel)
        return UsdGeom.Xformable(prim).GetLocalTransformation()

    def test_parked_steering_pivots_about_hubs_and_preserves_outward_rims(self):
        for steer in (.31, -.26, 0.):
            self.front.update(steer, 0., 0.)
            for name, side in (("FrontLeft", 1), ("FrontRight", -1)):
                with self.subTest(name=name, steer=steer):
                    wheel = self.matrix(name)
                    expected_axle = side * Gf.Vec3d(-math.sin(steer), math.cos(steer), 0.)
                    self.assertTrue(Gf.IsClose(wheel.TransformDir(Gf.Vec3d.YAxis()), expected_axle, 1e-6))
                    self.assertTrue(Gf.IsClose(wheel.TransformDir(Gf.Vec3d.ZAxis()), Gf.Vec3d.ZAxis(), 1e-6))
                    self.assertTrue(Gf.IsClose(wheel.ExtractTranslation(), self.rest[name].ExtractTranslation(), 1e-10))

    def test_tread_rolls_in_steered_direction_and_rear_references_stay_parked(self):
        # From top dead centre a positive quarter turn moves the tread forward.
        # The half turn on the outside wheel takes its top tread to the ground.
        quarter_turn = .0525 * math.pi / 2
        self.front.update(math.radians(30), quarter_turn, 2 * quarter_turn)
        self.assertTrue(Gf.IsClose(self.matrix("FrontLeft").TransformDir(Gf.Vec3d.ZAxis()),
                                   Gf.Vec3d(math.sqrt(3)/2, .5, 0), 1e-6))
        self.assertTrue(Gf.IsClose(self.matrix("FrontRight").TransformDir(Gf.Vec3d.ZAxis()),
                                   -Gf.Vec3d.ZAxis(), 1e-6))
        # Exercise the mirrored wheel through a signed quarter turn of its own.
        self.front.update(0., quarter_turn, -quarter_turn)
        self.assertTrue(Gf.IsClose(self.matrix("FrontRight").TransformDir(Gf.Vec3d.ZAxis()),
                                   -Gf.Vec3d.XAxis(), 1e-6))
        for name in ("RearLeft", "RearRight"):
            self.assertTrue(Gf.IsClose(self.matrix(name), self.rest[name], 1e-10))
