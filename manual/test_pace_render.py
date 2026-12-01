# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import json
import math
from pathlib import Path
import tempfile
import unittest

from manual_dynamics import corner_accel_limit
from pace_car import PaceCar
import render


class PaceDriveIntegration(unittest.TestCase):
    def test_waits_for_live_throttle_then_runs_independently_after_driver_stops(self):
        start = 10_000_000_000
        pace = PaceCar("technical-scaled")
        manual = render.WallVehicle(start, render.Pose(0., 0., 0.), pace=pace)
        manual.apply(start, render.Command(start-1_000_000_000, 1., 0.))
        manual.advance(start+500_000_000)
        self.assertEqual(pace.pose, render.Pose(2., 0., 0.))
        stamp = start+600_000_000
        manual.apply(stamp, render.Command(stamp, 1., 0., pace_speed_m_per_s=2.))
        manual.apply(stamp+30_000_000, render.Command(stamp+30_000_000, 0., 0., pace_speed_m_per_s=2.))
        manual.advance(stamp+2_000_000_000)
        self.assertGreater(pace.distance_m, 2.5)
        self.assertAlmostEqual(pace.speed_m_per_s, 2.)
        self.assertAlmostEqual(manual.actuators.speed_m_per_s, 0.)
        updated = stamp+2_000_000_000
        manual.apply(updated, render.Command(updated, 0., 0., pace_speed_m_per_s=0.))
        manual.advance(updated+1_000_000_000)
        self.assertAlmostEqual(pace.speed_m_per_s, 0.)

    def test_validates_new_controls_and_honors_legacy_grip(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"cmd"
            basic = dict(stamp_ns=123, speed_m_per_s=.7, steering_rad=.1, grip=.5)
            path.write_text(json.dumps(basic))
            command = render.read_command(path)
            self.assertAlmostEqual(command.pace_corner_accel_m_per_s2, corner_accel_limit(.5))
            self.assertEqual(command.pace_speed_m_per_s, 5.)
            path.write_text(json.dumps(dict(basic, pace_speed_m_per_s=2., pace_corner_accel_m_per_s2=None)))
            command = render.read_command(path)
            self.assertEqual(command.pace_corner_accel_m_per_s2, math.inf)
            self.assertEqual(command.pace_speed_m_per_s, 2.)
            for overrides in (dict(pace_speed_m_per_s=-.01), dict(pace_speed_m_per_s=True),
                              dict(pace_corner_accel_m_per_s2=0.), dict(pace_corner_accel_m_per_s2=math.inf)):
                path.write_text(json.dumps(dict(basic, **overrides)))
                self.assertIsNone(render.read_command(path))

    def test_visually_instanced_chase_body_has_wheels_tailgate_and_no_sensor(self):
        try:
            from pxr import Usd, UsdGeom, UsdShade
        except ImportError:
            self.skipTest("requires OpenUSD")
        stage = Usd.Stage.CreateInMemory()
        ops = render.add_pace_body(stage)
        body = stage.GetPrimAtPath("/World/PaceCar")
        self.assertTrue(body.IsInstance())
        parts = list(Usd.PrimRange(body, Usd.TraverseInstanceProxies()))
        self.assertFalse(any(p.IsA(UsdGeom.Camera) for p in parts))
        self.assertFalse(any(p.GetName() == "ChevronTread" for p in parts))
        for wheel in ("FrontLeft", "FrontRight", "RearLeft", "RearRight"):
            self.assertTrue(stage.GetPrimAtPath(f"/World/PaceCar/Wheels/{wheel}/Sidewall").IsActive())
        tail = stage.GetPrimAtPath("/World/PaceCar/Body/Tailgate")
        material = UsdShade.MaterialBindingAPI(tail).ComputeBoundMaterial()[0]
        shader = material.ComputeSurfaceSource()[0]
        r, g, b = shader.GetInput("diffuseColor").Get()
        self.assertGreater(r, 2*g)
        self.assertGreater(g, 3*b)
        render.place(*ops, render.Pose(2., .5, math.pi/2))
        mid = UsdGeom.XformCache().GetLocalToWorldTransform(tail)
        self.assertAlmostEqual(mid.ExtractTranslation()[0], 2.)
        self.assertLess(mid.ExtractTranslation()[1], .3)
