# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""CPU checks for the scripted geometry and the exported camera animation."""

from collections import Counter
import math
import os
from pathlib import Path
import tempfile
import unittest

import render_route as route
from render_sign import make_scene

try:
    from pxr import Gf, Usd, UsdGeom
except ImportError:
    Usd = None


class RouteTests(unittest.TestCase):
    def test_thirty_hz_samples_the_same_twenty_second_motion(self):
        plan = route.RoutePlan(30)
        self.assertEqual((plan.FPS, plan.SEQUENCE_COUNT), (30, 600))
        self.assertEqual(plan.PHASE_COUNTS, {"approach": 180, "turn": 180, "pass": 240})
        phases = [plan.route_pose(seq)[0] for seq in range(1, 601)]
        self.assertEqual(phases, ["approach"] * 180 + ["turn"] * 180 + ["pass"] * 240)
        # Both rates sample exactly the same times at half-second intervals.
        for half_second in range(40):
            self.assertEqual(plan.route_pose(1 + 15 * half_second),
                             route.route_pose(1 + 2 * half_second))
        for rate in (0, -1):
            with self.assertRaises(ValueError):
                route.RoutePlan(rate)
        with self.assertRaises(ValueError):
            plan.route_pose(601)

    @unittest.skipUnless(Usd, "requires OpenUSD Python bindings")
    def test_thirty_hz_export_has_all_camera_poses(self):
        plan = route.RoutePlan(30)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "route.usda"
            route.export_scene(path, plan)
            stage = Usd.Stage.Open(str(path))
            self.assertEqual((stage.GetFramesPerSecond(), stage.GetTimeCodesPerSecond()), (30, 30))
            self.assertEqual((stage.GetStartTimeCode(), stage.GetEndTimeCode()), (0, 599))
            robot = UsdGeom.Xform.Get(stage, route.ROBOT)
            translate, rotate = robot.GetOrderedXformOps()
            self.assertEqual(translate.GetTimeSamples(), list(range(600)))
            self.assertEqual(rotate.GetTimeSamples(), list(range(600)))
            for seq in (2, 180, 181, 200, 360, 361, 600):
                _, xyz, yaw = plan.route_pose(seq)
                self.assertLess(math.dist(translate.Get(seq - 1), xyz), 1e-8)
                self.assertAlmostEqual(rotate.Get(seq - 1), math.degrees(yaw), places=5)

    def test_route_approaches_turns_and_passes_with_clearance(self):
        samples = [route.route_pose(n) for n in range(1, route.SEQUENCE_COUNT + 1)]
        self.assertEqual(Counter(phase for phase, _, _ in samples),
                         {"approach": 24, "turn": 24, "pass": 32})
        self.assertEqual(samples[0], ("approach", (-1.16, 0.0, 0.0), 0.0))
        for (_, first, yaw), (_, second, next_yaw) in zip(samples, samples[1:]):
            self.assertGreater(second[0], first[0])
            self.assertLessEqual(math.dist(first, second), .126)
            self.assertGreaterEqual(next_yaw, yaw)
            if first[0] <= 3.2 < second[0]:
                self.assertGreater(first[1], .39 + .30)
        self.assertGreater(samples[-1][1][0], 4.1)
        self.assertAlmostEqual(samples[-1][2], math.radians(18))
        for invalid in (0, route.SEQUENCE_COUNT + 1):
            with self.assertRaises(ValueError):
                route.route_pose(invalid)

    @unittest.skipUnless(Usd, "requires OpenUSD Python bindings")
    def test_animated_scene_camera_and_visibility(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "route.usda"
            route.export_scene(path)
            checkout = route.MODEL.parents[1] / "scenarios/stop_sign_pass.usda"
            self.assertEqual(checkout.read_text().replace("@../models/slash.usda@", "@MODEL@"),
                             path.read_text().replace(f"@{os.path.relpath(route.MODEL, path.parent)}@",
                                                      "@MODEL@"))
            scene = Usd.Stage.Open(str(path))
            self.assertEqual([p.GetPath().pathString for p in scene.GetPseudoRoot().GetChildren()], ["/World"])
            overview = UsdGeom.Camera.Get(scene, "/World/Overview").GetCamera()
            self.assertEqual(scene.GetRootLayer().customLayerData["cameraSettings"]["boundCamera"],
                             "/World/Overview")
            self.assertEqual(UsdGeom.GetStageUpAxis(scene), UsdGeom.Tokens.z)
            self.assertEqual(scene.GetTimeCodesPerSecond(), 4)
            self.assertEqual((scene.GetStartTimeCode(), scene.GetEndTimeCode()), (0, 79))
            camera = UsdGeom.Camera.Get(scene, route.CAMERA)
            face = UsdGeom.Mesh.Get(scene, "/World/Scenery/Sign/Plate")
            pose = UsdGeom.XformCache().GetLocalToWorldTransform(face.GetPrim())
            world_points = [pose.Transform(Gf.Vec3d(p)) for p in face.GetPointsAttr().Get()]
            self.assertTrue(all(overview.frustum.Intersects(p) for p in world_points))
            fx = 640 * camera.GetFocalLengthAttr().Get() / camera.GetHorizontalApertureAttr().Get()
            fy = 480 * camera.GetFocalLengthAttr().Get() / camera.GetVerticalApertureAttr().Get()
            for seq in range(1, route.SEQUENCE_COUNT + 1):
                phase, (x, y, _), yaw = route.route_pose(seq)
                for dx in (-.30, .30):
                    for dy in (-.20, .20):
                        self.assertTrue(overview.frustum.Intersects(Gf.Vec3d(x + dx, y + dy, .10)))
                origin, axes = route.optical_pose(camera, Usd.TimeCode(seq - 1))
                self.assertLess(math.dist(origin, (x + .12 * math.cos(yaw),
                                                   y + .12 * math.sin(yaw), .18)), 1e-7)
                right, down, forward = (Gf.Vec3d(*v) for v in axes)
                self.assertLess(math.dist(right, (math.sin(yaw), -math.cos(yaw), 0)), 1e-7)
                self.assertLess(math.dist(down, (0, 0, -1)), 1e-7)
                self.assertLess(math.dist(forward, (math.cos(yaw), math.sin(yaw), 0)), 1e-7)
                offsets = [p - Gf.Vec3d(*origin) for p in world_points]
                if phase in ("approach", "turn"):
                    for offset in offsets:
                        z = Gf.Dot(forward, offset)
                        self.assertGreater(z, 0)
                        self.assertLess(abs(fx * Gf.Dot(right, offset) / z), 320)
                        self.assertLess(abs(fy * Gf.Dot(down, offset) / z), 240)
                if seq == route.SEQUENCE_COUNT:
                    self.assertTrue(all(Gf.Dot(forward, p) < 0 for p in offsets))

    @unittest.skipUnless(Usd, "requires OpenUSD Python bindings")
    def test_campus_survey_and_camera_visibility(self):
        plan = route.RoutePlan(30)
        stage = Usd.Stage.CreateInMemory()
        camera, translate, rotate = route.make_route_scene(stage, scenario="campus")
        plate = UsdGeom.Mesh.Get(stage, "/World/Scenery/Sign/Plate")
        face = UsdGeom.Mesh.Get(stage, "/World/Scenery/Sign/Face")
        cache = UsdGeom.XformCache()
        def vertices(mesh):
            m = cache.GetLocalToWorldTransform(mesh.GetPrim())
            return [m.Transform(Gf.Vec3d(p)) for p in mesh.GetPointsAttr().Get()]
        points = vertices(plate)
        self.assertAlmostEqual(min(p[2] for p in points), .05)
        self.assertAlmostEqual(max(p[2] for p in points), .35)
        self.assertTrue(all(abs(p[0]-3.2) < 1e-6 for p in vertices(face)))
        origin, axes = route.optical_pose(camera)
        self.assertLess(math.dist(origin, (-1.24, 0, .34)), 1e-6)
        self.assertAlmostEqual(axes[2][2], -math.sin(math.radians(20)))
        full = Counter()
        for seq in range(1, 601):
            phase, _, _ = route.set_pose(translate, rotate, seq, plan=plan)
            frustum = camera.GetCamera().frustum
            if all(frustum.Intersects(p) for p in points):
                full[phase] += 1
        self.assertEqual((full["approach"], full["turn"]), (180, 180))
        self.assertGreater(full["pass"], 0)
        self.assertLess(full["pass"], 240)

    @unittest.skipUnless(Usd, "requires OpenUSD Python bindings")
    def test_original_stationary_fixture_still_starts_at_two_metres(self):
        stage = Usd.Stage.CreateInMemory()
        camera, translate = make_scene(stage)
        self.assertEqual(str(camera.GetPath()), "/World/Camera")
        self.assertEqual(tuple(translate.Get()), (0, 0, -2.0))
        self.assertTrue(stage.GetPrimAtPath("/World/Sign/STOP"))


if __name__ == "__main__":
    unittest.main()
