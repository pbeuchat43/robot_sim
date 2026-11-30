# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Check the survey datums on the exported model as a USD consumer sees them."""
import math
from pathlib import Path
import unittest

from pxr import Gf, Usd, UsdGeom


class CampusModelGeometry(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.stage = Usd.Stage.Open(str(Path(__file__).with_name("slash_campus.usda")))
        cls.transforms = UsdGeom.XformCache()

    def transform(self, path):
        prim = self.stage.GetPrimAtPath("/Robot/" + path)
        self.assertTrue(prim, path)
        return self.transforms.GetLocalToWorldTransform(prim)

    def test_photographed_oak_assembly_is_cable_free(self):
        fitted = Usd.Stage.Open(str(Path(__file__).with_name("slash_campus_oak.usda")))
        mount = fitted.GetPrimAtPath("/Robot/front_camera_mount")
        variants = mount.GetVariantSet("cameraModel")
        self.assertEqual(variants.GetVariantSelection(), "oak-d-pro-ff")
        self.assertEqual(mount.GetChild("Housing").GetCustomDataByKey("sourceFile"),
                         "DM9098Pro_enclosure.stp")
        hardware = mount.GetChild("PanHardware")
        shaft = UsdGeom.Cylinder(hardware.GetChild("Shaft"))
        self.assertAlmostEqual(shaft.GetRadiusAttr().Get() * 2, .008)
        neutral = UsdGeom.XformCache()
        axis = neutral.GetLocalToWorldTransform(shaft.GetPrim())
        self.assertLess(math.dist(axis.TransformDir(Gf.Vec3d.ZAxis()), (0, 0, 1)), 1e-7)
        self.assertAlmostEqual(axis.ExtractTranslation()[0], -.135)
        self.assertAlmostEqual(axis.ExtractTranslation()[1], 0.)
        # Measure the three layers of MDF along vehicle X in the straight-ahead pose.
        adapter = hardware.GetChild("MDFAdapter")
        bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default"])
        thickness = bounds.ComputeWorldBound(adapter).ComputeAlignedRange().GetSize()[0]
        self.assertAlmostEqual(thickness, .006)
        for variant in variants.GetVariantNames():
            variants.SetVariantSelection(variant)
            with self.subTest(variant=variant):
                paths = [str(prim.GetPath()) for prim in fitted.Traverse() if prim.IsA(UsdGeom.Gprim)]
                self.assertTrue(any(path.endswith("/AntennaWhip") for path in paths))
                for path in paths:
                    self.assertNotRegex(path, r"(?i)wiring|harness|cable|servoLead|motorLead|strainRelief")

    def test_axle_referenced_sensor_centers(self):
        self.assertEqual(UsdGeom.GetStageUpAxis(self.stage), UsdGeom.Tokens.z)
        self.assertEqual(UsdGeom.GetStageMetersPerUnit(self.stage), 1)
        front, rear = [self.transform("Wheels/" + axle + "Left").ExtractTranslation()
                       for axle in ("Front", "Rear")]
        self.assertAlmostEqual(front[0] - rear[0], .320)
        lidar = self.transform("lidar_link")
        scan = lidar.ExtractTranslation()
        self.assertAlmostEqual(scan[0] - front[0], .040)
        self.assertAlmostEqual(scan[1], 0)
        self.assertAlmostEqual(scan[2], .140)
        self.assertLess(math.dist(lidar.TransformDir(Gf.Vec3d.ZAxis()), (0, 0, 1)), 1e-6)
        camera = self.transform("front_camera_mount").ExtractTranslation()
        self.assertAlmostEqual(camera[0] - rear[0], .080)
        self.assertAlmostEqual(camera[1], 0)
        self.assertAlmostEqual(camera[2], .340)
        left, right = [self.transform("front_camera_mount/" + side + "Lens").ExtractTranslation()
                       for side in ("Left", "Right")]
        self.assertLess(math.dist((left + right) / 2, camera), 1e-6)

    def test_camera_looks_forward_and_twenty_degrees_down(self):
        path = "front_camera_mount/front_camera_optical"
        optical = self.transform(path)
        camera = self.transform(path + "/Camera")
        self.assertTrue(self.stage.GetPrimAtPath("/Robot/" + path + "/Camera").IsA(UsdGeom.Camera))
        mount = self.transform("front_camera_mount").ExtractTranslation()
        self.assertLess(math.dist(camera.ExtractTranslation(), mount), 1e-6)
        pitch = math.radians(20)
        forward = (math.cos(pitch), 0, -math.sin(pitch))
        for axis in (optical.TransformDir(Gf.Vec3d.ZAxis()), camera.TransformDir(-Gf.Vec3d.ZAxis())):
            self.assertLess(math.dist(axis, forward), 1e-6)
        self.assertLess(math.dist(optical.TransformDir(Gf.Vec3d.XAxis()), (0, -1, 0)), 1e-6)

    def test_wheel_diameter_width_and_track(self):
        bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
        for axle in ("Front", "Rear"):
            edges = []
            for side in ("Left", "Right"):
                path = f"Wheels/{axle}{side}"
                hub = self.transform(path).ExtractTranslation()
                self.assertAlmostEqual(hub[2], .0525)
                self.assertAlmostEqual(hub[1], .1225 if side == "Left" else -.1225)
                prim = self.stage.GetPrimAtPath("/Robot/" + path)
                extent = bounds.ComputeWorldBound(prim).ComputeAlignedRange()
                size = extent.GetSize()
                self.assertAlmostEqual(size[0], .105, delta=.0002)
                self.assertAlmostEqual(size[1], .045, delta=.0001)
                self.assertAlmostEqual(size[2], .105, delta=.0002)
                self.assertAlmostEqual(extent.GetMin()[2], 0, delta=.0001)
                edges.extend([extent.GetMin()[1], extent.GetMax()[1]])
            self.assertAlmostEqual(max(edges) - min(edges), .290, delta=.0001)


if __name__ == "__main__":
    unittest.main()
