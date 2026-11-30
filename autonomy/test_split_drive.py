# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import math
import unittest
from pathlib import Path
from variable_s import DRIVE_COURSES, course_scene, start_pose


class SplitDrive(unittest.TestCase):
    def test_select_scene_and_mirror_physical_spawn(self):
        for label in ("clean","regular"):
            name = "split-rejoin-"+label
            self.assertIn(name,DRIVE_COURSES)
            self.assertTrue(course_scene(name).is_file())
            p = start_pose(name,19.,.15,0.)
            q = start_pose(name,19.,-.15,0.,mirror=True)
            for a,b in zip(p,(q[0],-q[1],-q[2])):
                self.assertAlmostEqual(a,b)

    def test_bare_python_forwards_verifier_request_to_numeric_worker(self):
        import json
        from tempfile import TemporaryDirectory
        from unittest.mock import patch
        from evaluate import evaluate
        with TemporaryDirectory() as temp:
            folder=Path(temp)
            (folder/"verification.json").write_text(json.dumps({"passed":False}))
            with patch("importlib.util.find_spec",return_value=None), patch("subprocess.run") as worker:
                self.assertFalse(evaluate(folder,123,17,"split-rejoin-clean")["passed"])
                self.assertEqual(worker.call_args.args[0][-4:],[folder.resolve(),"123","17","split-rejoin-clean"])

    def test_cones_and_floor_reflect_without_mirroring_camera_or_chassis(self):
        try:
            from pxr import Gf, Usd, UsdGeom
        except ImportError:
            self.skipTest("OpenUSD required")
        import render_drive
        stage=Usd.Stage.CreateInMemory()
        render_drive.make_scene(stage,"split-rejoin-regular","d455")
        camera=stage.GetPrimAtPath("/World/Robot/front_camera_mount/front_camera_left_optical/Camera")
        cones=stage.GetPrimAtPath("/World/Cones").GetChildren()
        cache=UsdGeom.XformCache()
        original=[cache.GetLocalToWorldTransform(c).ExtractTranslation() for c in cones]
        camera_matrix=cache.GetLocalToWorldTransform(camera)
        f=stage.GetPrimAtPath("/World/Floor")
        f0=cache.GetLocalToWorldTransform(f).ExtractTranslation()
        render_drive.mirror_split_scene(stage)
        cache.Clear()
        self.assertEqual(cache.GetLocalToWorldTransform(camera),camera_matrix)
        self.assertGreater(cache.GetLocalToWorldTransform(camera).GetDeterminant(),0)
        for p,c in zip(original,cones):
            self.assertEqual(cache.GetLocalToWorldTransform(c).ExtractTranslation(),Gf.Vec3d(p[0],-p[1],p[2]))
        self.assertEqual(cache.GetLocalToWorldTransform(f).ExtractTranslation(),Gf.Vec3d(f0[0],-f0[1],f0[2]))
        surface=stage.GetPrimAtPath("/World/Surface")
        self.assertEqual(cache.GetLocalToWorldTransform(surface).Transform(Gf.Vec3d(1,2,0)),Gf.Vec3d(1,-2,0))
