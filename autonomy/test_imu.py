# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import json
import math
from pathlib import Path
import tempfile
import unittest

import imu
from plant import Actuators, Pose, step


def sensor(noise=False, **overrides):
    p = imu.profile()
    if not noise:
        for key in tuple(p):
            if "noise" in key or "bias" in key or "walk" in key:
                p[key] = 0.
    p.update(overrides)
    pitch = math.radians(20)
    c,s = math.cos(pitch),math.sin(pitch)
    return imu.CameraIMU(p,((0,-s,c),(-1,0,0),(0,-c,-s)),(-.08,.0325,.34),.065)


def body(vector):
    c,s = math.cos(math.radians(20)), math.sin(math.radians(20))
    x,y,z = vector
    return (c*x+s*z,y,-s*x+c*z)


class IMUTests(unittest.TestCase):
    def test_stationary_gravity_preroll_and_seed(self):
        s = sensor()
        samples = s.stationary_preroll()
        self.assertEqual(len(samples),240)
        self.assertEqual(samples[-1]["timestamp_ns"],imu.image_stamp(1,12))
        for row in samples:
            self.assertLess(math.dist(body(row["specific_force_m_per_s2"]),(0,0,9.80665)),1e-10)
            self.assertEqual(row["angular_velocity_rad_per_s"],[0,0,0])
        a = sensor(noise=True).stationary_preroll()
        b = sensor(noise=True).stationary_preroll()
        self.assertEqual(a,b)
        self.assertNotEqual(a[0],sensor(noise=True,seed=53).stationary_preroll()[0])
        self.assertNotEqual(a[0]["specific_force_m_per_s2"],samples[0]["specific_force_m_per_s2"])
        self.assertLess(len(json.dumps(a)),1_048_576)

    def test_native_grid_no_dropped_or_duplicated_samples_and_forward_accel(self):
        s = sensor(rate_hz=200)
        previous = s.stationary_preroll()[-1]["timestamp_ns"]
        stamps = []
        p,state = Pose(0,0,0),Actuators()
        for seq in range(1,13):
            trace = []
            p,state = step(p,state,4.,0.,1/12,"limited",trace)
            end = imu.image_stamp(seq+1,12)
            batch = s.sample_motion(trace,imu.image_stamp(seq,12),end,"limited")
            self.assertTrue(all(previous < r["timestamp_ns"] <= end for r in batch))
            self.assertLess(end-batch[-1]["timestamp_ns"],5_000_000)
            for row in batch:
                self.assertLess(math.dist(body(row["specific_force_m_per_s2"]),(2.5,0,9.80665)),5e-6)
            stamps.extend(r["timestamp_ns"] for r in batch)
            previous = end
        self.assertEqual(stamps,list(range(2_005_000_000,3_000_000_001,5_000_000)))

    def test_turn_gyro_centripetal_and_tangential_lever_force(self):
        s = sensor()
        s.stationary_preroll()
        p = Pose(0,0,0)
        state = Actuators(2.,0)
        trace = []
        p,state = step(p,state,2.,.3,.1,"limited",trace)
        angular_ramp = s.sample_motion(trace,2_000_000_000,2_100_000_000,"limited")
        # The IMU is .080 m forward of rear axle. During steering slew the
        # angular-acceleration cross lever adds about 1.5 m/s² to lateral force.
        early = angular_ramp[2]
        wz = body(early["angular_velocity_rad_per_s"])[2]
        self.assertGreater(body(early["specific_force_m_per_s2"])[1]-2*wz,1.45)
        trace = []
        p,state = step(p,state,2.,.3,.1,"limited",trace)
        steady = s.sample_motion(trace,2_100_000_000,2_200_000_000,"limited")[-1]
        w = 3.2/2.  # clipped lateral acceleration at 2 m/s
        self.assertLess(math.dist(body(steady["angular_velocity_rad_per_s"]),(0,0,w)),1e-7)
        self.assertLess(math.dist(body(steady["specific_force_m_per_s2"]),(-.08*w*w,2*w,9.80665)),1e-5)

    def test_container_mount_and_emitted_extrinsics_agree_with_usd(self):
        try:
            from pxr import Gf, Usd, UsdGeom
        except ImportError:
            self.skipTest("requires USD")
        import render_drive as drive
        stage = Usd.Stage.CreateInMemory()
        translation, rotation, (left,_) = drive.make_scene(stage,"circuit")
        pose = Pose(1.1,-.2,.64)
        drive.place(translation,rotation,pose)
        p = imu.profile()
        p.update(mount_offset_m=[.031,-.012,.007], mount_rpy_deg=[12,-7,19])
        s = drive.add_imu(stage,left,pose,p)
        transforms = UsdGeom.XformCache()
        mount = stage.GetPrimAtPath(drive.ROBOT+"/front_camera_mount/front_camera_imu")
        base = stage.GetPrimAtPath(drive.ROBOT)
        actual = transforms.GetLocalToWorldTransform(mount)*transforms.GetLocalToWorldTransform(base).GetInverse()
        matrix = s.calibration["base_from_imu"]
        self.assertLess(math.dist(actual.ExtractTranslation(),[row[3] for row in matrix[:3]]),1e-7)
        for i in range(3):
            self.assertLess(math.dist(actual.TransformDir(Gf.Vec3d.Axis(i)),[row[i] for row in matrix[:3]]),1e-7)
        origin,axes = drive.optical_pose(left)
        w = transforms.GetLocalToWorldTransform(mount)
        left_t = [Gf.Dot(w.ExtractTranslation()-Gf.Vec3d(*origin),Gf.Vec3d(*axis)) for axis in axes]
        self.assertLess(math.dist(left_t,[row[3] for row in s.calibration["left_from_imu"][:3]]),1e-7)
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)/"trajectory.usda"
            drive.save_replay(stage,translation,rotation,[pose],12,out,"circuit")
            reopened = Usd.Stage.Open(str(out))
            self.assertTrue(reopened.GetPrimAtPath(mount.GetPath()))


if __name__=="__main__":
    unittest.main()
