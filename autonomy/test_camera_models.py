# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
from copy import deepcopy
import io
from math import radians
from types import SimpleNamespace
import unittest

from camera_setup import CAMERA_MODELS, FRAMES, check_grids, from_left, grid, load_profile, mount_from_imu, stereo_pair
from evaluate import check_imu_calibration
import imu

try:
    from pxr import Usd
except ImportError:
    Usd = None


class CameraModels(unittest.TestCase):
    def test_calibration_gate_checks_each_delivered_raster(self):
        for name in CAMERA_MODELS[1:]:
            p = load_profile(name)
            meta = dict(grid(p.rgb), camera_model=name, optical_frame=FRAMES["rgb"], stereo_baseline_m=p.baseline_m,
                        stereo_left=grid(p.left), stereo_right=grid(p.right))
            check_grids(meta,p)
            for role in ("rgb","stereo_left","stereo_right"):
                bad = deepcopy(meta)
                camera = bad if role=="rgb" else bad[role]
                camera["cx"] = camera["cx"] + 1.
                with self.assertRaises(ValueError):
                    check_grids(bad,p)

    def test_physical_calibration_and_stationary_gravity_use_sensor_axes(self):
        import math
        mount_R = imu.rot_rpy(0,radians(20),0)
        for name in CAMERA_MODELS[1:]:
            p = load_profile(name)
            cfg = imu.profile(camera_model=name)
            if name == "zed-2i":
                self.assertEqual(cfg["gyro_noise_density"],p.imu["gyro_noise_density"])
            mount_left = p.left.mount_from_optical
            base_R = imu.compose(mount_R,[row[:3] for row in mount_left[:3]])
            rotated_t = imu.rotate(mount_R,[row[3] for row in mount_left[:3]])
            base_t = [a+b for a,b in zip((-.08,0,.34),rotated_t)]
            pose = from_left(mount_left,mount_from_imu(p,cfg))
            sensor = imu.CameraIMU(cfg,base_R,base_t,p.baseline_m,calibrated_left_from_imu=pose)
            check_imu_calibration(sensor.calibration,cfg,12,name)
            wrong = deepcopy(sensor.calibration)
            wrong["left_from_imu"][0][3] += .005
            with self.assertRaises(ValueError):
                check_imu_calibration(wrong,cfg,12,name)
            batch = sensor.stationary_preroll()
            self.assertEqual(len(batch),p.imu["gyro_rate_hz"])
            if name == "d455":
                self.assertEqual(batch[1]["specific_force_m_per_s2"], batch[2]["specific_force_m_per_s2"])
                self.assertEqual(batch[1]["accel_timestamp_ns"], batch[2]["accel_timestamp_ns"])
                self.assertEqual(batch[1]["timestamp_ns"], batch[1]["accel_timestamp_ns"])
                self.assertLess(batch[2]["accel_timestamp_ns"], batch[2]["timestamp_ns"])
            force = [sum(s["specific_force_m_per_s2"][i] for s in batch)/len(batch) for i in range(3)]
            base_force = imu.rotate([row[:3] for row in sensor.calibration["base_from_imu"][:3]],force)
            self.assertLess(math.dist(base_force,(0,0,cfg["gravity_m_per_s2"])),.08)

    def test_rectified_stereo_accepts_roundoff_and_rejects_a_tilted_right_eye(self):
        try:
            from odometry import StereoVO
        except ImportError:
            self.skipTest("requires NumPy")
        from unittest.mock import patch
        p = load_profile("oak-d-pro-ff-97")
        right = from_left(p.left.mount_from_optical,p.right.mount_from_optical)
        self.assertGreater(abs(right[0][2]),0.)
        with patch.dict("sys.modules",cuvslam=SimpleNamespace(get_version=lambda:("17.0.1",))):
            vo = StereoVO(baseline_m=p.baseline_m,left_from_right=right)
            self.assertEqual(vo.right_pose,([0,0,0,1],[p.baseline_m,0,0]))
            right[0][2] = .0001
            with self.assertRaisesRegex(ValueError,"parallel positive horizontal"):
                StereoVO(baseline_m=p.baseline_m,left_from_right=right)

    def test_rgb_and_mono_wire_payloads_use_their_own_grids(self):
        try:
            import numpy as np
            import cv2
        except ImportError:
            self.skipTest("requires OpenCV and NumPy")
        bgr = np.zeros((2,3,3),np.uint8)
        meta = dict(width=3,height=2,camera_model="d455",stereo_left=dict(width=2,height=1),
                    stereo_right=dict(width=2,height=1))
        payload = io.BytesIO(bytes([11,12,21,22])+b"next")
        l,r = stereo_pair(payload,SimpleNamespace(meta=meta,bgr=bgr),lambda s,n:s.read(n))
        self.assertEqual((l.tolist(),r.tolist()),([[11,12]],[[21,22]]))
        self.assertEqual(payload.read(),b"next")
        payload = io.BytesIO(bytes(range(6))+b"next")
        l,r = stereo_pair(payload,SimpleNamespace(meta=dict(width=3,height=2),bgr=bgr),lambda s,n:s.read(n))
        self.assertEqual(l.shape,(2,3))
        self.assertEqual(r.ravel().tolist(),list(range(6)))
        self.assertEqual(payload.read(),b"next")

    @unittest.skipUnless(Usd,"requires OpenUSD")
    def test_driven_stage_renders_each_physical_camera_at_its_factory_position(self):
        from render_drive import Pose, add_imu, make_scene, optical_pose, place
        import math
        for name in CAMERA_MODELS[1:]:
            p = load_profile(name)
            stage = Usd.Stage.CreateInMemory()
            t,r,cameras = make_scene(stage,"s-bend",name)
            pose = Pose(.3,.7,.4)
            place(t,r,pose)
            yaw = imu.rot_rpy(0,0,pose.yaw)
            mount_r = imu.compose(yaw,imu.rot_rpy(0,radians(20),0))
            mount_t = imu.rotate(yaw,(-.08,0,.34))
            for camera,eye in zip(cameras,(p.rgb,p.left,p.right)):
                world,axes = optical_pose(camera)
                local = eye.mount_from_optical
                off = imu.rotate(mount_r,[row[3] for row in local[:3]])
                expected = [a+b+c for a,b,c in zip((pose.x,pose.y,0),mount_t,off)]
                self.assertLess(math.dist(world,expected),1e-7)
                axes_expected = list(zip(*imu.compose(mount_r,[row[:3] for row in local[:3]])))
                for a,b in zip(axes,axes_expected):
                    self.assertLess(math.dist(a,b),1e-7)
            cfg = imu.profile(camera_model=name)
            sensor = add_imu(stage,cameras[1],pose,cfg,p)
            check_imu_calibration(sensor.calibration,cfg,12,name)


if __name__ == "__main__":
    unittest.main()
