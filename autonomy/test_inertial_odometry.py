# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import json
import math
from pathlib import Path
import os
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch
import numpy as np

from odometry import StereoVO, base_from_left_camera, imu_extrinsic_quaternion, pose_matrix


def calibration():
    return dict(rate_hz=200.,gyro_noise_density=.0003,gyro_random_walk=.00002,
                accel_noise_density=.003,accel_random_walk=.0002,gravity_m_per_s2=9.80665,
                left_from_imu=[[0,-1,0,.0325],[0,0,-1,0],[1,0,0,0],[0,0,0,1]])


def samples(first,last):
    pitch=math.radians(20.)
    return [dict(timestamp_ns=t,angular_velocity_rad_per_s=[0.,0.,0.],
                 specific_force_m_per_s2=[-9.80665*math.sin(pitch),0.,9.80665*math.cos(pitch)])
            for t in range(first,last+1,5_000_000)]


class InertialContract(unittest.TestCase):
    def setUp(self):
        self.api=Mock()
        self.api.get_version.return_value=('test',0,0,0)
        self.api.ImuMeasurement.side_effect=lambda **kwargs: SimpleNamespace(**kwargs)
        self.tracker=self.api.Tracker.return_value
        self.tracker.odom.get_state.return_value=SimpleNamespace(warming_up=False)
        self.tracker.get_last_observations.return_value=[0]*18
        self.tracker.get_last_gravity.return_value=[0.,9.2,3.4]
        self.tracker.track.side_effect=lambda stamp,_: (
            SimpleNamespace(timestamp_ns=stamp,world_from_rig=SimpleNamespace(
                pose=SimpleNamespace(rotation=[0,0,0,1],translation=[0,0,0]))),None)
        with patch.dict('sys.modules',{'cuvslam':self.api}):
            self.vo=StereoVO(inertial=True,imu_calibration=calibration())
        self.img=np.zeros((480,640),np.uint8)

    def test_native_mode_registers_calibrated_imu_before_stereo(self):
        first=self.vo.update(self.img,self.img,2_000_000_000,imu_samples=samples(1_005_000_000,2_000_000_000))
        out=self.vo.update(self.img,self.img,2_050_000_000,imu_samples=samples(2_005_000_000,2_050_000_000))
        self.assertFalse(first['valid'])
        self.assertTrue(out['valid'])
        self.assertEqual(out['imu']['registered_count'],10)
        self.assertEqual(out['imu']['registered_total'],210)
        self.assertEqual(out['gravity_rig_m_per_s2'],[0.,9.2,3.4])
        self.assertEqual(out['native_mode'],'Multisensor')
        self.assertEqual(out['backend'],'nvidia_cuvslam_stereo_inertial')
        self.assertIs(self.api.Tracker.OdometryConfig.call_args.kwargs['odometry_mode'],self.api.Tracker.OdometryMode.Multisensor)
        registered=self.tracker.register_imu_measurement.call_args_list
        self.assertTrue(all(call.args[0]==0 for call in registered))
        np.testing.assert_allclose(registered[0].args[1].linear_accelerations,samples(5,5)[0]['specific_force_m_per_s2'])
        self.assertEqual([c[0] for c in self.tracker.mock_calls if c[0] in ('register_imu_measurement','track')][-11:],
                         ['register_imu_measurement']*10+['track'])

    def test_inertial_mode_rejects_missing_and_bad_measurement_batches(self):
        for batch in ([],None,[samples(5,5)[0],samples(4,4)[0]],samples(2_010_000_000,2_010_000_000),
                      [dict(timestamp_ns=2_000_000_000,specific_force_m_per_s2=[0,0,float('nan')],
                            angular_velocity_rad_per_s=[0,0,0])]):
            with self.subTest(batch=batch),self.assertRaises(ValueError):
                self.vo.update(self.img,self.img,2_000_000_000,imu_samples=batch)
        self.tracker.register_imu_measurement.assert_not_called()
        self.tracker.track.assert_not_called()

    def test_corrupt_pose_and_gravity_restart_without_bridging_world_origins(self):
        # A bad native tracker keeps emitting a broken pose until it is replaced.
        def fresh_tracker(*_):
            tracker = self.tracker
            generation = self.api.Tracker.call_count
            def estimate(stamp, images):
                self.assertEqual(len(images), 2)
                xyz = [100. * generation, 0., 0.]
                if generation == 1 and stamp >= 20_000_000:
                    xyz[0] = float('nan')
                return SimpleNamespace(timestamp_ns=stamp, world_from_rig=SimpleNamespace(
                    pose=SimpleNamespace(rotation=[0,0,0,1], translation=xyz))), None
            tracker.track.side_effect = estimate
            tracker.get_last_gravity.return_value = [0.,9.2,3.4]
            return tracker

        self.api.Tracker.side_effect = fresh_tracker
        for stamp, reason in ((10,'initializing'), (15,'tracked'), (20,'invalid_native_pose'),
                              (25,'initializing'), (30,'tracked'), (35,'invalid_native_gravity'),
                              (40,'initializing'), (45,'tracked')):
            if stamp == 35:
                self.tracker.get_last_gravity.return_value = [0.,float('nan'),0.]
            row = self.vo.update(self.img, self.img, stamp*1_000_000,
                                 imu_samples=samples(stamp*1_000_000,stamp*1_000_000))
            self.assertEqual(row['reason'], reason)
            self.assertEqual(row['valid'], reason == 'tracked')
            self.assertEqual(row['delta'], [0.,0.,0.])
            self.assertEqual(row.get('native_tracker_restarted', False), stamp in (25,40))
            self.assertEqual(row['imu']['registered_total'], (stamp-5)//5)
            json.dumps(row,allow_nan=False)
        self.assertEqual(self.api.Tracker.call_count, 3)

    def test_mount_rotations_include_180_degree_case(self):
        for r in (np.eye(4),np.diag([-1.,-1.,1.,1.]),np.asarray(calibration()['left_from_imu'])):
            q=imu_extrinsic_quaternion(r)
            got=pose_matrix(SimpleNamespace(rotation=q,translation=r[:3,3]))
            np.testing.assert_allclose(got,r,atol=1e-9)


def trajectory(t):
    """Smooth known planar translation and yaw, with a stationary lead-in."""
    t = max(t,0.)
    x = .20*(t-math.sin(.9*t)/.9)+.10*(1-math.cos(2*t))
    y = .19*(1-math.cos(1.6*t))
    heading = .22*(1-math.cos(1.55*t))+.07*(1-math.cos(2.8*t))
    yaw_rate = .22*1.55*math.sin(1.55*t)+.07*2.8*math.sin(2.8*t)
    c,s = math.cos(heading),math.sin(heading)
    return np.array([x,y,0]),np.array([[c,-s,0],[s,c,0],[0,0,1]]),yaw_rate


def inertial_sample(stamp):
    t = (stamp-2_000_000_000)/1e9
    _,body_rotation,yaw_rate = trajectory(t)
    pitch = math.radians(20.)
    c,s = math.cos(pitch),math.sin(pitch)
    imu_rotation = body_rotation@np.array([[c,0,s],[0,1,0],[-s,0,c]])
    def housing(time_s):
        p,rotation,_ = trajectory(time_s)
        return p+rotation@[-.08,0,.34]
    h = .0001
    acc = (housing(t+h)+housing(t-h)-2*housing(t))/h**2 if t>h else np.zeros(3)
    return dict(timestamp_ns=stamp,specific_force_m_per_s2=(imu_rotation.T@(acc+[0,0,9.80665])).tolist(),
                angular_velocity_rad_per_s=(imu_rotation.T@[0,0,yaw_rate]).tolist())


def synthetic_rig_sequence():
    """Ray-cast grayscale textures on fixed room planes for both physical camera locations."""
    texture = np.random.default_rng(42).integers(20,230,(512,512),dtype=np.uint8).repeat(2,0).repeat(2,1)
    v,u = np.indices((240,320))
    optical = np.stack([(u-160)/290,(v-120)/290,np.ones_like(u)],axis=-1)
    rays = optical@base_from_left_camera((-.08,0,.34),math.radians(20),.065)[:3,:3].T
    previous = 1_000_000_000
    for frame in range(130):
        position,rotation,_ = trajectory(frame/20)
        directions = rays@rotation.T
        images = []
        for lateral in (.0325,-.0325):
            origin = position+rotation@[-.08,lateral,.34]
            nearest = np.full(u.shape,np.inf)
            image = np.zeros(u.shape,np.uint8)
            for axis,extent,i,j in ((2,0,0,1),(2,2.,0,1),(1,-1.3,0,2),(1,1.6,0,2),(0,5.,1,2)):
                with np.errstate(divide="ignore"):
                    z=(extent-origin[axis])/directions[:,:,axis]
                hit=(z>0)&(z<nearest)
                nearest[hit]=z[hit]
                tx=np.rint((origin[i]+z[hit]*directions[:,:,i][hit])*250).astype(int)
                ty=np.rint((origin[j]+z[hit]*directions[:,:,j][hit])*250).astype(int)
                image[hit]=texture[ty%1024,tx%1024]
            images.append(image)
        stamp=2_000_000_000+frame*50_000_000
        batch=[inertial_sample(t) for t in range(previous+5_000_000,stamp+1,5_000_000)]
        previous=stamp
        yield stamp,images,batch


def replay_native(sequence,perturb):
    vo=StereoVO(fx=290,fy=290,cx=160,cy=120,inertial=True,imu_calibration=calibration())
    deltas=[]
    valid=0
    first_gravity=None
    for i,(stamp,images,batch) in enumerate(sequence):
        if perturb and i>=60:
            batch=[dict(sample,angular_velocity_rad_per_s=(np.asarray(sample["angular_velocity_rad_per_s"])+[0,.22,.4]).tolist(),
                        specific_force_m_per_s2=(np.asarray(sample["specific_force_m_per_s2"])+[.4,-.25,0]).tolist())
                   for sample in batch]
        row=vo.update(*images,stamp,imu_samples=batch)
        valid+=row["valid"]
        if first_gravity is None and row["gravity_rig_m_per_s2"] is not None:
            first_gravity=i+1
        deltas.append(row["delta"])
    return np.asarray(deltas),dict(valid_deltas=valid,first_gravity_sequence=first_gravity,
                                  final_gravity_rig_m_per_s2=row["gravity_rig_m_per_s2"],imu_registered=row["imu"]["registered_total"],
                                  final_warming_up=row["native_warming_up"],version=row["version"])


@unittest.skipUnless(os.getenv("ROBOT_SIM_TEST_CUVSLAM")=="1","requires native cuVSLAM and RTX GPU")
class NativeStereoInertial(unittest.TestCase):
    def test_only_perturbing_the_imu_changes_the_native_pose(self):
        sequence=list(synthetic_rig_sequence())
        a,baseline=replay_native(sequence,False)
        aa,repeat=replay_native(sequence,False)
        ab,perturbed=replay_native(sequence,True)
        noise=np.max(abs(a[60:]-aa[60:]),axis=0)
        effect=np.max(abs(a[60:]-ab[60:]),axis=0)
        expected=[0,9.80665*math.cos(math.radians(20)),9.80665*math.sin(math.radians(20))]
        evidence=dict(native_mode="Multisensor",stereo_frames=len(sequence),image_hz=20,imu_hz=200,
                      first_changed_sequence=61,gyro_offset_rad_per_s=[0,.22,.4],accel_offset_m_per_s2=[.4,-.25,0],
                      baseline=baseline,repeat=repeat,perturbed=perturbed,
                      after_change_aa_peak_delta_difference_m_m_rad=noise.tolist(),
                      after_change_ab_peak_delta_difference_m_m_rad=effect.tolist())
        for r in (baseline,repeat,perturbed):
            self.assertGreaterEqual(r["valid_deltas"],126)
            self.assertEqual(r["imu_registered"],1490)
        for r in (baseline,repeat):
            self.assertIsNotNone(r["first_gravity_sequence"])
            np.testing.assert_allclose(r["final_gravity_rig_m_per_s2"],expected,atol=.65)
        self.assertGreater(effect[0],max(.02,5*noise[0]))
        self.assertGreater(effect[2],max(.01,3*noise[2]))
        if dst:=os.getenv("ROBOT_SIM_VIO_EVIDENCE"):
            Path(dst).write_text(json.dumps(dict(passed=True,**evidence),indent=2,allow_nan=False)+"\n")


if __name__=="__main__":
    unittest.main()
