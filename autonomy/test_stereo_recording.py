# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np


class StereoCapture(unittest.TestCase):
    def test_both_original_mono_images_round_trip_losslessly(self):
        from stereo_recording import save_pair, read_pair
        a = np.arange(12, dtype=np.uint8).reshape(3, 4)
        b = np.flip(a, axis=1)
        with TemporaryDirectory() as temp:
            folder = Path(temp)
            save_pair(folder, 1, a, b)
            left, right = read_pair(folder, 1, width=4, height=3)
            np.testing.assert_array_equal(left, a)
            np.testing.assert_array_equal(right, b)
            with self.assertRaises(ValueError):
                read_pair(folder, 1, width=3, height=4)

    def test_longitudinal_perturbation_preserves_order_and_lateral_displacements(self):
        from stereo_experiment import perturbed_positions
        positions = [(i, .04) for i in range(12)]
        row = dict(name='left outer', points=[(0,0), (11,0)])
        cones = [dict(row=row['name'], nominal=(i,0), xy=xy, normal=(0,1), station_m=i,
                      jitter_m=.04, knock_m=0.) for i,xy in enumerate(positions)]
        after = np.array(perturbed_positions(cones, [row]))
        np.testing.assert_allclose(after[:,1], .04)
        np.testing.assert_allclose(after[[0,-1]], [positions[0],positions[-1]])
        self.assertGreater(np.std(np.diff(after[:,0])), .05)
        self.assertTrue((np.diff(after[:,0]) > .3).all())

    def test_replay_rejects_a_contiguous_but_incomplete_log(self):
        import json
        from types import SimpleNamespace
        from unittest.mock import MagicMock, patch
        from stereo_experiment import replay
        from stereo_recording import save_pair
        eye = dict(width=4,height=3,fx=3.,fy=3.,cx=2.,cy=1.)
        cal = dict(left=eye,right=eye,baseline_m=.1,base_from_left=[],left_from_right=[])
        row = dict(sequence=1,camera_calibration=cal,imu_calibration={},imu_samples=[],
                   stereo_timestamp_ns=0,truth_xy_yaw=[0.,0.,0.])
        vo = MagicMock()
        vo.return_value.update.return_value = dict(valid=False,gravity_rig_m_per_s2=None)
        with TemporaryDirectory() as temp, patch.dict("sys.modules", {"odometry":SimpleNamespace(StereoVO=vo)}):
            folder = Path(temp)
            (folder/"stereo").mkdir()
            (folder/"capture.json").write_text(json.dumps({"frames":2}))
            (folder/"frames.jsonl").write_text(json.dumps(row)+"\n")
            a = np.zeros((3,4),dtype=np.uint8)
            for sequence in (1,2):
                save_pair(folder/"stereo",sequence,a,a)
            with self.assertRaisesRegex(ValueError, "expected 2"):
                replay(folder)

    def test_full_native_replay_accepts_the_declared_number_of_valid_images(self):
        import json
        from types import SimpleNamespace
        from unittest.mock import MagicMock, patch
        from stereo_experiment import replay
        from stereo_recording import save_pair
        eye = dict(width=4,height=3,fx=3.,fy=3.,cx=2.,cy=1.)
        rig = dict(left=eye,right=eye,baseline_m=.1,base_from_left=[],left_from_right=[])
        vo = MagicMock()
        vo.return_value.update.side_effect = [
            dict(valid=False,gravity_rig_m_per_s2=None),
            dict(valid=True,gravity_rig_m_per_s2=None,delta=[.03,0.,0.])]
        rows = [dict(sequence=i+1,camera_calibration=rig,imu_calibration={},imu_samples=[],
                     stereo_timestamp_ns=i*33_333_333,truth_xy_yaw=[i*.03,0.,0.]) for i in range(2)]
        with TemporaryDirectory() as temp, patch.dict("sys.modules", {"odometry":SimpleNamespace(StereoVO=vo)}):
            folder = Path(temp)
            (folder/"stereo").mkdir()
            (folder/"setup.json").write_text(json.dumps({"settings":{"frames":2}}))
            (folder/"frames.jsonl").write_text("".join(json.dumps(row)+"\n" for row in rows))
            a = np.zeros((3,4),dtype=np.uint8)
            for sequence in (1,2):
                save_pair(folder/"stereo",sequence,a,a)
            result = replay(folder)
            self.assertEqual((result["frames"], result["valid_increments"]),(2,1))
            self.assertEqual(result["maximum_increment_translation_error_m"],0.)
            # Record different capture-time extrinsics and distinct raw/chassis IMU samples.
            # Native VIO must receive the moving camera's raw IMU and estimated camera pose.
            yaw = .4
            extrinsic = [[np.cos(yaw),-np.sin(yaw),0.,0.],[np.sin(yaw),np.cos(yaw),0.,0.],
                         [0.,0.,1.,0.],[0.,0.,0.,1.]]
            for row, matrix in zip(rows,[np.eye(4).tolist(),extrinsic]):
                row.update(pan={"base_from_left":matrix}, imu_samples=["native"], chassis_imu_samples=["chassis"])
            (folder/"frames.jsonl").write_text("".join(json.dumps(row)+"\n" for row in rows))
            vo.return_value.update.side_effect = [dict(valid=False,gravity_rig_m_per_s2=None)]*2
            replay(folder)
            last = vo.return_value.update.call_args
            self.assertEqual(last.args[3],["native"])
            np.testing.assert_allclose(last.kwargs["base_from_left"],extrinsic)
