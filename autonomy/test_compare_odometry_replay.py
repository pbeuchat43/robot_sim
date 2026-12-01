# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import copy
import json
import math
from pathlib import Path
import tempfile
import unittest

import numpy as np

from compare_odometry_replay import Recording, compare, statistics
from stereo_recording import save_pair


def frame(sequence, delta, epoch=1):
    return dict(sequence=sequence, generation="camera", exposure_ns=10*sequence,
                truth_xy_yaw=[0.,0.,0.], delta=delta, tracking_epoch=epoch,
                valid=delta is not None, reason="tracked" if delta else "lost",
                pan_rad=0., gravity_state="unknown", first_gravity_sequence=None)


class PairedRecordings(unittest.TestCase):
    def test_displacement_uses_preceding_chassis_and_clears_history_at_loss(self):
        rows = [frame(1,None),frame(2,[0.,0.,math.pi/2]),frame(3,[1.,0.,0.]),
                frame(4,None,2),frame(5,[.1,0.,0.],2)]
        report = statistics(rows)
        self.assertEqual(report["valid_increments"],3)
        self.assertEqual(len(report["segments"]),2)
        for actual, expected in zip(report["segments"][0]["endpoint_xy_yaw"],(0.,1.,math.pi/2)):
            self.assertAlmostEqual(actual, expected)
        self.assertEqual(report["segments"][1]["endpoint_xy_yaw"],[.1,0.,0.])
        self.assertEqual(report["segments"][1]["from_sequence"],4)

    def test_compare_requires_identical_stream_and_exact_associations(self):
        a = dict(backend="desktop", input_sha256="a", captures=[frame(1,None),frame(2,[0.,0.,0.])])
        b = dict(copy.deepcopy(a),backend="ros")
        b["captures"][1]["delta"]=[-.1,0.,0.]
        self.assertEqual(compare(a,b)["joint_valid"],1)
        self.assertAlmostEqual(compare(a,b)["maximum_planar_delta_difference_m"],.1)
        b["captures"][1]["exposure_ns"]+=1
        with self.assertRaisesRegex(ValueError,"capture"):
            compare(a,b)
        with self.assertRaisesRegex(ValueError,"digest"):
            compare(a,dict(b,input_sha256="b"))

    def test_repeated_input_offsets_the_two_clocks_and_preserves_stereo_order(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            (folder/"stereo").mkdir()
            (folder/"setup.json").write_text(json.dumps(dict(settings=dict(
                frames=2,camera_model="d455",odometry="vio",record_stereo=True))))
            rows = []
            for sequence in (1,2):
                stamp = sequence*5_000_000
                left = np.full((2,2),sequence,dtype=np.uint8)
                save_pair(folder/"stereo",sequence,left,left+10)
                # Original recording keys exercise the boundary between frozen input and the live API.
                sample = {"timestamp_ns": stamp, "angular_velocity_rad_s": [0., 0., 0.],
                          "specific_force_m_s2": [0., 0., 9.8]}
                rows.append(dict(sequence=sequence,stereo_timestamp_ns=stamp,generation="original",
                                 command={},imu_samples=[sample]))
            rows[0].update(camera_calibration=dict(left=dict(width=2,height=2),base_from_left=np.eye(4).tolist()),
                           imu_calibration=dict(rate_hz=200))
            (folder/"frames.jsonl").write_text("".join(json.dumps(r)+"\n" for r in rows))
            original = Recording(folder)
            recorded = list(original.exposures())
            self.assertEqual(len(recorded), 2)
            self.assertIn("angular_velocity_rad_per_s", recorded[0][0]["imu_samples"][0])
            # Digest produced by the original recorder on these exact input samples and pixels.
            self.assertEqual(original.digest.hexdigest(), "6f7e94ad0c40a698b5de6d56c382dd175320a42d077caffb17016fc62cecc797")
            repeated = Recording(folder,occlusion=[(2,2)],repeat_after_gap=True)
            inputs = list(repeated.exposures())
            self.assertNotEqual(original.digest.hexdigest(),repeated.digest.hexdigest())
            self.assertEqual([r["sequence"] for r,_,_,_ in inputs],[1,2,3,4])
            self.assertEqual([int(left[0,0]) for _,_,left,_ in inputs],[1,0,1,2])
            self.assertEqual([int(right[0,0]) for _,_,_,right in inputs],[11,0,11,12])
            self.assertEqual(inputs[2][0]["stereo_timestamp_ns"]-inputs[1][0]["stereo_timestamp_ns"],2_000_000_000)
            for row,_,_,_ in inputs:
                self.assertEqual(row["imu_samples"][0]["timestamp_ns"],row["stereo_timestamp_ns"])
            rows[1]["imu_samples"][0]["timestamp_ns"]=5_000_000
            (folder/"frames.jsonl").write_text("".join(json.dumps(r)+"\n" for r in rows))
            with self.assertRaisesRegex(ValueError,"IMU discontinuity"):
                list(Recording(folder).exposures())

if __name__ == "__main__":
    unittest.main()
