# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as Obj
import numpy as np

from ros_odometry import motion_history, prepare_ros
from camera_setup import OPTICAL_FROM_BODY


def pair(seq):
    stamp = Obj(sec=80, nanosec=seq)
    def ref(side):
        return Obj(source_id="camera", generation="g", stream_id=side, sequence=seq,
                   clock_domain="linux_monotonic:boot", acquisition_ns=700+seq,
                   exposure_midpoint_ns=500+seq, unix_offset_ns=79_999_999_500)
    return Obj(left=ref("stereo_left"), right=ref("stereo_right"), calibration_id="cal", header=Obj(stamp=stamp),
               pairing_tolerance_ns=1_000_000)


def estimate(capture, epoch=1):
    pose = Obj(position=Obj(x=.1*capture.left.sequence,y=0.,z=0.),orientation=Obj(x=0.,y=0.,z=0.,w=1.))
    odom = Obj(header=Obj(stamp=capture.header.stamp,frame_id="odom"),child_frame_id="front_camera_stereo_body",
               pose=Obj(pose=pose))
    return Obj(schema_version=2,capture=capture,odometry=odom,mode="vio",configuration_id="id",
               published_ns=800+capture.left.sequence,estimator_generation="estimator",association_epoch=epoch,
               sequence=capture.left.sequence, tracking_start_stamp_ns=80_000_000_001,
               gravity_state=2,first_gravity_stamp_ns=80_000_000_001,first_gravity_capture_known=True,
               first_gravity_capture=pair(1).left,covariance_known=False,visual_support_known=False)


class RosMotionTests(unittest.TestCase):
    def test_geometry_and_continuity(self):
        history = motion_history("vio", "id")
        base_from_left = np.linalg.inv(OPTICAL_FROM_BODY)
        def feed(seq, epoch=1):
            c=pair(seq)
            return history.update(c,estimate(c,epoch),base_from_left,100*seq)
        self.assertFalse(feed(1)["valid"])
        self.assertAlmostEqual(feed(2)["delta"][0],.1)
        self.assertFalse(feed(4)["valid"])
        gap = feed(5,2)
        self.assertFalse(gap["valid"])
        self.assertFalse(gap["native_tracker_restarted"])
        self.assertEqual(feed(6,2)["first_gravity_sequence"],1)

    def test_pan_motion_of_a_stationary_chassis_cancels(self):
        from scipy.spatial.transform import Rotation
        history = motion_history("vio","id")
        for seq,angle in enumerate((0.,.2),1):
            capture = pair(seq)
            e = estimate(capture)
            base_body = np.eye(4)
            base_body[:3,:3] = Rotation.from_euler("z",angle).as_matrix()
            base_body[:3,3] = [-.135+.02*np.cos(angle), .02*np.sin(angle), .34]
            pose = e.odometry.pose.pose
            pose.position.x,pose.position.y,pose.position.z = base_body[:3,3]
            q = pose.orientation
            q.x,q.y,q.z,q.w = Rotation.from_matrix(base_body[:3,:3]).as_quat()
            motion = history.update(capture,e,base_body @ np.linalg.inv(OPTICAL_FROM_BODY),seq*100)
        self.assertTrue(motion["valid"])
        np.testing.assert_allclose(motion["delta"],np.zeros(3),atol=1e-12)

    def test_mismatched_capture_and_missing_pose_break_the_baseline(self):
        history = motion_history("vio","id")
        base = np.linalg.inv(OPTICAL_FROM_BODY)
        c1,c2,c3,c4 = (pair(s) for s in range(1,5))
        history.update(c1,estimate(c1),base,100)
        bad = history.update(c2,estimate(c1),base,200)
        self.assertEqual(bad["reason"],"estimate_identity_mismatch")
        self.assertFalse(history.update(c3,None,base,300)["valid"])
        self.assertFalse(history.update(c4,estimate(c4),base,400)["valid"])

    def test_late_pose_cannot_replace_the_current_baseline(self):
        history = motion_history("vio","id")
        base = np.linalg.inv(OPTICAL_FROM_BODY)
        for seq in (1,2,1,3):
            cap = pair(seq)
            result = history.update(cap,estimate(cap),base,seq*100)
            if seq==1:
                self.assertFalse(result["valid"])
        self.assertTrue(result["valid"])
        self.assertAlmostEqual(result["delta"][0],.1)

    def test_first_gravity_accepts_only_an_admitted_left_to_later_eye_skew(self):
        cap = pair(4)
        for skew,expected in ((0,1), (750_000,1),(1_000_000,1),(-1,None),(1_000_001,None)):
            with self.subTest(skew=skew):
                history = motion_history("vio","id")
                e = estimate(cap)
                e.first_gravity_stamp_ns += skew
                row = history.update(cap,e,np.linalg.inv(OPTICAL_FROM_BODY),400)
                self.assertEqual(row["first_gravity_sequence"],expected)

    def test_configuration_requires_install(self):
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaisesRegex(ValueError,"ROS odometry prefix"):
                prepare_ros(Path(tmp), Path(tmp), "/sim", "vo")
