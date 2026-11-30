# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import unittest
from unittest.mock import Mock, patch
import numpy as np


def ns(stamp):
    return stamp.sec*10**9+stamp.nanosec


class RosStereoImu(unittest.TestCase):
    def test_sensor_times_optical_frames_projection_and_publication_order(self):
        try:
            from imu_publisher import CameraImuPublisher
        except ImportError:
            self.skipTest("requires ROS Jazzy and scipy")
        calls = []
        def create(_,topic,qos):
            pub=Mock()
            pub.publish.side_effect=lambda msg:calls.append((topic,msg))
            return pub
        node=Mock()
        node.create_publisher.side_effect=create
        with patch("imu_publisher.StaticTransformBroadcaster") as tf:
            sensor=CameraImuPublisher(node,"/test")
        left=np.array([[0,1,2],[3,4,5]],dtype=np.uint8)
        right=255-left
        calibration=dict(frame_id="front_camera_imu",left_from_imu=[
            [0,-1,0,.0325],[0,0,-1,0],[1,0,0,0],[0,0,0,1]])
        for i,host in enumerate((2_500_000_000,2_790_000_000)):
            t=2_000_000_000+i*100_000_000
            meta=dict(acquisition_ns=host,stereo_timestamp_ns=t,imu_calibration=calibration,
                      optical_frame="front_camera_left_optical",stereo_baseline_m=.065,
                      width=3,height=2,fx=4.,fy=5.,cx=1.5,cy=1.,
                      imu_samples=[dict(timestamp_ns=t-j,angular_velocity_rad_s=[0.,0.,.5],
                                        specific_force_m_s2=[0.,0.,9.81]) for j in (5_000_000,0)])
            sensor.publish(meta,8_000_000_000,left,right)
        self.assertEqual(tf.return_value.sendTransform.call_count,1)
        transforms=tf.return_value.sendTransform.call_args.args[0]
        self.assertEqual(len(transforms),2)
        self.assertTrue(all(m.header.frame_id=="front_camera_left_optical" for m in transforms))
        by_child={m.child_frame_id:m.transform for m in transforms}
        self.assertAlmostEqual(by_child["front_camera_right_optical"].translation.x,.065)
        self.assertAlmostEqual(by_child["front_camera_right_optical"].rotation.w,1.)
        self.assertAlmostEqual(by_child["front_camera_imu"].translation.x,.0325)
        for i in (0,1):
            batch=calls[i*6:i*6+6]
            self.assertEqual([t for t,_ in batch[:2]],["/test/camera/imu/combined"]*2)
            stamp=10_500_000_000+i*100_000_000
            self.assertEqual([ns(m.header.stamp) for _,m in batch[:2]],[stamp-5_000_000,stamp])
            camera=dict(batch[2:])
            self.assertTrue(all(ns(m.header.stamp)==stamp for m in camera.values()))
            for side,pixels in (("left",left),("right",right)):
                img=camera[f"/test/camera/stereo/{side}/image"]
                info=camera[f"/test/camera/stereo/{side}/camera_info"]
                self.assertEqual(img.header,info.header)
                self.assertEqual(img.header.frame_id,f"front_camera_{side}_optical")
                self.assertEqual(img.data.tobytes(),pixels.tobytes())
                self.assertEqual((img.encoding,img.step,img.height,img.width),("mono8",3,2,3))
                self.assertEqual(list(info.k),[4.,0.,1.5,0.,5.,1.,0.,0.,1.])
                self.assertAlmostEqual(info.p[3],-.065*4. if side=="right" else 0.)
                self.assertEqual(list(info.r),[1.,0.,0.,0.,1.,0.,0.,0.,1.])


if __name__=="__main__":
    unittest.main()
