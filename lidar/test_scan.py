# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Regression checks for signed angles, surveyed distances, missing returns and acquisition stamps."""
import math
import unittest

from bridge import laser_scan
from verify import check_pose, check_scan
from bridge import transform


def ideal_source():
    """Construct a small deterministic test input without using the sensor or checker code."""
    distances = []
    for idx in range(500):
        a = math.tau * (250-idx) / 500
        vx,vy = math.cos(a),math.sin(a)
        hits = []
        if vx>0 and abs(2*vy/vx)<=2:
            hits.append(2/vx)
        for x,y,r in ((1.1,.5,.075),(1.4,-.7,.10)):
            along = vx*x+vy*y
            det = along**2-(x*x+y*y-r*r)
            if det >= 0 and along > 0:
                hits.append(along-math.sqrt(det))
        distances.append(min(hits) if hits else None)
    return dict(frame_id="lidar_link", acquisition_ns=1_100_000_000, angle_min=math.pi,
                angle_increment=-math.tau/500, ranges=distances, range_min=.05, range_max=12.0,
                scan_time=.10, time_increment=.0002)


class C1Tests(unittest.TestCase):
    def test_acquisition_stamp_fields_and_first_and_last_bins(self):
        data=ideal_source()
        scan=laser_scan(data, 4_000_000_000)
        self.assertEqual((scan.header.stamp.sec,scan.header.stamp.nanosec),(5,100_000_000))
        self.assertEqual(scan.ranges[0],math.inf)
        self.assertEqual(scan.ranges[250],2)
        self.assertAlmostEqual(scan.angle_max,-math.pi+math.tau/500)
        result=check_scan(scan,(.20,0,.14))
        self.assertLess(result["posts"]["right"]["measured_bearing_deg"],0)
        self.assertGreater(result["posts"]["left"]["measured_bearing_deg"],0)

    def test_reversed_angles_or_out_of_range_returns_fail(self):
        data=ideal_source()
        data["ranges"] = [data["ranges"][(-i)%500] for i in range(500)]
        with self.assertRaises(ValueError):
            check_scan(laser_scan(data,0),(.20,0,.14))
        for r in (0, -math.inf, math.nan, 12.01):
            data["ranges"][0]=r
            with self.assertRaises(ValueError): laser_scan(data,0)

    def test_rolling_timing_and_clear_sectors(self):
        data=ideal_source()
        data["time_increment"]=0.
        with self.assertRaisesRegex(ValueError,"ray timing"):
            check_scan(laser_scan(data,0),(.20,0,.14))
        scan=laser_scan(ideal_source(),0)
        scan.ranges[354]=1.0
        with self.assertRaisesRegex(ValueError,"clear lateral"):
            check_scan(scan,(.20,0,.14))

    def test_wrong_tf_height_or_orientation_fails(self):
        stamp=laser_scan(ideal_source(),0).header.stamp
        for xyz,q in (((.20,0,.15),(0,0,0,1)),((.20,0,.14),(0,0,1,0))):
            msg=transform("base_link","lidar_link",xyz,q,stamp)
            with self.assertRaises(ValueError):
                check_pose(msg,"base_link","lidar_link",(.20,0,.14))


if __name__ == "__main__":
    unittest.main()
