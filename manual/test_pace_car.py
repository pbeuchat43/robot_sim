# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
from bisect import bisect_right
from itertools import accumulate
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "autonomy"))
from courses import get_course
from pace_car import PaceCar


class PaceCarMotion(unittest.TestCase):
    def test_appears_ahead_and_obeys_live_speed_changes(self):
        car = PaceCar("technical-scaled")
        self.assertEqual((car.pose.x, car.pose.y, car.pose.yaw, car.speed_m_per_s), (2., 0., 0., 0.))
        car.advance(1., 5., math.inf)
        self.assertAlmostEqual(car.speed_m_per_s, 2.5)
        self.assertAlmostEqual(car.station_m, 3.25)
        car.advance(.5, 0., math.inf)
        self.assertAlmostEqual(car.speed_m_per_s, 1.)
        car.advance(2., 0., math.inf)
        self.assertEqual(car.speed_m_per_s, 0.)
        self.assertAlmostEqual(car.station_m, 3.25 + 2.5**2 / (2*3.))
        car.advance(5., 5., math.inf)
        self.assertAlmostEqual(car.speed_m_per_s, 5.)

    def test_brakes_in_advance_and_respects_acceleration_in_all_bends(self):
        for name in ("circuit", "technical", "technical-scaled", "s-bend"):
            with self.subTest(course=name):
                road = get_course(name)
                car = PaceCar(name)
                boundaries = list(accumulate(s.length for s in road.segments))
                last = car.pose
                braked_before_bend = False
                prev_speed = car.speed_m_per_s
                for _ in range(7000):
                    car.advance(.02, 5., 2.)
                    ds = math.hypot(car.pose.x-last.x, car.pose.y-last.y)
                    self.assertLessEqual(ds, .100001)
                    self.assertLess(abs(car.pose.yaw-last.yaw), .12)
                    i = min(bisect_right(boundaries, car.station_m), len(boundaries)-1)
                    curve = abs(road.segments[i].curvature)
                    self.assertLessEqual(curve*car.speed_m_per_s**2, 2.+1e-6)
                    self.assertLessEqual(car.speed_m_per_s - prev_speed, .050001)
                    self.assertGreaterEqual(car.speed_m_per_s - prev_speed, -.060001)
                    if not curve and i+1<len(boundaries) and road.segments[i+1].curvature:
                        braked_before_bend |= car.speed_m_per_s < prev_speed - .001
                    last, prev_speed = car.pose, car.speed_m_per_s
                    if car.distance_m > road.length_m or (not road.closed and car.station_m >= road.length_m-1e-8):
                        break
                self.assertTrue(braked_before_bend)
                if road.closed:
                    self.assertGreater(car.distance_m, road.length_m)
                    x,y,yaw = road.pose(car.station_m)
                    self.assertLess(math.hypot(x-car.pose.x, y-car.pose.y), 1e-8)
                    self.assertAlmostEqual(math.cos(yaw-car.pose.yaw), 1.)
                else:
                    self.assertAlmostEqual(car.station_m, road.length_m)
                    self.assertAlmostEqual(car.speed_m_per_s, 0., places=5)
                    end = car.pose
                    car.advance(10., 5., math.inf)
                    self.assertEqual(car.pose, end)

    def test_irregular_capture_steps_preserve_speed_and_track_position(self):
        for corner_limit in (1., 7.84, math.inf):
            a, b = PaceCar("technical"), PaceCar("technical")
            for dt, speed in [(17.3, 4.), (.37, .2), (8.7, 5.), (27., 3.)]:
                a.advance(dt, speed, corner_limit)
                for _ in range(100):
                    b.advance(dt/100, speed, corner_limit)
                self.assertAlmostEqual(a.station_m, b.station_m, places=6)
                self.assertAlmostEqual(a.speed_m_per_s, b.speed_m_per_s, places=6)

    def test_infinite_cornering_limit_keeps_full_speed_through_turns(self):
        car = PaceCar("circuit")
        car.advance(16., 5., math.inf)
        self.assertAlmostEqual(car.distance_m, 5.+14.*5.)
        self.assertAlmostEqual(car.speed_m_per_s, 5.)
