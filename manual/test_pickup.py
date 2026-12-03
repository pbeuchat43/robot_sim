# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import math
import unittest

from pickup import BodyPose, FRONT_AXLE_X, PAN_PIVOT_M, Pickup, Pose, REAR_AXLE_X, WHEEL_RADIUS
from tracks import get_track


def body_point(pose, x, z):
    forward = x*math.cos(pose.pitch) + z*math.sin(pose.pitch)
    return (pose.x + math.cos(pose.yaw)*forward, pose.y + math.sin(pose.yaw)*forward,
            pose.z - x*math.sin(pose.pitch) + z*math.cos(pose.pitch))


class TowerPickup(unittest.TestCase):
    def setUp(self):
        self.course = get_track('circuit')
        self.start = Pose(1.1, -.95, math.radians(310))
        self.pickup = Pickup(self.start, self.course)

    def test_lift_is_vertical_at_the_tower_and_both_wheels_clear(self):
        p = self.pickup
        gx, _, gz = PAN_PIVOT_M
        first = body_point(p.pose(-1.), gx, gz)
        last = body_point(p.pose(p.lift_end), gx, gz)
        self.assertAlmostEqual(last[2]-first[2], .45)
        self.assertEqual(p.pose(-1.), BodyPose(self.start.x, self.start.y, self.start.yaw))
        for i in range(1, 101):
            pose = p.pose(p.lift_end*i/100)
            hand = body_point(pose, gx, gz)
            self.assertLess(math.dist(hand[:2], first[:2]), 1e-12)
            for axle in (FRONT_AXLE_X, REAR_AXLE_X):
                self.assertGreater(body_point(pose, axle, WHEEL_RADIUS)[2], WHEEL_RADIUS)
        for i in range(11):
            held = p.pose(p.lift_end+(p.carry_end-p.lift_end)*i/10)
            self.assertAlmostEqual(math.degrees(held.pitch), 30.)
            self.assertAlmostEqual(body_point(held, gx, gz)[2], last[2])
        self.assertLessEqual(abs(p.target.yaw-self.start.yaw), math.pi)

    def test_front_first_contact_rear_settles_and_bumper_clears(self):
        p = self.pickup
        self.assertEqual([p.phase(t) for t in (0.,p.lift_end,p.carry_end,p.contact,p.duration)],
                         ['lift','carry','lower','settle','released'])
        self.assertGreater(body_point(p.pose(p.contact-.05), FRONT_AXLE_X, WHEEL_RADIUS)[2], WHEEL_RADIUS)
        at_contact = p.pose(p.contact)
        self.assertAlmostEqual(math.degrees(at_contact.pitch), 20.)
        rear_height = body_point(at_contact, REAR_AXLE_X, WHEEL_RADIUS)[2] - WHEEL_RADIUS
        self.assertGreater(rear_height, .10)
        front_hub = body_point(at_contact, FRONT_AXLE_X, WHEEL_RADIUS)
        self.assertAlmostEqual(front_hub[2], WHEEL_RADIUS)
        for i in range(1, 101):
            pose = p.pose(p.contact+(p.duration-p.contact)*i/100)
            self.assertLess(math.dist(front_hub, body_point(pose, FRONT_AXLE_X, WHEEL_RADIUS)),1e-12)
            rear = body_point(pose, REAR_AXLE_X, WHEEL_RADIUS)[2] - WHEEL_RADIUS
            self.assertLess(rear, rear_height)
            rear_height = rear
            # Lowest front bumper rib in the CAD, including its 3 mm tube radius.
            self.assertGreater(body_point(pose, .250, .039)[2] - .003, 0.)
        self.assertAlmostEqual(rear_height, 0.)
        self.assertEqual(p.pose(p.duration+1.), BodyPose(p.target.x, p.target.y, p.target.yaw))

    def test_continuity_across_animation_phases_and_release(self):
        p = self.pickup
        dt = .001
        for boundary in (0.,p.lift_end,p.carry_end,p.contact,p.duration):
            samples = [p.pose(boundary+i*dt) for i in (-2,-1,0,1,2)]
            for axis in ('x','y','z','pitch','yaw'):
                a,b,c,d,e = (getattr(pose,axis) for pose in samples)
                self.assertLess(abs((d-b)/(2*dt)), .0001)
                self.assertLess(abs((c-2*b+a)/dt**2), .2)
                self.assertLess(abs((e-2*d+c)/dt**2), .2)

    def test_return_uses_nearest_surveyed_point_and_its_forward_heading(self):
        for name in ('technical-scaled','technical','circuit','s-bend','random-42'):
            course = get_track(name)
            x,y,yaw = course.pose(.63*course.length_m)
            start = Pose(x-.82*math.sin(yaw),y+.82*math.cos(yaw),yaw+math.pi-.1)
            parked = Pickup(start,course).target
            self.assertAlmostEqual(parked.x, x)
            self.assertAlmostEqual(parked.y, y)
            self.assertAlmostEqual(math.remainder(parked.yaw-yaw, math.tau), 0.)
        road = get_track('s-bend')
        for end, direction in ((0.,-1), (road.length_m,1)):
            x,y,yaw = road.pose(end)
            outside = Pose(x+direction*math.cos(yaw), y+direction*math.sin(yaw), yaw)
            target = Pickup(outside,road).target
            self.assertGreater(math.hypot(target.x-x,target.y-y), FRONT_AXLE_X)
            self.assertAlmostEqual(math.remainder(target.yaw-yaw,math.tau), 0.)
