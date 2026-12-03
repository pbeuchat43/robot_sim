# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Prescribed camera-tower pickup and front-wheels-first return to a surveyed track."""
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.extend((str(ROOT / "autonomy"), str(ROOT / "models")))
from campus_dimensions import FRONT_AXLE_X, REAR_AXLE_X, WHEEL_RADIUS
from evaluate import SurveyProjection
from handling_fixture import BodyPose, smooth_fraction
from pan_servo import PAN_PIVOT_M
from plant import Pose
from policy_parameters import PARAMS


LIFT_HEIGHT_M = .45
HANG_PITCH = math.radians(30.)
# Ease the nose up on approach so the projecting front bumper clears the ground.
CONTACT_PITCH = math.radians(20.)


def pivot_offset(x, z, pitch):
    """Chassis translation (forward, up) to pitch around a fixed body point."""
    c, s = math.cos(pitch), math.sin(pitch)
    return x*(1.-c) - z*s, x*s + z*(1.-c)


def forward_point(pose, distance):
    return pose.x + distance*math.cos(pose.yaw), pose.y + distance*math.sin(pose.yaw)


class Pickup:
    """A hand raises the tower, carries the hanging car, then lowers and levels it."""
    def __init__(self, source, track):
        self.source = source
        station, _ = SurveyProjection(track).project(source.x, source.y)
        if not track.closed:
            rear_margin = -REAR_AXLE_X + PARAMS.vehicle.rear_overhang_m
            front_margin = FRONT_AXLE_X + PARAMS.vehicle.front_overhang_m
            station = min(max(station, rear_margin), track.length_m - front_margin)
        x, y, yaw = track.pose(station)
        self.turn = math.remainder(yaw-source.yaw, math.tau)
        self.target = Pose(x, y, source.yaw+self.turn)

        # While suspended the yaw rotation is about the hand at the mast shaft.
        grip_x, _, grip_z = PAN_PIVOT_M
        mast_dx, mast_dz = pivot_offset(grip_x, grip_z, HANG_PITCH)
        hub_dx, hub_dz = pivot_offset(FRONT_AXLE_X, WHEEL_RADIUS, HANG_PITCH)
        self.start_grip = forward_point(source, grip_x)
        self.end_grip = forward_point(self.target, hub_dx+grip_x-mast_dx)
        self.hang_z = LIFT_HEIGHT_M + mast_dz
        self.front_clearance = self.hang_z - hub_dz
        self.lift_end = 1.
        self.carry_end = self.lift_end + max(1.2, math.dist(self.start_grip, self.end_grip)/.85,
                                             abs(self.turn)/math.radians(90.))
        self.contact = self.carry_end + 1.
        self.duration = self.contact + .75

    def phase(self, elapsed):
        for end, name in ((self.lift_end, "lift"), (self.carry_end, "carry"),
                          (self.contact, "lower"), (self.duration, "settle")):
            if elapsed < end:
                return name
        return "released"

    def pose(self, elapsed):
        if elapsed < self.lift_end:
            f = smooth_fraction(elapsed, self.lift_end)
            pitch = HANG_PITCH*f
            dx, dz = pivot_offset(PAN_PIVOT_M[0], PAN_PIVOT_M[2], pitch)
            x, y = forward_point(self.source, dx)
            return BodyPose(x, y, self.source.yaw, LIFT_HEIGHT_M*f+dz, pitch=pitch)
        if elapsed < self.carry_end:
            f = smooth_fraction(elapsed-self.lift_end, self.carry_end-self.lift_end)
            yaw = self.source.yaw + self.turn*f
            gx, gy = (a + (b-a)*f for a, b in zip(self.start_grip, self.end_grip))
            reach = PAN_PIVOT_M[0]*math.cos(HANG_PITCH) + PAN_PIVOT_M[2]*math.sin(HANG_PITCH)
            return BodyPose(gx-reach*math.cos(yaw), gy-reach*math.sin(yaw), yaw, self.hang_z, pitch=HANG_PITCH)

        # Keep the front hub above its final position. At touchdown its height
        # is one tire radius; the rear wheels descend as the body turns about it.
        if elapsed < self.contact:
            f = smooth_fraction(elapsed-self.carry_end, self.contact-self.carry_end)
            pitch = HANG_PITCH + (CONTACT_PITCH-HANG_PITCH)*f
            clearance = self.front_clearance*(1.-f)
        else:
            f = smooth_fraction(elapsed-self.contact, self.duration-self.contact)
            pitch = CONTACT_PITCH*(1.-f)
            clearance = 0.
        dx, dz = pivot_offset(FRONT_AXLE_X, WHEEL_RADIUS, pitch)
        x, y = forward_point(self.target, dx)
        return BodyPose(x, y, self.target.yaw, dz+clearance, pitch=pitch)
