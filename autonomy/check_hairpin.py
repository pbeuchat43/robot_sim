#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Check the original technical hairpin with survey guidance and the limited bicycle plant.

Run with the autonomous policy's Python dependencies (NumPy and SciPy).
The command prints the reproducible result as JSON and exits nonzero on failure.
"""
from dataclasses import dataclass
import json
import math

from courses import WIDTH_M, get_course
from evaluate import SurveyProjection, footprint_clearance
from plant import Actuators, LATERAL_ACCEL_M_PER_S2, Pose, STEER_RATE_RAD_PER_S, SUBSTEPS_PER_S, WHEELBASE_M, step
from policy import MAX_STEERING
from render_drive import MAX_STEERING_RAD

SPEED_M_PER_S = .5
LOOKAHEAD_M = .25
CONTROL_HZ = 30
SUBSTEPS = math.ceil(SUBSTEPS_PER_S / CONTROL_HZ)
DT = 1 / (CONTROL_HZ * SUBSTEPS)
HALF_WHEELBASE = WHEELBASE_M / 2


@dataclass
class Sample:
    pose: Pose
    state: Actuators
    rear_x: float
    rear_y: float
    rear_station: float


def sample(pose, state, road):
    rear_x = pose.x - HALF_WHEELBASE * math.cos(pose.yaw)
    rear_y = pose.y - HALF_WHEELBASE * math.sin(pose.yaw)
    station, _ = road.project(rear_x, rear_y)
    return Sample(pose, state, rear_x, rear_y, station)


def traverse(course, road, start, finish):
    x, y, yaw = course.pose(start)
    pose = Pose(x + HALF_WHEELBASE * math.cos(yaw), y + HALF_WHEELBASE * math.sin(yaw), yaw)
    current = sample(pose, Actuators(), road)
    samples = [current]
    while current.rear_station < finish:
        x, y, _ = course.pose(current.rear_station + LOOKAHEAD_M)
        dx, dy = x - current.rear_x, y - current.rear_y
        lateral = dy * math.cos(current.pose.yaw) - dx * math.sin(current.pose.yaw)
        pursuit = math.atan2(2 * WHEELBASE_M * lateral, dx*dx + dy*dy)
        steering = min(MAX_STEERING, max(-MAX_STEERING, pursuit))

        # Hold the command for 1/30 s. Expose the same seven substeps used by
        # plant.step(..., 1/30, "limited") so clearance is checked within the interval.
        for _ in range(SUBSTEPS):
            pose, state = step(current.pose, current.state, SPEED_M_PER_S, steering, DT, "limited")
            following = sample(pose, state, road)
            if following.rear_station <= current.rear_station:
                raise ValueError("Rear axle stopped advancing along the surveyed centerline")
            samples.append(following)
            current = following
        if len(samples) * DT > 30:
            raise ValueError("Vehicle failed to clear the surveyed hairpin within 30 s")
    return samples


def yaw_at(samples, station):
    for a, b in zip(samples, samples[1:]):
        if a.rear_station <= station <= b.rear_station:
            fraction = (station - a.rear_station) / (b.rear_station - a.rear_station)
            return a.pose.yaw + fraction * (b.pose.yaw - a.pose.yaw)
    raise ValueError(f"Station {station} lies outside the driven interval")


def check():
    course = get_course("technical")
    road = SurveyProjection(course)
    index, turn = max(enumerate(course.segments), key=lambda entry: abs(entry[1].curvature))
    entrance = sum(segment.length for segment in course.segments[:index])
    exit_station = entrance + turn.length
    samples = traverse(course, road, entrance - 1.5, exit_station + 1.5)
    on_arc = [s for s in samples if entrance <= s.rear_station <= exit_station]
    witness = .2  # Both witnesses are on the tangent straights adjoining the arc.

    clearances = [footprint_clearance((s.pose.x, s.pose.y, s.pose.yaw), road, course.cones) for s in samples]
    # Every point of the 560 x 290 mm rectangle moves no faster than the rear axle speed
    # plus yaw rate times distance to the furthest corner. The nearest time sample is <= DT/2 away.
    corner_radius = math.hypot(.280 + HALF_WHEELBASE, .145)
    point_speed_bound = SPEED_M_PER_S * (1 + corner_radius * math.tan(MAX_STEERING) / WHEELBASE_M)
    allowance = point_speed_bound * DT / 2
    lane = min(value[1] for value in clearances) - allowance  # includes perimeter-sampling allowance
    cone = min(value[2] for value in clearances) - allowance  # exact rectangle-to-flange gap at samples
    turn_yaw = math.degrees(yaw_at(samples, exit_station) - yaw_at(samples, entrance))
    tangent_yaw = math.degrees(yaw_at(samples, exit_station + witness) - yaw_at(samples, entrance - witness))
    nominal_yaw = math.degrees(turn.curvature * turn.length)
    min_speed = min(s.state.speed_m_per_s for s in on_arc)
    peak_steering = max(abs(s.state.steering_rad) for s in samples)
    peak_slew = max(abs(b.state.steering_rad - a.state.steering_rad) / DT for a,b in zip(samples,samples[1:]))
    peak_lateral = max(abs(s.state.telemetry("limited")["lateral_accel_m_per_s2"]) for s in samples)
    passed = (lane > 0 and cone > 0 and abs(tangent_yaw - nominal_yaw) < 2 and min_speed >= .99*SPEED_M_PER_S
              and peak_steering <= MAX_STEERING <= MAX_STEERING_RAD and peak_slew <= STEER_RATE_RAD_PER_S + 1e-9
              and peak_lateral <= LATERAL_ACCEL_M_PER_S2)
    return dict(
        passed=passed, course=course.name, guidance="rear-axle pure pursuit of the surveyed centerline",
        plant="limited", wheelbase_m=WHEELBASE_M, footprint_m=[.560,.290], lane_width_m=WIDTH_M,
        tested_rear_axle_stations_m=[samples[0].rear_station,samples[-1].rear_station],
        arc_stations_m=[entrance,exit_station], arc_radius_m=1/abs(turn.curvature), survey_arc_yaw_deg=nominal_yaw,
        achieved_arc_yaw_deg=turn_yaw, tangent_witness_offset_m=witness, achieved_tangent_to_tangent_yaw_deg=tangent_yaw,
        control_hz=CONTROL_HZ, survey_lookahead_m=LOOKAHEAD_M, max_sample_interval_s=DT,
        requested_speed_m_per_s=SPEED_M_PER_S, achieved_arc_speed_range_m_per_s=[min_speed,max(s.state.speed_m_per_s for s in on_arc)],
        policy_command_clamp_rad=MAX_STEERING, renderer_command_guard_rad=MAX_STEERING_RAD,
        plant_absolute_steering_limit_rad=None, plant_steering_rate_limit_rad_per_s=STEER_RATE_RAD_PER_S, plant_lateral_accel_limit_m_per_s2=LATERAL_ACCEL_M_PER_S2,
        measured_vehicle_steering_lock_rad=None, peak_realized_steering_rad=peak_steering,
        peak_realized_steering_rate_rad_per_s=peak_slew, peak_realized_lateral_accel_m_per_s2=peak_lateral, between_samples_clearance_allowance_m=allowance,
        swept_lane_margin_lower_bound_m=lane, swept_cone_flange_clearance_lower_bound_m=cone)


if __name__ == "__main__":
    result = check()
    print(json.dumps(result, indent=2, allow_nan=False))
    raise SystemExit(0 if result["passed"] else 1)
