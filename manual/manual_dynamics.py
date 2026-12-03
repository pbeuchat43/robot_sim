# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Planar manual-driving plant with finite tire grip or ideal rolling constraints."""
from bisect import bisect_left
from dataclasses import dataclass, replace
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.extend((str(ROOT / "autonomy"), str(ROOT / "models")))
from campus_dimensions import WHEEL_CENTRE_Y
from plant import (ACCEL_M_PER_S2, BRAKE_M_PER_S2, LATERAL_ACCEL_M_PER_S2, Pose, STEER_RATE_RAD_PER_S,
                   SUBSTEPS_PER_S, WHEELBASE_M, arc)


HALF_WHEELBASE_M = WHEELBASE_M / 2
MIN_TRACTION_M_PER_S2 = 1.
# A provisional rear lateral-force limit makes throttle-on oversteer possible.
# Full straight-line drive/braking grip remains available on both axles.
REAR_LATERAL_GRIP = .80


@dataclass(frozen=True)
class MotionState:
    # Velocity at the axle midpoint, expressed in chassis-forward and chassis-left axes.
    speed_m_per_s: float = 0.
    steering_rad: float = 0.
    lateral_m_per_s: float = 0.
    yaw_rate_rad_per_s: float = 0.
    front_left_travel_m: float = 0.
    front_right_travel_m: float = 0.

    @property
    def rear_lateral_m_per_s(self):
        return self.lateral_m_per_s - HALF_WHEELBASE_M*self.yaw_rate_rad_per_s


def traction_limit(grip):
    """Total horizontal tire force per unit mass in m/s². Slider midpoint matches the old cap."""
    if not 0 <= grip <= 1:
        raise ValueError("grip must be in [0, 1]")
    if grip == 1:
        return math.inf
    return MIN_TRACTION_M_PER_S2 + (LATERAL_ACCEL_M_PER_S2-MIN_TRACTION_M_PER_S2)*grip/(1-grip)


def corner_accel_limit(grip):
    """Estimated first-slip lateral acceleration in a steady turn, off throttle and brakes."""
    # With equal axle loads, the rear tires reach their lateral limit first.
    return REAR_LATERAL_GRIP * traction_limit(grip)


def tire_impulse(drive, lateral, limit, lateral_grip=1.):
    """Apply a friction ellipse to the drive/braking and lateral impulses at an axle."""
    magnitude = math.hypot(drive, lateral/lateral_grip)
    if magnitude > limit:
        return drive*limit/magnitude, lateral*limit/magnitude
    return drive, lateral


def dynamic_step(pose, state, drive_delta, steer_mid, steer_end, h, max_accel):
    # Two equal mass shares at the axles give Iz / m = a² with a = half-wheelbase.
    # The lateral impulse at one axle then produces no lateral velocity at the
    # other axle. All impulses below are divided by total vehicle mass (m/s).
    a = HALF_WHEELBASE_M
    u, v, r = state.speed_m_per_s, state.lateral_m_per_s, state.yaw_rate_rad_per_s
    c, s = math.cos(steer_mid), math.sin(steer_mid)
    drive = drive_delta/2
    # Account for the wheel normals rotating during the step. The body-frame
    # derivative of an inertially fixed velocity has components (r*v, -r*u).
    trial_u = u + r*v*h + drive*(1+c)
    trial_v = v - r*u*h + drive*s
    trial_r = r + drive*s/a
    # Project each contact's trial velocity onto its wheel normal. Unit lateral
    # impulses change those components by 1+cos(steer)² (front) and 2 (rear).
    front_lateral = (s*trial_u - c*(trial_v+a*trial_r))/(1+c*c)
    rear_lateral = -(trial_v-a*trial_r)/2
    limit = max_accel*h/2
    front_drive, front_lateral = tire_impulse(drive, front_lateral, limit)
    rear_drive, rear_lateral = tire_impulse(drive, rear_lateral, limit, REAR_LATERAL_GRIP)
    front_x = c*front_drive - s*front_lateral
    front_y = s*front_drive + c*front_lateral
    du, dv = front_x+rear_drive, front_y+rear_lateral
    dr = (front_y-rear_lateral)/a

    # Integrate momentum in an inertial frame. Express the endpoint velocity in
    # the rotated chassis frame so sideways motion persists after steering.
    cs, sn = math.cos(pose.yaw), math.sin(pose.yaw)
    mean_u, mean_v = u+du/2, v+dv/2
    turn = (r+dr/2)*h
    pose = Pose(pose.x + (cs*mean_u-sn*mean_v)*h,
                pose.y + (sn*mean_u+cs*mean_v)*h, pose.yaw+turn)
    cs, sn = math.cos(turn), math.sin(turn)
    return pose, MotionState(cs*(u+du)+sn*(v+dv), steer_end, -sn*(u+du)+cs*(v+dv), r+dr)


def trace_point(t, pose, state):
    return (t, pose.yaw, state.speed_m_per_s, state.rear_lateral_m_per_s, state.yaw_rate_rad_per_s)


def step_motion(pose, state, target_speed, target_steering, dt, grip, trace=None):
    """Advance under one target with a fixed maximum integration step of 5 ms."""
    if not math.isfinite(dt) or dt <= 0:
        raise ValueError("motion interval must be finite and positive")
    max_accel = traction_limit(grip)
    count = math.ceil(dt*SUBSTEPS_PER_S)
    h = dt/count
    left_travel, right_travel = state.front_left_travel_m, state.front_right_travel_m
    if trace is not None:
        trace.append(trace_point(0., pose, state))
    for i in range(count):
        previous = pose
        speed = state.speed_m_per_s
        # Brake toward zero before accelerating in the opposite direction.
        target = 0. if speed * target_speed < 0. else target_speed
        rate = BRAKE_M_PER_S2 if abs(target) < abs(speed) else ACCEL_M_PER_S2
        du = min(rate*h, max(-rate*h, target-speed))
        steer = state.steering_rad + min(STEER_RATE_RAD_PER_S*h,
                                         max(-STEER_RATE_RAD_PER_S*h, target_steering-state.steering_rad))
        steer_mid = (state.steering_rad+steer)/2
        if grip == 1.:
            pose = arc(pose, (state.speed_m_per_s+du/2)*h, math.tan(steer_mid)/WHEELBASE_M)
            u = state.speed_m_per_s + du
            r = u*math.tan(steer)/WHEELBASE_M
            state = MotionState(u, steer, HALF_WHEELBASE_M*r, r)
        else:
            pose, state = dynamic_step(pose,state,du,steer_mid,steer,h,max_accel)
            if target == 0 and max(abs(state.speed_m_per_s),abs(state.lateral_m_per_s),
                                        abs(HALF_WHEELBASE_M*state.yaw_rate_rad_per_s)) < 1e-8:
                state = MotionState(0.,steer)
        # Project each hub's displacement onto the steered tire's rolling direction.
        # A sideways skid contributes only its component along the tire.
        yaw_change = pose.yaw - previous.yaw
        heading = previous.yaw + yaw_change / 2 + steer_mid
        travel = (pose.x - previous.x)*math.cos(heading) + (pose.y - previous.y)*math.sin(heading)
        turn_chord = 2*math.sin(yaw_change / 2)
        front_travel = travel + HALF_WHEELBASE_M*turn_chord*math.sin(steer_mid)
        half_difference = WHEEL_CENTRE_Y*turn_chord*math.cos(steer_mid)
        left_travel += front_travel - half_difference
        right_travel += front_travel + half_difference
        if trace is not None:
            trace.append(trace_point((i+1)*h, pose, state))
    return pose, replace(state, front_left_travel_m=left_travel, front_right_travel_m=right_travel)


def sample_imu(sensor, trace, start_ns, end_ns, *, pan=None):
    """Sample the simulated gyro and accelerometer from the sliding chassis trajectory."""
    samples = []
    times = [p[0] for p in trace]
    while (stamp := sensor.timestamp()) <= end_ns:
        t = times[-1]*(stamp-start_ns)/(end_ns-start_ns)
        i = min(len(times)-1, max(1,bisect_left(times,t)))
        start, end = trace[i-1], trace[i]
        f = (t-start[0])/(end[0]-start[0])
        yaw, forward, sideways, yaw_rate = (a+(b-a)*f for a,b in zip(start[1:],end[1:]))
        if pan is None:
            samples.append(sensor.measure(stamp, yaw, forward, yaw_rate, rear_lateral_m_per_s=sideways))
            continue
        # Include the yawing shaft's lever arm and rear-axle skid in the
        # world velocity differentiated at the physical accelerometer.
        angle = pan.angle_at(stamp)
        (x, y, _), relative = sensor.panned_origin(angle, pan.rate_at(stamp))
        vx = forward - y*yaw_rate + relative[0]
        vy = sideways + (x+HALF_WHEELBASE_M)*yaw_rate + relative[1]
        c, s = math.cos(yaw), math.sin(yaw)
        velocity = (c*vx - s*vy, s*vx + c*vy, 0.)
        samples.append(sensor.measure_rigid(stamp, (0., 0., yaw), velocity, angle))
    return samples
