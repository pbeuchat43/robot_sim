# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Fixed-step planar vehicle models for the Isaac speed sweep. Vehicle pose is the axle midpoint."""
from dataclasses import dataclass
import math

from policy_parameters import PARAMS

WHEELBASE_M = PARAMS.vehicle.wheelbase_m
ACCEL_M_PER_S2 = PARAMS.vehicle.accel_m_per_s2
BRAKE_M_PER_S2 = PARAMS.vehicle.brake_m_per_s2
STEER_RATE_RAD_PER_S = PARAMS.vehicle.steer_rate_rad_per_s
LATERAL_ACCEL_M_PER_S2 = PARAMS.vehicle.lateral_accel_m_per_s2
SUBSTEPS_PER_S = PARAMS.vehicle.integration_rate_hz


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class Actuators:
    speed_m_per_s: float = 0.
    steering_rad: float = 0.

    def telemetry(self, mode):
        """Realized endpoint state. Steering is road-wheel angle before the lateral-force cap."""
        curvature = effective_curvature(self.speed_m_per_s, self.steering_rad, mode)
        return dict(mode=mode, speed_m_per_s=self.speed_m_per_s, steering_rad=self.steering_rad,
                    curvature_m_inv=curvature, lateral_accel_m_per_s2=self.speed_m_per_s**2 * curvature)


def effective_curvature(speed, steering, mode):
    curvature = math.tan(steering) / WHEELBASE_M
    if mode == "limited" and speed:
        limit = LATERAL_ACCEL_M_PER_S2 / speed**2
        curvature = max(-limit, min(curvature, limit))
    return curvature


def arc(base, distance, curvature):
    """Travel along a constant-curvature rear-axle arc, returning the axle-midpoint pose."""
    turn = distance * curvature
    half_turn = .5 * turn
    chord = distance * (math.sin(half_turn) / half_turn if half_turn else 1)
    mid_yaw = base.yaw + half_turn
    yaw = base.yaw + turn
    x = base.x + chord * math.cos(mid_yaw) + .5 * WHEELBASE_M * (math.cos(yaw) - math.cos(base.yaw))
    y = base.y + chord * math.sin(mid_yaw) + .5 * WHEELBASE_M * (math.sin(yaw) - math.sin(base.yaw))
    return Pose(x, y, yaw)


def advance(base, speed, steering, dt):
    """Legacy instantaneous actuators and ideal tire response for one command interval."""
    return arc(base, speed * dt, math.tan(steering) / WHEELBASE_M)


def _target_intervals(dt, count, speed, steering, change):
    """Keep the original motion grid, splitting just the substep containing a target change."""
    h = dt / count
    for i in range(count):
        start, end = i*h, (i+1)*h
        if change is not None:
            at, new_speed, new_steering = change
            if math.isclose(at, start, rel_tol=0., abs_tol=1e-14):
                speed, steering, change = new_speed, new_steering, None
            elif start < at < end and not math.isclose(at, end, rel_tol=0., abs_tol=1e-14):
                yield at, at-start, speed, steering
                speed, steering, change = new_speed, new_steering, None
                yield end, end-at, speed, steering
                continue
        yield end, h, speed, steering


def step(base, state, speed, steering, dt, mode, trace=None, *, change=None):
    """Integrate an observation interval, optionally switching target (time, speed, steering).

    In the limited model each substep slews actuator endpoints, averages them for
    the bicycle integration, and clips the achieved curvature against v² |k|.
    """
    if not math.isfinite(dt) or dt <= 0:
        raise ValueError("Plant timestep must be finite and positive")
    if change is not None:
        if not 0 < change[0] < dt:
            raise ValueError("Target change must be inside the interval")
        if (speed, steering) == change[1:]:
            change = None
    if mode == "ideal":
        start = 0.
        for end, duration, speed, steering in _target_intervals(dt, 1, speed, steering, change):
            if trace is not None:
                # At a jump, keep both the old and new velocity at the same instant.
                # Interpolating through a single knot would move the IMU before the command.
                trace.append((start,base.yaw,speed,steering))
            base = advance(base, speed, steering, duration)
            if trace is not None:
                trace.append((end,base.yaw,speed,steering))
            start = end
        return base, Actuators(speed, steering)
    if mode != "limited":
        raise ValueError(f"Unknown plant mode {mode!r}")
    n = math.ceil(dt * SUBSTEPS_PER_S)
    v0, s0 = state.speed_m_per_s, state.steering_rad
    if trace is not None:
        trace.append((0.,base.yaw,v0,s0))
    for end, h, speed, steering in _target_intervals(dt, n, speed, steering, change):
        v1 = max(v0 - BRAKE_M_PER_S2*h, min(speed, v0 + ACCEL_M_PER_S2*h))
        s1 = max(s0 - STEER_RATE_RAD_PER_S*h, min(steering, s0 + STEER_RATE_RAD_PER_S*h))
        v_mid = (v0 + v1) * .5
        curvature = effective_curvature(v_mid, (s0 + s1) * .5, mode)
        base = arc(base, v_mid*h, curvature)
        if trace is not None:
            trace.append((end,base.yaw,v1,s1))
        v0, s0 = v1, s1
    return base, Actuators(v0, s0)
