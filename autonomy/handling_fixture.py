"""Test-only prescribed handling after a stationary stop on the surveyed S-course."""
from dataclasses import dataclass
import math

from plant import Pose


@dataclass(frozen=True)
class BodyPose(Pose):
    z: float = 0.
    roll: float = 0.
    pitch: float = 0.


def smooth_fraction(time, duration):
    u = max(0., min(1., time/duration))
    return u**3*(10.+u*(-15.+6.*u))


def integrated_smoothstep(u):
    """Integral from 0 to u of 10u³−15u⁴+6u⁵, for 0 ≤ u ≤ 1."""
    return u**4*(2.5+u*(-3.+u))


class HandlingTrajectory:
    """Quintic ease-in/out provides continuous position, velocity and acceleration."""

    def __init__(self, event, source, target, fps, *, low_hold=False, low_height_m=.02, slow_finish=False):
        if event not in ("slide", "lift"):
            raise ValueError(f"Unknown handling event {event}")
        if low_hold and event != "lift":
            raise ValueError("A low hold requires a lift")
        if not 0. < low_height_m < .24:
            raise ValueError("Low hold height must be strictly between 0 and 0.24 metres")
        if slow_finish and event != "slide":
            raise ValueError("A slow finish requires a slide")
        self.event, self.source, self.target = event, source, target
        self.low_hold, self.low_height_m = low_hold, low_height_m
        self.slow_finish = slow_finish
        self.yaw_delta = math.remainder(target.yaw-source.yaw, math.tau)
        def frames(seconds):
            return max(1, round(seconds*fps))
        up = frames(.65) if event == "lift" else 0
        distance = math.hypot(target.x-source.x, target.y-source.y)
        carry = frames(max(1.6, distance/.85))
        if slow_finish:
            tail_distance = min(.22,.25*distance)
            self.tail_fraction = tail_distance/distance if distance else .25
            self.tail_s = frames(7.)/fps
            self.tail_brake_s = frames(.25)/fps
            main = frames(max(1.6,(distance-tail_distance)/.85))
            self.main_s = main/fps
            carry = main+frames(7.)
        hold = frames(1.3) if event == "lift" else 0
        down = frames(.75) if event == "lift" else 0
        low_pause = frames(1.4) if low_hold else 0
        final_descent = frames(.45) if low_hold else 0
        self.duration_frames = up+carry+hold+down+low_pause+final_descent
        self.up_end, self.carry_end = up/fps, (up+carry)/fps
        self.lower_start, self.lower_end = (up+carry+hold)/fps, (up+carry+hold+down)/fps
        self.final_descent = (up+carry+hold+down+low_pause)/fps
        self.duration = self.duration_frames/fps

    def phase(self, elapsed):
        if elapsed >= self.duration:
            return "released"
        if self.event == "slide":
            return "slide"
        if elapsed < self.carry_end:
            return "lift"
        if elapsed < self.lower_start:
            return "hold"
        if self.low_hold and self.lower_end <= elapsed < self.final_descent:
            return "low_hold"
        return "lower"

    def pose(self, elapsed):
        f = smooth_fraction(elapsed-self.up_end, self.carry_end-self.up_end)
        if self.slow_finish:
            # Integrate a strictly positive forward velocity through the join.
            # Carry at ~3.2 cm/s along the final 22 cm, braking only at the end.
            rate = self.tail_fraction/(self.tail_s-.5*self.tail_brake_s)
            if elapsed < self.main_s:
                u = max(0., elapsed/self.main_s)
                f = ((1.-self.tail_fraction-.5*rate*self.main_s)*smooth_fraction(u,1.)
                     +rate*self.main_s*integrated_smoothstep(u))
            else:
                t = min(self.tail_s,elapsed-self.main_s)
                u = max(0., (t-self.tail_s+self.tail_brake_s)/self.tail_brake_s)
                f = 1.-self.tail_fraction + rate*(t-self.tail_brake_s*integrated_smoothstep(u))
        a, b = self.source, self.target
        z = roll = pitch = 0.
        if self.event == "lift":
            up = smooth_fraction(elapsed, self.up_end)
            down = smooth_fraction(elapsed-self.lower_start, self.lower_end-self.lower_start)
            z = .24*(up-down)
            if self.low_hold:
                final = smooth_fraction(elapsed-self.final_descent, self.duration-self.final_descent)
                z += self.low_height_m*(down-final)
            # A modest hand tilt during lifting and lowering, level throughout the high pause.
            tilt = 16.*(up*(1.-up))**2 - 16.*(down*(1.-down))**2
            roll, pitch = math.radians(8)*tilt, math.radians(5)*tilt
        return BodyPose(a.x+(b.x-a.x)*f, a.y+(b.y-a.y)*f, a.yaw+self.yaw_delta*f, z, roll, pitch)


class HandlingFixture:
    def __init__(self, event, fps, station, target, *, low_hold=False, low_height_m=.02, slow_finish=False):
        self.event, self.fps, self.station, self.target = event, fps, station, target
        self.low_hold, self.low_height_m = low_hold, low_height_m
        self.slow_finish = slow_finish
        self.first_still = self.start = self.release = self.trajectory = None
        self.has_driven = False

    def observe(self, sequence, base, station, request, wheel_speed):
        if self.start is not None:
            return
        self.has_driven |= wheel_speed > .05
        if not self.has_driven or abs(station-self.station) > .8 or request != 0. or abs(wheel_speed)>1e-6:
            self.first_still = None
            return
        if self.first_still is None:
            self.first_still = sequence
        if (sequence-self.first_still)/self.fps >= .25:
            self.start = sequence
            self.trajectory = HandlingTrajectory(self.event, base, self.target, self.fps,
                                                 low_hold=self.low_hold, low_height_m=self.low_height_m,
                                                 slow_finish=self.slow_finish)
            self.release = sequence+self.trajectory.duration_frames

    def phase(self, sequence):
        if self.start is None:
            return "before"
        return self.trajectory.phase((sequence-self.start)/self.fps)

    def record(self, sequence, pose, station):
        def time_at(index):
            return (index-1)/self.fps if index is not None else None
        return dict(sequence=sequence, phase=self.phase(sequence), sim_time_s=time_at(sequence),
                    start_time_s=time_at(self.start), release_time_s=time_at(self.release),
                    xyz_m=[pose.x, pose.y, getattr(pose,"z",0.)],
                    rpy_rad=[getattr(pose,"roll",0.), getattr(pose,"pitch",0.), pose.yaw],
                    station_m=station)
