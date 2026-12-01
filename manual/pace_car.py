# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Sensorless pace car on the surveyed line and circular-arc course segments."""
from bisect import bisect_right
from itertools import accumulate
import math

from courses import get_course
from evaluate import SurveyProjection
from plant import ACCEL_M_PER_S2, BRAKE_M_PER_S2, Pose


class PaceCar:
    """Advance in arc length on the workstation clock, braking before tight bends."""

    def __init__(self, course):
        self.course = get_course(course)
        self.projection = SurveyProjection(self.course)
        self.starts = tuple(accumulate((s.length for s in self.course.segments), initial=0.))
        self.reset_ahead(Pose(*self.course.pose(0.)))
        end = self.course.segments[-1]
        self._lap_turn = end.yaw + end.curvature*end.length - self.course.segments[0].yaw
        self._settings = None

    def reset_ahead(self, driver):
        """Park two metres farther along the course than the driver's nearest centerline point."""
        station, _ = self.projection.project(driver.x, driver.y)
        station += 2.
        length = self.course.length_m
        self.station_m = station % length if self.course.closed else min(station, length)
        self.distance_m = 0.
        self.speed_m_per_s = 0.
        self.laps = 0
        self._segment = min(bisect_right(self.starts, self.station_m)-1, len(self.course.segments)-1)
        self._offset = self.station_m - self.starts[self._segment]

    @property
    def pose(self):
        segment = self.course.segments[self._segment]
        x, y, yaw = segment.at(self._offset)
        return Pose(x, y, yaw + self.laps*self._lap_turn)

    def _speed_profile(self, max_speed, corner_accel):
        # Squared speed varies linearly with distance under constant acceleration.
        segments = self.course.segments
        self._caps = [min(max_speed**2, corner_accel/abs(s.curvature)) if s.curvature else max_speed**2
                      for s in segments]
        self._exits = [0.] * len(segments)
        following = max_speed**2 if self.course.closed else 0.
        # The second backward pass carries braking constraints across a circuit's seam.
        for _ in range(2 if self.course.closed else 1):
            for i in reversed(range(len(segments))):
                self._exits[i] = min(self._caps[i], following)
                following = min(self._caps[i], following + 2*BRAKE_M_PER_S2*segments[i].length)
        self._settings = (max_speed, corner_accel)

    def _next_speed_event(self, remaining):
        """Constant acceleration and distance until its next switch or the segment end."""
        speed_sq = self.speed_m_per_s**2
        cap = self._caps[self._segment]
        brake = BRAKE_M_PER_S2
        braking_envelope = self._exits[self._segment] + 2*brake*remaining
        # When a slider lowers a limit, decelerate continuously from the current speed.
        if speed_sq >= braking_envelope*(1.-1e-12):
            return -brake, remaining
        if speed_sq > cap*(1.+1e-12):
            return -brake, min(remaining, (speed_sq-cap)/(2*brake))
        if speed_sq >= cap*(1.-1e-12):
            return 0., min(remaining, (braking_envelope-speed_sq)/(2*brake))
        # Intersections of v² + 2*a*s with the cruise and braking limits.
        return ACCEL_M_PER_S2, min(remaining, (cap-speed_sq)/(2*ACCEL_M_PER_S2),
                               (braking_envelope-speed_sq)/(2*(ACCEL_M_PER_S2+brake)))

    def advance(self, dt, max_speed_m_per_s, corner_accel_m_per_s2):
        """Integrate elapsed seconds. Positive infinity allows full speed through bends."""
        if (not math.isfinite(dt) or dt < 0 or not math.isfinite(max_speed_m_per_s)
                or max_speed_m_per_s < 0 or not corner_accel_m_per_s2 >= 0):
            raise ValueError("Invalid pace car timestep or speed/cornering limit")
        if (max_speed_m_per_s, corner_accel_m_per_s2) != self._settings:
            self._speed_profile(max_speed_m_per_s, corner_accel_m_per_s2)
        while dt > 0:
            segment = self.course.segments[self._segment]
            remaining = segment.length - self._offset
            if remaining <= 0:  # Parked at the end of the open course.
                return
            accel, distance = self._next_speed_event(remaining)
            v = self.speed_m_per_s
            if v == 0 and accel <= 0:
                return
            end_speed = math.sqrt(max(0., v*v + 2*accel*distance))
            duration = 2*distance/(v+end_speed)
            if dt < duration:
                distance = (v + .5*accel*dt)*dt
                self.speed_m_per_s = max(0., v + accel*dt)
                dt = 0.
            else:
                self.speed_m_per_s = end_speed
                dt -= duration
            self._offset += distance
            self.distance_m += distance
            if self._offset >= segment.length:
                if self._segment + 1 < len(self.course.segments):
                    self._segment += 1
                    self._offset = 0.
                elif self.course.closed:
                    self.laps += 1
                    self._segment, self._offset = 0, 0.
                else:
                    self._offset, self.speed_m_per_s = segment.length, 0.
            self.station_m = self.starts[self._segment] + self._offset
