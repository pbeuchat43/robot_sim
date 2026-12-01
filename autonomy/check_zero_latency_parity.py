#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Replay archived zero-delay commands on CPU and compare all poses, actuator states, and IMU samples."""
import argparse
import json
from pathlib import Path

from recorded_schema import decode_record

import imu
from command_timing import CommandSchedule
from plant import Actuators, Pose


def check(run):
    settings = decode_record((run / "setup.json").read_text())["settings"]
    if settings.get("command_delay_ms", 0) != 0:
        raise ValueError(f"{run}: expected a zero-delay reference")
    fps, mode = settings["fps"], settings["plant"]
    schedule = CommandSchedule(fps, 0)
    state = Actuators()
    imu_model = None
    sample_count = count = 0
    with (run / "frames.jsonl").open() as frames:
        for count, line in enumerate(frames, 1):
            row = decode_record(line)
            if row["sequence"] != count or row["command"]["sequence"] != count:
                raise ValueError(f"{run}: missing or reordered frame/command at {count}")
            if count == 1:
                pose = Pose(*row["truth_xy_yaw"])
                if settings.get("odometry") == "vio":
                    calibration = row["imu_calibration"]
                    transform = calibration["base_from_imu"]
                    # The archive already gives the composed transform. Using an identity
                    # intermediate frame rebuilds the same sensor without opening USD.
                    identity = ((1,0,0,0),(0,1,0,0),(0,0,1,0),(0,0,0,1))
                    imu_model = imu.CameraIMU(calibration, [r[:3] for r in transform[:3]],
                                              [r[3] for r in transform[:3]], 0., pose.yaw, identity)
                    samples = imu_model.stationary_preroll()
            else:
                trace = [] if imu_model else None
                pose, state, _ = schedule.advance(pose, state, mode, trace)
                if imu_model:
                    samples = imu_model.sample_motion(trace, imu.image_stamp(count-1,fps),
                                                      imu.image_stamp(count,fps), mode)
            if [pose.x, pose.y, pose.yaw] != row["truth_xy_yaw"]:
                raise ValueError(f"{run}: pose differs at frame {count}")
            if state.telemetry(mode) != row["plant"]:
                raise ValueError(f"{run}: actuator state differs at frame {count}")
            if imu_model:
                if samples != row["imu_samples"]:
                    raise ValueError(f"{run}: IMU readings differ at frame {count}")
                sample_count += len(samples)
            command = row["command"]
            schedule.submit(count, command["speed_m_per_s"], command["steering_rad"])
    if count == 0 or count != settings["frames"]:
        raise ValueError(f"{run}: expected {settings['frames']} captures, found {count}")
    return dict(run=run.name, camera_model=settings.get("camera_model", "generic"), course=settings["course"],
                plant=mode, fps=fps, captures=count, imu_samples=sample_count)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", metavar="RUN", type=Path, nargs="+", help="completed historical run directory")
    for run in parser.parse_args().runs:
        print(json.dumps(check(run)))
