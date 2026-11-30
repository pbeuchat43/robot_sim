#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Drive the simulated Slash on the workstation clock and render its onboard cameras."""
import argparse
from contextlib import nullcontext
from dataclasses import dataclass
import json
from pathlib import Path
import sys
import threading
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "autonomy"))
from render_drive import (BASELINE_M, FRAMES, HEIGHT, WIDTH, add_imu, capture_pair, connect,
                          make_scene, mono8, place, run_headless, send_capture, stream_header)
from courses import COURSE_NAMES
from plant import Actuators, Pose, step
import imu

COMMAND_LIFETIME_NS = 250_000_000
MAX_SPEED_M_S = 2.5
MAX_STEERING_RAD = .45


@dataclass(frozen=True)
class Command:
    stamp_ns: int
    speed_m_s: float
    steering_rad: float


def read_command(path):
    try:
        data = json.loads(path.read_bytes())
        stamp, speed, steering = (data[k] for k in ("stamp_ns", "speed_m_s", "steering_rad"))
        if (type(stamp) is not int or type(speed) not in (int, float) or type(steering) not in (int, float)
                or stamp <= 0 or not 0 <= speed <= MAX_SPEED_M_S or not abs(steering) <= MAX_STEERING_RAD):
            return None
        return Command(stamp, speed, steering)
    except (FileNotFoundError, ValueError, KeyError, TypeError):
        return None


class WallVehicle:
    """Integrate actual elapsed time, splitting at command changes and the deadman expiry."""

    def __init__(self, start_ns, pose, sensor=None):
        self.start_ns = self.last_ns = start_ns
        self.command = Command(0, 0., 0.)
        self.pose, self.actuators = pose, Actuators()
        self.sensor = sensor
        self.samples = sensor.stationary_preroll() if sensor else []

    def stereo_stamp(self, host_ns):
        return imu.INITIAL_IMAGE_NS + host_ns - self.start_ns

    def step_until(self, end_ns, speed, steering):
        if end_ns <= self.last_ns:
            return
        trace = [] if self.sensor else None
        self.pose, self.actuators = step(self.pose, self.actuators, speed, steering,
                                         (end_ns - self.last_ns) / 1e9, "limited", trace)
        if self.sensor:
            self.samples.extend(self.sensor.sample_motion(trace, self.stereo_stamp(self.last_ns),
                                                          self.stereo_stamp(end_ns), "limited"))
        self.last_ns = end_ns

    def advance(self, now):
        expiry = self.command.stamp_ns + COMMAND_LIFETIME_NS
        self.step_until(min(expiry, now), self.command.speed_m_s, self.command.steering_rad)
        self.step_until(now, 0., 0.)

    def apply(self, now, command):
        if command and self.command.stamp_ns < command.stamp_ns <= now:
            self.advance(command.stamp_ns)
            self.command = command
        self.advance(now)

    def take_samples(self):
        samples = self.samples
        self.samples = []
        return samples


class Driver:
    """Sample the latest input and run the plant even while Kit waits on a render or IPC."""

    def __init__(self, vehicle, ipc):
        self.vehicle = vehicle
        self.path = ipc / "command.json"
        self.lock = threading.Lock()
        self.done = threading.Event()
        self.error = None
        self.worker = threading.Thread(target=self.poll, name="manual-input")

    def poll(self):
        try:
            while not self.done.is_set():
                command = read_command(self.path)
                with self.lock:
                    self.vehicle.apply(time.monotonic_ns(), command)
                self.done.wait(.008)
        except Exception as error:
            self.error = error

    def __enter__(self):
        self.worker.start()
        return self

    def __exit__(self, *_):
        self.done.set()
        self.worker.join()

    def snapshot(self):
        with self.lock:
            if self.error:
                raise RuntimeError("Manual vehicle update failed") from self.error
            acquired = time.monotonic_ns()
            car = self.vehicle
            car.advance(acquired)
            return acquired, car.pose, car.actuators, car.command, car.take_samples()


def stream(app, args):
    import numpy as np
    import omni.replicator.core as rep
    import omni.usd
    from manual_ipc import write_camera

    stage = omni.usd.get_context().get_stage()
    translation, rotation, (left, right) = make_scene(stage, args.course, "generic")
    pose = Pose(0., 0., 0.)
    place(translation, rotation, pose)
    # RGB and optical Z share the left eye, including its calibrated baseline offset.
    size = (WIDTH, HEIGHT)
    product = rep.create.render_product(str(left.GetPath()), size)
    color = rep.annotators.get("rgb")
    color.attach(product)
    with_depth = args.pipeline != "camera"
    filtered = args.pipeline == "filtered"
    if with_depth:
        depth = rep.annotators.get("distance_to_image_plane")
        depth.attach(product)
    if filtered:
        right_product = rep.create.render_product(str(right.GetPath()), size)
        right_color = rep.annotators.get("rgb")
        right_color.attach(right_product)
    sensor = add_imu(stage, left, pose, imu.profile()) if filtered else None
    common = dict(stream_header(left, size), camera_model="generic",
                  stereo_baseline_m=BASELINE_M, optical_frame=FRAMES["left"])
    if sensor:
        common["imu_calibration"] = sensor.calibration
    rep.orchestrator.set_capture_on_play(False)
    rep.orchestrator.step(rt_subframes=8, delta_time=0., wait_for_render=True)
    period = round(1e9 / args.fps)
    peer_context = connect(str(args.ipc / "sensor.sock"), 60) if with_depth else nullcontext(None)
    with peer_context as peer, (args.run / "render.jsonl").open("w", buffering=1) as log:
        car = WallVehicle(time.monotonic_ns(), pose, sensor)
        deadline = car.start_ns
        previous_acquisition = None
        with Driver(car, args.ipc) as driver:
            sequence = 0
            while not args.frames or sequence < args.frames:
                if not app.is_running():
                    raise RuntimeError("Isaac closed during manual driving")
                if (args.ipc / "stop").exists():
                    break
                sequence += 1
                acquired, base, state, command, samples = driver.snapshot()
                # The timestamp describes precisely the vehicle pose in every sensor output.
                place(translation, rotation, base)
                if with_depth:
                    _, rgb, optical_z = capture_pair(rep, (color, depth), 1, size)
                else:
                    rep.orchestrator.step(rt_subframes=1, delta_time=0., wait_for_render=True)
                    rgba = np.asarray(color.get_data())
                    rgb = np.ascontiguousarray(rgba[:, :, :3])
                if rgb.shape != (HEIGHT, WIDTH, 3) or rgb.dtype != np.uint8:
                    raise RuntimeError("Unexpected onboard RGB image format")
                write_camera(args.ipc, sequence, acquired, rgb)
                camera_ready = time.monotonic_ns()
                elapsed = (acquired - car.start_ns) / 1e9
                if peer is not None:
                    dt = (acquired - previous_acquisition) / 1e9 if previous_acquisition else 1 / args.fps
                    header = dict(common, sequence=sequence, acquisition_ns=acquired, dt_s=dt)
                    if filtered:
                        header.update(stereo_timestamp_ns=car.stereo_stamp(acquired), imu_samples=samples)
                    send_capture(peer, header, rgb, optical_z)
                    if filtered:
                        peer.sendall(memoryview(mono8(right_color.get_data(), *size)).cast("B"))
                command_fresh = 0 < command.stamp_ns <= acquired < command.stamp_ns + COMMAND_LIFETIME_NS
                log.write(json.dumps(dict(sequence=sequence, acquisition_ns=acquired,
                          simulation_time_s=elapsed, camera_ready_ns=camera_ready,
                          x_m=base.x, y_m=base.y, yaw_rad=base.yaw, speed_m_s=state.speed_m_s,
                          steering_rad=state.steering_rad, command_stamp_ns=command.stamp_ns,
                          command_speed_m_s=command.speed_m_s if command_fresh else 0.,
                          command_steering_rad=command.steering_rad if command_fresh else 0.,
                          imu_sample_count=len(samples))) + "\n")
                previous_acquisition = acquired
                deadline += period
                now = time.monotonic_ns()
                if now - deadline >= period:
                    deadline += ((now - deadline) // period) * period
                if args.frames != sequence and deadline > now:
                    time.sleep((deadline - now) / 1e9)
    (args.ipc / "render.done").touch()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ipc", type=Path, required=True)
    parser.add_argument("--run", type=Path, required=True)
    parser.add_argument("--course", choices=COURSE_NAMES, default="technical-scaled")
    parser.add_argument("--pipeline", choices=("camera", "raw", "filtered"), required=True)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--frames", type=int, default=0, help="number of camera frames (0 for interactive driving)")
    args = parser.parse_args()
    if args.frames < 0 or not 1 <= args.fps <= 120:
        parser.error("need 1..120 fps and a nonnegative frame count")
    run_headless(stream, args)
