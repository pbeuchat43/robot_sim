#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Drive the simulated Slash on the workstation clock and render its onboard cameras."""
import argparse
from contextlib import nullcontext
from dataclasses import dataclass, replace
import json
import math
from pathlib import Path
import sys
import threading
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "autonomy"))
from render_drive import (BASELINE_M, FRAMES, HEIGHT, ROBOT, WIDTH, add_imu, capture_pair, connect,
                          make_scene, mono8, place, run_headless, send_capture, stream_header)
from courses import COURSE_NAMES
from manual_dynamics import MotionState, corner_accel_limit, sample_imu, step_motion
from manual_ipc import DEFAULT_GRIP, MAX_SPEED_M_PER_S, MAX_STEERING_RAD
from pace_car import PaceCar
from plant import Pose
import imu

COMMAND_LIFETIME_NS = 250_000_000


@dataclass(frozen=True)
class Command:
    stamp_ns: int
    speed_m_per_s: float
    steering_rad: float
    grip: float = DEFAULT_GRIP
    pace_speed_m_per_s: float = MAX_SPEED_M_PER_S
    pace_corner_accel_m_per_s2: float = corner_accel_limit(DEFAULT_GRIP)
    reset_car_id: int = 0
    reset_pace_id: int = 0
    pace_enabled: bool | None = None
    throttle_pressed: bool | None = None


def read_command(path):
    try:
        data = json.loads(path.read_bytes())
        stamp, speed, steering = (data[k] for k in ("stamp_ns", "speed_m_per_s", "steering_rad"))
        grip = data.get("grip", DEFAULT_GRIP)
        if (type(stamp) is not int or type(speed) not in (int, float) or type(steering) not in (int, float)
                or type(grip) not in (int, float) or not 0 <= grip <= 1
                or stamp <= 0 or not 0 <= speed <= MAX_SPEED_M_PER_S or not abs(steering) <= MAX_STEERING_RAD):
            return None
        pace_speed = data.get("pace_speed_m_per_s", MAX_SPEED_M_PER_S)
        if type(pace_speed) not in (int, float) or not 0 <= pace_speed <= MAX_SPEED_M_PER_S:
            return None
        corner_accel = corner_accel_limit(grip)
        if "pace_corner_accel_m_per_s2" in data:
            setting = data["pace_corner_accel_m_per_s2"]
            if setting is None:
                corner_accel = math.inf
            elif type(setting) in (int, float) and 0 < setting < math.inf:
                corner_accel = setting
            else:
                return None
        reset_car, reset_pace = data.get("reset_car_id", 0), data.get("reset_pace_id", 0)
        if any(type(n) is not int or n < 0 for n in (reset_car, reset_pace)):
            return None
        if any(k in data and type(data[k]) is not bool for k in ("pace_enabled", "throttle_pressed")):
            return None
        return Command(stamp, speed, steering, grip, pace_speed, corner_accel, reset_car, reset_pace,
                       data.get("pace_enabled"), data.get("throttle_pressed"))
    except (FileNotFoundError, ValueError, KeyError, TypeError):
        return None


class WallVehicle:
    """Integrate actual elapsed time, splitting at command changes and the deadman expiry."""

    def __init__(self, start_ns, pose, sensor=None, pace=None, *, pace_enabled=True):
        self.start_ns = self.last_ns = start_ns
        self.command = Command(0, 0., 0.)
        self.pose, self.actuators = pose, MotionState()
        self.sensor = sensor
        self.samples = sensor.stationary_preroll() if sensor else []
        self.pace = pace
        self.pace_enabled = bool(pace and pace_enabled)
        self.pace_started = False
        self.pace_wait_release = self.driver_wait_release = False
        self.reset_car_id = self.reset_pace_id = 0

    def stereo_stamp(self, host_ns):
        return imu.INITIAL_IMAGE_NS + host_ns - self.start_ns

    def step_until(self, end_ns, speed, steering):
        if end_ns <= self.last_ns:
            return
        trace = [] if self.sensor else None
        dt = (end_ns - self.last_ns) / 1e9
        self.pose, self.actuators = step_motion(self.pose, self.actuators, speed, steering, dt, self.command.grip, trace)
        if self.pace_started:
            self.pace.advance(dt, self.command.pace_speed_m_per_s, self.command.pace_corner_accel_m_per_s2)
        if self.sensor:
            self.samples.extend(sample_imu(self.sensor, trace, self.stereo_stamp(self.last_ns),
                                           self.stereo_stamp(end_ns)))
        self.last_ns = end_ns

    def advance(self, now):
        expiry = self.command.stamp_ns + COMMAND_LIFETIME_NS
        self.step_until(min(expiry, now), self.command.speed_m_per_s, self.command.steering_rad)
        self.step_until(now, 0., 0.)

    def apply(self, now, command):
        if command and self.command.stamp_ns < command.stamp_ns <= now:
            self.advance(command.stamp_ns)
            if now < command.stamp_ns + COMMAND_LIFETIME_NS:
                self.apply_controls(command)
            if self.driver_wait_release:
                command = replace(command, speed_m_per_s=0., steering_rad=0.)
            self.command = command
        self.advance(now)

    def apply_controls(self, command):
        held = command.speed_m_per_s > 0 if command.throttle_pressed is None else command.throttle_pressed
        if not held:
            self.driver_wait_release = self.pace_wait_release = False
        home = command.reset_car_id > self.reset_car_id
        if home:
            self.reset_car_id = command.reset_car_id
            self.pose, self.actuators = Pose(0., 0., 0.), MotionState()
            self.driver_wait_release = held
            if self.sensor:
                self.samples.clear()
                self.sensor.reset_planar_motion(self.pose.yaw)
        enable = self.pace_enabled if command.pace_enabled is None else command.pace_enabled
        repark = home or not self.pace_enabled or command.reset_pace_id > self.reset_pace_id
        self.reset_pace_id = max(self.reset_pace_id, command.reset_pace_id)
        self.pace_enabled = bool(self.pace and enable)
        if not self.pace_enabled:
            self.pace_started = False
        elif repark:
            self.pace.reset_ahead(self.pose)
            self.pace_started = False
            self.pace_wait_release = held
        elif held and not self.pace_wait_release and command.speed_m_per_s > 0:
            self.pace_started = True

    def take_samples(self):
        samples = self.samples
        self.samples = []
        return samples

    def pace_snapshot(self):
        reference = dict(manual_reset_epoch=self.reset_car_id, pace_reset_epoch=self.reset_pace_id,
                         pace_enabled=self.pace_enabled, pace_started=self.pace_started, pace_reference=None)
        if not self.pace_enabled:
            return None, reference
        pace = self.pace
        pose = pace.pose
        limit = self.command.pace_corner_accel_m_per_s2
        dx, dy = pose.x-self.pose.x, pose.y-self.pose.y
        c,s = math.cos(self.pose.yaw), math.sin(self.pose.yaw)
        reference["pace_reference"] = dict(xy=[c*dx+s*dy, -s*dx+c*dy],
                                           yaw_rad=math.remainder(pose.yaw-self.pose.yaw, math.tau))
        return pose, dict(**reference, pace_x_m=pose.x, pace_y_m=pose.y, pace_yaw_rad=pose.yaw,
                          pace_speed_m_per_s=pace.speed_m_per_s, pace_station_m=pace.station_m, pace_distance_m=pace.distance_m,
                          pace_max_speed_m_per_s=self.command.pace_speed_m_per_s,
                          pace_corner_accel_m_per_s2=None if math.isinf(limit) else limit)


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
            return acquired, car.pose, car.actuators, car.command, car.take_samples(), car.pace_snapshot()


def add_pace_body(stage):
    """Reference the visual-only short-course shell as a single moving instance."""
    from pxr import UsdGeom

    body = UsdGeom.Xform.Define(stage, "/World/PaceCar")
    asset = ROOT / "models" / "slash_pace.usda"
    body.GetPrim().GetReferences().AddReference(str(asset))
    body.GetPrim().SetInstanceable(True)
    return body.AddTranslateOp(), body.AddRotateZOp()


class PaceBody:
    """Present the pace car at the pose sampled for this camera exposure."""

    def __init__(self, stage):
        self.stage = stage
        self.transforms = None
        self.visible = False

    def update(self, pose):
        from pxr import UsdGeom

        if pose is not None:
            if self.transforms is None:
                self.transforms = add_pace_body(self.stage)
            place(*self.transforms, pose)
        visible = pose is not None
        if visible != self.visible:
            imageable = UsdGeom.Imageable(self.transforms[0].GetAttr().GetPrim())
            imageable.GetVisibilityAttr().Set(UsdGeom.Tokens.inherited if visible else UsdGeom.Tokens.invisible)
            self.visible = visible


def capture_camera(rep, color, depth, size):
    """Render the new camera and chassis transforms together at one acquisition time."""
    # The first RTX subframe can still show the chassis at its previous pose.
    # Keep the vehicle pose and simulation time fixed until the second one completes.
    subframes = 2
    if depth is not None:
        _, rgb, optical_z = capture_pair(rep, (color, depth), subframes, size)
        return rgb, optical_z
    import numpy as np
    rep.orchestrator.step(rt_subframes=subframes, delta_time=0., wait_for_render=True)
    rgba = np.asarray(color.get_data())
    return np.ascontiguousarray(rgba[:, :, :3]), None


def stream(app, args):
    import numpy as np
    import omni.replicator.core as rep
    import omni.usd
    from front_wheels import FrontWheels
    from manual_ipc import write_camera

    stage = omni.usd.get_context().get_stage()
    translation, rotation, (left, right) = make_scene(stage, args.course, "generic")
    wheels = FrontWheels(stage, ROBOT)
    pose = Pose(0., 0., 0.)
    place(translation, rotation, pose)
    pace = PaceCar(args.course)
    body = PaceBody(stage)
    body.update(None if args.no_pace_car else pace.pose)
    # RGB and optical Z share the left eye, including its calibrated baseline offset.
    size = (WIDTH, HEIGHT)
    product = rep.create.render_product(str(left.GetPath()), size)
    color = rep.annotators.get("rgb")
    color.attach(product)
    with_depth = args.pipeline != "camera"
    filtered = args.pipeline == "filtered"
    depth = None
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
        car = WallVehicle(time.monotonic_ns(), pose, sensor, pace, pace_enabled=not args.no_pace_car)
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
                acquired, base, state, command, samples, (pace_pose, pace_log) = driver.snapshot()
                # The timestamp describes precisely the vehicle pose in every sensor output.
                place(translation, rotation, base)
                wheels.update(state.steering_rad, state.front_left_travel_m, state.front_right_travel_m)
                body.update(pace_pose)
                rgb, optical_z = capture_camera(rep, color, depth, size)
                if rgb.shape != (HEIGHT, WIDTH, 3) or rgb.dtype != np.uint8:
                    raise RuntimeError("Unexpected onboard RGB image format")
                write_camera(args.ipc, sequence, acquired, rgb)
                camera_ready = time.monotonic_ns()
                elapsed = (acquired - car.start_ns) / 1e9
                if peer is not None:
                    dt = (acquired - previous_acquisition) / 1e9 if previous_acquisition else 1 / args.fps
                    header = dict(common, sequence=sequence, acquisition_ns=acquired, dt_s=dt,
                                  manual_reset_epoch=pace_log["manual_reset_epoch"], pace_reset_epoch=pace_log["pace_reset_epoch"],
                                  pace_reference=pace_log["pace_reference"])
                    if filtered:
                        header.update(stereo_timestamp_ns=car.stereo_stamp(acquired), imu_samples=samples)
                    send_capture(peer, header, rgb, optical_z)
                    if filtered:
                        peer.sendall(memoryview(mono8(right_color.get_data(), *size)).cast("B"))
                command_fresh = 0 < command.stamp_ns <= acquired < command.stamp_ns + COMMAND_LIFETIME_NS
                log.write(json.dumps(dict(sequence=sequence, acquisition_ns=acquired,
                          simulation_time_s=elapsed, camera_ready_ns=camera_ready,
                          x_m=base.x, y_m=base.y, yaw_rad=base.yaw, speed_m_per_s=state.speed_m_per_s,
                          steering_rad=state.steering_rad, grip=command.grip,
                          lateral_m_per_s=state.lateral_m_per_s, rear_lateral_m_per_s=state.rear_lateral_m_per_s,
                          yaw_rate_rad_per_s=state.yaw_rate_rad_per_s, command_stamp_ns=command.stamp_ns,
                          command_speed_m_per_s=command.speed_m_per_s if command_fresh else 0.,
                          command_steering_rad=command.steering_rad if command_fresh else 0.,
                          imu_sample_count=len(samples), **pace_log)) + "\n")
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
    parser.add_argument("--no-pace-car", action="store_true", help="start with the centerline pace car disabled")
    parser.add_argument("--frames", type=int, default=0, help="number of camera frames (0 for interactive driving)")
    args = parser.parse_args()
    if args.frames < 0 or not 1 <= args.fps <= 120:
        parser.error("need 1..120 fps and a nonnegative frame count")
    run_headless(stream, args, zero_delay=True)
