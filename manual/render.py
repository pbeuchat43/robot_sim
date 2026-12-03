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
                          make_scene, mono8, place, run_headless, stream_header)
from render_sign import encode_capture
from camera_setup import CAMERA_MODELS, GRID, check_grids, load_profile
from capture_sender import CaptureSender
from pan_servo import PanServo
from manual_dynamics import MotionState, corner_accel_limit, sample_imu, step_motion
from manual_ipc import DEFAULT_GRIP, MAX_SPEED_M_PER_S, MAX_STEERING_RAD, ODOMETRY_MODES, write_camera, write_json
from pace_car import PaceCar
from pickup import Pickup
from plant import Pose, SUBSTEPS_PER_S
from tracks import CONE_ROWS, course_id, get_track, scene_for_drive
import imu

COMMAND_LIFETIME_NS = 250_000_000
COURSE_ROOT = "/World/Course"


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
    pan_command: float = 0.
    external_view: bool = False
    observer_height_m: float = 1.1
    observer_forward_m: float = -1.8
    observer_pitch_deg: float = 20.
    autonomous: bool = False
    authority_epoch: int = 0
    policy_deadline_ns: int = 0
    policy_reset_id: int = 0
    odometry_mode: str = "vio"
    odometry_epoch: int = 0
    pickup_id: int = 0
    policy_acquisition_ns: int = 0

    @property
    def expires_ns(self):
        expiry = self.stamp_ns + COMMAND_LIFETIME_NS
        return min(expiry, self.policy_deadline_ns) if self.autonomous else expiry

    def wheel_targets(self, stamp_ns):
        if self.stamp_ns <= stamp_ns < self.expires_ns:
            return dict(speed_m_per_s=self.speed_m_per_s, steering_rad=self.steering_rad)
        return dict(speed_m_per_s=0., steering_rad=0.)


def read_command(path):
    try:
        data = json.loads(path.read_bytes())
        stamp, speed, steering = (data[k] for k in ("stamp_ns", "speed_m_per_s", "steering_rad"))
        grip = data.get("grip", DEFAULT_GRIP)
        if (type(stamp) is not int or type(speed) not in (int, float) or type(steering) not in (int, float)
                or type(grip) not in (int, float) or not 0 <= grip <= 1
                or stamp <= 0 or not abs(speed) <= MAX_SPEED_M_PER_S or not abs(steering) <= MAX_STEERING_RAD):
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
        if any(k in data and type(data[k]) is not bool for k in ("pace_enabled", "throttle_pressed", "external_view", "autonomous")):
            return None
        pan = data.get("pan_command", 0.)
        if type(pan) not in (int, float) or not -1. <= pan <= 1.:
            return None
        camera_settings = [data.get(k, default) for k, default in
                           (("observer_height_m", 1.1), ("observer_forward_m", -1.8), ("observer_pitch_deg", 20.))]
        if any(type(v) not in (int, float) or not math.isfinite(v) for v in camera_settings):
            return None
        epoch, deadline = data.get("authority_epoch", 0), data.get("policy_deadline_ns", 0)
        policy_reset_id = data.get("policy_reset_id", 0)
        odometry_mode = data.get("odometry_mode", "vio")
        odometry_epoch = data.get("odometry_epoch", 0)
        pickup_id = data.get("pickup_id", 0)
        policy_acquisition = data.get("policy_acquisition_ns", 0)
        if odometry_mode not in ODOMETRY_MODES or any(type(v) is not int or v < 0 for v in
                                                     (epoch, deadline, policy_reset_id, odometry_epoch, pickup_id, policy_acquisition)):
            return None
        if policy_acquisition > stamp:
            return None
        return Command(stamp, speed, steering, grip, pace_speed, corner_accel, reset_car, reset_pace,
                       data.get("pace_enabled"), data.get("throttle_pressed"), pan, data.get("external_view", False),
                       *camera_settings, data.get("autonomous", False), epoch, deadline, policy_reset_id,
                       odometry_mode, odometry_epoch, pickup_id, policy_acquisition)
    except (FileNotFoundError, ValueError, KeyError, TypeError):
        return None


class WallVehicle:
    """Integrate actual elapsed time, splitting at command changes and the deadman expiry."""

    def __init__(self, start_ns, pose, sensor=None, pace=None, *, pace_enabled=True, odometry_mode="vio"):
        self.start_ns = self.last_ns = start_ns
        self.command = Command(0, 0., 0., odometry_mode=odometry_mode)
        self.pose, self.actuators = pose, MotionState()
        self.pan = PanServo()
        self.pan_commands = []
        self.pan_target = 0.
        self.sensor = sensor
        self.samples = sensor.stationary_preroll() if sensor else []
        self.pace = pace
        self.pace_enabled = bool(pace and pace_enabled)
        self.pace_started = False
        self.pace_wait_release = self.driver_wait_release = False
        self.reset_car_id = self.reset_pace_id = 0
        self.pickup = None
        self.pickup_braking = False
        self.pickup_id = self.pickup_start_ns = self.pickup_release_ns = 0

    def stereo_stamp(self, host_ns):
        return imu.INITIAL_IMAGE_NS + host_ns - self.start_ns

    def step_until(self, end_ns, speed, steering):
        if end_ns <= self.last_ns:
            return
        trace = [] if self.sensor else None
        dt = (end_ns - self.last_ns) / 1e9
        self.pose, self.actuators = step_motion(self.pose, self.actuators, speed, steering, dt, self.command.grip, trace)
        if self.sensor:
            self.samples.extend(sample_imu(self.sensor, trace, self.stereo_stamp(self.last_ns),
                                           self.stereo_stamp(end_ns), pan=self.pan))
        self.last_ns = end_ns

    @property
    def pickup_active(self):
        return self.pickup_braking or self.pickup is not None

    def lift_if_stopped(self):
        # Let the ground plant finish braking and center the front tires for set-down.
        state = self.actuators
        if state.speed_m_per_s or state.lateral_m_per_s or state.yaw_rate_rad_per_s or state.steering_rad:
            return
        track = self.pace.course if self.pace else get_track("technical-scaled")
        self.pickup = Pickup(self.pose, track)
        self.pickup_start_ns = self.last_ns
        self.pickup_braking = False

    def advance(self, now):
        if now <= self.last_ns:
            return
        if self.pace_started:
            self.pace.advance((now-self.last_ns)/1e9, self.command.pace_speed_m_per_s,
                              self.command.pace_corner_accel_m_per_s2)
        # Check at plant substeps even when a long render separates two snapshots.
        while self.pickup_braking and self.last_ns < now:
            self.step_until(min(now, self.last_ns + round(1e9/SUBSTEPS_PER_S)), 0., 0.)
            self.lift_if_stopped()
        if self.pickup is not None:
            release = self.pickup_start_ns + round(self.pickup.duration*1e9)
            end = min(now, release)
            if self.sensor:
                self.samples.extend(self.sensor.sample_prescribed(self.pickup.pose, self.stereo_stamp(self.pickup_start_ns),
                                                                  self.stereo_stamp(end), pan=self.pan))
            self.pose = self.pickup.pose((end-self.pickup_start_ns)/1e9)
            self.last_ns = end
            if end < release:
                return
            self.pose = Pose(self.pose.x, self.pose.y, self.pose.yaw)
            self.pickup_release_ns = release
            self.pickup = None
        expiry = self.command.expires_ns
        self.step_until(min(expiry, now), self.command.speed_m_per_s, self.command.steering_rad)
        self.step_until(now, 0., 0.)

    def apply(self, now, command):
        if command and command.reset_car_id >= self.reset_car_id and self.command.stamp_ns < command.stamp_ns <= now:
            self.advance(command.stamp_ns)
            if command.autonomous and command.policy_acquisition_ns < self.pickup_release_ns:
                # The heartbeat can arrive after landing carrying a decision from the air.
                command = replace(command, speed_m_per_s=0., steering_rad=0., throttle_pressed=False,
                                  pan_command=self.pan_target)
            if now < command.stamp_ns + COMMAND_LIFETIME_NS:
                self.apply_controls(command)
            if self.driver_wait_release or self.pickup_active:
                command = replace(command, speed_m_per_s=0., steering_rad=0.)
            self.command = command
        self.advance(now)

    def apply_controls(self, command):
        if command.pan_command != self.pan_target:
            stamp = self.stereo_stamp(self.last_ns)
            self.pan.submit(stamp, command.pan_command)
            self.pan_commands.append(dict(timestamp_ns=stamp, pan_command=command.pan_command))
            self.pan_target = command.pan_command
        held = command.speed_m_per_s != 0 if command.throttle_pressed is None else command.throttle_pressed
        if not held:
            self.driver_wait_release = self.pace_wait_release = False
        home = command.reset_car_id > self.reset_car_id
        if home:
            self.pickup = None
            self.pickup_braking = False
            self.reset_car_id = command.reset_car_id
            self.pose, self.actuators = Pose(0., 0., 0.), MotionState()
            self.driver_wait_release = held
            if self.sensor:
                self.samples.clear()
                self.sensor.reset_planar_motion(self.pose.yaw)
                angle = self.pan.angle_at(self.stereo_stamp(self.last_ns))
                self.sensor.previous_pan = self.sensor.accel_pan = angle
        if command.pickup_id > self.pickup_id:
            self.pickup_id = command.pickup_id
            if not home and not self.pickup_active:
                self.pickup_braking = True
                self.lift_if_stopped()
        if self.pickup_active or command.stamp_ns < self.pickup_release_ns:
            self.driver_wait_release = held and not command.autonomous
            if not self.pace_started:
                self.pace_wait_release = self.driver_wait_release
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
        elif not self.pickup_active and held and not self.pace_wait_release and command.speed_m_per_s > 0:
            self.pace_started = True

    def pickup_snapshot(self):
        phase = 'brake' if self.pickup_braking else None
        if self.pickup is not None:
            phase = self.pickup.phase((self.last_ns-self.pickup_start_ns)/1e9)
        return dict(pickup_id=self.pickup_id, pickup_phase=phase, pickup_release_ns=self.pickup_release_ns,
                    z_m=getattr(self.pose, "z", 0.), pitch_rad=getattr(self.pose, "pitch", 0.), pan_command=self.pan_target)

    def take_pan(self, stamp):
        events, self.pan_commands = self.pan_commands, []
        self.pan.discard_before(stamp)
        return self.pan.angle_at(stamp), events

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
        settings = read_command(self.path)
        now = time.monotonic_ns()
        if settings is not None and settings.stamp_ns <= now:
            # Kit startup can outlast the input watchdog. Reissue the selected settings
            # on the new vehicle's clock, with the wheels stopped and a fresh policy/plant.
            self.vehicle.apply(now, Command(
                now, 0., 0., grip=settings.grip, pace_enabled=settings.pace_enabled,
                pace_speed_m_per_s=settings.pace_speed_m_per_s,
                pace_corner_accel_m_per_s2=settings.pace_corner_accel_m_per_s2,
                pan_command=settings.pan_command, external_view=settings.external_view,
                observer_height_m=settings.observer_height_m, observer_forward_m=settings.observer_forward_m,
                observer_pitch_deg=settings.observer_pitch_deg, autonomous=settings.autonomous,
                authority_epoch=settings.authority_epoch, odometry_mode=settings.odometry_mode,
                odometry_epoch=settings.odometry_epoch,
            ))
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
            return (acquired, car.pose, car.actuators, car.command, car.take_samples(), car.pace_snapshot(),
                    car.take_pan(car.stereo_stamp(acquired)), car.pickup_snapshot())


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


EXTERNAL_SIZE = (1280, 720)


def make_rgb_product(rep, camera, size):
    product = rep.create.render_product(str(camera.GetPath()), size)
    color = rep.annotators.get("rgb")
    color.attach(product)
    return product, color


class ObserverCamera:
    """Follow the car along the ground so the observer can see the chassis lift and tilt."""

    def __init__(self, stage, rep):
        from pxr import Gf, UsdGeom
        self.rep = rep
        mount = UsdGeom.Xform.Define(stage, "/World/DriverObserver")
        self.translate = mount.AddTranslateOp()
        self.heading = mount.AddRotateZOp()
        self.camera = UsdGeom.Camera.Define(stage, "/World/DriverObserver/Camera")
        self.camera.CreateFocalLengthAttr(18.)
        self.camera.CreateHorizontalApertureAttr(27.)
        self.camera.CreateVerticalApertureAttr(27. * EXTERNAL_SIZE[1] / EXTERNAL_SIZE[0])
        self.camera.CreateClippingRangeAttr(Gf.Vec2f(.02, 200.))
        self.transform = self.camera.AddTransformOp()
        self.product = self.color = None
        self.active = False
        self.settings = None

    def update(self, command, base):
        from pxr import Gf
        if command.external_view != self.active:
            self.active = command.external_view
            if self.product is None:
                self.product, self.color = make_rgb_product(self.rep, self.camera, EXTERNAL_SIZE)
            self.product.hydra_texture.set_updates_enabled(self.active)
        if self.active:
            place(self.translate, self.heading, Pose(base.x, base.y, base.yaw))
        settings = (command.observer_forward_m, command.observer_height_m, command.observer_pitch_deg)
        if self.active and self.settings != settings:
            self.settings = settings
            forward, height, pitch_deg = settings
            angle = math.radians(pitch_deg)
            eye = Gf.Vec3d(forward, 0., height)
            direction = Gf.Vec3d(math.cos(angle), 0., -math.sin(angle))
            up = Gf.Vec3d(math.sin(angle), 0., math.cos(angle))
            self.transform.Set(Gf.Matrix4d().SetLookAt(eye, eye + direction, up).GetInverse())

    def write(self, ipc, sequence, acquired):
        if self.active:
            import numpy as np
            pixels = np.asarray(self.color.get_data())
            width, height = EXTERNAL_SIZE
            if pixels.shape not in ((height, width, 3), (height, width, 4)):
                raise RuntimeError(f"Unexpected external camera image shape {pixels.shape}")
            write_camera(ipc, sequence, acquired, np.ascontiguousarray(pixels[:, :, :3]), name="external.rgb")


def load_requested_course(stage, run, ipc, driver):
    """Switch scenery and start a new vehicle reset epoch before its first exposure."""
    path = ipc / "course-request.json"
    try:
        data = path.read_bytes()
    except FileNotFoundError:
        return None
    path.unlink()
    from pxr import Sdf, Tf

    reply = dict(success=False)
    try:
        request = json.loads(data)
        reply.update(course=request["course"], request_id=request["request_id"], reset_car_id=request["reset_car_id"])
        if "cone_rows" in request:
            reply["cone_rows"] = request["cone_rows"]
        name = course_id(reply["course"])
        reset_id = reply["reset_car_id"]
        pickup_id = request.get("pickup_id", 0)
        if type(reset_id) is not int or type(reply["request_id"]) is not int or type(pickup_id) is not int or pickup_id < 0:
            raise ValueError("Invalid track request counters")
        source = scene_for_drive(name, run, request.get("cone_rows", "both"))
        layer = Sdf.Layer.FindOrOpen(str(source))
        if not layer or not layer.defaultPrim:
            raise ValueError(f"Cannot load track {name}")
        pace = PaceCar(name)
        with driver.lock:
            car = driver.vehicle
            if reset_id <= car.reset_car_id:
                raise ValueError("Track request was superseded by a vehicle reset")
            references = stage.GetPrimAtPath(COURSE_ROOT).GetReferences()
            if not references.SetReferences([Sdf.Reference(str(source))]):
                raise RuntimeError(f"Cannot switch to track {name}")
            now = time.monotonic_ns()
            car.advance(now)
            car.pace = pace
            # A command read by the input thread before this switch belongs to
            # the old grid. Only a held manual trigger needs a release on the new one.
            car.command = replace(car.command, stamp_ns=now, speed_m_per_s=0., steering_rad=0.,
                                  throttle_pressed=False if car.command.autonomous else car.command.throttle_pressed,
                                  reset_car_id=reset_id, pickup_id=max(car.pickup_id, pickup_id))
            car.apply_controls(car.command)
        reply.update(course=name, success=True)
    except (KeyError, OSError, TypeError, ValueError, RuntimeError, Tf.ErrorException) as error:
        reply["error"] = str(error)
    return reply


def stream(app, args):
    import numpy as np
    import omni.replicator.core as rep
    import omni.usd
    from front_wheels import FrontWheels

    stage = omni.usd.get_context().get_stage()
    course = args.course
    cone_rows = args.cone_rows
    source = scene_for_drive(course, args.run, cone_rows)
    translation, rotation, cameras = make_scene(stage, course, args.camera_model, scene_source=source,
                                               course_root=COURSE_ROOT, full_attitude=True)
    wheels = FrontWheels(stage, ROBOT)
    pose = Pose(0., 0., 0.)
    place(translation, rotation, pose)
    pace = PaceCar(course)
    body = PaceBody(stage)
    body.update(None if args.no_pace_car else pace.pose)
    observer = ObserverCamera(stage, rep)
    pan_op = stage.GetPrimAtPath(ROBOT + "/front_camera_mount").GetAttribute("xformOp:rotateZ:pan")
    pan_op.Set(0.)

    profile = None if args.camera_model == "generic" else load_profile(args.camera_model)
    if profile:
        rgb_camera, left, right = cameras
        size = profile.rgb.width, profile.rgb.height
        eye_size = profile.left.width, profile.left.height
    else:
        left, right = cameras
        rgb_camera, size, eye_size = left, (WIDTH, HEIGHT), (WIDTH, HEIGHT)
    product, color = make_rgb_product(rep, rgb_camera, size)
    with_depth = args.pipeline != "camera"
    filtered = args.pipeline == "filtered"
    depth = None
    if with_depth:
        depth = rep.annotators.get("distance_to_image_plane")
        depth.attach(product)
    eyes = []
    if filtered:
        eyes = [make_rgb_product(rep, camera, eye_size) for camera in ((left, right) if profile else (right,))]
    sensor = add_imu(stage, left, pose, imu.profile(camera_model=args.camera_model), profile) if filtered else None
    common = dict(stream_header(rgb_camera, size), camera_model=args.camera_model,
                  stereo_baseline_m=profile.baseline_m if profile else BASELINE_M,
                  optical_frame=FRAMES["rgb" if profile else "left"])
    if profile:
        for label, camera in (("stereo_left", left), ("stereo_right", right)):
            header = stream_header(camera, eye_size)
            common[label] = {key: header[key] for key in GRID}
        check_grids(common, profile)
    if sensor:
        common["imu_calibration"] = sensor.calibration
    identity = dict(camera_model=args.camera_model, generation=common["generation"])
    rep.orchestrator.set_capture_on_play(False)
    rep.orchestrator.step(rt_subframes=8, delta_time=0., wait_for_render=True)
    period = round(1e9 / args.fps)
    peer_context = connect(str(args.ipc / "sensor.sock"), 60) if with_depth else nullcontext(None)
    with peer_context as peer, (args.run / "render.jsonl").open("w", buffering=1) as log:
        car = WallVehicle(time.monotonic_ns(), pose, sensor, pace, pace_enabled=not args.no_pace_car,
                          odometry_mode=args.odometry_mode)
        deadline = car.start_ns
        previous_acquisition = None
        previous_wheels = dict(speed_m_per_s=0., steering_rad=0.)
        sender_context = CaptureSender(peer) if peer is not None else nullcontext(None)
        with Driver(car, args.ipc) as driver, sender_context as sender:
            sequence = 0
            while not args.frames or sequence < args.frames:
                if not app.is_running():
                    raise RuntimeError("Isaac closed during manual driving")
                if (args.ipc / "stop").exists():
                    if sender is not None:
                        sender.abort()
                    return
                if (args.ipc / "finish-run").exists():
                    break
                sequence += 1
                change = load_requested_course(stage, args.run, args.ipc, driver)
                if change and change["success"]:
                    course = change["course"]
                    cone_rows = change.get("cone_rows", "both")
                    previous_wheels = dict(speed_m_per_s=0., steering_rad=0.)
                acquired, base, state, command, samples, (pace_pose, pace_log), (pan_angle, pan_events), pickup_log = driver.snapshot()
                stereo_ns = car.stereo_stamp(acquired)
                current_wheels = command.wheel_targets(acquired)
                # The timestamp describes precisely the vehicle pose in every sensor output.
                place(translation, rotation, base)
                wheels.update(state.steering_rad, state.front_left_travel_m, state.front_right_travel_m)
                body.update(pace_pose)
                pan_op.Set(math.degrees(pan_angle))
                observer.update(command, base)
                rgb, optical_z = capture_camera(rep, color, depth, size)
                if rgb.shape != (size[1], size[0], 3) or rgb.dtype != np.uint8:
                    raise RuntimeError("Unexpected onboard RGB image format")
                write_camera(args.ipc, sequence, acquired, rgb)
                camera_ready = time.monotonic_ns()
                observer.write(args.ipc, sequence, acquired)
                write_json(args.ipc / "pose.json", dict(identity, sequence=sequence, acquisition_ns=acquired,
                           course=course, cone_rows=cone_rows, manual_reset_epoch=pace_log["manual_reset_epoch"],
                           x_m=base.x, y_m=base.y, yaw_rad=base.yaw, **pickup_log))
                if change:
                    write_json(args.ipc / "course-result.json", dict(change, acquisition_ns=acquired))
                elapsed = (acquired - car.start_ns) / 1e9
                if sender is not None:
                    dt = (acquired - previous_acquisition) / 1e9 if previous_acquisition else 1 / args.fps
                    header = dict(common, sequence=sequence, acquisition_ns=acquired, dt_s=dt, stereo_timestamp_ns=stereo_ns,
                                  pan_commands=pan_events, autonomous=command.autonomous, authority_epoch=command.authority_epoch,
                                  policy_reset_id=command.policy_reset_id,
                                  odometry_mode=command.odometry_mode, odometry_epoch=command.odometry_epoch,
                                  issued_drive_command=previous_wheels,
                                  manual_reset_epoch=pace_log["manual_reset_epoch"], pace_reset_epoch=pace_log["pace_reset_epoch"],
                                  pace_reference=pace_log["pace_reference"])
                    if filtered:
                        header["imu_samples"] = samples
                    mono_eyes = [mono8(eye_color.get_data(), *eye_size) for _, eye_color in eyes]
                    sender.submit(encode_capture(header, rgb, optical_z, mono_eyes))
                log.write(json.dumps(dict(identity, sequence=sequence, acquisition_ns=acquired, stereo_timestamp_ns=stereo_ns,
                          course=course, cone_rows=cone_rows, simulation_time_s=elapsed, camera_ready_ns=camera_ready,
                          odometry_mode=command.odometry_mode, odometry_epoch=command.odometry_epoch,
                          x_m=base.x, y_m=base.y, yaw_rad=base.yaw, speed_m_per_s=state.speed_m_per_s,
                          steering_rad=state.steering_rad, grip=command.grip,
                          lateral_m_per_s=state.lateral_m_per_s, rear_lateral_m_per_s=state.rear_lateral_m_per_s,
                          yaw_rate_rad_per_s=state.yaw_rate_rad_per_s, command_stamp_ns=command.stamp_ns,
                          command_speed_m_per_s=current_wheels["speed_m_per_s"],
                          command_steering_rad=current_wheels["steering_rad"],
                          pan_angle_rad=pan_angle,
                          autonomous=command.autonomous, authority_epoch=command.authority_epoch,
                          policy_reset_id=command.policy_reset_id, external_view=command.external_view,
                          imu_sample_count=len(samples), **pace_log, **pickup_log)) + "\n")
                previous_wheels = current_wheels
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
    parser.add_argument("--course", type=course_id, default="technical-scaled")
    parser.add_argument("--cone-rows", choices=CONE_ROWS, default="both")
    parser.add_argument("--camera-model", choices=CAMERA_MODELS, default="d455")
    parser.add_argument("--odometry-mode", choices=ODOMETRY_MODES)
    parser.add_argument("--pipeline", choices=("camera", "raw", "filtered"), required=True)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--no-pace-car", action="store_true", help="start with the centerline pace car disabled")
    parser.add_argument("--frames", type=int, default=0, help="number of camera frames (0 for interactive driving)")
    args = parser.parse_args()
    if args.odometry_mode is None:
        args.odometry_mode = "vio" if args.pipeline == "filtered" else "off"
    if args.pipeline != "filtered" and args.odometry_mode != "off":
        parser.error("VO and VIO require the filtered pipeline")
    if args.frames < 0 or not 1 <= args.fps <= 120:
        parser.error("need 1..120 fps and a nonnegative frame count")
    run_headless(stream, args, zero_delay=True)
