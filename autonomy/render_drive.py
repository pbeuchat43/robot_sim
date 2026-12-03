#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Render a rectified stereo pair on the campus Slash and advance under scheduled commands.

Wire payload: uint32 BE JSON byte length, JSON, RGB8 and matched float32 LE optical Z.
Calibrated models append left and right mono8 at their stereo resolution. Generic appends right mono8. The client replies with one newline-delimited JSON command for this sequence.
Drive dynamics use fixed simulation time. Host acquisition timestamps surround real renders.
With --pan-enabled, pan_command is a normalized absolute position, positive left. It takes
effect on the same scheduled capture-to-command delay as the speed and steering request.
"""
import argparse
from contextlib import nullcontext
import json
import math
import os
from pathlib import Path
import random
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "perception"))
from camera_setup import CAMERA_MODELS, FRAMES, GRID, check_grids, from_left, load_profile, mount_from_imu
from command_timing import CommandSchedule
from pan_servo import PAN_PIVOT_M, PanServo
from classroom_handover import COURSE_NAME as HANDOVER
from variable_s import CONE_LAYOUTS, DRIVE_COURSES, course_scene, drive_cone_layout
import imu
from policy_parameters import PARAMS
from plant import Actuators, Pose, WHEELBASE_M, advance
from render_route import CAMERA, ROBOT, optical_pose
from render_sign import HEIGHT, WIDTH, capture_pair, connect, run_headless, send_capture, stream_header

BASELINE_M = .065  # Provisional; the surveyed optical mount is the rig midpoint.
MAX_SPEED_M_PER_S = PARAMS.vehicle.max_command_speed_m_per_s
MAX_STEERING_RAD = PARAMS.vehicle.max_command_steering_rad
# Two subframes and the Isaac zero-delay render fence are both required. With one
# subframe the settled RGB, depth and stereo views can correspond to an earlier pose.
MIN_CAPTURE_SUBFRAMES = 2


def read_command(stream, sequence, *, pan_enabled=False):
    line = stream.readline(4096)
    if not line.endswith(b"\n"):
        raise ValueError(f"Missing complete command for sequence {sequence}")
    command = json.loads(line)
    if type(command.get("sequence")) is not int or command["sequence"] != sequence:
        raise ValueError(f"Command sequence does not match capture {sequence}")
    speed, steering = command["speed_m_per_s"], command["steering_rad"]
    if (type(speed) not in (float, int) or type(steering) not in (float, int)
            or not 0 <= speed <= MAX_SPEED_M_PER_S or not abs(steering) <= MAX_STEERING_RAD):
        raise ValueError(f"Command {sequence} exceeds forward speed or steering limits")
    if pan_enabled:
        pan = command.get("pan_command")
        if type(pan) not in (float, int) or not -1. <= pan <= 1.:
            raise ValueError(f"Command {sequence} requires a finite pan_command in [-1,1]")
        return speed, steering, pan
    return speed, steering


def textured_floor(stage, bounds=(-4.0, 12.0, -5.0, 10.0)):
    """Author deterministic, nonrepeating, world-fixed aggregate features on the floor.

    Individual irregular 15–80 mm chips are geometry and require no shader network,
    external textures, UVs or image-space overlays. Positions are independent of
    the course and the vehicle. The layer is less than one millimetre thick.
    """
    from pxr import Gf, Sdf, UsdGeom, UsdShade

    rng = random.Random(107245)
    area = (bounds[1] - bounds[0]) * (bounds[3] - bounds[2])
    colors = ((.046, .042, .038), (.095, .083, .074), (.32, .30, .27), (.46, .43, .40))
    for group, color in enumerate(colors):
        path = f"/World/Aggregate/Stone{group}"
        points, counts = [], []
        for _ in range(round(area * 12)):
            x, y = rng.uniform(*bounds[:2]), rng.uniform(*bounds[2:])
            major = .5 * rng.uniform(.018, .080)
            minor = major * rng.uniform(.42, .90)
            heading = rng.uniform(0, math.tau)
            cos_h, sin_h = math.cos(heading), math.sin(heading)
            corners = rng.randrange(4, 8)
            for i in range(corners):
                angle = (i + rng.uniform(-.2, .2)) * math.tau / corners
                radius = rng.uniform(.78, 1.0)
                u, v = major * radius * math.cos(angle), minor * radius * math.sin(angle)
                points.append((x + u*cos_h - v*sin_h, y + u*sin_h + v*cos_h, .0004 + group*.0001))
            counts.append(corners)
        mesh = UsdGeom.Mesh.Define(stage, path)
        mesh.CreatePointsAttr(points)
        mesh.CreateExtentAttr(UsdGeom.PointBased.ComputeExtent(mesh.GetPointsAttr().Get()))
        mesh.CreateFaceVertexCountsAttr(counts)
        mesh.CreateFaceVertexIndicesAttr(list(range(len(points))))
        mesh.CreateSubdivisionSchemeAttr("none")
        mesh.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        material = UsdShade.Material.Define(stage, f"/World/Looks/Stone{group}")
        shader = UsdShade.Shader.Define(stage, material.GetPath().AppendChild("Surface"))
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(.94)
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material)


def make_scene(stage, course="bend", camera_model="generic", cone_layout="authored", *, full_attitude=False,
               pan_pivot_m=PAN_PIVOT_M, scene_source=None, course_root=None):
    from pxr import Gf, UsdGeom

    UsdGeom.SetStageMetersPerUnit(stage, 1)
    UsdGeom.SetStageUpAxis(stage, "Z")
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    source = scene_source if scene_source is not None else course_scene(course, cone_layout)
    environment = UsdGeom.Xform.Define(stage, course_root) if course_root else world
    if not source.is_file() or not environment.GetPrim().GetReferences().AddReference(str(source)):
        raise RuntimeError(f"Cannot reference the cone course {source}")
    if course_root:
        # Keep the live rig outside the replaceable course reference. All sensor
        # paths and render products then survive a change of scenery.
        stage.OverridePrim(f"{course_root}/Robot").SetActive(False)
        stage.OverridePrim(ROBOT).GetReferences().AddReference(str(source), ROBOT)
    base = UsdGeom.Xform.Get(stage, ROBOT)
    if not (base and UsdGeom.Camera.Get(stage, CAMERA)):
        raise ValueError("Missing campus vehicle or pinhole camera in course")
    # The reference supplies static environment and CAD. Override xformOpOrder
    # so the scripted course's time samples are never composed into the driven pose.
    translate = base.AddTranslateOp(opSuffix="drive")
    rotate = base.AddRotateXYZOp(opSuffix="drive") if full_attitude else base.AddRotateZOp(opSuffix="drive")
    base.SetXformOpOrder([translate, rotate])
    mount = ROBOT + "/front_camera_mount"
    housing = stage.GetPrimAtPath(mount)
    # Snapshot the selected shaft in the replay, including historical profiles
    # that placed it at the stereo midpoint. Both pivot ops share this attribute.
    midpoint = housing.GetAttribute("xformOp:translate").Get()
    housing.GetAttribute("xformOp:translate:panPivot").Set(Gf.Vec3d(*pan_pivot_m) - midpoint)
    if camera_model != "generic":
        from camera_rig import select_camera_model

        select_camera_model(stage, mount, camera_model)
        cameras = [UsdGeom.Camera.Get(stage, f"{mount}/{FRAMES[role]}/Camera") for role in ("rgb", "left", "right")]
        if not all(cameras):
            raise ValueError(f"Incomplete cameraModel variant {camera_model}")
    else:
        cameras = []
        for name, offset in (("LeftCamera", -.5 * BASELINE_M), ("RightCamera", .5 * BASELINE_M)):
            # The common parent has ROS optical axes. Its +X points image-right.
            path = CAMERA.rsplit("/", 1)[0] + "/" + name
            camera = UsdGeom.Camera.Define(stage, path)
            camera.GetPrim().GetReferences().AddInternalReference(CAMERA)
            mount_ops = camera.GetOrderedXformOps()
            shift = camera.AddTranslateOp(opSuffix="baseline")
            shift.Set(Gf.Vec3d(offset, 0, 0))
            camera.SetXformOpOrder([shift, *mount_ops])
            cameras.append(camera)
    if course in ("bend", HANDOVER):
        textured_floor(stage)
    return translate, rotate, cameras


def mirror_split_scene(stage):
    """Reflect the cone survey and terrain, leaving the stereo camera rig right-handed."""
    from pxr import Gf, UsdGeom
    for prim in [*stage.GetPrimAtPath("/World/Cones").GetChildren(),stage.GetPrimAtPath("/World/Floor")]:
        translation = prim.GetAttribute("xformOp:translate")
        x,y,z = translation.Get()
        translation.Set(Gf.Vec3d(x,-y,z))
    surface = UsdGeom.Xformable(stage.GetPrimAtPath("/World/Surface"))
    surface.AddScaleOp(opSuffix="mirrorCourse").Set(Gf.Vec3f(1,-1,1))


def place(translation, rotation, base, time_code=None):
    from pxr import Gf, Usd, UsdGeom

    sample = Usd.TimeCode.Default() if time_code is None else time_code
    translation.Set(Gf.Vec3d(base.x, base.y, getattr(base,"z",0.)), sample)
    if rotation.GetOpType() == UsdGeom.XformOp.TypeRotateXYZ:
        angles = (getattr(base,"roll",0.), getattr(base,"pitch",0.), base.yaw)
        rotation.Set(Gf.Vec3f(*map(math.degrees,angles)), sample)
    else:
        rotation.Set(math.degrees(base.yaw), sample)


def save_replay(stage, translation, rotation, history, fps, path, course="bend", cone_layout="authored",
                *, pan=None):
    from pxr import Sdf, Usd

    for index, pose in enumerate(history):
        place(translation, rotation, pose, Usd.TimeCode(index))
    place(translation, rotation, history[0])
    if pan is not None:
        angle = stage.GetPrimAtPath(ROBOT + "/front_camera_mount").GetAttribute("xformOp:rotateZ:pan")
        start, end = imu.image_stamp(1,fps), imu.image_stamp(len(history),fps)
        for stamp,value in pan.keyframes(start,end):
            frame = len(history)-1 if stamp == end else (stamp-start)*fps/imu.NS
            angle.Set(math.degrees(value), Usd.TimeCode(frame))
        angle.Set(math.degrees(pan.angle_at(start)))
    # Limit the reusable layer to the drive environment. Referenced cone/robot
    # assets resolve relative to this output irrespective of the playback cwd.
    layer = Sdf.Layer.CreateAnonymous()
    Sdf.CopySpec(stage.GetRootLayer(), "/World", layer, "/World")
    layer.GetPrimAtPath("/World").referenceList.explicitItems = [
        Sdf.Reference(os.path.relpath(course_scene(course, cone_layout), path.resolve().parent))
    ]
    layer.defaultPrim = "World"
    layer.startTimeCode, layer.endTimeCode = 0, len(history) - 1
    layer.framesPerSecond = layer.timeCodesPerSecond = fps
    layer.pseudoRoot.SetInfo("metersPerUnit", 1.0)
    layer.pseudoRoot.SetInfo("upAxis", "Z")
    path.parent.mkdir(parents=True, exist_ok=True)
    if not layer.Export(str(path)):
        raise RuntimeError(f"Could not export driven poses to {path}")


def mono8(color, width, height):
    import numpy as np

    rgba = np.asarray(color)
    if rgba.shape not in ((height, width, 3), (height, width, 4)) or rgba.dtype != np.uint8:
        raise RuntimeError(f"Malformed right-eye image {rgba.shape} {rgba.dtype}")
    # BT.601 luminance, rounded to uint8 without carrying alpha across the socket.
    rgb = rgba[..., :3].astype(np.uint16)
    return ((77*rgb[..., 0] + 150*rgb[..., 1] + 29*rgb[..., 2] + 128) >> 8).astype(np.uint8)


def add_imu(stage, left, base, config, profile=None):
    from pxr import Gf, UsdGeom

    # The mounting offsets are relative to the existing camera housing (FLU).
    mount = UsdGeom.Xform.Define(stage, ROBOT + "/front_camera_mount/front_camera_imu")
    calibrated = None
    baseline = BASELINE_M
    if profile:
        pose = mount_from_imu(profile, config)
        if any(config["mount_offset_m"]) or any(config["mount_rpy_deg"]):
            mount.MakeMatrixXform().Set(Gf.Matrix4d(*[x for row in zip(*pose) for x in row]))
        calibrated = from_left(profile.left.mount_from_optical, pose)
        cache = UsdGeom.XformCache()
        parent = stage.GetPrimAtPath(ROBOT + "/front_camera_mount")
        actual = cache.GetLocalToWorldTransform(mount.GetPrim()) * cache.GetLocalToWorldTransform(parent).GetInverse()
        if any(math.dist(row, expected) > 1e-7 for row,expected in zip(actual,zip(*pose))):
            raise ValueError(f"{profile.name}: composed IMU pose differs from the calibrated mount")
        baseline = profile.baseline_m
    else:
        # A generic variant can also supply an identity IMU prim.
        mount.MakeMatrixXform().Set(Gf.Matrix4d(1))
        translate = mount.AddTranslateOp(opSuffix="driveImu")
        rotate = mount.AddRotateXYZOp(opSuffix="driveImu")
        translate.Set(Gf.Vec3d(*config["mount_offset_m"]))
        rotate.Set(Gf.Vec3f(*config["mount_rpy_deg"]))
        mount.SetXformOpOrder([translate, rotate])
    origin, optical_axes = optical_pose(left)
    world_to_base = imu.rot_rpy(0,0,-base.yaw)
    base_from_left_R = imu.compose(world_to_base, tuple(zip(*optical_axes)))
    base_from_left_t = imu.rotate(world_to_base,(origin[0]-base.x,origin[1]-base.y,origin[2]))
    return imu.CameraIMU(config,base_from_left_R,base_from_left_t,baseline,base.yaw,calibrated)


def stream(app, args):
    import omni.replicator.core as rep
    import omni.usd

    stage = omni.usd.get_context().get_stage()
    cone_layout = drive_cone_layout(args.course, getattr(args, "cone_layout", None))
    pan = PanServo() if getattr(args,"pan_enabled",False) else None
    handling = None
    if getattr(args, "handling_event", None):
        from handling_fixture import HandlingFixture
        from variable_s import SReference, VARIABLE_S, start_pose
        if args.course not in VARIABLE_S or args.handling_truth is None:
            raise ValueError("Handling requires an S-course and a separate truth output path")
        survey = SReference(args.course, cone_layout)
        target = Pose(*start_pose(args.course,args.handling_target_m,0.,0.))
        height = getattr(args,"handling_low_height_m",None)
        handling = HandlingFixture(args.handling_event,args.fps,args.handling_station_m,target,
                                   low_hold=getattr(args,"handling_low_hold",False),
                                   low_height_m=.02 if height is None else height,
                                   slow_finish=getattr(args,"handling_slow_finish",False))
    translate, rotate, cameras = make_scene(stage, args.course, args.camera_model, cone_layout,
                                            full_attitude=handling is not None)
    if pan is not None:
        pan_op = stage.GetPrimAtPath(ROBOT + "/front_camera_mount").GetAttribute("xformOp:rotateZ:pan")
        pan_op.Set(0.)
    if getattr(args,"mirror_course",False):
        mirror_split_scene(stage)
    profile = None
    if args.camera_model == "generic":
        left, right = cameras
        rgb_camera, rgb_size, eye_size = left, (WIDTH, HEIGHT), (WIDTH, HEIGHT)
    else:
        profile = load_profile(args.camera_model)
        rgb_camera, left, right = cameras
        rgb_size = (profile.rgb.width, profile.rgb.height)
        eye_size = (profile.left.width, profile.left.height)
    base = Pose(args.initial_x_m, args.initial_y_m, args.initial_yaw_rad)
    place(translate, rotate, base)
    rgb_product = rep.create.render_product(str(rgb_camera.GetPath()), rgb_size)
    rgbd = [rep.annotators.get(name) for name in ("rgb", "distance_to_image_plane")]
    for annotator in rgbd:
        annotator.attach(rgb_product)
    eyes = []
    for camera in ([left, right] if profile else [right]):
        if camera == left and profile.rgb == profile.left:
            eyes.append(rgbd[0])  # The ZED detector and stereo left consume the identical left-eye render.
            continue
        product = rep.create.render_product(str(camera.GetPath()), eye_size)
        color = rep.annotators.get("rgb")
        color.attach(product)
        eyes.append(color)
    rep.orchestrator.set_capture_on_play(False)
    rep.orchestrator.step(rt_subframes=8, delta_time=0.0, wait_for_render=True)

    sensor = None
    if args.imu:
        sensor = add_imu(stage, left, base, imu.profile(args.imu_profile, args.camera_model), profile)
        samples = sensor.stationary_preroll()
    dt = 1 / args.fps
    common = dict(stream_header(rgb_camera, rgb_size), camera_model=args.camera_model,
                  stereo_baseline_m=profile.baseline_m if profile else BASELINE_M,
                  optical_frame=FRAMES["rgb" if profile or pan is not None else "left"],
                  route_sequence_count=args.frames, dt_s=dt)
    if getattr(args, "camera_generation", None):
        common["generation"] = args.camera_generation
    if profile:
        for label, camera in (("stereo_left", left), ("stereo_right", right)):
            info = stream_header(camera, eye_size)
            common[label] = {name: info[name] for name in GRID}
        check_grids(common, profile)
    history = []
    actuators = Actuators()
    schedule = CommandSchedule(args.fps, args.command_delay_ms)
    applied = []
    truth_output = args.handling_truth.open("w",buffering=1) if handling else nullcontext()
    pan_truth_path = getattr(args,"pan_truth",None)
    pan_output = pan_truth_path.open("w",buffering=1) if pan_truth_path else nullcontext()
    with (truth_output as truth, pan_output as pan_truth,
          connect(str(args.socket), args.socket_timeout) as peer, peer.makefile("rb") as commands):
        deadline = time.monotonic()
        for sequence in range(1, args.frames + 1):
            if not app.is_running():
                raise RuntimeError(f"Isaac stopped before drive capture {sequence}")
            place(translate, rotate, base)
            history.append(base)
            stereo_ns = imu.image_stamp(sequence,args.fps)
            if pan is not None:
                pan_angle = pan.angle_at(stereo_ns)
                pan_op.Set(math.degrees(pan_angle))
            origin, axes = optical_pose(rgb_camera)
            # Both products render during the same step and the vehicle is held
            # stationary until the command for this observation arrives.
            acquired, rgb, depth = capture_pair(rep, rgbd, max(MIN_CAPTURE_SUBFRAMES,args.rt_subframes), rgb_size)
            rgbd_ready_ns = time.monotonic_ns()
            mono = [mono8(eye.get_data(), *eye_size) for eye in eyes]
            render_ready_ns = time.monotonic_ns()
            capture_ns, due_ns = schedule.times(sequence)
            header = dict(common, sequence=sequence, acquisition_ns=acquired,
                          rgbd_ready_ns=rgbd_ready_ns, render_ready_ns=render_ready_ns,
                          simulation_time_s=(sequence - 1) * dt, base_xyz_m=(base.x, base.y, getattr(base,"z",0.)),
                          base_yaw_rad=base.yaw, usd_optical_origin_world_m=origin,
                          usd_optical_axes_world=axes, plant=actuators.telemetry(args.plant),
                          command_schedule=dict(source_sequence=sequence, capture_sim_ns=capture_ns, apply_sim_ns=due_ns),
                          applied_commands=applied, active_command_sequence=schedule.active_sequence,
                          pending_command_count=schedule.pending_count)
            header["stereo_timestamp_ns"] = stereo_ns
            if sensor:
                header.update(imu_samples=samples, imu_calibration=sensor.calibration)
            send_capture(peer, header, rgb, depth)
            for pixels in mono:
                peer.sendall(memoryview(pixels).cast("B"))
            command = read_command(commands, sequence, pan_enabled=pan is not None)
            speed, steering = command[:2]
            if pan is not None:
                pan.submit(stereo_ns+schedule.delay_ns, command[2])
                if not args.scene_output:
                    pan.discard_before(stereo_ns)
                if pan_truth:
                    record = dict(sequence=sequence, stereo_timestamp_ns=stereo_ns, pan_angle_rad=pan_angle,
                                  pan_command=command[2], apply_stereo_ns=stereo_ns+schedule.delay_ns)
                    pan_truth.write(json.dumps(record,allow_nan=False)+"\n")
            if handling:
                station = survey.project(base.x-.5*WHEELBASE_M*math.cos(base.yaw),
                                         base.y-.5*WHEELBASE_M*math.sin(base.yaw))[0]
                handling.observe(sequence,base,station,speed,actuators.speed_m_per_s)
                truth.write(json.dumps(handling.record(sequence,base,station),allow_nan=False)+"\n")
            schedule.submit(sequence, speed, steering)
            if sequence < args.frames:
                trace = [] if sensor else None
                base, actuators, applied = schedule.advance(base, actuators, args.plant, trace)
                held = handling and handling.start is not None and sequence < handling.release
                if held:
                    # A person prescribes the pose while carrying/guiding the car. The
                    # wheel actuators and command scheduler above still realize all requests.
                    base = handling.trajectory.pose((sequence+1-handling.start)/args.fps)
                    if sensor:
                        samples = sensor.sample_prescribed(handling.trajectory.pose, imu.image_stamp(handling.start,args.fps),
                                                           imu.image_stamp(sequence+1,args.fps), pan=pan)
                elif sensor:
                    samples = sensor.sample_motion(trace, imu.image_stamp(sequence,args.fps),
                                                   imu.image_stamp(sequence+1,args.fps), args.plant, pan=pan)
                deadline = max(deadline + dt, time.monotonic())
                time.sleep(max(0, deadline - time.monotonic()))
    if args.scene_output:
        save_replay(stage, translate, rotate, history, args.fps, args.scene_output, args.course, cone_layout,
                    pan=pan)
    print(f"Completed {len(history)} stereo observations and {len(history)-1} commanded steps", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--socket", type=Path, required=True)
    parser.add_argument("--camera-model", choices=CAMERA_MODELS, default="generic")
    parser.add_argument("--camera-generation", help="camera session identity allocated by the driving launcher")
    parser.add_argument("--mirror-course", action="store_true")
    parser.add_argument("--cone-layout", choices=CONE_LAYOUTS,
                        help="uses the same per-course defaults as autonomy/run.py")
    parser.add_argument("--handling-event", choices=("slide","lift"))
    parser.add_argument("--handling-low-hold", action="store_true",
                        help="pause level just above nominal ride height before set-down")
    parser.add_argument("--handling-low-height-m", type=float, help="low held height change in metres (default 0.020)")
    parser.add_argument("--handling-slow-finish", action="store_true",
                        help="finish the slide with 22 cm of slow continuous movement over 7 s")
    parser.add_argument("--handling-station-m", type=float)
    parser.add_argument("--handling-target-m", type=float)
    parser.add_argument("--handling-truth", type=Path)
    parser.add_argument("--course", choices=DRIVE_COURSES, default="bend")
    parser.add_argument("--plant", choices=("ideal", "limited"), default="ideal",
                        help="ideal bicycle or acceleration-, steering- and lateral-force-limited bicycle")
    parser.add_argument("--imu", action="store_true", help="emit camera-mounted IMU samples on the stereo simulation clock")
    parser.add_argument("--pan-enabled", action="store_true",
                        help="actuate the camera from normalized pan_command on the drive command schedule")
    parser.add_argument("--pan-truth", type=Path, help="record pan angle at each capture in a separate evaluation file")
    parser.add_argument("--imu-profile", type=Path,
                        help="JSON IMU mounting, rate, gravity and stochastic parameters")
    parser.add_argument("--frames", type=int, default=240)
    parser.add_argument("--fps", type=int, default=15)
    parser.add_argument("--command-delay-ms", type=float, default=0.,
                        help="fixed capture-to-command delay in simulated milliseconds")
    parser.add_argument("--initial-x-m", type=float, default=0)
    parser.add_argument("--initial-y-m", type=float, default=0)
    parser.add_argument("--initial-yaw-rad", type=float, default=0)
    parser.add_argument("--rt-subframes", type=int, default=MIN_CAPTURE_SUBFRAMES,
                        help="render subframes per exposure (minimum two for pose synchronization)")
    parser.add_argument("--socket-timeout", type=float, default=30)
    parser.add_argument("--scene-output", type=Path, help="save the observed trajectory as an animated USD")
    args = parser.parse_args()
    if args.pan_truth and not args.pan_enabled:
        parser.error("--pan-truth requires --pan-enabled")
    if args.handling_low_hold and args.handling_event != "lift":
        parser.error("a low hold requires --handling-event lift")
    if args.handling_slow_finish and args.handling_event != "slide":
        parser.error("a slow finish requires --handling-event slide")
    if args.handling_low_height_m is not None and (not args.handling_low_hold or not 0. < args.handling_low_height_m < .24):
        parser.error("a low height requires --handling-low-hold and a height strictly between 0 and 0.24 m")
    if args.handling_event and (not args.handling_truth or not all(
            value is not None and math.isfinite(value) for value in (args.handling_station_m,args.handling_target_m))):
        parser.error("a handling event requires finite source and target stations and a truth file")
    if not math.isfinite(args.command_delay_ms * 1e6) or args.command_delay_ms < 0:
        parser.error("--command-delay-ms must be nonnegative and finite in nanoseconds")
    if (args.frames < 1 or not 1 <= args.fps <= 120 or args.rt_subframes < 1
            or not 0 < args.socket_timeout <= 3600
            or not all(map(math.isfinite, (args.initial_x_m, args.initial_y_m, args.initial_yaw_rad)))):
        parser.error("invalid frame count, rate, initial pose or timeout")
    run_headless(stream, args, zero_delay=True)
