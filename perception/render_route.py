#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Move the referenced robot through a fixed ROS-world scene and stream its RGB-D camera."""

import argparse
import json
import math
import os
from pathlib import Path
import statistics
import time

from route_fixture import CAMERA_MODELS, get_fixture
from render_sign import (SIGN_HALF_WIDTH_M, capture_pair, connect, make_scenery,
                         raster_size, run_headless, send_capture, stream_header)


ROBOT = "/World/Robot"
CAMERA = ROBOT + "/front_camera_mount/front_camera_optical/Camera"
MODEL = Path(__file__).resolve().parents[1] / "models/slash.usda"
CAMPUS_MODEL = MODEL.with_name("slash_campus.usda")


class RoutePlan:
    """Sample the six-second approach, six-second turn and eight-second pass at a fixed rate."""

    def __init__(self, fps):
        if not isinstance(fps, int) or isinstance(fps, bool) or fps <= 0:
            raise ValueError("fps must be a positive integer")
        self.FPS = fps
        self.PHASE_COUNTS = {"approach": 6 * fps, "turn": 6 * fps, "pass": 8 * fps}
        self.SEQUENCE_COUNT = sum(self.PHASE_COUNTS.values())

    def route_pose(self, sequence):
        """Return phase, footprint XYZ in metres, and CCW yaw in radians at one capture."""
        if not 1 <= sequence <= self.SEQUENCE_COUNT:
            raise ValueError(f"sequence must be in 1..{self.SEQUENCE_COUNT}")
        index = sequence - 1
        time_s = index / self.FPS
        if index < self.PHASE_COUNTS["approach"]:
            return "approach", (-1.16 + .16 * time_s, 0.0, 0.0), 0.0
        elapsed_turn = (index - self.PHASE_COUNTS["approach"]) / self.FPS
        turn_duration = self.PHASE_COUNTS["turn"] / self.FPS
        yaw = math.radians(3.0) * min(elapsed_turn, turn_duration)
        x = -.20 + 2.0 * math.sin(yaw)
        y = 2.0 * (1.0 - math.cos(yaw))
        if elapsed_turn < turn_duration:
            return "turn", (x, y, 0.0), yaw
        travel = .50 * (elapsed_turn - turn_duration)
        return "pass", (x + travel * math.cos(yaw), y + travel * math.sin(yaw), 0.0), yaw

DEFAULT_PLAN = RoutePlan(4)
FPS = DEFAULT_PLAN.FPS
PHASE_COUNTS = DEFAULT_PLAN.PHASE_COUNTS
SEQUENCE_COUNT = DEFAULT_PLAN.SEQUENCE_COUNT
route_pose = DEFAULT_PLAN.route_pose


def select_mounted_camera(stage, model):
    from camera_rig import select_camera_model
    return select_camera_model(stage, ROBOT + "/front_camera_mount", model)


def make_route_scene(stage, model_reference=None, scenario="route", camera_model="generic"):
    from pxr import Gf, UsdGeom

    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    # Map the original scenery's image-right/up/front axes to world -Y/+Z/-X.
    # Raise its road surface by 1.30 m to put the footprint on ground at Z=0.
    scenery = UsdGeom.Xform.Define(stage, "/World/Scenery")
    scenery.AddTranslateOp().Set(Gf.Vec3d(0, 0, 1.30))
    scenery.AddRotateXYZOp().Set(Gf.Vec3f(90, 0, -90))
    fixture = get_fixture(scenario)
    x, y, z = fixture.center
    make_scenery(stage, str(scenery.GetPath()), (0.0 - y, z - 1.30, -x))
    if scenario == "campus":
        sign = UsdGeom.Xform.Get(stage, "/World/Scenery/Sign")
        sign.AddScaleOp().Set(Gf.Vec3f(fixture.plate_half_width / SIGN_HALF_WIDTH_M))
    overview = UsdGeom.Camera.Define(stage, "/World/Overview")
    overview.CreateFocalLengthAttr(.38)
    overview.CreateHorizontalApertureAttr(.36)
    overview.CreateVerticalApertureAttr(.2025)
    overview.CreateClippingRangeAttr(Gf.Vec2f(.05, 60))
    view = Gf.Matrix4d(1).SetLookAt(Gf.Vec3d(-1.4, -5, 3.3), Gf.Vec3d(1.25, .38, .20),
                                     Gf.Vec3d(0, 0, 1))
    overview.AddTransformOp().Set(view.GetInverse())
    robot = UsdGeom.Xform.Define(stage, ROBOT)
    if model_reference is None:
        model_reference = CAMPUS_MODEL if scenario == "campus" else MODEL
    robot.GetPrim().GetReferences().AddReference(str(model_reference))
    translate = robot.AddTranslateOp(opSuffix="route")
    rotate = robot.AddRotateZOp(opSuffix="route")
    robot.SetXformOpOrder([translate, rotate])
    set_pose(translate, rotate, 1)
    if scenario == "campus":
        select_mounted_camera(stage, camera_model)
    elif camera_model != "generic":
        raise ValueError("Physical camera models require the campus Slash")
    camera = UsdGeom.Camera.Get(stage, CAMERA)
    if not camera:
        raise RuntimeError(f"Missing mounted camera {CAMERA} from {model_reference}")
    return camera, translate, rotate


def set_pose(translate, rotate, sequence, time_code=None, plan=DEFAULT_PLAN):
    from pxr import Gf, Usd

    phase, xyz, yaw = plan.route_pose(sequence)
    sample = Usd.TimeCode.Default() if time_code is None else time_code
    translate.Set(Gf.Vec3d(*xyz), sample)
    rotate.Set(math.degrees(yaw), sample)
    return phase, xyz, yaw


def optical_pose(camera, time_code=None):
    from pxr import Gf, Usd, UsdGeom

    transform = UsdGeom.XformCache(Usd.TimeCode.Default() if time_code is None else time_code)
    camera_in_world = transform.GetLocalToWorldTransform(camera.GetPrim())
    # USD camera axes are right, up, back. The ROS optical basis is right, down, forward.
    axes = [list(camera_in_world.TransformDir(Gf.Vec3d(*axis)))
            for axis in ((1, 0, 0), (0, -1, 0), (0, 0, -1))]
    return list(camera_in_world.ExtractTranslation()), axes


def export_scene(output, plan=DEFAULT_PLAN, scenario="route", camera_model="generic"):
    from pxr import Usd

    output = output.resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    # Author a fresh layer so a Kit session's viewport and render state never
    # become dependencies of the portable scene.
    animated = Usd.Stage.CreateNew(str(output))
    model = CAMPUS_MODEL if scenario == "campus" else MODEL
    _, translate, rotate = make_route_scene(animated, os.path.relpath(model, output.parent), scenario, camera_model)
    animated.GetRootLayer().customLayerData = {"cameraSettings": {"boundCamera": "/World/Overview"}}
    animated.SetTimeCodesPerSecond(plan.FPS)
    animated.SetFramesPerSecond(plan.FPS)
    animated.SetStartTimeCode(0)
    animated.SetEndTimeCode(plan.SEQUENCE_COUNT - 1)
    for sequence in range(1, plan.SEQUENCE_COUNT + 1):
        set_pose(translate, rotate, sequence, Usd.TimeCode(sequence - 1), plan)
    animated.GetRootLayer().Save()


def stream_route(app, args):
    import omni.replicator.core as rep
    import omni.usd

    plan = RoutePlan(args.fps)
    stage = omni.usd.get_context().get_stage()
    camera, translate, rotate = make_route_scene(stage, scenario=args.scenario, camera_model=args.camera_model)
    export_scene(args.scene_output, plan, args.scenario, args.camera_model)
    size = raster_size(camera)
    product = rep.create.render_product(str(camera.GetPath()), size)
    annotators = [rep.annotators.get(name) for name in ("rgb", "distance_to_image_plane")]
    for annotator in annotators:
        annotator.attach(product)
    rep.orchestrator.set_capture_on_play(False)
    rep.orchestrator.step(rt_subframes=8, delta_time=0.0, wait_for_render=True)
    common = stream_header(camera, size)
    common.update(optical_frame="front_camera_optical", route_sequence_count=plan.SEQUENCE_COUNT)
    capture_ms, send_ms = [], []
    first_acquisition = None
    with connect(str(args.socket), args.socket_timeout) as peer:
        deadline = time.monotonic()
        for sequence in range(1, plan.SEQUENCE_COUNT + 1):
            if not app.is_running():
                raise RuntimeError(f"Isaac Sim stopped before capture {sequence}")
            phase, xyz, yaw = set_pose(translate, rotate, sequence, plan=plan)
            origin, axes = optical_pose(camera)
            started = time.perf_counter_ns()
            acquired, rgb, depth = capture_pair(rep, annotators, subframes=args.rt_subframes, size=size)
            capture_ms.append((time.perf_counter_ns() - started) / 1e6)
            if first_acquisition is None:
                first_acquisition = acquired
            header = dict(common, sequence=sequence, acquisition_ns=acquired,
                          route_time_s=(sequence - 1) / plan.FPS, phase=phase,
                          base_xyz_m=xyz, base_yaw_rad=yaw,
                          usd_optical_origin_world_m=origin, usd_optical_axes_world=axes)
            started = time.perf_counter_ns()
            send_capture(peer, header, rgb, depth)
            send_ms.append((time.perf_counter_ns() - started) / 1e6)
            if sequence == 1 or phase != plan.route_pose(sequence - 1)[0]:
                print(f"Capture {sequence}/{plan.SEQUENCE_COUNT}: {phase}, footprint {xyz}", flush=True)
            if sequence < plan.SEQUENCE_COUNT:
                # Keep the periodic deadline during normal operation. After an overrun,
                # start the next sample immediately without accumulating a catch-up burst.
                now = time.monotonic()
                deadline = max(deadline + 1 / plan.FPS, now)
                time.sleep(deadline - now)
    timing = {"frames": len(capture_ms), "requested_fps": plan.FPS, "rt_subframes": args.rt_subframes,
              "achieved_fps": (len(capture_ms) - 1) * 1e9 / (acquired - first_acquisition)}
    for name, samples in (("capture_pair", capture_ms), ("send_capture", send_ms)):
        timing[name] = {"median_ms": statistics.median(samples),
                        "p95_ms": sorted(samples)[math.ceil(.95 * len(samples)) - 1],
                        "total_s": sum(samples) / 1000}
    print("Renderer timing " + json.dumps(timing, separators=(",", ":")), flush=True)
    print(f"Streamed {plan.SEQUENCE_COUNT} moving-camera captures", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera-model", choices=CAMERA_MODELS, default="generic")
    parser.add_argument("--socket", type=Path, required=True)
    parser.add_argument("--scenario", choices=("route", "campus"), default="route")
    parser.add_argument("--scene-output", type=Path, required=True, help="animated USD route scene")
    parser.add_argument("--socket-timeout", type=float, default=30.0)
    parser.add_argument("--fps", type=int, default=FPS, help="wall-clock target and route sample rate in Hz")
    parser.add_argument("--rt-subframes", type=int, default=4, help="RTX subframes rendered per capture")
    args = parser.parse_args()
    if args.fps <= 0 or args.rt_subframes <= 0:
        parser.error("fps and rt-subframes must be positive integers")
    if not 0 < args.socket_timeout <= 3600:
        parser.error("socket timeout must be in (0, 3600] seconds")
    run_headless(stream_route, args)


if __name__ == "__main__":
    main()
