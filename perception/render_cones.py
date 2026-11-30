#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Replay the campus camera along the blue-cone course and stream aligned RGB and optical Z."""
import argparse
import json
import math
import os
from pathlib import Path
import statistics
import time

from route_fixture import CAMERA_MODELS
from cone_track import CONES, DURATION_S, route_pose
from render_route import CAMERA, CAMPUS_MODEL, ROBOT, optical_pose, select_mounted_camera
from render_sign import capture_pair, connect, raster_size, run_headless, send_capture, stream_header

CONE_MODEL = CAMPUS_MODEL.with_name("blue_cone.usda")


def set_pose(translation, rotation, sequence, fps, time_code=None):
    from pxr import Gf, Usd

    xyz, yaw = route_pose(sequence, fps)
    sample = Usd.TimeCode.Default() if time_code is None else time_code
    translation.Set(Gf.Vec3d(*xyz), sample)
    rotation.Set(math.degrees(yaw), sample)
    return xyz, yaw


def make_scene(stage, model_path, cone_path, fps, camera_model="generic"):
    from pxr import Gf, UsdGeom, UsdLux, UsdShade, Sdf

    UsdGeom.SetStageUpAxis(stage, "Z")
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    UsdGeom.Scope.Define(stage, "/World/Cones")
    for cone in CONES:
        prim = UsdGeom.Xform.Define(stage, "/World/Cones/" + cone.id)
        prim.GetPrim().GetReferences().AddReference(str(cone_path))
        prim.GetPrim().SetInstanceable(True)
        prim.AddTranslateOp().Set(Gf.Vec3d(cone.x, cone.y, 0))
    floor = UsdGeom.Cube.Define(stage, "/World/Floor")
    floor.CreateSizeAttr(1)
    floor.AddTranslateOp().Set(Gf.Vec3d(2, 2, -.05))
    floor.AddScaleOp().Set(Gf.Vec3f(40, 40, .10))
    floor_color = Gf.Vec3f(.19, .175, .16)
    floor.CreateDisplayColorAttr([floor_color])
    floor_mat = UsdShade.Material.Define(stage, "/World/Looks/Floor")
    shader = UsdShade.Shader.Define(stage, "/World/Looks/Floor/Surface")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(floor_color)
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(.93)
    floor_mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI.Apply(floor.GetPrim()).Bind(floor_mat)
    dome = UsdLux.DomeLight.Define(stage, "/World/Fill")
    dome.CreateIntensityAttr(430)
    dome.CreateColorAttr(Gf.Vec3f(.91, .95, 1.0))
    sun = UsdLux.DistantLight.Define(stage, "/World/Key")
    sun.CreateIntensityAttr(1500)
    sun.CreateColorAttr(Gf.Vec3f(1.0, .95, .88))
    sun.CreateAngleAttr(10)
    sun.AddRotateXYZOp().Set(Gf.Vec3f(-23, 24, -23))

    overview = UsdGeom.Camera.Define(stage, "/World/Overview")
    overview.CreateFocalLengthAttr(.38)
    overview.CreateHorizontalApertureAttr(.36)
    overview.CreateVerticalApertureAttr(.2025)
    overview.CreateClippingRangeAttr(Gf.Vec2f(.05, 100))
    view = Gf.Matrix4d().SetLookAt(Gf.Vec3d(8.05, -5.0, 7.8), Gf.Vec3d(3.15, 1.9, .03), Gf.Vec3d(0, 0, 1))
    overview.AddTransformOp().Set(view.GetInverse())

    robot = UsdGeom.Xform.Define(stage, ROBOT)
    robot.GetPrim().GetReferences().AddReference(str(model_path))
    translate = robot.AddTranslateOp(opSuffix="track")
    rotate = robot.AddRotateZOp(opSuffix="track")
    robot.SetXformOpOrder([translate, rotate])
    set_pose(translate, rotate, 1, fps)
    select_mounted_camera(stage, camera_model)
    camera = UsdGeom.Camera.Get(stage, CAMERA)
    if not camera:
        raise RuntimeError(f"Missing campus camera at {CAMERA}")
    return camera, translate, rotate


def export_scene(path, fps, camera_model="generic"):
    from pxr import Usd

    path = path.resolve()
    path.parent.mkdir(parents=True, exist_ok=True)
    stage = Usd.Stage.CreateNew(str(path))
    _, translation, rotation = make_scene(stage, os.path.relpath(CAMPUS_MODEL, path.parent),
                                          os.path.relpath(CONE_MODEL, path.parent), fps, camera_model)
    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode(DURATION_S * fps - 1)
    stage.SetTimeCodesPerSecond(fps)
    stage.SetFramesPerSecond(fps)
    for sequence in range(1, DURATION_S * fps + 1):
        set_pose(translation, rotation, sequence, fps, Usd.TimeCode(sequence - 1))
    stage.GetRootLayer().customLayerData = {"cameraSettings": {"boundCamera": "/World/Overview"}}
    stage.GetRootLayer().Save()


def preview(rep, stage, args, annotators, translation, rotation):
    import numpy as np
    from PIL import Image
    from pxr import Gf, UsdGeom

    size = raster_size(UsdGeom.Camera.Get(stage, CAMERA))
    args.preview_dir.mkdir(parents=True, exist_ok=True)
    for frame in (1, DURATION_S * args.fps // 2):
        set_pose(translation, rotation, frame, args.fps)
        _, rgb, depth = capture_pair(rep, annotators, subframes=8, size=size)
        Image.fromarray(rgb).save(args.preview_dir / f"camera-{frame:04}.png")
        np.save(args.preview_dir / f"depth-{frame:04}.npy", depth)
    set_pose(translation, rotation, 1, args.fps)
    product = rep.create.render_product("/World/Overview", (1280, 720))
    color = rep.annotators.get("rgb")
    color.attach(product)
    rep.orchestrator.step(rt_subframes=10, delta_time=0, wait_for_render=True)
    Image.fromarray(np.asarray(color.get_data())[:, :, :3]).save(args.preview_dir / "overview.png")
    cone = CONES[1]
    detail = UsdGeom.Camera.Define(stage, "/World/ConeDetail")
    detail.CreateFocalLengthAttr(.36)
    detail.CreateHorizontalApertureAttr(.24)
    detail.CreateVerticalApertureAttr(.24)
    detail.CreateClippingRangeAttr(Gf.Vec2f(.005, 30))
    target = Gf.Vec3d(cone.x, cone.y, .038)
    eye = target + Gf.Vec3d(.04, -.166, .073)
    detail.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d(0, 0, 1)).GetInverse())
    product = rep.create.render_product(str(detail.GetPath()), (640, 640))
    color = rep.annotators.get("rgb")
    color.attach(product)
    rep.orchestrator.step(rt_subframes=10, delta_time=0, wait_for_render=True)
    Image.fromarray(np.asarray(color.get_data())[:, :, :3]).save(args.preview_dir / "cone.png")


def stream(app, args):
    import omni.replicator.core as rep
    import omni.usd

    stage = omni.usd.get_context().get_stage()
    camera, translate, rotate = make_scene(stage, CAMPUS_MODEL, CONE_MODEL, args.fps, args.camera_model)
    export_scene(args.scene_output, args.fps, args.camera_model)
    size = raster_size(camera)
    product = rep.create.render_product(str(camera.GetPath()), size)
    annotators = [rep.annotators.get(name) for name in ("rgb", "distance_to_image_plane")]
    for annotator in annotators:
        annotator.attach(product)
    rep.orchestrator.set_capture_on_play(False)
    rep.orchestrator.step(rt_subframes=8, delta_time=0.0, wait_for_render=True)
    if args.preview_dir:
        preview(rep, stage, args, annotators, translate, rotate)
        return

    count = DURATION_S * args.fps
    common = dict(stream_header(camera, size), optical_frame="front_camera_optical",
                  route_sequence_count=count, phase="cone_track")
    with connect(str(args.socket), args.socket_timeout) as peer:
        deadline = time.monotonic()
        acquisition_times, render_ms = [], []
        for sequence in range(1, count + 1):
            if not app.is_running():
                raise RuntimeError(f"Isaac stopped before cone capture {sequence}")
            xyz, yaw = set_pose(translate, rotate, sequence, args.fps)
            origin, axes = optical_pose(camera)
            acquired, rgb, depth = capture_pair(rep, annotators, subframes=args.rt_subframes, size=size)
            acquisition_times.append(acquired)
            render_ms.append((time.monotonic_ns() - acquired) / 1e6)
            header = dict(common, sequence=sequence, acquisition_ns=acquired,
                          route_time_s=(sequence - 1) / args.fps,
                          base_xyz_m=xyz, base_yaw_rad=yaw,
                          usd_optical_origin_world_m=origin, usd_optical_axes_world=axes)
            send_capture(peer, header, rgb, depth)
            if sequence < count:
                deadline = max(deadline + 1 / args.fps, time.monotonic())
                time.sleep(max(0, deadline - time.monotonic()))
    timing = dict(frames=count, requested_fps=args.fps, rt_subframes=args.rt_subframes,
                  achieved_fps=(count - 1) * 1e9 / (acquisition_times[-1] - acquisition_times[0]),
                  capture_median_ms=statistics.median(render_ms),
                  capture_p95_ms=sorted(render_ms)[math.ceil(.95 * count) - 1])
    print("Renderer timing " + json.dumps(timing), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--socket", type=Path, help="listening adapter Unix socket")
    mode.add_argument("--preview-dir", type=Path, help="write unannotated camera/overview renders and optical Z")
    mode.add_argument("--export-only", action="store_true", help="write portable animated USD using OpenUSD only")
    parser.add_argument("--camera-model", choices=CAMERA_MODELS, default="generic")
    parser.add_argument("--scene-output", type=Path, required=True)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--rt-subframes", type=int, default=1)
    parser.add_argument("--socket-timeout", type=float, default=30)
    args = parser.parse_args()
    if not 1 <= args.fps <= 120 or args.rt_subframes < 1 or not 0 < args.socket_timeout <= 3600:
        parser.error("require fps in 1..120, positive rt-subframes and socket timeout in (0, 3600] seconds")
    if args.export_only:
        export_scene(args.scene_output, args.fps, args.camera_model)
    else:
        run_headless(stream, args)
