#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Render a procedural stop sign with Isaac Sim 6.2 and stream matched RGB/optical Z.

Run with Isaac's python.sh. The renderer and socket receiver share a Linux boot.
Geometry, lights and materials are authored in memory. No asset server is required.
"""

import argparse
import json
import math
import socket
import struct
import time
import traceback
import uuid
from pathlib import Path


WIDTH, HEIGHT = 640, 480
DISTANCES_M = (2.0, 2.5)
SIGN_HALF_WIDTH_M = 0.39


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--socket", required=True, help="listening adapter's Unix socket path")
    parser.add_argument("--frames", type=int, default=0, help="frame limit (0 streams until peer closes)")
    parser.add_argument("--fps", type=float, default=4.0, help="maximum wall-clock capture rate")
    parser.add_argument("--hold-frames", type=int, default=4, help="captures at each target distance")
    parser.add_argument("--socket-timeout", type=float, default=30.0,
                        help="seconds to wait for the adapter or to send a frame")
    args = parser.parse_args()
    if (args.frames < 0 or args.hold_frames < 1 or
            not (0 < args.fps <= 60) or not (0 < args.socket_timeout <= 3600)):
        parser.error("require frames >= 0, hold-frames >= 1, 0 < fps <= 60 and 0 < socket-timeout <= 3600")
    return args


def make_scene(stage):
    from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdShade

    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    UsdGeom.Scope.Define(stage, "/World/Materials")

    def material(name, color):
        mat = UsdShade.Material.Define(stage, "/World/Materials/" + name)
        shader = UsdShade.Shader.Define(stage, mat.GetPath().AppendChild("Surface"))
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.85)
        shader.CreateOutput("surface", Sdf.ValueTypeNames.Token)
        mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        return mat

    red = material("Red", (0.50, 0.006, 0.012))
    white = material("White", (0.85, 0.85, 0.81))
    metal = material("Steel", (0.24, 0.26, 0.27))

    def cube(path, center, dimensions, mat):
        prim = UsdGeom.Cube.Define(stage, path)
        prim.CreateSizeAttr(1.0)
        prim.AddTranslateOp().Set(Gf.Vec3d(*center))
        prim.AddScaleOp().Set(Gf.Vec3f(*dimensions))
        UsdShade.MaterialBindingAPI.Apply(prim.GetPrim()).Bind(mat)

    def polygons(path, faces, mat):
        mesh = UsdGeom.Mesh.Define(stage, path)
        points = [Gf.Vec3f(*p) for face in faces for p in face]
        mesh.CreatePointsAttr(points)
        mesh.CreateFaceVertexCountsAttr([len(face) for face in faces])
        mesh.CreateFaceVertexIndicesAttr(list(range(len(points))))
        mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        mesh.CreateDoubleSidedAttr(True)
        UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)

    def octagon(half_width, z):
        radius = half_width / math.cos(math.pi / 8)
        return [(radius * math.cos(angle), radius * math.sin(angle), z)
                for angle in (math.pi / 8 + i * math.pi / 4 for i in range(8))]

    # Unrotated USD pinhole looks down -Z, with +Y up. A local Z of zero on
    # the red face gives a known optical Z after translating the whole sign.
    sign = UsdGeom.Xform.Define(stage, "/World/Sign")
    translate = sign.AddTranslateOp()
    translate.Set(Gf.Vec3d(0, 0, -DISTANCES_M[0]))
    cube("/World/Sign/Post", (0, -0.67, -0.045), (0.052, 1.45, 0.048), metal)
    back = octagon(SIGN_HALF_WIDTH_M, -0.012)
    front = octagon(SIGN_HALF_WIDTH_M, -0.002)
    sides = [[back[i], back[(i + 1) % 8], front[(i + 1) % 8], front[i]] for i in range(8)]
    polygons("/World/Sign/Plate", [back[::-1], front, *sides], metal)
    polygons("/World/Sign/WhiteRim", [octagon(0.386, -0.001)], white)
    polygons("/World/Sign/Face", [octagon(0.369, 0.0)], red)

    # Letter strokes occupy a unit square per glyph. Paint sits 0.4 mm ahead
    # of the red face to avoid coincident surfaces during rendering.
    letters = [
        [[(.90, .82), (.78, .94), (.23, .94), (.08, .78), (.08, .64), (.22, .52),
          (.75, .46), (.91, .33), (.91, .18), (.76, .06), (.23, .06), (.07, .18)]],
        [[(.03, .94), (.96, .94)], [(.50, .94), (.50, .02)]],
        [[(.26, .94), (.73, .94), (.90, .78), (.90, .22), (.73, .06), (.26, .06),
          (.09, .22), (.09, .78), (.26, .94)]],
        [[(.10, .015), (.10, .94), (.70, .94), (.90, .81), (.90, .65), (.72, .50), (.10, .50)]],
    ]
    faces = []
    letter_width, letter_height, spacing, stroke = 0.108, 0.170, 0.027, 0.017
    word_width = 4 * letter_width + 3 * spacing
    for i, paths in enumerate(letters):
        x0 = -word_width / 2 + i * (letter_width + spacing)
        for path in paths:
            coords = [(x0 + u * letter_width, (v - .5) * letter_height) for u, v in path]
            for (x1, y1), (x2, y2) in zip(coords, coords[1:]):
                length = math.hypot(x2 - x1, y2 - y1)
                tx = (x2 - x1) * stroke / (2 * length)
                ty = (y2 - y1) * stroke / (2 * length)
                # Square caps extend through each corner of the adjoining stroke.
                faces.append([
                    (x1 - tx + ty, y1 - ty - tx, .0004),
                    (x2 + tx + ty, y2 + ty - tx, .0004),
                    (x2 + tx - ty, y2 + ty + tx, .0004),
                    (x1 - tx - ty, y1 - ty + tx, .0004),
                ])
    polygons("/World/Sign/STOP", faces, white)

    cube("/World/Road", (0, -1.36, -7), (30, 0.12, 34), material("Asphalt", (.12, .13, .14)))
    cube("/World/Sky", (0, 7, -15), (55, 23, 0.2), material("Sky", (.29, .52, .76)))
    cube("/World/Hedge", (0, -0.94, -10), (28, 0.95, 1), material("Leaves", (.11, .21, .08)))
    UsdLux.DomeLight.Define(stage, "/World/Daylight").CreateIntensityAttr(850)
    light = UsdLux.DistantLight.Define(stage, "/World/Sun")
    light.CreateIntensityAttr(1100)
    light.CreateAngleAttr(4.0)
    light.AddRotateXYZOp().Set(Gf.Vec3f(-22, -27, 0))

    camera = UsdGeom.Camera.Define(stage, "/World/Camera")
    camera.CreateProjectionAttr(UsdGeom.Tokens.perspective)
    camera.CreateFocalLengthAttr(29.0)
    camera.CreateHorizontalApertureAttr(32.0)
    camera.CreateVerticalApertureAttr(32.0 * HEIGHT / WIDTH)
    camera.CreateClippingRangeAttr(Gf.Vec2f(0.05, 40))
    return camera, translate


def connect(path, timeout):
    deadline = time.monotonic() + timeout
    while True:
        peer = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            peer.settimeout(max(0.001, deadline - time.monotonic()))
            peer.connect(path)
            peer.settimeout(timeout)
            return peer
        except (FileNotFoundError, ConnectionRefusedError) as error:
            peer.close()
            if time.monotonic() >= deadline:
                raise TimeoutError(f"adapter did not listen on {path} within {timeout}s") from error
            time.sleep(0.10)


def capture(rep, annotators, expected_z, subframes):
    import numpy as np

    # All annotators read the same completed render product. No Kit update
    # or timeline advance is allowed between these two buffer reads.
    acquisition_ns = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
    rep.orchestrator.step(rt_subframes=subframes, delta_time=0.0, wait_for_render=True)
    rgba = np.asarray(annotators[0].get_data())
    depth = np.asarray(annotators[1].get_data()).squeeze()
    if rgba.dtype != np.uint8 or rgba.shape not in ((HEIGHT, WIDTH, 3), (HEIGHT, WIDTH, 4)):
        raise RuntimeError(f"unexpected color array: {rgba.shape}, {rgba.dtype}")
    if depth.dtype != np.float32 or depth.shape != (HEIGHT, WIDTH):
        raise RuntimeError(f"unexpected depth array: {depth.shape}, {depth.dtype}")
    v, u = HEIGHT // 2, WIDTH // 2
    center = depth[v - 12:v + 12, u - 12:u + 12]
    if np.mean(np.abs(center - expected_z) <= .005) < .98:
        raise RuntimeError(f"wrong visible sign depth: expected {expected_z}, observed {np.median(center)} m")
    return acquisition_ns, np.ascontiguousarray(rgba[:, :, :3]), np.ascontiguousarray(depth, dtype="<f4")


def stream(app, args):
    import omni.replicator.core as rep
    import omni.usd
    from pxr import Gf

    camera, translate = make_scene(omni.usd.get_context().get_stage())
    product = rep.create.render_product(str(camera.GetPath()), (WIDTH, HEIGHT))
    annotators = [rep.annotators.get(name) for name in ("rgb", "distance_to_image_plane")]
    for annotator in annotators:
        annotator.attach(product)
    rep.orchestrator.set_capture_on_play(False)
    # Use authored aperture, focal length and raster aspect; the fixture has no
    # aperture offsets, lens distortion, crop or post-render resizing.
    focal = camera.GetFocalLengthAttr().Get()
    header = {
        "width": WIDTH, "height": HEIGHT,
        "fx": WIDTH * focal / camera.GetHorizontalApertureAttr().Get(),
        "fy": HEIGHT * focal / camera.GetVerticalApertureAttr().Get(),
        "cx": WIDTH / 2, "cy": HEIGHT / 2,
        "boot_id": Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
        "generation": str(uuid.uuid4()),
    }
    # Warm shader/annotator initialization before measuring capture age.
    print("Warming Isaac renderer", flush=True)
    rep.orchestrator.step(rt_subframes=8, delta_time=0.0, wait_for_render=True)
    print(f"Connecting to {args.socket}", flush=True)
    with connect(args.socket, args.socket_timeout) as peer:
        sequence = 0
        while app.is_running() and (not args.frames or sequence < args.frames):
            start = time.monotonic()
            z = DISTANCES_M[(sequence // args.hold_frames) % len(DISTANCES_M)]
            changed = sequence % args.hold_frames == 0
            if changed:
                translate.Set(Gf.Vec3d(0, 0, -z))
            acquired, rgb, depth = capture(rep, annotators, z, 4 if changed else 1)
            sequence += 1
            header.update(sequence=sequence, acquisition_ns=acquired, expected_z_m=z)
            metadata = json.dumps(header, separators=(",", ":")).encode()
            packet = b"".join((struct.pack("!I", len(metadata)), metadata,
                               memoryview(rgb).cast("B"), memoryview(depth).cast("B")))
            try:
                peer.sendall(packet)
            except (BrokenPipeError, ConnectionResetError):
                print("Adapter closed the stream", flush=True)
                break
            if changed:
                print(f"Sent sequence {sequence}, sign front {z:.2f} m", flush=True)
            time.sleep(max(0.0, 1 / args.fps - (time.monotonic() - start)))


def main():
    args = parse_args()
    from isaacsim import SimulationApp

    # Kit extensions must be imported only after the application starts.
    app = SimulationApp({
        "headless": True, "renderer": "RealTimePathTracing", "multi_gpu": False,
        "disable_viewport_updates": True,
    })
    try:
        stream(app, args)
    except BaseException as error:
        # Kit's fast shutdown terminates Python before an uncaught traceback or
        # its nonzero status can reach the launcher. Preserve both explicitly.
        traceback.print_exc()
        exit_code = 130 if isinstance(error, KeyboardInterrupt) else 1
        if isinstance(error, SystemExit):
            if error.code is None:
                exit_code = 0
            elif isinstance(error.code, int):
                exit_code = error.code
        app.close(exit_code=exit_code)
        raise
    else:
        app.close()


if __name__ == "__main__":
    main()
