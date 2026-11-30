#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Swap four camera rigs on one Slash in Isaac Sim and measure their rendered projections."""
import argparse
import json
from pathlib import Path

from render_route import CAMPUS_MODEL, ROBOT, select_mounted_camera
from render_sign import raster_size, run_headless
from route_fixture import CAMERA_MODELS

# Positions in metres in the surveyed mount's forward/left/up axes. The panels
# occupy disjoint depth bands and remain clear of the vehicle in all four rigs.
PANELS = ((0.62, 0.13, -0.05), (0.81, -0.15, 0.09), (1.06, 0.05, 0.16))
HALF_WIDTH, HALF_HEIGHT = 0.022, 0.019
MOUNT = ROBOT + "/front_camera_mount"
DETAIL_SIZE = (640, 384)
TITLES = {
    "d455": "RealSense D455",
    "oak-d-pro-ff": "OAK-D Pro FF · IMX378",
    "oak-d-pro-ff-97": "OAK-D Pro FF-97 · OV9782",
    "zed-2i": "ZED 2i · wide, polarized",
}


def fixture(stage):
    from pxr import Gf, UsdGeom, UsdLux

    UsdGeom.SetStageUpAxis(stage, "Z")
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    UsdGeom.Xform.Define(stage, ROBOT).GetPrim().GetReferences().AddReference(str(CAMPUS_MODEL))
    board = UsdGeom.Xform.Define(stage, "/World/Survey")
    board.AddTranslateOp().Set(Gf.Vec3d(-0.080, 0, 0.340))
    board.AddRotateYOp().Set(20.0)
    for index, (x, y, z) in enumerate(PANELS):
        panel = UsdGeom.Cube.Define(stage, f"/World/Survey/Panel{index}")
        panel.CreateSizeAttr(1)
        panel.AddTranslateOp().Set(Gf.Vec3d(x + 0.0005, y, z))
        panel.AddScaleOp().Set(Gf.Vec3f(0.001, 2 * HALF_WIDTH, 2 * HALF_HEIGHT))
        panel.CreateDisplayColorAttr([Gf.Vec3f(0.65, 0.12, 0.035)])
    UsdLux.DomeLight.Define(stage, "/World/Fill").CreateIntensityAttr(510)
    key = UsdLux.DistantLight.Define(stage, "/World/Key")
    key.CreateIntensityAttr(2100)
    key.CreateAngleAttr(18)
    key.AddRotateXYZOp().Set(Gf.Vec3f(40, -32, 18))
    camera = UsdGeom.Camera.Define(stage, "/World/MountDetail")
    camera.CreateFocalLengthAttr(0.48)
    camera.CreateHorizontalApertureAttr(0.36)
    camera.CreateVerticalApertureAttr(0.216)
    camera.CreateClippingRangeAttr(Gf.Vec2f(0.01, 10))
    view = Gf.Matrix4d().SetLookAt(Gf.Vec3d(0.21, -0.18, 0.405),
                                   Gf.Vec3d(-0.08, 0, 0.32), Gf.Vec3d.ZAxis())
    camera.AddTransformOp().Set(view.GetInverse())


def mask_center(mask):
    import numpy as np

    yy, xx = np.nonzero(mask)
    if len(xx) < 40:
        raise ValueError(f"Expected a calibration panel, found only {len(xx)} pixels")
    # Report the midpoint of the two exterior pixel boundaries.
    return (np.array([xx.min() + xx.max(), yy.min() + yy.max()]) + 1) / 2


def check_panel(eye, color, depth, center):
    import numpy as np

    transform = np.linalg.inv(np.asarray(eye.mount_from_optical))
    x, y, z = center
    corners = [[x, y + dy, z + dz, 1.0] for dy in (-HALF_WIDTH, HALF_WIDTH)
               for dz in (-HALF_HEIGHT, HALF_HEIGHT)]
    face = np.array(corners) @ transform.T
    uv = face[:, :2] / face[:, 2:3] * [eye.fx, eye.fy] + [eye.cx, eye.cy]
    expected = (uv.min(axis=0) + uv.max(axis=0)) / 2
    mid_z = float(face[:, 2].mean())
    band = np.isfinite(depth) & (np.abs(depth - mid_z) < 0.009)
    depth_center = mask_center(band)

    # Measure the orange silhouette independently from RGB in a window with
    # generous margins around the predicted panel. Its edges can be antialiased.
    x0, y0 = np.maximum(np.floor(uv.min(axis=0)).astype(int) - 10, 0)
    x1, y1 = np.ceil(uv.max(axis=0)).astype(int) + 10
    red, green, blue = color[y0:y1, x0:x1, :3].astype(float).transpose(2, 0, 1)
    orange = (red > 1.4 * green) & (green > 1.45 * blue) & (red > 120)
    rgb_center = mask_center(orange) + [x0, y0]
    return {
        "predicted_uv": expected.tolist(),
        "depth_uv": depth_center.tolist(),
        "rgb_uv": rgb_center.tolist(),
        "depth_centroid_error_px": float(np.linalg.norm(depth_center - expected)),
        "rgb_centroid_error_px": float(np.linalg.norm(rgb_center - expected)),
        "median_optical_z_error_m": abs(float(np.median(depth[band])) - mid_z),
    }


def check_variant(stage, rep, name, output):
    import numpy as np
    from PIL import Image
    from pxr import Usd, UsdGeom

    profile = select_mounted_camera(stage, name)
    housing = stage.GetPrimAtPath(MOUNT + "/Housing")
    if not any(p.IsA(UsdGeom.Mesh) for p in Usd.PrimRange(housing)):
        raise ValueError(f"{name} housing contains no mesh")

    views = (("rgb", "front_camera_optical", profile.rgb),
             ("left", "front_camera_left_optical", profile.left),
             ("right", "front_camera_right_optical", profile.right))
    products = []
    results = {}
    detail = rep.create.render_product("/World/MountDetail", DETAIL_SIZE)
    detail_rgb = rep.annotators.get("rgb")
    detail_rgb.attach(detail)
    try:
        for role, frame, eye in views:
            path = f"{MOUNT}/{frame}/Camera"
            size = (eye.width, eye.height)
            if raster_size(UsdGeom.Camera.Get(stage, path)) != size:
                raise ValueError(f"Unexpected calibrated raster for {name}/{role}")
            product = rep.create.render_product(path, size)
            rgb = rep.annotators.get("rgb")
            depth = rep.annotators.get("distance_to_image_plane")
            for annotator in (rgb, depth):
                annotator.attach(product)
            products.append((role, eye, product, rgb, depth))
        for _ in range(3):
            rep.orchestrator.step(rt_subframes=4, delta_time=0, wait_for_render=True)
        for role, eye, _, rgb, depth in products:
            color = np.asarray(rgb.get_data())
            z = np.asarray(depth.get_data()).squeeze()
            if z.shape != (eye.height, eye.width) or color.shape[:2] != z.shape or color.dtype != np.uint8:
                raise ValueError(f"Invalid RGB/depth raster for {name}/{role}")
            results[role] = [check_panel(eye, color, z, panel) for panel in PANELS]
            Image.fromarray(color[:, :, :3]).save(output / f"{name}-{role}.png")
        photo = Image.fromarray(np.asarray(detail_rgb.get_data())[:, :, :3]).copy()
        photo.save(output / f"{name}-housing.png")
    finally:
        for _, _, product, rgb, depth in products:
            for annotator in (rgb, depth):
                annotator.detach(product)
            product.destroy()
        detail_rgb.detach(detail)
        detail.destroy()
    return results, photo


def run(app, args):
    import omni.replicator.core as rep
    import omni.usd
    from PIL import Image, ImageDraw, ImageFont

    args.output.mkdir(parents=True, exist_ok=True)
    stage = omni.usd.get_context().get_stage()
    fixture(stage)
    rep.orchestrator.set_capture_on_play(False)
    width, height = DETAIL_SIZE
    row_height = height + 40
    sheet = Image.new("RGB", (2 * width, 2 * row_height), "#20242a")
    draw = ImageDraw.Draw(sheet)
    font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 22)
    report = {}
    for i, name in enumerate(CAMERA_MODELS[1:]):
        report[name], photo = check_variant(stage, rep, name, args.output)
        x, y = width * (i % 2), row_height * (i // 2)
        sheet.paste(photo, (x, y))
        draw.text((x + 12, y + height + 6), TITLES[name], fill="white", font=font)
    sheet.save(args.output / "camera-models.jpg", quality=91)
    (args.output / "projection.json").write_text(json.dumps(report, indent=2) + "\n")
    panels = [p for checks in report.values() for view in checks.values() for p in view]
    rgb_px = max(p["rgb_centroid_error_px"] for p in panels)
    depth_px = max(p["depth_centroid_error_px"] for p in panels)
    z_mm = 1000 * max(p["median_optical_z_error_m"] for p in panels)
    print(f"12 calibrated views, 36 target projections. Maximum error: "
          f"{rgb_px:.3f} px RGB, {depth_px:.3f} px depth, {z_mm:.3f} mm optical Z.", flush=True)
    if max(rgb_px, depth_px) > 2 or z_mm > 4:
        raise ValueError("Rendered calibration exceeds 2 px / 4 mm optical-Z tolerance")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    run_headless(run, parser.parse_args())
