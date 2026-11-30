# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Build the photo-based campus Slash USD in metres, with +X pointing forward."""
from pathlib import Path

from pxr import Ar, Usd, UsdGeom

from campus_chassis import build_chassis
from camera_rig import build_sensor_assets
from campus_instruments import build_instruments
from model_geometry import ModelGeometry


def build(output):
    output = Path(output).resolve()
    stage = Usd.Stage.CreateInMemory("vehicle.usda", Ar.DefaultResolverContext([str(output.parent)]))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    root = UsdGeom.Xform.Define(stage, "/Robot").GetPrim()
    stage.SetDefaultPrim(root)
    root.SetDocumentation(
        "Campus Slash. Ground datum midway between the axles, +X forward, +Y left, +Z up. "
        "Sensor mount offsets from the axles and ground are approximate owner measurements. "
        "Owner-confirmed 320 mm wheelbase. The default camera is nominal. Select cameraModel on front_camera_mount to load a measured sensor rig."
    )
    geometry = ModelGeometry(stage)
    build_chassis(geometry)
    build_instruments(geometry, output.parent)
    if not stage.GetRootLayer().Export(str(output)):
        raise RuntimeError(f"Could not export {output}")


if __name__ == "__main__":
    build_sensor_assets()
    build(Path(__file__).with_name("slash_campus.usda"))
