# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Author standalone camera assets and select cameraModel variants on the vehicle."""
import os
from tempfile import NamedTemporaryFile

from pxr import Gf, Sdf, Usd, UsdGeom

from camera_profiles import CAMERA_MODELS, ROOT, load_profile


def attr(prim, name, kind, value):
    prim.CreateAttribute(name, kind, custom=True).Set(value)


def optical_frame(stage, path, placement):
    node = UsdGeom.Xform.Define(stage, path)
    # Gf matrices postmultiply row vectors. The calibration uses column vectors.
    matrix = Gf.Matrix4d(*(value for column in zip(*placement) for value in column))
    node.AddTransformOp().Set(matrix)
    return node


def camera_at(stage, path, eye, rtx):
    frame = optical_frame(stage, path, eye.mount_from_optical)
    camera = UsdGeom.Camera.Define(stage, frame.GetPath().AppendChild("Camera"))
    camera.AddRotateXOp().Set(180)  # USD -Z/+Y to optical +Z/-Y.
    configure(camera, eye, rtx)
    return camera


def configure(camera, eye, rtx):
    camera.CreateProjectionAttr(UsdGeom.Tokens.perspective)
    focal = .29  # USD focal length and filmback use tenths of a stage unit.
    camera.CreateFocalLengthAttr(focal)
    camera.CreateHorizontalApertureAttr(focal * eye.width / eye.fx)
    camera.CreateVerticalApertureAttr(focal * eye.height / eye.fy)
    camera.CreateHorizontalApertureOffsetAttr(focal * (.5 * eye.width - eye.cx) / eye.fx)
    camera.CreateVerticalApertureOffsetAttr(focal * (eye.cy - .5 * eye.height) / eye.fy)
    camera.CreateClippingRangeAttr(Gf.Vec2f(.025, 60))

    prim = camera.GetPrim()
    for key in ("width", "height"):
        attr(prim, "cameraModel:" + key, Sdf.ValueTypeNames.Int, getattr(eye, key))
    for key in ("fx", "fy", "cx", "cy"):
        attr(prim, "cameraModel:" + key, Sdf.ValueTypeNames.Double, getattr(eye, key))
    if rtx:
        # Token form works with plain usd-core, before Kit registers its schema.
        prim.AddAppliedSchema("OmniLensDistortionOpenCvPinholeAPI")
        attr(prim, "omni:lensdistortion:model", Sdf.ValueTypeNames.Token, "opencvPinhole")
        prefix = "omni:lensdistortion:opencvPinhole:"
        attr(prim, prefix + "imageSize", Sdf.ValueTypeNames.Int2, Gf.Vec2i(eye.width, eye.height))
        for key in ("fx", "fy", "cx", "cy"):
            attr(prim, prefix + key, Sdf.ValueTypeNames.Float, getattr(eye, key))


def sensor_nodes(stage, root, profile):
    frames = ((profile.rgb, "front_camera_optical"),
              (profile.left, "front_camera_left_optical"),
              (profile.right, "front_camera_right_optical"))
    for eye, frame in frames:
        camera_at(stage, root.GetPath().AppendChild(frame), eye, rtx=profile.name != "generic")
    optical_frame(stage, root.GetPath().AppendChild("front_camera_imu"), profile.mount_from_imu)
    attr(root, "cameraModel:id", Sdf.ValueTypeNames.String, profile.name)
    attr(root, "cameraModel:baselineMeters", Sdf.ValueTypeNames.Double, profile.baseline_m)


def build_sensor_asset(name, output):
    profile = load_profile(name)
    # A file-backed layer anchors the relative housing reference during authoring.
    with NamedTemporaryFile(dir=output.parent, suffix=".usda") as temp:
        stage = Usd.Stage.CreateNew(temp.name)
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.)
        root = UsdGeom.Xform.Define(stage, "/Sensor").GetPrim()
        stage.SetDefaultPrim(root)
        root.SetDocumentation(" ".join(profile.metadata[k] for k in ("origin", "rgb_grid", "depth_grid")))
        attr(root, "cameraModel:serial", Sdf.ValueTypeNames.String, profile.metadata["serial"])
        if "product_label" in profile.metadata:
            attr(root, "cameraModel:productLabel", Sdf.ValueTypeNames.String, profile.metadata["product_label"])
        if profile.metadata.get("factory_polarizer"):
            attr(root, "cameraModel:factoryPolarizer", Sdf.ValueTypeNames.Bool, True)
            attr(root, "cameraModel:photometry", Sdf.ValueTypeNames.String, profile.metadata["photometry"])
        housing = UsdGeom.Xform.Define(stage, "/Sensor/Housing").GetPrim()
        housing.GetReferences().AddReference(f"../housings/{profile.metadata['housing']}.usdc")
        sensor_nodes(stage, root, profile)
        # The temporary name is cleaned up by its context manager.
        if not stage.GetRootLayer().Export(str(output)):
            raise RuntimeError(f"Could not export {output}")


def build_sensor_assets():
    for name in CAMERA_MODELS[1:]:
        build_sensor_asset(name, ROOT / name / "sensor.usda")


def author_variants(stage, mount, generic_housing, output_dir):
    variants = mount.GetVariantSets().AddVariantSet("cameraModel")
    for name in CAMERA_MODELS:
        variants.AddVariant(name)
        variants.SetVariantSelection(name)
        with variants.GetVariantEditContext():
            if name == "generic":
                generic_housing()
                sensor_nodes(stage, mount, load_profile(name))
            else:
                path = os.path.relpath(ROOT / name / "sensor.usda", output_dir)
                mount.GetReferences().AddReference(path)
    variants.SetVariantSelection("generic")


def select_camera_model(stage, mount_path, model_id):
    profile = load_profile(model_id)
    mount = stage.GetPrimAtPath(mount_path)
    if not mount:
        raise ValueError(f"Missing camera mount {mount_path}")
    variants = mount.GetVariantSet("cameraModel")
    if model_id not in variants.GetVariantNames() or not variants.SetVariantSelection(model_id):
        raise ValueError(f"Camera mount {mount_path} does not provide {model_id}")
    return profile
