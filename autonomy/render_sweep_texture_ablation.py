#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Render an archived stationary D455 pan sweep with its original or locally duplicated floor aggregate.

Run using Isaac Sim python.sh. The renderer takes the archived command stream in every arm.
Evaluation is separate, using compare_odometry_replay.py on each resulting recording.
"""
import argparse
from contextlib import nullcontext
import hashlib
import io
import json
from pathlib import Path
import shutil
from types import SimpleNamespace
from unittest.mock import patch
import os

from recorded_schema import decode_record, replay_profile_path

import numpy as np


def digest(value):
    return hashlib.sha256(json.dumps(value,sort_keys=True,separators=(",",":"),allow_nan=False).encode()).hexdigest()


def render(source, dest, texture):
    # Load the original selected pan servo, mount, crop and IMU settings in the renderer.
    os.environ["CONE_POLICY_PARAMETERS"] = str(replay_profile_path(source / "policy_parameters.toml"))
    import render_drive
    from policy_parameters import PARAMS
    from stereo_recording import read_pair, save_pair

    setup = decode_record((source/"setup.json").read_text())
    rows = [decode_record(line) for line in (source/"frames.jsonl").read_text().splitlines()]
    cfg = setup["settings"]
    if (cfg["course"] != "bend" or cfg["camera_model"] != "d455" or not cfg["pan_enabled"]
            or cfg["frames"] != len(rows) or any(r["truth_xy_yaw"] != [0.,30.,0.] for r in rows)):
        raise ValueError("expected the stationary off-course D455 bend sweep at world (0, 30)")
    camera, calibration = rows[0]["camera_calibration"],rows[0]["imu_calibration"]
    dest.mkdir(parents=True,exist_ok=False)
    (dest/"stereo").mkdir()
    shutil.copyfile(source/"policy_parameters.toml",dest/"policy_parameters.toml")
    commands = b"".join((json.dumps(r["command"])+"\n").encode() for r in rows)
    eyes = []
    rendered_cameras = []
    processed_capture_count = 0
    max_pose_error = 0.
    byte_identical_pairs = 0
    absdiff_total = 0
    input_digest = hashlib.sha256()
    image_digest = hashlib.sha256()
    original_digest = hashlib.sha256()
    native_make_scene = render_drive.make_scene
    def scene(stage, *args, **kwargs):
        result = native_make_scene(stage,*args,**kwargs)
        rendered_cameras.extend(result[2])
        if texture != "original":
            from pxr import Gf, UsdGeom
            floor = stage.GetPrimAtPath("/World/Floor")
            scale, translate = floor.GetAttribute("xformOp:scale"), floor.GetAttribute("xformOp:translate")
            if tuple(scale.Get())[:2] != (40.,40.) or tuple(translate.Get())[:2] != (2.,2.):
                raise ValueError("unexpected authored ground extent")
            # Extend only the far +Y edge, from 22 to 52 m, without overlapping surfaces.
            scale.Set(Gf.Vec3f(40.,70.,scale.Get()[2]))
            translate.Set(Gf.Vec3d(2.,17.,translate.Get()[2]))
        if texture == "floor-stones":
            instance = UsdGeom.Xform.Define(stage,"/World/AblationAggregate")
            instance.GetPrim().GetReferences().AddInternalReference("/World/Aggregate")
            instance.AddTranslateOp().Set(Gf.Vec3d(0.,30.,0.))
        return result

    def capture(_peer, meta, _rgb, _depth):
        nonlocal processed_capture_count, max_pose_error
        meta = json.loads(json.dumps(meta,allow_nan=False))  # Match the normal wire representation.
        r = rows[processed_capture_count]
        current_pose = [*meta["base_xyz_m"][:2],meta["base_yaw_rad"]]
        if (meta["sequence"] != r["sequence"] or meta["generation"] != r["generation"]
                or meta["stereo_timestamp_ns"] != r["stereo_timestamp_ns"] or meta["simulation_time_s"] != r["simulation_time_s"]
                or current_pose != r["truth_xy_yaw"] or meta["imu_samples"] != r["imu_samples"]
                or meta["imu_calibration"] != calibration or meta["stereo_left"] != camera["left"]
                or meta["stereo_right"] != camera["right"] or meta["stereo_baseline_m"] != camera["baseline_m"]
                or any(meta[k]!=v for k,v in camera["rgb"].items()) or meta["dt_s"]!=1/cfg["fps"]):
            raise ValueError(f"archived sensor clock, body pose, calibration or IMU mismatch at {r['sequence']}")
        left = np.array(r["pan"]["base_from_left"])
        mounts = [np.array(r["pan"]["base_from_rgb"]),left,left@camera["left_from_right"]]
        for cam,mount in zip(rendered_cameras,mounts,strict=True):
            origin,axes = render_drive.optical_pose(cam)
            err = max(float(np.max(np.abs(np.array(origin)-[0.,30.,0.]-mount[:3,3]))),
                      float(np.max(np.abs(np.array(axes).T-mount[:3,:3]))))
            max_pose_error = max(max_pose_error,err)
            if err > 1.e-7:
                raise ValueError(f"optical pose or pan differs at {r['sequence']}: {err}")
        input_digest.update(bytes.fromhex(digest([meta["sequence"],meta["stereo_timestamp_ns"],current_pose,
                    meta["imu_samples"],r["command"],[m.tolist() for m in mounts]])))
        processed_capture_count += 1

    class Sink:
        def makefile(self, _mode):
            return io.BytesIO(commands)

        def sendall(self, buf):
            nonlocal byte_identical_pairs,absdiff_total
            eyes.append(np.frombuffer(buf,dtype=np.uint8).reshape(camera["left"]["height"],camera["left"]["width"]))
            if len(eyes) == 2:
                original = read_pair(source/"stereo",processed_capture_count,width=camera["left"]["width"],height=camera["left"]["height"])
                byte_identical_pairs += int(all(np.array_equal(a,b) for a,b in zip(original,eyes)))
                for a,b in zip(original,eyes):
                    absdiff_total += int(np.abs(np.subtract(a,b,dtype=np.int16)).sum())
                    original_digest.update(a)
                    image_digest.update(b)
                save_pair(dest/"stereo",processed_capture_count,*eyes)
                eyes.clear()

    def run(app,args):
        with (patch.object(render_drive,"make_scene",scene),
              patch.object(render_drive,"connect",lambda *_:nullcontext(Sink())),
              patch.object(render_drive,"send_capture",capture)):
            render_drive.stream(app,args)
        if processed_capture_count != len(rows) or eyes:
            raise ValueError("incomplete stereo sweep")
        def pan_record(path):
            return [decode_record(line) for line in path.read_text().splitlines()]
        if pan_record(source/"pan-truth.jsonl") != pan_record(dest/"pan-truth.jsonl"):
            raise ValueError("actual render pan or scheduled command timeline changed")
        # The source's policy and detector outputs belong to the original images.
        # Store only the independent inputs and stationary scoring truth in each replay.
        with (dest/"frames.jsonl").open("x") as out:
            for r in rows:
                fields = ("sequence","generation","stereo_timestamp_ns","truth_xy_yaw","pan","command","imu_samples",
                          "camera_calibration","imu_calibration")
                out.write(json.dumps({k:r[k] for k in fields if k in r},separators=(",",":"))+"\n")
        (dest/"setup.json").write_text(json.dumps(dict(setup,texture_ablation=texture),indent=2)+"\n")
        header = dict(source=source.name,arm=texture,frames=len(rows),imu_samples=sum(len(r["imu_samples"]) for r in rows),
            original_policy_sha256=hashlib.sha256((source/"policy_parameters.toml").read_bytes()).hexdigest(),
            independent_inputs_sha256=input_digest.hexdigest(),actual_pan_sha256=digest(pan_record(dest/"pan-truth.jsonl")),
            camera_calibration_sha256=digest(camera),imu_calibration_sha256=digest(calibration),
            bottom_rows_masked=round(camera["left"]["height"]*PARAMS.odometry.bottom_crop_px_at_480/480),
            max_pose_component_error=max_pose_error,stereo_pixels_sha256=image_digest.hexdigest(),
            source_stereo_pixels_sha256=original_digest.hexdigest(),source_byte_identical_pairs=byte_identical_pairs,
            mean_absolute_gray_difference_from_source=absdiff_total/(2*len(rows)*camera["left"]["width"]*camera["left"]["height"]),
            command_stream_sha256=hashlib.sha256(commands).hexdigest())
        (dest/"render-verification.json").write_text(json.dumps(header,indent=2)+"\n")
    args = SimpleNamespace(**{k:cfg[k] for k in ("course","camera_model","cone_layout","command_delay_ms","plant","fps","frames","mirror_course")},
              initial_x_m=0.,initial_y_m=30.,initial_yaw_rad=0.,pan_enabled=True,imu=True,imu_profile=None,
              camera_generation=rows[0]["generation"],pan_truth=dest/"pan-truth.jsonl",socket_timeout=1,
              rt_subframes=render_drive.MIN_CAPTURE_SUBFRAMES,scene_output=None,socket="",handling_event=None)
    render_drive.run_headless(run,args,zero_delay=True)


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source",type=Path)
    parser.add_argument("dest",type=Path)
    parser.add_argument("texture",choices=("original","floor","floor-stones"))
    args=parser.parse_args()
    render(args.source.resolve(),args.dest.resolve(),args.texture)
