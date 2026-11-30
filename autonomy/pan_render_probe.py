#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Stationary raw-pixel causality test after signed pan changes; no detector, VO or IMU."""
import argparse
import json
from pathlib import Path

from render_drive import ROBOT, make_scene, mono8, place
from render_sign import run_headless, capture_pair
from camera_setup import load_profile
from plant import Pose


def probe(app, args):
    import numpy as np
    import omni.replicator.core as rep
    import omni.usd

    stage = omni.usd.get_context().get_stage()
    trans, rot, cameras = make_scene(stage,"bend","d455")
    place(trans,rot,Pose(0.,0.,0.))
    pan = stage.GetPrimAtPath(ROBOT+"/front_camera_mount").GetAttribute("xformOp:rotateZ:pan")
    profile = load_profile("d455")
    rgb_size = (profile.rgb.width,profile.rgb.height)
    eye_size = (profile.left.width,profile.left.height)
    products = [rep.create.render_product(str(c.GetPath()),size) for c,size in zip(cameras,(rgb_size,eye_size,eye_size))]
    rgbd = [rep.annotators.get(x) for x in ("rgb","distance_to_image_plane")]
    eyes = [rep.annotators.get("rgb") for _ in range(2)]
    for annot,product in zip([*rgbd,*eyes],[products[0],*products]):
        annot.attach(product)
    rep.orchestrator.set_capture_on_play(False)

    def capture(subframes):
        _,rgb,z = capture_pair(rep,rgbd,subframes,rgb_size)
        left,right = (np.frombuffer(mono8(eye.get_data(),*eye_size),np.uint8).reshape(eye_size[::-1]) for eye in eyes)
        # Cap far-plane/empty rays for bounded optical-depth comparisons.
        return dict(rgb=rgb.copy(), depth=np.nan_to_num(z,nan=15.,posinf=15.).clip(0.,15.),
                    left=left.copy(),right=right.copy())

    path = (0.,2.5,-2.5,0.,20.,-20.,2.5,0.)
    reference = {}
    for deg in dict.fromkeys(path):
        pan.Set(deg)
        for _ in range(4):
            capture(4)
        reference[deg] = capture(4)

    def compare(view, current, old):
        results = {}
        for key,raster in view.items():
            expected = reference[current][key].astype(float)
            previous = reference[old][key].astype(float)
            changed = np.abs(previous-expected) > (.15 if key=="depth" else 15.)
            if not np.any(changed):
                raise ValueError(f"No changed {key} pixels between {old} and {current}")
            residual_now = float(np.abs(raster-expected)[changed].mean())
            residual_old = float(np.abs(raster-previous)[changed].mean())
            results[key] = dict(changed_values=int(changed.sum()),mae_current=residual_now,mae_previous=residual_old,
                                normalized_current=residual_now/max(residual_now+residual_old,1e-10))
        return results

    result = {}
    for name,subframes,steps in (("one",1,1),("two_subframes",2,1),("four_subframes",4,1),("double_step",1,2)):
        pan.Set(path[0])
        for _ in range(3):
            capture(4)
        records = []
        for previous, current in zip(path,path[1:]):
            pan.Set(current)
            for step in range(steps):
                view = capture(subframes)
            records.append(dict(previous_deg=previous, current_deg=current, channels=compare(view,current,previous)))
        result[name] = records
    args.output.write_text(json.dumps(dict(camera_model="d455", zero_delay=args.zero_delay,
                                          fixed_pose_xy_yaw=[0,0,0], modes=result),indent=2)+"\n")
    if args.zero_delay:
        for row in result["two_subframes"]:
            channels = row["channels"]
            if (channels["depth"]["mae_current"] > .001
                    or any(channel["normalized_current"] > .25 for channel in channels.values())):
                raise AssertionError(f"Capture differs from the settled pose: {row}")
    print("Completed raw pan pixel alignment probe",flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--zero-delay",action="store_true")
    args = parser.parse_args()
    run_headless(probe,args,zero_delay=args.zero_delay)
