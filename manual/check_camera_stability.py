#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Compare onboard images taken during motion with settled images at the exact same poses."""
import argparse
import json
from pathlib import Path

from render import WIDTH, HEIGHT, Pose, capture_camera, make_scene, place, run_headless
from plant import arc


def check(app, args):
    import cv2
    import numpy as np
    import omni.replicator.core as rep
    import omni.usd

    translation, rotation, eyes = make_scene(omni.usd.get_context().get_stage(), "technical-scaled", "generic")
    size = (WIDTH, HEIGHT)
    left_product = rep.create.render_product(str(eyes[0].GetPath()), size)
    color = rep.annotators.get("rgb")
    color.attach(left_product)
    depth = right = None
    if args.pipeline != "camera":
        depth = rep.annotators.get("distance_to_image_plane")
        depth.attach(left_product)
    if args.pipeline == "filtered":
        right_product = rep.create.render_product(str(eyes[1].GetPath()), size)
        right = rep.annotators.get("rgb")
        right.attach(right_product)
    rep.orchestrator.set_capture_on_play(False)

    def capture(pose, *, settle=False):
        place(translation, rotation, pose)
        if settle:
            rep.orchestrator.step(rt_subframes=8, delta_time=0., wait_for_render=True)
        rgb, optical_z = capture_camera(rep, color, depth, size)
        channels = {"left": cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)}
        if right is not None:
            rgba = np.asarray(right.get_data())
            channels["right"] = cv2.cvtColor(rgba, cv2.COLOR_RGBA2GRAY)
        if optical_z is not None:
            channels["depth"] = np.minimum(optical_z, 15.)
        return channels

    poses = [Pose(0., 0., 0.)]
    for count, speed, curvature in ((12,1.,0.), (6,5.,0.), (6,5.,.8), (6,5.,-.8)):
        for _ in range(count):
            poses.append(arc(poses[-1], speed/30, curvature))
    capture(poses[0], settle=True)
    moving = [capture(pose) for pose in poses[1:]]
    previous = capture(poses[0], settle=True)
    records = []
    for pose, frame in zip(poses[1:],moving):
        reference = capture(pose, settle=True)
        metrics = {}
        for eye, x in (("left",330),("right",230)):
            if eye not in frame:
                continue
            # The measured generic mount places the lidar cap at the bottom of each 640 x 480 image.
            y = 360
            template = reference[eye][y:y+58, x:x+93]
            match = cv2.matchTemplate(frame[eye], template, cv2.TM_CCOEFF_NORMED)
            _, score, _, (u,v) = cv2.minMaxLoc(match)
            metrics[eye] = dict(displacement_px=[u-x,v-y], correlation=score)
        if "depth" in frame:
            z = reference["depth"]
            close = (z > .05) & (z < .39)
            close[:300] = False
            changed = np.abs(previous["depth"]-z) > .08
            changed[360:] = False
            if close.sum()<1000 or changed.sum()<100:
                raise ValueError("Insufficient visible body or moving background for the depth comparison")
            residual = np.abs(frame["depth"]-z)
            metrics["depth"] = dict(body_max_error_m=float(residual[close].max()),
                                    changed_background_mean_error_m=float(residual[changed].mean()))
        records.append(metrics)
        previous = reference
    passed = all(max(map(abs, eye["displacement_px"]))<=1 and eye["correlation"]>.85
                 for row in records for k,eye in row.items() if k in ("left","right"))
    passed &= all(error<.001 for row in records for error in row.get("depth", {}).values())
    summary = dict(pipeline=args.pipeline, poses_tested=len(records), passed=passed, measurements=records)
    args.output.write_text(json.dumps(summary,indent=2,allow_nan=False)+"\n")
    if not passed:
        raise RuntimeError(f"Moving camera differs from a settled exposure, see {args.output}")
    print(f"Verified camera alignment at {len(records)} moving poses", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pipeline", choices=("camera","raw","filtered"), default="filtered")
    parser.add_argument("--output", type=Path, required=True)
    run_headless(check, parser.parse_args(), zero_delay=True)
