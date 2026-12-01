#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Build a 20° camera gallery from one successful smooth-outer J08 drive.

From robot_sim, run for east and west using .local/isaac-sim-6.2.0/python.sh.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import shutil
import tomllib

from recorded_schema import current_profile_bytes, decode_record

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from policy_parameters import recorded_parameter_file, select_recorded_profile_for_cli
from variable_s import ROOT, course_archive, course_scene
from stress_series.shuttle import ShuttleProgress


def read(path):
    return decode_record(path.read_text())


def sample_frames(run, end, settings, wheelbase):
    design = course_archive(settings['course'], settings['cone_layout'])['geometry']
    visit = read(run / 'verification.json')['visits'][0]
    if visit['end'] != end or not visit['legal_return']:
        raise ValueError(f'Expected a completed {end} U-turn in {run}')
    direction = 1 if visit['entry_arm'] == 'right' else -1
    _, axis = ShuttleProgress(design).ends[end]
    center = np.array(design['landmarks'][end + '_center'])
    poses, shaft, seconds, states, observations = [], [], [], [], []
    with (run / 'frames.jsonl').open() as frames, (run / 'pan-truth.jsonl').open() as pans:
        for n, (r, p) in enumerate(zip(map(decode_record, frames), map(decode_record, pans), strict=True), 1):
            if n != r['sequence'] or n != p['sequence'] or r['stereo_timestamp_ns'] != p['stereo_timestamp_ns']:
                raise ValueError(f'Inconsistent exposure and physical pan timestamps at capture {n}')
            if n == 1:
                calibration = r['camera_calibration']['rgb']
            poses.append(r['truth_xy_yaw'])
            shaft.append(math.degrees(p['pan_angle_rad']))
            seconds.append(r['simulation_time_s'])
            states.append(r['policy']['path_mode'])
            observations.append(r['policy']['accepted_observation_count'])
    poses = np.array(poses)
    rear = poses[:, :2] - wheelbase / 2 * np.column_stack((np.cos(poses[:, 2]), np.sin(poses[:, 2])))
    dx, dy = (rear - center).T
    outward = dx * axis[0] + dy * axis[1]
    left = dy * axis[0] - dx * axis[1]
    polar = np.degrees(np.unwrap(np.arctan2(outward, -direction * left)))
    heading = np.degrees(np.unwrap(poses[:, 2]) - math.atan2(axis[1], axis[0]))
    heading -= 360 * round(heading[0] / 360)
    # Keep the first crossing of the two tangencies, including the capture on either side.
    lo = int(np.flatnonzero(polar >= 0)[0]) - 1
    hi = int(np.flatnonzero(polar >= 180)[0]) + 1
    if lo < 0 or np.any(np.diff(polar[lo:hi]) <= 0):
        raise ValueError('Expected one uninterrupted traversal of the semicircle')
    samples = []
    for requested in range(0, 181, 20):
        i = lo + int(np.argmin(np.abs(polar[lo:hi] - requested)))
        samples.append(dict(target_deg=requested, capture=i+1, simulation_time_s=seconds[i],
                            rear_axle_progress_deg=float(polar[i]), chassis_heading_from_entry_axis_deg=float(heading[i]),
                            physical_pan_deg=shaft[i], truth_xy_yaw=poses[i].tolist(),
                            path_mode=states[i], accepted_observation_count=observations[i],
                            image=f'views-{end}/{requested:03d}.png'))
    return samples, poses, shaft, calibration


def render(app, args):
    import omni.replicator.core as rep
    import omni.usd
    from render_drive import (MIN_CAPTURE_SUBFRAMES, ROBOT, Pose, add_imu, capture_pair, imu, load_profile,
                              make_scene, place, stream_header)

    stage = omni.usd.get_context().get_stage()
    translate, rotate, cameras = make_scene(stage, args.settings['course'], args.settings['camera_model'],
                                            args.settings['cone_layout'])
    camera, left, right = cameras
    mount = stage.GetPrimAtPath(ROBOT + '/front_camera_mount').GetAttribute('xformOp:rotateZ:pan')
    grid = args.calibration
    size = (grid['width'], grid['height'])
    intrinsics = stream_header(camera, size)
    if any(abs(intrinsics[key] - grid[key]) > .001 for key in ('fx', 'fy', 'cx', 'cy')):
        raise ValueError('RGB camera intrinsics disagree with the original capture')
    place(translate, rotate, Pose(*args.poses[0]))
    mount.Set(args.shaft[0])
    product = rep.create.render_product(str(camera.GetPath()), size)
    # Match the live render products and their attachment order. RTX samples depend on this setup.
    rgbd = [rep.annotators.get(name) for name in ('rgb', 'distance_to_image_plane')]
    for annotator in rgbd:
        annotator.attach(product)
    profile = load_profile(args.settings['camera_model'])
    eye_size = (profile.left.width, profile.left.height)
    eye_products, eyes = [], []
    for camera in (left, right):
        eye_products.append(rep.create.render_product(str(camera.GetPath()), eye_size))
        eyes.append(rep.annotators.get('rgb'))
        eyes[-1].attach(eye_products[-1])
    rep.orchestrator.set_capture_on_play(False)
    rep.orchestrator.step(rt_subframes=8, delta_time=0., wait_for_render=True)
    sensor = add_imu(stage, left, Pose(*args.poses[0]), imu.profile(args.settings['imu_profile'], profile.name), profile)
    sensor.stationary_preroll()
    selected = {s['capture']: s for s in args.samples}
    originals = {int(p.stem.split('-')[1]): p for p in args.run.glob('rgb-*.png')}
    if not originals:
        raise ValueError('No original RGB checkpoints available for comparison')
    checks = []
    for n, (pose, pan_deg) in enumerate(zip(args.poses, args.shaft, strict=True), 1):
        if not app.is_running():
            raise RuntimeError(f'Render interrupted at capture {n}')
        place(translate, rotate, Pose(*pose))
        mount.Set(pan_deg)
        _, pixels, _ = capture_pair(rep, rgbd, MIN_CAPTURE_SUBFRAMES, size)
        for eye in eyes:
            eye.get_data()
        if n not in selected and n not in originals:
            continue
        if n in originals:
            with Image.open(originals[n]) as checkpoint:
                original = np.asarray(checkpoint.convert('RGB'))
            delta = np.abs(pixels.astype(np.int16) - original)
            check = dict(capture=n, mean_abs_channel_error=float(delta.mean()),
                         p99_abs_channel_error=float(np.percentile(delta, 99)), max_abs_channel_error=int(delta.max()))
            print(check, flush=True)
            checks.append(check)
            pixels = original
        if n in selected:
            entry = selected[n]
            entry['source'] = 'original RGB' if n in originals else 'Isaac pose replay'
            Image.fromarray(pixels).save(args.output / entry['image'])
    if {c['capture'] for c in checks} != set(originals):
        raise ValueError('Unverified RGB checkpoint outside recorded pose range')
    montage(args.end, args.samples, args.output)
    manifest = dict(run=str(args.run.relative_to(ROOT)), end=args.end, lookahead_m=0.5,
                    sampling='Nearest 30 Hz exposure to each 20 degree increment of rear-axle polar progress around the surveyed bend center. Entry and exit are the two tangencies.',
                    heading_reference='Chassis yaw relative to incoming arm direction. Positive heading and physical pan are left.',
                    rgb_source='Isaac Sim reconstructed each exposure in capture order from truth_xy_yaw and the physical shaft angle recorded at the stereo exposure timestamp. Original RGB is used where archived.',
                    rgb_grid=args.calibration, scene_sha256=args.scene_sha256,
                    frames_sha256=hashlib.sha256((args.run/'frames.jsonl').read_bytes()).hexdigest(),
                    pan_truth_sha256=hashlib.sha256((args.run/'pan-truth.jsonl').read_bytes()).hexdigest(),
                    comparison_units='Absolute RGB channel difference in the 0 to 255 range, before encoding.',
                    original_rgb_checkpoint_checks=checks, samples=args.samples)
    (args.output / f'views-{args.end}.json').write_text(json.dumps(manifest, indent=2, allow_nan=False) + '\n')


def montage(end, samples, output):
    ink, muted, paper = '#162c37', '#395865', 'white'
    inset, gap, width, height = 24, 20, 576, 324
    strip, head = 65, 94
    canvas = Image.new('RGB', (2*inset + gap + 2*width, head + 5*(height + strip + gap)), paper)
    pen = ImageDraw.Draw(canvas)
    def font(size, bold=False):
        name = 'DejaVuSans-Bold.ttf' if bold else 'DejaVuSans.ttf'
        return ImageFont.truetype(str(Path('/usr/share/fonts/truetype/dejavu') / name), size)
    direction = 'left' if end == 'east' else 'right'
    pen.text((inset, 10), f'{end.title()} U-turn · turning {direction}', font=font(33, True), fill=ink)
    pen.text((inset, 57), 'D455 RGB at recorded poses  ·  Heading from entry direction  ·  Pan from chassis centerline',
             font=font(21), fill=muted)
    for index, sample in enumerate(samples):
        x = inset + index % 2 * (width + gap)
        y = head + index // 2 * (height + strip + gap)
        angle = sample['target_deg']
        title = {0: 'Entry', 180: 'Exit'}.get(angle, '')
        label = f"{angle}° {title}"
        pen.text((x, y), label, font=font(27, True), fill=ink)
        n = sample['capture']
        pen.text((x + width, y + 6), f"Capture {n}  ·  {sample['simulation_time_s']:.2f} s", anchor='ra',
                 font=font(20), fill=muted)
        def signed(value):
            return f'{abs(value):.1f}° {"L" if value >= 0 else "R"}'
        detail = (f"Arc {sample['rear_axle_progress_deg']:.1f}°    Heading {signed(sample['chassis_heading_from_entry_axis_deg'])}"
                  f"    Pan {signed(sample['physical_pan_deg'])}")
        pen.text((x, y + 36), detail, font=font(20), fill=muted)
        with Image.open(output / sample['image']) as image:
            canvas.paste(image.resize((width, height), Image.Resampling.LANCZOS), (x, y + strip))
    canvas.save(output / f'views-{end}.jpg', quality=93, subsampling=0, optimize=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('end', choices=('east', 'west'))
    parser.add_argument('--batch', type=Path, default=ROOT / '.local/uturn-lookahead-study')
    parser.add_argument('--output', type=Path, default=ROOT / 'docs/uturn-lookahead')
    args = parser.parse_args()
    record = read(args.batch / f'marked-{args.end}-0.5.json')
    args.run = ROOT / record['run']
    select_recorded_profile_for_cli(args.run)
    setup = read(args.run / 'setup.json')
    args.settings = setup['settings']
    profile = tomllib.loads(current_profile_bytes(recorded_parameter_file(args.run, setup).read_bytes()).decode())
    if (args.settings['course'] != 'double-turnaround-j08' or args.settings['cone_layout'] != 'smooth-outer'
            or args.settings['camera_model'] != 'd455' or args.settings['initial_y_m'] != 0
            or args.settings['adaptive'] or profile['pursuit']['lookahead_m'] != .5):
        raise ValueError('Expected a centered, marked-layout D455 drive with fixed 0.5 m lookahead')
    scene = course_scene(args.settings['course'], args.settings['cone_layout'])
    args.scene_sha256 = hashlib.sha256(scene.read_bytes()).hexdigest()
    if args.scene_sha256 != setup['source_sha256'][str(scene.relative_to(ROOT))]:
        raise ValueError('Course scene differs from the archived drive')
    args.samples, args.poses, args.shaft, args.calibration = sample_frames(
        args.run, args.end, args.settings, profile['vehicle']['wheelbase_m'])
    stills = args.output / f'views-{args.end}'
    stills.mkdir(parents=True, exist_ok=True)
    # Preserve the actual archived in-turn exposure alongside the nearest-angle reconstructions.
    midrun = args.run / f'rgb-{len(args.poses)//2:04d}.png'
    shutil.copyfile(midrun, stills / f'original-{midrun.name}')
    from render_drive import run_headless
    run_headless(render, args, zero_delay=True)


if __name__ == '__main__':
    main()
