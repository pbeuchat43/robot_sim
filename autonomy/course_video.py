#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Make a side-by-side course replay from the poses and left-camera samples saved by --record-camera."""
import argparse
import math
from pathlib import Path
import shutil
import subprocess
import sys

from recorded_schema import decode_record

from PIL import Image, ImageDraw, ImageFont, ImageOps
from courses import get_course, legacy_missing_cones


def course_map(name, cone_layout="authored"):
    if name != "bend":
        course = get_course(name, cone_layout)
        return course.cones, course.centerline
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "perception"))
    from cone_track import CONES, RADIUS_M, arc_point
    angles = [math.atan2(p.x, RADIUS_M-p.y) for p in CONES]
    start, end = min(angles), max(angles)
    omitted = set(legacy_missing_cones(name)) if cone_layout == "missing" else set()
    return [c for c in CONES if c.id not in omitted], [arc_point(start+(end-start)*i/160) for i in range(161)]


def render(run, output, speedup, first_event=False):
    setup = decode_record((run / "setup.json").read_text())["settings"]
    cones, centerline = course_map(setup["course"], setup.get("cone_layout","authored"))
    samples = sorted((run / "camera").glob("*.jpg"))
    if first_event:
        report = decode_record((run / "verification.json").read_text())
        completion = report.get("course_completion", {})
        events = [report.get("first_departure"), completion.get("lap_crossing"), completion.get("finish_crossing")]
        event_times = [event["simulation_time_s"] for event in events if event]
        if not event_times:
            raise ValueError("No departure or completed course in this run")
        end_seq = math.ceil(min(event_times) * setup["fps"]) + 1
        # Include the first available camera image at or beyond the event.
        stop = next((i + 1 for i, path in enumerate(samples) if int(path.stem) >= end_seq), len(samples))
        samples = samples[:stop]
    if len(samples) < 2:
        raise ValueError("Run autonomy/run.py with --record-camera to save camera samples")
    with (run / "frames.jsonl").open() as stream:
        frames = {f["sequence"]: f for f in map(decode_record, stream)}
    ids = [int(p.stem) for p in samples]
    step = frames[ids[1]]["simulation_time_s"] - frames[ids[0]]["simulation_time_s"]
    points = [(c.x, c.y) for c in cones]
    x0, x1 = min(x for x, _ in points), max(x for x, _ in points)
    y0, y1 = min(y for _, y in points), max(y for _, y in points)
    scale = min(432/(x1-x0), 422/(y1-y0))

    def pixel(x, y):
        return (252 + scale*(x-(x0+x1)/2), 298 - scale*(y-(y0+y1)/2))

    ink, blue, teal = "#162f3b", "#2b60ad", "#00816e"
    size = (1168, 604)
    backing = Image.new("RGB", size, "#ffffff")
    draw = ImageDraw.Draw(backing)
    regular = ImageFont.truetype("DejaVuSans.ttf", 18)
    title = ImageFont.truetype("DejaVuSans-Bold.ttf", 25)
    draw.text((22, 16), f"{setup['course'].capitalize()}   ·   Driven trajectory", font=title, fill=ink)
    draw.text((508, 16), "Left camera" if setup.get("camera_model","generic")=="generic" else "RGB camera", font=title, fill=ink)
    draw.rounded_rectangle((20, 61, 484, 541), radius=4, fill="#f0f4f4")
    draw.line([pixel(x,y) for x,y in centerline], fill="#b5c0c4", width=2)
    for x, y in points:
        u,v = pixel(x,y)
        draw.ellipse((u-2.4,v-2.4,u+2.4,v+2.4), fill=blue)
    draw.ellipse((24,563,32,571),fill=blue)
    draw.text((41,555), "Surveyed cones", font=regular, fill=ink)
    draw.line((222,567,247,567), fill=teal, width=4)
    draw.text((257,555), "Vehicle path", font=regular, fill=ink)
    encoder = shutil.which("ffmpeg") or str(Path(__file__).resolve().parents[1] /
                                            ".local/detector/.pixi/envs/default/bin/ffmpeg")
    output.parent.mkdir(parents=True, exist_ok=True)
    args = [encoder, "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "1168x604",
            "-r", str(speedup/step), "-i", "-", "-an", "-c:v", "libx264", "-crf", "22", "-pix_fmt",
            "yuv420p", "-movflags", "+faststart", str(output)]
    trail = []
    with subprocess.Popen(args, stdin=subprocess.PIPE) as video:
        for sample, seq in zip(samples, ids):
            frame = frames[seq]
            x, y, yaw = frame["truth_xy_yaw"]
            trail.append(pixel(x,y))
            canvas = backing.copy()
            draw = ImageDraw.Draw(canvas)
            if len(trail)>1:
                draw.line(trail, fill=teal, width=4)
            u,v = trail[-1]
            arrow = [(u+r*math.cos(yaw+a),v-r*math.sin(yaw+a)) for r,a in ((10,0),(7,2.52),(7,-2.52))]
            draw.polygon(arrow, fill=ink, outline="white")
            with Image.open(sample) as camera:
                view = ImageOps.contain(camera.convert("RGB"),(640,480))
                canvas.paste(view, (508+(640-view.width)//2,61+(480-view.height)//2))
            command = frame["command"]
            steer = math.degrees(command["steering_rad"])
            text = (f"{frame['simulation_time_s']:.1f} s     {command['speed_m_per_s']:.2f} m/s     "
                    f"Steering {steer:+.1f}°     {speedup:g}× playback")
            if frame.get("plant", {}).get("mode") == "limited":
                speed = frame["plant"]["speed_m_per_s"]
                pursuit = frame["policy"]
                lookahead = (f"Lookahead {pursuit['lookahead_m']:.2f} m"
                             if pursuit["target"] is not None else "No pursuit target")
                draw.text((508,548), f"{frame['simulation_time_s']:.1f} s    Speed {speed:.2f} m/s    "
                          f"Command {command['speed_m_per_s']:.2f} m/s", font=regular, fill=ink)
                draw.text((508,575), f"{lookahead}    Steering command {steer:+.1f}°    "
                          f"{speedup:g}× playback", font=regular, fill=ink)
            else:
                draw.text((508,555),text,font=regular,fill=ink)
            video.stdin.write(canvas.tobytes())
        video.stdin.close()
        if video.wait() != 0:
            raise RuntimeError("ffmpeg failed to encode the replay")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--speedup", type=float, default=3.)
    parser.add_argument("--first-event", action="store_true", help="end at the first departure or finish crossing")
    args = parser.parse_args()
    if not math.isfinite(args.speedup) or args.speedup <= 0:
        parser.error("speedup must be positive and finite")
    render(args.run, args.output, args.speedup, args.first_event)
