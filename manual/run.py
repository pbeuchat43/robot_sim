#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Drive the simulated Slash locally, or exercise the same window with scripted stick inputs."""
import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import secrets
import signal
import subprocess
import sys
import tempfile
import time

from manual_ipc import DEFAULT_GRIP, MAX_SPEED_M_PER_S
from report import summarize

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
VIEWS = ("camera", "raw", "filtered")


def launch(args, folder, ipc):
    isaac = Path(os.environ.get("ISAAC_SIM_ROOT", ROOT / ".local/isaac-sim-6.2.0")).resolve()
    if not (isaac / "python.sh").is_file():
        raise RuntimeError(f"Isaac Sim 6.2 is missing at {isaac}")
    if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        raise RuntimeError("Run this command from a terminal in the workstation's graphical desktop.")
    detector = args.pipeline != "camera"
    engine = ROOT / ".local/models/cones.engine"
    profile = ROOT.parent / "rgbd_object_detector/models/cones.json"
    if detector and not engine.is_file():
        raise RuntimeError("Build the workstation cone engine with setup/build_engine.sh cones")
    namespace = "/manual_" + secrets.token_hex(5)
    env = os.environ.copy()
    for name in ("ROS_LOCALHOST_ONLY", "ROS_STATIC_PEERS", "ROS_DISCOVERY_SERVER"):
        env.pop(name, None)
    env.update(ROS_DOMAIN_ID=env.get("ROS_DOMAIN_ID", str(20 + secrets.randbelow(70))),
               ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", ROS_LOG_DIR=str(folder / "ros"),
               ISAAC_SIM_ROOT=str(isaac), OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1")
    ros = [ROOT.parent / "rgbd_camera/tools/with_local_frames.sh", ROOT / "setup/with-detector.sh"]
    metadata = dict(settings=vars(args), isaac_version=(isaac / "VERSION").read_text().strip(),
                    robot_sim_commit=subprocess.check_output(["git", "-C", ROOT, "rev-parse", "HEAD"], text=True).strip(),
                    profile="generic 640x480", ros_namespace=namespace, ros_domain=env["ROS_DOMAIN_ID"])
    if detector:
        metadata["engine"] = json.loads(Path(str(engine) + ".json").read_text())
    (folder / "setup.json").write_text(json.dumps(metadata, indent=2) + "\n")
    children = {}
    pace_args = [] if args.pace_car else ["--no-pace-car"]

    def start(name, command):
        child_env = env.copy()
        # A test can draw to a private X server while RTX continues using the workstation GPU.
        if name == "view" and env.get("ROBOT_SIM_VIEW_DISPLAY"):
            child_env.update(DISPLAY=env["ROBOT_SIM_VIEW_DISPLAY"], GDK_BACKEND="x11")
            if env.get("ROBOT_SIM_VIEW_XAUTHORITY"):
                child_env["XAUTHORITY"] = env["ROBOT_SIM_VIEW_XAUTHORITY"]
        with (folder / (name + ".log")).open("w") as log:
            children[name] = subprocess.Popen(command, cwd=ROOT, env=child_env, stdout=log, stderr=subprocess.STDOUT,
                                              start_new_session=True)

    def check(name):
        code = children[name].poll()
        if code is not None:
            tail = (folder / (name + ".log")).read_text(errors="replace").splitlines()[-8:]
            raise RuntimeError(f"{name} exited with status {code}. See {folder}/{name}.log\n" + "\n".join(tail))

    try:
        start("view", ["/usr/bin/python3", HERE / "view.py", "--ipc", ipc, "--run", folder,
                       "--pipeline", args.pipeline, "--view", args.view, "--max-speed", str(args.max_speed),
                       "--grip", str(args.grip), *pace_args,
                       *(["--demo"] if args.demo else [])])
        if detector:
            start("detector", [*ros, "ros2", "run", "rgbd_object_detector", "detector_node", "--ros-args",
                               "-r", f"__ns:={namespace}", "-r", "__node:=detector",
                               "-r", f"frames:={namespace}/camera/frames", "-p", f"engine_path:={engine}",
                               "-p", f"model_profile:={profile}", "-p", "use_sim_time:=false"])
            vio_env = (["bash", "-c", 'source "$1" && shift && exec "$@"', "bash", ROOT / "autonomy/odometry-env.sh"]
                       if args.pipeline == "filtered" else [])
            start("perception", [*vio_env, *ros, "python", HERE / "perceive.py", "--ipc", ipc, "--run", folder,
                                 "--namespace", namespace, "--pipeline", args.pipeline])
            deadline = time.monotonic() + 120
            while not (ipc / "sensor.sock").exists():
                if children["view"].poll() == 0:
                    return "window closed"
                for name in children:
                    check(name)
                if time.monotonic() > deadline:
                    raise RuntimeError("Timed out starting perception. Check perception.log and detector.log.")
                time.sleep(.05)
        start("renderer", [isaac / "python.sh", HERE / "render.py", "--ipc", ipc, "--run", folder,
                           "--course", args.course, "--pipeline", args.pipeline, "--fps", str(args.fps),
                           "--frames", str(args.frames), *pace_args])
        deadline = time.monotonic() + 180
        while True:
            if children["view"].poll() == 0:
                return "window closed"
            check("view")
            if detector:
                check("detector")
            if (ipc / "render.done").exists() or children["renderer"].poll() == 0:
                if children["renderer"].wait(timeout=60) != 0 or not (ipc / "render.done").exists():
                    check("renderer")
                    raise RuntimeError("Renderer ended before completing its recording")
                if detector and children["perception"].wait(timeout=20) != 0:
                    check("perception")
                # Allow the final available result a GUI tick before closing the window.
                time.sleep(.1)
                return "recording completed"
            check("renderer")
            # A clean perception exit follows EOF on the renderer socket. Let Kit
            # finish shutting down so a renderer failure reports its own traceback.
            if detector and children["perception"].poll() not in (None, 0):
                check("perception")
            if not (ipc / "camera.rgb").exists() and time.monotonic() > deadline:
                raise RuntimeError("Timed out waiting for the first camera frame. Check renderer.log.")
            time.sleep(.025)
    finally:
        (ipc / "stop").touch()
        for sig, grace in ((signal.SIGINT, 4), (signal.SIGTERM, 2), (signal.SIGKILL, 2)):
            for child in children.values():
                if child.poll() is None:
                    try:
                        os.killpg(child.pid, sig)
                    except ProcessLookupError:
                        pass
            until = time.monotonic() + grace
            while any(child.poll() is None for child in children.values()) and time.monotonic() < until:
                time.sleep(.04)


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pipeline", choices=VIEWS, default="filtered",
                        help="highest available processing level (default: all three views)")
    parser.add_argument("--view", choices=VIEWS, help="initial display (default: camera)")
    parser.add_argument("--course", choices=("technical-scaled", "technical", "circuit", "s-bend"), default="technical-scaled")
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--max-speed", type=float, default=MAX_SPEED_M_PER_S,
                        help=f"initial full-throttle speed in m/s, adjustable while driving (default {MAX_SPEED_M_PER_S:g})")
    parser.add_argument("--grip", type=float, default=DEFAULT_GRIP,
                        help=f"initial tire grip from 0 (slippery) to 1 (kinematic), adjustable while driving (default {DEFAULT_GRIP:g})")
    parser.add_argument("--no-pace-car", dest="pace_car", action="store_false",
                        help="start solo and enable the pace car later in the driving window")
    parser.add_argument("--demo", action="store_true", help="exercise the normal input and display path with scripted controls")
    parser.add_argument("--frames", type=int, help="stop after this many captures (default: unlimited, or 900 in demo)")
    args = parser.parse_args(argv)
    args.view = args.view or "camera"
    if args.frames is None:
        args.frames = 900 if args.demo else 0
    if VIEWS.index(args.view) > VIEWS.index(args.pipeline):
        parser.error("the initial view must be available in the selected pipeline")
    if not 1 <= args.fps <= 60 or args.frames < 0:
        parser.error("use 1–60 fps and a nonnegative frame count")
    if not 0 < args.max_speed <= MAX_SPEED_M_PER_S or not 0 <= args.grip <= 1:
        parser.error(f"use a positive max speed up to {MAX_SPEED_M_PER_S:g} m/s and a grip from 0 to 1")
    return args


def main():
    args = parse_args()
    runs = ROOT / ".local/runs"
    runs.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    folder = Path(tempfile.mkdtemp(prefix=f"manual-{stamp}-", dir=runs))
    print(f"Session logs: {folder}", flush=True)
    print("Opening the local driving window. Isaac and the sensor pipeline take a moment to start.", flush=True)
    code = 0
    try:
        with tempfile.TemporaryDirectory(prefix="slash-manual-", dir="/dev/shm") as ipc:
            outcome = launch(args, folder, Path(ipc))
    except KeyboardInterrupt:
        outcome = "interrupted"
    except (OSError, RuntimeError, subprocess.SubprocessError) as exc:
        outcome, code = str(exc), 1
    print(outcome, flush=True)
    report = summarize(folder, args.fps)
    report["session_end"] = outcome
    (folder / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print(f"Timing report: {folder / 'report.json'}", flush=True)
    if args.demo:
        needed = VIEWS[:VIEWS.index(args.pipeline) + 1]
        # A powered-down or unmapped desktop may let estimation run without painting.
        # The demo must exercise the driver's window as well as the sensor pipeline.
        visible = all(report["display"].get(view, {}).get("frames", 0) >= 2 for view in needed)
        cones_drawn = all(report["display"].get(view, {}).get("nonempty", 0) >= 2
                          for view in needed if view != "camera")
        matched = all(view in report["stage"] and report["stage"][view]["source_mismatches"] == 0
                      for view in needed)
        if outcome != "recording completed" or not (report["moving_demo_observed"] and visible and cones_drawn and matched):
            print("Demo incomplete. Check vehicle motion, drawn frames and visible cones in the timing report.", file=sys.stderr)
            code = 1
    return code


if __name__ == "__main__":
    raise SystemExit(main())
