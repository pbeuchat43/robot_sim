#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Drive the simulated Slash locally, or exercise the same window with scripted stick inputs."""
import argparse
from contextlib import contextmanager
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import secrets
import shutil
import signal
import subprocess
import sys
import tempfile
import time

from manual_ipc import DEFAULT_GRIP, MAX_SPEED_M_PER_S, ODOMETRY_MODES, write_json
from report import summarize
from tracks import CONE_ROWS, MANUAL_COURSES, course_id
from camera_setup import CAMERA_MODELS

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
PIPELINES = ("camera", "raw", "filtered")
VIEWS = (*PIPELINES, "external", "track")


class DescriptorExhaustion(RuntimeError):
    """Isaac reported the specific RTX startup fault before publishing any image."""


class RendererStartup:
    fatal = b"[Fatal] [omni.rtx] Out of resource descriptors!"

    def __init__(self, log, camera):
        self.log = log
        self.camera = camera
        self.ready = False
        self.offset = 0
        self.tail = b""
        self.next_check = 0.

    def check(self, now, *, force=False):
        if self.ready or (not force and now < self.next_check):
            return
        self.next_check = now + .5
        self.ready = self.camera.is_file()
        if self.ready:
            return
        # Read only newly emitted bytes. Keep enough overlap for a split write.
        with self.log.open("rb") as stream:
            stream.seek(self.offset)
            while chunk := stream.read(65536):
                output = self.tail + chunk
                self.offset += len(chunk)
                if self.fatal in output:
                    self.ready = self.camera.is_file()
                    if not self.ready:
                        raise DescriptorExhaustion(f"{self.fatal.decode()} before the first camera frame. See {self.log}")
                    return
                self.tail = output[-(len(self.fatal)-1):]


def record_policy_profile(folder, env):
    """Freeze the selected profile for the child processes and fingerprint the installed planner."""
    from _installed_policy import package_directory, policy_source
    from policy_parameters import PARAMETER_BYTES, PROFILE_ENV

    snapshot = (folder / "policy_parameters.toml").resolve()
    snapshot.write_bytes(PARAMETER_BYTES)
    env[PROFILE_ENV] = str(snapshot)
    provenance = dict(policy_pinned_commit=(ROOT / "cone_policy.commit").read_text().strip(),
                      policy_parameters_sha256=hashlib.sha256(PARAMETER_BYTES).hexdigest(),
                      policy_sha256=hashlib.sha256(policy_source().read_bytes()).hexdigest())
    # The installer names its immutable site directory after the complete wheel digest.
    site = package_directory().parent
    if site.parent == (ROOT / ".local/policy-wheels").resolve():
        provenance["policy_wheel_sha256"] = site.name
    return provenance


def stop_workers(workers):
    for sig, grace in ((signal.SIGINT, 4), (signal.SIGTERM, 2), (signal.SIGKILL, 2)):
        alive = [child for child in workers if child.poll() is None]
        if not alive:
            break
        for child in alive:
            try:
                os.killpg(child.pid, sig)
            except ProcessLookupError:
                pass
        until = time.monotonic() + grace
        while any(child.poll() is None for child in alive) and time.monotonic() < until:
            time.sleep(.04)


class DrivingWindow:
    def __init__(self, control):
        self.control = control
        self.process = self.log = self.ipc = None

    def closed(self):
        status = self.process.poll()
        if status not in (None, 0):
            tail = self.log.read_text(errors="replace").splitlines()[-8:]
            raise RuntimeError(f"view exited with status {status}. See {self.log}\n" + "\n".join(tail))
        return status == 0

    def close(self):
        if self.process is not None:
            stop_workers([self.process])
            self.process = None

    def attach(self, args, folder, ipc, env, rig_args, pace_args):
        write_json(self.control / "session.json", dict(ipc=str(ipc), run=str(folder), camera_model=args.camera_model))
        log = folder / "view.log"
        if self.process is None:
            self.log = log
            view_env = env.copy()
            if env.get("ROBOT_SIM_VIEW_DISPLAY"):
                view_env.update(DISPLAY=env["ROBOT_SIM_VIEW_DISPLAY"], GDK_BACKEND="x11")
                if env.get("ROBOT_SIM_VIEW_XAUTHORITY"):
                    view_env["XAUTHORITY"] = env["ROBOT_SIM_VIEW_XAUTHORITY"]
            command = ["/usr/bin/python3", HERE / "view.py", "--control", self.control, "--ipc", ipc, "--run", folder,
                       "--course", args.course, "--pipeline", args.pipeline, "--view", args.view,
                       "--max-speed", str(args.max_speed), "--grip", str(args.grip), *rig_args, *pace_args]
            if args.demo:
                command.append("--demo")
            with log.open("w") as output:
                self.process = subprocess.Popen(command, cwd=ROOT, env=view_env, stdout=output,
                                                stderr=subprocess.STDOUT, start_new_session=True)
        else:
            log.symlink_to(os.path.relpath(self.log, folder))

        deadline = time.monotonic() + 30
        while not (ipc / "view-ready").exists():
            if self.closed():
                return False
            if time.monotonic() >= deadline:
                raise RuntimeError(f"Timed out attaching the driving window. See {self.log}")
            time.sleep(.025)
        # GTK has closed the old display log and moved its command writer to this IPC.
        if self.ipc is not None:
            shutil.rmtree(self.ipc)
        self.ipc = ipc
        return True


@contextmanager
def driving_window():
    with tempfile.TemporaryDirectory(prefix="slash-manual-", dir="/dev/shm") as control:
        window = DrivingWindow(Path(control))
        try:
            yield window
        finally:
            window.close()


def launch(args, folder, ipc):
    """Run one session with its own driving window."""
    with driving_window() as window:
        return run_pipeline(args, folder.resolve(), ipc.resolve(), window)


def run_pipeline(args, folder, ipc, window):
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
                    odometry_backend="desktop-reference" if args.pipeline == "filtered" else None,
                    profile=args.camera_model, ros_namespace=namespace, ros_domain=env["ROS_DOMAIN_ID"])
    if args.pipeline == "filtered":
        metadata.update(record_policy_profile(folder, env))
    if detector:
        metadata["engine"] = json.loads(Path(str(engine) + ".json").read_text())
    (folder / "setup.json").write_text(json.dumps(metadata, indent=2) + "\n")
    children = {}
    pace_args = [] if args.pace_car else ["--no-pace-car"]
    rig_args = ["--camera-model", args.camera_model, "--cone-rows", args.cone_rows, "--odometry-mode", args.odometry_mode]

    def start(name, command):
        with (folder / (name + ".log")).open("w") as log:
            children[name] = subprocess.Popen(command, cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT,
                                              start_new_session=True)

    def check(name):
        code = children[name].poll()
        if code is not None:
            tail = (folder / (name + ".log")).read_text(errors="replace").splitlines()[-8:]
            raise RuntimeError(f"{name} exited with status {code}. See {folder}/{name}.log\n" + "\n".join(tail))

    def view_outcome():
        if window.closed():
            return "window closed"
        try:
            request = json.loads((ipc / "camera-request.json").read_bytes())
        except FileNotFoundError:
            return None
        next_run = next_camera_run(args, request)
        if (ipc / "camera.rgb").is_file():
            # The renderer closes the capture stream at a frame boundary. Keep the
            # detector alive until perception has processed the final queued frames.
            (ipc / "finish-run").touch()
            workers = ("renderer", "perception") if detector else ("renderer",)
            for name in workers:
                try:
                    status = children[name].wait(timeout=5)
                except subprocess.TimeoutExpired:
                    print(f"Timed out finishing {name}. See {folder}/{name}.log", flush=True)
                    break
                if status:
                    print(f"{name} exited with status {status} during camera change. See {folder}/{name}.log", flush=True)
        return next_run

    try:
        if not window.attach(args, folder, ipc, env, rig_args, pace_args):
            return "window closed"
        if detector:
            start("detector", [*ros, "ros2", "run", "rgbd_object_detector", "detector_node", "--ros-args",
                               "-r", f"__ns:={namespace}", "-r", "__node:=detector",
                               "-r", f"frames:={namespace}/camera/frames", "-p", f"engine_path:={engine}",
                               "-p", f"model_profile:={profile}", "-p", "use_sim_time:=false"])
            vio_env = (["bash", "-c", 'source "$1" && shift && exec "$@"', "bash", ROOT / "autonomy/odometry-env.sh"]
                       if args.pipeline == "filtered" else [])
            start("perception", [*vio_env, *ros, "python", HERE / "perceive.py", "--ipc", ipc, "--run", folder,
                                 "--namespace", namespace, "--pipeline", args.pipeline, "--camera-model", args.camera_model])
            deadline = time.monotonic() + 120
            while not (ipc / "sensor.sock").exists():
                if outcome := view_outcome():
                    return outcome
                check("detector")
                check("perception")
                if time.monotonic() > deadline:
                    raise RuntimeError("Timed out starting perception. Check perception.log and detector.log.")
                time.sleep(.05)
        start("renderer", [isaac / "python.sh", HERE / "render.py", "--ipc", ipc, "--run", folder,
                           "--course", args.course, *rig_args,
                           "--pipeline", args.pipeline, "--fps", str(args.fps),
                           "--frames", str(args.frames), *pace_args])
        deadline = time.monotonic() + 180
        startup = RendererStartup(folder / "renderer.log", ipc / "camera.rgb")
        while True:
            if outcome := view_outcome():
                return outcome
            if detector:
                check("detector")
            now = time.monotonic()
            renderer_status = children["renderer"].poll()
            startup.check(now, force=renderer_status is not None or now >= deadline)
            if (ipc / "render.done").exists() or renderer_status == 0:
                if children["renderer"].wait(timeout=60) != 0 or not (ipc / "render.done").exists():
                    check("renderer")
                    raise RuntimeError("Renderer ended before completing its recording")
                if detector and children["perception"].wait(timeout=20) != 0:
                    check("perception")
                # Allow the final available result a GUI tick before closing the window.
                time.sleep(.1)
                return "recording completed"
            if renderer_status is not None:
                check("renderer")
            # A clean perception exit follows EOF on the renderer socket. Let Kit
            # finish shutting down so a renderer failure reports its own traceback.
            if detector and children["perception"].poll() not in (None, 0):
                check("perception")
            if not startup.ready and now >= deadline:
                raise RuntimeError("Timed out waiting for the first camera frame. Check renderer.log.")
            time.sleep(.025)
    finally:
        (ipc / "stop").touch()
        stop_workers(children.values())


def check_pipeline(args):
    if args.view in PIPELINES and PIPELINES.index(args.view) > PIPELINES.index(args.pipeline):
        raise ValueError("the initial view must be available in the selected pipeline")
    if args.pipeline != "filtered" and args.odometry_mode != "off":
        raise ValueError("VO and VIO require the filtered pipeline")


def next_camera_run(args, request):
    """Carry the driver's active settings into a fresh run when they apply a camera change."""
    settings = vars(args).copy()
    for key, choices in (("camera_model", CAMERA_MODELS), ("cone_rows", CONE_ROWS),
                         ("view", VIEWS), ("odometry_mode", ODOMETRY_MODES)):
        if request[key] not in choices:
            raise ValueError(f"Invalid {key} in camera request")
        settings[key] = request[key]
    settings["course"] = course_id(request["course"])
    for key, limit in (("max_speed", MAX_SPEED_M_PER_S), ("grip", 1.)):
        value = request[key]
        if type(value) not in (int, float) or not 0 <= value <= limit:
            raise ValueError(f"Invalid {key} in camera request")
        settings[key] = value
    if type(request["pace_car"]) is not bool:
        raise ValueError("Invalid pace car setting in camera request")
    settings["pace_car"] = request["pace_car"]
    next_args = argparse.Namespace(**settings)
    check_pipeline(next_args)
    return next_args


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pipeline", choices=PIPELINES, default="filtered",
                        help="highest available sensor processing level")
    parser.add_argument("--view", choices=VIEWS, help="initial display (default: camera)")
    parser.add_argument("--course", type=course_id, default="technical-scaled", metavar="COURSE",
                        help=f"choose {', '.join(MANUAL_COURSES)} or random-<seed>")
    parser.add_argument("--camera-model", choices=CAMERA_MODELS, default="d455")
    parser.add_argument("--odometry-mode", choices=ODOMETRY_MODES,
                        help="initial odometry mode (default: vio for filtered, off otherwise)")
    parser.add_argument("--cone-rows", choices=CONE_ROWS, default="both")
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
    args.odometry_mode = args.odometry_mode or ("vio" if args.pipeline == "filtered" else "off")
    if args.frames is None:
        args.frames = 900 if args.demo else 0
    try:
        check_pipeline(args)
    except ValueError as error:
        parser.error(str(error))
    if not 1 <= args.fps <= 60 or args.frames < 0:
        parser.error("use 1–60 fps and a nonnegative frame count")
    if not 0 < args.max_speed <= MAX_SPEED_M_PER_S or not 0 <= args.grip <= 1:
        parser.error(f"use a positive max speed up to {MAX_SPEED_M_PER_S:g} m/s and a grip from 0 to 1")
    return args


def main():
    args = parse_args()
    with driving_window() as window:
        return drive(args, window)


def drive(args, window):
    runs = ROOT / ".local/runs"
    runs.mkdir(parents=True, exist_ok=True)
    print("Opening the local driving window. Isaac and the sensor pipeline take a moment to start.", flush=True)
    retried_startup = False
    while True:
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        folder = Path(tempfile.mkdtemp(prefix=f"manual-{stamp}-", dir=runs))
        print(f"Session logs: {folder}", flush=True)
        print(f"Driving course: {args.course}", flush=True)
        code = 0
        retry = False
        next_run = None
        try:
            ipc = Path(tempfile.mkdtemp(prefix="run-", dir=window.control))
            outcome = run_pipeline(args, folder, ipc, window)
            if isinstance(outcome, argparse.Namespace):
                next_run = outcome
                outcome = f"Camera changed from {args.camera_model} to {next_run.camera_model}"
        except DescriptorExhaustion as exc:
            outcome, code = str(exc), 1
            if not retried_startup:
                retry = True
                outcome += " Retrying once with fresh workers."
        except KeyboardInterrupt:
            outcome = "interrupted"
        except (KeyError, ValueError, TypeError, OSError, RuntimeError, subprocess.SubprocessError) as exc:
            outcome, code = str(exc), 1
        if next_run is None and not retry:
            window.close()  # Finish writing the last display log before scoring it.
        print(outcome, flush=True)
        report = summarize(folder, args.fps)
        report["session_end"] = outcome
        (folder / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
        print(f"Timing report: {folder / 'report.json'}", flush=True)
        if next_run is not None:
            args = next_run
            retried_startup = False
            continue
        if retry:
            retried_startup = True
            continue
        break
    if args.demo:
        needed = PIPELINES[:PIPELINES.index(args.pipeline) + 1]
        # A powered-down or unmapped desktop may let estimation run without painting.
        # The demo must exercise the driver's window as well as the sensor pipeline.
        displays = (*needed, "track", "external")
        visible = all(report["display"].get(view, {}).get("frames", 0) >= 2 for view in displays)
        display_matched = all(report["display"].get(view, {}).get("source_mismatches") == 0
                              for view in displays)
        cones_drawn = all(report["display"].get(view, {}).get("nonempty", 0) >= 2
                          for view in needed if view != "camera")
        matched = all(view in report["stage"] and report["stage"][view]["source_mismatches"] == 0
                      for view in needed)
        if outcome != "recording completed" or not (report["moving_demo_observed"] and visible and display_matched
                                                   and cones_drawn and matched):
            print("Demo incomplete. Check vehicle motion, drawn frames and visible cones in the timing report.", file=sys.stderr)
            code = 1
    return code


if __name__ == "__main__":
    raise SystemExit(main())
