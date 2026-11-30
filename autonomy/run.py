#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Run the simulated Slash in closed loop with the pinned detector and stereo visual odometry."""
import argparse
from contextlib import ExitStack
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import secrets
import signal
import subprocess
import sys
import tempfile
import time

from courses import COURSE_NAMES, get_course, surface_path
from evaluate import evaluate
from camera_setup import CAMERA_MODELS, MODELS, load_profile
from imu import DEFAULT_PROFILE, profile as load_imu_profile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent


def stop(process):
    if process.poll() is None:
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
            try:
                os.killpg(process.pid, sig)
                process.wait(timeout=5)
                return
            except ProcessLookupError:
                return
            except subprocess.TimeoutExpired:
                continue


def run(args, folder):
    command_delay_ms = getattr(args, "command_delay_ms", 0.)
    if not math.isfinite(command_delay_ms * 1e6) or command_delay_ms < 0:
        raise ValueError("command delay must be nonnegative and finite in nanoseconds")
    isaac = Path(os.environ.get("ISAAC_SIM_ROOT", ROOT / ".local/isaac-sim-6.2.0")).resolve()
    profile = ROOT.parent / "rgbd_object_detector/models/cones.json"
    engine = ROOT / ".local/models/cones.engine"
    version = (isaac/"VERSION").read_text().strip()
    if version.split("+")[0].split("-")[0] != "6.2.0" or not engine.is_file():
        raise RuntimeError("Isaac Sim 6.2 and the workstation cone engine are required")
    ros = [ROOT.parent/"rgbd_camera/tools/with_local_frames.sh", ROOT/"setup/with-detector.sh"]
    env = os.environ.copy()
    for name in ("ROS_LOCALHOST_ONLY", "ROS_STATIC_PEERS", "ROS_DISCOVERY_SERVER"):
        env.pop(name,None)
    env.update(ROS_DOMAIN_ID=env.get("ROS_DOMAIN_ID",str(20+secrets.randbelow(70))),
               ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",ROS_LOG_DIR=str(folder/"ros"),
               ISAAC_SIM_ROOT=str(isaac),OPENBLAS_NUM_THREADS="1",OMP_NUM_THREADS="1")
    ns = "/autonomy_" + secrets.token_hex(5)
    scene = ROOT/"scenarios/blue_cone_track.usda" if args.course == "bend" else get_course(args.course).scene_path
    sources = [*HERE.glob("*.py"), HERE/"odometry-env.sh", ROOT/"perception/adapter.py",
               ROOT/"perception/render_sign.py", ROOT/"perception/cone_track.py", ROOT/"perception/route_tf.py",
               scene, ROOT/"models/slash_campus.usda", ROOT/"models/blue_cone.usda"]
    if args.course != "bend":
        sources.append(surface_path(args.course))
    camera_model = getattr(args, "camera_model", "generic")
    if camera_model != "generic":
        calibrated = load_profile(camera_model)
        sources += [MODELS/"camera_profiles.py", MODELS/"camera_rig.py", MODELS/"cameras/rigs.json",
                    MODELS/"cameras"/camera_model/"sensor.usda", MODELS/"cameras/housings"/(calibrated.metadata["housing"]+".usdc")]
    imu_profile = Path(args.imu_profile).resolve() if args.imu_profile else None
    if args.odometry == "vio":
        sources.append(DEFAULT_PROFILE)
    info = dict(settings=dict(vars(args), command_delay_ms=command_delay_ms),ros_namespace=ns,ros_domain=int(env["ROS_DOMAIN_ID"]),
                robot_sim_commit=subprocess.check_output(["git","-C",ROOT,"rev-parse","HEAD"],text=True).strip(),
                source_sha256={str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in sources},
                isaac_version=version,engine=json.loads(Path(str(engine)+".json").read_text()))
    if args.odometry == "vio":
        effective = load_imu_profile(imu_profile, camera_model)
        if effective["rate_hz"] < args.fps or any(effective[key] <= 0 for key in (
                "gyro_noise_density","gyro_random_walk","accel_noise_density","accel_random_walk")):
            raise ValueError("VIO needs at least one IMU tick per stereo pair and positive native IMU noise parameters")
        info["imu_profile"] = effective
        info["effective_imu_profile_sha256"] = hashlib.sha256(json.dumps(effective,sort_keys=True).encode()).hexdigest()
        info["imu_profile_sha256"] = hashlib.sha256((imu_profile or DEFAULT_PROFILE).read_bytes()).hexdigest()
        if camera_model != "generic":
            native = calibrated.imu
            overrides = json.loads(imu_profile.read_text()) if imu_profile else {}
            info["imu_parameter_sources"] = {key: ("user_override" if key in overrides else
                "camera_profile" if native.get(key) is not None else "simulator_default") for key in effective}
    (folder/"setup.json").write_text(json.dumps(info,indent=2)+"\n")
    with (folder/"pins.log").open("w") as log:
        subprocess.run([ROOT/"setup/verify_sources.py"],stdout=log,check=True)
    with tempfile.TemporaryDirectory(prefix="slash-drive-") as tmp, ExitStack() as stack:
        sock = Path(tmp)/"stereo.sock"
        def start(name, argv):
            log = stack.enter_context((folder/(name+".log")).open("w"))
            p = subprocess.Popen(argv, cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            stack.callback(stop,p)
            return p
        detector = start("detector", [*ros, "ros2", "run", "rgbd_object_detector", "detector_node", "--ros-args",
            "-r",f"__ns:={ns}","-r","__node:=detector","-r",f"frames:={ns}/camera/frames",
            "-p",f"engine_path:={engine}","-p",f"model_profile:={profile}","-p","use_sim_time:=false"])
        odometry_env = ["bash","-c",'source "$1" && shift && exec "$@"',"bash", HERE/"odometry-env.sh"] if args.odometry != "off" else []
        controller = start("controller", [*odometry_env,
            *ros,"python",HERE/"drive.py","--socket",sock,"--namespace",ns,"--run",folder,"--frames",str(args.frames),
            "--speed-m-s",str(args.speed_m_s), *(["--adaptive"] if args.adaptive else []),
            "--odometry", args.odometry, "--camera-model", camera_model,
            *(["--record-camera"] if args.record_camera else [])])
        deadline = time.monotonic()+args.timeout
        def check(p, label, completed=False):
            if p.poll() is not None and (not completed or p.returncode):
                raise RuntimeError(f"{label} exited with {p.returncode}, see {label}.log")
            if time.monotonic() > deadline:
                raise TimeoutError(f"run timed out waiting for {label}")
        while not sock.exists():
            check(detector,"detector")
            check(controller,"controller")
            time.sleep(.1)
        renderer = start("renderer", [isaac/"python.sh",HERE/"render_drive.py","--socket",sock,"--course",args.course,
            "--plant",args.plant, "--camera-model",camera_model, "--command-delay-ms",str(command_delay_ms),
            *(["--imu"] if args.odometry == "vio" else []),
            *(["--imu-profile",imu_profile] if imu_profile else []),
            "--frames",str(args.frames),"--fps",str(args.fps),"--initial-y-m",str(args.initial_y_m),
            "--initial-yaw-rad",str(math.radians(args.initial_yaw_deg)),
            "--scene-output",folder/"drive.usda"])
        while renderer.poll() is None or controller.poll() is None:
            check(detector,"detector")
            check(renderer,"renderer",completed=True)
            check(controller,"controller",completed=True)
            time.sleep(.15)
        check(renderer,"renderer",completed=True)
        check(controller,"controller",completed=True)
    return evaluate(folder, args.frames, args.fps, args.course)


def default_frames(course, fps, speed_m_s, adaptive, plant):
    if course == "bend":
        return 150
    distance = get_course(course).length_m
    budget_speed = min(speed_m_s, 1.0) if adaptive else speed_m_s
    duration = (1.1 * distance + 1.) / budget_speed
    if plant == "limited":
        duration += speed_m_s / 2.5 + 3
    return math.ceil(duration * fps) + 1


def run_directory():
    parent = ROOT / ".local/runs"
    parent.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    return Path(tempfile.mkdtemp(prefix=f"autonomy-{stamp}-", dir=parent))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--course", choices=COURSE_NAMES, default="bend")
    p.add_argument("--fps", type=int, default=12, help="simulation/control steps per second")
    p.add_argument("--command-delay-ms", type=float, default=0.,
                   help="fixed capture-to-command delay in simulated milliseconds (default zero)")
    p.add_argument("--speed-m-s", type=float, default=.5, help="fixed speed or adaptive cruise ceiling in m/s")
    p.add_argument("--adaptive", action="store_true", help="adapt speed and pursuit lookahead to the observed path")
    p.add_argument("--camera-model", choices=CAMERA_MODELS, default="generic")
    p.add_argument("--odometry", choices=("vo", "vio", "off"), default="vo",
                   help="stereo vision, stereo visual-inertial, or no ego-motion estimate")
    p.add_argument("--imu-profile", help="camera IMU profile JSON, used with --odometry vio")
    p.add_argument("--plant", choices=("ideal","limited"), default="ideal", help="select instantaneous or grip- and actuator-limited bicycle")
    p.add_argument("--frames", type=int, help="number of observations (default covers the selected course)")
    p.add_argument("--initial-y-m", type=float, help="base offset left from course center (default zero on new courses)")
    p.add_argument("--initial-yaw-deg", type=float, default=0., help="initial heading relative to course tangent")
    p.add_argument("--timeout", type=int, help="total wall-time budget in seconds (default grows with the number of frames)")
    p.add_argument("--record-camera", action="store_true", help="save camera samples at up to 6 Hz for playback")
    args = p.parse_args()
    if not math.isfinite(args.command_delay_ms * 1e6) or args.command_delay_ms < 0:
        p.error("--command-delay-ms must be nonnegative and finite in nanoseconds")
    if args.imu_profile and args.odometry != "vio":
        p.error("--imu-profile requires --odometry vio")
    if not 0 < args.speed_m_s <= 10:
        p.error("speed must be greater than zero and at most 10 m/s")
    if args.initial_y_m is None:
        args.initial_y_m = .14 if args.course == "bend" else 0.
    if args.frames is None:
        args.frames = default_frames(args.course, args.fps, args.speed_m_s, args.adaptive, args.plant)
    if args.timeout is None:
        # Allow a minute to start Isaac and 80 ms per rendered stereo frame on long laps.
        args.timeout = max(240, 60 + math.ceil(.08 * args.frames))
    if not 1 <= args.fps <= 60 or args.frames < 2 or args.timeout < 1 or not all(map(math.isfinite,
            (args.initial_y_m,args.initial_yaw_deg))):
        p.error("need 1..60 fps, at least two frames, positive timeout and finite initial pose")
    folder = run_directory()
    print(f"Run directory: {folder}",flush=True)
    try:
        verdict = run(args,folder)
        print(json.dumps(verdict,indent=2))
        return 0 if verdict["passed"] else 1
    except Exception as exc:
        (folder/"verification.json").write_text(json.dumps(dict(passed=False,error=str(exc)),indent=2)+"\n")
        print(exc,file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
