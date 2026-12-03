#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Run the simulated Slash in closed loop with the pinned detector and stereo visual odometry."""
import argparse
from contextlib import ExitStack
from datetime import datetime, timezone
import gzip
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
import uuid

from _installed_policy import package_directory, policy_source
from classroom_handover import COURSE_NAME as HANDOVER, SURVEY_PATH as HANDOVER_SURVEY
from courses import SINGLE_ROW_COURSES, get_course, surface_path
from motion_filter import FILTER_VERSIONS
from pan_policy import PAN_RULES
from pan_servo import pan_enabled
from policy_parameters import PARAMETER_BYTES, PARAMS, PROFILE_ENV
from variable_s import BASELINE_REVISION, CONE_LAYOUTS, DESIGN_COURSES, DRIVE_COURSES, SHUTTLE, SURVEY, VARIABLE_S, course_archive, course_scene, drive_cone_layout, fixtures, start_pose
from evaluate import evaluate
from camera_setup import CAMERA_MODELS, MODELS, load_profile
from imu import DEFAULT_PROFILE, profile as load_imu_profile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent


def effective_vio_motion(args):
    """Only current VIO uses the configured motion screen by default."""
    if getattr(args, "vio_motion", None) is not None:
        return args.vio_motion
    if args.odometry == "vio" and getattr(args, "policy_version", "current") == "current":
        return PARAMS.modes.vio_motion
    return "raw"


def handling_arguments(args, folder):
    """Keep intervention timing and ground truth on the renderer side of the socket."""
    recover = getattr(args, "auto_recover", False)
    event = getattr(args, "handling_event", None)
    source = getattr(args, "handling_station_m", None)
    target = getattr(args, "handling_target_m", None)
    dropout = getattr(args, "test_vio_dropout_frame", None)
    low_hold = getattr(args, "handling_low_hold", False)
    low_height = getattr(args, "handling_low_height_m", None)
    slow_finish = getattr(args, "handling_slow_finish", False)
    if slow_finish and event != "slide":
        raise ValueError("a slow finish is supported on slide trials")
    if low_hold and event != "lift":
        raise ValueError("the low hold is part of a lift trial")
    if low_height is not None and (not low_hold or not 0. < low_height < .24):
        raise ValueError("a custom hover height requires a low hold and a height between 0 and 0.24 m")
    if not event and any(x is not None for x in (source, target, dropout)):
        raise ValueError("handling stations and test dropout require --handling-event")
    if not recover and not event:
        return [], []
    if (args.odometry != "vio" or args.camera_model == "generic" or
            effective_vio_motion(args) != "screened" or args.policy_version != "current"):
        raise ValueError("reposition experiments require the current policy, calibrated RGB-D and screened VIO")
    controller = ["--auto-recover"] if recover else []
    if not event:
        return controller, []
    controller.append("--record-detection-boxes")
    if args.course not in VARIABLE_S or args.plant != "limited":
        raise ValueError("the scripted handling fixture uses a surveyed S-bend and the limited plant")
    if event not in ("lift", "slide") or source is None or target is None or target == source:
        raise ValueError("choose a slide or lift with distinct source and target stations")
    for station in (source, target):
        start_pose(args.course, station, 0., 0.)
    if dropout is not None:
        if type(dropout) is not int or dropout <= 1 or dropout + 7 > args.frames:
            raise ValueError("the eight-capture VIO dropout must fit within the drive after the first capture")
        controller.extend(["--test-vio-dropout-frame", str(dropout)])
    renderer = ["--handling-event", event, "--handling-station-m", str(source),
                "--handling-target-m", str(target), "--handling-truth", str(Path(folder)/"handling-truth.jsonl")]
    if low_hold:
        renderer.append("--handling-low-hold")
        if low_height is not None:
            renderer.extend(["--handling-low-height-m", str(low_height)])
    if slow_finish:
        renderer.append("--handling-slow-finish")
    return controller, renderer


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


def detector_parameters():
    """Pass the driving profile's typed thresholds to the existing ROS node."""
    return [arg for key, value in PARAMS.detector._asdict().items()
            for arg in ("-p", f"{key}:={value}")]


def run(args, folder):
    controller_handling, renderer_handling = handling_arguments(args, folder)
    command_delay_ms = getattr(args, "command_delay_ms", PARAMS.modes.command_delay_ms)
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
    # Children and later replays must see the same bytes the runner loaded.
    snapshot = (folder / "policy_parameters.toml").resolve()
    snapshot.write_bytes(PARAMETER_BYTES)
    env[PROFILE_ENV] = str(snapshot)
    ns = "/autonomy_" + secrets.token_hex(5)
    cone_layout = drive_cone_layout(args.course, getattr(args, "cone_layout", None))
    scene = course_scene(args.course, cone_layout)
    variant = getattr(args, "policy_version", "current")
    offset_mode = getattr(args, "offset_mode", PARAMS.modes.offset_mode)
    pan_rule = getattr(args, "pan_rule", PARAMS.modes.pan_rule)
    moving_mount = pan_enabled(pan_rule, PARAMS.pan.search_cycles)
    vio_motion = effective_vio_motion(args)
    baseline = None
    if variant in ("original", "before-split", "before-unified"):
        baseline = gzip.decompress(SURVEY.with_name(f"policy-{variant}.py.gz").read_bytes())
    if baseline is not None:
        (folder/"original_policy.py").write_bytes(baseline)
    spawn = start_pose(args.course, getattr(args,"start_station_m",None), args.initial_y_m, math.radians(args.initial_yaw_deg), getattr(args,"mirror_course",False))
    sources = [*HERE.glob("*.py"), HERE/"odometry-env.sh", ROOT/"perception/adapter.py",
               ROOT/"perception/render_sign.py", ROOT/"perception/cone_track.py", ROOT/"perception/route_tf.py",
               scene, ROOT/"models/slash_campus.usda", ROOT/"models/blue_cone.usda"]
    if args.course in DESIGN_COURSES:
        sources.extend([SURVEY, surface_path("technical-scaled")])
        sources.extend([SURVEY.parent/"closed_loop.py", SURVEY.parent/"split_score.py",
                        SURVEY.parent/"stress_series/shuttle.py"])
        if cone_layout in ("missing", "smooth-outer", "seeded-regular"):
            sources.extend([course_scene(args.course), SURVEY.parent/"missing_layout.py",
                            SURVEY.parent/"missing_cones/manifest.json", Path(fixtures.__file__)])
        if cone_layout in ("smooth-outer", "seeded-regular"):
            sources.extend([course_scene(args.course, "missing"), SURVEY.parent/"smooth_outer.py"])
        if cone_layout == "seeded-regular":
            sources.append(SURVEY.parent/"seeded_regular.py")
        if args.course in fixtures.COURSES:
            base_placement = fixtures.original()[fixtures.COURSES[args.course][0]]["placements"]["stress"]
            sources.extend([Path(fixtures.__file__), SURVEY.parent/base_placement["scene"]])
    elif args.course == HANDOVER:
        sources.append(HANDOVER_SURVEY)
        if cone_layout == "paired":
            sources.append(course_scene(HANDOVER, "authored"))
    elif args.course != "bend":
        sources.append(surface_path(args.course))
        if args.course in SINGLE_ROW_COURSES:
            sources.append(SURVEY.parent/"closed_loop.py")
    if args.course not in DESIGN_COURSES and cone_layout == "missing":
        from courses import legacy_layout_manifest_path
        sources.extend([course_scene(args.course), legacy_layout_manifest_path()])
    camera_model = getattr(args, "camera_model", PARAMS.modes.camera_model)
    if camera_model != "generic":
        calibrated = load_profile(camera_model)
        sources += [MODELS/"camera_profiles.py", MODELS/"camera_rig.py", MODELS/"cameras/rigs.json",
                    MODELS/"cameras"/camera_model/"sensor.usda", MODELS/"cameras/housings"/(calibrated.metadata["housing"]+".usdc")]
    imu_profile = Path(args.imu_profile).resolve() if args.imu_profile else None
    if args.odometry == "vio":
        sources.append(DEFAULT_PROFILE)
    backend = getattr(args, "odometry_backend", "desktop-reference")
    use_ros = args.odometry != "off" and backend == "isaac-ros"
    generation = str(uuid.uuid4())
    settings = dict(vars(args), odometry_backend=backend, command_delay_ms=command_delay_ms, cone_layout=cone_layout,
                    camera_model=camera_model, pan_rule=pan_rule, pan_enabled=moving_mount, offset_mode=offset_mode,
                    policy_version=variant, auto_recover=getattr(args, "auto_recover", False))
    info = dict(settings=settings, ros_namespace=ns, ros_domain=int(env["ROS_DOMAIN_ID"]),
                robot_sim_commit=subprocess.check_output(["git","-C",ROOT,"rev-parse","HEAD"],text=True).strip(),
                source_sha256={str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in sources},
                isaac_version=version,engine=json.loads(Path(str(engine)+".json").read_text()))
    package = package_directory()
    info["source_sha256"].update({
        f"cone_policy/{source.name}": hashlib.sha256(source.read_bytes()).hexdigest()
        for source in package.glob("*.py")
    })
    info["policy_parameters_sha256"] = hashlib.sha256(PARAMETER_BYTES).hexdigest()
    info["effective_vio_motion"] = vio_motion if args.odometry=="vio" else "disabled"
    info["motion_filter_version"] = FILTER_VERSIONS[vio_motion] if args.odometry=="vio" else 0
    info["policy_sha256"] = hashlib.sha256(baseline if baseline is not None else policy_source().read_bytes()).hexdigest()
    info["spawn_base_xy_yaw"] = spawn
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
    ros_odometry_argv = []
    ros_config_id = None
    if use_ros:
        from ros_odometry import prepare_ros
        prefix = Path(args.ros_odometry_prefix).resolve()
        _, ros_config_id, ros_odometry_argv = prepare_ros(prefix, folder, ns, args.odometry, info.get("imu_profile"))
        info["ros_odometry_prefix"] = str(prefix)
        info["ros_odometry_configuration_id"] = ros_config_id
    info["camera_generation"] = generation
    info["estimator_backend"] = backend if args.odometry != "off" else "disabled"
    (folder/"setup.json").write_text(json.dumps(info,indent=2)+"\n")
    with (folder/"pins.log").open("w") as log:
        pins = [ROOT/"setup/verify_sources.py"]
        if getattr(args, "candidate_odometry", False):
            pins.extend(["--candidate-odometry-report",folder/"odometry-source.json"])
        subprocess.run(pins,stdout=log,stderr=subprocess.STDOUT,check=True)
    with tempfile.TemporaryDirectory(prefix="slash-drive-") as tmp, ExitStack() as stack:
        sock = Path(tmp)/"stereo.sock"
        def start(name, argv):
            log = stack.enter_context((folder/(name+".log")).open("w"))
            p = subprocess.Popen(argv, cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            stack.callback(stop,p)
            return p
        detector = start("detector", [*ros, "ros2", "run", "rgbd_object_detector", "detector_node", "--ros-args",
            "-r",f"__ns:={ns}","-r","__node:=detector","-r",f"frames:={ns}/camera/frames",
            "-p",f"engine_path:={engine}","-p",f"model_profile:={profile}","-p","use_sim_time:=false",
            *detector_parameters()])
        ros_odometry = start("ros-odometry",ros_odometry_argv) if use_ros else None
        odometry_env = ["bash","-c",'source "$1" && shift && exec "$@"',"bash", HERE/"odometry-env.sh"] if args.odometry != "off" and not use_ros else []
        controller = start("controller", [*odometry_env,
            *ros,"python",HERE/"drive.py","--socket",sock,"--namespace",ns,"--run",folder,"--frames",str(args.frames),
            "--speed-m-per-s",str(args.speed_m_per_s), "--adaptive" if args.adaptive else "--no-adaptive",
            "--odometry", args.odometry, "--odometry-backend", backend, "--camera-generation", generation,
            *(["--ros-configuration-id",ros_config_id] if use_ros else []), "--camera-model", camera_model, "--offset-mode", offset_mode,
            "--policy-version", variant, "--vio-motion",vio_motion,
            "--pan-rule",pan_rule,"--command-delay-ms",str(command_delay_ms),
            *([] if getattr(args, "auto_recover", False) else ["--no-auto-recover"]),
            *controller_handling,
            *(["--record-stereo"] if getattr(args, "record_stereo", False) else []),
            *(["--record-camera"] if args.record_camera else [])])
        deadline = time.monotonic()+args.timeout
        def check(p, label, completed=False):
            if p.poll() is not None and (not completed or p.returncode):
                raise RuntimeError(f"{label} exited with {p.returncode}, see {label}.log")
            if time.monotonic() > deadline:
                raise TimeoutError(f"run timed out waiting for {label}")
        while not sock.exists():
            if ros_odometry:
                check(ros_odometry,"ros-odometry")
            check(detector,"detector")
            check(controller,"controller")
            time.sleep(.1)
        renderer = start("renderer", [isaac/"python.sh",HERE/"render_drive.py","--socket",sock,"--course",args.course,"--cone-layout",cone_layout,
            *(["--mirror-course"] if getattr(args,"mirror_course",False) else []),
            "--plant",args.plant, "--camera-generation",generation, "--camera-model",camera_model, "--command-delay-ms",str(command_delay_ms), *renderer_handling,
            *(["--pan-enabled", "--pan-truth", folder/"pan-truth.jsonl"] if moving_mount else []),
            *(["--imu"] if args.odometry == "vio" else []),
            *(["--imu-profile",imu_profile] if imu_profile else []),
            "--frames",str(args.frames),"--fps",str(args.fps),"--initial-x-m",str(spawn[0]),
            "--initial-y-m",str(spawn[1]),"--initial-yaw-rad",str(spawn[2]),
            "--scene-output",folder/"drive.usda"])
        while renderer.poll() is None or controller.poll() is None:
            if ros_odometry:
                check(ros_odometry,"ros-odometry")
            check(detector,"detector")
            check(renderer,"renderer",completed=True)
            check(controller,"controller",completed=True)
            time.sleep(.15)
        check(renderer,"renderer",completed=True)
        check(controller,"controller",completed=True)
    return evaluate(folder, args.frames, args.fps, args.course)


def default_frames(course, fps, speed_m_per_s, adaptive, plant):
    if course == "bend":
        # Allow travel to the 5 m scoring point plus start-up and acceleration time.
        return math.ceil((5.0 / speed_m_per_s + 2.5) * fps)
    if course == HANDOVER:
        # The native classroom study budgets 18 s at its 1 m/s ceiling.
        return math.ceil(max(18., 1.1 * get_course(course).completion_station_m / speed_m_per_s + 4.) * fps)
    if course in SHUTTLE:
        distance = fixtures.shuttle_stations()[1][-1]
    elif course in DESIGN_COURSES:
        distance = course_archive(course)["geometry"]["rows"][0]["station_m"][-1]
    else:
        distance = get_course(course).length_m
    budget_speed = min(speed_m_per_s, 1.0) if adaptive else speed_m_per_s
    duration = (1.1 * distance + 1.) / budget_speed
    if plant == "limited":
        duration += speed_m_per_s / PARAMS.vehicle.accel_m_per_s2 + 3
    return math.ceil(duration * fps) + 1


def run_directory():
    parent = ROOT / ".local/runs"
    parent.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    return Path(tempfile.mkdtemp(prefix=f"autonomy-{stamp}-", dir=parent))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--cone-layout", choices=CONE_LAYOUTS,
                   help="default: paired on classroom-handover, authored on single-row courses, smooth-outer on double-turnarounds, missing elsewhere; "
                        "authored restores the original placement")
    p.add_argument("--course", choices=DRIVE_COURSES, default="bend")
    p.add_argument("--offset-mode", choices=("fixed","remembered"),
                   help="one-sided boundary offset rule (the original controller supports only fixed)")
    p.add_argument("--pan-rule", choices=PAN_RULES, default=PARAMS.modes.pan_rule,
                   help="normal camera pointing rule; shared no-path search is configured in [pan]")
    p.add_argument("--policy-version", choices=("current","before-unified","before-split","original"), default="current",
                   help="current policy or frozen controllers from before the unified search, before wide-gate recovery, or "+BASELINE_REVISION)
    p.add_argument("--start-station-m", type=float, help="rear-axle spawn station on a surveyed design course")
    p.add_argument("--mirror-course", action="store_true", help="reflect the split/rejoin course in world Y before placing the car")
    p.add_argument("--fps", type=int, default=PARAMS.modes.fps, help="simulation/control steps per second")
    p.add_argument("--command-delay-ms", type=float, default=PARAMS.modes.command_delay_ms,
                   help="fixed capture-to-command delay in simulated milliseconds (default zero)")
    p.add_argument("--speed-m-per-s", type=float, default=PARAMS.modes.cruise_speed_m_per_s, help="nominal cruise speed in m/s, capped for short targets and tight turns in both modes")
    p.add_argument("--adaptive", action=argparse.BooleanOptionalAction, default=PARAMS.modes.adaptive, help="adapt speed and pursuit lookahead to the observed path")
    p.add_argument("--auto-recover", action=argparse.BooleanOptionalAction, default=PARAMS.modes.auto_recover, help="enable experimental camera/IMU recovery after external repositioning")
    p.add_argument("--handling-event", choices=("slide", "lift"), help="move the stopped simulator vehicle during a scored recovery trial")
    p.add_argument("--handling-station-m", type=float, help="rear-axle station of the expected stop")
    p.add_argument("--handling-target-m", type=float, help="rear-axle station for placement after handling")
    p.add_argument("--handling-low-hold", action="store_true", help="pause 2 cm above the floor before final set-down in a lift trial")
    p.add_argument("--handling-low-height-m", type=float, help="override the suspended height in a low-hold trial (metres)")
    p.add_argument("--handling-slow-finish", action="store_true", help="finish a slide with a sustained slow hand movement")
    p.add_argument("--test-vio-dropout-frame", type=int, help="withhold eight native estimates beginning at this capture in a handling trial")
    p.add_argument("--camera-model", choices=CAMERA_MODELS, default=PARAMS.modes.camera_model)
    p.add_argument("--odometry", choices=("vo", "vio", "off"), default=PARAMS.modes.odometry,
                   help="stereo vision, stereo visual-inertial, or no ego-motion estimate")
    p.add_argument("--odometry-backend", choices=("desktop-reference","isaac-ros"), default="desktop-reference",
                   help="estimator implementation used for VO or VIO")
    p.add_argument("--candidate-odometry", action="store_true",
                   help="qualify a visual_odometry development checkout and record its source fingerprint")
    p.add_argument("--ros-odometry-prefix", default=str(ROOT/".local/odometry/ros"),
                   help="installed instrumented Isaac ROS estimator prefix")
    p.add_argument("--vio-motion", choices=FILTER_VERSIONS, help="VIO motion input: screened adds the direction check and masks the next capture after each native gravity initialization, screened-legacy uses the previous screen, raw bypasses screening")
    p.add_argument("--imu-profile", help="camera IMU profile JSON, used with --odometry vio")
    p.add_argument("--plant", choices=("ideal","limited"), default=PARAMS.modes.plant, help="select instantaneous or grip- and actuator-limited bicycle")
    p.add_argument("--frames", type=int, help="number of observations (default covers the selected course)")
    p.add_argument("--initial-y-m", type=float, help="base offset left from course center (default zero on new courses)")
    p.add_argument("--initial-yaw-deg", type=float, default=0., help="initial heading relative to course tangent")
    p.add_argument("--timeout", type=int, help="total wall-time budget in seconds (default grows with the number of frames)")
    p.add_argument("--record-camera", action="store_true", help="save camera samples at up to 6 Hz for playback")
    p.add_argument("--record-stereo", action="store_true", help="save every rectified mono8 pair for exact native VIO input replay")
    args = p.parse_args()
    if args.record_stereo and (args.camera_model == "generic" or args.odometry != "vio"):
        p.error("--record-stereo requires a calibrated camera and --odometry vio for image, IMU and calibration replay")
    if not math.isfinite(args.command_delay_ms * 1e6) or args.command_delay_ms < 0:
        p.error("--command-delay-ms must be nonnegative and finite in nanoseconds")
    if args.vio_motion and args.odometry != "vio":
        p.error("--vio-motion requires --odometry vio")
    if args.odometry == "vio":
        args.vio_motion = effective_vio_motion(args)
    if args.imu_profile and args.odometry != "vio":
        p.error("--imu-profile requires --odometry vio")
    if not 0 < args.speed_m_per_s <= PARAMS.vehicle.max_command_speed_m_per_s:
        p.error(f"speed must be positive and at most {PARAMS.vehicle.max_command_speed_m_per_s:g} m/s")
    if args.initial_y_m is None:
        args.initial_y_m = .14 if args.course == "bend" else 0.
    if args.offset_mode is None:
        args.offset_mode = "fixed" if args.policy_version == "original" else PARAMS.modes.offset_mode
    if args.policy_version == "original" and args.offset_mode != "fixed":
        p.error("the archived policy supports only fixed offset")
    try:
        drive_cone_layout(args.course, args.cone_layout)
        start_pose(args.course,args.start_station_m,args.initial_y_m,math.radians(args.initial_yaw_deg),args.mirror_course)
    except ValueError as exc:
        p.error(str(exc))
    if args.frames is None:
        args.frames = default_frames(args.course, args.fps, args.speed_m_per_s, args.adaptive, args.plant)
    if args.timeout is None:
        # Allow a minute to start Isaac and 80 ms per rendered stereo frame on long laps.
        args.timeout = max(240, 60 + math.ceil(.08 * args.frames))
    try:
        handling_arguments(args, ".")
    except ValueError as exc:
        p.error(str(exc))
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
