#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Generate C1-like planar ranges from the Campus Slash and three surveyed fixtures in Isaac Sim 6.2."""
import argparse
import json
import math
import os
from pathlib import Path
import socket
import time
import traceback
import uuid

RAYS = 500
RANGE_MIN = 0.05
RANGE_MAX = 12.0
SCAN_TIME = 0.1
ANGLE_FIRST = math.pi  # Clockwise from above, in ROS x-forward/y-left coordinates.
ANGLE_STEP = -math.tau / RAYS
MOUNT = "/World/Robot/lidar_link"
SENSOR = MOUNT + "/C1PlanarScan"
ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT / "models/slash_campus.usda"
SCENARIO = ROOT / "scenarios/campus_c1_survey.usda"


def generate_scene(stage, output):
    from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics
    from isaacsim.sensors.experimental.physics import Raycast

    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    scene = UsdPhysics.Scene.Define(stage, "/World/Physics")
    PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim()).CreateTimeStepsPerSecondAttr(10)
    base = UsdGeom.Xform.Define(stage, "/World/Robot")
    if not MODEL.is_file() or not base.GetPrim().GetReferences().AddReference(str(MODEL)):
        raise RuntimeError(f"Cannot load robot model {MODEL}")
    mount = UsdGeom.Xform.Get(stage, MOUNT)
    if not mount:
        raise RuntimeError(f"Missing scan frame {MOUNT}")
    # Only physical geometry intersecting the scan plane can shadow this fixed,
    # level sensor. Exclude its optical housing, which wraps the ray origin.
    bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default"])
    scan_z = mount.ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()[2]
    for prim in Usd.PrimRange(base.GetPrim()):
        if prim.IsA(UsdGeom.Gprim) and not prim.GetPath().HasPrefix(MOUNT):
            span = bbox.ComputeWorldBound(prim).ComputeAlignedRange()
            if span.GetMin()[2] <= scan_z <= span.GetMax()[2]:
                UsdPhysics.CollisionAPI.Apply(prim)
    targets = "/World/Survey/"
    wall = UsdGeom.Cube.Define(stage, targets + "Wall")
    wall.CreateSizeAttr(1.0)
    wall.AddTranslateOp().Set(Gf.Vec3d(2.25, 0, .5))
    wall.AddScaleOp().Set(Gf.Vec3f(.10, 4.0, 1.0))
    wall.CreateDisplayColorAttr([(.61, .64, .66)])
    UsdPhysics.CollisionAPI.Apply(wall.GetPrim())
    for label, x, y, radius in (("LeftPost", 1.30, .50, .075), ("RightPost", 1.60, -.70, .10)):
        post = UsdGeom.Cylinder.Define(stage, targets + label)
        post.CreateRadiusAttr(radius)
        post.CreateHeightAttr(.70)
        post.CreateAxisAttr("Z")
        post.AddTranslateOp().Set(Gf.Vec3d(x, y, .35))
        post.CreateDisplayColorAttr([(.85, .23, .035)])
        UsdPhysics.CollisionAPI.Apply(post.GetPrim())
    floor = UsdGeom.Cube.Define(stage, "/World/Floor")
    floor.CreateSizeAttr(1)
    floor.AddTranslateOp().Set(Gf.Vec3d(0, 0, -.02))
    floor.AddScaleOp().Set(Gf.Vec3f(12, 12, .04))
    floor.CreateDisplayColorAttr([(.18, .21, .24)])
    UsdPhysics.CollisionAPI.Apply(floor.GetPrim())
    UsdLux.DomeLight.Define(stage, "/World/Light").CreateIntensityAttr(700)

    angles = [ANGLE_FIRST + i * ANGLE_STEP for i in range(RAYS)]
    Raycast.create(
        SENSOR, min_range=RANGE_MIN, max_range=RANGE_MAX,
        ray_origins=[(0, 0, 0)] * RAYS,
        ray_directions=[(math.cos(angle), math.sin(angle), 0) for angle in angles],
        ray_time_offsets=[i * SCAN_TIME / RAYS for i in range(RAYS)],
        output_frame="WORLD",
    )
    # Copy the authored /World opinions only. Keep Kit viewport settings out of
    # the source asset, and reference the robot without duplicating its CAD.
    compact = Sdf.Layer.CreateAnonymous()
    Sdf.CopySpec(stage.GetRootLayer(), "/World", compact, "/World")
    compact.defaultPrim = "World"
    compact.pseudoRoot.SetInfo("metersPerUnit", 1.0)
    compact.pseudoRoot.SetInfo("upAxis", "Z")
    compact.GetPrimAtPath("/World/Robot").referenceList.explicitItems = [
        Sdf.Reference(os.path.relpath(MODEL, output.resolve().parent))
    ]
    if not compact.Export(str(output)):
        raise RuntimeError(f"Could not write survey {output}")


def sensor_config(stage):
    from pxr import Gf, Usd, UsdGeom

    def pose(matrix):
        rotation = matrix.ExtractRotationQuat().GetNormalized()
        return list(matrix.ExtractTranslation()), [*rotation.GetImaginary(), rotation.GetReal()]

    base = UsdGeom.Xform.Get(stage, "/World/Robot")
    mount = UsdGeom.Xform.Get(stage, MOUNT)
    sensor = stage.GetPrimAtPath(SENSOR)
    if not (base and mount and sensor):
        raise RuntimeError(f"Survey is missing robot, mount or sensor at {SENSOR}")
    base_world = base.ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    mount_world = mount.ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    lidar_xyz, lidar_xyzw = pose(mount_world * base_world.GetInverse())
    base_xyz, base_xyzw = pose(base_world)
    poses = dict(lidar_xyz_in_base_m=lidar_xyz, lidar_xyzw_in_base=lidar_xyzw,
                 base_xyz_in_world_m=base_xyz, base_xyzw_in_world=base_xyzw)

    matrix = UsdGeom.Xformable(sensor).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    # Static scene: transform the authored beam pattern once. Every individual
    # query below still goes through the live PhysX scene and all of its colliders.
    beams = [
        (round(offset * 1e9), tuple(matrix.Transform(Gf.Vec3d(origin))),
         tuple(matrix.TransformDir(Gf.Vec3d(direction)).GetNormalized()))
        for offset, origin, direction in zip(
            sensor.GetAttribute("rayTimeOffsets").Get(),
            sensor.GetAttribute("rayOrigins").Get(),
            sensor.GetAttribute("rayDirections").Get(), strict=True)
    ]
    if len(beams) != RAYS:
        raise RuntimeError(f"Expected {RAYS} authored beams but found {len(beams)}")
    return poses, beams


def sleep_until(deadline_ns):
    remaining = deadline_ns - time.monotonic_ns()
    if remaining > 0:
        time.sleep(remaining * 1e-9)


def capture(query, beams):
    # ROS LaserScan's header is the first physical query's host acquisition time.
    # The 200 us per-ray field is the nominal cadence. Kernel scheduling jitter
    # and actual elapsed scan duration are recorded separately in each packet.
    ranges = []
    first_ns = time.monotonic_ns()
    last_ns = first_ns
    max_late_ns = 0
    for offset_ns, origin, direction in beams:
        if offset_ns:
            sleep_until(first_ns + offset_ns)
            last_ns = time.monotonic_ns()
            max_late_ns = max(max_late_ns, last_ns - first_ns - offset_ns)
        hit = query.raycast_closest(origin, direction, RANGE_MAX)
        distance = hit["distance"] if hit["hit"] else None
        ranges.append(float(distance) if distance is not None and RANGE_MIN <= distance <= RANGE_MAX else None)
    return dict(acquisition_ns=first_ns, last_firing_ns=last_ns,
                max_firing_lateness_ns=max_late_ns, ranges=ranges)


def connect_bridge(path, timeout):
    deadline = time.monotonic() + timeout
    while True:
        peer = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            peer.settimeout(max(.001, deadline - time.monotonic()))
            peer.connect(str(path))
            peer.settimeout(timeout)
            return peer
        except (FileNotFoundError, ConnectionRefusedError) as error:
            peer.close()
            if time.monotonic() >= deadline:
                raise TimeoutError(f"No lidar bridge listening on {path} after {timeout} s") from error
            time.sleep(min(.1, max(0, deadline - time.monotonic())))
        except BaseException:
            peer.close()
            raise


def main(args, app):
    import omni.timeline
    import omni.usd
    from isaacsim.core.simulation_manager import SimulationManager
    from omni.physx import get_physx_scene_query_interface

    context = omni.usd.get_context()
    if args.generate_scene:
        generate_scene(context.get_stage(), args.generate_scene)
        return
    if not context.open_stage(str(SCENARIO)):
        raise RuntimeError(f"Could not open {SCENARIO}")
    stage = context.get_stage()
    poses, beams = sensor_config(stage)
    if not stage.Flatten().Export(str(args.scene_output)):
        raise RuntimeError(f"Could not write scene snapshot {args.scene_output}")
    app.update()
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    SimulationManager.initialize_physics()
    # All bodies are static. Populate the query scene once before acquisition
    # so a Kit physics update between revolutions cannot delay the next firing.
    SimulationManager.step()
    query = get_physx_scene_query_interface()
    try:
        with connect_bridge(args.socket, args.socket_timeout) as peer:
            header = dict(**poses, generation=str(uuid.uuid4()), frame_id="lidar_link",
                          boot_id=Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
                          angle_min=ANGLE_FIRST, angle_increment=ANGLE_STEP, scan_time=SCAN_TIME,
                          range_min=RANGE_MIN, range_max=RANGE_MAX, time_increment=SCAN_TIME / RAYS,
                          backend="omni.physx.scene_query.raycast_closest")
            for sequence in range(1, args.scans + 1):
                reading = capture(query, beams)
                packet = dict(header, sequence=sequence, **reading)
                try:
                    peer.sendall((json.dumps(packet, allow_nan=False, separators=(",", ":")) + "\n").encode())
                except (BrokenPipeError, ConnectionResetError):
                    break
                if sequence == 1 or args.inspect:
                    hits = sum(value is not None for value in reading["ranges"])
                    print(f"Revolution {sequence}: {hits} returns from {len(beams)} PhysX queries; "
                          f"last firing at {(reading['last_firing_ns'] - reading['acquisition_ns']) / 1e6:.2f} ms",
                          flush=True)
                sleep_until(reading["acquisition_ns"] + round(SCAN_TIME * 1e9))
    finally:
        timeline.stop()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--socket", type=Path, help="Unix socket of the ROS publisher")
    mode.add_argument("--generate-scene", type=Path, metavar="PATH",
                      help="write the compact replayable USD scene and exit")
    parser.add_argument("--scene-output", type=Path, help="self-contained snapshot of the published scene")
    parser.add_argument("--socket-timeout", type=float, default=30,
                        help="maximum seconds to wait for the bridge or a stalled send (default 30)")
    parser.add_argument("--scans", type=int, default=12)
    parser.add_argument("--inspect", action="store_true", help="report the number of hits and actual duration of every sweep")
    args = parser.parse_args()
    if args.socket and not args.scene_output:
        parser.error("--scene-output is required with --socket")
    if args.generate_scene and args.scene_output:
        parser.error("--scene-output applies only to a live capture")
    if args.scans < 1 or not 0 < args.socket_timeout <= 3600:
        parser.error("require scans >= 1 and 0 < socket-timeout <= 3600 s")
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": True, "multi_gpu": False, "disable_viewport_updates": True})
    try:
        main(args, app)
    except BaseException:
        traceback.print_exc()
        app.close(exit_code=1)
        raise
    app.close()
