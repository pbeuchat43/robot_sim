# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import contextlib
import io
import importlib.util
import json
import math
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch

import tracks
from pace_car import PaceCar

# Autonomy also provides a run.py on the simulator's Python path.
spec = importlib.util.spec_from_file_location("manual_launcher", Path(__file__).with_name("run.py"))
run = importlib.util.module_from_spec(spec)
spec.loader.exec_module(run)


class TrackSelection(unittest.TestCase):
    def test_selector_and_view_capabilities(self):
        for course in (*tracks.MANUAL_COURSES, "random-0", "random-87329"):
            for view in ("camera", "track", "external"):
                args = run.parse_args(["--pipeline", "camera", "--view", view, "--course", course])
                self.assertEqual((args.course, args.view, args.camera_model), (course, view, "d455"))
        for option in (["--course", "random-../2"], ["--course", "random--8"],
                       ["--view", "filtered", "--pipeline", "raw"]):
            with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
                run.parse_args(option)

    def test_launcher_keeps_the_same_session_for_renderer_track_requests(self):
        sessions = []
        def switch(args, folder, ipc, window):
            sessions.append((args.course, folder, ipc))
            self.assertTrue(ipc.is_dir())
            (ipc / "course-request.json").write_text(json.dumps({"course":"random-822", "request_id":1, "reset_car_id":1}))
            return "window closed"

        with tempfile.TemporaryDirectory() as tmp, patch.object(run, "ROOT", Path(tmp)), \
             patch.object(run, "run_pipeline", side_effect=switch), patch.object(run, "parse_args", return_value=run.parse_args([])):
            with contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(run.main(), 0)
            self.assertEqual([s[0] for s in sessions], ["technical-scaled"])
            for _, folder, ipc in sessions:
                self.assertTrue((folder / "report.json").is_file())
                self.assertFalse(ipc.exists())

    def test_replacing_tracks_preserves_the_sensor_rig_and_starts_a_clean_vehicle_epoch(self):
        try:
            from pxr import Usd
        except ImportError:
            self.skipTest('requires OpenUSD')
        from render import COURSE_ROOT, Command, Driver, Pose, WallVehicle, make_scene, load_requested_course

        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            stage = Usd.Stage.CreateInMemory()
            name = 'circuit'
            start = tracks.scene_for_drive(name, folder)
            _, _, cameras = make_scene(stage, name, 'd455', scene_source=start, course_root=COURSE_ROOT)
            self.assertFalse(stage.GetPrimAtPath(COURSE_ROOT+'/Robot').IsActive())
            stamp = time.monotonic_ns()
            car = WallVehicle(stamp, Pose(3., 1., .1), pace=PaceCar(name))
            car.apply(stamp, Command(stamp, .4, .2, grip=.65, external_view=True, odometry_mode="off",
                                     autonomous=True, throttle_pressed=True, policy_deadline_ns=stamp+250_000_000))
            driver = Driver(car, folder)
            for k, next_name in enumerate(('random-608', 's-bend', 'random-91', 'random-608'), 1):
                request = dict(request_id=k, course=next_name, reset_car_id=k)
                (folder/'course-request.json').write_text(json.dumps(request))
                self.assertEqual(load_requested_course(stage, folder, folder, driver), dict(request, success=True))
                cones = stage.GetPrimAtPath(COURSE_ROOT+'/Cones').GetChildren()
                self.assertEqual(len(cones), len(tracks.get_track(next_name).cones))
                self.assertEqual(car.pose, Pose(0.,0.,0.))
                self.assertEqual(car.pace.course.name, next_name)
                self.assertEqual(car.pace.station_m, 2.)
                self.assertEqual(car.reset_car_id, k)
                self.assertEqual((car.command.grip, car.command.odometry_mode), (.65, 'off'))
                self.assertTrue(car.command.external_view)
                self.assertTrue(all(camera.GetFocalLengthAttr().Get() > 0. for camera in cameras))
                self.assertFalse(car.driver_wait_release)
                late = time.monotonic_ns()
                car.apply(late, Command(late, .8, .1, reset_car_id=k-1))
                self.assertEqual((car.command.reset_car_id, car.command.speed_m_per_s), (k, 0.))
            self.assertIsNone(load_requested_course(stage,folder,folder,driver))
            for name, reset_id in (('not-a-course',5), ('circuit',3)):
                (folder/'course-request.json').write_text(json.dumps(dict(request_id=5, course=name, reset_car_id=reset_id)))
                result = load_requested_course(stage,folder,folder,driver)
                self.assertFalse(result["success"])
                self.assertTrue(result["error"])
                self.assertEqual(car.pace.course.name, 'random-608')
                self.assertEqual(car.reset_car_id, 4)

    def test_seeded_laps_are_closed_driveable_and_reproducible(self):
        lengths = []
        for seed in range(20):
            name = f"random-{seed}"
            road = tracks.get_track(name)
            end = road.segments[-1]
            x, y, yaw = end.at(end.length)
            self.assertLess(math.hypot(x, y), 1e-8)
            self.assertAlmostEqual(math.cos(yaw), 1.)
            self.assertTrue(road.closed)
            self.assertGreaterEqual(road.segments[0].length, 2.)
            self.assertEqual(road.centerline[-1], road.centerline[0])
            self.assertLessEqual(max(abs(s.curvature) for s in road.segments), 1/1.6)
            lengths.append(road.length_m)
            for cone in road.cones:
                x, y, heading = road.pose(cone.station_m)
                normal = .60 if cone.side == 'left' else -.60
                self.assertAlmostEqual(cone.x, x - normal*math.sin(heading))
                self.assertAlmostEqual(cone.y, y + normal*math.cos(heading))
            tracks.get_track.cache_clear()
            self.assertEqual(road, tracks.get_track(name))
        self.assertEqual(len(set(lengths)), len(lengths))

    def test_independent_lane_sections_do_not_overlap(self):
        for seed in (0, 9, 24):
            road = tracks.get_track(f'random-{seed}')
            n = math.ceil(road.length_m / .1)
            ds = road.length_m / n
            points = [road.pose(i*ds)[:2] for i in range(n)]
            for i, a in enumerate(points):
                for j in range(i+1, n):
                    separation = min(j-i, n-j+i) * ds
                    if separation > 2. - ds:
                        self.assertGreater(math.dist(a, points[j]) - ds, 1.2)

    def test_pace_and_map_follow_one_survey(self):
        road = tracks.get_track("random-822")
        pace = PaceCar(road.name)
        pace.advance(35., 4., 5.)
        self.assertAlmostEqual(pace.pose.x, road.pose(pace.station_m)[0])
        self.assertAlmostEqual(pace.pose.y, road.pose(pace.station_m)[1])
        base = tracks.draw_track(road.name, None, (400,300))
        start = tracks.draw_track(road.name, (0.,0.,0.), base.size)
        east = tracks.draw_track(road.name, (0.,0.,math.pi), base.size)
        self.assertEqual(start.mode, 'RGB')
        self.assertNotEqual(base.tobytes(), start.tobytes())
        self.assertNotEqual(start.tobytes(), east.tobytes())

    def test_composed_scene_cones_match_survey(self):
        try:
            from pxr import Usd
        except ImportError:
            self.skipTest('requires OpenUSD')
        with tempfile.TemporaryDirectory() as tmp:
            road = tracks.get_track('random-608')
            scene = tracks.scene_for_drive(road.name, Path(tmp))
            stage = Usd.Stage.Open(str(scene))
            cones = {p.GetName(): p for p in stage.GetPrimAtPath('/World/Cones').GetChildren()}
            self.assertEqual(set(cones), {c.id for c in road.cones})
            for cone in road.cones:
                self.assertEqual(tuple(cones[cone.id].GetAttribute('xformOp:translate').Get()), (cone.x, cone.y, 0.))
            self.assertTrue(stage.GetPrimAtPath('/World/Robot/front_camera_mount'))
            self.assertTrue(stage.GetPrimAtPath('/World/Aggregate/Stone0'))
