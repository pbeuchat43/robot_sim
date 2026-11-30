# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Check course continuity, actual boundary spacing, seam closure and portable Isaac assets."""
import math
from pathlib import Path
import tempfile
import unittest

from courses import SEEDS, get_course

try:
    from pxr import Gf, Usd, UsdGeom
except ImportError:
    Usd = None


class CourseSurveys(unittest.TestCase):
    def test_missing_layout_removes_whole_instances_and_keeps_original_ids(self):
        import courses
        import re
        for name in courses.COURSE_NAMES:
            with self.subTest(course=name):
                ids = set(courses.legacy_missing_cones(name))
                self.assertTrue(ids)
                overlay = courses.course_scene_path(name, "missing").read_text()
                self.assertEqual(ids, set(re.findall(r'over "(\w+)" \(active = false\)', overlay)))
                if name == "bend":
                    continue
                base, missing = get_course(name), get_course(name, "missing")
                self.assertEqual(missing.cones, tuple(c for c in base.cones if c.id not in ids))
                self.assertEqual(base.centerline, missing.centerline)
                for side in ("left", "right"):
                    row = [c for c in base.cones if c.side == side]
                    omitted = [i for i,c in enumerate(row) if c.id in ids]
                    self.assertTrue(omitted)
                    self.assertTrue(all(5 <= b-a <= 10 for a,b in zip(omitted, omitted[1:])))
                    if base.closed:
                        self.assertTrue(5 <= omitted[0]+len(row)-omitted[-1] <= 10)
                    else:
                        self.assertGreater(omitted[0], 0)
                        self.assertLess(omitted[-1], len(row)-1)

    def test_centerline_start_finish_curvature_and_sampling(self):
        s_bend = get_course("s-bend")
        circuit = get_course("circuit")
        self.assertFalse(s_bend.closed)
        self.assertTrue(circuit.closed)
        for course in map(get_course, SEEDS):
            self.assertEqual(course.pose(0), (0,0,0))
            self.assertEqual(course.centerline[0], (0,0))
            segments = course.segments
            for a,b in zip(segments, segments[1:]):
                self.assertLess(math.dist(a.at(a.length), (b.x,b.y,b.yaw)), 1e-10)
            self.assertTrue(all(math.dist(a,b) <= .025001 for a,b in zip(course.centerline, course.centerline[1:])))
        self.assertLess(s_bend.completion_station_m, s_bend.length_m-3)
        self.assertGreater(s_bend.completion_station_m, sum(s.length for s in s_bend.segments[:-1]))
        self.assertAlmostEqual(s_bend.pose(s_bend.completion_station_m)[2], math.radians(-37))
        self.assertEqual([math.copysign(1,s.curvature) for s in s_bend.segments if s.curvature], [1,-1])
        self.assertEqual(circuit.centerline[-1], circuit.centerline[0])
        x,y,a = circuit.segments[-1].at(circuit.segments[-1].length)
        self.assertLess(math.hypot(x,y), 1e-10)
        self.assertAlmostEqual(a, 2*math.pi)
        self.assertEqual(circuit.completion_station_m, circuit.length_m)
        radii = {round(abs(1/s.curvature),2) for s in circuit.segments if s.curvature}
        self.assertEqual(radii, {2.1,2.45,3.2,3.55})

    def test_independent_boundary_stations_and_metric_seam_gaps(self):
        for name in SEEDS:
            course = get_course(name)
            sides = []
            for side, offset in (("left", .6),("right", -.6)):
                group = [p for p in course.cones if p.side==side]
                sides.append(group)
                boundary_length = sum(s.length * (1-offset*s.curvature) for s in course.segments)
                gaps = [b.boundary_station_m-a.boundary_station_m for a,b in zip(group,group[1:])]
                if course.closed:
                    gaps.append(group[0].boundary_station_m + boundary_length - group[-1].boundary_station_m)
                self.assertGreaterEqual(min(gaps), .5)
                self.assertLessEqual(max(gaps), 1.)
                self.assertGreater(max(gaps)-min(gaps), .35)
                for cone in group:
                    x,y,yaw = course.pose(cone.station_m)
                    self.assertLess(math.dist((x-offset*math.sin(yaw), y+offset*math.cos(yaw)), (cone.x,cone.y)),1e-9)
            self.assertNotEqual(len(sides[0]),len(sides[1]))
            self.assertNotEqual(sides[0][0].boundary_station_m,sides[1][0].boundary_station_m)
            self.assertEqual(len(set(p.id for p in course.cones)),len(course.cones))

    def test_technical_circuit_closure_and_turns(self):
        from plant import WHEELBASE_M
        course = get_course("technical")
        self.assertTrue(course.closed)
        self.assertEqual(course.length_m, course.completion_station_m)
        self.assertEqual(course.centerline[0], course.centerline[-1])
        last = course.segments[-1]
        self.assertLess(math.dist(last.at(last.length), (0.,0.,math.tau)), 1e-10)
        bends = [p for p in course.segments if p.curvature]
        turns = [p.curvature*p.length for p in bends]
        self.assertTrue(any(abs(turn-math.pi)<1e-10 for turn in turns))
        self.assertTrue(any(abs(turn+math.pi)<1e-10 for turn in turns))
        self.assertGreaterEqual(max(abs(1/p.curvature) for p in bends), 3.)
        radius = min(abs(1/p.curvature) for p in bends)
        self.assertLess(radius, 1.25)
        # The survey follows the axle midpoint. The rear axle tracks the smaller circle.
        rear_radius = math.sqrt(radius**2-(WHEELBASE_M/2)**2)
        self.assertLess(math.atan(WHEELBASE_M/rear_radius), .55)

    def test_closed_lanes_do_not_overlap(self):
        for name in ("circuit", "technical", "technical-scaled"):
            course = get_course(name)
            # Any unsampled pair has representatives at most one sample spacing
            # closer in station and one spacing farther apart in Euclidean distance.
            count = math.ceil(course.length_m/.10)
            ds = course.length_m/count
            points = [course.pose(i*ds)[:2] for i in range(count)]
            for i in range(count):
                for j in range(i+1,count):
                    separation = min(j-i, count-(j-i))*ds
                    if separation > 2.-ds:
                        self.assertGreater(math.dist(points[i],points[j])-ds, 1.2)

    def test_scaled_centerline_preserves_shape_and_yaw(self):
        original = get_course("technical")
        scaled = get_course("technical-scaled")
        self.assertTrue(scaled.closed)
        self.assertEqual(scaled.completion_station_m, scaled.length_m)
        self.assertAlmostEqual(scaled.length_m, 1.75*original.length_m)
        self.assertEqual(len(scaled.segments), len(original.segments))
        self.assertAlmostEqual(min(abs(1/s.curvature) for s in scaled.segments if s.curvature), 1.855)
        for small, large in zip(original.segments, scaled.segments):
            for fraction in (0., .5, 1.):
                x, y, angle = small.at(fraction*small.length)
                expected = (1.75*x, 1.75*y, angle)
                self.assertLess(math.dist(expected, large.at(fraction*large.length)), 1e-10)


@unittest.skipUnless(Usd, "requires OpenUSD")
class CourseAssets(unittest.TestCase):
    def test_portable_surveys_camera_and_floor(self):
        import render_drive as drive
        for name in SEEDS:
            course = get_course(name)
            stage = Usd.Stage.Open(str(course.scene_path))
            self.assertFalse(stage.GetCompositionErrors())
            self.assertEqual(stage.GetRootLayer().customLayerData["courseName"], name)
            self.assertEqual(UsdGeom.GetStageMetersPerUnit(stage), 1)
            self.assertTrue(UsdGeom.Camera.Get(stage, drive.CAMERA))
            cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default"])
            floors = [cache.ComputeWorldBound(stage.GetPrimAtPath(path)).ComputeAlignedRange()
                      for path in ("/World/Aggregate", "/World/Floor")]
            frustum = UsdGeom.Camera.Get(stage, "/World/Overview").GetCamera().frustum
            for cone in course.cones:
                prim = stage.GetPrimAtPath("/World/Cones/" + cone.id)
                self.assertTrue(prim.IsInstance())
                self.assertEqual(prim.GetMetadata("references").GetAppliedItems()[0].assetPath, "../models/blue_cone.usda")
                self.assertAlmostEqual(prim.GetAttribute("survey:boundaryStationM").Get(), cone.boundary_station_m)
                xyz = UsdGeom.Xformable(prim).GetLocalTransformation().ExtractTranslation()
                self.assertLess(math.dist(xyz, (cone.x,cone.y,0)), 1e-9)
                self.assertTrue(frustum.Intersects(Gf.Vec3d(cone.x,cone.y,.08)))
                for axis, coord in enumerate((cone.x,cone.y)):
                    for floor in floors:
                        self.assertLess(floor.GetMin()[axis],coord-3.9)
                        self.assertGreater(floor.GetMax()[axis],coord+3.9)
            self.assertTrue(all(not Path(asset).is_absolute() for asset in stage.GetRootLayer().GetExternalReferences()))
            run = Usd.Stage.CreateInMemory()
            shift, rotate, _ = drive.make_scene(run, name)
            with tempfile.TemporaryDirectory() as d:
                path = Path(d)/"driven.usda"
                drive.save_replay(run,shift,rotate,[drive.Pose(0,0,0),drive.Pose(.1,.02,.03)],12,path,name)
                replay = Usd.Stage.Open(str(path))
                self.assertFalse(replay.GetCompositionErrors())
                self.assertEqual(len(replay.GetPrimAtPath("/World/Cones").GetChildren()),len(course.cones))
                self.assertTrue(replay.GetPrimAtPath("/World/Aggregate/Stone3"))


if __name__ == "__main__":
    unittest.main()
