"""Handling-fixture kinematics, trigger, and native IMU timing."""
import math
from pathlib import Path
import tempfile
import unittest

import imu
from handling_fixture import BodyPose, HandlingFixture, HandlingTrajectory
from plant import Pose
from test_imu import body, sensor


class HandlingFixtureTests(unittest.TestCase):
    def test_calibrated_camera_rig_and_replay_follow_full_body_pose(self):
        try:
            from pxr import Usd
        except ImportError:
            self.skipTest("requires OpenUSD")
        import render_drive as drive
        stage = Usd.Stage.CreateInMemory()
        t, r, eyes = drive.make_scene(stage,"variable-s-regular","d455","missing",full_attitude=True)
        initial = BodyPose(0.,0.,0.)
        drive.place(t,r,initial)
        local = [drive.optical_pose(camera) for camera in eyes]
        lifted = BodyPose(1.,2.,.4,.24,.12,-.08)
        drive.place(t,r,lifted)
        rotation = imu.rot_rpy(lifted.roll,lifted.pitch,lifted.yaw)
        for camera,(lever,axes) in zip(eyes,local):
            origin, actual_axes = drive.optical_pose(camera)
            expected = tuple(a+b for a,b in zip((lifted.x,lifted.y,lifted.z),imu.rotate(rotation,lever)))
            self.assertLess(math.dist(origin,expected),1e-7)
            for actual,axis in zip(actual_axes,axes):
                self.assertLess(math.dist(actual,imu.rotate(rotation,axis)),1e-7)
        with tempfile.TemporaryDirectory() as folder:
            out = Path(folder)/"replay.usda"
            drive.save_replay(stage,t,r,[initial,lifted],30,out,"variable-s-regular","missing")
            replay = Usd.Stage.Open(str(out))
            prim = replay.GetPrimAtPath(drive.ROBOT)
            self.assertLess(math.dist(prim.GetAttribute("xformOp:translate:drive").Get(1),(1.,2.,.24)),1e-7)
            self.assertLess(math.dist(prim.GetAttribute("xformOp:rotateXYZ:drive").Get(1),
                                      tuple(map(math.degrees,(lifted.roll,lifted.pitch,lifted.yaw)))),1e-5)

    def test_trigger_requires_local_stationary_zero_commands(self):
        fixture = HandlingFixture("slide", 30, 29., Pose(31., 0., 0.))
        base = Pose(29.2, .05, .01)
        for seq in range(1, 15):
            fixture.observe(seq, base, 24., 0., 0.)
        for seq in range(15, 30):
            fixture.observe(seq, base, 29., 1., .1)
        for seq in range(30, 38):
            fixture.observe(seq, base, 29., 0., 0.)
        self.assertIsNone(fixture.start)
        fixture.observe(38, base, 29., 0., 0.)
        self.assertEqual(fixture.start, 38)
        self.assertEqual(fixture.phase(38), "slide")
        self.assertEqual(fixture.phase(fixture.release), "released")

    def test_lift_pauses_level_at_target_then_lands_without_planar_jump(self):
        a, b = Pose(1., 2., 3.1), Pose(2.5, 2.2, -3.1)
        lift = HandlingTrajectory("lift", a, b, 30)
        for elapsed in (.2, .3):
            pose = lift.pose(elapsed)
            self.assertGreater(pose.z, 0.)
            self.assertNotEqual(pose.roll, 0.)
        mid = (lift.carry_end+lift.lower_start)/2
        expected = BodyPose(b.x, b.y, a.yaw+math.remainder(b.yaw-a.yaw,2*math.pi), .24)
        self.assertEqual(lift.phase(mid), "hold")
        self.assertEqual(lift.pose(mid), expected)
        self.assertEqual(lift.pose(mid+.05), expected)
        self.assertAlmostEqual(lift.pose(lift.duration).z, 0.)
        self.assertLess(abs(lift.pose(lift.duration).yaw-a.yaw), .1)

    def test_low_hold_is_level_and_remains_held_until_second_descent(self):
        a,b = Pose(0.,0.,0.),Pose(1.5,0.,.02)
        normal = HandlingTrajectory("lift",a,b,30)
        low = HandlingTrajectory("lift",a,b,30,low_hold=True)
        self.assertEqual(normal.pose(.3), low.pose(.3))
        self.assertEqual(normal.carry_end,low.carry_end)
        self.assertGreater(low.duration-normal.duration,1.4)
        for i in range(42):
            t = normal.duration+i/30
            self.assertEqual(low.phase(t),"low_hold")
            p = low.pose(t)
            self.assertAlmostEqual(p.z,.02)
            self.assertEqual((p.roll,p.pitch,p.x,p.y),(0.,0.,b.x,b.y))
        self.assertEqual(low.phase(low.duration-.1),"lower")
        self.assertGreater(low.pose(low.duration-.1).z,0.)
        self.assertAlmostEqual(low.pose(low.duration).z,0.)
        self.assertEqual(low.phase(low.duration),"released")
        with self.assertRaises(ValueError):
            HandlingTrajectory("slide",a,b,30,low_hold=True)
        probe = HandlingTrajectory("lift",a,b,30,low_hold=True,low_height_m=.005)
        self.assertEqual(probe.duration,low.duration)
        self.assertAlmostEqual(probe.pose(normal.duration+.7).z,.005)
        self.assertEqual(probe.pose(low.duration).z,0.)
        for bad in (float("nan"),0.,.24):
            with self.assertRaises(ValueError):
                HandlingTrajectory("lift",a,b,30,low_hold=True,low_height_m=bad)

    def test_slide_slow_finish_has_no_pause_at_the_join(self):
        source, target = Pose(4.,.2,.1),Pose(6.,.2,.1)
        slide = HandlingTrajectory("slide",source,target,30,slow_finish=True)
        join = slide.duration-7.
        self.assertAlmostEqual(target.x-slide.pose(join).x,.22)
        dx = lambda t: (slide.pose(t+.001).x-slide.pose(t-.001).x)/.002
        self.assertGreater(dx(join),.03)
        self.assertLess(abs(dx(join-.001)-dx(join+.001)),.0001)
        slow_speeds = [dx(join+i*.1) for i in range(1,65)]
        self.assertTrue(all(.03 < v < .05 for v in slow_speeds))
        self.assertGreater(dx(slide.duration-.12),.01)
        self.assertEqual(slide.phase(slide.duration-.02),"slide")
        self.assertEqual(slide.pose(slide.duration),BodyPose(target.x,target.y,target.yaw))
        with self.assertRaises(ValueError):
            HandlingTrajectory("lift",source,target,30,slow_finish=True)

    def test_pose_driven_imu_observes_specific_force_rotation_and_cadence(self):
        s = sensor(rate_hz=200, accel_rate_hz=100)
        s.stationary_preroll()
        reference = imu.INITIAL_IMAGE_NS
        # 2 m/s² in +Z and simultaneous roll rotation about body origin.
        def pose(t):
            return BodyPose(0., 0., 0., t*t, .3*t, 0.)
        samples = s.sample_prescribed(pose, reference, reference+100_000_000)
        self.assertEqual(len(samples), 20)
        self.assertEqual([p["timestamp_ns"] for p in samples], list(range(reference+5_000_000, reference+100_000_001,5_000_000)))
        self.assertEqual(samples[-2]["accel_timestamp_ns"], reference+90_000_000)
        self.assertEqual(samples[-1]["accel_timestamp_ns"], reference+100_000_000)
        self.assertLess(math.dist(body(samples[-1]["angular_velocity_rad_per_s"]),(.3,0.,0.)),1e-7)
        # The body-to-sensor lever contributes centripetal acceleration.
        r = .3*.095
        g = s.config["gravity_m_per_s2"]+2.
        offset = [row[3] for row in s.calibration["base_from_imu"][:3]]
        expected = (0., math.sin(r)*g-.3**2*offset[1],math.cos(r)*g-.3**2*offset[2])
        self.assertLess(math.dist(body(samples[-1]["specific_force_m_per_s2"]),expected),1e-5)
