# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import math
from pathlib import Path
import json
import tempfile
import unittest

import imu
import plant
from test_imu import body, sensor


class CommandTimingTests(unittest.TestCase):
    def make_schedule(self, fps, delay_ms):
        from command_timing import CommandSchedule
        return CommandSchedule(fps, delay_ms)

    def test_50_ms_switch_uses_motion_on_either_side_and_traces_the_actual_switch(self):
        schedule = self.make_schedule(30, 50)
        pose, state = plant.Pose(0., 0., 0.), plant.Actuators()
        first = schedule.submit(1, 2., 0.)
        self.assertEqual(first, dict(source_sequence=1, capture_sim_ns=0, apply_sim_ns=50_000_000,
                                     speed_m_per_s=2., steering_rad=0.))
        pose, state, events = schedule.advance(pose, state, 'limited')
        self.assertEqual((pose.x, state.speed_m_per_s, events, schedule.active_sequence, schedule.pending_count),
                         (0., 0., [], 0, 1))
        second = schedule.submit(2, 0., 0.)
        self.assertEqual((second['capture_sim_ns'], second['apply_sim_ns']), (33_333_333, 83_333_333))
        trace = []
        pose, state, events = schedule.advance(pose, state, 'limited', trace)
        self.assertEqual((events, schedule.active_sequence, schedule.pending_count), ([first], 1, 1))
        # 7 ordinary substeps plus the additional split at 50 ms, preserving the normal grid.
        self.assertEqual(len(trace), 9)
        self.assertAlmostEqual(trace[4][0], 1/60)
        for point, t in zip(trace, (0,1/210,2/210,3/210,1/60,4/210,5/210,6/210,7/210)):
            self.assertAlmostEqual(point[0], t)
            self.assertAlmostEqual(point[2], 2.5*max(0, t-1/60))
        self.assertAlmostEqual(state.speed_m_per_s, 2.5/60)
        self.assertAlmostEqual(pose.x, 0.5*2.5*(1/60)**2)
        schedule.submit(3, 1., .2)
        pose, state, events = schedule.advance(pose, state, 'limited')
        self.assertEqual(events, [second])
        self.assertAlmostEqual(state.speed_m_per_s, 2.5/30 - 3/60)

    def test_zero_delay_matches_legacy_pose_actuators_and_imu_trace_exactly(self):
        for fps in (12, 30, 60):
            for mode in ('ideal', 'limited'):
                with self.subTest(fps=fps, mode=mode):
                    schedule = self.make_schedule(fps, 0)
                    pose, state = plant.Pose(.41,-.3,.8), plant.Actuators()
                    for seq in range(1, 102):
                        speed, steer = (seq % 13)/2, .49*math.sin(seq*.24)
                        scheduled = schedule.submit(seq, speed, steer)
                        old_trace, new_trace = [], []
                        old_pose, old_state = plant.step(pose,state,speed,steer,1/fps,mode,old_trace)
                        pose, state, events = schedule.advance(pose,state,mode,new_trace)
                        self.assertEqual((pose,state,new_trace,events), (old_pose,old_state,old_trace,[scheduled]))
                        self.assertEqual(schedule.pending_count, 0)

    def test_boundary_events_stay_pending_until_start_of_next_interval(self):
        schedule = self.make_schedule(30, 100)
        pose, state = plant.Pose(0,0,0), plant.Actuators()
        for seq in range(1, 4):
            schedule.submit(seq, 1., 0.)
            pose, state, events = schedule.advance(pose, state, 'ideal')
            self.assertEqual((pose.x, events, schedule.active_sequence), (0., [], 0))
        self.assertEqual(schedule.pending_count, 3)
        schedule.submit(4, 1., 0.)
        pose, state, events = schedule.advance(pose, state, 'ideal')
        self.assertEqual([(e['source_sequence'],e['apply_sim_ns']) for e in events], [(1,100_000_000)])
        self.assertAlmostEqual(pose.x, 1/30)
        schedule.submit(5, 1., 0.)  # terminal capture, no following motion
        self.assertEqual((schedule.active_sequence, schedule.pending_count), (1,4))

    def test_imu_does_not_anticipate_a_mid_interval_ideal_velocity_change(self):
        # 20 Hz camera / 200 Hz IMU, command at 22 ms falls between IMU readings.
        schedule = self.make_schedule(20, 22)
        sim_imu = sensor(rate_hz=200)
        sim_imu.stationary_preroll()
        schedule.submit(1, 1., 0.)
        trace = []
        pose, _, _ = schedule.advance(plant.Pose(0,0,0), plant.Actuators(), 'ideal', trace)
        samples = sim_imu.sample_motion(trace, imu.image_stamp(1,20), imu.image_stamp(2,20), 'ideal')
        self.assertAlmostEqual(pose.x, .028)
        self.assertEqual(len(samples), 10)
        for i, row in enumerate(samples):
            self.assertAlmostEqual(body(row['specific_force_m_per_s2'])[0], 200 if i==4 else 0)

    def test_noise_free_imu_measures_acceleration_over_each_native_sample_interval(self):
        # The finite-slew plant accelerates for only the last 3 ms of the
        # [20,25] ms IMU integration window. At 25 ms it measures 2.5*(3/5).
        schedule = self.make_schedule(20, 22)
        sensor_model = sensor(rate_hz=200)
        sensor_model.stationary_preroll()
        schedule.submit(1, 1, 0)
        trace = []
        schedule.advance(plant.Pose(0,0,0), plant.Actuators(), 'limited', trace)
        samples = sensor_model.sample_motion(trace, imu.image_stamp(1,20), imu.image_stamp(2,20), 'limited')
        for i, (row, acceleration) in enumerate(zip(samples, [0]*4+[1.5]+[2.5]*5), 1):
            self.assertEqual(row['timestamp_ns'], imu.INITIAL_IMAGE_NS + i*5_000_000)
            self.assertLess(math.dist(body(row['specific_force_m_per_s2']), (acceleration, 0., 9.80665)), 1e-7)
            self.assertEqual(row['angular_velocity_rad_per_s'], [0.,0.,0.])

    def test_ideal_change_exactly_at_imu_stamp_leaves_preceding_interval_at_rest(self):
        schedule = self.make_schedule(20, 20)
        sensor_model = sensor(rate_hz=200)
        sensor_model.stationary_preroll()
        schedule.submit(1, 1, 0)
        trace = []
        schedule.advance(plant.Pose(0,0,0), plant.Actuators(), 'ideal', trace)
        samples = sensor_model.sample_motion(trace, imu.image_stamp(1,20), imu.image_stamp(2,20), 'ideal')
        self.assertAlmostEqual(body(samples[3]['specific_force_m_per_s2'])[0], 0.)
        self.assertAlmostEqual(body(samples[4]['specific_force_m_per_s2'])[0], 200.)

    def test_high_frame_counts_keep_round_to_ns_camera_and_application_times(self):
        schedule = self.make_schedule(30, 1.234567)
        self.assertEqual(schedule.times(30_002), (1_000_033_333_333, 1_000_034_567_900))
        for delay in (float('nan'), float('inf'), -1):
            with self.assertRaises(ValueError):
                self.make_schedule(30, delay)

    def test_historical_replay_rejects_a_different_recorded_pose(self):
        from check_zero_latency_parity import check
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            settings = dict(fps=10,plant='ideal',frames=2,course='bend',camera_model='generic',odometry='off')
            (root/'setup.json').write_text(json.dumps(dict(settings=settings)))
            rows = []
            for seq, x, speed in ((1,0.,0.),(2,.1,1.)):
                rows.append(dict(sequence=seq, truth_xy_yaw=[x,0.,0.],
                                 plant=plant.Actuators(speed,0.).telemetry('ideal'),
                                 command=dict(sequence=seq,speed_m_per_s=1.,steering_rad=0.)))
            for is_valid in (True, False):
                (root/'frames.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in rows))
                if is_valid:
                    self.assertEqual(check(root)['captures'], 2)
                else:
                    with self.assertRaisesRegex(ValueError, 'pose.*2'):
                        check(root)
                rows[-1]['truth_xy_yaw'][0] = .11


if __name__ == '__main__':
    unittest.main()
