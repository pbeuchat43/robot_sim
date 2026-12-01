import unittest
import numpy as np

from gravity_drive_score import distance_to_path, motion_summary, coverage, validate_pair


class DriveComparison(unittest.TestCase):
    def test_distance_is_to_the_segment_including_endcaps(self):
        points = np.array([[1., 1.], [3., 1.]])
        np.testing.assert_allclose(distance_to_path(points, [[0., 0.], [2., 0.], [2., 0.]]), [1., 2.**.5])

    def test_veto_window_stop_and_reacquisition(self):
        rows = []
        for i in range(10):
            raw = dict(valid=i>0, delta=[-.1 if i==5 else .03, 0., 0.], gravity_rig_m_per_s2=[0,9.8,0] if i>=4 else None)
            source = 'stop' if i in (0,9) else 'cone_gyro' if i in (5,6) else 'native'
            used = dict(valid=source!='stop', source=source, delta=[.03,0,0] if source!='stop' else None,
                        reason='native_inconsistent' if i==5 else 'confirming_native' if i==6 else 'ordinary',
                        rejection_rule='gravity_g_plus_1' if i==5 else None, latched=i==9, native_confirmations=1)
            rows.append(dict(sequence=i+1,truth_xy_yaw=[i*.03,0.,0.],vo=raw,motion_used=used,input_fresh=True,
                             policy=dict(state='driving',reason='tracking',speed_m_per_s=1.),command=dict(steering_rad=0.,speed_m_per_s=float(source!='stop'))))
        out=motion_summary(rows)
        self.assertEqual(out['first_gravity_sequence'],5)
        self.assertEqual([r['sequence'] for r in out['gravity_window']],list(range(2,9)))
        self.assertEqual(out['gravity_window'][4]['raw_displacement_error_m'],.13)
        self.assertAlmostEqual(out['gravity_window'][4]['used_displacement_error_m'],0.)
        self.assertEqual(out['bridge_episodes'][0]['return_to_native_sequence'],8)
        self.assertEqual(out['stops_after_motion'][0]['attribution'],'motion_interlock')

    def test_partial_drive_cannot_be_a_course_pass(self):
        self.assertEqual(coverage(8,10,'full',True),('partial',None))
        self.assertEqual(coverage(8,8,'window',True),('window',None))
        self.assertEqual(coverage(10,10,'full',False),('full',False))

    def test_same_input_replay_preserves_recorded_trajectory_and_compares_handoff(self):
        from gravity_drive_score import fixed_input_comparison
        from test_motion_filter import Drive
        drive = Drive(mode='screened-legacy')
        def capture(i, raw, used, samples):
            return dict(sequence=i, vo=raw, motion_used=dict(used, fresh_cones=True),
                        observations=drive.points, imu_samples=samples, stereo_timestamp_ns=drive.stamp,
                        truth_xy_yaw=[(i-1)/30,0.,0.], command=drive.command)
        rows = [capture(1, dict(valid=False, delta=None), drive.first, [])]
        rows[0]['imu_calibration'] = dict(rate_hz=200, base_from_imu=[[1,0,0],[0,1,0],[0,0,1]])
        for i in range(2, 20):
            used = drive.step(raw=[-.006,0.,0.] if i==15 else None, gravity=[0.,9.8,0.] if i==14 else None)
            rows.append(capture(i, drive.native, used, drive.samples))
        result = fixed_input_comparison(rows, 30, 'screened-legacy')
        event, = result['v2_rule_events']
        self.assertEqual((event['sequence'],event['relative_to_g'],event['rule']), (15,1,'gravity_g_plus_1'))
        self.assertEqual(event['v1']['source'],'native')
        self.assertEqual(event['v2']['source'],'cone_gyro')
        self.assertGreater(event['v1']['translation_error_m'],.03)
        self.assertLess(event['v2']['translation_error_m'],.001)
        rows[14]['motion_used']['delta'] = [.3,0.,0.]
        with self.assertRaisesRegex(ValueError,'15'):
            fixed_input_comparison(rows,30,'screened-legacy')

    def test_layout_mismatch_rejected(self):
        a = dict(settings={'course':'split-rejoin-clean','cone_layout':'authored'})
        b = dict(settings={'course':'split-rejoin-clean','cone_layout':'missing'})
        with self.assertRaisesRegex(ValueError,'cone_layout'):
            validate_pair(a,b)

    def test_repeat_kept_separate_and_checked_against_original(self):
        from gravity_drive_score import group_summary
        arm = dict(strict_course_pass=True, fixed_input_filter_comparison={'v2_rule_events':[]})
        original = dict(case='original',repeat_of=None,settings={'cone_layout':'missing'},baseline=arm,candidate=arm)
        repeat = dict(original,case='repeat',repeat_of='original',settings={'cone_layout':'missing','record_stereo':True})
        summary = group_summary([original,repeat])
        self.assertEqual(summary['missing_primary']['paired_strict_verdicts'], {'both_pass':1})
        self.assertEqual(summary['missing_repeat']['cases'], ['repeat'])
        with self.assertRaisesRegex(ValueError,'no matching original'):
            group_summary([original,dict(repeat,settings={'cone_layout':'authored'})])
