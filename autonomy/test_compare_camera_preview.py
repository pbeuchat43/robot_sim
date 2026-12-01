# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import unittest
from collections import defaultdict

from compare_camera_preview import InstalledCones, bilateral_return, cross_row_gates, cone_estimate_statistics
import compare_uturn_lookaheads as turns


class CameraPreviewEvidenceTest(unittest.TestCase):
    def test_matches_applied_modes_across_changes_to_launcher_defaults(self):
        settings = dict(camera_model='d455', odometry='vio', vio_motion=None, speed_m_per_s=1.,
                        fps=30, plant='limited', offset_mode='remembered', pan_rule='pursuit-preview')
        setup = dict(settings=settings, effective_vio_motion='screened', source_sha256=defaultdict(str),
                     engine='same', effective_imu_profile_sha256='same', isaac_version='same')
        old = dict(modes=dict(camera_model='generic', odometry='vo', vio_motion='raw', cruise_speed_m_per_s=.5,
                              fps=12, plant='ideal', offset_mode='fixed', pan_rule='fixed'),
                   pursuit=dict(lookahead_m=1.), vehicle=dict(brake_m_per_s2=3.))
        new = dict(old, modes=dict(camera_model='d455', odometry='vio', vio_motion='screened', cruise_speed_m_per_s=1.,
                                   fps=30, plant='limited', offset_mode='remembered', pan_rule='pursuit-preview'))
        expected = turns.matched_conditions(setup, old)
        self.assertEqual(expected, turns.matched_conditions(setup, new))
        self.assertNotEqual(expected, turns.matched_conditions(dict(setup, settings=dict(settings, speed_m_per_s=.5)), new))
        self.assertNotEqual(expected, turns.matched_conditions(dict(setup, effective_vio_motion='raw'), new))
        self.assertNotEqual(expected, turns.matched_conditions(setup, dict(new, vehicle=dict(brake_m_per_s2=2.))))
        setup['source_sha256']['autonomy/command_output.py'] = 'changed-command-gate'
        self.assertNotEqual(expected, turns.matched_conditions(setup, new))

    def test_study_checks_requested_radius_with_short_target_or_speed_adaptation(self):
        parameters = dict(lookahead_m=1.,adaptive_min_lookahead_m=.75,adaptive_max_lookahead_m=1.6,
                          adaptive_lookahead_time_s=.38)
        decision = dict(lookahead_m=.6,preferred_lookahead_m=1.,adaptive=False,speed_reference_m_per_s=1.)
        self.assertTrue(turns.lookahead_matches(decision,parameters,False))
        self.assertFalse(turns.lookahead_matches(decision,parameters,True))
        decision.update(adaptive=True,preferred_lookahead_m=1.13)
        self.assertTrue(turns.lookahead_matches(decision,parameters,True))
        decision['preferred_lookahead_m'] = 1.
        self.assertFalse(turns.lookahead_matches(decision,parameters,True))
        self.assertTrue(turns.lookahead_matches(dict(lookahead_m=1.,adaptive=False),parameters,False))
    def test_three_metres_must_be_continuous_and_physically_cross_row(self):
        rows = [dict(sequence=i+1, simulation_time_s=i/2) for i in range(8)]
        stations = [51., 52., 53., 54., 55., 56., 57., 58.]
        # The fourth frame's bilateral decision used two cone_estimates on the same row.
        crosses = [0, 2, 1, 0, 2, 1, 1, 1]
        result = bilateral_return(rows, stations, crosses, 0)
        self.assertEqual(result['first_cross_row']['capture'], 2)
        self.assertEqual(result['first_sustained_start']['capture'], 5)
        self.assertEqual(result['sustained_confirmed']['capture'], 8)
        self.assertEqual(result['cross_row_frames'], 6)

    def test_stale_memory_and_duplicate_gate_endpoints(self):
        plan = dict(path_mode='bilateral_delaunay', cone_estimates=[
            dict(cone_id=4, xy=[.2, .2], unseen_s=0.), dict(cone_id=5, xy=[1., -.3], unseen_s=.6),
            dict(cone_id=6, xy=[3., .2], unseen_s=.2)],
            gate_cone_ids=[(4, 5), (5, 6)])
        rows = [dict(command=dict(speed_m_per_s=1.), input_fresh=True, policy=plan)]
        stats = cone_estimate_statistics(rows, -.16, 1.75, .36)
        self.assertEqual(stats['all']['cone_estimate_selections'], 3)
        self.assertEqual(stats['near']['cone_estimate_selections'], 2)
        self.assertEqual(stats['near']['updated_this_capture'], 1)
        self.assertEqual(stats['near']['fresh_within_age_limit'], 1)


    def test_cross_row_gate_needs_two_installed_rows_and_motion(self):
        cones = [dict(row='left',xy=[0.,.6]), dict(row='left',xy=[1.,.6]), dict(row='right',xy=[1.,-.6])]
        survey = InstalledCones(cones)
        cone_estimates = [dict(cone_id=i,xy=c['xy'],unseen_s=0.) for i,c in enumerate(cones)]
        cone_estimates[-1]['unseen_s'] = .4
        row = dict(truth_xy_yaw=[0.,0.,0.], command=dict(speed_m_per_s=1.), policy=dict(
            path_mode='bilateral_delaunay', cone_estimates=cone_estimates, gate_cone_ids=[(0,1),(1,2)]))
        self.assertEqual(cross_row_gates(row,survey,{'left'},{'right'}),(1,0))
        cone_estimates[-1]['unseen_s'] = 0.
        self.assertEqual(cross_row_gates(row,survey,{'left'},{'right'}),(1,1))
        row['command']['speed_m_per_s'] = 0.
        self.assertEqual(cross_row_gates(row,survey,{'left'},{'right'}),(0,0))
