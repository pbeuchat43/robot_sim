import math
import unittest

from compare_pursuit_gaze import evidence_bins, in_previous_frame, pursuit_usage, searches, target_axes


class NextExposureEvidence(unittest.TestCase):
    def test_observation_is_compared_in_previous_chassis_frame(self):
        x, y = in_previous_frame((1., 0.), (2., 3., math.pi/2), (2., 4., math.pi))
        self.assertAlmostEqual(x, 1.)
        self.assertAlmostEqual(y, 1.)
        self.assertEqual(target_axes([(0, 0), (1, 0), (1, 2)], (1, 1)), (0., 1.))

    def test_uses_next_observations_and_only_supported_bilateral_motion(self):
        plan = dict(path_mode="bilateral_delaunay", target=[1, 0], path=[(0, 0), (1, 0)])
        moving = dict(policy=plan, input_fresh=True, command=dict(speed_m_per_s=1.),
                      plant=dict(speed_m_per_s=1.), truth_xy_yaw=[0, 0, 0], observations=[])
        next_view = dict(moving, truth_xy_yaw=[0.1, 0, 0], observations=[[.9, .5], [.9, -.5]])
        self.assertEqual(evidence_bins([moving, next_view], .32), {0: 1.})
        self.assertEqual(evidence_bins([moving, dict(next_view, input_fresh=False)], .32), {0: 0.})
        self.assertEqual(evidence_bins([dict(moving, plant=dict(speed_m_per_s=0.)), next_view], .32), {})

    def test_reacquisition_can_interrupt_a_physical_dwell(self):
        def row(seq, phase, driving=False):
            return dict(sequence=seq, simulation_time_s=seq/10, input_fresh=True,
                        pan=dict(mode="preview" if driving else "search", search_phase=phase),
                        policy=dict(state="driving" if driving else "stopped"),
                        command=dict(speed_m_per_s=float(driving), steering_rad=0.))
        rows = [row(1, "hold"), row(2, "hold"), row(3, "idle", True)]
        shaft = [dict(pan_angle_rad=1.) for _ in rows]
        event, = searches(rows, shaft, 1., 1.)
        self.assertEqual(event["hold_s"], [])
        self.assertEqual(event["interrupted_hold_s"], .2)
        self.assertEqual(event["resume_mode"], "preview")
        with self.assertRaisesRegex(ValueError, "Short completed pan hold"):
            searches([*rows[:2], row(3, "move")], shaft, 1., 1.)

    def test_bias_and_motion_bearing_changes_use_the_same_physical_pivot(self):
        p = dict(mode='pursuit-preview', path_supported=True, pursuit_target_xy=[1.1, 0.],
                 offset_target_xy=[1.1, .2], predicted_target_xy=[.6, .2], lateral_offset_m=.2,
                 offset_cap_m=.5, prediction_applied=True, cap_source='gate')
        row = dict(sequence=1, pan=p, policy=dict(target=[1.1, 0.], lookahead_m=1.))
        result = pursuit_usage([row], (.1, 0.))
        self.assertAlmostEqual(result['median_abs_bias_bearing_change_deg'], math.degrees(math.atan(.2)))
        self.assertAlmostEqual(result['median_abs_motion_bearing_change_deg'], math.degrees(math.atan(.4)-math.atan(.2)))
        # The camera circle on a bend has its own bearing before any lateral bias.
        different = dict(row, pan=dict(p, preview_target_xy=[1.1, .1]))
        result = pursuit_usage([different], (.1, 0.))
        self.assertAlmostEqual(result['median_abs_bias_bearing_change_deg'],
                               math.degrees(math.atan(.2)-math.atan(.1)))
        with self.assertRaisesRegex(ValueError, 'different pursuit targets'):
            pursuit_usage([dict(row, policy=dict(target=[2., 0.]))], (.1, 0.))
