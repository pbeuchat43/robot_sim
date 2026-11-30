import unittest
from types import SimpleNamespace

from run import handling_arguments


class HandlingOptionsTest(unittest.TestCase):
    def options(self, **changes):
        return SimpleNamespace(**dict(dict(course="variable-s-j08", camera_model="d455",
            odometry="vio", vio_motion="screened", policy_version="current", plant="limited",
            handling_event="slide", handling_station_m=29.17, handling_target_m=31.0,
            auto_recover=True, test_vio_dropout_frame=None, frames=900), **changes))

    def test_intervention_configuration_goes_only_to_renderer(self):
        controls, fixture = handling_arguments(self.options(), "/trial")
        self.assertEqual(controls, ["--auto-recover", "--record-detection-boxes"])
        self.assertIn("--handling-event", fixture)
        self.assertIn("/trial/handling-truth.jsonl", fixture)

    def test_sensor_dropout_can_be_shared_by_the_disabled_control(self):
        controls, fixture = handling_arguments(self.options(auto_recover=False, test_vio_dropout_frame=366), "/trial")
        self.assertEqual(controls, ["--record-detection-boxes", "--test-vio-dropout-frame", "366"])
        self.assertNotIn("366", fixture)

    def test_ordinary_drives_need_no_new_options(self):
        self.assertEqual(handling_arguments(SimpleNamespace(), "/trial"), ([], []))

    def test_slow_slide_and_hover_profiles_remain_private_to_renderer(self):
        ctrl, fixture = handling_arguments(self.options(handling_slow_finish=True), "/trial")
        self.assertIn("--handling-slow-finish", fixture)
        self.assertNotIn("--handling-slow-finish", ctrl)
        ctrl, fixture = handling_arguments(self.options(handling_event="lift", handling_low_hold=True,
                                                        handling_low_height_m=.005), "/trial")
        self.assertIn("--handling-low-height-m", fixture)
        self.assertNotIn("--handling-low-height-m", ctrl)

    def test_bad_or_ambiguous_combinations_fail_early(self):
        for change in ({"odometry":"off"}, {"handling_target_m":None}, {"handling_target_m":1000},
                       {"course":"bend"}, {"test_vio_dropout_frame":999},
                       {"handling_event":None}, {"vio_motion":"raw"}, {"handling_low_hold":True},
                       {"handling_event":"lift","handling_slow_finish":True}, {"handling_low_height_m":.02}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                handling_arguments(self.options(**change), "/trial")
