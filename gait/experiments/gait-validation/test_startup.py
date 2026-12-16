import unittest

from optimize_startup import CommandProfile


class StartupCommandTest(unittest.TestCase):
    def test_startup_hand_off(self):
        profile = CommandProfile(heading_delay_s=4, heading_ramp_s=2, launch_speed_m_s=.45, launch_duration_s=2)
        self.assertEqual(profile(0, .3, .4), (.45, 0.))
        self.assertEqual(profile(2, .3, .4), (.3, 0.))
        self.assertEqual(profile(5, .3, .4), (.3, .2))
        self.assertEqual(profile(6, .3, .4), (.3, .4))
        self.assertEqual(CommandProfile()(0, .3, .4), (.3, .4))
