"""Static checks for the shipped YAML files. No ROS nodes or hardware needed."""

from pathlib import Path
import unittest

import yaml


ROOT = Path(__file__).resolve().parents[1]
BRIDGE = ROOT / 'src/G1/g1_cmd_vel_bridge/config'
NAV2 = ROOT / 'src/me_nav2_bringup/config/nav2_params.yaml'


def params(path, node='g1_cmd_vel_bridge'):
    return yaml.safe_load(path.read_text(encoding='utf-8'))[node]['ros__parameters']


class NavigationConfigTest(unittest.TestCase):
    def test_all_bridge_profiles_start_disarmed(self):
        profiles = list(BRIDGE.glob('bridge_params*.yaml'))
        self.assertTrue(profiles)
        for profile in profiles:
            with self.subTest(profile=profile.name):
                self.assertIs(params(profile)['enable_motion'], False)

    def test_default_profile_does_not_use_hardware(self):
        default = params(BRIDGE / 'bridge_params.yaml')
        self.assertEqual(default['motion_backend'], 'mock')
        self.assertIs(default['sdk2_enable_init'], False)
        self.assertIs(default['sdk2_enable_commands'], False)

    def test_init_only_profile_disables_commands(self):
        init = params(BRIDGE / 'bridge_params_sdk2_init_only.yaml')
        self.assertIs(init['sdk2_enable_commands'], False)

    def test_navigation_bridge_uses_collision_monitor_output(self):
        nav = params(BRIDGE / 'bridge_params_sdk2_nav.yaml')
        monitor = params(NAV2, 'collision_monitor')
        self.assertEqual(monitor['cmd_vel_in_topic'], '/cmd_vel_selected')
        self.assertEqual(monitor['cmd_vel_out_topic'], '/cmd_vel_collision')
        self.assertEqual(nav['cmd_vel_topic'], monitor['cmd_vel_out_topic'])

    def test_navigation_timeout_matches_documented_budget(self):
        nav = params(BRIDGE / 'bridge_params_sdk2_nav.yaml')
        self.assertGreater(nav['cmd_timeout'], 0)
        self.assertLessEqual(nav['cmd_timeout'], 0.30)


if __name__ == '__main__':
    unittest.main()
