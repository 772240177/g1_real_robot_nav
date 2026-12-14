"""Offline callback tests. Source ROS 2, then run python3 tests/test_pad_cmd_selector.py.

No node, network socket or SDK client is created. All outputs stay in memory.
"""

import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

from geometry_msgs.msg import Twist

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/me_nav2_bringup/me_nav2_bringup'))
from pad_cmd_selector import PadCmdSelector  # noqa: E402


class SelectorTest(unittest.TestCase):
    def setUp(self):
        self.out = []
        self.state = SimpleNamespace(
            nav_time=None, nav=Twist(), nav_timeout=0.30,
            now_seconds=lambda: 1.0, receive_pad=lambda: None,
            manual_active=False, collision_monitor_present=True, max_lateral=0.10,
            publisher=SimpleNamespace(publish=self.out.append),
            copy_command=PadCmdSelector.copy_command,
        )

    def select(self, message):
        PadCmdSelector.nav_command(self.state, message)
        PadCmdSelector.control_tick(self.state)
        return self.out[-1]

    def test_rejects_nonfinite_input_and_discards_previous_command(self):
        valid = Twist()
        valid.linear.x = 0.05
        for field in ('linear', 'angular'):
            for axis in 'xyz':
                for value in (math.nan, math.inf, -math.inf):
                    with self.subTest(field=field, axis=axis, value=value):
                        self.assertEqual(self.select(valid), valid)
                        invalid = Twist()
                        invalid.angular.z = 0.03
                        setattr(getattr(invalid, field), axis, value)
                        self.assertEqual(self.select(invalid), Twist())
                        self.assertIsNone(self.state.nav_time)
        self.assertEqual(self.select(valid), valid)

    def test_preserves_finite_lateral_clamping(self):
        for speed, expected in [(0.04, 0.04), (0.3, 0.1), (-0.3, -0.1)]:
            msg = Twist()
            msg.linear.y = speed
            self.assertAlmostEqual(self.select(msg).linear.y, expected)

    def test_invalid_nav_input_does_not_replace_active_pad_command(self):
        pad = Twist()
        pad.linear.x = 0.04
        self.state.manual_active = True
        self.state.pad = pad
        self.state.pad_time = 1.0
        self.state.pad_timeout = 0.30
        invalid = Twist()
        invalid.linear.y = math.nan
        self.assertEqual(self.select(invalid), pad)


if __name__ == '__main__':
    unittest.main()
