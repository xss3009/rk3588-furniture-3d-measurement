from __future__ import annotations

import sys
import unittest
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[2]
DASHBOARD_ROOT = REPO_ROOT / "linux_dashboard"
if str(DASHBOARD_ROOT) not in sys.path:
    sys.path.insert(0, str(DASHBOARD_ROOT))

import dashboard_server


class GimbalHomeSafeTiltTest(unittest.TestCase):
    def test_low_height_tilt_accepts_rt_safe_feedback_band(self) -> None:
        self.assertTrue(
            dashboard_server._gimbal_home_axis_settled(
                axis_name="tilt",
                target_deg=0.0,
                actual_deg=1.0,
                height_mm=0.0,
                busy=False,
                fault=False,
                pending=True,
                target_matched=True,
            )
        )

    def test_safe_feedback_band_does_not_relax_normal_gimbal_tolerance(self) -> None:
        common = {
            "target_deg": 0.0,
            "actual_deg": 1.0,
            "busy": False,
            "fault": False,
            "pending": True,
            "target_matched": True,
        }
        self.assertFalse(
            dashboard_server._gimbal_home_axis_settled(
                axis_name="tilt",
                height_mm=20.001,
                **common,
            )
        )
        self.assertFalse(
            dashboard_server._gimbal_home_axis_settled(
                axis_name="pan",
                height_mm=0.0,
                **common,
            )
        )
        self.assertFalse(
            dashboard_server._gimbal_home_axis_settled(
                axis_name="tilt",
                target_deg=0.0,
                actual_deg=-0.1,
                height_mm=0.0,
                busy=False,
                fault=False,
                pending=True,
                target_matched=True,
            )
        )
        self.assertFalse(
            dashboard_server._gimbal_home_axis_settled(
                axis_name="tilt",
                target_deg=0.0,
                actual_deg=1.0,
                height_mm=0.0,
                busy=False,
                fault=False,
                pending=True,
                target_matched=False,
            )
        )


if __name__ == "__main__":
    unittest.main()
