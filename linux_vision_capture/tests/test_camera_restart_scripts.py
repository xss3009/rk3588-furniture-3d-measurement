import unittest
from pathlib import Path


CPP_DIR = Path(__file__).resolve().parents[1] / "cpp"


class CameraRestartScriptTest(unittest.TestCase):
    def test_defaults_to_stable_rgb_rate_and_avoids_forced_port_kill(self) -> None:
        run_script = (CPP_DIR / "run_xtion_rga_mpp_live.sh").read_text(encoding="utf-8")
        start_script = (CPP_DIR / "start_xtion_rga_mpp_live.sh").read_text(encoding="utf-8")

        self.assertIn('FPS="${FPS:-15}"', run_script)
        self.assertIn('FPS="${FPS:-15}"', start_script)
        self.assertNotIn('fuser -k', run_script)
        self.assertNotIn('fuser -k', start_script)
        self.assertIn('ps -eo pid=,args=', start_script)

    def test_restart_resets_camera_controller_and_verifies_both_streams(self) -> None:
        start_script = (CPP_DIR / "start_xtion_rga_mpp_live.sh").read_text(encoding="utf-8")

        self.assertIn("xhci-hcd", start_script)
        self.assertIn("/unbind", start_script)
        self.assertIn("/bind", start_script)
        self.assertIn("frame_count", start_script)
        self.assertIn("depth_frame_count", start_script)
        self.assertIn("RGB/Depth counters did not advance", start_script)


if __name__ == "__main__":
    unittest.main()
