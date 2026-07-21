import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SYSTEMD = ROOT / "systemd"


class XtionAudioIsolationTests(unittest.TestCase):
    def test_helper_is_strictly_scoped_to_xtion_audio_interfaces(self):
        helper = (SYSTEMD / "rtpa-xtion-no-audio").read_text(encoding="utf-8")

        self.assertIn("readonly XTION_VENDOR=1d27", helper)
        self.assertIn("readonly XTION_PRODUCT=0601", helper)
        self.assertIn('bInterfaceClass', helper)
        self.assertIn('== "01"', helper)
        self.assertIn('== "snd-usb-audio"', helper)
        self.assertIn('>"${AUDIO_DRIVER}/unbind"', helper)

    def test_udev_rule_handles_initial_add_and_driver_rebind(self):
        rules = (SYSTEMD / "99-rtpa-xtion-no-audio.rules").read_text(
            encoding="utf-8"
        )

        self.assertIn('ACTION=="add"', rules)
        self.assertIn('ACTION=="bind"', rules)
        self.assertEqual(rules.count('ATTRS{idVendor}=="1d27"'), 2)
        self.assertEqual(rules.count('ATTRS{idProduct}=="0601"'), 2)
        self.assertEqual(rules.count('ATTR{bInterfaceClass}=="01"'), 2)

    def test_boot_backstop_runs_before_dashboard(self):
        unit = (SYSTEMD / "rtpa-xtion-no-audio.service").read_text(
            encoding="utf-8"
        )

        self.assertIn("Before=rtpa-dashboard.service", unit)
        self.assertIn("ExecStart=/usr/local/sbin/rtpa-xtion-no-audio --all", unit)
        self.assertIn("WantedBy=multi-user.target", unit)

    def test_installer_preserves_helper_and_unit_permissions(self):
        installer = (ROOT / "install_xtion_no_audio.sh").read_text(encoding="utf-8")

        self.assertIn("-m 0755", installer)
        self.assertGreaterEqual(installer.count("-m 0644"), 2)
        self.assertIn("udevadm control --reload-rules", installer)
        self.assertIn("systemctl enable --now rtpa-xtion-no-audio.service", installer)


if __name__ == "__main__":
    unittest.main()
