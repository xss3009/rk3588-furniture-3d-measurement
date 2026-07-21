from __future__ import annotations

import os
import re
import signal
import subprocess
import tempfile
import time
import unittest
from pathlib import Path


CPP_DIR = Path(__file__).resolve().parents[1] / "cpp"
START_SCRIPT = CPP_DIR / "start_xtion_rga_mpp_live.sh"


class CameraRestartScriptStaticTest(unittest.TestCase):
    def test_defaults_to_stable_rgb_rate_and_avoids_forced_port_kill(self) -> None:
        run_script = (CPP_DIR / "run_xtion_rga_mpp_live.sh").read_text(encoding="utf-8")
        start_script = START_SCRIPT.read_text(encoding="utf-8")

        self.assertIn('FPS="${FPS:-15}"', run_script)
        self.assertIn('FPS="${FPS:-15}"', start_script)
        self.assertNotIn("fuser -k", run_script)
        self.assertNotIn("fuser -k", start_script)
        self.assertIn("ps -eo pid=,args=", start_script)

    def test_stream_process_does_not_inherit_the_startup_lock(self) -> None:
        source = START_SCRIPT.read_text(encoding="utf-8")

        self.assertRegex(
            source,
            r'\./run_xtion_rga_mpp_live\.sh\s+"\$@"\s+9>&-',
        )

    def test_recovery_has_no_whole_xhci_reset_or_arbitrary_controller_control(self) -> None:
        source = START_SCRIPT.read_text(encoding="utf-8")

        self.assertNotIn("XTION_XHCI_DRIVER_DIR", source)
        self.assertNotIn("reset_confirmed_controller", source)
        self.assertNotRegex(source, r"xhci-hcd[^\n]*/(?:un)?bind")
        self.assertNotRegex(source, r"/sys/bus/platform/drivers/xhci-hcd/(?:un)?bind")
        self.assertIn("/authorized", source)
        self.assertIn("derive_exact_xtion_root_port_disable", source)
        self.assertNotIn("XTION_POWER_CYCLE_COMMAND", source)
        self.assertIn("watchdog_tools_available", source)
        self.assertIn("/usr/bin/setsid", source)
        self.assertIn('port_disable="$1"', source)
        self.assertIn('"/bin/bash" -c "${watchdog_script}"', source)

    def test_production_sysfs_is_fixed_and_test_override_is_root_rejected(self) -> None:
        source = START_SCRIPT.read_text(encoding="utf-8")

        self.assertIn('readonly XTION_PRODUCTION_USB_DEVICES_DIR="/sys/bus/usb/devices"', source)
        self.assertIn(
            'readonly XTION_PRODUCTION_CONTROLLER_PATH="/sys/devices/platform/usbdrd3_1/fc400000.usb/xhci-hcd.4.auto"',
            source,
        )
        self.assertIn('XTION_SYSFS_TEST_ONLY', source)
        self.assertRegex(source, r'XTION_SYSFS_TEST_ONLY.*EUID.*0|EUID.*0.*XTION_SYSFS_TEST_ONLY')

    def test_recovery_controls_have_exit_and_signal_cleanup_contract(self) -> None:
        source = START_SCRIPT.read_text(encoding="utf-8")

        self.assertIn("cleanup_recovery_controls", source)
        self.assertRegex(source, r"trap .*cleanup_recovery_controls.* EXIT")
        self.assertRegex(source, r"trap .*exit 143.* TERM")
        self.assertRegex(source, r"trap .*exit 130.* INT")

    def test_dmesg_contract_uses_recovery_window_not_tail_history(self) -> None:
        source = START_SCRIPT.read_text(encoding="utf-8")

        self.assertNotIn("tail -500", source)
        self.assertIn("XTION_UPTIME_FILE", source)
        self.assertIn("DMESG_WINDOW_UNAVAILABLE", source)
        self.assertIn("dedicated-root-port-cycle-required-or-failed", source)


@unittest.skipUnless(os.name == "posix", "fake sysfs behavior runs under WSL/Linux")
class CameraSafeRecoveryBehaviorTest(unittest.TestCase):
    def setUp(self) -> None:
        self.tempdir = tempfile.TemporaryDirectory()
        self.root = Path(self.tempdir.name)
        self.usb_devices = self.root / "sys/bus/usb/devices"
        self.controller_path = (
            self.root
            / "sys/devices/platform/usbdrd3_1/fc400000.usb/xhci-hcd.4.auto"
        )
        self.port_disable = (
            self.controller_path / "usb3/3-0:1.0/usb3-port1/disable"
        )
        self.status_file = self.root / "run/xtion/recovery-status"
        self.uptime_file = self.root / "proc/uptime"
        self.fake_bin = self.root / "bin"
        self.lock_file = self.root / "run/xtion/recovery.lock"
        self.usb_devices.mkdir(parents=True)
        self.port_disable.parent.mkdir(parents=True)
        self.port_disable.write_text("0\n", encoding="ascii")
        (self.usb_devices / "usb3").symlink_to(
            self.controller_path / "usb3", target_is_directory=True
        )
        self.uptime_file.parent.mkdir(parents=True)
        self.uptime_file.write_text("100.00 50.00\n", encoding="ascii")
        self.lock_file.parent.mkdir(parents=True)
        self.fake_bin.mkdir()
        self._write_dmesg("")

    def tearDown(self) -> None:
        self.tempdir.cleanup()

    def _write_dmesg(self, output: str, *, exit_code: int = 0) -> None:
        script = self.fake_bin / "dmesg"
        script.write_text(
            "#!/bin/sh\n"
            "printf '%s\\n' \"$FAKE_DMESG\"\n"
            "exit \"${FAKE_DMESG_EXIT:-0}\"\n",
            encoding="ascii",
        )
        script.chmod(0o755)
        self.dmesg_output = output
        self.dmesg_exit_code = exit_code

    def _add_usb_device(
        self,
        name: str,
        *,
        vendor: str,
        product: str,
        expected_topology: bool = True,
    ) -> Path:
        if expected_topology:
            if name == "3-1":
                target = self.controller_path / "usb3/3-1"
            else:
                target = self.controller_path / f"usb3/3-1/{name}"
        else:
            target = self.root / f"sys/devices/platform/other-controller/usb9/{name}"
        target.mkdir(parents=True, exist_ok=True)
        (target / "idVendor").write_text(f"{vendor}\n", encoding="ascii")
        (target / "idProduct").write_text(f"{product}\n", encoding="ascii")
        (target / "authorized").write_text("1\n", encoding="ascii")
        (self.usb_devices / name).symlink_to(target, target_is_directory=True)
        return target

    def _add_xtion(self, *, expected_topology: bool = True) -> Path:
        return self._add_usb_device(
            "3-1",
            vendor="1d27",
            product="0601",
            expected_topology=expected_topology,
        )

    def _recovery_env(self, **overrides: str) -> dict[str, str]:
        env = os.environ.copy()
        env.update(
            {
                "PATH": f"{self.fake_bin}:{env.get('PATH', '')}",
                "FAKE_DMESG": self.dmesg_output,
                "FAKE_DMESG_EXIT": str(self.dmesg_exit_code),
                "XTION_USB_RECOVERY_ONLY": "1",
                "XTION_RESET_USB": "0",
                "XTION_POWER_CYCLE_USB": "0",
                "XTION_SYSFS_TEST_ONLY": "1",
                "XTION_USB_DEVICES_DIR": str(self.usb_devices),
                "XTION_LOCAL_CONTROLLER_PATH": str(self.controller_path),
                "XTION_LOCAL_USB_DEVICE": "3-1",
                "XTION_RECOVERY_STATUS_FILE": str(self.status_file),
                "XTION_UPTIME_FILE": str(self.uptime_file),
                "XTION_USB_DISCONNECT_DELAY_SEC": "0",
                "XTION_USB_ENUMERATION_TIMEOUT_SEC": "0",
                "LOCK_FILE": str(self.lock_file),
            }
        )
        env.update(overrides)
        return env

    def _run_recovery(self, **overrides: str) -> subprocess.CompletedProcess[str]:
        return subprocess.run(
            ["bash", str(START_SCRIPT)],
            cwd=CPP_DIR,
            env=self._recovery_env(**overrides),
            text=True,
            capture_output=True,
            check=False,
            timeout=5,
        )

    def _start_recovery(
        self,
        *,
        start_new_session: bool = False,
        **overrides: str,
    ) -> subprocess.Popen[str]:
        return subprocess.Popen(
            ["bash", str(START_SCRIPT)],
            cwd=CPP_DIR,
            env=self._recovery_env(**overrides),
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            start_new_session=start_new_session,
        )

    def _wait_for_value(self, path: Path, expected: str, timeout: float = 2.0) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            try:
                if path.read_text(encoding="ascii").strip() == expected:
                    return
            except OSError:
                pass
            time.sleep(0.01)
        self.fail(f"{path} did not become {expected!r}")

    def _wait_for_process_exit(self, pid: int, timeout: float = 2.0) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            try:
                os.kill(pid, 0)
            except ProcessLookupError:
                return
            time.sleep(0.01)
        self.fail(f"process {pid} did not exit")

    def test_recovery_only_never_clears_latch_without_rgb_depth_verification(self) -> None:
        device = self._add_xtion()
        self.status_file.parent.mkdir(parents=True, exist_ok=True)
        self.status_file.write_text("VBUS_POWER_CYCLE_REQUIRED\n", encoding="ascii")

        result = self._run_recovery()

        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual((device / "authorized").read_text(encoding="ascii").strip(), "1")
        self.assertEqual(
            self.status_file.read_text(encoding="ascii").strip(),
            "VBUS_POWER_CYCLE_REQUIRED",
        )
        self.assertNotIn("authorized-0", result.stderr)
        self.assertNotIn("disable-1", result.stderr)

    def test_existing_read_only_lock_file_can_be_shared_across_service_users(self) -> None:
        self._add_xtion()
        self.lock_file.write_text("", encoding="ascii")
        self.lock_file.chmod(0o444)

        result = self._run_recovery()

        self.assertEqual(result.returncode, 0, result.stderr)

    def test_process_only_with_missing_device_never_touches_port(self) -> None:
        result = self._run_recovery()

        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(self.port_disable.read_text(encoding="ascii").strip(), "0")
        self.assertNotIn("action=disable-1", result.stderr)
        self.assertIn("process-only", result.stderr)

    def test_safe_stage_toggles_only_exact_xtion_authorized_and_restores_it(self) -> None:
        device = self._add_xtion()

        result = self._run_recovery(XTION_RESET_USB="1")

        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual((device / "authorized").read_text(encoding="ascii").strip(), "1")
        self.assertIn("action=authorized-0", result.stderr)
        self.assertIn("action=authorized-1", result.stderr)

    def test_term_during_authorized_reset_restores_authorized_one(self) -> None:
        device = self._add_xtion()
        process = self._start_recovery(
            XTION_RESET_USB="1",
            XTION_USB_DISCONNECT_DELAY_SEC="30",
        )
        try:
            self._wait_for_value(device / "authorized", "0")
            process.terminate()
            try:
                process.communicate(timeout=2)
            except subprocess.TimeoutExpired:
                process.kill()
                process.communicate(timeout=2)
        finally:
            if process.poll() is None:
                process.kill()
                process.communicate(timeout=2)

        self.assertEqual((device / "authorized").read_text(encoding="ascii").strip(), "1")

    def test_dedicated_port_stage_derives_exact_root_port_and_restores_enable_zero(self) -> None:
        self._add_xtion()

        result = self._run_recovery(XTION_POWER_CYCLE_USB="1")

        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(self.port_disable.read_text(encoding="ascii").strip(), "0")
        self.assertIn(f"port={self.port_disable} action=disable-1", result.stderr)
        self.assertIn(f"port={self.port_disable} action=disable-0", result.stderr)
        self.assertEqual(
            self.status_file.read_text(encoding="ascii").strip(),
            "XTION_PORT_CYCLE_ATTEMPTED",
        )

    def test_term_during_dedicated_port_cycle_restores_enable_zero(self) -> None:
        self._add_xtion()
        process = self._start_recovery(
            XTION_POWER_CYCLE_USB="1",
            XTION_USB_DISCONNECT_DELAY_SEC="30",
            XTION_PORT_WATCHDOG_TIMEOUT_SEC="1",
        )
        try:
            self._wait_for_value(self.port_disable, "1")
            process.terminate()
            try:
                process.communicate(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.communicate(timeout=3)
        finally:
            if process.poll() is None:
                process.kill()
                process.communicate(timeout=2)

        self.assertEqual(self.port_disable.read_text(encoding="ascii").strip(), "0")

    def test_killpg_parent_recovery_group_does_not_kill_independent_watchdog(self) -> None:
        self._add_xtion()
        process = self._start_recovery(
            start_new_session=True,
            XTION_POWER_CYCLE_USB="1",
            XTION_USB_DISCONNECT_DELAY_SEC="30",
            XTION_PORT_WATCHDOG_TIMEOUT_SEC="2",
        )
        try:
            self._wait_for_value(self.port_disable, "1")
            os.killpg(process.pid, signal.SIGKILL)
            self._wait_for_value(self.port_disable, "0", timeout=5)
            _stdout, stderr = process.communicate(timeout=5)
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGKILL)
                process.communicate(timeout=2)

        watchdog_match = re.search(r"watchdog_pid=(\d+)", stderr)
        self.assertIsNotNone(watchdog_match, stderr)
        assert watchdog_match is not None
        self._wait_for_process_exit(int(watchdog_match.group(1)), timeout=2)
        self.assertEqual(self.port_disable.read_text(encoding="ascii").strip(), "0")
        self.assertEqual(
            self.status_file.read_text(encoding="ascii").strip(),
            "XTION_PORT_CYCLE_ATTEMPTED",
        )

    def test_fake_sysfs_is_rejected_without_explicit_test_only_switch(self) -> None:
        self._add_xtion()

        result = self._run_recovery(
            XTION_POWER_CYCLE_USB="1",
            XTION_SYSFS_TEST_ONLY="0",
        )

        self.assertEqual(result.returncode, 23, result.stderr)
        self.assertEqual(self.port_disable.read_text(encoding="ascii").strip(), "0")
        self.assertNotIn("action=disable-1", result.stderr)

    def test_authorized_stage_never_cycles_root_port_when_device_is_missing(self) -> None:
        result = self._run_recovery(XTION_RESET_USB="1")

        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(self.port_disable.read_text(encoding="ascii").strip(), "0")
        self.assertNotIn("action=disable-1", result.stderr)

    def test_failed_authorized_retry_cannot_downgrade_persisted_cycle_attempt(self) -> None:
        device = self._add_xtion()
        first = self._run_recovery(XTION_POWER_CYCLE_USB="1")
        self.assertEqual(first.returncode, 0, first.stderr)
        (self.usb_devices / "3-1").unlink()
        self._write_dmesg(
            "[ 101.000000] usb 3-1: device descriptor read/all, error -110\n"
            "[ 102.000000] usb usb3-port1: unable to enumerate USB device"
        )

        retry = self._run_recovery(XTION_RESET_USB="1")

        self.assertEqual(retry.returncode, 42, retry.stderr)
        self.assertEqual(
            self.status_file.read_text(encoding="ascii").strip(),
            "XTION_PORT_CYCLE_ATTEMPTED",
        )
        self.assertEqual((device / "authorized").read_text(encoding="ascii").strip(), "1")

    def test_power_cycle_rejects_non_root_device_name_without_touching_port(self) -> None:
        result = self._run_recovery(
            XTION_POWER_CYCLE_USB="1",
            XTION_LOCAL_USB_DEVICE="3-1.2",
        )

        self.assertEqual(result.returncode, 23, result.stderr)
        self.assertEqual(self.port_disable.read_text(encoding="ascii").strip(), "0")
        self.assertNotIn("action=disable-1", result.stderr)

    def test_power_cycle_ignores_untrusted_direct_disable_path_override(self) -> None:
        self._add_xtion()
        decoy = self.root / "untrusted/disable"
        decoy.parent.mkdir(parents=True)
        decoy.write_text("0\n", encoding="ascii")

        result = self._run_recovery(
            XTION_POWER_CYCLE_USB="1",
            XTION_USB_PORT_DISABLE=str(decoy),
            XTION_LOCAL_USB_PORT_DISABLE=str(decoy),
        )

        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(decoy.read_text(encoding="ascii").strip(), "0")
        self.assertEqual(self.port_disable.read_text(encoding="ascii").strip(), "0")
        self.assertNotIn(f"port={decoy}", result.stderr)

    def test_failed_port_cycle_preserves_attempted_marker_and_returns_exit_42(self) -> None:
        self._write_dmesg(
            "\n".join(
                (
                    "[ 101.000000] usb 3-1: device descriptor read/all, error -110",
                    "[ 102.000000] usb usb3-port1: unable to enumerate USB device",
                )
            )
        )

        result = self._run_recovery(XTION_POWER_CYCLE_USB="1")

        self.assertEqual(result.returncode, 42, result.stderr)
        self.assertEqual(
            self.status_file.read_text(encoding="ascii").strip(),
            "XTION_PORT_CYCLE_ATTEMPTED",
        )
        self.assertEqual(self.port_disable.read_text(encoding="ascii").strip(), "0")
        self.assertIn("device=3-1", result.stderr)
        self.assertIn("preserving persisted attempt", result.stderr)

    def test_stale_descriptor_timeout_does_not_replace_persisted_cycle_attempt(self) -> None:
        self._write_dmesg(
            "\n".join(
                (
                    "[ 10.000000] usb 3-1: device descriptor read/all, error -110",
                    "[ 11.000000] usb usb3-port1: unable to enumerate USB device",
                )
            )
        )

        result = self._run_recovery(XTION_POWER_CYCLE_USB="1")

        self.assertNotEqual(result.returncode, 42)
        self.assertEqual(
            self.status_file.read_text(encoding="ascii").strip(),
            "XTION_PORT_CYCLE_ATTEMPTED",
        )
        self.assertNotIn("VBUS_POWER_CYCLE_REQUIRED", result.stderr)
        self.assertIn("no-new-descriptor-timeout", result.stderr)

    def test_unparseable_dmesg_boundary_returns_explicit_unavailable(self) -> None:
        self._write_dmesg(
            "usb 3-1: device descriptor read/all, error -110\n"
            "usb usb3-port1: unable to enumerate USB device"
        )

        result = self._run_recovery(XTION_RESET_USB="1")

        self.assertEqual(result.returncode, 43, result.stderr)
        self.assertEqual(
            self.status_file.read_text(encoding="ascii").strip(),
            "DMESG_WINDOW_UNAVAILABLE",
        )
        self.assertNotIn("state=VBUS_POWER_CYCLE_REQUIRED", result.stderr)
        self.assertIn("dmesg_window=unavailable", result.stderr)

    def test_permission_denied_returns_explicit_code_before_port_action(self) -> None:
        self.port_disable.unlink()

        result = self._run_recovery(XTION_POWER_CYCLE_USB="1")

        self.assertEqual(result.returncode, 13, result.stderr)
        self.assertNotIn("action=disable-1", result.stderr)
        self.assertIn("permission denied", result.stderr.lower())

    def test_non_xtion_device_on_approved_port_rejects_port_action(self) -> None:
        self._add_usb_device("3-1.2", vendor="1234", product="5678")

        result = self._run_recovery(XTION_POWER_CYCLE_USB="1")

        self.assertEqual(result.returncode, 24, result.stderr)
        self.assertEqual(self.port_disable.read_text(encoding="ascii").strip(), "0")
        self.assertNotIn("action=disable-1", result.stderr)
        self.assertIn("non-Xtion USB device occupies approved port", result.stderr)

    def test_xtion_on_unapproved_topology_is_rejected_without_any_usb_action(self) -> None:
        device = self._add_xtion(expected_topology=False)

        result = self._run_recovery(XTION_RESET_USB="1")

        self.assertEqual(result.returncode, 23, result.stderr)
        self.assertEqual((device / "authorized").read_text(encoding="ascii").strip(), "1")
        self.assertEqual(self.port_disable.read_text(encoding="ascii").strip(), "0")
        self.assertIn("topology rejected", result.stderr)
        self.assertNotIn("action=authorized-0", result.stderr)
        self.assertNotIn("action=disable-1", result.stderr)

    def test_authorized_reset_rejects_root_hub_outside_approved_controller(self) -> None:
        rogue_bus = self.root / "sys/devices/platform/rogue-controller/usb3"
        rogue_device = rogue_bus / "3-1"
        rogue_device.mkdir(parents=True)
        (rogue_device / "idVendor").write_text("1d27\n", encoding="ascii")
        (rogue_device / "idProduct").write_text("0601\n", encoding="ascii")
        (rogue_device / "authorized").write_text("1\n", encoding="ascii")
        (self.usb_devices / "usb3").unlink()
        (self.usb_devices / "usb3").symlink_to(rogue_bus, target_is_directory=True)
        (self.usb_devices / "3-1").symlink_to(rogue_device, target_is_directory=True)

        result = self._run_recovery(XTION_RESET_USB="1")

        self.assertEqual(result.returncode, 23, result.stderr)
        self.assertEqual((rogue_device / "authorized").read_text(encoding="ascii").strip(), "1")
        self.assertNotIn("action=authorized-0", result.stderr)

    def test_missing_authorized_control_returns_explicit_permission_code(self) -> None:
        device = self._add_xtion()
        (device / "authorized").unlink()

        result = self._run_recovery(XTION_RESET_USB="1")

        self.assertEqual(result.returncode, 13, result.stderr)
        self.assertIn("permission denied", result.stderr.lower())


if __name__ == "__main__":
    unittest.main()
