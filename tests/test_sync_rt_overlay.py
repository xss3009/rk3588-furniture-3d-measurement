import hashlib
import importlib.util
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path, PurePosixPath
from unittest import mock


TOOL = Path(__file__).resolve().parents[1] / "tools" / "sync_rt_overlay.py"
PROJECT_SDK_PATH = Path("rtos/bsp/rockchip/rk3588-64")
PROJECT_TREES = ("applications", "board", "driver", "tools", "docs", "tests")
SYNC_CONFIRMATION = "I_CONFIRM_SYNC_RT_OVERLAY_FROM_SDK"
PRUNE_CONFIRMATION = "I_CONFIRM_PRUNE_RT_OVERLAY_DELETIONS"


def load_tool_module():
    spec = importlib.util.spec_from_file_location("sync_rt_overlay_under_test", TOOL)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


TOOL_MODULE = load_tool_module()


class SyncRtOverlayCheckTests(unittest.TestCase):
    def setUp(self):
        self.temp_dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp_dir.cleanup)
        self.repo_root = Path(self.temp_dir.name) / "repo"
        self.firmware_root = self.repo_root / "firmware_rtthread_amp"
        self.overlay_root = self.repo_root / "sdk_overlay" / PROJECT_SDK_PATH
        self.firmware_root.mkdir(parents=True)
        self.overlay_root.mkdir(parents=True)

    def write_pair(self, relative_path, firmware_data, overlay_data=None):
        overlay_data = firmware_data if overlay_data is None else overlay_data
        firmware_path = self.firmware_root / relative_path
        overlay_path = self.overlay_root / relative_path
        firmware_path.parent.mkdir(parents=True, exist_ok=True)
        overlay_path.parent.mkdir(parents=True, exist_ok=True)
        firmware_path.write_bytes(firmware_data)
        overlay_path.write_bytes(overlay_data)
        return firmware_path, overlay_path

    def run_tool(self, *arguments):
        return subprocess.run(
            [
                sys.executable,
                str(TOOL),
                "--repo-root",
                str(self.repo_root),
                *map(str, arguments),
            ],
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            check=False,
        )

    def make_sdk_root(self):
        sdk_root = Path(self.temp_dir.name) / "Generic_SDK"
        for relative_tree in PROJECT_TREES:
            (sdk_root / PROJECT_SDK_PATH / relative_tree).mkdir(parents=True)
        (sdk_root / "rtos/bsp/rockchip/common").mkdir(parents=True)
        (sdk_root / "device/rockchip").mkdir(parents=True)
        (sdk_root / "kernel-6.1/arch/arm64/boot/dts/rockchip").mkdir(parents=True)
        return sdk_root

    def write_sdk_and_mirrors(self, sdk_root, relative_path, content):
        sdk_path = sdk_root / relative_path
        overlay_path = self.repo_root / "sdk_overlay" / relative_path
        sdk_path.parent.mkdir(parents=True, exist_ok=True)
        overlay_path.parent.mkdir(parents=True, exist_ok=True)
        sdk_path.write_bytes(content)
        overlay_path.write_bytes(content)
        try:
            project_relative = relative_path.relative_to(PROJECT_SDK_PATH)
        except ValueError:
            return
        firmware_path = self.firmware_root / project_relative
        firmware_path.parent.mkdir(parents=True, exist_ok=True)
        firmware_path.write_bytes(content)

    def prune_arguments(self, *destination_relative_paths):
        arguments = ["--prune", "--prune-confirm", PRUNE_CONFIRMATION]
        for relative_path in destination_relative_paths:
            arguments.extend(("--delete-allow", relative_path.as_posix()))
        return arguments

    def replace_file(self, path, content):
        replacement = path.with_name(path.name + ".replacement")
        replacement.write_bytes(content)
        os.replace(replacement, path)

    def test_identical_file_reports_relative_path_and_sha256(self):
        content = b"int main(void) { return 0; }\n"
        self.write_pair("applications/main.c", content)

        result = self.run_tool("--check")

        digest = hashlib.sha256(content).hexdigest()
        self.assertEqual(result.returncode, 0, result.stderr + result.stdout)
        self.assertIn(
            f"identical {PROJECT_SDK_PATH.as_posix()}/applications/main.c sha256={digest}",
            result.stdout,
        )
        self.assertIn(
            "summary scope=mirror identical=1 different=0 missing=0 extra=0",
            result.stdout,
        )

    def test_content_drift_reports_both_hashes_and_exits_nonzero(self):
        firmware_data = b"firmware\n"
        overlay_data = b"overlay\n"
        self.write_pair("applications/rtpa_app.c", firmware_data, overlay_data)

        result = self.run_tool()

        self.assertEqual(result.returncode, 1, result.stderr + result.stdout)
        self.assertIn(
            f"different {PROJECT_SDK_PATH.as_posix()}/applications/rtpa_app.c",
            result.stdout,
        )
        self.assertIn(
            f"firmware_sha256={hashlib.sha256(firmware_data).hexdigest()}",
            result.stdout,
        )
        self.assertIn(
            f"overlay_sha256={hashlib.sha256(overlay_data).hexdigest()}",
            result.stdout,
        )

    def test_overlay_file_missing_from_firmware_is_missing(self):
        path = self.overlay_root / "driver" / "gic_port.h"
        path.parent.mkdir(parents=True)
        path.write_bytes(b"header\n")

        result = self.run_tool()

        self.assertEqual(result.returncode, 1, result.stderr + result.stdout)
        self.assertIn(
            f"missing {PROJECT_SDK_PATH.as_posix()}/driver/gic_port.h side=firmware",
            result.stdout,
        )
        self.assertIn("overlay_sha256=", result.stdout)

    def test_firmware_file_absent_from_overlay_is_extra(self):
        path = self.firmware_root / "tests" / "new_static_test.ps1"
        path.parent.mkdir(parents=True)
        path.write_bytes(b"exit 0\n")

        result = self.run_tool()

        self.assertEqual(result.returncode, 1, result.stderr + result.stdout)
        self.assertIn(
            f"extra {PROJECT_SDK_PATH.as_posix()}/tests/new_static_test.ps1 side=firmware",
            result.stdout,
        )
        self.assertIn("firmware_sha256=", result.stdout)

    def test_forbidden_artifacts_and_binary_content_are_ignored(self):
        self.write_pair("applications/main.c", b"same\n")
        excluded = (
            ("applications/Image/amp.img", b"left", b"right"),
            ("applications/build/generated.c", b"left", b"right"),
            ("applications/exports/table.txt", b"left", b"right"),
            ("applications/.sconsign.dblite", b"left", b"right"),
            ("applications/debug.log", b"left", b"right"),
            ("applications/cloud.ply", b"left", b"right"),
            ("applications/blob.dat", b"left\x00binary", b"right\x00binary"),
            ("applications/tmp/staged.c", b"left", b"right"),
            ("tests/acceptance_logs/run.jsonl", b"left", b"right"),
            ("tests/board_dashboard_current/style.css", b"left", b"right"),
            ("tests/dashboard_static_under_test/app.js", b"left", b"right"),
            ("tests/__pycache__/cached.pyc", b"left", b"right"),
        )
        for relative_path, firmware_data, overlay_data in excluded:
            self.write_pair(relative_path, firmware_data, overlay_data)

        result = self.run_tool()

        self.assertEqual(result.returncode, 0, result.stderr + result.stdout)
        self.assertIn(
            "summary scope=mirror identical=1 different=0 missing=0 extra=0",
            result.stdout,
        )
        for relative_path, _, _ in excluded:
            self.assertNotIn(relative_path, result.stdout)

    def test_invalid_repository_root_is_rejected(self):
        bad_root = Path(self.temp_dir.name) / "not-a-repository"
        bad_root.mkdir()

        result = subprocess.run(
            [sys.executable, str(TOOL), "--repo-root", str(bad_root)],
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            check=False,
        )

        self.assertEqual(result.returncode, 2)
        self.assertIn("invalid repository root", result.stderr.lower())

    def test_sdk_check_covers_all_structured_mapping_groups(self):
        sdk_root = self.make_sdk_root()
        managed_paths = (
            PROJECT_SDK_PATH / "applications/app.c",
            PROJECT_SDK_PATH / "board/board.c",
            PROJECT_SDK_PATH / "driver/driver.c",
            PROJECT_SDK_PATH / "tools/tool.py",
            PROJECT_SDK_PATH / "docs/notes.md",
            PROJECT_SDK_PATH / "tests/static_test.ps1",
            PROJECT_SDK_PATH / "SConstruct",
            PROJECT_SDK_PATH / "build.sh",
            PROJECT_SDK_PATH / "mkimage.sh",
            PROJECT_SDK_PATH / ".config",
            PROJECT_SDK_PATH / "Kconfig",
            PROJECT_SDK_PATH / "rtconfig.h",
            PROJECT_SDK_PATH / "gcc_arm.ld",
            PROJECT_SDK_PATH / "gcc_arm.ld.S",
            Path("rtos/bsp/rockchip/common/drivers/drv_canfd.c"),
            Path("rtos/bsp/rockchip/common/hal/lib/bsp/RK3588/hal_bsp.c"),
            Path("rtos/bsp/rockchip/common/hal/lib/bsp/RK3588/hal_bsp.h"),
            Path(
                "rtos/bsp/rockchip/common/hal/lib/CMSIS/Device/RK3588/Include/rk3588.h"
            ),
            Path(
                "rtos/bsp/rockchip/common/hal/lib/CMSIS/Device/RK3588/Include/soc.h"
            ),
            Path("rtos/bsp/rockchip/common/hal/lib/hal/src/hal_canfd.c"),
            Path("device/rockchip/.chips/rk3588/amp_linux.its"),
            Path("device/rockchip/common/scripts/mk-amp.sh"),
            Path(
                "kernel-6.1/arch/arm64/boot/dts/rockchip/"
                "rk3588-lubancat-5io-linux-amp.dts"
            ),
            Path(
                "kernel-6.1/arch/arm64/boot/dts/rockchip/"
                "rk3588-lubancat-5-linux-amp.dts"
            ),
        )
        for index, relative_path in enumerate(managed_paths):
            self.write_sdk_and_mirrors(
                sdk_root, relative_path, f"managed-{index}\n".encode("ascii")
            )

        result = self.run_tool("--sdk-root", sdk_root)

        self.assertEqual(result.returncode, 0, result.stderr + result.stdout)
        self.assertIn("[sdk]", result.stdout)
        for relative_path in managed_paths:
            self.assertIn(f"identical {relative_path.as_posix()} ", result.stdout)

    def test_sdk_content_drift_reports_sdk_and_overlay_hashes(self):
        sdk_root = self.make_sdk_root()
        relative_path = Path("device/rockchip/common/scripts/mk-amp.sh")
        sdk_path = sdk_root / relative_path
        overlay_path = self.repo_root / "sdk_overlay" / relative_path
        sdk_path.parent.mkdir(parents=True, exist_ok=True)
        overlay_path.parent.mkdir(parents=True, exist_ok=True)
        sdk_path.write_bytes(b"sdk\n")
        overlay_path.write_bytes(b"overlay\n")

        result = self.run_tool("--sdk-root", sdk_root)

        self.assertEqual(result.returncode, 1, result.stderr + result.stdout)
        self.assertIn(f"different {relative_path.as_posix()}", result.stdout)
        sdk_digest = hashlib.sha256(b"sdk\n").hexdigest()
        overlay_digest = hashlib.sha256(b"overlay\n").hexdigest()
        self.assertIn(f"sdk_sha256={sdk_digest}", result.stdout)
        self.assertIn(
            f"overlay_sha256={overlay_digest}",
            result.stdout,
        )

    def test_invalid_sdk_root_is_rejected(self):
        bad_sdk_root = Path(self.temp_dir.name) / "not-an-sdk"
        bad_sdk_root.mkdir()

        result = self.run_tool("--sdk-root", bad_sdk_root)

        self.assertEqual(result.returncode, 2)
        self.assertIn("invalid sdk root", result.stderr.lower())

    def test_sync_defaults_to_dry_run_without_writing(self):
        sdk_root = self.make_sdk_root()
        relative_path = PROJECT_SDK_PATH / "applications/main.c"
        sdk_path = sdk_root / relative_path
        sdk_path.write_bytes(b"new-sdk\n")
        self.write_pair("applications/main.c", b"old-mirror\n")

        result = self.run_tool(
            "--sync",
            "--sdk-root",
            sdk_root,
            "--confirm",
            SYNC_CONFIRMATION,
        )

        self.assertEqual(result.returncode, 1, result.stderr + result.stdout)
        self.assertIn("[dry-run]", result.stdout)
        self.assertIn(
            f"copy {relative_path.as_posix()} -> "
            f"sdk_overlay/{relative_path.as_posix()}",
            result.stdout,
        )
        self.assertIn(
            f"copy {relative_path.as_posix()} -> "
            "firmware_rtthread_amp/applications/main.c",
            result.stdout,
        )
        self.assertEqual((self.overlay_root / "applications/main.c").read_bytes(), b"old-mirror\n")
        self.assertEqual((self.firmware_root / "applications/main.c").read_bytes(), b"old-mirror\n")

    def test_sync_requires_exact_confirmation(self):
        sdk_root = self.make_sdk_root()
        sdk_path = sdk_root / PROJECT_SDK_PATH / "applications/main.c"
        sdk_path.write_bytes(b"sdk\n")
        self.write_pair("applications/main.c", b"mirror\n")

        missing = self.run_tool("--sync", "--sdk-root", sdk_root)
        wrong = self.run_tool(
            "--sync", "--sdk-root", sdk_root, "--confirm", "yes"
        )
        no_sdk_root = self.run_tool(
            "--sync", "--confirm", SYNC_CONFIRMATION
        )

        self.assertEqual(missing.returncode, 2)
        self.assertEqual(wrong.returncode, 2)
        self.assertEqual(no_sdk_root.returncode, 2)
        self.assertIn(SYNC_CONFIRMATION, missing.stderr)
        self.assertIn(SYNC_CONFIRMATION, wrong.stderr)
        self.assertIn("--sdk-root", no_sdk_root.stderr)
        self.assertEqual((self.overlay_root / "applications/main.c").read_bytes(), b"mirror\n")
        self.assertEqual((self.firmware_root / "applications/main.c").read_bytes(), b"mirror\n")

    def test_apply_is_copy_only_and_preserves_target_only_managed_files(self):
        sdk_root = self.make_sdk_root()
        project_relative = Path("applications/main.c")
        sdk_project_path = sdk_root / PROJECT_SDK_PATH / project_relative
        sdk_project_path.write_bytes(b"authoritative-sdk\n")
        self.write_pair(project_relative, b"old-mirror\n")

        device_relative = Path("device/rockchip/common/scripts/mk-amp.sh")
        sdk_device_path = sdk_root / device_relative
        overlay_device_path = self.repo_root / "sdk_overlay" / device_relative
        sdk_device_path.parent.mkdir(parents=True, exist_ok=True)
        overlay_device_path.parent.mkdir(parents=True, exist_ok=True)
        sdk_device_path.write_bytes(b"sdk-device\n")
        overlay_device_path.write_bytes(b"old-device\n")

        stale_firmware, stale_overlay = self.write_pair(
            "applications/stale.c", b"stale\n"
        )
        firmware_readme = self.firmware_root / "README.md"
        overlay_readme = self.overlay_root / "README.md"
        firmware_readme.write_bytes(b"keep firmware readme\n")
        overlay_readme.write_bytes(b"keep overlay readme\n")
        firmware_log, overlay_log = self.write_pair(
            "applications/debug.log", b"keep firmware log\n", b"keep overlay log\n"
        )

        result = self.run_tool(
            "--sync",
            "--apply",
            "--sdk-root",
            sdk_root,
            "--confirm",
            SYNC_CONFIRMATION,
        )

        self.assertEqual(result.returncode, 1, result.stderr + result.stdout)
        self.assertIn("[dry-run]", result.stdout)
        self.assertIn("[apply]", result.stdout)
        self.assertEqual(sdk_project_path.read_bytes(), b"authoritative-sdk\n")
        self.assertEqual(
            (self.overlay_root / project_relative).read_bytes(), b"authoritative-sdk\n"
        )
        self.assertEqual(
            (self.firmware_root / project_relative).read_bytes(), b"authoritative-sdk\n"
        )
        self.assertEqual(overlay_device_path.read_bytes(), b"sdk-device\n")
        self.assertTrue(stale_firmware.exists())
        self.assertTrue(stale_overlay.exists())
        self.assertNotIn("delete ", result.stdout)
        self.assertEqual(firmware_readme.read_bytes(), b"keep firmware readme\n")
        self.assertEqual(overlay_readme.read_bytes(), b"keep overlay readme\n")
        self.assertEqual(firmware_log.read_bytes(), b"keep firmware log\n")
        self.assertEqual(overlay_log.read_bytes(), b"keep overlay log\n")
        self.assertIn(
            "summary scope=mirror identical=2 different=0 missing=0 extra=0",
            result.stdout,
        )

    def test_prune_requires_confirmation_and_nonempty_delete_allowlist(self):
        sdk_root = self.make_sdk_root()
        stale_firmware, stale_overlay = self.write_pair(
            "applications/stale.c", b"stale\n"
        )
        allowed = (
            Path("sdk_overlay") / PROJECT_SDK_PATH / "applications/stale.c",
            Path("firmware_rtthread_amp/applications/stale.c"),
        )
        common = (
            "--sync",
            "--apply",
            "--sdk-root",
            sdk_root,
            "--confirm",
            SYNC_CONFIRMATION,
            "--prune",
        )

        missing_confirmation = self.run_tool(
            *common, "--delete-allow", allowed[0]
        )
        wrong_confirmation = self.run_tool(
            *common,
            "--prune-confirm",
            "yes",
            "--delete-allow",
            allowed[0],
        )
        missing_allowlist = self.run_tool(
            *common, "--prune-confirm", PRUNE_CONFIRMATION
        )

        for result in (missing_confirmation, wrong_confirmation):
            self.assertEqual(result.returncode, 2, result.stderr + result.stdout)
            self.assertIn(PRUNE_CONFIRMATION, result.stderr)
        self.assertEqual(
            missing_allowlist.returncode,
            2,
            missing_allowlist.stderr + missing_allowlist.stdout,
        )
        self.assertIn("--delete-allow", missing_allowlist.stderr)
        self.assertTrue(stale_firmware.exists())
        self.assertTrue(stale_overlay.exists())

    def test_prune_deletes_only_exact_allowlisted_destinations(self):
        sdk_root = self.make_sdk_root()
        stale_firmware, stale_overlay = self.write_pair(
            "applications/stale.c", b"stale\n"
        )
        overlay_destination = (
            Path("sdk_overlay") / PROJECT_SDK_PATH / "applications/stale.c"
        )

        first = self.run_tool(
            "--sync",
            "--apply",
            "--sdk-root",
            sdk_root,
            "--confirm",
            SYNC_CONFIRMATION,
            *self.prune_arguments(overlay_destination),
        )

        self.assertEqual(first.returncode, 1, first.stderr + first.stdout)
        self.assertFalse(stale_overlay.exists())
        self.assertTrue(stale_firmware.exists())
        self.assertIn(f"delete {overlay_destination.as_posix()}", first.stdout)

        firmware_destination = Path(
            "firmware_rtthread_amp/applications/stale.c"
        )
        second = self.run_tool(
            "--sync",
            "--apply",
            "--sdk-root",
            sdk_root,
            "--confirm",
            SYNC_CONFIRMATION,
            *self.prune_arguments(firmware_destination),
        )

        self.assertEqual(second.returncode, 0, second.stderr + second.stdout)
        self.assertFalse(stale_firmware.exists())
        self.assertIn(f"delete {firmware_destination.as_posix()}", second.stdout)

    def test_overlay_owned_paths_are_never_copied_or_pruned(self):
        sdk_root = self.make_sdk_root()
        protected_paths = (
            Path("tests/rtpa_test_paths.ps1"),
            Path("tools/testdata/capture_sample.txt"),
            Path("tests/dashboard_height_zero_confirm_tests.py"),
            Path("tools/rtpa_mks_can_collect_evidence.sh"),
        )
        destinations = []
        mirror_paths = []
        for relative_path in protected_paths:
            sdk_path = sdk_root / PROJECT_SDK_PATH / relative_path
            sdk_path.parent.mkdir(parents=True, exist_ok=True)
            sdk_path.write_bytes(b"sdk replacement\n")
            mirror_paths.extend(self.write_pair(relative_path, b"overlay owned\n"))
            destinations.extend(
                (
                    Path("sdk_overlay") / PROJECT_SDK_PATH / relative_path,
                    Path("firmware_rtthread_amp") / relative_path,
                )
            )

        copy_result = self.run_tool(
            "--sync",
            "--apply",
            "--sdk-root",
            sdk_root,
            "--confirm",
            SYNC_CONFIRMATION,
        )

        self.assertEqual(copy_result.returncode, 1, copy_result.stderr + copy_result.stdout)
        for path in mirror_paths:
            self.assertEqual(path.read_bytes(), b"overlay owned\n")
            self.assertNotIn(f"copy {path.name}", copy_result.stdout)

        for relative_path in protected_paths:
            (sdk_root / PROJECT_SDK_PATH / relative_path).unlink()
        prune_result = self.run_tool(
            "--sync",
            "--apply",
            "--sdk-root",
            sdk_root,
            "--confirm",
            SYNC_CONFIRMATION,
            *self.prune_arguments(*destinations),
        )

        self.assertEqual(prune_result.returncode, 2, prune_result.stderr + prune_result.stdout)
        self.assertIn("overlay-owned", prune_result.stderr)
        for path in mirror_paths:
            self.assertEqual(path.read_bytes(), b"overlay owned\n")

    def test_auto_version_header_is_not_managed(self):
        sdk_root = self.make_sdk_root()
        sdk_path = sdk_root / PROJECT_SDK_PATH / "auto_version.h"
        sdk_path.write_bytes(b"generated sdk version\n")
        firmware_path, overlay_path = self.write_pair(
            "auto_version.h", b"local generated version\n"
        )

        result = self.run_tool(
            "--sync",
            "--apply",
            "--sdk-root",
            sdk_root,
            "--confirm",
            SYNC_CONFIRMATION,
        )

        self.assertEqual(result.returncode, 0, result.stderr + result.stdout)
        self.assertNotIn("auto_version.h", result.stdout)
        self.assertEqual(firmware_path.read_bytes(), b"local generated version\n")
        self.assertEqual(overlay_path.read_bytes(), b"local generated version\n")

    def test_tests_and_tools_mirror_conflicts_require_merge_and_abort_all_writes(self):
        sdk_root = self.make_sdk_root()
        conflicts = (
            Path("tests/conflict_test.py"),
            Path("tools/conflict_tool.py"),
        )
        mirror_paths = []
        for relative_path in conflicts:
            sdk_path = sdk_root / PROJECT_SDK_PATH / relative_path
            sdk_path.parent.mkdir(parents=True, exist_ok=True)
            sdk_path.write_bytes(b"sdk\n")
            mirror_paths.extend(
                self.write_pair(relative_path, b"firmware edit\n", b"overlay edit\n")
            )
        application_sdk = sdk_root / PROJECT_SDK_PATH / "applications/main.c"
        application_sdk.write_bytes(b"new application\n")
        application_mirrors = self.write_pair(
            "applications/main.c", b"old application\n"
        )

        result = self.run_tool(
            "--sync",
            "--apply",
            "--sdk-root",
            sdk_root,
            "--confirm",
            SYNC_CONFIRMATION,
        )

        self.assertEqual(result.returncode, 2, result.stderr + result.stdout)
        for relative_path in conflicts:
            self.assertIn(
                f"merge-required {(PROJECT_SDK_PATH / relative_path).as_posix()}",
                result.stderr,
            )
        for path in mirror_paths:
            expected = b"firmware edit\n" if "firmware_rtthread_amp" in path.parts else b"overlay edit\n"
            self.assertEqual(path.read_bytes(), expected)
        for path in application_mirrors:
            self.assertEqual(path.read_bytes(), b"old application\n")

    def test_one_sided_test_or_tool_file_requires_merge(self):
        sdk_root = self.make_sdk_root()
        relative_path = Path("tools/one_sided_tool.py")
        sdk_path = sdk_root / PROJECT_SDK_PATH / relative_path
        sdk_path.parent.mkdir(parents=True, exist_ok=True)
        sdk_path.write_bytes(b"sdk\n")
        firmware_path = self.firmware_root / relative_path
        firmware_path.parent.mkdir(parents=True, exist_ok=True)
        firmware_path.write_bytes(b"firmware only\n")

        result = self.run_tool(
            "--sync",
            "--apply",
            "--sdk-root",
            sdk_root,
            "--confirm",
            SYNC_CONFIRMATION,
        )

        self.assertEqual(result.returncode, 2, result.stderr + result.stdout)
        self.assertIn(
            f"merge-required {(PROJECT_SDK_PATH / relative_path).as_posix()}",
            result.stderr,
        )
        self.assertEqual(firmware_path.read_bytes(), b"firmware only\n")
        self.assertFalse((self.overlay_root / relative_path).exists())

    def test_apply_revalidates_every_planned_target_before_first_write(self):
        sdk_root = self.make_sdk_root()
        for name in ("first.c", "second.c"):
            sdk_path = sdk_root / PROJECT_SDK_PATH / "applications" / name
            sdk_path.write_bytes(f"new {name}\n".encode("ascii"))
            self.write_pair(f"applications/{name}", f"old {name}\n".encode("ascii"))
        actions = TOOL_MODULE.build_sync_plan(
            self.repo_root.resolve(), sdk_root.resolve()
        )
        original_contents = {
            action.destination: action.destination.read_bytes() for action in actions
        }
        changed_target = actions[-1].destination
        changed_target.write_bytes(b"changed after planning\n")

        with self.assertRaisesRegex(
            TOOL_MODULE.ConfigurationError, "changed after planning"
        ):
            TOOL_MODULE.apply_sync_plan(actions, self.repo_root.resolve())

        for destination, original in original_contents.items():
            expected = b"changed after planning\n" if destination == changed_target else original
            self.assertEqual(destination.read_bytes(), expected)

    def test_same_content_replacement_after_plan_is_rejected_before_any_write(self):
        sdk_root = self.make_sdk_root()
        sdk_path = sdk_root / PROJECT_SDK_PATH / "applications/main.c"
        sdk_path.write_bytes(b"new sdk content\n")
        self.write_pair("applications/main.c", b"original target\n")
        actions = TOOL_MODULE.build_sync_plan(
            self.repo_root.resolve(), sdk_root.resolve()
        )
        original_contents = {
            action.destination: action.destination.read_bytes() for action in actions
        }
        replaced_target = actions[-1].destination
        self.replace_file(replaced_target, original_contents[replaced_target])

        with self.assertRaisesRegex(
            TOOL_MODULE.ConfigurationError, "changed after planning"
        ):
            TOOL_MODULE.apply_sync_plan(actions, self.repo_root.resolve())

        for destination, original in original_contents.items():
            self.assertEqual(destination.read_bytes(), original)

    def test_delete_rejects_same_content_target_replacement_after_plan(self):
        sdk_root = self.make_sdk_root()
        _, stale_overlay = self.write_pair("applications/stale.c", b"stale\n")
        overlay_destination = (
            Path("sdk_overlay") / PROJECT_SDK_PATH / "applications/stale.c"
        )
        actions = TOOL_MODULE.build_sync_plan(
            self.repo_root.resolve(),
            sdk_root.resolve(),
            prune=True,
            delete_allowlist=(overlay_destination,),
        )
        action = actions[0]
        self.assertEqual(action.destination.resolve(), stale_overlay.resolve())
        self.replace_file(stale_overlay, b"stale\n")

        with self.assertRaisesRegex(
            TOOL_MODULE.ConfigurationError, "changed after planning"
        ):
            TOOL_MODULE.apply_sync_plan(actions, self.repo_root.resolve())

        self.assertEqual(stale_overlay.read_bytes(), b"stale\n")

    def test_planned_absent_target_created_before_apply_is_rejected(self):
        sdk_root = self.make_sdk_root()
        sdk_path = sdk_root / PROJECT_SDK_PATH / "applications/new.c"
        sdk_path.write_bytes(b"sdk content\n")
        actions = TOOL_MODULE.build_sync_plan(
            self.repo_root.resolve(), sdk_root.resolve()
        )
        action = next(
            item
            for item in actions
            if item.destination_relative
            == PurePosixPath("sdk_overlay")
            / PurePosixPath(PROJECT_SDK_PATH.as_posix())
            / "applications/new.c"
        )
        action.destination.parent.mkdir(parents=True, exist_ok=True)
        action.destination.write_bytes(b"created after planning\n")

        with self.assertRaisesRegex(
            TOOL_MODULE.ConfigurationError, "changed after planning"
        ):
            TOOL_MODULE.apply_sync_plan((action,), self.repo_root.resolve())

        self.assertEqual(action.destination.read_bytes(), b"created after planning\n")

    def test_delete_race_after_final_validation_does_not_unlink_replacement(self):
        sdk_root = self.make_sdk_root()
        _, stale_overlay = self.write_pair("applications/stale.c", b"stale\n")
        overlay_destination = (
            Path("sdk_overlay") / PROJECT_SDK_PATH / "applications/stale.c"
        )
        action = TOOL_MODULE.build_sync_plan(
            self.repo_root.resolve(),
            sdk_root.resolve(),
            prune=True,
            delete_allowlist=(overlay_destination,),
        )[0]
        original_validate = TOOL_MODULE._validate_action_destination
        validation_count = 0

        def race_after_final_validation(candidate, repo_root):
            nonlocal validation_count
            destination = original_validate(candidate, repo_root)
            if candidate is action:
                validation_count += 1
                if validation_count == 2:
                    self.replace_file(destination, b"replacement before unlink\n")
            return destination

        with mock.patch.object(
            TOOL_MODULE,
            "_validate_action_destination",
            side_effect=race_after_final_validation,
        ):
            with self.assertRaisesRegex(
                TOOL_MODULE.ConfigurationError, "changed after planning"
            ):
                TOOL_MODULE.apply_sync_plan((action,), self.repo_root.resolve())

        self.assertEqual(stale_overlay.read_bytes(), b"replacement before unlink\n")

    def test_copy_race_after_final_validation_does_not_overwrite_replacement(self):
        sdk_root = self.make_sdk_root()
        sdk_path = sdk_root / PROJECT_SDK_PATH / "applications/main.c"
        sdk_path.write_bytes(b"new sdk content\n")
        _, overlay_path = self.write_pair(
            "applications/main.c", b"original target\n"
        )
        action = next(
            item
            for item in TOOL_MODULE.build_sync_plan(
                self.repo_root.resolve(), sdk_root.resolve()
            )
            if item.destination_relative
            == PurePosixPath("sdk_overlay")
            / PurePosixPath(PROJECT_SDK_PATH.as_posix())
            / "applications/main.c"
        )
        original_validate = TOOL_MODULE._validate_action_destination
        validation_count = 0

        def race_after_final_validation(candidate, repo_root):
            nonlocal validation_count
            destination = original_validate(candidate, repo_root)
            if candidate is action:
                validation_count += 1
                if validation_count == 3:
                    self.replace_file(destination, b"replacement before replace\n")
            return destination

        with mock.patch.object(
            TOOL_MODULE,
            "_validate_action_destination",
            side_effect=race_after_final_validation,
        ):
            with self.assertRaisesRegex(
                TOOL_MODULE.ConfigurationError, "changed after planning"
            ):
                TOOL_MODULE.apply_sync_plan((action,), self.repo_root.resolve())

        self.assertEqual(overlay_path.read_bytes(), b"replacement before replace\n")

    def test_managed_symlink_escape_is_rejected(self):
        sdk_root = self.make_sdk_root()
        outside_path = Path(self.temp_dir.name) / "outside.c"
        outside_path.write_bytes(b"outside\n")
        link_path = sdk_root / PROJECT_SDK_PATH / "applications/escape.c"
        try:
            link_path.symlink_to(outside_path)
        except (OSError, NotImplementedError) as exc:
            self.skipTest(f"symlinks unavailable: {exc}")

        result = self.run_tool("--sdk-root", sdk_root)

        self.assertEqual(result.returncode, 2, result.stderr + result.stdout)
        self.assertIn("symlink", result.stderr.lower())
        self.assertEqual(outside_path.read_bytes(), b"outside\n")


if __name__ == "__main__":
    unittest.main()
