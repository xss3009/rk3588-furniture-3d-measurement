import hashlib
import importlib.util
import io
import subprocess
import sys
import tempfile
import unittest
import zipfile
from pathlib import Path
from unittest import mock


sys.dont_write_bytecode = True


INSTALLER_PATH = (
    Path(__file__).resolve().parents[1]
    / "tools"
    / "rknn"
    / "install_rknn_toolkit2_2_3_2.py"
)


def load_installer():
    spec = importlib.util.spec_from_file_location("rknn_toolkit2_installer", INSTALLER_PATH)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"cannot load installer from {INSTALLER_PATH}")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


installer = load_installer()


class WheelVerificationTests(unittest.TestCase):
    def setUp(self):
        self.temp_dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp_dir.cleanup)
        self.wheel = Path(self.temp_dir.name) / (
            "rknn_toolkit2-2.3.2-cp38-cp38-manylinux_2_17_x86_64.whl"
        )

    def write_wheel(self, version="2.3.2"):
        metadata = (
            "Metadata-Version: 2.1\n"
            "Name: rknn-toolkit2\n"
            f"Version: {version}\n"
        )
        with zipfile.ZipFile(self.wheel, "w") as archive:
            archive.writestr(
                f"rknn_toolkit2-{version}.dist-info/METADATA",
                metadata,
            )
        data = self.wheel.read_bytes()
        return installer.WheelIdentity(
            version="2.3.2",
            size=len(data),
            md5=hashlib.md5(data).hexdigest(),
            sha256=hashlib.sha256(data).hexdigest(),
        )

    def test_verify_wheel_accepts_matching_file_and_metadata(self):
        identity = self.write_wheel()

        result = installer.verify_wheel(self.wheel, identity)

        self.assertEqual(result, identity)

    def test_verify_wheel_rejects_size_or_digest_mismatch(self):
        identity = self.write_wheel()
        self.wheel.write_bytes(self.wheel.read_bytes() + b"tampered")

        with self.assertRaisesRegex(installer.InstallationError, "size mismatch"):
            installer.verify_wheel(self.wheel, identity)

    def test_verify_wheel_rejects_same_size_md5_mismatch(self):
        identity = self.write_wheel()
        tampered = bytearray(self.wheel.read_bytes())
        tampered[-1] ^= 0x01
        self.wheel.write_bytes(tampered)

        with self.assertRaisesRegex(installer.InstallationError, "MD5 mismatch"):
            installer.verify_wheel(self.wheel, identity)

    def test_verify_wheel_rejects_wrong_distribution_version(self):
        identity = self.write_wheel(version="2.3.1")

        with self.assertRaisesRegex(
            installer.InstallationError,
            "wheel metadata version mismatch",
        ):
            installer.verify_wheel(self.wheel, identity)


class RecordingRunner:
    def __init__(
        self,
        create_venv=None,
        fail_environment=False,
        python_version="3.8",
    ):
        self.calls = []
        self.create_venv = create_venv
        self.remaining_environment_failures = int(fail_environment)
        self.python_version = python_version

    def __call__(self, command, **kwargs):
        command = [str(part) for part in command]
        self.calls.append(command)
        if len(command) >= 3 and command[1:3] == ["-m", "venv"]:
            if self.create_venv is not None:
                self.create_venv()
        if "sys.version_info" in " ".join(command):
            return subprocess.CompletedProcess(
                command,
                0,
                f"{self.python_version}\n",
                "",
            )
        if "rknn-toolkit2 environment" in " ".join(command):
            if self.remaining_environment_failures:
                self.remaining_environment_failures -= 1
                return subprocess.CompletedProcess(command, 1, "", "missing package")
            return subprocess.CompletedProcess(command, 0, "environment OK\n", "")
        return subprocess.CompletedProcess(command, 0, "", "")


class InstallerWorkflowTests(unittest.TestCase):
    def setUp(self):
        self.temp_dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp_dir.cleanup)
        self.root = Path(self.temp_dir.name)
        self.wheel = self.root / (
            "rknn_toolkit2-2.3.2-cp38-cp38-manylinux_2_17_x86_64.whl"
        )
        with zipfile.ZipFile(self.wheel, "w") as archive:
            archive.writestr(
                "rknn_toolkit2-2.3.2.dist-info/METADATA",
                "Metadata-Version: 2.1\nName: rknn-toolkit2\nVersion: 2.3.2\n",
            )
        data = self.wheel.read_bytes()
        self.identity = installer.WheelIdentity(
            version="2.3.2",
            size=len(data),
            md5=hashlib.md5(data).hexdigest(),
            sha256=hashlib.sha256(data).hexdigest(),
        )
        self.lock_file = self.root / "requirements-py38.lock"
        self.lock_file.write_text(
            "--index-url https://pypi.org/simple\n"
            "numpy==1.24.4\n"
            "torch==2.4.0+cpu\n",
            encoding="utf-8",
        )
        self.venv = self.root / "venv"

    def config(self, **overrides):
        values = {
            "wheel": self.wheel,
            "venv": self.venv,
            "python": "python3.8",
            "lock_file": self.lock_file,
            "dry_run": False,
            "check": False,
        }
        values.update(overrides)
        return installer.InstallerConfig(**values)

    def make_venv_python(self):
        python = self.venv / "bin" / "python"
        python.parent.mkdir(parents=True, exist_ok=True)
        python.touch()

    def run_with_test_identity(self, config, **kwargs):
        with mock.patch.object(installer, "PINNED_WHEEL", self.identity):
            return installer.run_installer(config, **kwargs)

    def test_pins_match_the_verified_vendor_wheel(self):
        self.assertEqual(installer.PINNED_WHEEL.version, "2.3.2")
        self.assertEqual(installer.PINNED_WHEEL.size, 41624212)
        self.assertEqual(installer.PINNED_WHEEL.md5, "4f60373d8ba5cae81e92da799cd9f281")
        self.assertEqual(
            installer.PINNED_WHEEL.sha256,
            "13508573068e6011434ac64858a082234f783aeec2aee68fb9c140b65e1bf9bc",
        )
        self.assertEqual(
            installer.DEFAULT_VENV,
            Path.home() / ".venvs" / "rknn-toolkit2-2.3.2",
        )

    def test_parse_lock_requires_exact_versions(self):
        parsed = installer.parse_dependency_lock(self.lock_file)

        self.assertEqual(parsed, {"numpy": "1.24.4", "torch": "2.4.0+cpu"})

        self.lock_file.write_text("numpy>=1.24\n", encoding="utf-8")
        with self.assertRaisesRegex(installer.InstallationError, "not exactly pinned"):
            installer.parse_dependency_lock(self.lock_file)

    def test_parse_lock_preserves_dotted_distribution_names_for_metadata_lookup(self):
        self.lock_file.write_text(
            "ruamel.yaml==0.18.16\nruamel.yaml.clib==0.2.8\n",
            encoding="utf-8",
        )

        self.assertEqual(
            installer.parse_dependency_lock(self.lock_file),
            {"ruamel.yaml": "0.18.16", "ruamel.yaml.clib": "0.2.8"},
        )

    def test_repository_lock_matches_verified_python38_environment(self):
        self.assertEqual(
            installer.parse_dependency_lock(installer.DEFAULT_LOCK_FILE),
            {
                "coloredlogs": "15.0.1",
                "fast-histogram": "0.13",
                "filelock": "3.16.1",
                "flatbuffers": "25.12.19",
                "fsspec": "2025.3.0",
                "humanfriendly": "10.0",
                "Jinja2": "3.1.6",
                "MarkupSafe": "2.1.5",
                "mpmath": "1.3.0",
                "networkx": "3.1",
                "numpy": "1.24.4",
                "onnx": "1.17.0",
                "onnxruntime": "1.19.2",
                "opencv-python": "5.0.0.93",
                "packaging": "26.2",
                "pillow": "10.4.0",
                "protobuf": "4.25.4",
                "psutil": "7.2.2",
                "ruamel.yaml": "0.18.16",
                "ruamel.yaml.clib": "0.2.8",
                "scipy": "1.10.1",
                "sympy": "1.13.3",
                "torch": "2.4.0+cpu",
                "tqdm": "4.68.4",
                "typing_extensions": "4.12.2",
            },
        )

    def test_cli_has_fixed_defaults_and_mutually_exclusive_modes(self):
        parser = installer.build_argument_parser()
        args = parser.parse_args(["--wheel", str(self.wheel), "--dry-run"])

        self.assertEqual(args.venv, installer.DEFAULT_VENV)
        self.assertEqual(args.python, "python3.8")
        self.assertTrue(args.dry_run)
        self.assertFalse(args.check)

        with self.assertRaises(SystemExit), mock.patch("sys.stderr", io.StringIO()):
            parser.parse_args(
                ["--wheel", str(self.wheel), "--dry-run", "--check"]
            )

    def test_main_reports_installation_errors_without_traceback(self):
        output = io.StringIO()
        error = io.StringIO()
        with mock.patch.object(
            installer,
            "run_installer",
            side_effect=installer.InstallationError("expected failure"),
        ):
            return_code = installer.main(
                ["--wheel", str(self.wheel)],
                output=output,
                error=error,
            )

        self.assertEqual(return_code, 1)
        self.assertEqual(error.getvalue(), "ERROR: expected failure\n")

    def test_dry_run_verifies_inputs_without_running_or_creating_venv(self):
        def unexpected_runner(command, **kwargs):
            self.fail(f"dry-run executed command: {command}")

        output = io.StringIO()
        result = self.run_with_test_identity(
            self.config(dry_run=True),
            runner=unexpected_runner,
            output=output,
        )

        self.assertEqual(result, "dry-run")
        self.assertFalse(self.venv.exists())
        self.assertIn("python3.8 -m venv", output.getvalue())
        self.assertIn("--no-deps", output.getvalue())

    def test_wheel_inside_repository_is_rejected_before_any_command(self):
        repo_root = self.root / "repo"
        repo_root.mkdir()
        repo_wheel = repo_root / self.wheel.name
        self.wheel.replace(repo_wheel)
        config = self.config(wheel=repo_wheel, dry_run=True)

        with mock.patch.object(installer, "PINNED_WHEEL", self.identity), mock.patch.object(
            installer,
            "REPO_ROOT",
            repo_root,
            create=True,
        ):
            with self.assertRaisesRegex(
                installer.InstallationError,
                "wheel must be outside the repository",
            ):
                installer.run_installer(
                    config,
                    runner=RecordingRunner(),
                    output=io.StringIO(),
                )

    def test_venv_inside_repository_is_rejected_before_any_command(self):
        repo_root = self.root / "repo"
        repo_root.mkdir()
        config = self.config(venv=repo_root / ".venv", dry_run=True)

        with mock.patch.object(installer, "PINNED_WHEEL", self.identity), mock.patch.object(
            installer,
            "REPO_ROOT",
            repo_root,
            create=True,
        ):
            with self.assertRaisesRegex(
                installer.InstallationError,
                "venv must be outside the repository",
            ):
                installer.run_installer(
                    config,
                    runner=RecordingRunner(),
                    output=io.StringIO(),
                )

    def test_existing_valid_environment_is_an_idempotent_noop(self):
        self.make_venv_python()
        runner = RecordingRunner()

        result = self.run_with_test_identity(
            self.config(),
            runner=runner,
            output=io.StringIO(),
        )

        self.assertEqual(result, "already-valid")
        self.assertFalse(any("install" in command for command in runner.calls))

    def test_missing_environment_is_created_installed_and_verified(self):
        runner = RecordingRunner(create_venv=self.make_venv_python)

        result = self.run_with_test_identity(
            self.config(),
            runner=runner,
            output=io.StringIO(),
        )

        self.assertEqual(result, "installed")
        venv_commands = [
            command
            for command in runner.calls
            if len(command) == 4 and command[1:3] == ["-m", "venv"]
        ]
        self.assertEqual(len(venv_commands), 1)
        self.assertEqual(venv_commands[0][:3], ["python3.8", "-m", "venv"])
        self.assertTrue(Path(venv_commands[0][3]).samefile(self.venv))
        commands = [" ".join(command) for command in runner.calls]
        self.assertTrue(any("pip install --requirement" in command for command in commands))
        self.assertTrue(any("pip install --no-deps" in command for command in commands))

    def test_existing_incomplete_environment_is_repaired_and_verified(self):
        self.make_venv_python()
        runner = RecordingRunner(fail_environment=True)

        result = self.run_with_test_identity(
            self.config(),
            runner=runner,
            output=io.StringIO(),
        )

        self.assertEqual(result, "installed")
        commands = [" ".join(command) for command in runner.calls]
        self.assertTrue(any("pip install --requirement" in command for command in commands))
        self.assertTrue(any("pip install --no-deps" in command for command in commands))

    def test_wrong_python_abi_is_rejected_before_install(self):
        self.make_venv_python()
        runner = RecordingRunner(python_version="3.9")

        with self.assertRaisesRegex(installer.InstallationError, "Python ABI mismatch"):
            self.run_with_test_identity(
                self.config(),
                runner=runner,
                output=io.StringIO(),
            )

        self.assertFalse(any("install" in command for command in runner.calls))

    def test_check_mode_fails_without_attempting_install(self):
        self.make_venv_python()
        runner = RecordingRunner(fail_environment=True)

        with self.assertRaisesRegex(installer.InstallationError, "environment check failed"):
            self.run_with_test_identity(
                self.config(check=True),
                runner=runner,
                output=io.StringIO(),
            )

        self.assertFalse(any("install" in command for command in runner.calls))

    def test_existing_non_venv_directory_is_rejected(self):
        self.venv.mkdir()

        with self.assertRaisesRegex(installer.InstallationError, "not a usable virtual environment"):
            self.run_with_test_identity(
                self.config(),
                runner=RecordingRunner(),
                output=io.StringIO(),
            )

if __name__ == "__main__":
    unittest.main()
