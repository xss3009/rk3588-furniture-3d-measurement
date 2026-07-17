#!/usr/bin/env python3
import argparse
import hashlib
import json
import re
import shlex
import subprocess
import sys
import zipfile
from email.parser import BytesParser
from pathlib import Path
from typing import NamedTuple


class InstallationError(RuntimeError):
    pass


class WheelIdentity(NamedTuple):
    version: str
    size: int
    md5: str
    sha256: str


class InstallerConfig(NamedTuple):
    wheel: Path
    venv: Path
    python: str
    lock_file: Path
    dry_run: bool
    check: bool


PINNED_WHEEL = WheelIdentity(
    version="2.3.2",
    size=41624212,
    md5="4f60373d8ba5cae81e92da799cd9f281",
    sha256="13508573068e6011434ac64858a082234f783aeec2aee68fb9c140b65e1bf9bc",
)
DEFAULT_VENV = Path.home() / ".venvs" / "rknn-toolkit2-2.3.2"
DEFAULT_PYTHON = "python3.8"
DEFAULT_LOCK_FILE = Path(__file__).with_name("requirements-py38.lock")
REPO_ROOT = Path(__file__).resolve().parents[2]
PINNED_PIP_VERSION = "25.0.1"
REQUIRED_PYTHON_VERSION = "3.8"


def _normalized_distribution_name(name):
    return re.sub(r"[-_.]+", "-", name).lower()


def _file_digests(path):
    md5 = hashlib.md5()
    sha256 = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            md5.update(chunk)
            sha256.update(chunk)
    return md5.hexdigest(), sha256.hexdigest()


def _wheel_metadata(path):
    try:
        with zipfile.ZipFile(path) as archive:
            metadata_paths = [
                name
                for name in archive.namelist()
                if name.endswith(".dist-info/METADATA")
            ]
            if len(metadata_paths) != 1:
                raise InstallationError(
                    "wheel must contain exactly one .dist-info/METADATA file"
                )
            return BytesParser().parsebytes(archive.read(metadata_paths[0]))
    except zipfile.BadZipFile as exc:
        raise InstallationError(f"invalid wheel archive: {path}") from exc


def verify_wheel(path, identity):
    path = Path(path)
    if not path.is_file():
        raise InstallationError(f"wheel not found: {path}")

    actual_size = path.stat().st_size
    if actual_size != identity.size:
        raise InstallationError(
            f"wheel size mismatch: expected {identity.size}, got {actual_size}"
        )

    actual_md5, actual_sha256 = _file_digests(path)
    if actual_md5 != identity.md5:
        raise InstallationError(
            f"wheel MD5 mismatch: expected {identity.md5}, got {actual_md5}"
        )
    if actual_sha256 != identity.sha256:
        raise InstallationError(
            "wheel SHA256 mismatch: "
            f"expected {identity.sha256}, got {actual_sha256}"
        )

    metadata = _wheel_metadata(path)
    distribution = metadata.get("Name", "")
    if _normalized_distribution_name(distribution) != "rknn-toolkit2":
        raise InstallationError(
            f"wheel metadata distribution mismatch: {distribution or '<missing>'}"
        )
    version = metadata.get("Version", "")
    if version != identity.version:
        raise InstallationError(
            "wheel metadata version mismatch: "
            f"expected {identity.version}, got {version or '<missing>'}"
        )

    return identity


def parse_dependency_lock(path):
    path = Path(path)
    if not path.is_file():
        raise InstallationError(f"dependency lock not found: {path}")

    dependencies = {}
    normalized_names = set()
    exact_pin = re.compile(r"^([A-Za-z0-9][A-Za-z0-9_.-]*)==([^\s;]+)$")
    for line_number, raw_line in enumerate(
        path.read_text(encoding="utf-8").splitlines(), start=1
    ):
        line = raw_line.strip()
        if not line or line.startswith("#") or line.startswith("-"):
            continue
        match = exact_pin.fullmatch(line)
        if match is None:
            raise InstallationError(
                f"dependency is not exactly pinned at {path}:{line_number}: {line}"
            )
        name, version = match.groups()
        normalized_name = _normalized_distribution_name(name)
        if normalized_name in normalized_names:
            raise InstallationError(
                f"duplicate dependency pin at {path}:{line_number}: {name}"
            )
        normalized_names.add(normalized_name)
        dependencies[name] = version

    if not dependencies:
        raise InstallationError(f"dependency lock contains no packages: {path}")
    return dependencies


def _run_checked(command, runner, description):
    result = runner(
        [str(part) for part in command],
        capture_output=True,
        text=True,
        check=False,
    )
    if result.returncode != 0:
        detail = (result.stderr or result.stdout or "no command output").strip()
        raise InstallationError(f"{description} failed: {detail}")
    return result


def _verify_python_abi(python, runner):
    code = (
        "import sys; "
        "print(f'{sys.version_info.major}.{sys.version_info.minor}')"
    )
    result = _run_checked([python, "-c", code], runner, "Python ABI check")
    actual = result.stdout.strip()
    if actual != REQUIRED_PYTHON_VERSION:
        raise InstallationError(
            f"Python ABI mismatch: expected {REQUIRED_PYTHON_VERSION}, got {actual}"
        )


def _environment_check_code(dependencies):
    expected = dict(dependencies)
    expected["pip"] = PINNED_PIP_VERSION
    expected["rknn-toolkit2"] = PINNED_WHEEL.version
    return "\n".join(
        [
            "# rknn-toolkit2 environment",
            "from importlib.metadata import PackageNotFoundError, version",
            f"expected = {json.dumps(expected, sort_keys=True)}",
            "errors = []",
            "for name, wanted in expected.items():",
            "    try:",
            "        actual = version(name)",
            "    except PackageNotFoundError:",
            "        errors.append(f'{name}: missing')",
            "        continue",
            "    if actual != wanted:",
            "        errors.append(f'{name}: expected {wanted}, got {actual}')",
            "try:",
            "    from rknn.api import RKNN",
            "except Exception as exc:",
            "    errors.append(f'rknn.api import failed: {exc}')",
            "if errors:",
            "    raise SystemExit('; '.join(errors))",
            "print('RKNN Toolkit2 2.3.2 environment OK')",
        ]
    )


def _verify_environment(venv_python, dependencies, runner):
    _run_checked(
        [venv_python, "-c", _environment_check_code(dependencies)],
        runner,
        "environment check",
    )
    _run_checked(
        [venv_python, "-m", "pip", "check"],
        runner,
        "pip dependency check",
    )


def _install_commands(config, venv_python):
    return [
        [config.python, "-m", "venv", config.venv],
        [
            venv_python,
            "-m",
            "pip",
            "install",
            "--upgrade",
            f"pip=={PINNED_PIP_VERSION}",
        ],
        [
            venv_python,
            "-m",
            "pip",
            "install",
            "--requirement",
            config.lock_file,
            "--only-binary=:all:",
        ],
        [
            venv_python,
            "-m",
            "pip",
            "install",
            "--no-deps",
            "--force-reinstall",
            config.wheel,
        ],
    ]


def _print_dry_run(config, venv_python, output):
    print("DRY-RUN: inputs verified; no commands were executed", file=output)
    for command in _install_commands(config, venv_python):
        print(f"WOULD RUN: {shlex.join([str(part) for part in command])}", file=output)
    print(f"WOULD VERIFY: {venv_python} rknn.api and pinned packages", file=output)


def _is_within(path, directory):
    try:
        path.relative_to(directory)
    except ValueError:
        return False
    return True


def _reject_repository_artifact_paths(config):
    repo_root = REPO_ROOT.resolve()
    if _is_within(config.wheel, repo_root):
        raise InstallationError(
            f"wheel must be outside the repository: {config.wheel}"
        )
    if _is_within(config.venv, repo_root):
        raise InstallationError(
            f"venv must be outside the repository: {config.venv}"
        )


def run_installer(config, runner=subprocess.run, output=sys.stdout):
    config = InstallerConfig(
        wheel=Path(config.wheel).expanduser().resolve(),
        venv=Path(config.venv).expanduser().resolve(),
        python=str(config.python),
        lock_file=Path(config.lock_file).expanduser().resolve(),
        dry_run=bool(config.dry_run),
        check=bool(config.check),
    )
    _reject_repository_artifact_paths(config)
    verify_wheel(config.wheel, PINNED_WHEEL)
    dependencies = parse_dependency_lock(config.lock_file)
    print(
        f"wheel OK: version={PINNED_WHEEL.version} size={PINNED_WHEEL.size} "
        f"md5={PINNED_WHEEL.md5} sha256={PINNED_WHEEL.sha256}",
        file=output,
    )

    venv_python = config.venv / "bin" / "python"
    if config.dry_run:
        _print_dry_run(config, venv_python, output)
        return "dry-run"

    if config.venv.exists() and not venv_python.is_file():
        raise InstallationError(
            f"target exists but is not a usable virtual environment: {config.venv}"
        )

    if venv_python.is_file():
        _verify_python_abi(venv_python, runner)
        if config.check:
            _verify_environment(venv_python, dependencies, runner)
            print(f"environment OK: {config.venv}", file=output)
            return "checked"
        try:
            _verify_environment(venv_python, dependencies, runner)
        except InstallationError as exc:
            print(f"environment requires repair: {exc}", file=output)
        else:
            print(f"already valid; no install needed: {config.venv}", file=output)
            return "already-valid"
    elif config.check:
        raise InstallationError(f"virtual environment not found: {config.venv}")
    else:
        _verify_python_abi(config.python, runner)
        _run_checked(
            [config.python, "-m", "venv", config.venv],
            runner,
            "virtual environment creation",
        )
        if not venv_python.is_file():
            raise InstallationError(
                f"venv command succeeded but Python is missing: {venv_python}"
            )

    _verify_python_abi(venv_python, runner)
    commands = _install_commands(config, venv_python)[1:]
    descriptions = (
        "pip bootstrap",
        "locked dependency installation",
        "RKNN Toolkit2 wheel installation",
    )
    for command, description in zip(commands, descriptions):
        _run_checked(command, runner, description)

    _verify_environment(venv_python, dependencies, runner)
    print(f"installed and verified: {config.venv}", file=output)
    return "installed"


def build_argument_parser():
    parser = argparse.ArgumentParser(
        description=(
            "Install and verify the pinned RKNN-Toolkit2 2.3.2 CPython 3.8 wheel."
        )
    )
    parser.add_argument(
        "--wheel",
        required=True,
        type=Path,
        help="path to the vendor rknn_toolkit2 2.3.2 cp38 wheel",
    )
    parser.add_argument(
        "--venv",
        type=Path,
        default=DEFAULT_VENV,
        help=f"target virtual environment (default: {DEFAULT_VENV})",
    )
    parser.add_argument(
        "--python",
        default=DEFAULT_PYTHON,
        help=f"CPython 3.8 executable used to create the venv (default: {DEFAULT_PYTHON})",
    )
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--dry-run",
        action="store_true",
        help="verify the wheel and lock, then print commands without executing them",
    )
    mode.add_argument(
        "--check",
        action="store_true",
        help="verify the wheel and existing venv without installing anything",
    )
    return parser


def main(argv=None, runner=subprocess.run, output=sys.stdout, error=sys.stderr):
    args = build_argument_parser().parse_args(argv)
    config = InstallerConfig(
        wheel=args.wheel,
        venv=args.venv,
        python=args.python,
        lock_file=DEFAULT_LOCK_FILE,
        dry_run=args.dry_run,
        check=args.check,
    )
    try:
        run_installer(config, runner=runner, output=output)
    except InstallationError as exc:
        print(f"ERROR: {exc}", file=error)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
