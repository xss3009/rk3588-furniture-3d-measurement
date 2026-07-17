#!/usr/bin/env python3
"""Check and safely synchronize the managed RT overlay files."""

import argparse
import hashlib
import os
import shutil
import stat
import sys
import tempfile
from collections import Counter
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path, PurePosixPath
from typing import Dict, Iterable, List, Optional, Sequence, Set, Tuple


PROJECT_SDK_PREFIX = PurePosixPath("rtos/bsp/rockchip/rk3588-64")
PROJECT_OVERLAY_PREFIX = PurePosixPath("sdk_overlay") / PROJECT_SDK_PREFIX
FIRMWARE_PREFIX = PurePosixPath("firmware_rtthread_amp")

EXCLUDED_DIRECTORY_NAMES = {
    ".git",
    ".pytest_cache",
    "__pycache__",
    "acceptance_logs",
    "board_dashboard_current",
    "build",
    "dashboard_static_under_test",
    "exports",
    "image",
    "tmp",
}
EXCLUDED_SUFFIXES = {
    ".a",
    ".avi",
    ".bin",
    ".elf",
    ".img",
    ".log",
    ".map",
    ".mkv",
    ".mov",
    ".mp4",
    ".o",
    ".pcd",
    ".pdf",
    ".ply",
    ".pyc",
    ".raw",
    ".so",
    ".tiff",
    ".webm",
}
SYNC_CONFIRMATION = "I_CONFIRM_SYNC_RT_OVERLAY_FROM_SDK"
PRUNE_CONFIRMATION = "I_CONFIRM_PRUNE_RT_OVERLAY_DELETIONS"
OVERLAY_OWNED_PATHS = (
    "tests/rtpa_test_paths.ps1",
    "tools/testdata/*.txt",
    "tests/dashboard_height_zero_confirm_tests.py",
    "tools/rtpa_mks_can_collect_evidence.sh",
)
MERGE_REQUIRED_DIRECTORIES = {"tests", "tools"}


class ConfigurationError(Exception):
    """Raised when a root or managed path is unsafe or malformed."""


@dataclass(frozen=True)
class ManagedMapping:
    name: str
    sdk_prefix: PurePosixPath
    overlay_prefix: PurePosixPath
    firmware_prefix: Optional[PurePosixPath]
    trees: Tuple[PurePosixPath, ...] = ()
    files: Tuple[PurePosixPath, ...] = ()


def _paths(*values: str) -> Tuple[PurePosixPath, ...]:
    return tuple(PurePosixPath(value) for value in values)


PROJECT_MAPPING = ManagedMapping(
    name="rk3588-64-project",
    sdk_prefix=PROJECT_SDK_PREFIX,
    overlay_prefix=PROJECT_OVERLAY_PREFIX,
    firmware_prefix=FIRMWARE_PREFIX,
    trees=_paths("applications", "board", "driver", "tools", "docs", "tests"),
    files=_paths(
        ".config",
        "build.sh",
        "cconfig.h",
        "gcc_arm.ld",
        "gcc_arm.ld.S",
        "hal_conf.h",
        "Kconfig",
        "mkimage.sh",
        "rtconfig.h",
        "rtconfig.py",
        "SConscript",
        "SConstruct",
    ),
)

MANAGED_MAPPINGS = (
    PROJECT_MAPPING,
    ManagedMapping(
        name="rockchip-common",
        sdk_prefix=PurePosixPath("rtos/bsp/rockchip/common"),
        overlay_prefix=PurePosixPath("sdk_overlay/rtos/bsp/rockchip/common"),
        firmware_prefix=None,
        files=_paths(
            "drivers/drv_canfd.c",
            "hal/lib/bsp/RK3588/hal_bsp.c",
            "hal/lib/bsp/RK3588/hal_bsp.h",
            "hal/lib/CMSIS/Device/RK3588/Include/rk3588.h",
            "hal/lib/CMSIS/Device/RK3588/Include/soc.h",
            "hal/lib/hal/src/hal_canfd.c",
        ),
    ),
    ManagedMapping(
        name="rockchip-device",
        sdk_prefix=PurePosixPath("device/rockchip"),
        overlay_prefix=PurePosixPath("sdk_overlay/device/rockchip"),
        firmware_prefix=None,
        files=_paths(
            ".chips/rk3588/amp_linux.its",
            "common/scripts/mk-amp.sh",
        ),
    ),
    ManagedMapping(
        name="linux-kernel",
        sdk_prefix=PurePosixPath("kernel-6.1/arch/arm64/boot/dts/rockchip"),
        overlay_prefix=PurePosixPath(
            "sdk_overlay/kernel-6.1/arch/arm64/boot/dts/rockchip"
        ),
        firmware_prefix=None,
        files=_paths(
            "rk3588-lubancat-5io-linux-amp.dts",
            "rk3588-lubancat-5-linux-amp.dts",
        ),
    ),
)


@dataclass(frozen=True)
class Comparison:
    scope: str
    status: str
    relative_path: PurePosixPath
    digests: Dict[str, str]
    side: Optional[str] = None


@dataclass(frozen=True)
class FileIdentity:
    device: int
    inode: int
    size: int
    mtime_ns: int
    digest: str


@dataclass(frozen=True)
class SyncAction:
    operation: str
    canonical_path: PurePosixPath
    destination_relative: PurePosixPath
    destination: Path
    source: Optional[Path] = None
    source_digest: Optional[str] = None
    destination_identity: Optional[FileIdentity] = None


def validate_relative_path(relative_path: PurePosixPath) -> None:
    value = str(relative_path)
    if (
        not value
        or relative_path.is_absolute()
        or ".." in relative_path.parts
        or ":" in relative_path.parts[0]
    ):
        raise ConfigurationError("managed path escapes its configured root: " + value)


def validate_mappings(mappings: Iterable[ManagedMapping]) -> None:
    for mapping in mappings:
        validate_relative_path(mapping.sdk_prefix)
        validate_relative_path(mapping.overlay_prefix)
        if mapping.firmware_prefix is not None:
            validate_relative_path(mapping.firmware_prefix)
        for relative_path in mapping.trees + mapping.files:
            validate_relative_path(relative_path)


def safe_path(root: Path, relative_path: PurePosixPath) -> Path:
    validate_relative_path(relative_path)
    resolved_root = root.resolve()
    candidate = root.joinpath(*relative_path.parts)
    resolved_candidate = candidate.resolve(strict=False)
    try:
        resolved_candidate.relative_to(resolved_root)
    except ValueError as exc:
        raise ConfigurationError(
            "managed path escapes its configured root: " + str(relative_path)
        ) from exc
    return candidate


def is_path_excluded(relative_path: PurePosixPath) -> bool:
    lowered_parts = tuple(part.lower() for part in relative_path.parts)
    if any(part in EXCLUDED_DIRECTORY_NAMES for part in lowered_parts[:-1]):
        return True
    name = lowered_parts[-1]
    if name.startswith(".sconsign"):
        return True
    return Path(name).suffix.lower() in EXCLUDED_SUFFIXES


def is_overlay_owned_path(
    mapping: ManagedMapping, relative_path: PurePosixPath
) -> bool:
    if mapping.name != PROJECT_MAPPING.name:
        return False
    return any(relative_path.match(pattern) for pattern in OVERLAY_OWNED_PATHS)


def is_binary_file(path: Path) -> bool:
    with path.open("rb") as stream:
        return b"\0" in stream.read(8192)


def _reject_symlink(path: Path, root: Path) -> None:
    if path.is_symlink():
        raise ConfigurationError("managed symlink is not allowed: " + str(path))
    resolved_root = root.resolve()
    try:
        path.resolve(strict=True).relative_to(resolved_root)
    except (OSError, ValueError) as exc:
        raise ConfigurationError("managed path escapes its configured root: " + str(path)) from exc


def _tree_candidates(base: Path, relative_tree: PurePosixPath) -> Set[PurePosixPath]:
    tree_root = safe_path(base, relative_tree)
    if not tree_root.exists():
        return set()
    if not tree_root.is_dir():
        raise ConfigurationError("managed tree is not a directory: " + str(tree_root))
    _reject_symlink(tree_root, base)

    candidates: Set[PurePosixPath] = set()
    for current_root, directory_names, file_names in os.walk(tree_root, followlinks=False):
        current = Path(current_root)
        kept_directories = []
        for directory_name in directory_names:
            directory = current / directory_name
            relative = PurePosixPath(directory.relative_to(base).as_posix())
            if is_path_excluded(relative):
                continue
            _reject_symlink(directory, base)
            kept_directories.append(directory_name)
        directory_names[:] = kept_directories

        for file_name in file_names:
            file_path = current / file_name
            relative = PurePosixPath(file_path.relative_to(base).as_posix())
            if is_path_excluded(relative):
                continue
            _reject_symlink(file_path, base)
            if file_path.is_file():
                candidates.add(relative)
    return candidates


def managed_candidates(base: Path, mapping: ManagedMapping) -> Set[PurePosixPath]:
    candidates = set(mapping.files)
    for relative_tree in mapping.trees:
        candidates.update(_tree_candidates(base, relative_tree))
    return candidates


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _stat_identity_fields(result: os.stat_result) -> Tuple[int, int, int, int]:
    return (result.st_dev, result.st_ino, result.st_size, result.st_mtime_ns)


def file_identity(path: Path, root: Path) -> FileIdentity:
    _reject_symlink(path, root)
    flags = os.O_RDONLY
    flags |= getattr(os, "O_BINARY", 0)
    flags |= getattr(os, "O_CLOEXEC", 0)
    flags |= getattr(os, "O_NOFOLLOW", 0)
    try:
        path_before = os.stat(path, follow_symlinks=False)
        descriptor = os.open(path, flags)
    except OSError as exc:
        raise ConfigurationError("managed file identity is unavailable: " + str(path)) from exc

    try:
        opened_before = os.fstat(descriptor)
        if not stat.S_ISREG(path_before.st_mode) or not stat.S_ISREG(opened_before.st_mode):
            raise ConfigurationError("managed path is not a regular file: " + str(path))
        if _stat_identity_fields(path_before) != _stat_identity_fields(opened_before):
            raise ConfigurationError("managed file changed while opening: " + str(path))

        digest = hashlib.sha256()
        os.lseek(descriptor, 0, os.SEEK_SET)
        for chunk in iter(lambda: os.read(descriptor, 1024 * 1024), b""):
            digest.update(chunk)

        opened_after = os.fstat(descriptor)
        path_after = os.stat(path, follow_symlinks=False)
        expected_fields = _stat_identity_fields(opened_before)
        if (
            expected_fields != _stat_identity_fields(opened_after)
            or expected_fields != _stat_identity_fields(path_after)
            or not stat.S_ISREG(path_after.st_mode)
        ):
            raise ConfigurationError("managed file changed while hashing: " + str(path))
        return FileIdentity(*expected_fields, digest.hexdigest())
    except OSError as exc:
        raise ConfigurationError("managed file changed while hashing: " + str(path)) from exc
    finally:
        os.close(descriptor)


def compare_mapping(
    scope: str,
    mapping: ManagedMapping,
    left_base: Path,
    left_label: str,
    right_base: Path,
    right_label: str,
) -> List[Comparison]:
    relative_paths = managed_candidates(left_base, mapping)
    relative_paths.update(managed_candidates(right_base, mapping))
    comparisons = []

    for relative_path in sorted(relative_paths, key=str):
        if is_path_excluded(relative_path):
            continue
        left_path = safe_path(left_base, relative_path)
        right_path = safe_path(right_base, relative_path)
        left_exists = left_path.is_file()
        right_exists = right_path.is_file()
        if not left_exists and not right_exists:
            continue
        if left_exists:
            _reject_symlink(left_path, left_base)
        if right_exists:
            _reject_symlink(right_path, right_base)
        if (left_exists and is_binary_file(left_path)) or (
            right_exists and is_binary_file(right_path)
        ):
            continue

        canonical_path = mapping.sdk_prefix / relative_path
        digests = {}
        if left_exists:
            digests[left_label] = sha256(left_path)
        if right_exists:
            digests[right_label] = sha256(right_path)

        if left_exists and right_exists:
            status = "identical" if digests[left_label] == digests[right_label] else "different"
            comparisons.append(Comparison(scope, status, canonical_path, digests))
        elif left_exists:
            comparisons.append(
                Comparison(scope, "missing", canonical_path, digests, side=right_label)
            )
        else:
            comparisons.append(
                Comparison(scope, "extra", canonical_path, digests, side=right_label)
            )
    return comparisons


def validate_repository_root(repo_root: Path) -> Path:
    root = repo_root.resolve()
    required = (root / FIRMWARE_PREFIX, root / PROJECT_OVERLAY_PREFIX)
    if not root.is_dir() or not all(path.is_dir() for path in required):
        raise ConfigurationError(
            "invalid repository root; expected firmware_rtthread_amp and sdk_overlay: "
            + str(repo_root)
        )
    return root


def validate_sdk_root(sdk_root: Path) -> Path:
    root = sdk_root.resolve()
    required_directories = [
        safe_path(root, mapping.sdk_prefix) for mapping in MANAGED_MAPPINGS
    ]
    required_directories.extend(
        safe_path(root, PROJECT_MAPPING.sdk_prefix / relative_tree)
        for relative_tree in PROJECT_MAPPING.trees
    )
    if not root.is_dir() or not all(path.is_dir() for path in required_directories):
        raise ConfigurationError(
            "invalid SDK root; expected a complete Generic_SDK tree: " + str(sdk_root)
        )
    return root


def mirror_comparisons(repo_root: Path) -> List[Comparison]:
    overlay = safe_path(repo_root, PROJECT_MAPPING.overlay_prefix)
    firmware = safe_path(repo_root, PROJECT_MAPPING.firmware_prefix)
    return compare_mapping(
        "mirror", PROJECT_MAPPING, overlay, "overlay", firmware, "firmware"
    )


def sdk_comparisons(repo_root: Path, sdk_root: Path) -> List[Comparison]:
    comparisons = []
    for mapping in MANAGED_MAPPINGS:
        sdk_base = safe_path(sdk_root, mapping.sdk_prefix)
        overlay_base = safe_path(repo_root, mapping.overlay_prefix)
        comparisons.extend(
            compare_mapping("sdk", mapping, sdk_base, "sdk", overlay_base, "overlay")
        )
    return comparisons


def _destination_mappings(
    repo_root: Path, mapping: ManagedMapping
) -> List[Tuple[Path, PurePosixPath]]:
    destinations = [
        (
            safe_path(repo_root, mapping.overlay_prefix),
            mapping.overlay_prefix,
        )
    ]
    if mapping.firmware_prefix is not None:
        destinations.append(
            (
                safe_path(repo_root, mapping.firmware_prefix),
                mapping.firmware_prefix,
            )
        )
    return destinations


def _merge_required_comparisons(repo_root: Path) -> List[Comparison]:
    conflicts = []
    for comparison in mirror_comparisons(repo_root):
        try:
            relative_path = comparison.relative_path.relative_to(PROJECT_SDK_PREFIX)
        except ValueError:
            continue
        if (
            comparison.status != "identical"
            and relative_path.parts
            and relative_path.parts[0] in MERGE_REQUIRED_DIRECTORIES
        ):
            conflicts.append(comparison)
    return conflicts


def _reject_merge_required(repo_root: Path) -> None:
    conflicts = _merge_required_comparisons(repo_root)
    if not conflicts:
        return
    lines = []
    for conflict in conflicts:
        fields = ["status=" + conflict.status]
        if conflict.side is not None:
            fields.append("side=" + conflict.side)
        for label in ("overlay", "firmware"):
            if label in conflict.digests:
                fields.append(f"{label}_sha256={conflict.digests[label]}")
        lines.append(
            "merge-required {} {}".format(
                conflict.relative_path.as_posix(), " ".join(fields)
            )
        )
    raise ConfigurationError("\n".join(lines))


def normalize_delete_allowlist(
    values: Iterable[object],
) -> Set[PurePosixPath]:
    normalized = set()
    for value in values:
        relative_path = PurePosixPath(str(value).replace("\\", "/"))
        validate_relative_path(relative_path)
        normalized.add(relative_path)
    return normalized


def build_sync_plan(
    repo_root: Path,
    sdk_root: Path,
    prune: bool = False,
    delete_allowlist: Iterable[object] = (),
) -> List[SyncAction]:
    _reject_merge_required(repo_root)
    allowed_deletions = normalize_delete_allowlist(delete_allowlist)
    if allowed_deletions and not prune:
        raise ConfigurationError("delete allowlist requires --prune")

    actions = []
    eligible_deletions = set()
    protected_destinations = set()
    for mapping in MANAGED_MAPPINGS:
        source_base = safe_path(sdk_root, mapping.sdk_prefix)
        source_candidates = managed_candidates(source_base, mapping)
        for destination_base, destination_prefix in _destination_mappings(
            repo_root, mapping
        ):
            relative_paths = set(source_candidates)
            relative_paths.update(managed_candidates(destination_base, mapping))
            for relative_path in sorted(relative_paths, key=str):
                if is_path_excluded(relative_path):
                    continue
                source = safe_path(source_base, relative_path)
                destination = safe_path(destination_base, relative_path)
                destination_relative = destination_prefix / relative_path
                if is_overlay_owned_path(mapping, relative_path):
                    if destination.is_file():
                        protected_destinations.add(destination_relative)
                    continue
                source_exists = source.is_file()
                destination_exists = destination.is_file()
                if not source_exists and not destination_exists:
                    continue
                if source_exists:
                    _reject_symlink(source, source_base)
                if destination_exists:
                    _reject_symlink(destination, destination_base)
                if (source_exists and is_binary_file(source)) or (
                    destination_exists and is_binary_file(destination)
                ):
                    continue

                canonical_path = mapping.sdk_prefix / relative_path
                if source_exists:
                    source_digest = sha256(source)
                    destination_identity = (
                        file_identity(destination, repo_root)
                        if destination_exists
                        else None
                    )
                    if (
                        destination_identity is not None
                        and destination_identity.digest == source_digest
                    ):
                        continue
                    actions.append(
                        SyncAction(
                            operation="copy",
                            canonical_path=canonical_path,
                            destination_relative=destination_relative,
                            destination=destination,
                            source=source,
                            source_digest=source_digest,
                            destination_identity=destination_identity,
                        )
                    )
                elif destination_exists and prune:
                    eligible_deletions.add(destination_relative)
                    if destination_relative not in allowed_deletions:
                        continue
                    actions.append(
                        SyncAction(
                            operation="delete",
                            canonical_path=canonical_path,
                            destination_relative=destination_relative,
                            destination=destination,
                            destination_identity=file_identity(
                                destination, repo_root
                            ),
                        )
                    )

    protected_requests = allowed_deletions & protected_destinations
    if protected_requests:
        paths = ", ".join(path.as_posix() for path in sorted(protected_requests, key=str))
        raise ConfigurationError("overlay-owned paths cannot be deleted: " + paths)
    unmatched_requests = allowed_deletions - eligible_deletions
    if unmatched_requests:
        paths = ", ".join(path.as_posix() for path in sorted(unmatched_requests, key=str))
        raise ConfigurationError("delete allowlist paths are not eligible for deletion: " + paths)
    return actions


def format_sync_action(action: SyncAction) -> str:
    canonical = action.canonical_path.as_posix()
    destination = action.destination_relative.as_posix()
    if action.operation == "copy":
        return f"copy {canonical} -> {destination} sha256={action.source_digest}"
    return f"delete {destination} (SDK no longer has {canonical})"


def print_sync_plan(actions: Sequence[SyncAction]) -> None:
    print("[dry-run]")
    if not actions:
        print("no changes")
        return
    for action in actions:
        print(format_sync_action(action))


def _validate_action_destination(action: SyncAction, repo_root: Path) -> Path:
    destination = safe_path(repo_root, action.destination_relative)
    if destination != action.destination:
        raise ConfigurationError("sync destination changed after planning")
    if action.destination_identity is None:
        if destination.exists() or destination.is_symlink():
            raise _target_changed(action)
        return destination
    try:
        current_identity = file_identity(destination, repo_root)
    except ConfigurationError as exc:
        raise _target_changed(action) from exc
    if current_identity != action.destination_identity:
        raise _target_changed(action)
    return destination


def _target_changed(action: SyncAction) -> ConfigurationError:
    return ConfigurationError(
        "sync target changed after planning: "
        + action.destination_relative.as_posix()
    )


_DIR_FD_FUNCTIONS = (os.open, os.stat, os.rename, os.unlink, os.link)
_HAS_DIR_FD = all(function in os.supports_dir_fd for function in _DIR_FD_FUNCTIONS)


@contextmanager
def _opened_directory(path: Path):
    if not _HAS_DIR_FD:
        yield None
        return
    flags = os.O_RDONLY | getattr(os, "O_CLOEXEC", 0) | getattr(os, "O_DIRECTORY", 0)
    try:
        descriptor = os.open(path, flags)
    except OSError as exc:
        raise ConfigurationError("could not open sync directory: " + str(path)) from exc
    try:
        yield descriptor
    finally:
        os.close(descriptor)


def _rename_entry(
    source_parent: Path,
    source_name: str,
    destination_parent: Path,
    destination_name: str,
    source_parent_fd: Optional[int],
    destination_parent_fd: Optional[int],
) -> None:
    if source_parent_fd is not None and destination_parent_fd is not None:
        os.rename(
            source_name,
            destination_name,
            src_dir_fd=source_parent_fd,
            dst_dir_fd=destination_parent_fd,
        )
        return
    os.rename(source_parent / source_name, destination_parent / destination_name)


def _link_entry(
    source_parent: Path,
    source_name: str,
    destination_parent: Path,
    destination_name: str,
    source_parent_fd: Optional[int],
    destination_parent_fd: Optional[int],
) -> None:
    options = {}
    if os.link in os.supports_follow_symlinks:
        options["follow_symlinks"] = False
    if source_parent_fd is not None and destination_parent_fd is not None:
        os.link(
            source_name,
            destination_name,
            src_dir_fd=source_parent_fd,
            dst_dir_fd=destination_parent_fd,
            **options,
        )
        return
    os.link(
        source_parent / source_name,
        destination_parent / destination_name,
        **options,
    )


def _unlink_entry(
    parent: Path, name: str, parent_fd: Optional[int]
) -> None:
    if parent_fd is not None:
        os.unlink(name, dir_fd=parent_fd)
        return
    os.unlink(parent / name)


def _entry_exists(parent: Path, name: str, parent_fd: Optional[int]) -> bool:
    try:
        if parent_fd is not None:
            os.stat(name, dir_fd=parent_fd, follow_symlinks=False)
        else:
            os.stat(parent / name, follow_symlinks=False)
        return True
    except FileNotFoundError:
        return False


def _restore_quarantined_entry(
    backup: Path,
    destination: Path,
    backup_parent_fd: Optional[int],
    destination_parent_fd: Optional[int],
) -> bool:
    if _entry_exists(destination.parent, destination.name, destination_parent_fd):
        return False
    try:
        _link_entry(
            backup.parent,
            backup.name,
            destination.parent,
            destination.name,
            backup_parent_fd,
            destination_parent_fd,
        )
    except FileExistsError:
        return False
    except OSError:
        return False
    try:
        _unlink_entry(backup.parent, backup.name, backup_parent_fd)
    except OSError:
        return False
    return True


def _attempt_restore_quarantine(backup: Path, destination: Path) -> bool:
    if not (backup.exists() or backup.is_symlink()):
        return True
    with _opened_directory(backup.parent) as backup_parent_fd:
        with _opened_directory(destination.parent) as destination_parent_fd:
            return _restore_quarantined_entry(
                backup,
                destination,
                backup_parent_fd,
                destination_parent_fd,
            )


def _cleanup_transaction_file(path: Path) -> None:
    if path.exists() or path.is_symlink():
        try:
            path.unlink()
        except OSError:
            pass


def _finish_transaction_directory(path: Path) -> None:
    try:
        path.rmdir()
    except OSError:
        pass


def revalidate_sync_targets(
    actions: Sequence[SyncAction], repo_root: Path
) -> None:
    for action in actions:
        if action.operation not in {"copy", "delete"}:
            raise ConfigurationError("unknown sync action: " + action.operation)
        _validate_action_destination(action, repo_root)


def atomic_copy(action: SyncAction, repo_root: Path) -> None:
    if action.source is None or action.source_digest is None:
        raise ConfigurationError("copy action has no SDK source")
    destination = _validate_action_destination(action, repo_root)
    destination.parent.mkdir(parents=True, exist_ok=True)
    _reject_symlink(destination.parent, repo_root)

    transaction = Path(
        tempfile.mkdtemp(prefix=".sync_rt_overlay-", dir=destination.parent)
    )
    temporary = transaction / "replacement"
    backup = transaction / "original"
    try:
        shutil.copyfile(action.source, temporary)
        shutil.copystat(action.source, temporary, follow_symlinks=False)
        with temporary.open("r+b") as stream:
            os.fsync(stream.fileno())
        if sha256(temporary) != action.source_digest:
            raise ConfigurationError(
                "temporary copy hash mismatch for " + action.canonical_path.as_posix()
            )
        replacement_identity = file_identity(temporary, repo_root)
        _validate_action_destination(action, repo_root)
        with _opened_directory(destination.parent) as destination_parent_fd:
            with _opened_directory(transaction) as transaction_fd:
                if action.destination_identity is not None:
                    try:
                        _rename_entry(
                            destination.parent,
                            destination.name,
                            transaction,
                            backup.name,
                            destination_parent_fd,
                            transaction_fd,
                        )
                    except OSError as exc:
                        raise _target_changed(action) from exc
                    try:
                        quarantined_identity = file_identity(backup, repo_root)
                    except ConfigurationError as exc:
                        _restore_quarantined_entry(
                            backup,
                            destination,
                            transaction_fd,
                            destination_parent_fd,
                        )
                        raise _target_changed(action) from exc
                    if quarantined_identity != action.destination_identity:
                        restored = _restore_quarantined_entry(
                            backup,
                            destination,
                            transaction_fd,
                            destination_parent_fd,
                        )
                        if not restored:
                            raise ConfigurationError(
                                str(_target_changed(action))
                                + "; replacement preserved at "
                                + str(backup)
                            )
                        raise _target_changed(action)

                try:
                    _link_entry(
                        transaction,
                        temporary.name,
                        destination.parent,
                        destination.name,
                        transaction_fd,
                        destination_parent_fd,
                    )
                except FileExistsError as exc:
                    raise _target_changed(action) from exc
                except OSError as exc:
                    raise ConfigurationError(
                        "could not install sync target: "
                        + action.destination_relative.as_posix()
                    ) from exc

                try:
                    installed_identity = file_identity(destination, repo_root)
                except ConfigurationError as exc:
                    raise _target_changed(action) from exc
                if installed_identity != replacement_identity:
                    raise _target_changed(action)

                if backup.exists():
                    if file_identity(backup, repo_root) != action.destination_identity:
                        raise _target_changed(action)
                    _unlink_entry(transaction, backup.name, transaction_fd)
                _unlink_entry(transaction, temporary.name, transaction_fd)
        _finish_transaction_directory(transaction)
    except Exception as exc:
        restored = _attempt_restore_quarantine(backup, destination)
        _cleanup_transaction_file(temporary)
        _finish_transaction_directory(transaction)
        if not restored and backup.exists():
            raise ConfigurationError(
                str(exc) + "; planned target preserved at " + str(backup)
            ) from exc
        raise


def delete_sync_action(action: SyncAction, repo_root: Path) -> None:
    if action.destination_identity is None:
        raise ConfigurationError("delete action has no planned target identity")
    destination = _validate_action_destination(action, repo_root)
    transaction = Path(
        tempfile.mkdtemp(prefix=".sync_rt_overlay-", dir=destination.parent)
    )
    backup = transaction / "original"
    try:
        with _opened_directory(destination.parent) as destination_parent_fd:
            with _opened_directory(transaction) as transaction_fd:
                try:
                    _rename_entry(
                        destination.parent,
                        destination.name,
                        transaction,
                        backup.name,
                        destination_parent_fd,
                        transaction_fd,
                    )
                except OSError as exc:
                    raise _target_changed(action) from exc
                try:
                    quarantined_identity = file_identity(backup, repo_root)
                except ConfigurationError as exc:
                    _restore_quarantined_entry(
                        backup,
                        destination,
                        transaction_fd,
                        destination_parent_fd,
                    )
                    raise _target_changed(action) from exc
                if quarantined_identity != action.destination_identity:
                    restored = _restore_quarantined_entry(
                        backup,
                        destination,
                        transaction_fd,
                        destination_parent_fd,
                    )
                    if not restored:
                        raise ConfigurationError(
                            str(_target_changed(action))
                            + "; replacement preserved at "
                            + str(backup)
                        )
                    raise _target_changed(action)
                if file_identity(backup, repo_root) != action.destination_identity:
                    raise _target_changed(action)
                _unlink_entry(transaction, backup.name, transaction_fd)
        _finish_transaction_directory(transaction)
    except Exception as exc:
        restored = _attempt_restore_quarantine(backup, destination)
        _finish_transaction_directory(transaction)
        if not restored and backup.exists():
            raise ConfigurationError(
                str(exc) + "; planned target preserved at " + str(backup)
            ) from exc
        raise


def apply_sync_plan(actions: Sequence[SyncAction], repo_root: Path) -> None:
    revalidate_sync_targets(actions, repo_root)
    print("[apply]")
    for action in actions:
        if action.operation == "copy":
            atomic_copy(action, repo_root)
        elif action.operation == "delete":
            delete_sync_action(action, repo_root)
        else:
            raise ConfigurationError("unknown sync action: " + action.operation)
        print("applied " + format_sync_action(action))


def format_comparison(comparison: Comparison) -> str:
    path = comparison.relative_path.as_posix()
    if comparison.status == "identical":
        digest = next(iter(comparison.digests.values()))
        return f"identical {path} sha256={digest}"
    if comparison.status == "different":
        preferred_order = ("sdk", "firmware", "overlay")
        fields = [
            f"{label}_sha256={comparison.digests[label]}"
            for label in preferred_order
            if label in comparison.digests
        ]
        return f"different {path} " + " ".join(fields)
    fields = [f"side={comparison.side}"]
    for label in ("sdk", "firmware", "overlay"):
        if label in comparison.digests:
            fields.append(f"{label}_sha256={comparison.digests[label]}")
    return f"{comparison.status} {path} " + " ".join(fields)


def print_report(scope: str, comparisons: Sequence[Comparison]) -> None:
    print(f"[{scope}]")
    for comparison in comparisons:
        print(format_comparison(comparison))
    counts = Counter(comparison.status for comparison in comparisons)
    print(
        "summary scope={} identical={} different={} missing={} extra={}".format(
            scope,
            counts["identical"],
            counts["different"],
            counts["missing"],
            counts["extra"],
        )
    )


def has_drift(comparisons: Iterable[Comparison]) -> bool:
    return any(comparison.status != "identical" for comparison in comparisons)


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Check the managed RT firmware and SDK overlay mirrors."
    )
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--check", action="store_true", help="run the read-only check")
    mode.add_argument(
        "--sync",
        action="store_true",
        help="plan synchronization from the SDK; dry-run unless --apply is also given",
    )
    parser.add_argument(
        "--sdk-root",
        type=Path,
        help="complete Generic_SDK root for checking all managed overlay mappings",
    )
    parser.add_argument(
        "--confirm",
        help="exact synchronization confirmation string",
    )
    parser.add_argument(
        "--apply",
        action="store_true",
        help="apply a --sync plan after printing the dry-run plan",
    )
    parser.add_argument(
        "--prune",
        action="store_true",
        help="plan allowlisted deletions for SDK-absent managed files",
    )
    parser.add_argument(
        "--prune-confirm",
        help="exact destructive prune confirmation string",
    )
    parser.add_argument(
        "--delete-allow",
        action="append",
        default=[],
        metavar="DESTINATION",
        help="exact repository-relative destination allowed for deletion; repeatable",
    )
    parser.add_argument(
        "--repo-root",
        type=Path,
        default=Path(__file__).resolve().parents[1],
        help=argparse.SUPPRESS,
    )
    return parser.parse_args(argv)


def validate_mode(args: argparse.Namespace) -> None:
    if args.sync:
        if args.sdk_root is None:
            raise ConfigurationError("--sync requires --sdk-root")
        if args.confirm != SYNC_CONFIRMATION:
            raise ConfigurationError(
                "--sync requires the exact confirmation: " + SYNC_CONFIRMATION
            )
        if args.prune:
            if args.prune_confirm != PRUNE_CONFIRMATION:
                raise ConfigurationError(
                    "--prune requires the exact confirmation: " + PRUNE_CONFIRMATION
                )
            if not args.delete_allow:
                raise ConfigurationError(
                    "--prune requires at least one --delete-allow destination"
                )
        elif args.prune_confirm is not None or args.delete_allow:
            raise ConfigurationError(
                "--prune-confirm and --delete-allow require --prune"
            )
        return
    if args.apply:
        raise ConfigurationError("--apply is only valid with --sync")
    if args.confirm is not None:
        raise ConfigurationError("--confirm is only valid with --sync")
    if args.prune:
        raise ConfigurationError("--prune is only valid with --sync")
    if args.prune_confirm is not None or args.delete_allow:
        raise ConfigurationError(
            "--prune-confirm and --delete-allow are only valid with --sync --prune"
        )


def main(argv: Optional[Sequence[str]] = None) -> int:
    try:
        validate_mappings(MANAGED_MAPPINGS)
        args = parse_args(argv)
        validate_mode(args)
        repo_root = validate_repository_root(args.repo_root)
        if args.sync:
            sdk_root = validate_sdk_root(args.sdk_root)
            actions = build_sync_plan(
                repo_root,
                sdk_root,
                prune=args.prune,
                delete_allowlist=args.delete_allow,
            )
            print_sync_plan(actions)
            if not args.apply:
                return 1 if actions else 0
            apply_sync_plan(actions, repo_root)
            mirror_results = mirror_comparisons(repo_root)
            sdk_results = sdk_comparisons(repo_root, sdk_root)
            print_report("mirror", mirror_results)
            print_report("sdk", sdk_results)
            return 1 if has_drift(mirror_results + sdk_results) else 0

        comparisons = mirror_comparisons(repo_root)
        print_report("mirror", comparisons)
        drift = has_drift(comparisons)
        if args.sdk_root is not None:
            sdk_root = validate_sdk_root(args.sdk_root)
            sdk_results = sdk_comparisons(repo_root, sdk_root)
            print_report("sdk", sdk_results)
            drift = drift or has_drift(sdk_results)
        return 1 if drift else 0
    except ConfigurationError as exc:
        print("error: " + str(exc), file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
