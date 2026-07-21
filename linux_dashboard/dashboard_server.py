#!/usr/bin/env python3
"""RK3588 AMP furniture measurement dashboard.

This first version intentionally uses only the Python standard library so it can
run on the LubanCat image without installing Flask/FastAPI.  Hardware-facing
readers are small and replaceable: mock data now, shared-memory ABI and live
camera data later.
"""

from __future__ import annotations

import argparse
import copy
import ctypes
import errno
import glob
import json
import math
import mmap
import os
import re
import select
import secrets
import shutil
import signal
import sys
import socket
import subprocess
import struct
import termios
import threading
import time
from io import BytesIO
from dataclasses import dataclass
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Callable
from urllib.request import urlopen
from urllib.parse import parse_qs, urlparse


APP_DIR = Path(__file__).resolve().parent
STATIC_DIR = APP_DIR / "static"
XTion_DIR = Path("/home/cat/xtion_demo")
VISION_CAPTURE_DIR = APP_DIR.parent / "linux_vision_capture"
DEFAULT_PLY = XTion_DIR / "merged_turntable.ply"
RESULTS_DIR = XTion_DIR / "sessions"


def resolve_measure_script(deployed_path: Path, repository_path: Path) -> Path:
    return deployed_path if deployed_path.is_file() else repository_path


MEASURE_SCRIPT = resolve_measure_script(
    XTion_DIR / "measure_aabb.py",
    VISION_CAPTURE_DIR / "measure_aabb.py",
)
for _vision_module_dir in (APP_DIR.parent, VISION_CAPTURE_DIR, XTion_DIR):
    if str(_vision_module_dir) not in sys.path:
        sys.path.insert(0, str(_vision_module_dir))
_capture_service_import_error = ""
try:
    # The board deployment lives in XTion_DIR. Prefer it so a stale repository
    # copy cannot silently run an older capture/measurement contract.
    from capture_session import FourAngleCaptureService
except Exception as deployment_exc:
    try:
        from linux_vision_capture.capture_session import FourAngleCaptureService
    except Exception as package_exc:
        FourAngleCaptureService = None
        _capture_service_import_error = (
            f"deployment import failed: {deployment_exc}; repository import failed: {package_exc}"
        )
VISION_MEDIA = {
    "rgb": XTion_DIR / "xtion_color_1280x1024.png",
    "depth": XTion_DIR / "xtion_depth_640x480.png",
    "pointcloud": XTion_DIR / "xtion_pointcloud_preview.png",
}
XTion_STREAM_STATUS_URL = os.environ.get("XTION_STREAM_STATUS_URL", "http://127.0.0.1:8080/status.json")
XTion_RGB_SNAPSHOT_URL = os.environ.get("XTION_RGB_SNAPSHOT_URL", "http://127.0.0.1:8080/snapshot.jpg")
XTion_DEPTH_SNAPSHOT_URL = os.environ.get("XTION_DEPTH_SNAPSHOT_URL", "http://127.0.0.1:8080/depth.jpg")
CAMERA_STREAM_STALE_MS = int(os.environ.get("RTPA_CAMERA_STREAM_STALE_MS", "3500"))
VISION_STATIC_MAX_AGE_S = int(os.environ.get("RTPA_VISION_STATIC_MAX_AGE_S", "8"))
VISION_ROI_MIN_PIXELS = int(os.environ.get("RTPA_VISION_ROI_MIN_PIXELS", "500"))
VISION_ROI_FOREGROUND_MAX = int(os.environ.get("RTPA_VISION_ROI_FOREGROUND_MAX", "40"))
VISION_TURNTABLE_DARK_MAX = int(os.environ.get("RTPA_VISION_TURNTABLE_DARK_MAX", "75"))
VISION_TURNTABLE_CHROMA_MAX = int(os.environ.get("RTPA_VISION_TURNTABLE_CHROMA_MAX", "70"))
VISION_ROI_LIVE_CACHE_MS = int(os.environ.get("RTPA_VISION_ROI_LIVE_CACHE_MS", "500"))
VISION_ROI_RGB_SCAN_MAX_WIDTH = int(os.environ.get("RTPA_VISION_ROI_RGB_SCAN_MAX_WIDTH", "240"))
VISION_ROI_OFFSET_X_PX = int(os.environ.get("RTPA_VISION_ROI_OFFSET_X_PX", "0"))
VISION_ROI_OFFSET_Y_PX = int(os.environ.get("RTPA_VISION_ROI_OFFSET_Y_PX", "0"))
VISION_ROI_EXPAND_PX = max(0, int(os.environ.get("RTPA_VISION_ROI_EXPAND_PX", "0")))
CAMERA_RESTART_FAILURE_LIMIT = int(os.environ.get("RTPA_CAMERA_RESTART_FAILURE_LIMIT", "3"))
CAMERA_RESTART_COOLDOWN_MS = int(os.environ.get("RTPA_CAMERA_RESTART_COOLDOWN_MS", "60000"))
CAMERA_RESTART_BACKOFF_MAX_MS = int(os.environ.get("RTPA_CAMERA_RESTART_BACKOFF_MAX_MS", "300000"))
CAMERA_RESTART_TIMEOUT_S = max(90.0, float(os.environ.get("RTPA_CAMERA_RESTART_TIMEOUT_S", "90")))
CAMERA_PORT_CYCLE_ENABLED = os.environ.get("RTPA_CAMERA_PORT_CYCLE_ENABLED", "1").lower() not in {
    "0", "false", "no", "off",
}
CAMERA_RESTART_ATTEMPT_LIMIT = max(
    3 if CAMERA_PORT_CYCLE_ENABLED else 2,
    int(os.environ.get("RTPA_CAMERA_RESTART_ATTEMPT_LIMIT", "3")),
)
CAMERA_MONITOR_INTERVAL_S = max(0.1, float(os.environ.get("RTPA_CAMERA_MONITOR_INTERVAL_S", "1.0")))
XTION_RECOVERY_STATUS_FILE = Path(os.environ.get("XTION_RECOVERY_STATUS_FILE", "/run/xtion/recovery-status"))
XTION_USB_DEVICE_SYSFS = Path(os.environ.get("XTION_USB_DEVICE_SYSFS", "/sys/bus/usb/devices/3-1"))
VBUS_POWER_CYCLE_REQUIRED = "VBUS_POWER_CYCLE_REQUIRED"
XTION_PORT_CYCLE_ATTEMPTED = "XTION_PORT_CYCLE_ATTEMPTED"
VBUS_POWER_CYCLE_REASON = (
    "device=3-1 safe software logic reset failed after descriptor timeout (-110) and enumeration failure; "
    "the dedicated Xtion root-port cycle could not restore enumeration and automatic recovery is blocked; "
    "authorized/disable is not a physical 5V power cut. If hardware has no controllable VBUS, "
    "physically disconnect camera power (VBUS_POWER_CYCLE_REQUIRED)."
)
XTION_PORT_CYCLE_ATTEMPTED_REASON = (
    "the dedicated Xtion root-port cycle has already been attempted for this fault; "
    "another cycle is forbidden until RGB/Depth recovery is confirmed"
)
DMESG_WINDOW_UNAVAILABLE = "DMESG_WINDOW_UNAVAILABLE"
DMESG_WINDOW_UNAVAILABLE_REASON = (
    "无法建立 dmesg 判定窗口，不能可靠判断 USB 恢复；"
    "已停止相机自动恢复重试，请先恢复可靠的内核日志时间戳判定条件后再手动处理。"
)
def rtpa_tool_dir_candidates() -> list[Path]:
    candidates: list[Path] = []
    env_dir = os.environ.get("RTPA_DASHBOARD_TOOL_DIR") or os.environ.get("RTPA_TOOL_DIR")
    if env_dir:
        candidates.append(Path(env_dir))
    candidates.extend(
        [
            APP_DIR / "tools",
            APP_DIR.parents[1] / "bsp" / "rockchip" / "rk3588-64" / "tools",
            Path("/home/cat/rtpa_tools/bsp/rockchip/rk3588-64/tools"),
        ]
    )
    return candidates


def resolve_rtpa_tool_dir() -> Path:
    for candidate in rtpa_tool_dir_candidates():
        if (candidate / "rtpa_motor.py").exists():
            return candidate
    return rtpa_tool_dir_candidates()[0]


RTPA_TOOL_DIR = resolve_rtpa_tool_dir()
RTPA_SHM_DEFAULT_BASE = int(os.environ.get("RTPA_SHM_BASE", "0x07800000"), 0)
RTPA_SHM_DEFAULT_SIZE = int(os.environ.get("RTPA_SHM_SIZE", "0x00400000"), 0)
RTPA_SYSTEM_STATS_OFFSET = 0x0A00
RTPA_SYSTEM_STATS_SIZE = 256
RTPA_SYSTEM_STATS_MAGIC = 0x53595352
RTPA_SYSTEM_STATS_UNSUPPORTED = 0xFFFFFFFF
RTPA_SYSTEM_STATS_U32_FORMAT = "<20I"
RTPA_MSH_CMD_MAX = 80
RTPA_MSH_TIMEOUT_DEFAULT_MS = 5000
RTPA_MSH_TIMEOUT_MIN_MS = 500
RTPA_MSH_TIMEOUT_MAX_MS = 8000
RTPA_MSH_CONSOLE_PROBE_TIMEOUT_S = 0.8
RTPA_MSH_CONFIRM_TTL_MS = 30000
HEIGHT_MIN_MM = 0.0
HEIGHT_MAX_MM = 399.0
TURNTABLE_MIN_DEG = -180.0
TURNTABLE_MAX_DEG = 180.0
PAN_MIN_DEG = -78.0
PAN_MAX_DEG = 78.0
TILT_MIN_DEG = -53.0
TILT_MAX_DEG = 83.0
GIMBAL_SAFE_HEIGHT_MAX_MM = 20.0
GIMBAL_SAFE_TILT_MIN_DEG = -0.5
GIMBAL_SAFE_TILT_EPS_DEG = 5.0
GIMBAL_SAFE_PAN_LIMIT_DEG = 30.0
GIMBAL_SAFE_PAN_WORKING_LIMIT_DEG = 28.0
GIMBAL_HIGH_TILT_MIN_DEG = 65.0
GIMBAL_HIGH_TILT_RELEASE_DEG = 60.0
GIMBAL_HIGH_TILT_PAN_LIMIT_DEG = 1.0
STEPPER_POSITION_WARNING_DEG = float(os.environ.get("RTPA_STEPPER_POSITION_WARNING_DEG", "0.3"))
HEIGHT_POSITION_WARNING_MM = float(os.environ.get("RTPA_HEIGHT_POSITION_WARNING_MM", "0.1"))
GIMBAL_POSITION_WARNING_DEG = float(os.environ.get("RTPA_GIMBAL_POSITION_WARNING_DEG", "0.5"))
GIMBAL_TRIM_CONFIRM_TIMEOUT_MS = int(os.environ.get("RTPA_GIMBAL_TRIM_CONFIRM_TIMEOUT_MS", "150"))
GIMBAL_TRIM_SETTLE_MS = int(os.environ.get("RTPA_GIMBAL_TRIM_SETTLE_MS", "80"))
GIMBAL_TRIM_RETRY_LIMIT = int(os.environ.get("RTPA_GIMBAL_TRIM_RETRY_LIMIT", "2"))
HEIGHT_HOME_SAFE_TILT_MIN_DEG = 0.0
HEIGHT_HOME_SAFE_TILT_DEG = float(os.environ.get("RTPA_HEIGHT_HOME_SAFE_TILT_DEG", "1.0"))
HEIGHT_HOME_GIMBAL_CONFIRM_TIMEOUT_MS = int(
    os.environ.get("RTPA_HEIGHT_HOME_GIMBAL_CONFIRM_TIMEOUT_MS", "5000")
)
HEIGHT_ZERO_NEAR_HOME_MM = 1.0
HEIGHT_ZERO_SNAP_MM = 0.1
HEIGHT_ZERO_RELEASE_MM = 1.0
HEIGHT_ZERO_RELEASE_TOLERANCE_MM = 0.2
HEIGHT_ZERO_CONFIRM_TIMEOUT_MS = 500
HEIGHT_HOME_CONFIRM_TIMEOUT_MS = int(os.environ.get("RTPA_HEIGHT_HOME_CONFIRM_TIMEOUT_MS", "65000"))
HEIGHT_HOME_WEB_CONFIRM_TIMEOUT_MS = int(os.environ.get("RTPA_HEIGHT_HOME_WEB_CONFIRM_TIMEOUT_MS", "600"))
HEIGHT_HOME_BACKGROUND_CONFIRM_TIMEOUT_MS = int(
    os.environ.get("RTPA_HEIGHT_HOME_BACKGROUND_CONFIRM_TIMEOUT_MS", "65000")
)
HEIGHT_HOME_BACKGROUND_POLL_MS = 100
MOTION_INFLIGHT_MAX_AGE_MS = int(os.environ.get("RTPA_MOTION_INFLIGHT_MAX_AGE_MS", "35000"))
MOTION_INFLIGHT_STALL_MS = int(os.environ.get("RTPA_MOTION_INFLIGHT_STALL_MS", "5000"))
HEIGHT_SEGMENT_MAX_MM = float(os.environ.get("RTPA_HEIGHT_SEGMENT_MAX_MM", "1.0"))
HEIGHT_SEGMENT_CONFIRM_TIMEOUT_MS = int(os.environ.get("RTPA_HEIGHT_SEGMENT_CONFIRM_TIMEOUT_MS", "8000"))
MOTION_DISPATCH_GRACE_MS = 500
MOTION_DISPATCH_POLL_MS = 50
MOTION_STOPPED_CONFIRM_MS = int(os.environ.get("RTPA_MOTION_STOPPED_CONFIRM_MS", "2500"))
TURNTABLE_CONFIRM_TIMEOUT_MS = int(os.environ.get("RTPA_TURNTABLE_CONFIRM_TIMEOUT_MS", "30000"))
LINKAGE_SCAN_START_TIMEOUT_MS = int(os.environ.get("RTPA_LINKAGE_SCAN_START_TIMEOUT_MS", "120000"))
LINKAGE_CAPTURE_DONE_ACK_TIMEOUT_MS = int(
    os.environ.get("RTPA_LINKAGE_CAPTURE_DONE_ACK_TIMEOUT_MS", "500")
)
LINKAGE_CAPTURE_DONE_RETRY_LIMIT = int(
    os.environ.get("RTPA_LINKAGE_CAPTURE_DONE_RETRY_LIMIT", "2")
)
LINKAGE_CAPTURE_DONE_POLL_MS = int(os.environ.get("RTPA_LINKAGE_CAPTURE_DONE_POLL_MS", "10"))
SCAN_CAPTURE_POSE_TIMEOUT_MS = int(os.environ.get("RTPA_SCAN_CAPTURE_POSE_TIMEOUT_MS", "70000"))
SCAN_CAPTURE_SAFE_PAN_TILT_DEG = float(os.environ.get("RTPA_SCAN_CAPTURE_SAFE_PAN_TILT_DEG", "60"))
TURNTABLE_RELATIVE_MIN_DEG = -90.0
TURNTABLE_RELATIVE_MAX_DEG = 90.0
RTPA_LINKAGE_TASK_SCAN4 = 1
RTPA_LINKAGE_STATE_WAIT_CAPTURE_DONE = 6
RTPA_LINKAGE_STATE_DONE = 8
RTPA_LINKAGE_STATE_FAULT = 9
RTPA_LINKAGE_STATE_ABORTED = 10
RTPA_GIMBAL_AXIS_FLAG_FAULT = 1 << 1
RTPA_GIMBAL_AXIS_FLAG_ESTOP = 1 << 2
HEIGHT_RELATIVE_ACTIONS = {
    "height-up-25": 25.0,
    "height-up-50": 50.0,
    "height-up-75": 75.0,
    "height-up-100": 100.0,
    "height-down-25": -25.0,
    "height-down-50": -50.0,
    "height-down-75": -75.0,
    "height-down-100": -100.0,
}
MSH_READONLY_COMMANDS = {
    "help",
    "free",
    "ps",
    "version",
    "list_thread",
    "mks_status",
    "mks_dual_status",
    "mks_read0",
    "mks_read1",
    "mks_stall0",
    "mks_stall1",
    "mks_stallraw1",
    "mks_version1",
    "mks_homestat1",
    "mks_diag1",
    "mks_diag_matrix",
    "mks_probe0",
    "mks_probe1",
    "mks_probe0_250k",
    "mks_probe0_500k",
    "mks_probe0_1m",
    "mks_probe1_250k",
    "mks_probe1_500k",
    "mks_probe1_1m",
    "mks_p0_6b",
    "mks_p1_6b",
    "mks_scan500",
    "mks_scan500_6b",
    "gimbal_status",
    "gimbal_scanid",
    "gimbal_ping",
    "gimbal_pingid",
    "gimbal_pins",
    "gimbal_uart_diag",
    "gimbal_estop_diag",
    "gimbal_angle",
    "rtpa_shm_dump",
    "rtpa_linkage_status",
}
MSH_MUTATING_COMMANDS = {
    "mks_clear_stall_once1",
    "mks_dis1",
    "mks_reboot0",
    "mks_reboot1",
}
MSH_READONLY_PREFIXES: tuple[str, ...] = ()
MSH_LINKAGE_STOP_ABORT_COMMANDS = {
    "gimbal_stop",
    "mks_dual_stop",
    "mks_stop",
    "mks_stop0",
    "mks_stop1",
    "rtpa_linkage_abort",
}
msh_confirmations: dict[str, dict[str, Any]] = {}
msh_confirmation_lock = threading.RLock()
msh_console_cache_lock = threading.RLock()
msh_console_cache: dict[str, Any] = {
    "ok": False,
    "available": False,
    "output": "",
    "write_seq": 0,
    "dropped": 0,
    "error": "MSH console cache not ready",
    "cached": True,
    "refreshing": False,
}
msh_console_refreshing = False
MSH_CONSOLE_CACHE_TTL_MS = int(os.environ.get("RTPA_MSH_CONSOLE_CACHE_TTL_MS", "1000"))


def monotonic_ms() -> int:
    return int(time.monotonic() * 1000)


def now_text() -> str:
    return time.strftime("%Y-%m-%d %H:%M:%S")


def read_text(path: Path, default: str = "") -> str:
    try:
        return path.read_text(encoding="utf-8").strip()
    except OSError:
        return default


def run_command(args: list[str], timeout: float = 1.0) -> str:
    try:
        completed = subprocess.run(
            args,
            check=False,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            timeout=timeout,
        )
        return completed.stdout.strip()
    except Exception:
        return ""


def read_xtion_stream_status(timeout: float = 0.35) -> dict[str, Any]:
    try:
        with urlopen(XTion_STREAM_STATUS_URL, timeout=timeout) as response:
            raw = response.read(4096)
        payload = json.loads(raw.decode("utf-8"))
        if isinstance(payload, dict):
            return payload
    except Exception:
        pass
    return {}


def _permille_to_percent(value: int) -> float | None:
    if value == RTPA_SYSTEM_STATS_UNSUPPORTED:
        return None
    return round(value / 10.0, 1)


def decode_rtthread_runtime(raw: bytes) -> dict[str, Any]:
    if len(raw) < struct.calcsize(RTPA_SYSTEM_STATS_U32_FORMAT):
        return {"available": False, "error": "short system stats ABI"}

    values = struct.unpack_from(RTPA_SYSTEM_STATS_U32_FORMAT, raw)
    (
        magic,
        version,
        size,
        update_seq,
        heartbeat,
        updated_tick,
        uptime_ms,
        tick_hz,
        boot_count,
        cpu_usage_permille,
        cpu_idle_permille,
        thread_count,
        active_thread_count,
        heap_total_bytes,
        heap_used_bytes,
        heap_free_bytes,
        heap_max_used_bytes,
        heap_usage_permille,
        worker_flags,
        last_error,
    ) = values

    if magic != RTPA_SYSTEM_STATS_MAGIC:
        return {
            "available": False,
            "magic": f"0x{magic:08x}",
            "error": "system stats ABI not present",
        }

    return {
        "available": True,
        "version": version,
        "size": size,
        "update_seq": update_seq,
        "heartbeat": heartbeat,
        "updated_tick": updated_tick,
        "uptime_s": round(uptime_ms / 1000.0, 1),
        "tick_hz": tick_hz,
        "boot_count": boot_count,
        "cpu_usage_percent": _permille_to_percent(cpu_usage_permille),
        "cpu_idle_percent": _permille_to_percent(cpu_idle_permille),
        "thread_count": thread_count,
        "active_thread_count": active_thread_count,
        "heap_total_bytes": heap_total_bytes,
        "heap_used_bytes": heap_used_bytes,
        "heap_free_bytes": heap_free_bytes,
        "heap_max_used_bytes": heap_max_used_bytes,
        "heap_usage_percent": _permille_to_percent(heap_usage_permille),
        "worker_flags": worker_flags,
        "last_error": last_error,
    }


def _read_rtthread_runtime_direct() -> dict[str, Any]:
    lib_path = RTPA_TOOL_DIR / "librtpa_motor.so"
    try:
        lib = ctypes.CDLL(str(lib_path))
    except OSError as exc:
        return {"available": False, "error": f"load {lib_path}: {exc}"}

    ctx = ctypes.c_void_p()
    lib.rtpa_motor_open.argtypes = [ctypes.POINTER(ctypes.c_void_p), ctypes.c_void_p]
    lib.rtpa_motor_open.restype = ctypes.c_int
    lib.rtpa_motor_close.argtypes = [ctypes.c_void_p]
    lib.rtpa_motor_close.restype = None

    try:
        get_system_stats = lib.rtpa_motor_get_system_stats
    except AttributeError as exc:
        return {"available": False, "error": f"system stats C API missing: {exc}"}

    get_system_stats.argtypes = [ctypes.c_void_p, ctypes.c_void_p]
    get_system_stats.restype = ctypes.c_int

    ret = lib.rtpa_motor_open(ctypes.byref(ctx), None)
    if ret != 0:
        return {"available": False, "error": f"rtpa_motor_open failed: {ret}"}

    try:
        raw = ctypes.create_string_buffer(RTPA_SYSTEM_STATS_SIZE)
        ret = get_system_stats(ctx, ctypes.byref(raw))
        if ret != 0:
            return {"available": False, "error": f"rtpa_motor_get_system_stats failed: {ret}"}
        return decode_rtthread_runtime(raw.raw)
    finally:
        lib.rtpa_motor_close(ctx)


def _msh_exec_direct(command: str, timeout_ms: int) -> dict[str, Any]:
    sys.path.insert(0, str(RTPA_TOOL_DIR))
    from rtpa_motor import RtpaMotor

    with RtpaMotor() as motor:
        return motor.msh_exec(command, timeout_ms=timeout_ms)


def _msh_console_log_direct() -> dict[str, Any]:
    sys.path.insert(0, str(RTPA_TOOL_DIR))
    from rtpa_motor import RtpaMotor

    with RtpaMotor() as motor:
        return motor.msh_console_log()


def _msh_signal_name(returncode: int) -> str:
    if returncode >= 0:
        return str(returncode)
    signo = -returncode
    try:
        return signal.Signals(signo).name
    except ValueError:
        return f"signal {signo}"


def run_msh_exec_probe(command: str, timeout_ms: int) -> dict[str, Any]:
    timeout_s = max(1.0, timeout_ms / 1000.0 + 1.5)
    try:
        result = subprocess.run(
            [
                sys.executable,
                str(Path(__file__).resolve()),
                "--msh-exec-probe",
                command,
                "--msh-timeout-ms",
                str(timeout_ms),
            ],
            check=False,
            capture_output=True,
            text=True,
            timeout=timeout_s,
        )
    except subprocess.TimeoutExpired:
        return {
            "ok": False,
            "status": "probe-timeout",
            "result": -errno.ETIMEDOUT,
            "output": "MSH request timed out in Linux helper process.\n",
            "truncated": False,
        }

    stdout = (result.stdout or "").strip()
    if result.returncode != 0:
        error = (result.stderr or "").strip()
        if result.returncode < 0:
            error = f"MSH ABI helper crashed with {_msh_signal_name(result.returncode)}"
        return {
            "ok": False,
            "status": "probe-crashed" if result.returncode < 0 else "probe-failed",
            "result": result.returncode,
            "output": (error or f"MSH helper failed: returncode={result.returncode}") + "\n",
            "truncated": False,
        }

    try:
        payload = json.loads(stdout or "{}")
    except json.JSONDecodeError as exc:
        return {
            "ok": False,
            "status": "probe-json-error",
            "result": -errno.EPROTO,
            "output": f"MSH helper returned invalid JSON: {exc}\n{stdout}\n",
            "truncated": False,
        }
    if isinstance(payload, dict):
        return payload
    return {
        "ok": False,
        "status": "probe-json-type-error",
        "result": -errno.EPROTO,
        "output": "MSH helper returned a non-object JSON payload.\n",
        "truncated": False,
    }


def _run_msh_console_log_probe_once() -> dict[str, Any]:
    try:
        result = subprocess.run(
            [sys.executable, str(Path(__file__).resolve()), "--msh-console-probe"],
            check=False,
            capture_output=True,
            text=True,
            timeout=RTPA_MSH_CONSOLE_PROBE_TIMEOUT_S,
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        return {
            "ok": False,
            "available": False,
            "output": "",
            "write_seq": 0,
            "dropped": 0,
            "error": f"MSH console probe failed: {exc}",
        }

    if result.returncode != 0:
        error = (result.stderr or "").strip()
        if result.returncode < 0:
            error = f"MSH console helper crashed with {_msh_signal_name(result.returncode)}"
        return {
            "ok": False,
            "available": False,
            "output": "",
            "write_seq": 0,
            "dropped": 0,
            "error": error or f"MSH console helper failed: returncode={result.returncode}",
        }

    try:
        payload = json.loads(result.stdout or "{}")
    except json.JSONDecodeError as exc:
        return {
            "ok": False,
            "available": False,
            "output": "",
            "write_seq": 0,
            "dropped": 0,
            "error": f"MSH console helper returned invalid JSON: {exc}",
        }
    if isinstance(payload, dict):
        return payload
    return {
        "ok": False,
        "available": False,
        "output": "",
        "write_seq": 0,
        "dropped": 0,
        "error": "MSH console helper returned a non-object JSON payload",
    }


def _msh_console_refresh_worker() -> None:
    global msh_console_refreshing
    try:
        result = _run_msh_console_log_probe_once()
        result["cached"] = True
        result["refreshing"] = False
        result["cached_at_ms"] = monotonic_ms()
        with msh_console_cache_lock:
            msh_console_cache.clear()
            msh_console_cache.update(result)
    finally:
        with msh_console_cache_lock:
            msh_console_refreshing = False


def run_msh_console_log_probe() -> dict[str, Any]:
    global msh_console_refreshing
    now_ms = monotonic_ms()
    should_refresh = False
    with msh_console_cache_lock:
        cached_at = int(msh_console_cache.get("cached_at_ms", 0) or 0)
        if (now_ms - cached_at) >= MSH_CONSOLE_CACHE_TTL_MS and not msh_console_refreshing:
            msh_console_refreshing = True
            should_refresh = True
        result = dict(msh_console_cache)
        result["cached"] = True
        result["refreshing"] = msh_console_refreshing

    if should_refresh:
        thread = threading.Thread(target=_msh_console_refresh_worker, name="msh_console_refresh", daemon=True)
        thread.start()

    return result


def read_rtthread_runtime() -> dict[str, Any]:
    try:
        result = subprocess.run(
            [sys.executable, str(Path(__file__).resolve()), "--rtthread-runtime-probe"],
            check=False,
            capture_output=True,
            text=True,
            timeout=RTPA_MSH_CONSOLE_PROBE_TIMEOUT_S,
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        return {"available": False, "error": f"system stats probe failed: {exc}"}

    if result.returncode != 0:
        return {
            "available": False,
            "error": f"system stats probe crashed: returncode={result.returncode}",
        }

    try:
        data = json.loads(result.stdout or "{}")
    except json.JSONDecodeError as exc:
        return {"available": False, "error": f"system stats probe invalid JSON: {exc}"}
    if isinstance(data, dict):
        return data
    return {"available": False, "error": "system stats probe returned non-object JSON"}


def read_thermal() -> dict[str, float]:
    temps: dict[str, float] = {}
    for zone in sorted(Path("/sys/class/thermal").glob("thermal_zone*")):
        name = read_text(zone / "type", zone.name).replace("-thermal", "")
        raw = read_text(zone / "temp")
        try:
            temps[name] = round(float(raw) / 1000.0, 1)
        except ValueError:
            continue
    return temps


def read_memory() -> dict[str, int]:
    info: dict[str, int] = {}
    for line in read_text(Path("/proc/meminfo")).splitlines():
        parts = line.split()
        if len(parts) >= 2 and parts[0].rstrip(":") in {"MemTotal", "MemAvailable"}:
            info[parts[0].rstrip(":")] = int(parts[1])
    return info


def read_uptime() -> float:
    raw = read_text(Path("/proc/uptime"))
    try:
        return round(float(raw.split()[0]), 1)
    except Exception:
        return 0.0


def _read_cpu_times() -> tuple[int, int] | None:
    raw = read_text(Path("/proc/stat"))
    first = raw.splitlines()[0] if raw else ""
    parts = first.split()
    if len(parts) < 8 or parts[0] != "cpu":
        return None
    try:
        values = [int(part) for part in parts[1:]]
    except ValueError:
        return None
    idle = values[3] + (values[4] if len(values) > 4 else 0)
    total = sum(values)
    return total, idle


def read_cpu_usage_percent(sample_s: float = 0.08) -> float:
    start = _read_cpu_times()
    if start is None:
        return 0.0
    time.sleep(sample_s)
    end = _read_cpu_times()
    if end is None:
        return 0.0
    total_delta = end[0] - start[0]
    idle_delta = end[1] - start[1]
    if total_delta <= 0:
        return 0.0
    busy = max(0, total_delta - idle_delta)
    return round(busy * 100.0 / total_delta, 1)


def read_loadavg() -> dict[str, float]:
    parts = read_text(Path("/proc/loadavg")).split()
    keys = ("1m", "5m", "15m")
    out: dict[str, float] = {}
    for key, value in zip(keys, parts[:3]):
        try:
            out[key] = round(float(value), 2)
        except ValueError:
            out[key] = 0.0
    return out


def read_cpu_freqs() -> dict[str, int]:
    freqs: dict[str, int] = {}
    for policy in sorted(Path("/sys/devices/system/cpu/cpufreq").glob("policy*")):
        raw = read_text(policy / "scaling_cur_freq")
        if not raw:
            continue
        try:
            freqs[policy.name] = int(raw)
        except ValueError:
            continue
    return freqs


def _read_devfreq_load(path: Path) -> float | None:
    raw = read_text(path / "load")
    if raw:
        match = re.search(r"(\d+(?:\.\d+)?)", raw)
        if match:
            try:
                return round(float(match.group(1)), 1)
            except ValueError:
                pass

    busy_raw = read_text(path / "busy_time")
    total_raw = read_text(path / "total_time")
    try:
        busy = float(busy_raw)
        total = float(total_raw)
    except ValueError:
        return None
    if total <= 0:
        return None
    return round(min(100.0, max(0.0, busy * 100.0 / total)), 1)


def _read_devfreq_freq(path: Path) -> int | None:
    raw = read_text(path / "cur_freq")
    try:
        return int(raw)
    except ValueError:
        return None


def _open_device_users(device_paths: list[Path]) -> list[dict[str, Any]]:
    targets = {str(path) for path in device_paths if path.exists()}
    if not targets:
        return []

    users: list[dict[str, Any]] = []
    seen: set[tuple[int, str]] = set()
    for proc in Path("/proc").iterdir():
        if not proc.name.isdigit():
            continue
        fd_dir = proc / "fd"
        if not fd_dir.exists():
            continue
        try:
            pid = int(proc.name)
            name = read_text(proc / "comm", proc.name)
            for fd in fd_dir.iterdir():
                try:
                    target = os.readlink(fd)
                except OSError:
                    continue
                if target not in targets:
                    continue
                key = (pid, target)
                if key in seen:
                    continue
                seen.add(key)
                users.append({"pid": pid, "name": name, "device": target})
        except OSError:
            continue
    return users


def read_peripheral_status() -> dict[str, dict[str, Any]]:
    devices = {
        "gpu": {
            "devfreq": Path("/sys/class/devfreq/fb000000.gpu"),
            "device_paths": [Path("/dev/dri/renderD128"), Path("/dev/dri/card0"), Path("/dev/mali0")],
        },
        "npu": {
            "devfreq": Path("/sys/class/devfreq/fdab0000.npu"),
            "device_paths": [Path("/dev/dri/renderD129"), Path("/dev/dri/card1")],
        },
    }
    status: dict[str, dict[str, Any]] = {}
    for name, cfg in devices.items():
        path = cfg["devfreq"]
        users = _open_device_users(cfg["device_paths"])
        driver_load = _read_devfreq_load(path) if path.exists() else None
        # RK3588 RKNPU devfreq can report a stale 100% load even when no process
        # has the RKNPU DRM node open. Keep the raw driver value for diagnosis,
        # but expose the operator-facing load as idle in that case.
        load = 0.0 if name == "npu" and driver_load is not None and not users else driver_load
        status[name] = {
            "available": path.exists(),
            "load_percent": load,
            "driver_load_percent": driver_load,
            "cur_freq_hz": _read_devfreq_freq(path) if path.exists() else None,
            "governor": read_text(path / "governor") if path.exists() else "",
            "active": bool(users),
            "users": users,
        }
    return status


def default_system_status() -> dict[str, Any]:
    return {
        "cpu": {
            "usage_percent": None,
            "freq_khz": {},
        },
        "loadavg": {"1m": 0.0, "5m": 0.0, "15m": 0.0},
        "peripherals": {
            "gpu": {
                "available": False,
                "load_percent": None,
                "driver_load_percent": None,
                "cur_freq_hz": None,
                "governor": "",
                "active": False,
                "users": [],
            },
            "npu": {
                "available": False,
                "load_percent": None,
                "driver_load_percent": None,
                "cur_freq_hz": None,
                "governor": "",
                "active": False,
                "users": [],
            },
        },
    }


SYSTEM_STATUS_CACHE_TTL_MS = int(os.environ.get("RTPA_SYSTEM_STATUS_CACHE_TTL_MS", "5000"))
system_status_cache_lock = threading.RLock()
system_status_cache: dict[str, Any] = {
    "status": default_system_status(),
    "cached_at_ms": 0,
    "refreshing": False,
}


def _read_system_status_direct() -> dict[str, Any]:
    return {
        "cpu": {
            "usage_percent": read_cpu_usage_percent(),
            "freq_khz": read_cpu_freqs(),
        },
        "loadavg": read_loadavg(),
        "peripherals": read_peripheral_status(),
    }


def _system_status_refresh_worker() -> None:
    try:
        status = _read_system_status_direct()
    except Exception as exc:
        with system_status_cache_lock:
            cached = dict(system_status_cache.get("status") or default_system_status())
            cached["error"] = str(exc)
            system_status_cache.update({"status": cached, "refreshing": False})
        return
    with system_status_cache_lock:
        system_status_cache.update(
            {
                "status": status,
                "cached_at_ms": monotonic_ms(),
                "refreshing": False,
            }
        )


def read_system_status() -> dict[str, Any]:
    now_ms = monotonic_ms()
    start_refresh = False
    with system_status_cache_lock:
        cached_at = int(system_status_cache.get("cached_at_ms", 0) or 0)
        refreshing = bool(system_status_cache.get("refreshing", False))
        if not refreshing and (cached_at <= 0 or (now_ms - cached_at) >= SYSTEM_STATUS_CACHE_TTL_MS):
            system_status_cache["refreshing"] = True
            refreshing = True
            start_refresh = True
        status = dict(system_status_cache.get("status") or default_system_status())
        status["cached"] = True
        status["refreshing"] = refreshing
        status["cached_age_ms"] = max(0, now_ms - cached_at) if cached_at > 0 else None

    if start_refresh:
        thread = threading.Thread(target=_system_status_refresh_worker, name="system_status_refresh", daemon=True)
        thread.start()
    return status


def read_ip_addresses() -> list[str]:
    out = run_command(["hostname", "-I"], timeout=1.0)
    return [item for item in out.split() if item]


MEASUREMENT_SCHEMA_VERSION = 1
MEASUREMENT_COORDINATE_FRAME = "turntable_upright_xyz_mm"
MEASUREMENT_AXIS_MAPPING = {"length": "X", "width": "Z", "height": "Y"}


def _measurement_vector(raw_value: Any, *, positive: bool = False) -> list[float] | None:
    if not isinstance(raw_value, (list, tuple)) or len(raw_value) != 3:
        return None
    values: list[float] = []
    for item in raw_value:
        if isinstance(item, bool):
            return None
        try:
            value = float(item)
        except (TypeError, ValueError):
            return None
        if not math.isfinite(value) or (positive and value <= 0.0):
            return None
        values.append(value)
    return values


def _valid_measurement_size(raw_size: Any) -> list[float] | None:
    return _measurement_vector(raw_size, positive=True)


def _finite_nonnegative(raw_value: Any) -> float | None:
    if raw_value is None or isinstance(raw_value, bool):
        return None
    try:
        value = float(raw_value)
    except (TypeError, ValueError):
        return None
    return value if math.isfinite(value) and value >= 0.0 else None


def _measurement_unavailable_payload(
    reason: str,
    *,
    source_format: str = "json",
    payload: dict[str, Any] | None = None,
) -> dict[str, Any]:
    source = payload if isinstance(payload, dict) else {}
    return {
        "schema_version": source.get("schema_version"),
        "source_format": source_format,
        "state": "unavailable",
        "measurement_available": False,
        "size_ready": False,
        "unavailable_reason": str(reason or "measurement_unavailable"),
        "points_raw": 0,
        "points_voxel": 0,
        "points_filtered": 0,
        "size_mm": None,
        "size_mm_xyz": None,
        "length_mm": None,
        "width_mm": None,
        "height_mm": None,
        "flatness_mm": None,
        "warp_mm": None,
        "flatness_available": False,
        "warp_available": False,
        "warpage": {
            "available": False,
            "warp_mm": None,
            "flatness_mm": None,
            "reason": str(reason or "measurement_unavailable"),
        },
    }


def _measurement_contract_failure(
    reason: str,
    payload: dict[str, Any],
    source_format: str,
) -> dict[str, Any]:
    return _measurement_unavailable_payload(
        reason,
        source_format=source_format,
        payload=payload,
    )


def _normalize_measurement_contract(
    payload: Any,
    *,
    source_format: str = "json",
) -> dict[str, Any]:
    if not isinstance(payload, dict):
        return _measurement_unavailable_payload(
            "measurement_contract_not_an_object",
            source_format=source_format,
        )

    for field in ("measurement_available", "size_ready"):
        if field in payload and not isinstance(payload[field], bool):
            return _measurement_contract_failure(
                f"measurement_contract_{field}_invalid",
                payload,
                source_format,
            )

    state = str(payload.get("state") or "").strip().lower()
    if state == "unavailable":
        if payload.get("measurement_available") is True or payload.get("size_ready") is True:
            return _measurement_contract_failure(
                "measurement_contract_availability_conflict",
                payload,
                source_format,
            )
        reason = payload.get("unavailable_reason")
        if not isinstance(reason, str) or not reason.strip():
            reason = "measurement_unavailable_reason_missing"
        return _measurement_unavailable_payload(
            reason.strip(),
            source_format=str(payload.get("source_format") or source_format),
            payload=payload,
        )

    schema_version = payload.get("schema_version")
    if isinstance(schema_version, bool) or schema_version != MEASUREMENT_SCHEMA_VERSION:
        return _measurement_contract_failure(
            "measurement_contract_schema_version_mismatch",
            payload,
            source_format,
        )
    if payload.get("units") != "mm":
        return _measurement_contract_failure(
            "measurement_contract_units_mismatch",
            payload,
            source_format,
        )
    if payload.get("coordinate_frame") != MEASUREMENT_COORDINATE_FRAME:
        return _measurement_contract_failure(
            "measurement_contract_coordinate_frame_mismatch",
            payload,
            source_format,
        )
    if payload.get("axis_mapping") != MEASUREMENT_AXIS_MAPPING:
        return _measurement_contract_failure(
            "measurement_contract_axis_mapping_mismatch",
            payload,
            source_format,
        )
    if state != "ready":
        return _measurement_contract_failure(
            "measurement_contract_state_not_ready",
            payload,
            source_format,
        )
    if payload.get("measurement_available") is False or payload.get("size_ready") is False:
        return _measurement_contract_failure(
            "measurement_contract_availability_conflict",
            payload,
            source_format,
        )

    raw_points_filtered = payload.get("points_filtered")
    if isinstance(raw_points_filtered, bool):
        points_filtered = 0
    else:
        try:
            numeric_points_filtered = float(raw_points_filtered)
            points_filtered = int(numeric_points_filtered)
        except (TypeError, ValueError, OverflowError):
            points_filtered = 0
        else:
            if not math.isfinite(numeric_points_filtered) or numeric_points_filtered != points_filtered:
                points_filtered = 0
    if points_filtered <= 0:
        return _measurement_contract_failure(
            "measurement_contract_points_filtered_invalid",
            payload,
            source_format,
        )

    minimum = _measurement_vector(payload.get("aabb_min_mm"))
    maximum = _measurement_vector(payload.get("aabb_max_mm"))
    size = _valid_measurement_size(payload.get("size_mm"))
    size_xyz = _valid_measurement_size(payload.get("size_mm_xyz"))
    for field, value in (
        ("aabb_min_mm", minimum),
        ("aabb_max_mm", maximum),
        ("size_mm", size),
        ("size_mm_xyz", size_xyz),
    ):
        if value is None:
            return _measurement_contract_failure(
                f"measurement_contract_dimensions_invalid:{field}",
                payload,
                source_format,
            )
    assert minimum is not None and maximum is not None and size is not None and size_xyz is not None
    expected_size = [maximum[index] - minimum[index] for index in range(3)]
    if any(
        expected_size[index] <= 0.0
        or abs(expected_size[index] - size[index]) > 0.01
        or abs(size_xyz[index] - size[index]) > 0.01
        for index in range(3)
    ):
        return _measurement_contract_failure(
            "measurement_contract_dimensions_inconsistent",
            payload,
            source_format,
        )

    dimensions = {
        "length_mm": size[0],
        "width_mm": size[2],
        "height_mm": size[1],
    }
    for key, expected in dimensions.items():
        raw_value = payload.get(key)
        if raw_value is None or isinstance(raw_value, bool):
            return _measurement_contract_failure(
                "measurement_contract_dimensions_missing",
                payload,
                source_format,
            )
        try:
            value = float(raw_value)
        except (TypeError, ValueError):
            value = math.nan
        if not math.isfinite(value) or abs(value - expected) > 0.01:
            return _measurement_contract_failure(
                "measurement_contract_dimensions_inconsistent",
                payload,
                source_format,
            )

    warpage = payload.get("warpage")
    if not isinstance(warpage, dict) or not isinstance(warpage.get("available"), bool):
        return _measurement_contract_failure(
            "measurement_contract_warpage_evidence_missing",
            payload,
            source_format,
        )
    warp_available = bool(warpage["available"])
    for field in ("warp_available", "flatness_available"):
        if field in payload and payload[field] is not warp_available:
            return _measurement_contract_failure(
                "measurement_contract_warpage_availability_conflict",
                payload,
                source_format,
            )

    if warp_available:
        warp = _finite_nonnegative(payload.get("warp_mm"))
        flatness = _finite_nonnegative(payload.get("flatness_mm"))
        nested_warp = _finite_nonnegative(warpage.get("warp_mm"))
        nested_flatness = _finite_nonnegative(warpage.get("flatness_mm"))
        if None in (warp, flatness, nested_warp, nested_flatness) or (
            abs(warp - nested_warp) > 0.001
            or abs(flatness - nested_flatness) > 0.001
        ):
            return _measurement_contract_failure(
                "measurement_contract_warpage_values_conflict",
                payload,
                source_format,
            )
    else:
        if any(
            value is not None
            for value in (
                payload.get("warp_mm"),
                payload.get("flatness_mm"),
                warpage.get("warp_mm"),
                warpage.get("flatness_mm"),
            )
        ):
            return _measurement_contract_failure(
                "measurement_contract_warpage_values_conflict",
                payload,
                source_format,
            )
        warp = None
        flatness = None

    def point_count(key: str, default: int = 0) -> int:
        raw_value = payload.get(key, default)
        if isinstance(raw_value, bool):
            return default
        try:
            value = int(raw_value)
        except (TypeError, ValueError, OverflowError):
            return default
        return max(0, value)

    return {
        **payload,
        "source_format": source_format,
        "state": "ready",
        "measurement_available": True,
        "size_ready": True,
        "unavailable_reason": "",
        "points_raw": point_count("points_raw", points_filtered),
        "points_voxel": point_count("points_voxel", points_filtered),
        "points_filtered": points_filtered,
        "aabb_min_mm": minimum,
        "aabb_max_mm": maximum,
        "size_mm": size,
        "size_mm_xyz": size,
        **dimensions,
        "flatness_mm": flatness,
        "warp_mm": warp,
        "flatness_available": warp_available,
        "warp_available": warp_available,
        "warpage": dict(warpage),
    }


def parse_measure_output(output: str) -> dict[str, Any]:
    text = str(output or "").strip()
    if not text:
        return _measurement_unavailable_payload(
            "measurement_output_empty",
            source_format="empty",
        )
    try:
        payload = json.loads(text)
    except json.JSONDecodeError:
        legacy_output = any(
            re.match(
                r"^(?:percentile_aabb_size_mm_xyz|aabb_size_mm_xyz|points_[a-z_]+|input|percentile_aabb_keep)\s*:",
                line.strip(),
            )
            for line in text.splitlines()
        )
        if legacy_output:
            return _measurement_unavailable_payload(
                "legacy_measurement_output_unsupported",
                source_format="legacy-text",
            )
        return _measurement_unavailable_payload(
            "measurement_output_invalid_json",
            source_format="invalid-json",
        )
    return _normalize_measurement_contract(payload, source_format="json")


def _measurement_is_explicitly_unavailable(measurement: dict[str, Any]) -> bool:
    state = str(measurement.get("state") or "").strip().lower()
    return (
        state == "unavailable"
        or measurement.get("measurement_available") is False
        or measurement.get("size_ready") is False
    )


def _measurement_unavailable_reason(measurement: dict[str, Any]) -> str:
    reason = str(measurement.get("unavailable_reason") or "").strip()
    if reason:
        return reason
    state = str(measurement.get("state") or "").strip().lower()
    if state == "unavailable":
        return "measurement state unavailable"
    return "measurement marked unavailable"


def _resolve_session_measurement(
    session: dict[str, Any],
    session_dir: Path | None,
) -> tuple[dict[str, Any], list[str]]:
    sources: list[tuple[str, dict[str, Any]]] = []
    if "measurement" in session:
        sources.append((
            "session.json:measurement",
            _normalize_measurement_contract(session.get("measurement"), source_format="json"),
        ))

    if session_dir is not None:
        measurement_path = session_dir / "measurement.json"
        if measurement_path.is_file():
            try:
                normalized_file = parse_measure_output(measurement_path.read_text(encoding="utf-8"))
            except OSError:
                normalized_file = _measurement_unavailable_payload("measurement_json_unreadable")
            sources.append(("measurement.json", normalized_file))

    checked = [name for name, _ in sources]
    if len(sources) == 2:
        if sources[0][1] != sources[1][1]:
            return _measurement_unavailable_payload("measurement_source_conflict"), checked
        return sources[0][1], checked
    if sources:
        return sources[0][1], checked

    merge = session.get("merge") if isinstance(session.get("merge"), dict) else {}
    if "measurement" in merge:
        checked.append("session.json:merge.measurement")
        return (
            _normalize_measurement_contract(merge.get("measurement"), source_format="json"),
            checked,
        )
    return _measurement_unavailable_payload("measurement_data_missing"), checked


def _latest_structured_session_measurement() -> tuple[dict[str, Any], Path, list[str]] | None:
    try:
        session_dirs = [
            path for path in RESULTS_DIR.iterdir()
            if path.is_dir() and (path / "session.json").is_file()
        ]
    except OSError:
        return None
    session_dirs.sort(key=lambda path: path.stat().st_mtime, reverse=True)
    for session_dir in session_dirs:
        try:
            session = json.loads((session_dir / "session.json").read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            session = {}
        if not isinstance(session, dict):
            session = {}
        ply = _result_session_ply(session_dir, session)
        if ply is None:
            continue
        measurement, checked = _resolve_session_measurement(session, session_dir)
        return measurement, ply, checked
    return None


@dataclass
class MeasurementCache:
    ply: Path = DEFAULT_PLY
    updated_ms: int = 0
    ttl_ms: int = 15000
    data: dict[str, Any] | None = None

    def empty(self) -> dict[str, Any]:
        return {
            "source": str(self.ply),
            "exists": self.ply.exists(),
            "source_format": "none",
            "mtime": "",
            "file_size_mb": 0,
            "points_raw": 0,
            "points_voxel": 0,
            "points_filtered": 0,
            "size_mm": None,
            "length_mm": None,
            "width_mm": None,
            "height_mm": None,
            "size_ready": False,
            "measurement_available": False,
            "measurement_reason": "measurement_not_refreshed",
            "flatness_mm": None,
            "warp_mm": None,
            "flatness_available": False,
            "warp_available": False,
            "warp_reason": "measurement_not_refreshed",
            "platform_radius_mm": 0,
            "crop_rule": "full-frame point cloud AABB; foreground segmentation pending",
            "updated_at": now_text(),
            "ready": False,
        }

    def get(self, force: bool = False) -> dict[str, Any]:
        now = monotonic_ms()
        if not force and self.data is not None:
            age_ms = max(0, now - self.updated_ms)
            if age_ms < max(0, self.ttl_ms):
                return self.data

        source_ply = self.ply
        measurement_sources_checked: list[str] = []
        structured = _latest_structured_session_measurement()
        if structured is not None:
            parsed, source_ply, measurement_sources_checked = structured
            platform_radius_mm = 125.0
        elif self.ply.exists() and MEASURE_SCRIPT.exists():
            output = run_command(
                ["python3", str(MEASURE_SCRIPT), str(self.ply), "--voxel", "5", "--neighbors", "30", "--std", "2"],
                timeout=20.0,
            )
            parsed = parse_measure_output(output)
            measurement_sources_checked = ["measurement-script"]
            platform_radius_mm = 0.0
        elif self.ply.exists():
            parsed = _measurement_unavailable_payload("measurement_script_missing")
            platform_radius_mm = 0.0
        else:
            parsed = _measurement_unavailable_payload("ply_missing", source_format="none")
            platform_radius_mm = 0.0

        stat = None
        try:
            stat = source_ply.stat()
        except OSError:
            pass

        size = _valid_measurement_size(parsed.get("size_mm"))
        size_ready = bool(parsed.get("measurement_available") and parsed.get("size_ready") and size is not None)
        measurement_reason = "" if size_ready else str(
            parsed.get("unavailable_reason") or "measurement_unavailable"
        )
        warp_available = bool(size_ready and parsed.get("warp_available"))
        warp = _finite_nonnegative(parsed.get("warp_mm")) if warp_available else None
        if warp is None:
            warp_available = False
        flatness_available = bool(size_ready and parsed.get("flatness_available"))
        flatness = _finite_nonnegative(parsed.get("flatness_mm")) if flatness_available else None
        if flatness is None:
            flatness_available = False
        warpage = parsed.get("warpage") if isinstance(parsed.get("warpage"), dict) else {}
        warp_reason = ""
        if not warp_available:
            if not size_ready:
                warp_reason = measurement_reason
            else:
                detail = str(warpage.get("reason") or "warpage_evidence_unavailable")
                warp_reason = f"measurement.warp_mm unavailable: {detail}"

        self.data = {
            "source": str(source_ply),
            "exists": source_ply.exists(),
            "source_format": str(parsed.get("source_format") or "json"),
            "mtime": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(stat.st_mtime)) if stat else "",
            "file_size_mb": round((stat.st_size / 1024 / 1024), 2) if stat else 0,
            "points_raw": parsed.get("points_raw", 0),
            "points_voxel": parsed.get("points_voxel", 0),
            "points_filtered": parsed.get("points_filtered", 0),
            "size_mm": [round(value, 3) for value in size] if size is not None else None,
            "length_mm": round(size[0], 3) if size_ready and size is not None else None,
            "width_mm": round(size[2], 3) if size_ready and size is not None else None,
            "height_mm": round(size[1], 3) if size_ready and size is not None else None,
            "size_ready": size_ready,
            "measurement_available": size_ready,
            "measurement_reason": measurement_reason,
            "measurement_sources_checked": measurement_sources_checked,
            "flatness_mm": flatness,
            "warp_mm": warp,
            "flatness_available": flatness_available,
            "warp_available": warp_available,
            "warp_reason": warp_reason,
            "platform_radius_mm": platform_radius_mm,
            "crop_rule": str(
                parsed.get("filter_mode")
                or parsed.get("method")
                or "full-frame point cloud AABB; foreground segmentation pending"
            ),
            "updated_at": now_text(),
            "ready": size_ready,
        }
        self.updated_ms = now
        return self.data


measurement_cache = MeasurementCache()
EVENT_LOG_LIMIT = 200
event_log: list[dict[str, Any]] = []
camera_stream_paused_for_capture = False
_camera_process_lock = threading.RLock()


def push_event(message: str, level: str = "info") -> None:
    event_log.append({"time": now_text(), "level": level, "message": message})
    if len(event_log) > EVENT_LOG_LIMIT:
        del event_log[:-EVENT_LOG_LIMIT]


class BackgroundActionRunner:
    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._thread: threading.Thread | None = None
        self._action = ""
        self._label = ""
        self._operation_seq = 0
        self._operation: dict[str, Any] = {
            "operation_id": None,
            "action": "",
            "label": "",
            "state": "idle",
            "started_ms": None,
            "finished_ms": None,
            "result": None,
        }
        self._last_results: dict[str, dict[str, Any]] = {}

    def start(self, action: str, label: str, target: Callable[[], dict[str, Any]]) -> dict[str, Any]:
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return self._busy_response_locked(action)

            self._operation_seq += 1
            operation_id = f"{monotonic_ms()}-{self._operation_seq}"
            self._action = action
            self._label = label
            self._operation = {
                "operation_id": operation_id,
                "action": action,
                "label": label,
                "state": "running",
                "started_ms": monotonic_ms(),
                "finished_ms": None,
                "result": None,
            }
            thread = threading.Thread(
                target=self._run,
                args=(operation_id, action, label, target),
                name=f"rtpa-{action}-worker",
                daemon=True,
            )
            self._thread = thread
            thread.start()

        return {
            "ok": True,
            "accepted": True,
            "dispatched": True,
            "action": action,
            "backend": motion_backend.name,
            "background": True,
            "state": "running",
            "operation_id": operation_id,
            "message": f"{label}已接受，运动中",
        }

    def _busy_response_locked(self, action: str) -> dict[str, Any]:
        message = f"{self._label or self._action}正在执行，未重复下发"
        return {
            "ok": True,
            "accepted": False,
            "dispatched": False,
            "action": action,
            "backend": motion_backend.name,
            "background": True,
            "state": "busy",
            "busy_action": self._action,
            "operation_id": self._operation.get("operation_id"),
            "warning": message,
            "warnings": [message],
            "message": message,
        }

    def busy_response(self, action: str) -> dict[str, Any] | None:
        with self._lock:
            if self._thread is None or not self._thread.is_alive():
                return None
            return self._busy_response_locked(action)

    def _run(
        self,
        operation_id: str,
        action: str,
        label: str,
        target: Callable[[], dict[str, Any]],
    ) -> None:
        try:
            result = target()
            if not isinstance(result, dict):
                result = {"ok": True, "result": result}
        except Exception as exc:
            result = {"ok": False, "action": action, "backend": motion_backend.name, "error": str(exc)}
            push_event(f"{label}：执行失败 - {exc}", level="error")
        finally:
            with self._lock:
                self._last_results[action] = result
                if self._operation.get("operation_id") == operation_id:
                    result_states = {
                        str(item.get("state") or "").strip().lower()
                        for item in (result.get("results") or {}).values()
                        if isinstance(item, dict)
                    }
                    pending = bool(result.get("pending_axes")) or bool(
                        {str(result.get("state") or "").strip().lower(), *result_states}
                        & {"pending", "running", "busy"}
                    )
                    operation_state = (
                        "failed"
                        if result.get("ok") is False
                        else "pending"
                        if pending
                        else "completed"
                    )
                    self._operation.update({
                        "state": operation_state,
                        "finished_ms": monotonic_ms() if operation_state != "pending" else None,
                        "result": copy.deepcopy(result),
                    })
                if self._action == action:
                    self._action = ""
                    self._label = ""

    def wait_idle(self, timeout_s: float = 0.0) -> bool:
        deadline = time.monotonic() + max(0.0, timeout_s)
        while True:
            with self._lock:
                thread = self._thread
            if thread is None or not thread.is_alive():
                return True
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return False
            thread.join(min(0.05, remaining))

    def last_result(self, action: str) -> dict[str, Any] | None:
        with self._lock:
            result = self._last_results.get(action)
            return dict(result) if isinstance(result, dict) else None

    def status_snapshot(self) -> dict[str, Any]:
        with self._lock:
            operation = copy.deepcopy(self._operation)
        if operation.get("state") != "pending":
            return operation

        result = operation.get("result")
        if not isinstance(result, dict):
            return operation
        result_items = result.get("results")
        if not isinstance(result_items, dict):
            return operation
        pending_axes = [
            axis
            for axis in (result.get("pending_axes") or result_items.keys())
            if isinstance(result_items.get(axis), dict)
            and result_items[axis].get("state") == "pending"
            and result_items[axis].get("target") is not None
        ]
        if not pending_axes:
            return operation

        try:
            snapshot = motion_backend.snapshot()
            motion = snapshot.get("motion", {}) if isinstance(snapshot, dict) else {}
        except Exception:
            return operation
        if not isinstance(motion, dict):
            return operation

        tolerances = {
            "height": HEIGHT_POSITION_WARNING_MM,
            "turntable": STEPPER_POSITION_WARNING_DEG,
            "pan": GIMBAL_POSITION_WARNING_DEG,
            "tilt": GIMBAL_POSITION_WARNING_DEG,
        }
        updated_result = copy.deepcopy(result)
        updated_items = updated_result.get("results", {})
        failures: list[str] = []
        still_pending: list[str] = []
        for axis in pending_axes:
            axis_state = motion.get(axis)
            item = updated_items.get(axis)
            if not isinstance(axis_state, dict) or not isinstance(item, dict):
                still_pending.append(axis)
                continue
            try:
                target = float(item["target"])
                actual = float(axis_state["actual"])
            except (KeyError, TypeError, ValueError):
                still_pending.append(axis)
                continue
            busy = bool(
                axis_state.get("moving", False)
                or axis_state.get("is_moving", False)
                or axis_state.get("homing", False)
                or axis_state.get("home_confirm_pending", False)
            )
            untrusted = (
                axis_state.get("enabled") is not True
                or bool(axis_state.get("fault", False))
                or (axis == "height" and axis_state.get("zero_valid") is not True)
            )
            if untrusted and not busy:
                failures.append(
                    f"{axis}: hardware state became untrusted "
                    f"(enabled={axis_state.get('enabled')} fault={axis_state.get('fault')} "
                    f"zero_valid={axis_state.get('zero_valid')})"
                )
                item.update({"ok": False, "state": "failed", "actual": actual})
                continue
            error = abs(actual - target)
            if not busy and error <= tolerances.get(axis, 0.001):
                item.update({
                    "state": "reached",
                    "actual": actual,
                    "error": error,
                    "target_confirm_pending": False,
                    "target_confirm_reason": "reached",
                })
            else:
                item.update({"actual": actual, "error": error})
                still_pending.append(axis)

        with self._lock:
            if (
                self._operation.get("operation_id") != operation.get("operation_id")
                or self._operation.get("state") != "pending"
            ):
                return copy.deepcopy(self._operation)
            if failures:
                updated_result["ok"] = False
                updated_result["errors"] = failures
                updated_result["pending_axes"] = still_pending
                state = "failed"
            elif still_pending:
                updated_result["pending_axes"] = still_pending
                state = "pending"
            else:
                updated_result.pop("pending_axes", None)
                state = "completed"
            self._operation.update({
                "state": state,
                "finished_ms": monotonic_ms() if state != "pending" else None,
                "result": updated_result,
            })
            action = str(self._operation.get("action") or "")
            if action:
                self._last_results[action] = copy.deepcopy(updated_result)
            return copy.deepcopy(self._operation)


background_action_runner = BackgroundActionRunner()


def _safe_result_session_dir(session_id: str) -> Path:
    session_id = str(session_id or "").strip()
    if not re.fullmatch(r"[A-Za-z0-9_.-]{1,96}", session_id):
        raise ValueError("invalid session_id")
    session_dir = (RESULTS_DIR / session_id).resolve()
    root = RESULTS_DIR.resolve()
    if session_dir != root and root not in session_dir.parents:
        raise ValueError("invalid session path")
    return session_dir


def _read_result_session(session_dir: Path) -> dict[str, Any]:
    try:
        return json.loads((session_dir / "session.json").read_text(encoding="utf-8"))
    except Exception as exc:
        return {"session_id": session_dir.name, "error": f"session.json read failed: {exc}"}


def _safe_existing_result_file(session_dir: Path, raw_path: Any) -> Path | None:
    if not raw_path:
        return None
    try:
        path = Path(str(raw_path))
        if not path.is_absolute():
            path = session_dir / path
        path = path.resolve()
        session_root = session_dir.resolve()
        if path != session_root and session_root not in path.parents:
            return None
        if path.exists() and path.is_file() and path.suffix.lower() == ".ply":
            return path
    except OSError:
        return None
    return None


def _result_session_ply_info(session_dir: Path, session: dict[str, Any]) -> tuple[Path | None, str]:
    merged = _safe_existing_result_file(session_dir, session.get("merged_ply"))
    if merged is not None:
        return merged, "final_merged"
    debug = _safe_existing_result_file(session_dir, session.get("debug_ply"))
    if debug is not None:
        return debug, "debug_merged"
    for capture in session.get("captures") or []:
        if not isinstance(capture, dict):
            continue
        ply = _safe_existing_result_file(session_dir, capture.get("ply_path"))
        if ply is not None:
            return ply, "raw_capture"
    for path in sorted(session_dir.glob("*.ply")):
        ply = _safe_existing_result_file(session_dir, path)
        if ply is not None:
            kind = "debug_merged" if "debug" in ply.stem.lower() else (
                "final_merged" if "merged" in ply.stem.lower() else "raw_capture"
            )
            return ply, kind
    return None, "unavailable"


def _result_session_ply(session_dir: Path, session: dict[str, Any]) -> Path | None:
    return _result_session_ply_info(session_dir, session)[0]


RESULT_ANGLE_TOLERANCE_DEG = 0.3


def _finite_angle(raw_value: Any) -> float | None:
    if raw_value is None or isinstance(raw_value, bool):
        return None
    try:
        value = float(raw_value)
    except (TypeError, ValueError, OverflowError):
        return None
    return value if math.isfinite(value) else None


def _capture_commanded_angle(capture: dict[str, Any]) -> float | None:
    for field in ("commanded_angle_deg", "requested_angle_deg", "angle_deg"):
        if field in capture:
            return _finite_angle(capture.get(field))
    return None


def _capture_actual_angle(capture: dict[str, Any]) -> tuple[float | None, str | None]:
    for field in ("actual_angle_deg", "registration_angle_deg"):
        if field in capture:
            return _finite_angle(capture.get(field)), field

    motion_after = capture.get("motion_after")
    if not isinstance(motion_after, dict):
        return None, None
    if "actual_turntable_mdeg" in motion_after:
        value = _finite_angle(motion_after.get("actual_turntable_mdeg"))
        return (value / 1000.0 if value is not None else None), "motion_after.actual_turntable_mdeg"
    if "actual_turntable_deg" in motion_after:
        return (
            _finite_angle(motion_after.get("actual_turntable_deg")),
            "motion_after.actual_turntable_deg",
        )
    return None, None


def _capture_angles(session: dict[str, Any]) -> list[float]:
    return list(_capture_angle_summary(session)["angles_deg"])


def _capture_angle_summary(session: dict[str, Any]) -> dict[str, Any]:
    captures = session.get("captures") if isinstance(session.get("captures"), list) else []
    if not captures:
        return {
            "angles_deg": [],
            "angles_available": False,
            "angle_source": "none",
            "angles_reason": "legacy_session_angles_missing",
        }

    angles: list[float] = []
    selected_sources: list[str] = []
    missing_count = 0
    invalid_count = 0
    out_of_tolerance_count = 0
    commanded_count = 0
    for capture in captures:
        if not isinstance(capture, dict):
            missing_count += 1
            continue
        commanded = _capture_commanded_angle(capture)
        if commanded is not None:
            commanded_count += 1
        actual, source = _capture_actual_angle(capture)
        if source is None:
            missing_count += 1
            continue
        selected_sources.append(source)
        if actual is None or commanded is None:
            invalid_count += 1
            continue
        error = (actual - commanded + 180.0) % 360.0 - 180.0
        if abs(error) > RESULT_ANGLE_TOLERANCE_DEG + 1e-9:
            out_of_tolerance_count += 1
            continue
        angles.append(round(actual, 3))

    unique_sources = set(selected_sources)
    if len(unique_sources) == 1:
        angle_source = selected_sources[0]
    elif len(unique_sources) > 1:
        angle_source = "mixed_actual_evidence"
    elif commanded_count == len(captures):
        angle_source = "commanded_only"
    else:
        angle_source = "none"

    available = len(angles) == len(captures)
    reason_parts: list[str] = []
    if missing_count:
        reason_parts.append(f"actual_angle_evidence_missing:{missing_count}")
    if invalid_count:
        reason_parts.append(f"actual_angle_evidence_invalid:{invalid_count}")
    if out_of_tolerance_count:
        reason_parts.append(
            f"actual_angle_evidence_out_of_tolerance:{out_of_tolerance_count}:"
            f"tolerance_deg={RESULT_ANGLE_TOLERANCE_DEG:.1f}"
        )
    return {
        "angles_deg": angles,
        "angles_available": available,
        "angle_source": angle_source,
        "angles_reason": ";".join(reason_parts),
    }


def _measurement_summary(session: dict[str, Any], session_dir: Path | None = None) -> dict[str, Any]:
    normalized, measurement_sources_checked = _resolve_session_measurement(session, session_dir)
    measurement_available = bool(normalized.get("measurement_available") and normalized.get("size_ready"))
    size = _valid_measurement_size(normalized.get("size_mm")) if measurement_available else None
    if size is None:
        measurement_available = False
    measurement_reason = "" if measurement_available else str(
        normalized.get("unavailable_reason") or "measurement_unavailable"
    )
    warp_available = bool(measurement_available and normalized.get("warp_available"))
    warp = _finite_nonnegative(normalized.get("warp_mm")) if warp_available else None
    if warp is None:
        warp_available = False
    source_conflict = measurement_reason == "measurement_source_conflict"
    if warp_available:
        warp_reason = ""
    elif source_conflict:
        warp_reason = measurement_reason
    elif not measurement_available:
        warp_reason = f"measurement.warp_mm unavailable: {measurement_reason}"
    else:
        warpage = normalized.get("warpage") if isinstance(normalized.get("warpage"), dict) else {}
        detail = str(warpage.get("reason") or "warpage_evidence_unavailable")
        warp_reason = f"measurement.warp_mm unavailable: {detail}"
    return {
        "measurement_available": measurement_available,
        "measurement_reason": measurement_reason,
        "measurement_sources_checked": measurement_sources_checked,
        "length_mm": size[0] if size is not None else None,
        "width_mm": size[2] if size is not None else None,
        "height_mm": size[1] if size is not None else None,
        "warp_available": warp_available,
        "warp_reason": warp_reason,
        "warp_mm": warp,
    }


def list_capture_results(limit: int = 120) -> dict[str, Any]:
    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    limit = max(1, min(int(limit or 120), 500))
    session_dirs = [
        path for path in RESULTS_DIR.iterdir()
        if path.is_dir() and (path / "session.json").exists()
    ]
    session_dirs.sort(key=lambda path: path.stat().st_mtime, reverse=True)
    results: list[dict[str, Any]] = []
    ready_count = 0
    for session_dir in session_dirs[:limit]:
        session = _read_result_session(session_dir)
        ply, ply_kind = _result_session_ply_info(session_dir, session)
        captures = session.get("captures") if isinstance(session.get("captures"), list) else []
        error = str(session.get("error") or "")
        summary = _measurement_summary(session, session_dir)
        angle_summary = _capture_angle_summary(session)
        final_contract_present = (
            "final_result_available" in session or "result_state" in session
        )
        session_final_ready = (
            not final_contract_present
            or (
                session.get("final_result_available") is True
                and str(session.get("result_state") or "") == "ready"
            )
        )
        measurement_ready = bool(
            not error and session_final_ready and summary["measurement_available"]
        )
        result_state = str(session.get("result_state") or "").strip().lower()
        in_progress = bool(
            not error
            and not str(session.get("finished_at") or "").strip()
            and result_state in {"pending", "running"}
        )
        if summary["measurement_available"] and not measurement_ready:
            unavailable_reason = str(
                session.get("final_result_reason")
                or ("capture_failed" if error else "final_result_unavailable")
            )
            summary.update(
                {
                    "measurement_available": False,
                    "measurement_reason": unavailable_reason,
                    "length_mm": None,
                    "width_mm": None,
                    "height_mm": None,
                    "warp_available": False,
                    "warp_reason": f"measurement.warp_mm unavailable: {unavailable_reason}",
                    "warp_mm": None,
                }
            )
        elif in_progress:
            summary.update(
                {
                    "measurement_reason": "processing",
                    "warp_reason": "processing",
                }
            )
        status = (
            "failed" if error
            else "ready" if measurement_ready
            else "running" if in_progress
            else "captured" if ply is not None
            else "pending"
        )
        if measurement_ready:
            ready_count += 1
        results.append({
            "session_id": str(session.get("session_id") or session_dir.name),
            "session_dir": str(session_dir),
            "time": str(session.get("finished_at") or session.get("started_at") or time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(session_dir.stat().st_mtime))),
            "started_at": session.get("started_at", ""),
            "finished_at": session.get("finished_at", ""),
            "status": status,
            "captures": len(captures),
            **angle_summary,
            "ply_available": ply is not None,
            "ply_kind": ply_kind,
            "ply_reason": "" if ply is not None else "会话内未找到可用 PLY 文件",
            "ply_path": str(ply) if ply is not None else "",
            "ply_size_mb": round((ply.stat().st_size / (1024 * 1024)), 2) if ply is not None else 0.0,
            "error": error,
            **summary,
        })
    return {
        "ok": True,
        "root": str(RESULTS_DIR),
        "count": len(session_dirs),
        "ready_count": ready_count,
        "results": results,
        "updated_at": now_text(),
    }


def result_ply_path(session_id: str) -> Path:
    session_dir = _safe_result_session_dir(session_id)
    session = _read_result_session(session_dir)
    ply = _result_session_ply(session_dir, session)
    if ply is None:
        raise FileNotFoundError("PLY not found for session")
    return ply


def delete_capture_result(session_id: str) -> dict[str, Any]:
    session_dir = _safe_result_session_dir(session_id)
    if not session_dir.exists() or not session_dir.is_dir():
        return {"ok": False, "error": "session not found"}
    shutil.rmtree(session_dir)
    push_event(f"capture result deleted: {session_id}", level="warn")
    return {"ok": True, "deleted": session_id, "results": list_capture_results()}


def remeasure_capture_result(session_id: str) -> dict[str, Any]:
    candidate = str(session_id or "").strip()
    _safe_result_session_dir(candidate)
    merge_session = getattr(capture_service, "merge_session", None)
    if not callable(merge_session):
        return {"ok": False, "error": "capture service does not support historical remeasurement"}
    response = merge_session(candidate)
    if not isinstance(response, dict):
        response = {"ok": False, "error": "invalid capture service response"}
    if response.get("ok"):
        push_event(f"capture result remeasured: {candidate}", level="info")
    response["results"] = list_capture_results()
    return response


def set_camera_stream_paused_for_capture(paused: bool) -> None:
    global camera_stream_paused_for_capture
    camera_stream_paused_for_capture = bool(paused)


def read_xtion_recovery_status() -> str:
    try:
        if XTION_RECOVERY_STATUS_FILE.is_symlink():
            return ""
        return XTION_RECOVERY_STATUS_FILE.read_text(encoding="ascii").splitlines()[0].strip()
    except (OSError, IndexError):
        return ""


def clear_xtion_recovery_status() -> None:
    try:
        if XTION_RECOVERY_STATUS_FILE.is_symlink():
            return
        XTION_RECOVERY_STATUS_FILE.unlink(missing_ok=True)
    except OSError:
        pass


def xtion_usb_device_present() -> bool:
    try:
        return (
            (XTION_USB_DEVICE_SYSFS / "idVendor").read_text(encoding="ascii").strip().lower() == "1d27"
            and (XTION_USB_DEVICE_SYSFS / "idProduct").read_text(encoding="ascii").strip().lower() == "0601"
        )
    except OSError:
        return False


def _camera_stream_processes_running() -> bool:
    for pattern in ("xtion_rga_mpp_mjpeg", "run_xtion_rga_mpp_live.sh"):
        try:
            result = subprocess.run(["pgrep", "-f", pattern], check=False, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, timeout=1.0)
            if result.stdout.strip():
                return True
        except Exception:
            pass
    return False


def stop_camera_stream_for_capture(timeout_s: float = 8.0) -> None:
    with _camera_process_lock:
        set_camera_stream_paused_for_capture(True)
        for pattern in ("xtion_rga_mpp_mjpeg", "run_xtion_rga_mpp_live.sh"):
            try:
                subprocess.run(["pkill", "-TERM", "-f", pattern], check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=2.0)
            except Exception:
                pass
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if not _camera_stream_processes_running():
                time.sleep(1.0)
                return
            time.sleep(0.2)
        for pattern in ("xtion_rga_mpp_mjpeg", "run_xtion_rga_mpp_live.sh"):
            try:
                subprocess.run(["pkill", "-KILL", "-f", pattern], check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=2.0)
            except Exception:
                pass
        time.sleep(1.0)


def _run_camera_restart_command(
    command: list[str],
    *,
    cwd: Path,
    env: dict[str, str],
    timeout: float,
) -> subprocess.CompletedProcess[str]:
    process = subprocess.Popen(
        command,
        cwd=str(cwd),
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        env=env,
        start_new_session=True,
    )
    try:
        stdout, stderr = process.communicate(timeout=timeout)
        return subprocess.CompletedProcess(command, process.returncode, stdout, stderr)
    except subprocess.TimeoutExpired:
        try:
            if os.name == "posix" and getattr(process, "pid", None):
                os.killpg(process.pid, signal.SIGTERM)
            else:
                process.terminate()
        except (OSError, ProcessLookupError):
            pass
        try:
            stdout, stderr = process.communicate(timeout=5.0)
        except subprocess.TimeoutExpired:
            try:
                if os.name == "posix" and getattr(process, "pid", None):
                    os.killpg(process.pid, signal.SIGKILL)
                else:
                    process.kill()
            except (OSError, ProcessLookupError):
                pass
            stdout, stderr = process.communicate()
        timeout_message = f"camera restart timed out after {timeout:.1f}s; TERM cleanup requested"
        stderr = "\n".join(part for part in (stderr.strip(), timeout_message) if part)
        return subprocess.CompletedProcess(command, 124, stdout, stderr)


def _restart_camera_stream_unlocked(reason: str, status: dict[str, Any]) -> dict[str, Any]:
    if camera_stream_paused_for_capture:
        return {"ok": False, "skipped": True, "message": "camera stream paused for capture"}
    if os.environ.get("RTPA_CAMERA_RESTART_ENABLED", "1").lower() in {"0", "false", "no", "off"}:
        return {"ok": False, "skipped": True, "message": "camera restart disabled"}

    restart_env = os.environ.copy()
    for unsafe_key in (
        "XTION_SYSFS_TEST_ONLY",
        "XTION_USB_DEVICES_DIR",
        "XTION_LOCAL_CONTROLLER_PATH",
        "XTION_LOCAL_USB_DEVICE",
        "XTION_USB_PORT_DISABLE",
        "XTION_LOCAL_USB_PORT_DISABLE",
    ):
        restart_env.pop(unsafe_key, None)
    recovery_stage = str(status.get("recovery_stage") or "process-restart")
    reset_usb = recovery_stage == "device-authorized-reset"
    power_cycle_usb = recovery_stage == "dedicated-port-cycle"
    restart_env["XTION_RESET_USB"] = "1" if reset_usb else "0"
    restart_env["XTION_POWER_CYCLE_USB"] = "1" if power_cycle_usb else "0"
    start_script = XTion_DIR / "cpp" / "start_xtion_rga_mpp_live.sh"
    if not start_script.exists():
        start_script = VISION_CAPTURE_DIR / "cpp" / "start_xtion_rga_mpp_live.sh"
    if not start_script.exists():
        return {"ok": False, "message": "no camera restart command found"}

    command = ["/bin/bash", str(start_script)]
    try:
        completed = _run_camera_restart_command(
            command,
            cwd=start_script.parent,
            timeout=CAMERA_RESTART_TIMEOUT_S,
            env=restart_env,
        )
    except Exception as exc:
        return {
            "ok": False,
            "reason": reason,
            "recovery_stage": recovery_stage,
            "message": f"{start_script}: {exc}",
        }

    output = "\n".join(part for part in (completed.stdout.strip(), completed.stderr.strip()) if part)
    message = output[-600:] if output else "camera stream restart command completed"
    result = {
        "ok": completed.returncode == 0,
        "command": str(start_script),
        "reason": reason,
        "recovery_stage": recovery_stage,
        "exit_code": completed.returncode,
        "message": message if completed.returncode == 0 else f"{start_script}: exit={completed.returncode} {message}",
    }
    if completed.returncode == 42:
        result["code"] = VBUS_POWER_CYCLE_REQUIRED
    elif completed.returncode == 43:
        result["code"] = DMESG_WINDOW_UNAVAILABLE
    return result


def restart_camera_stream(reason: str, status: dict[str, Any]) -> dict[str, Any]:
    with _camera_process_lock:
        return _restart_camera_stream_unlocked(reason, status)


class CameraStatusMonitor:
    def __init__(
        self,
        stale_ms: int = CAMERA_STREAM_STALE_MS,
        failure_limit: int = CAMERA_RESTART_FAILURE_LIMIT,
        restart_cooldown_ms: int = CAMERA_RESTART_COOLDOWN_MS,
        restart_backoff_max_ms: int = CAMERA_RESTART_BACKOFF_MAX_MS,
        restart_attempt_limit: int = CAMERA_RESTART_ATTEMPT_LIMIT,
        port_cycle_enabled: bool = CAMERA_PORT_CYCLE_ENABLED,
        restart_fn: Callable[[str, dict[str, Any]], dict[str, Any]] | None = restart_camera_stream,
        process_running_fn: Callable[[], bool] = _camera_stream_processes_running,
        recovery_status_fn: Callable[[], str] = read_xtion_recovery_status,
        usb_device_present_fn: Callable[[], bool] = xtion_usb_device_present,
        clear_recovery_status_fn: Callable[[], None] = clear_xtion_recovery_status,
    ) -> None:
        self._lock = threading.RLock()
        self._lifecycle_lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._interval_s = CAMERA_MONITOR_INTERVAL_S
        self._stale_ms = stale_ms
        self._failure_limit = max(1, failure_limit)
        self._restart_cooldown_ms = max(0, restart_cooldown_ms)
        self._restart_backoff_max_ms = max(self._restart_cooldown_ms, restart_backoff_max_ms)
        self._port_cycle_enabled = bool(port_cycle_enabled)
        self._restart_attempt_limit = max(3 if self._port_cycle_enabled else 2, restart_attempt_limit)
        self._current_restart_cooldown_ms = self._restart_cooldown_ms
        self._restart_fn = restart_fn
        self._process_running_fn = process_running_fn
        self._recovery_status_fn = recovery_status_fn
        self._usb_device_present_fn = usb_device_present_fn
        self._clear_recovery_status_fn = clear_recovery_status_fn
        self._last_rgb_frame_count: int | None = None
        self._last_depth_frame_count: int | None = None
        self._last_rgb_change_ms = monotonic_ms()
        self._last_depth_change_ms = monotonic_ms()
        self._last_state = "unknown"
        self._failure_count = 0
        self._restart_attempts = 0
        self._recovery_cycle_attempts = 0
        self._device_reset_attempted = False
        self._port_cycle_attempted = False
        self._restart_failure_streak = 0
        self._last_restart_ms = 0
        self._last_restart_at = ""
        self._last_restart_ok: bool | None = None
        self._last_restart_command_ok: bool | None = None
        self._last_restart_message = ""
        self._restart_rgb_observed: int | None = None
        self._restart_depth_observed: int | None = None
        self._restart_rgb_advanced = False
        self._restart_depth_advanced = False
        self._restart_in_progress = False
        self._restart_sequence = 0
        self._active_restart_sequence: int | None = None
        self._lifecycle_sequence = 0
        self._last_restart_cancelled = False
        self._latest_status: dict[str, Any] | None = None

    def start(self, interval_s: float | None = None) -> bool:
        with self._lifecycle_lock:
            if self._thread is not None and self._thread.is_alive():
                return False
            self._interval_s = max(0.01, float(interval_s if interval_s is not None else CAMERA_MONITOR_INTERVAL_S))
            self._stop_event.clear()
            with self._lock:
                self._lifecycle_sequence += 1
            self._thread = threading.Thread(
                target=self._run,
                name="camera-status-monitor",
                daemon=True,
            )
            self._thread.start()
            return True

    def stop(self, timeout_s: float = 2.0) -> bool:
        with self._lifecycle_lock:
            thread = self._thread
            if thread is None:
                return True
            self._stop_event.set()
            with self._lock:
                self._lifecycle_sequence += 1
        if thread is not threading.current_thread():
            thread.join(max(0.0, timeout_s))
        stopped = not thread.is_alive()
        if stopped:
            with self._lifecycle_lock:
                if self._thread is thread:
                    self._thread = None
        return stopped

    def snapshot(self) -> dict[str, Any]:
        latest = self._latest_status
        if latest is None:
            return self.poll()
        return copy.deepcopy(latest)

    def _run(self) -> None:
        while not self._stop_event.is_set():
            try:
                self.poll()
            except Exception as exc:
                push_event(f"camera background monitor failed: {exc}", level="error")
            self._stop_event.wait(self._interval_s)

    def _stream_axis_status(self, raw: dict[str, Any], *, prefix: str = "") -> dict[str, Any]:
        frame_key = f"{prefix}frame_count"
        fps_key = f"{prefix}fps"
        source_fps_key = f"{prefix}source_fps"
        frame_count = int(raw.get(frame_key) or 0)
        fps = float(raw.get(fps_key) or 0.0)
        source_fps = float(raw.get(source_fps_key) or 0.0)
        return {
            "frame_count": frame_count,
            "fps": round(fps, 2),
            "source_fps": round(source_fps, 2),
        }

    def _camera_error_detail(self, raw: dict[str, Any]) -> str:
        detail_keys = (
            "error",
            "last_error",
            "message",
            "detail",
            "status_message",
            "capture_error",
            "stream_error",
            "depth_last_error",
        )
        details: list[str] = []
        seen: set[str] = set()

        def add_detail(value: Any) -> None:
            if value is None:
                return
            if isinstance(value, (list, tuple)):
                for item in value:
                    add_detail(item)
                return
            text = str(value).strip()
            if not text or text.lower() in {"ok", "none", "null", "false", "--"}:
                return
            if text in seen:
                return
            seen.add(text)
            details.append(text[:180])

        for key in detail_keys:
            add_detail(raw.get(key))
        if isinstance(raw.get("errors"), list):
            add_detail(raw.get("errors"))

        return "; ".join(details)[:420]

    def poll(self) -> dict[str, Any]:
        now = monotonic_ms()
        raw = read_xtion_stream_status()
        with self._lock:
            if not raw:
                process_running = bool(self._process_running_fn())
                try:
                    recovery_marker = str(self._recovery_status_fn() or "").strip()
                except Exception:
                    recovery_marker = ""
                if recovery_marker == XTION_PORT_CYCLE_ATTEMPTED:
                    self._port_cycle_attempted = True
                    try:
                        usb_present = bool(self._usb_device_present_fn())
                    except Exception:
                        usb_present = False
                    status = {
                        "state": "recovering_after_port_cycle" if usb_present else "port_cycle_attempted",
                        "online": False,
                        "process_running": process_running,
                        "rgb_live": False,
                        "depth_live": False,
                        "reason": (
                            "Xtion USB re-enumerated after the persisted root-port cycle; restarting stream only"
                            if usb_present
                            else XTION_PORT_CYCLE_ATTEMPTED_REASON
                        ),
                        "checked_at": now_text(),
                        "last_frame_age_s": None,
                        "raw": {},
                    }
                elif recovery_marker == VBUS_POWER_CYCLE_REQUIRED:
                    try:
                        usb_present = bool(self._usb_device_present_fn())
                    except Exception:
                        usb_present = False
                    if usb_present:
                        status = {
                            "state": "recovering",
                            "online": False,
                            "process_running": process_running,
                            "rgb_live": False,
                            "depth_live": False,
                            "reason": "Xtion USB 设备已重新枚举，正在恢复相机流",
                            "checked_at": now_text(),
                            "last_frame_age_s": None,
                            "raw": {},
                        }
                    else:
                        status = {
                            "state": "vbus_power_cycle_required",
                            "online": False,
                            "process_running": process_running,
                            "rgb_live": False,
                            "depth_live": False,
                            "reason": VBUS_POWER_CYCLE_REASON,
                            "checked_at": now_text(),
                            "last_frame_age_s": None,
                            "raw": {},
                        }
                elif recovery_marker == DMESG_WINDOW_UNAVAILABLE:
                    status = {
                        "state": "dmesg_window_unavailable",
                        "online": False,
                        "process_running": process_running,
                        "rgb_live": False,
                        "depth_live": False,
                        "reason": DMESG_WINDOW_UNAVAILABLE_REASON,
                        "checked_at": now_text(),
                        "last_frame_age_s": None,
                        "raw": {},
                    }
                else:
                    status = {
                        "state": "offline",
                        "online": False,
                        "process_running": process_running,
                        "rgb_live": False,
                        "depth_live": False,
                        "reason": "8080 status.json unavailable",
                        "checked_at": now_text(),
                        "last_frame_age_s": None,
                        "raw": {},
                    }
            else:
                rgb = self._stream_axis_status(raw)
                depth = self._stream_axis_status(raw, prefix="depth_")
                if self._last_rgb_frame_count != rgb["frame_count"]:
                    self._last_rgb_frame_count = rgb["frame_count"]
                    self._last_rgb_change_ms = now
                if self._last_depth_frame_count != depth["frame_count"]:
                    self._last_depth_frame_count = depth["frame_count"]
                    self._last_depth_change_ms = now

                rgb_age_ms = now - self._last_rgb_change_ms
                depth_age_ms = now - self._last_depth_change_ms
                rgb_live = rgb["frame_count"] > 0 and rgb_age_ms <= self._stale_ms
                depth_live = depth["frame_count"] > 0 and depth_age_ms <= self._stale_ms
                if rgb_live and depth_live:
                    state = "online"
                    reason = "RGB/Depth frame counters active"
                elif rgb_live or depth_live:
                    state = "degraded"
                    missing_stream = "Depth" if rgb_live else "RGB"
                    active_stream = "RGB" if rgb_live else "Depth"
                    reason = f"{active_stream} frame counter active; {missing_stream} frame counter stopped"
                else:
                    state = "stale"
                    reason = "RGB/Depth frame counters stopped"
                error_detail = self._camera_error_detail(raw)
                if state != "online" and error_detail:
                    reason = f"{reason}: {error_detail}"
                status = {
                    "state": state,
                    "online": state == "online",
                    "process_running": True,
                    "rgb_live": rgb_live,
                    "depth_live": depth_live,
                    "reason": reason,
                    "checked_at": now_text(),
                    "last_frame_age_s": round(max(rgb_age_ms, depth_age_ms) / 1000.0, 1),
                    "rgb": {**rgb, "age_s": round(rgb_age_ms / 1000.0, 1), "live": rgb_live},
                    "depth": {**depth, "age_s": round(depth_age_ms / 1000.0, 1), "live": depth_live},
                    "raw": raw,
                }

            if status["state"] != self._last_state:
                level = "info" if status["state"] == "online" else "warn"
                push_event(f"camera stream {status['state']}: {status['reason']}", level=level)
                self._last_state = status["state"]

            restart_result, restart_plan = self._maybe_restart_locked(now, status)
            if restart_plan is None:
                self._set_recovery_locked(status, restart_result)
                self._latest_status = copy.deepcopy(status)
                return copy.deepcopy(status)

        return self._execute_restart_plan(restart_plan, status)

    def _observe_restart_frames_locked(self, status: dict[str, Any]) -> bool:
        if not self._last_restart_ms or self._last_restart_ok is True:
            return False

        rgb_status = status.get("rgb") if isinstance(status.get("rgb"), dict) else {}
        depth_status = status.get("depth") if isinstance(status.get("depth"), dict) else {}
        rgb_count = int(rgb_status.get("frame_count") or 0)
        depth_count = int(depth_status.get("frame_count") or 0)

        if rgb_count > 0:
            if self._restart_rgb_observed is None:
                self._restart_rgb_observed = rgb_count
            elif rgb_count != self._restart_rgb_observed:
                self._restart_rgb_advanced = True
        if depth_count > 0:
            if self._restart_depth_observed is None:
                self._restart_depth_observed = depth_count
            elif depth_count != self._restart_depth_observed:
                self._restart_depth_advanced = True

        if status["state"] == "online" and self._restart_rgb_advanced and self._restart_depth_advanced:
            self._last_restart_ok = True
            self._last_restart_message = "RGB/Depth frame counters advanced after restart"
            try:
                self._clear_recovery_status_fn()
            except Exception as exc:
                push_event(f"camera recovered but recovery marker clear failed: {exc}", level="warn")
            push_event(f"camera recovery confirmed: {self._last_restart_message}", level="info")
            return True

        if self._restart_rgb_observed is not None or self._restart_depth_observed is not None:
            self._last_restart_message = "process started; waiting for RGB/Depth frame counters to advance"
        return False

    def _set_recovery_locked(self, status: dict[str, Any], restart_result: dict[str, Any] | None = None) -> None:
        recovery_now = monotonic_ms()
        blocked_code = {
            "vbus_power_cycle_required": VBUS_POWER_CYCLE_REQUIRED,
            "port_cycle_attempted": XTION_PORT_CYCLE_ATTEMPTED,
            "dmesg_window_unavailable": DMESG_WINDOW_UNAVAILABLE,
        }.get(str(status.get("state") or ""), "")
        status["recovery"] = {
            "failure_count": self._failure_count,
            "failure_limit": self._failure_limit,
            "restart_attempts": self._restart_attempts,
            "cycle_attempts": self._recovery_cycle_attempts,
            "attempt_limit": self._restart_attempt_limit,
            "attempts_exhausted": self._recovery_cycle_attempts >= self._restart_attempt_limit,
            "device_reset_attempted": self._device_reset_attempted,
            "port_cycle_enabled": self._port_cycle_enabled,
            "port_cycle_attempted": self._port_cycle_attempted,
            "restart_failure_streak": self._restart_failure_streak,
            "restart_in_progress": self._restart_in_progress,
            "last_restart_cancelled": self._last_restart_cancelled,
            "last_restart_at": self._last_restart_at,
            "last_restart_ok": self._last_restart_ok,
            "last_restart_command_ok": self._last_restart_command_ok,
            "last_restart_message": self._last_restart_message,
            "cooldown_s": round(max(0, self._current_restart_cooldown_ms - (recovery_now - self._last_restart_ms)) / 1000.0, 1)
            if self._last_restart_ms
            else 0.0,
            "cooldown_limit_s": round(self._current_restart_cooldown_ms / 1000.0, 1),
            "blocked": bool(blocked_code),
            "blocked_code": blocked_code,
        }
        if restart_result is not None:
            status["recovery"]["last_result"] = restart_result

    def _maybe_restart_locked(
        self, now: int, status: dict[str, Any]
    ) -> tuple[dict[str, Any] | None, dict[str, Any] | None]:
        if status["state"] == "online":
            self._failure_count = 0
            recovery_confirmed = self._observe_restart_frames_locked(status)
            if self._restart_attempts == 0 or recovery_confirmed or self._last_restart_ok is True:
                self._restart_failure_streak = 0
                self._current_restart_cooldown_ms = self._restart_cooldown_ms
            if recovery_confirmed:
                self._recovery_cycle_attempts = 0
                self._device_reset_attempted = False
                self._port_cycle_attempted = False
            return None, None
        port_cycle_pending = (
            status["state"] == "vbus_power_cycle_required"
            and self._port_cycle_enabled
            and not self._port_cycle_attempted
        )
        if status["state"] in {
            "vbus_power_cycle_required",
            "port_cycle_attempted",
            "dmesg_window_unavailable",
        } and not port_cycle_pending:
            blocked_code = (
                VBUS_POWER_CYCLE_REQUIRED
                if status["state"] == "vbus_power_cycle_required"
                else XTION_PORT_CYCLE_ATTEMPTED
                if status["state"] == "port_cycle_attempted"
                else DMESG_WINDOW_UNAVAILABLE
            )
            blocked_reason = (
                VBUS_POWER_CYCLE_REASON
                if blocked_code == VBUS_POWER_CYCLE_REQUIRED
                else XTION_PORT_CYCLE_ATTEMPTED_REASON
                if blocked_code == XTION_PORT_CYCLE_ATTEMPTED
                else DMESG_WINDOW_UNAVAILABLE_REASON
            )
            self._failure_count = 0
            self._last_restart_ok = False
            self._last_restart_command_ok = False
            self._last_restart_message = blocked_reason
            return {
                "ok": False,
                "blocked": True,
                "code": blocked_code,
                "message": blocked_reason,
            }, None
        active_capture = globals().get("capture_service")
        if active_capture is not None:
            try:
                capture_status = active_capture.status()
            except Exception:
                capture_status = {}
            if isinstance(capture_status, dict) and bool(capture_status.get("busy")):
                self._failure_count = 0
                return None, None
        restart_required = status["state"] != "online"
        if not restart_required:
            self._failure_count = 0
            return None, None
        if camera_stream_paused_for_capture:
            return {"ok": False, "skipped": True, "message": "camera stream paused for capture"}, None
        if self._restart_in_progress:
            return {"ok": False, "skipped": True, "message": "camera restart already in progress"}, None

        force_restart = status["state"] == "recovering"
        if port_cycle_pending:
            self._failure_count = self._failure_limit
            self._last_restart_ms = 0
        elif force_restart:
            self._failure_count = self._failure_limit
            self._last_restart_ms = 0
            self._restart_failure_streak = 0
            self._current_restart_cooldown_ms = self._restart_cooldown_ms
            self._recovery_cycle_attempts = 0
            self._device_reset_attempted = False
            self._port_cycle_attempted = False
        else:
            self._failure_count += 1
        if self._restart_fn is None:
            return None, None
        if self._failure_count < self._failure_limit:
            return None, None
        if self._recovery_cycle_attempts >= self._restart_attempt_limit:
            self._failure_count = self._failure_limit
            return {
                "ok": False,
                "blocked": True,
                "code": "CAMERA_AUTOMATIC_RECOVERY_EXHAUSTED",
                "message": "automatic camera recovery attempt limit reached",
            }, None
        if not force_restart and self._last_restart_ms and (now - self._last_restart_ms) < self._current_restart_cooldown_ms:
            return None, None

        if not _camera_process_lock.acquire(blocking=False):
            self._failure_count = 0
            return {"ok": False, "skipped": True, "message": "camera owned by four-angle capture"}, None
        if camera_stream_paused_for_capture:
            _camera_process_lock.release()
            self._failure_count = 0
            return {"ok": False, "skipped": True, "message": "camera stream paused for capture"}, None

        reason = str(status.get("reason") or status.get("state") or "camera stream failure")
        if port_cycle_pending:
            recovery_stage = "dedicated-port-cycle"
        elif self._recovery_cycle_attempts == 0:
            recovery_stage = "process-restart"
        elif not self._device_reset_attempted:
            recovery_stage = "device-authorized-reset"
        elif self._port_cycle_enabled and not self._port_cycle_attempted:
            recovery_stage = "dedicated-port-cycle"
        else:
            recovery_stage = "process-restart"
        self._restart_attempts += 1
        self._recovery_cycle_attempts += 1
        if recovery_stage == "device-authorized-reset":
            self._device_reset_attempted = True
        elif recovery_stage == "dedicated-port-cycle":
            self._port_cycle_attempted = True
        self._last_restart_at = now_text()
        self._failure_count = 0
        self._restart_in_progress = True
        self._restart_sequence += 1
        self._active_restart_sequence = self._restart_sequence
        self._last_restart_cancelled = False
        push_event(
            f"camera restart attempt {self._restart_attempts} stage={recovery_stage}: {reason}",
            level="warn",
        )
        restart_status = dict(status)
        restart_status["recovery_stage"] = recovery_stage
        return None, {
            "sequence": self._restart_sequence,
            "lifecycle_sequence": self._lifecycle_sequence,
            "reason": reason,
            "status": restart_status,
        }

    def _execute_restart_plan(self, restart_plan: dict[str, Any], status: dict[str, Any]) -> dict[str, Any]:
        try:
            result = self._restart_fn(restart_plan["reason"], restart_plan["status"])
            if not isinstance(result, dict):
                result = {"ok": False, "message": "camera restart returned an invalid result"}
        except Exception as exc:
            result = {"ok": False, "message": str(exc)}
        finally:
            _camera_process_lock.release()

        with self._lock:
            sequence = restart_plan["sequence"]
            cancelled = (
                self._active_restart_sequence != sequence
                or self._lifecycle_sequence != restart_plan["lifecycle_sequence"]
                or self._stop_event.is_set()
            )
            if self._active_restart_sequence == sequence:
                self._restart_in_progress = False
                self._active_restart_sequence = None

            if cancelled:
                result = {
                    "ok": False,
                    "cancelled": True,
                    "message": "camera monitor stopped before restart result could be committed",
                }
                self._last_restart_cancelled = True
                self._last_restart_command_ok = None
                self._last_restart_ok = None
                self._last_restart_message = result["message"]
                push_event(f"camera restart cancelled: {self._last_restart_message}", level="warn")
            else:
                self._last_restart_ms = monotonic_ms()
                self._restart_failure_streak += 1
                backoff_shift = min(max(0, self._restart_failure_streak - 1), 20)
                self._current_restart_cooldown_ms = min(
                    self._restart_backoff_max_ms,
                    self._restart_cooldown_ms * (1 << backoff_shift),
                )
                self._last_restart_command_ok = bool(result.get("ok"))
                self._last_restart_ok = False
                self._restart_rgb_observed = None
                self._restart_depth_observed = None
                self._restart_rgb_advanced = False
                self._restart_depth_advanced = False
                self._last_restart_cancelled = False
                command_message = str(result.get("message") or "")
                if result.get("code") == VBUS_POWER_CYCLE_REQUIRED:
                    status.update({
                        "state": "vbus_power_cycle_required",
                        "online": False,
                        "rgb_live": False,
                        "depth_live": False,
                        "reason": VBUS_POWER_CYCLE_REASON,
                    })
                elif result.get("ok") and status.get("state") == "vbus_power_cycle_required":
                    status.update({
                        "state": "recovering",
                        "online": False,
                        "rgb_live": False,
                        "depth_live": False,
                        "reason": "dedicated Xtion root-port cycle completed; waiting for RGB/Depth frames",
                    })
                elif result.get("code") == DMESG_WINDOW_UNAVAILABLE:
                    status.update({
                        "state": "dmesg_window_unavailable",
                        "online": False,
                        "rgb_live": False,
                        "depth_live": False,
                        "reason": DMESG_WINDOW_UNAVAILABLE_REASON,
                    })
                    command_message = DMESG_WINDOW_UNAVAILABLE_REASON
                if self._last_restart_command_ok:
                    self._last_restart_message = f"process started; waiting for RGB/Depth frames: {command_message}"
                    push_event(f"camera restart command completed: {self._last_restart_message}", level="warn")
                else:
                    self._last_restart_message = command_message
                    push_event(f"camera restart failed: {self._last_restart_message}", level="error")

            self._set_recovery_locked(status, result)
            self._latest_status = copy.deepcopy(status)
            return copy.deepcopy(status)


camera_monitor = CameraStatusMonitor()


def clamp_value(value: Any, min_value: float, max_value: float, default: float) -> float:
    try:
        numeric = float(value)
    except (TypeError, ValueError):
        numeric = default
    return max(min_value, min(max_value, numeric))


def normalize_turntable_angle_deg(value: Any, default: float = 0.0) -> float:
    try:
        numeric = float(value)
    except (TypeError, ValueError):
        numeric = float(default)
    normalized = ((numeric + 180.0) % 360.0) - 180.0
    if normalized == -180.0 and numeric > 0.0:
        normalized = 180.0
    return round(normalized, 3)


def _gimbal_home_axis_settled(
    *,
    axis_name: str,
    target_deg: float,
    actual_deg: float,
    height_mm: float,
    busy: bool,
    fault: bool,
    pending: bool,
    target_matched: bool,
) -> bool:
    if busy or fault:
        return False
    if not pending and abs(actual_deg - target_deg) <= GIMBAL_POSITION_WARNING_DEG:
        return True

    # RT keeps a small positive Tilt hold at low height so feedback cannot
    # chatter below the 0-degree collision boundary. Mirror that exact safe
    # band here instead of treating RT's accepted posture as a failed home.
    return (
        axis_name == "tilt"
        and abs(target_deg) <= 0.001
        and height_mm <= GIMBAL_SAFE_HEIGHT_MAX_MM
        and HEIGHT_HOME_SAFE_TILT_MIN_DEG <= actual_deg <= HEIGHT_HOME_SAFE_TILT_DEG
        and target_matched
    )


def turntable_angle_error_deg(actual: Any, target: Any) -> float:
    return normalize_turntable_angle_deg(float(actual) - float(target), 0.0)


def normalize_control_payload(
    control: dict[str, Any],
    *,
    warnings: list[str] | None = None,
    clamped_axes: dict[str, dict[str, float]] | None = None,
) -> dict[str, float]:
    normalized: dict[str, float] = {}

    def bounded_axis(axis: str, min_value: float, max_value: float, default: float) -> float:
        raw_value = control.get(axis)
        try:
            requested = float(raw_value)
        except (TypeError, ValueError):
            requested = float(default)
        if not math.isfinite(requested):
            requested = float(default)
        applied = clamp_value(requested, min_value, max_value, default)
        if applied != requested:
            warning = (
                f"{axis} requested {requested:.3f} outside "
                f"[{min_value:.1f}, {max_value:.1f}]; clamped to {applied:.3f}"
            )
            if warnings is not None:
                warnings.append(warning)
            if clamped_axes is not None:
                clamped_axes[axis] = {
                    "requested": requested,
                    "applied": applied,
                    "min": min_value,
                    "max": max_value,
                }
        return applied

    if "turntable" in control:
        normalized["turntable"] = normalize_turntable_angle_deg(control.get("turntable"), 0.0)
    if "turntable_relative" in control:
        normalized["turntable_relative"] = clamp_value(
            control.get("turntable_relative"),
            TURNTABLE_RELATIVE_MIN_DEG,
            TURNTABLE_RELATIVE_MAX_DEG,
            0.0,
        )
    if "height" in control:
        normalized["height"] = clamp_value(control.get("height"), HEIGHT_MIN_MM, HEIGHT_MAX_MM, HEIGHT_MIN_MM)
    if "pan" in control:
        normalized["pan"] = bounded_axis("pan", PAN_MIN_DEG, PAN_MAX_DEG, 0.0)
    if "tilt" in control:
        normalized["tilt"] = bounded_axis("tilt", TILT_MIN_DEG, TILT_MAX_DEG, 0.0)
    return normalized


def motion_limits_snapshot() -> dict[str, dict[str, float | str]]:
    return {
        "turntable": {"min": TURNTABLE_MIN_DEG, "max": TURNTABLE_MAX_DEG, "unit": "deg"},
        "height": {"min": HEIGHT_MIN_MM, "max": HEIGHT_MAX_MM, "unit": "mm"},
        "pan": {"min": PAN_MIN_DEG, "max": PAN_MAX_DEG, "unit": "deg"},
        "tilt": {"min": TILT_MIN_DEG, "max": TILT_MAX_DEG, "unit": "deg"},
    }


def gimbal_collision_guard_error(
    *,
    current_height_mm: float,
    current_pan_deg: float,
    current_tilt_deg: float,
    target_height_mm: float,
    target_pan_deg: float,
    target_tilt_deg: float,
    requested_axes: set[str],
) -> str | None:
    if (
        target_height_mm <= GIMBAL_SAFE_HEIGHT_MAX_MM
        and target_tilt_deg < GIMBAL_SAFE_TILT_MIN_DEG
    ):
        return f"Tilt 安全限制：Tilt 不能低于 {GIMBAL_SAFE_TILT_MIN_DEG:.1f}°"

    final_low_flat = (
        target_height_mm <= GIMBAL_SAFE_HEIGHT_MAX_MM
        and target_tilt_deg <= GIMBAL_SAFE_TILT_EPS_DEG
    )
    if final_low_flat and abs(target_pan_deg) > GIMBAL_SAFE_PAN_LIMIT_DEG:
        return f"防撞限制：低位 Tilt 接近 0°时，Pan 只能在 ±{GIMBAL_SAFE_PAN_LIMIT_DEG:.0f}° 内"

    starts_low_flat = (
        current_height_mm <= GIMBAL_SAFE_HEIGHT_MAX_MM
        and current_tilt_deg <= GIMBAL_SAFE_TILT_EPS_DEG
    )
    if (
        {"pan", "tilt"}.issubset(requested_axes)
        and starts_low_flat
        and target_tilt_deg > GIMBAL_SAFE_TILT_EPS_DEG
        and abs(target_pan_deg) > GIMBAL_SAFE_PAN_LIMIT_DEG
    ):
        return "防撞限制：当前高度轴 0-20mm 且 Tilt 为 0°附近，请先把 Tilt 调到 0°以上，再单独转动 Pan"

    return None


def summarize_axis_results(results: dict[str, Any]) -> tuple[list[str], list[str], list[str]]:
    successful: list[str] = []
    failed: list[str] = []
    skipped: list[str] = []
    for axis, raw_result in results.items():
        if not isinstance(raw_result, dict):
            continue
        if raw_result.get("ok") is False:
            failed.append(axis)
        elif raw_result.get("skipped"):
            skipped.append(axis)
        elif raw_result.get("ok") is True and raw_result.get("state") != "pending":
            successful.append(axis)
    return successful, failed, skipped


AXIS_DISPLAY_NAMES = {
    "turntable": "转盘",
    "height": "高度轴",
    "pan": "云台 Pan",
    "tilt": "云台 Tilt",
}


def axis_display_name(axis: str) -> str:
    return AXIS_DISPLAY_NAMES.get(axis, axis)


def format_axis_list(axes: list[str]) -> str:
    return ", ".join(axis_display_name(axis) for axis in axes)


def format_axis_messages(messages: list[str]) -> str:
    formatted: list[str] = []
    for message in messages:
        axis, sep, detail = message.partition(": ")
        if sep and axis in AXIS_DISPLAY_NAMES:
            formatted.append(f"{axis_display_name(axis)}: {detail}")
        else:
            formatted.append(message)
    return " | ".join(formatted)


def annotate_axis_payload(
    payload: dict[str, Any],
    results: dict[str, Any],
    errors: list[str],
    warnings: list[str],
    event_prefix: str,
) -> None:
    successful, failed, skipped = summarize_axis_results(results)
    pending = [
        axis
        for axis, raw_result in results.items()
        if isinstance(raw_result, dict)
        and raw_result.get("ok") is True
        and raw_result.get("state") == "pending"
    ]
    result_warnings = [
        f"{axis}: {raw_result.get('warning')}"
        for axis, raw_result in results.items()
        if isinstance(raw_result, dict)
        and raw_result.get("warning")
        and raw_result.get("state") != "pending"
    ]
    result_notes = [
        f"{axis}: {raw_result.get('note')}"
        for axis, raw_result in results.items()
        if isinstance(raw_result, dict) and raw_result.get("note")
    ]
    combined_warnings = [*warnings, *result_warnings]
    if successful:
        payload["successful_axes"] = successful
    if failed:
        payload["failed_axes"] = failed
    if skipped:
        payload["skipped_axes"] = skipped
    if pending:
        payload["pending_axes"] = pending
    if result_notes:
        payload["notes"] = result_notes

    if errors:
        payload["errors"] = errors
        if successful:
            payload["partial_ok"] = True
            push_event(
                f"{event_prefix} partial: 成功={format_axis_list(successful)}; "
                f"失败={format_axis_messages(errors)}",
                level="warn",
            )
        else:
            push_event(f"{event_prefix} failed: " + format_axis_messages(errors), level="error")
    elif combined_warnings:
        payload["warnings"] = combined_warnings
        push_event(f"{event_prefix} warnings: " + format_axis_messages(combined_warnings), level="warn")
    elif pending:
        pending_messages = result_notes or [f"{axis}: motion in progress" for axis in pending]
        push_event(f"{event_prefix} pending: " + format_axis_messages(pending_messages), level="info")
    elif successful:
        push_event(f"{event_prefix} applied: " + format_axis_list(successful))
    elif skipped:
        push_event(f"{event_prefix} skipped: " + format_axis_list(skipped), level="warn")


def to_deg(mdeg: Any) -> float:
    return round(float(mdeg) / 1000.0, 3)


def pan_hardware_to_logical_deg(mdeg: Any) -> float:
    return -to_deg(mdeg)


def to_mm(um: Any) -> float:
    return round(float(um) / 1000.0, 3)


def _format_linkage_context(status: dict[str, Any] | None) -> str:
    status = status if isinstance(status, dict) else {}
    try:
        angle_deg = to_deg(status.get("target_turntable_mdeg", 0) or 0)
    except (TypeError, ValueError):
        angle_deg = 0.0
    try:
        actual_turntable = to_deg(status.get("actual_turntable_mdeg", 0) or 0)
    except (TypeError, ValueError):
        actual_turntable = 0.0
    try:
        target_height = to_mm(status.get("target_height_um", 0) or 0)
        actual_height = to_mm(status.get("actual_height_um", 0) or 0)
    except (TypeError, ValueError):
        target_height = 0.0
        actual_height = 0.0
    try:
        target_pan = pan_hardware_to_logical_deg(status.get("target_pan_mdeg", 0) or 0)
        actual_pan = pan_hardware_to_logical_deg(status.get("actual_pan_mdeg", 0) or 0)
        target_tilt = to_deg(status.get("target_tilt_mdeg", 0) or 0)
        actual_tilt = to_deg(status.get("actual_tilt_mdeg", 0) or 0)
    except (TypeError, ValueError):
        target_pan = actual_pan = target_tilt = actual_tilt = 0.0
    return (
        f"ready_seq={int(status.get('capture_ready_seq', 0) or 0)} "
        f"done_seq={int(status.get('capture_done_seq', 0) or 0)} "
        f"task_type={int(status.get('task_type', 0) or 0)} "
        f"task_state={status.get('task_state', '')} "
        f"capture_index={int(status.get('capture_index', 0) or 0)} "
        f"target_turntable={angle_deg:.3f}deg "
        f"actual_turntable={actual_turntable:.3f}deg "
        f"target_height={target_height:.3f}mm "
        f"actual_height={actual_height:.3f}mm "
        f"target_pan={target_pan:.3f}deg "
        f"actual_pan={actual_pan:.3f}deg "
        f"target_tilt={target_tilt:.3f}deg "
        f"actual_tilt={actual_tilt:.3f}deg "
        f"moving_flags=0x{int(status.get('moving_flags', 0) or 0):x} "
        f"fault_flags=0x{int(status.get('fault_flags', 0) or 0):x} "
        f"stable_flags=0x{int(status.get('stable_flags', 0) or 0):x} "
        f"block_reason={int(status.get('block_reason', 0) or 0)}"
    )


@dataclass
class MotionTargets:
    turntable_deg: float = 0.0
    height_mm: float = 120.0
    pan_deg: float = 0.0
    tilt_deg: float = 0.0


def axis_snapshot(
    target: float,
    actual: float | None,
    unit: str,
    enabled: bool,
    moving: bool,
    fault: bool,
    *,
    circular_error: bool = False,
    **extra: Any,
) -> dict[str, Any]:
    target_f = float(target)
    actual_f = float(actual) if actual is not None else None
    error_f = (
        turntable_angle_error_deg(actual_f, target_f) if circular_error else actual_f - target_f
    ) if actual_f is not None else None
    busy = bool(moving) or bool(extra.get("homing", False))

    def result_is_fault(value: Any) -> bool:
        try:
            return int(value or 0) > 1
        except (TypeError, ValueError):
            return True

    try:
        mks_fault = int(extra.get("mks_status", 0) or 0) not in (0, 1)
    except (TypeError, ValueError):
        mks_fault = True
    result_historical = bool(extra.get("result_historical", False))
    fault_latched = bool(
        fault
        or extra.get("fault_latched", False)
        or (
            not result_historical
            and (
                result_is_fault(extra.get("last_result", 0))
                or result_is_fault(extra.get("last_error", 0))
            )
        )
        or mks_fault
    )
    snapshot = {
        "target": round(target_f, 3),
        "actual": round(actual_f, 3) if actual_f is not None else None,
        "error": round(error_f, 4) if error_f is not None else None,
        "unit": unit,
        "enabled": bool(enabled),
        "moving": bool(moving),
        "fault": fault_latched,
    }
    tolerance = extra.get("position_tolerance")
    if tolerance is not None:
        try:
            tolerance_f = abs(float(tolerance))
        except (TypeError, ValueError):
            tolerance_f = 0.0
        snapshot["position_tolerance"] = round(tolerance_f, 4)
        snapshot["position_warning"] = bool(
            error_f is not None and (not busy) and tolerance_f > 0.0 and abs(error_f) > tolerance_f
        )
    snapshot.update(extra)
    snapshot["fault"] = fault_latched
    if fault_latched:
        snapshot["fault_latched"] = True
    return snapshot


class MotionBackend:
    name = "mock"

    def snapshot(self) -> dict[str, Any]:
        raise NotImplementedError

    def apply_control(self, control: dict[str, Any]) -> dict[str, Any]:
        raise NotImplementedError

    def move_turntable_relative(self, delta_deg: float) -> dict[str, Any]:
        raise NotImplementedError

    def home_axes(self, axes: tuple[str, ...]) -> dict[str, Any]:
        control = {axis: 0.0 for axis in axes if axis in {"turntable", "height", "pan", "tilt"}}
        return self.apply_control(control)

    def clear_errors(self) -> dict[str, Any]:
        raise NotImplementedError

    def msh_exec(self, command: str, timeout_ms: int = 5000) -> dict[str, Any]:
        raise NotImplementedError

    def msh_console_log(self) -> dict[str, Any]:
        raise NotImplementedError


class LinuxFsusGimbalSerialBackend:
    name = "linux-serial"

    PACK_REQUEST_HEADER = 0x4C12
    PACK_RESPONSE_HEADER = 0x1C05
    CMD_PING = 1
    CMD_WRITE_DATA = 4
    CMD_SET_ANGLE = 8
    CMD_SET_ANGLE_MTURN = 13
    CMD_SET_ANGLE_MTURN_BY_VELOCITY = 15
    PARAM_SERVO_ID = 34
    MAX_PAYLOAD = 32
    FRAME_OVERHEAD = 5

    _BAUD_ATTRS = {
        9600: "B9600",
        19200: "B19200",
        38400: "B38400",
        57600: "B57600",
        115200: "B115200",
        230400: "B230400",
        250000: "B250000",
        500000: "B500000",
        1000000: "B1000000",
    }

    def __init__(
        self,
        tty: str | None = None,
        baud: int | None = None,
        pan_id: int | None = None,
        tilt_id: int | None = None,
    ) -> None:
        self.tty = tty or os.environ.get("RTPA_GIMBAL_TTY", "")
        self.baud = int(baud or os.environ.get("RTPA_GIMBAL_BAUD", "115200"))
        self.pan_id = int(pan_id if pan_id is not None else os.environ.get("RTPA_GIMBAL_PAN_ID", "1"))
        self.tilt_id = int(tilt_id if tilt_id is not None else os.environ.get("RTPA_GIMBAL_TILT_ID", "2"))
        backend_mode = os.environ.get("RTPA_GIMBAL_BACKEND", "auto").lower()
        maintenance_mode = os.environ.get("RTPA_GIMBAL_MAINTENANCE_MODE", "").lower() in {
            "1",
            "true",
            "yes",
            "on",
        }
        self.enabled = (
            maintenance_mode
            and backend_mode in {"linux", "linux-serial", "serial"}
            and bool(self.tty or self._candidate_ttys())
        )
        self.error_count = 0
        self.last_error = 0
        self._lock = threading.RLock()
        self._fd: int | None = None

    @staticmethod
    def checksum(cmd: int, payload: bytes, response: bool = False) -> int:
        header = (
            LinuxFsusGimbalSerialBackend.PACK_RESPONSE_HEADER
            if response
            else LinuxFsusGimbalSerialBackend.PACK_REQUEST_HEADER
        )
        total = (header & 0xFF) + ((header >> 8) & 0xFF) + (cmd & 0xFF) + len(payload)
        total += sum(payload)
        return total & 0xFF

    @classmethod
    def build_request_frame(cls, cmd: int, payload: bytes) -> bytes:
        if len(payload) > cls.MAX_PAYLOAD:
            raise ValueError(f"FSUS payload too long: {len(payload)}")
        return bytes(
            [
                cls.PACK_REQUEST_HEADER & 0xFF,
                (cls.PACK_REQUEST_HEADER >> 8) & 0xFF,
                cmd & 0xFF,
                len(payload) & 0xFF,
            ]
        ) + payload + bytes([cls.checksum(cmd, payload, response=False)])

    @classmethod
    def decode_response_frame(cls, raw: bytes) -> dict[str, Any]:
        if len(raw) < cls.FRAME_OVERHEAD:
            raise OSError(errno.EPROTO, "short FSUS response")
        if raw[0] != (cls.PACK_RESPONSE_HEADER & 0xFF) or raw[1] != ((cls.PACK_RESPONSE_HEADER >> 8) & 0xFF):
            raise OSError(errno.EPROTO, "bad FSUS response header")
        cmd = raw[2]
        length = raw[3]
        if len(raw) != length + cls.FRAME_OVERHEAD:
            raise OSError(errno.EPROTO, "bad FSUS response length")
        payload = raw[4 : 4 + length]
        expected = cls.checksum(cmd, payload, response=True)
        if raw[-1] != expected:
            raise OSError(errno.EPROTO, f"bad FSUS checksum: got=0x{raw[-1]:02x} expected=0x{expected:02x}")
        return {"cmd": cmd, "payload": payload}

    @staticmethod
    def _candidate_ttys() -> list[str]:
        candidates: list[str] = []
        for pattern in ("/dev/serial/by-id/*", "/dev/ttyUSB*", "/dev/ttyACM*"):
            candidates.extend(sorted(glob.glob(pattern)))
        return candidates

    def _resolve_tty(self) -> str:
        if self.tty:
            return self.tty
        candidates = self._candidate_ttys()
        if not candidates:
            raise FileNotFoundError("no Linux gimbal serial device found; expected /dev/ttyUSB* or /dev/ttyACM*")
        self.tty = candidates[0]
        return self.tty

    def _open_locked(self) -> int:
        if self._fd is not None:
            return self._fd

        tty = self._resolve_tty()
        fd = os.open(tty, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            attrs = termios.tcgetattr(fd)
            attrs[0] = 0
            attrs[1] = 0
            attrs[2] = termios.CLOCAL | termios.CREAD | termios.CS8
            attrs[3] = 0
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0
            baud_attr = self._BAUD_ATTRS.get(self.baud)
            baud_value = getattr(termios, baud_attr, None) if baud_attr else None
            if baud_value is None:
                raise ValueError(f"unsupported gimbal baudrate on Linux termios: {self.baud}")
            attrs[4] = baud_value
            attrs[5] = baud_value
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            termios.tcflush(fd, termios.TCIOFLUSH)
        except Exception:
            os.close(fd)
            raise

        self._fd = fd
        return fd

    def close(self) -> None:
        with self._lock:
            if self._fd is not None:
                os.close(self._fd)
                self._fd = None

    def _write_frame_locked(self, cmd: int, payload: bytes) -> None:
        fd = self._open_locked()
        frame = self.build_request_frame(cmd, payload)
        termios.tcflush(fd, termios.TCIFLUSH)
        os.write(fd, frame)
        termios.tcdrain(fd)

    def _read_response_locked(self, expected_cmd: int, timeout_ms: int) -> dict[str, Any]:
        fd = self._open_locked()
        deadline = time.monotonic() + max(0.001, timeout_ms / 1000.0)
        buffer = bytearray()
        header = bytes([self.PACK_RESPONSE_HEADER & 0xFF, (self.PACK_RESPONSE_HEADER >> 8) & 0xFF])

        while time.monotonic() < deadline:
            remaining = max(0.001, deadline - time.monotonic())
            ready, _, _ = select.select([fd], [], [], remaining)
            if not ready:
                continue
            chunk = os.read(fd, 64)
            if not chunk:
                continue
            buffer.extend(chunk)

            while True:
                index = bytes(buffer).find(header)
                if index < 0:
                    if len(buffer) > 1:
                        del buffer[:-1]
                    break
                if index:
                    del buffer[:index]
                if len(buffer) < 4:
                    break
                frame_len = int(buffer[3]) + self.FRAME_OVERHEAD
                if frame_len > self.MAX_PAYLOAD + self.FRAME_OVERHEAD:
                    del buffer[0]
                    continue
                if len(buffer) < frame_len:
                    break
                frame = bytes(buffer[:frame_len])
                del buffer[:frame_len]
                decoded = self.decode_response_frame(frame)
                if decoded["cmd"] == expected_cmd:
                    return decoded

        raise TimeoutError(f"FSUS command {expected_cmd} timed out on {self._resolve_tty()}")

    def exchange(self, cmd: int, payload: bytes, timeout_ms: int = 120) -> dict[str, Any]:
        with self._lock:
            self._write_frame_locked(cmd, payload)
            return self._read_response_locked(cmd, timeout_ms)

    def send_no_reply(self, cmd: int, payload: bytes) -> None:
        with self._lock:
            self._write_frame_locked(cmd, payload)

    def ping(self, servo_id: int, timeout_ms: int = 120) -> bool:
        response = self.exchange(self.CMD_PING, bytes([servo_id & 0xFF]), timeout_ms)
        payload = response["payload"]
        return bool(payload and payload[0] == (servo_id & 0xFF))

    def scan_ids(self, start: int = 0, end: int = 253) -> list[int]:
        hits: list[int] = []
        for servo_id in range(max(0, start), min(253, end) + 1):
            try:
                if self.ping(servo_id):
                    hits.append(servo_id)
            except Exception:
                continue
        return hits

    def set_servo_id(self, current_id: int, new_id: int) -> dict[str, Any]:
        if not 0 <= int(current_id) <= 253 or not 0 <= int(new_id) <= 253:
            raise ValueError("FSUS servo id must be in 0..253")
        payload = bytes([current_id & 0xFF, self.PARAM_SERVO_ID, new_id & 0xFF])
        response = self.exchange(self.CMD_WRITE_DATA, payload, timeout_ms=250)
        data = response["payload"]
        ok = len(data) >= 3 and data[0] == (current_id & 0xFF) and data[1] == self.PARAM_SERVO_ID and data[2] == 1
        if not ok:
            raise OSError(errno.EPROTO, f"FSUS set id rejected: payload={data.hex(' ')}")
        return {"ok": True, "current_id": current_id, "new_id": new_id, "backend": self.name}

    def assign_two_servo_ids(self) -> dict[str, Any]:
        hits = self.scan_ids(0, 253)
        if len(hits) < 2:
            return {
                "ok": False,
                "backend": self.name,
                "hits": hits,
                "error": "need two distinct online servo IDs; if both servos share one ID, connect and assign them one at a time",
            }

        assignments = {
            "pan": {"from": hits[0], "to": self.pan_id},
            "tilt": {"from": hits[1], "to": self.tilt_id},
        }
        pending = [
            {"axis": axis, "current": int(item["from"]), "target": int(item["to"])}
            for axis, item in assignments.items()
            if int(item["from"]) != int(item["to"])
        ]
        occupied = set(int(item) for item in hits)
        while pending:
            sources = {int(item["current"]) for item in pending}
            index = next(
                (
                    i
                    for i, item in enumerate(pending)
                    if int(item["target"]) not in sources
                ),
                -1,
            )
            if index < 0:
                temp_id = next(
                    candidate
                    for candidate in range(253, -1, -1)
                    if candidate not in occupied and candidate not in {self.pan_id, self.tilt_id}
                )
                item = pending[0]
                self.set_servo_id(int(item["current"]), temp_id)
                occupied.discard(int(item["current"]))
                occupied.add(temp_id)
                item["current"] = temp_id
                continue

            item = pending.pop(index)
            self.set_servo_id(int(item["current"]), int(item["target"]))
            occupied.discard(int(item["current"]))
            occupied.add(int(item["target"]))

        return {"ok": True, "backend": self.name, "hits": hits, "assignments": assignments}

    @staticmethod
    def _mdeg_to_ddeg(mdeg: int) -> int:
        return int((mdeg + 50) // 100) if mdeg >= 0 else int((mdeg - 50) // 100)

    def _axis_servo_id(self, axis: int) -> int:
        if axis == 0:
            return self.pan_id
        if axis == 1:
            return self.tilt_id
        raise ValueError(f"unsupported gimbal axis: {axis}")

    def move_abs_mdeg(
        self,
        axis: int,
        target_mdeg: int,
        velocity_dps: int = 0,
        power_mw: int = 0,
        timeout_ms: int = 0,
    ) -> dict[str, Any]:
        servo_id = self._axis_servo_id(axis)
        ddeg = self._mdeg_to_ddeg(target_mdeg)
        interval_ms = int(os.environ.get("RTPA_GIMBAL_INTERVAL_MS", "1000"))
        payload = struct.pack("<BhHH", servo_id, ddeg, interval_ms & 0xFFFF, int(power_mw) & 0xFFFF)
        try:
            self.send_no_reply(self.CMD_SET_ANGLE, payload)
            self.last_error = 0
        except OSError as exc:
            self.error_count += 1
            self.last_error = abs(int(getattr(exc, "errno", 0) or errno.EIO))
            raise
        except Exception:
            self.error_count += 1
            self.last_error = errno.EIO
            raise
        return {
            "ok": True,
            "backend": self.name,
            "mode": "single-turn",
            "axis": axis,
            "servo_id": servo_id,
            "target_mdeg": target_mdeg,
            "interval_ms": interval_ms,
            "tty": self._resolve_tty(),
        }


class MockMotionBackend(MotionBackend):
    name = "mock"

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self.targets = MotionTargets()

    def _normalize_targets(self, control: dict[str, Any]) -> MotionTargets:
        current = self.targets
        return MotionTargets(
            turntable_deg=normalize_turntable_angle_deg(control.get("turntable", current.turntable_deg), current.turntable_deg),
            height_mm=clamp_value(control.get("height", current.height_mm), HEIGHT_MIN_MM, HEIGHT_MAX_MM, current.height_mm),
            pan_deg=clamp_value(control.get("pan", current.pan_deg), PAN_MIN_DEG, PAN_MAX_DEG, current.pan_deg),
            tilt_deg=clamp_value(control.get("tilt", current.tilt_deg), TILT_MIN_DEG, TILT_MAX_DEG, current.tilt_deg),
        )

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            targets = self.targets
            return {
                "rtthread": {
                    "amp": "mock-fallback",
                    "shared_memory": "0x07800000 / 4 MiB",
                    "stepper_abi": "mock",
                    "gimbal_abi": "mock",
                },
                "motion": {
                    "turntable": axis_snapshot(targets.turntable_deg, targets.turntable_deg, "deg", True, False, False),
                    "height": axis_snapshot(targets.height_mm, targets.height_mm, "mm", True, False, False),
                    "pan": axis_snapshot(targets.pan_deg, targets.pan_deg, "deg", True, False, False),
                    "tilt": axis_snapshot(targets.tilt_deg, targets.tilt_deg, "deg", True, False, False),
                },
                "linkage": self.linkage_status(),
            }

    def apply_control(self, control: dict[str, Any]) -> dict[str, Any]:
        with self._lock:
            self.targets = self._normalize_targets(control)
            return {
                "ok": True,
                "backend": self.name,
                "control": {
                    "turntable": self.targets.turntable_deg,
                    "height": self.targets.height_mm,
                    "pan": self.targets.pan_deg,
                    "tilt": self.targets.tilt_deg,
                },
            }

    def move_turntable_relative(self, delta_deg: float) -> dict[str, Any]:
        with self._lock:
            self.targets.turntable_deg = normalize_turntable_angle_deg(self.targets.turntable_deg + float(delta_deg), self.targets.turntable_deg)
            return {
                "ok": True,
                "backend": self.name,
                "results": {
                    "turntable": {
                        "ok": True,
                        "delta": float(delta_deg),
                        "target": self.targets.turntable_deg,
                        "mode": "relative",
                    }
                },
                "motion": self.snapshot()["motion"],
            }

    def msh_exec(self, command: str, timeout_ms: int = 5000) -> dict[str, Any]:
        return {
            "ok": False,
            "backend": self.name,
            "command": command,
            "status": "mock",
            "result": -1,
            "output": "MSH ABI unavailable: dashboard is using mock motion backend.\n",
            "truncated": False,
            "duration_ms": 0,
            "timeout_ms": timeout_ms,
        }

    def msh_console_log(self) -> dict[str, Any]:
        return {
            "ok": False,
            "available": False,
            "output": "",
            "write_seq": 0,
            "dropped": 0,
            "error": "MSH console ABI unavailable: dashboard is using mock motion backend.",
        }

    def linkage_status(self) -> dict[str, Any]:
        return {
            "available": True,
            "busy": False,
            "task_type": 0,
            "task_state": 0,
            "capture_index": 0,
            "capture_ready_seq": 0,
            "capture_done_seq": 0,
            "block_reason": 0,
        }


class UnavailableMotionBackend(MotionBackend):
    name = "unavailable"

    def __init__(self, reason: str) -> None:
        self.reason = str(reason or "unknown initialization error")
        self.targets = MotionTargets()

    def _error(self, action: str) -> dict[str, Any]:
        message = f"硬件运动后端不可用，{action}已拒绝：{self.reason}"
        return {
            "ok": False,
            "backend": self.name,
            "state": "unavailable",
            "error": message,
            "errors": [message],
        }

    def linkage_status(self) -> dict[str, Any]:
        return {
            "available": False,
            "busy": False,
            "task_type": 0,
            "task_state": 0,
            "error": self.reason,
        }

    def snapshot(self) -> dict[str, Any]:
        return {
            "rtthread": {
                "amp": "unavailable",
                "shared_memory": "0x07800000 / 4 MiB",
                "stepper_abi": "unavailable",
                "gimbal_abi": "unavailable",
                "error": self.reason,
            },
            "motion": {
                "turntable": axis_snapshot(0.0, 0.0, "deg", False, False, True),
                "height": axis_snapshot(0.0, 0.0, "mm", False, False, True),
                "pan": axis_snapshot(0.0, 0.0, "deg", False, False, True),
                "tilt": axis_snapshot(0.0, 0.0, "deg", False, False, True),
            },
            "linkage": self.linkage_status(),
        }

    def apply_control(self, control: dict[str, Any]) -> dict[str, Any]:
        return self._error("普通运动命令")

    def move_turntable_relative(self, delta_deg: float) -> dict[str, Any]:
        return self._error("转盘运动命令")

    def move_height_relative(self, delta_mm: float) -> dict[str, Any]:
        return self._error("高度运动命令")

    def home_axes(self, axes: tuple[str, ...]) -> dict[str, Any]:
        return self._error("回零命令")

    def msh_exec(self, command: str, timeout_ms: int = 5000) -> dict[str, Any]:
        result = self._error("MSH 命令")
        result.update({"command": command, "timeout_ms": timeout_ms})
        return result

    def msh_console_log(self) -> dict[str, Any]:
        return {
            "ok": False,
            "available": False,
            "output": "",
            "write_seq": 0,
            "dropped": 0,
            "error": self.reason,
        }


class RtpaMotionBackend(MotionBackend):
    name = "rtpa"
    _heartbeat_stale_ms = 2500
    _heartbeat_probe_ms = 500
    _heartbeat_probe_interval_ms = 50

    def __init__(self) -> None:
        if str(RTPA_TOOL_DIR) not in sys.path:
            sys.path.insert(0, str(RTPA_TOOL_DIR))
        import rtpa_motor as rtpa_motor_lib

        self._lib = rtpa_motor_lib
        self._motor = rtpa_motor_lib.RtpaMotor(bitrate=500000)
        self._lock = threading.RLock()
        self._stepper_io_lock = threading.Lock()
        self._capture_pose_lock = threading.Lock()
        self._linkage_start_lock = threading.Lock()
        self._linkage_done_lock = threading.Lock()
        self._axis_inflight: dict[str, dict[str, Any]] = {}
        self._stepper_result_epochs: dict[str, dict[str, Any]] = {}
        self.targets = MotionTargets()
        self._turntable_speed_rpm = int(os.environ.get("RTPA_DASHBOARD_TURNTABLE_RPM", "500"))
        self._linear_speed_rpm = int(os.environ.get("RTPA_DASHBOARD_LINEAR_RPM", "500"))
        self._gimbal_velocity_dps = int(os.environ.get("RTPA_DASHBOARD_GIMBAL_DPS", "90"))
        self._gimbal_power_mw = int(os.environ.get("RTPA_DASHBOARD_GIMBAL_POWER_MW", "1000"))
        self._move_timeout_ms = int(os.environ.get("RTPA_DASHBOARD_MOVE_TIMEOUT_MS", "30000"))
        self._home_current_ma = int(os.environ.get("RTPA_DASHBOARD_HOME_CURRENT_MA", "800"))
        self._home_offset_counts = int(os.environ.get("RTPA_DASHBOARD_HOME_OFFSET_COUNTS", "512"))
        self._last_stepper_heartbeat: int | None = None
        self._last_stepper_heartbeat_ms = monotonic_ms()
        self._stepper_stale = False
        self._last_gimbal_heartbeat: int | None = None
        self._last_gimbal_heartbeat_ms = monotonic_ms()
        self._gimbal_stale = False
        self._stepper_recovery_cooldown_ms = int(os.environ.get("RTPA_DASHBOARD_STEPPER_RECOVERY_COOLDOWN_MS", "3000"))
        self._stepper_recovery_failure_cooldown_ms = int(
            os.environ.get("RTPA_DASHBOARD_STEPPER_RECOVERY_FAILURE_COOLDOWN_MS", "15000")
        )
        self._stepper_recovery_last_ms: dict[int, int] = {}
        self._stepper_recovery_block_until_ms: dict[int, int] = {}
        self._gimbal_available = True
        self._gimbal_serial = LinuxFsusGimbalSerialBackend()
        self._refresh_targets_from_hardware()

    def _update_stepper_heartbeat(self, heartbeat: int) -> bool:
        now = monotonic_ms()
        if self._last_stepper_heartbeat != heartbeat:
            self._last_stepper_heartbeat = heartbeat
            self._last_stepper_heartbeat_ms = now
            self._stepper_stale = False
            return False

        self._stepper_stale = (now - self._last_stepper_heartbeat_ms) >= self._heartbeat_stale_ms
        return self._stepper_stale

    def _probe_stepper_heartbeat_live(self) -> bool:
        first = int(self._motor.status().get("heartbeat", 0))
        if first != 0 and not self._update_stepper_heartbeat(first):
            return True

        deadline = monotonic_ms() + self._heartbeat_probe_ms
        last = first
        while monotonic_ms() < deadline:
            time.sleep(self._heartbeat_probe_interval_ms / 1000.0)
            current = int(self._motor.status().get("heartbeat", 0))
            if current != last:
                self._update_stepper_heartbeat(current)
                return True
            self._update_stepper_heartbeat(current)

        return False

    def _update_gimbal_heartbeat(self, heartbeat: int) -> bool:
        now = monotonic_ms()
        if not hasattr(self, "_last_gimbal_heartbeat"):
            self._last_gimbal_heartbeat = None
            self._last_gimbal_heartbeat_ms = now
            self._gimbal_stale = False
        if self._last_gimbal_heartbeat != heartbeat:
            self._last_gimbal_heartbeat = heartbeat
            self._last_gimbal_heartbeat_ms = now
            self._gimbal_stale = False
            return False

        self._gimbal_stale = (now - self._last_gimbal_heartbeat_ms) >= self._heartbeat_stale_ms
        return self._gimbal_stale

    def _gimbal_heartbeat_live(self, gimbal: dict[str, Any]) -> bool:
        if not bool(gimbal.get("available", True)):
            return False
        heartbeat = int(gimbal.get("heartbeat", 0) or 0)
        return heartbeat != 0 and not self._update_gimbal_heartbeat(heartbeat)

    def _probe_gimbal_heartbeat_live(self) -> bool:
        first_status = self._read_gimbal_status()
        first = int(first_status.get("heartbeat", 0) or 0)
        if self._gimbal_heartbeat_live(first_status):
            return True

        deadline = monotonic_ms() + self._heartbeat_probe_ms
        last = first
        while monotonic_ms() < deadline:
            time.sleep(self._heartbeat_probe_interval_ms / 1000.0)
            status = self._read_gimbal_status()
            current = int(status.get("heartbeat", 0) or 0)
            if current != last and self._gimbal_heartbeat_live(status):
                return True
            self._update_gimbal_heartbeat(current)

        return False

    def _stale_snapshot(self, status: dict[str, Any], gimbal: dict[str, Any]) -> dict[str, Any]:
        motors = status.get("motors", [])
        axes = gimbal.get("axes", [])
        turntable = motors[0] if len(motors) > 0 else {}
        height = motors[1] if len(motors) > 1 else {}
        pan = axes[0] if len(axes) > 0 else {}
        tilt = axes[1] if len(axes) > 1 else {}
        gimbal_live = self._gimbal_heartbeat_live(gimbal)
        if gimbal_live:
            gimbal_abi = "live"
        elif not gimbal.get("available", True):
            gimbal_abi = "unavailable"
        else:
            gimbal_abi = "heartbeat-stopped"
        pan_actual = pan_hardware_to_logical_deg(pan.get("actual_mdeg", 0)) if gimbal_live else None
        tilt_actual = to_deg(tilt.get("actual_mdeg", 0)) if gimbal_live else None
        pan_target = self.targets.pan_deg
        tilt_target = self.targets.tilt_deg
        if gimbal_live and "target_mdeg" in pan:
            pan_target = pan_hardware_to_logical_deg(pan.get("target_mdeg", 0))
        if gimbal_live and "target_mdeg" in tilt:
            tilt_target = to_deg(tilt.get("target_mdeg", 0))
        return {
            "rtthread": {
                "amp": "rtpa-stale",
                "shared_memory": "0x07800000 / 4 MiB",
                "stepper_abi": "heartbeat-stopped",
                "gimbal_abi": gimbal_abi,
            },
            "motion": {
                "turntable": axis_snapshot(
                    normalize_turntable_angle_deg(self.targets.turntable_deg),
                    normalize_turntable_angle_deg(to_deg(turntable.get("actual_mdeg", 0))),
                    "deg",
                    False,
                    False,
                    True,
                ),
                "height": axis_snapshot(self.targets.height_mm, to_mm(height.get("actual_linear_um", 0)), "mm", False, False, True),
                "pan": axis_snapshot(
                    pan_target,
                    pan_actual,
                    "deg",
                    bool(pan.get("enabled", 0)) if gimbal_live else False,
                    bool(pan.get("moving", 0)) if gimbal_live else False,
                    not gimbal_live,
                    backend=gimbal_abi,
                    position_tolerance=GIMBAL_POSITION_WARNING_DEG,
                ),
                "tilt": axis_snapshot(
                    tilt_target,
                    tilt_actual,
                    "deg",
                    bool(tilt.get("enabled", 0)) if gimbal_live else False,
                    bool(tilt.get("moving", 0)) if gimbal_live else False,
                    not gimbal_live,
                    backend=gimbal_abi,
                    position_tolerance=GIMBAL_POSITION_WARNING_DEG,
                ),
            },
            "linkage": {"available": False, "busy": False, "error": "RT-Thread heartbeat stopped"},
        }

    def _refresh_targets_from_hardware(self) -> None:
        snapshot = self._hardware_snapshot()
        motion = snapshot["motion"]

        def actual_or(axis: str, fallback: float) -> float:
            try:
                value = float(motion[axis]["actual"])
            except (KeyError, TypeError, ValueError):
                return float(fallback)
            return value if math.isfinite(value) else float(fallback)

        self.targets = MotionTargets(
            turntable_deg=actual_or("turntable", self.targets.turntable_deg),
            height_mm=actual_or("height", self.targets.height_mm),
            pan_deg=actual_or("pan", self.targets.pan_deg),
            tilt_deg=actual_or("tilt", self.targets.tilt_deg),
        )

    def _inflight_store(self) -> dict[str, dict[str, Any]]:
        store = getattr(self, "_axis_inflight", None)
        if not isinstance(store, dict):
            store = {}
            self._axis_inflight = store
        return store

    def _stepper_command_lock(self) -> threading.Lock:
        lock = getattr(self, "_stepper_io_lock", None)
        if lock is None:
            lock = threading.Lock()
            self._stepper_io_lock = lock
        return lock

    def _capture_pose_command_lock(self) -> threading.Lock:
        with self._lock:
            lock = getattr(self, "_capture_pose_lock", None)
            if lock is None:
                lock = threading.Lock()
                self._capture_pose_lock = lock
            return lock

    def _linkage_start_command_lock(self) -> threading.Lock:
        with self._lock:
            lock = getattr(self, "_linkage_start_lock", None)
            if lock is None:
                lock = threading.Lock()
                self._linkage_start_lock = lock
            return lock

    def _linkage_done_command_lock(self) -> threading.Lock:
        with self._lock:
            lock = getattr(self, "_linkage_done_lock", None)
            if lock is None:
                lock = threading.Lock()
                self._linkage_done_lock = lock
            return lock

    def _home_command_lock(self) -> Any:
        return self._lock

    @staticmethod
    def _axis_inflight_tolerance(axis: str) -> float:
        if axis == "height":
            return HEIGHT_POSITION_WARNING_MM
        if axis == "turntable":
            return STEPPER_POSITION_WARNING_DEG
        return GIMBAL_POSITION_WARNING_DEG

    def _confirmed_axis_target(self, axis: str) -> float:
        if axis == "height":
            return float(self.targets.height_mm)
        if axis == "turntable":
            return float(self.targets.turntable_deg)
        if axis == "pan":
            return float(self.targets.pan_deg)
        if axis == "tilt":
            return float(self.targets.tilt_deg)
        return 0.0

    def _set_confirmed_axis_target(self, axis: str, value: float) -> None:
        if axis == "height":
            self.targets.height_mm = clamp_value(value, HEIGHT_MIN_MM, HEIGHT_MAX_MM, self.targets.height_mm)
        elif axis == "turntable":
            self.targets.turntable_deg = normalize_turntable_angle_deg(value, self.targets.turntable_deg)
        elif axis == "pan":
            self.targets.pan_deg = clamp_value(value, PAN_MIN_DEG, PAN_MAX_DEG, self.targets.pan_deg)
        elif axis == "tilt":
            self.targets.tilt_deg = clamp_value(value, TILT_MIN_DEG, TILT_MAX_DEG, self.targets.tilt_deg)

    def _merge_inflight_snapshot(self, snapshot: dict[str, Any]) -> dict[str, Any]:
        motion = snapshot.get("motion")
        if not isinstance(motion, dict):
            return snapshot
        for axis, inflight in self._inflight_store().items():
            axis_state = motion.get(axis)
            if not isinstance(axis_state, dict):
                continue
            try:
                target = float(inflight.get("target", self._confirmed_axis_target(axis)))
                actual = float(axis_state.get("actual", self._confirmed_axis_target(axis)))
            except (TypeError, ValueError):
                continue
            tolerance = self._axis_inflight_tolerance(axis)
            axis_state["confirmed_target"] = round(self._confirmed_axis_target(axis), 3)
            axis_state["target"] = round(target, 3)
            axis_state["target_requested"] = round(target, 3)
            axis_state["error"] = round(actual - target, 4)
            axis_state["target_confirm_pending"] = True
            axis_state["target_confirm_reason"] = str(inflight.get("phase") or "feedback-pending")
            axis_state["target_confirm_started_ms"] = int(inflight.get("started_ms", 0) or 0)
            axis_state["position_tolerance"] = round(tolerance, 4)
            axis_state["position_warning"] = False
            if bool(axis_state.get("fault", False)):
                axis_state["fault_latched"] = True
        return snapshot

    def _reconcile_inflight_snapshot(self, snapshot: dict[str, Any]) -> dict[str, Any]:
        motion = snapshot.get("motion")
        if not isinstance(motion, dict):
            return snapshot
        store = self._inflight_store()
        for axis, inflight in list(store.items()):
            axis_state = motion.get(axis)
            if not isinstance(axis_state, dict):
                continue
            try:
                target = float(inflight.get("target"))
                actual = float(axis_state.get("actual"))
            except (TypeError, ValueError):
                continue
            hardware_busy = bool(
                axis_state.get("is_moving", False)
                or axis_state.get("moving", False)
                or axis_state.get("homing", False)
                or axis_state.get("home_confirm_pending", False)
            )
            try:
                last_result = int(axis_state.get("last_result", 0) or 0)
                last_error = int(axis_state.get("last_error", 0) or 0)
                mks_status = int(axis_state.get("mks_status", 0) or 0)
            except (TypeError, ValueError):
                last_result = last_error = mks_status = 0
            zero_invalid = axis == "height" and axis_state.get("zero_valid") is False
            hardware_fault = bool(axis_state.get("fault", False)) or self._mks_status_is_fault(mks_status)
            result_failure = (
                not bool(axis_state.get("result_historical", False))
                and (self._rt_result_is_error(last_result) or self._rt_result_is_error(last_error))
            )
            now_ms = monotonic_ms()
            started_ms = int(inflight.get("started_ms", 0) or 0)
            last_progress_ms = int(inflight.get("last_progress_ms", started_ms) or started_ms)
            try:
                last_actual = float(inflight.get("last_actual", actual))
            except (TypeError, ValueError):
                last_actual = actual
            progress_epsilon = max(0.001, self._axis_inflight_tolerance(axis) * 0.25)
            if "last_actual" not in inflight:
                inflight["last_actual"] = actual
                inflight["last_progress_ms"] = now_ms
                last_progress_ms = now_ms
            elif abs(actual - last_actual) >= progress_epsilon:
                inflight["last_actual"] = actual
                inflight["last_progress_ms"] = now_ms
                last_progress_ms = now_ms
            stale_hardware_busy = bool(
                hardware_busy
                and started_ms > 0
                and now_ms - started_ms >= MOTION_INFLIGHT_MAX_AGE_MS
                and now_ms - last_progress_ms >= MOTION_INFLIGHT_STALL_MS
            )
            phase = str(inflight.get("phase") or "")
            stop_requested_ms = int(inflight.get("stop_requested_ms", 0) or 0)
            if (
                hardware_busy
                and phase in {"motion-timeout-stop-requested", "motion-timeout-stop-failed"}
                and stop_requested_ms > 0
                and now_ms - stop_requested_ms >= MOTION_STOPPED_CONFIRM_MS
            ):
                self._set_confirmed_axis_target(axis, actual)
                store.pop(axis, None)
                axis_state["target"] = round(actual, 3)
                axis_state["target_requested"] = round(target, 3)
                axis_state["error"] = round(actual - target, 4)
                axis_state["target_confirm_pending"] = False
                axis_state["target_confirm_reason"] = "motion-timeout-stop-timeout"
                axis_state["position_warning"] = False
                axis_state["fault"] = True
                axis_state["fault_latched"] = True
                push_event(
                    f"{axis} remained busy after motion timeout stop request; releasing inflight as fault",
                    level="error",
                )
                continue
            if stale_hardware_busy:
                if axis in {"turntable", "height"}:
                    if phase not in {"motion-timeout-stop-requested", "motion-timeout-stop-failed"}:
                        command_lock = self._stepper_command_lock()
                        if command_lock.acquire(blocking=False):
                            try:
                                self._motor.stop(0 if axis == "turntable" else 1)
                                inflight["phase"] = "motion-timeout-stop-requested"
                                inflight["stop_requested_ms"] = now_ms
                                push_event(
                                    f"{axis} motion timeout; RT stop requested before releasing busy state",
                                    level="error",
                                )
                            except Exception as exc:
                                inflight["phase"] = "motion-timeout-stop-failed"
                                inflight["stop_error"] = self._motion_error_text(exc)
                                inflight["stop_requested_ms"] = now_ms
                            finally:
                                command_lock.release()
                    axis_state["target_confirm_pending"] = True
                    axis_state["target_confirm_reason"] = str(inflight.get("phase"))
                continue
            if (
                not hardware_busy
                and str(inflight.get("phase") or "") == "motion-timeout-stop-requested"
            ):
                self._set_confirmed_axis_target(axis, actual)
                store.pop(axis, None)
                axis_state["target"] = round(actual, 3)
                axis_state["target_requested"] = round(target, 3)
                axis_state["error"] = round(actual - target, 4)
                axis_state["target_confirm_pending"] = False
                axis_state["target_confirm_reason"] = "motion-timeout"
                axis_state["fault"] = True
                axis_state["fault_latched"] = True
                continue
            failed_after_dispatch = (
                not hardware_busy
                and (hardware_fault or zero_invalid or result_failure)
            )
            if failed_after_dispatch:
                self._set_confirmed_axis_target(axis, actual)
                store.pop(axis, None)
                axis_state["target"] = round(actual, 3)
                axis_state["target_requested"] = round(target, 3)
                axis_state["target_confirm_pending"] = False
                if zero_invalid:
                    axis_state["target_confirm_reason"] = "zero-invalid"
                elif hardware_fault:
                    axis_state["target_confirm_reason"] = "hardware-fault"
                else:
                    axis_state["target_confirm_reason"] = "dispatch-failed"
                axis_state["position_warning"] = False
                continue
            if not hardware_busy and abs(actual - target) <= self._axis_inflight_tolerance(axis):
                confirmed_target = target if axis == "turntable" else actual
                self._set_confirmed_axis_target(axis, confirmed_target)
                store.pop(axis, None)
                axis_state["target"] = round(confirmed_target, 3)
                axis_state["target_requested"] = round(target, 3)
                axis_state["error"] = round(actual - target, 4)
                axis_state["target_confirm_pending"] = False
                axis_state["target_confirm_reason"] = "reached"
                continue
            inflight_phase = (
                str(inflight.get("phase") or "")
                .strip()
                .lower()
                .replace("_", "-")
                .replace(" ", "-")
            )
            cleared_after_stop_or_zero = (
                not hardware_busy
                and last_result == 0
                and last_error == 0
                and mks_status == 0
                and inflight_phase == "target-confirm-timeout"
            )
            if cleared_after_stop_or_zero:
                self._set_confirmed_axis_target(axis, actual)
                store.pop(axis, None)
                continue
            if (
                not hardware_busy
                and started_ms > 0
                and now_ms - started_ms >= MOTION_INFLIGHT_MAX_AGE_MS
            ):
                self._set_confirmed_axis_target(axis, actual)
                store.pop(axis, None)
                axis_state["target"] = round(actual, 3)
                axis_state["target_requested"] = round(target, 3)
                axis_state["target_confirm_pending"] = False
                axis_state["target_confirm_reason"] = "confirmation-timeout"
        return self._merge_inflight_snapshot(snapshot)

    @staticmethod
    def _dispatch_result_is_ambiguous(exc: Exception) -> bool:
        code = getattr(exc, "code", None)
        try:
            numeric_code = int(code)
        except (TypeError, ValueError):
            numeric_code = 0
        message = str(exc).lower()
        return (
            numeric_code in {5, -5, errno.ETIMEDOUT, -errno.ETIMEDOUT}
            or "failed: 5" in message
            or "failed: -110" in message
            or "timeout" in message
            or "timed out" in message
        )

    def _read_gimbal_status(self) -> dict[str, Any]:
        try:
            gimbal = self._motor.gimbal_status()
            self._gimbal_available = True
            return gimbal
        except Exception as exc:
            code = getattr(exc, "code", None)
            if code not in {-errno.ENODEV, -errno.EPROTONOSUPPORT}:
                raise
            if self._gimbal_available:
                push_event(f"gimbal ABI unavailable; stepper backend remains live: {exc}", level="warn")
            self._gimbal_available = False
            return {
                "available": False,
                "heartbeat": 0,
                "last_seq": 0,
                "last_ack": 0,
                "last_result": 0,
                "last_error": abs(int(code or 0)),
                "axes": [],
                "error": str(exc),
            }

    def _read_linkage_status(self) -> dict[str, Any]:
        linkage_status = getattr(self._motor, "linkage_status", None)
        if not callable(linkage_status):
            return {"available": False, "busy": False, "error": "RT linkage ABI unavailable"}
        try:
            status = linkage_status()
            if isinstance(status, dict):
                return status
        except Exception as exc:
            code = getattr(exc, "code", None)
            if code in {-errno.ENODEV, -errno.EPROTONOSUPPORT}:
                return {"available": False, "busy": False, "error": str(exc)}
            raise
        return {"available": False, "busy": False}

    def _hardware_snapshot(self) -> dict[str, Any]:
        status = self._motor.status()
        gimbal = self._read_gimbal_status()
        linkage = self._read_linkage_status()
        if self._update_stepper_heartbeat(int(status.get("heartbeat", 0))):
            return self._stale_snapshot(status, gimbal)

        motors = status.get("motors", [])
        axes = gimbal.get("axes", [])
        turntable = motors[0] if len(motors) > 0 else {}
        height = motors[1] if len(motors) > 1 else {}
        pan = axes[0] if len(axes) > 0 else {}
        tilt = axes[1] if len(axes) > 1 else {}

        turntable_actual = normalize_turntable_angle_deg(to_deg(turntable.get("actual_mdeg", 0)))
        completed_scan = (
            bool(linkage.get("available"))
            and not bool(linkage.get("busy"))
            and int(linkage.get("task_state", 0) or 0) == RTPA_LINKAGE_STATE_DONE
            and int(linkage.get("capture_index", 0) or 0) == 4
            and int(linkage.get("capture_ready_seq", 0) or 0) == 4
            and int(linkage.get("capture_done_seq", 0) or 0) == 4
            and int(linkage.get("fault_flags", 0) or 0) == 0
        )
        if completed_scan and "turntable" not in self._inflight_store():
            self.targets.turntable_deg = turntable_actual
        turntable_target = normalize_turntable_angle_deg(self.targets.turntable_deg)
        linkage_turntable_target = bool(linkage.get("available")) and bool(linkage.get("busy"))
        if linkage_turntable_target and linkage.get("target_turntable_mdeg") is not None:
            try:
                turntable_target = normalize_turntable_angle_deg(to_deg(linkage.get("target_turntable_mdeg", 0)))
            except (TypeError, ValueError):
                linkage_turntable_target = False
        else:
            linkage_turntable_target = False
        height_actual = to_mm(height.get("actual_linear_um", 0))
        gimbal_live = self._gimbal_heartbeat_live(gimbal)
        linux_gimbal_live = self._linux_gimbal_enabled()
        serial_gimbal = getattr(self, "_gimbal_serial", None) if linux_gimbal_live else None
        serial_error_count = int(getattr(serial_gimbal, "error_count", 0) or 0) if serial_gimbal is not None else 0
        serial_last_error = int(getattr(serial_gimbal, "last_error", 0) or 0) if serial_gimbal is not None else 0
        pan_servo_id = int(getattr(serial_gimbal, "pan_id", pan.get("servo_id", 0)) or 0) if serial_gimbal is not None else int(pan.get("servo_id", 0) or 0)
        tilt_servo_id = int(getattr(serial_gimbal, "tilt_id", tilt.get("servo_id", 0)) or 0) if serial_gimbal is not None else int(tilt.get("servo_id", 0) or 0)
        pan_serial_errors = serial_error_count if serial_gimbal is not None else int(pan.get("error_count", 0) or 0)
        tilt_serial_errors = serial_error_count if serial_gimbal is not None else int(tilt.get("error_count", 0) or 0)
        pan_serial_last_error = serial_last_error if serial_gimbal is not None else int(pan.get("last_error", 0) or 0)
        tilt_serial_last_error = serial_last_error if serial_gimbal is not None else int(tilt.get("last_error", 0) or 0)
        pan_flags = int(pan.get("flags", 0) or 0) if gimbal_live else 0
        tilt_flags = int(tilt.get("flags", 0) or 0) if gimbal_live else 0
        pan_estop = bool(pan_flags & RTPA_GIMBAL_AXIS_FLAG_ESTOP)
        tilt_estop = bool(tilt_flags & RTPA_GIMBAL_AXIS_FLAG_ESTOP)
        serial_tty = str(getattr(serial_gimbal, "tty", "") or "") if serial_gimbal is not None else ""
        if gimbal_live:
            gimbal_abi = "live"
        elif not gimbal.get("available", True):
            gimbal_abi = "unavailable"
        else:
            gimbal_abi = "heartbeat-stopped"
        pan_actual = pan_hardware_to_logical_deg(pan.get("actual_mdeg", 0)) if gimbal_live else None
        tilt_actual = to_deg(tilt.get("actual_mdeg", 0)) if gimbal_live else None
        pan_fault = (
            bool(pan_serial_last_error)
            or bool(pan_flags & RTPA_GIMBAL_AXIS_FLAG_FAULT)
            or pan_estop
        ) if gimbal_live else True
        tilt_fault = (
            bool(tilt_serial_last_error)
            or bool(tilt_flags & RTPA_GIMBAL_AXIS_FLAG_FAULT)
            or tilt_estop
        ) if gimbal_live else True
        pan_enabled = bool(pan.get("enabled", 0)) if gimbal_live else False
        tilt_enabled = bool(tilt.get("enabled", 0)) if gimbal_live else False
        pan_moving = bool(pan.get("moving", 0)) if gimbal_live else False
        tilt_moving = bool(tilt.get("moving", 0)) if gimbal_live else False
        pan_target = self.targets.pan_deg
        tilt_target = self.targets.tilt_deg
        if gimbal_live and "target_mdeg" in pan:
            pan_target = pan_hardware_to_logical_deg(pan.get("target_mdeg", 0))
        if gimbal_live and "target_mdeg" in tilt:
            tilt_target = to_deg(tilt.get("target_mdeg", 0))
        stepper_command_seq = int(status.get("last_seq", 0) or 0)
        stepper_command_ack = int(status.get("last_ack", 0) or 0)
        turntable_last_result = int(turntable.get("last_result", 0) or 0)
        turntable_last_error = int(turntable.get("last_error", 0) or 0)
        turntable_mks_status = int(turntable.get("mks_status", 0) or 0)
        turntable_can_errors = int(turntable.get("can_error_count", 0) or 0)
        turntable_result_historical = self._stepper_result_is_historical(
            "turntable",
            status,
            turntable_last_result,
            turntable_last_error,
        )
        turntable_fault = (
            (
                not turntable_result_historical
                and (
                    self._rt_result_is_error(turntable_last_result)
                    or self._rt_result_is_error(turntable_last_error)
                )
            )
            or self._mks_status_is_fault(turntable_mks_status)
        )
        height_last_result = int(height.get("last_result", 0) or 0)
        height_last_error = int(height.get("last_error", 0) or 0)
        height_mks_status = int(height.get("mks_status", 0) or 0)
        height_can_errors = int(height.get("can_error_count", 0) or 0)
        height_result_historical = self._stepper_result_is_historical(
            "height",
            status,
            height_last_result,
            height_last_error,
        )
        height_fault = (
            (
                not height_result_historical
                and (
                    self._rt_result_is_error(height_last_result)
                    or self._rt_result_is_error(height_last_error)
                )
            )
            or self._mks_status_is_fault(height_mks_status)
        )
        height_moving = bool(height.get("is_moving", 0))
        height_homing = bool(height.get("homing", 0))
        height_zero_valid = bool(height.get("zero_valid", 0))
        if (
            "height" not in self._inflight_store()
            and not getattr(self, "_height_home_pending", None)
            and height_zero_valid
            and not height_moving
            and not height_homing
            and not height_fault
        ):
            self.targets.height_mm = height_actual

        return {
            "rtthread": {
                "amp": "rtpa-live",
                "shared_memory": "0x07800000 / 4 MiB",
                "stepper_abi": "live",
                "gimbal_abi": gimbal_abi,
            },
            "motion": {
                "turntable": axis_snapshot(
                    turntable_target,
                    turntable_actual,
                    "deg",
                    bool(turntable.get("enabled", 0)),
                    bool(turntable.get("is_moving", 0)),
                    turntable_fault,
                    circular_error=linkage_turntable_target,
                    homing=bool(turntable.get("homing", 0)),
                    last_result=turntable_last_result,
                    last_error=turntable_last_error,
                    result_historical=turntable_result_historical,
                    mks_status=turntable_mks_status,
                    can_error_count=turntable_can_errors,
                    zero_valid=bool(turntable.get("zero_valid", 0)),
                    node_id=int(turntable.get("node_id", 0) or 0),
                    command_seq=stepper_command_seq,
                    command_ack=stepper_command_ack,
                    position_tolerance=STEPPER_POSITION_WARNING_DEG,
                ),
                "height": axis_snapshot(
                    self.targets.height_mm,
                    height_actual,
                    "mm",
                    bool(height.get("enabled", 0)),
                    height_moving,
                    height_fault,
                    homing=height_homing,
                    last_result=height_last_result,
                    last_error=height_last_error,
                    result_historical=height_result_historical,
                    mks_status=height_mks_status,
                    can_error_count=height_can_errors,
                    zero_valid=height_zero_valid,
                    node_id=int(height.get("node_id", 0) or 0),
                    command_seq=stepper_command_seq,
                    command_ack=stepper_command_ack,
                    position_tolerance=HEIGHT_POSITION_WARNING_MM,
                ),
                "pan": axis_snapshot(
                    pan_target,
                    pan_actual,
                    "deg",
                    pan_enabled,
                    pan_moving,
                    pan_fault,
                    backend=gimbal_abi,
                    servo_id=pan_servo_id,
                    serial_error_count=pan_serial_errors,
                    serial_last_error=pan_serial_last_error,
                    serial_tty=serial_tty,
                    flags=pan_flags,
                    estop=pan_estop,
                    position_tolerance=GIMBAL_POSITION_WARNING_DEG,
                ),
                "tilt": axis_snapshot(
                    tilt_target,
                    tilt_actual,
                    "deg",
                    tilt_enabled,
                    tilt_moving,
                    tilt_fault,
                    backend=gimbal_abi,
                    servo_id=tilt_servo_id,
                    serial_error_count=tilt_serial_errors,
                    serial_last_error=tilt_serial_last_error,
                    serial_tty=serial_tty,
                    flags=tilt_flags,
                    estop=tilt_estop,
                    position_tolerance=GIMBAL_POSITION_WARNING_DEG,
                ),
            },
            "safety": {
                "emergency_stop": bool(pan_estop or tilt_estop),
                "available": bool(gimbal_live),
                "source": "rtpa-gimbal-axis-flags" if gimbal_live else "unavailable",
            },
            "linkage": linkage,
        }

    def _snapshot_failure(self, exc: Exception) -> dict[str, Any]:
        push_event(f"motion backend snapshot failed: {exc}", level="error")
        snapshot = {
            "rtthread": {
                "amp": "rtpa-error",
                "shared_memory": "0x07800000 / 4 MiB",
                "stepper_abi": "unavailable",
                "gimbal_abi": "unavailable",
            },
            "motion": {
                "turntable": axis_snapshot(self.targets.turntable_deg, self.targets.turntable_deg, "deg", False, False, True),
                "height": axis_snapshot(self.targets.height_mm, self.targets.height_mm, "mm", False, False, True),
                "pan": axis_snapshot(self.targets.pan_deg, self.targets.pan_deg, "deg", False, False, True),
                "tilt": axis_snapshot(self.targets.tilt_deg, self.targets.tilt_deg, "deg", False, False, True),
            },
            "linkage": {"available": False, "busy": False, "error": str(exc)},
        }
        return self._merge_inflight_snapshot(snapshot)

    def snapshot(self) -> dict[str, Any]:
        if not self._lock.acquire(blocking=False):
            try:
                return self._hardware_snapshot()
            except Exception as exc:
                return self._snapshot_failure(exc)
        try:
            try:
                snapshot = self._hardware_snapshot()
                return self._reconcile_inflight_snapshot(snapshot)
            except Exception as exc:
                return self._snapshot_failure(exc)
        finally:
            self._lock.release()

    def linkage_status(self) -> dict[str, Any]:
        with self._lock:
            try:
                return self._read_linkage_status()
            except Exception as exc:
                return {"available": False, "busy": False, "error": str(exc)}

    def start_linkage_scan4(self) -> dict[str, Any]:
        try:
            with self._linkage_start_command_lock():
                self._motor.linkage_start_scan4(timeout_ms=LINKAGE_SCAN_START_TIMEOUT_MS)
            return {"ok": True, "backend": self.name, "linkage": self.linkage_status()}
        except Exception as exc:
            return {"ok": False, "backend": self.name, "error": self._motion_error_text(exc)}

    def prepare_capture_pose(
        self,
        *,
        height_mm: float,
        pan_deg: float,
        tilt_deg: float,
        height_tolerance_mm: float = 0.5,
        pan_tolerance_deg: float = 0.5,
        tilt_tolerance_deg: float = 0.5,
    ) -> dict[str, Any]:
        targets = {
            "height": clamp_value(height_mm, HEIGHT_MIN_MM, HEIGHT_MAX_MM, height_mm),
            "pan": clamp_value(pan_deg, PAN_MIN_DEG, PAN_MAX_DEG, pan_deg),
            "tilt": clamp_value(tilt_deg, TILT_MIN_DEG, TILT_MAX_DEG, tilt_deg),
        }
        tolerances = {
            "height": max(0.001, float(height_tolerance_mm)),
            "pan": max(0.001, float(pan_tolerance_deg)),
            "tilt": max(0.001, float(tilt_tolerance_deg)),
        }
        sequence: list[dict[str, Any]] = []

        def axis_state(axis: str) -> dict[str, Any]:
            snapshot = self.snapshot()
            motion = snapshot.get("motion", {}) if isinstance(snapshot, dict) else {}
            state = motion.get(axis, {}) if isinstance(motion, dict) else {}
            if not isinstance(state, dict) or "actual" not in state:
                raise RuntimeError(f"scan capture pose {axis} feedback unavailable")
            if axis != "height" and state.get("enabled") is not True:
                raise RuntimeError(f"scan capture pose {axis} enabled is not true")
            if axis == "height" and state.get("zero_valid") is not True:
                raise RuntimeError("scan capture pose height zero_valid is false")
            return state

        def move_and_wait(axis: str, target: float, tolerance: float) -> None:
            initial = axis_state(axis)
            initial_actual = float(initial.get("actual", 0.0) or 0.0)
            initial_busy = bool(initial.get("moving", False) or initial.get("homing", False))
            if not initial_busy and not bool(initial.get("fault", False)) and abs(initial_actual - target) <= tolerance:
                return

            response = self.apply_control({axis: target})
            result = response.get("results", {}).get(axis, {}) if isinstance(response, dict) else {}
            if not isinstance(response, dict) or response.get("ok") is False or (
                isinstance(result, dict) and result.get("ok") is False
            ):
                detail = response.get("error") if isinstance(response, dict) else None
                if not detail and isinstance(result, dict):
                    detail = result.get("error") or result.get("skipped") or result.get("note")
                raise RuntimeError(f"scan capture pose {axis} dispatch failed: {detail or response}")

            deadline = monotonic_ms() + SCAN_CAPTURE_POSE_TIMEOUT_MS
            last = initial
            while monotonic_ms() <= deadline:
                last = axis_state(axis)
                actual = float(last.get("actual", 0.0) or 0.0)
                moving = bool(last.get("moving", False) or last.get("homing", False))
                fault = bool(last.get("fault", False))
                if fault:
                    raise RuntimeError(
                        f"scan capture pose {axis} fault: target={target:.3f} actual={actual:.3f}"
                    )
                if not moving and abs(actual - target) <= tolerance:
                    sequence.append({"axis": axis, "target": target, "actual": actual})
                    return
                time.sleep(MOTION_DISPATCH_POLL_MS / 1000.0)

            actual = float(last.get("actual", 0.0) or 0.0)
            raise RuntimeError(
                f"scan capture pose {axis} timeout: target={target:.3f} actual={actual:.3f} "
                f"tolerance={tolerance:.3f} moving={int(bool(last.get('moving', False)))}"
            )

        with self._capture_pose_command_lock():
            current_pan = float(axis_state("pan").get("actual", 0.0) or 0.0)
            current_tilt = float(axis_state("tilt").get("actual", 0.0) or 0.0)
            pan_needs_motion = abs(current_pan - targets["pan"]) > tolerances["pan"]
            if pan_needs_motion and current_tilt > SCAN_CAPTURE_SAFE_PAN_TILT_DEG:
                move_and_wait("tilt", SCAN_CAPTURE_SAFE_PAN_TILT_DEG, tolerances["tilt"])
            elif current_tilt < GIMBAL_SAFE_TILT_MIN_DEG:
                move_and_wait("tilt", GIMBAL_SAFE_TILT_MIN_DEG, tolerances["tilt"])

            move_and_wait("pan", targets["pan"], tolerances["pan"])
            move_and_wait("height", targets["height"], tolerances["height"])
            move_and_wait("tilt", targets["tilt"], tolerances["tilt"])

            final = {axis: axis_state(axis) for axis in ("height", "pan", "tilt")}
            for axis, target in targets.items():
                actual = float(final[axis].get("actual", 0.0) or 0.0)
                if bool(final[axis].get("fault", False)) or abs(actual - target) > tolerances[axis]:
                    raise RuntimeError(
                        f"scan capture pose verification failed for {axis}: "
                        f"target={target:.3f} actual={actual:.3f} tolerance={tolerances[axis]:.3f}"
                    )

        push_event(
            f"scan capture pose ready: height={targets['height']:.3f}mm "
            f"pan={targets['pan']:.3f}deg tilt={targets['tilt']:.3f}deg"
        )
        return {"ok": True, "backend": self.name, "targets": targets, "sequence": sequence}

    def abort_linkage(self) -> dict[str, Any]:
        with self._lock:
            try:
                self._motor.linkage_abort()
                return {"ok": True, "backend": self.name, "linkage": self._read_linkage_status()}
            except Exception as exc:
                return {"ok": False, "backend": self.name, "error": self._motion_error_text(exc)}

    def wait_linkage_capture_ready(self, last_seq: int, timeout_s: float = 45.0) -> dict[str, Any]:
        deadline = time.monotonic() + float(timeout_s)
        last_status: dict[str, Any] | None = None
        while time.monotonic() < deadline:
            status = self.linkage_status()
            if status.get("available") is False:
                error = str(status.get("error", "RT linkage unavailable"))
                if "rtpa_linkage_get_status" in error and "-11" in error:
                    time.sleep(0.05)
                    continue
                return {"ok": False, "error": status.get("error", "RT linkage unavailable"), "linkage": status}
            last_status = status if isinstance(status, dict) else None
            state = int(status.get("task_state", 0) or 0)
            ready_seq = int(status.get("capture_ready_seq", 0) or 0)
            done_seq = int(status.get("capture_done_seq", 0) or 0)
            task_type = int(status.get("task_type", 0) or 0)
            if (
                task_type == RTPA_LINKAGE_TASK_SCAN4
                and state in {RTPA_LINKAGE_STATE_FAULT, RTPA_LINKAGE_STATE_ABORTED}
            ):
                return {"ok": False, "error": f"RT linkage stopped in state {state}: {_format_linkage_context(status)}", "linkage": status}
            ready_valid = (
                task_type == RTPA_LINKAGE_TASK_SCAN4
                and state == RTPA_LINKAGE_STATE_WAIT_CAPTURE_DONE
                and bool(status.get("capture_ready", False))
                and int(status.get("stable_flags", 0) or 0) != 0
                and int(status.get("moving_flags", 0) or 0) == 0
                and int(status.get("fault_flags", 0) or 0) == 0
                and int(status.get("block_reason", 0) or 0) == 0
            )
            if ready_valid and ready_seq > int(last_seq) and ready_seq > done_seq:
                return {
                    "ok": True,
                    "capture_ready_seq": ready_seq,
                    "capture_index": int(status.get("capture_index", 0) or 0),
                    "angle_deg": to_deg(status.get("target_turntable_mdeg", 0)),
                    "pose": {
                        "turntable_deg": to_deg(status.get("actual_turntable_mdeg", 0)),
                        "height_mm": to_mm(status.get("actual_height_um", 0)),
                        "pan_deg": pan_hardware_to_logical_deg(status.get("actual_pan_mdeg", 0)),
                        "tilt_deg": to_deg(status.get("actual_tilt_mdeg", 0)),
                    },
                    "linkage": status,
                }
            time.sleep(0.05)
        if last_status is None:
            return {"ok": False, "error": "RT linkage capture_ready timeout", "last_seq": int(last_seq)}
        ready_seq = int(last_status.get("capture_ready_seq", 0) or 0)
        done_seq = int(last_status.get("capture_done_seq", 0) or 0)
        state = int(last_status.get("task_state", 0) or 0)
        capture_index = int(last_status.get("capture_index", 0) or 0)
        angle_deg = to_deg(last_status.get("target_turntable_mdeg", 0))
        error = (
            "RT linkage capture_ready timeout"
            f": last_seq={int(last_seq)} ready_seq={ready_seq} done_seq={done_seq}"
            f" task_state={state} capture_index={capture_index} angle_deg={angle_deg} "
            f"{_format_linkage_context(last_status)}"
        )
        return {
            "ok": False,
            "error": error,
            "last_seq": int(last_seq),
            "capture_ready_seq": ready_seq,
            "capture_done_seq": done_seq,
            "task_state": state,
            "capture_index": capture_index,
            "angle_deg": angle_deg,
            "linkage": last_status,
        }

    def mark_linkage_capture_done(self, capture_ready_seq: int) -> dict[str, Any]:
        requested_seq = int(capture_ready_seq)
        attempts = 0
        last_status: dict[str, Any] = {}
        with self._linkage_done_command_lock():
            for attempt in range(max(0, LINKAGE_CAPTURE_DONE_RETRY_LIMIT) + 1):
                attempts = attempt + 1
                try:
                    self._motor.linkage_mark_capture_done(requested_seq)
                except Exception as exc:
                    return {
                        "ok": False,
                        "backend": self.name,
                        "acknowledged": False,
                        "attempts": attempts,
                        "capture_ready_seq": requested_seq,
                        "error": self._motion_error_text(exc),
                    }

                deadline = monotonic_ms() + max(1, LINKAGE_CAPTURE_DONE_ACK_TIMEOUT_MS)
                while True:
                    status = self.linkage_status()
                    last_status = status if isinstance(status, dict) else {}
                    try:
                        done_seq = int(last_status.get("capture_done_seq", 0) or 0)
                    except (TypeError, ValueError):
                        done_seq = 0
                    if done_seq >= requested_seq:
                        return {
                            "ok": True,
                            "backend": self.name,
                            "acknowledged": True,
                            "attempts": attempts,
                            "capture_ready_seq": requested_seq,
                            "capture_done_seq": done_seq,
                            "linkage": last_status,
                        }
                    try:
                        state = int(last_status.get("task_state", 0) or 0)
                    except (TypeError, ValueError):
                        state = 0
                    if state in {RTPA_LINKAGE_STATE_FAULT, RTPA_LINKAGE_STATE_ABORTED}:
                        break
                    remaining_ms = deadline - monotonic_ms()
                    if remaining_ms <= 0:
                        break
                    time.sleep(min(max(1, LINKAGE_CAPTURE_DONE_POLL_MS), remaining_ms) / 1000.0)

        try:
            ready_seq = int(last_status.get("capture_ready_seq", 0) or 0)
            done_seq = int(last_status.get("capture_done_seq", 0) or 0)
        except (TypeError, ValueError):
            ready_seq = done_seq = 0
        error = (
            "RT linkage capture_done ACK timeout"
            f": requested_seq={requested_seq} ready_seq={ready_seq} done_seq={done_seq} "
            f"attempts={attempts} {_format_linkage_context(last_status)}"
        )
        return {
            "ok": False,
            "backend": self.name,
            "acknowledged": False,
            "attempts": attempts,
            "capture_ready_seq": requested_seq,
            "capture_done_seq": done_seq,
            "error": error,
            "linkage": last_status,
        }

    def _apply_targets(self, control: dict[str, Any]) -> MotionTargets:
        current = self.targets
        return MotionTargets(
            turntable_deg=normalize_turntable_angle_deg(control.get("turntable", current.turntable_deg), current.turntable_deg),
            height_mm=clamp_value(control.get("height", current.height_mm), HEIGHT_MIN_MM, HEIGHT_MAX_MM, current.height_mm),
            pan_deg=clamp_value(control.get("pan", current.pan_deg), PAN_MIN_DEG, PAN_MAX_DEG, current.pan_deg),
            tilt_deg=clamp_value(control.get("tilt", current.tilt_deg), TILT_MIN_DEG, TILT_MAX_DEG, current.tilt_deg),
        )

    def _dispatch_stepper(self, motor: int, target: float, units: str) -> dict[str, Any]:
        if units == "deg":
            self._motor.move_abs_turntable_mdeg(int(round(target * 1000.0)), rpm=self._turntable_speed_rpm, timeout_ms=self._move_timeout_ms)
            return {"ok": True, "target": target, "unit": units}
        if units == "mm":
            self._motor.move_abs_linear_um(int(round(target * 1000.0)), rpm=self._linear_speed_rpm, timeout_ms=self._move_timeout_ms)
            return {"ok": True, "target": target, "unit": units}
        raise ValueError(f"unsupported stepper unit: {units}")

    def _linux_gimbal_enabled(self) -> bool:
        serial = getattr(self, "_gimbal_serial", None)
        return bool(serial is not None and getattr(serial, "enabled", False))

    def _dispatch_gimbal_axis(
        self,
        axis: int,
        target_deg: float,
        current_rtthread: dict[str, Any],
        axis_faulted: bool = False,
    ) -> dict[str, Any]:
        hardware_target_deg = -float(target_deg) if int(axis) == 0 else float(target_deg)
        target_mdeg = int(round(hardware_target_deg * 1000.0))
        if current_rtthread.get("gimbal_abi") != "live":
            if self._probe_gimbal_heartbeat_live():
                current_rtthread["gimbal_abi"] = "live"
            else:
                raise RuntimeError(
                    "gimbal has no trusted position feedback; "
                    "Linux serial send_no_reply motion is disabled"
                )
        serial = getattr(self, "_gimbal_serial", None)
        if serial is not None and getattr(serial, "enabled", False):
            try:
                result = serial.move_abs_mdeg(
                    axis,
                    target_mdeg,
                    velocity_dps=self._gimbal_velocity_dps,
                    power_mw=self._gimbal_power_mw,
                    timeout_ms=self._move_timeout_ms,
                )
                return {"ok": True, "target": target_deg, "hardware_target": hardware_target_deg, **result}
            except Exception as exc:
                push_event(
                    f"linux serial gimbal axis {axis} failed, fallback to RT-Thread ABI if live: {exc}",
                    level="warn",
                )
                if current_rtthread.get("gimbal_abi") != "live":
                    raise

        if axis_faulted:
            push_event(
                f"gimbal axis {axis} has a latched fault; dispatching normal move without auto clear",
                level="warn",
            )
        self._motor.gimbal_move_abs_mdeg(
            axis,
            target_mdeg,
            0,
            self._gimbal_velocity_dps,
            self._gimbal_power_mw,
            self._move_timeout_ms,
        )
        return {"ok": True, "target": target_deg, "hardware_target": hardware_target_deg, "backend": "rtthread"}

    def move_turntable_relative(self, delta_deg: float) -> dict[str, Any]:
        def pending_payload(snapshot: dict[str, Any], inflight: dict[str, Any]) -> dict[str, Any]:
            axis_state = snapshot.get("motion", {}).get("turntable", {})
            target = float(inflight.get("target", self.targets.turntable_deg))
            actual, error = self._axis_position_error(axis_state, target, self.targets.turntable_deg)
            reason = str(inflight.get("phase") or "feedback pending")
            pending_results = {
                "turntable": {
                    "ok": True,
                    "target": target,
                    "actual": actual,
                    "error": error,
                    "state": "pending",
                    "mode": "absolute-from-relative",
                    "note": f"{reason}: target={target:.3f}deg actual={actual:.3f}deg",
                }
            }
            payload = {
                "ok": True,
                "backend": self.name,
                "results": pending_results,
                "motion": snapshot.get("motion", {}),
            }
            annotate_axis_payload(payload, pending_results, [], [], "turntable relative move")
            return payload

        with self._lock:
            if not self._probe_stepper_heartbeat_live():
                message = "RT-Thread heartbeat stopped; restart AMP firmware or reboot board"
                push_event(f"turntable relative move rejected: {message}", level="error")
                snapshot = self.snapshot()
                return {
                    "ok": False,
                    "backend": self.name,
                    "results": {},
                    "motion": snapshot["motion"],
                    "errors": [message],
                }

            try:
                current_snapshot = self.snapshot()
                inflight = dict(self._inflight_store().get("turntable") or {})
                if inflight:
                    return pending_payload(current_snapshot, inflight)
                current_snapshot, _ = self._wait_motion_axes_ready(("turntable",), current_snapshot)
                current_motion = current_snapshot.get("motion", {})
            except Exception:
                current_motion = {}

            axis_state = current_motion.get("turntable", {})
            results: dict[str, Any] = {}
            errors: list[str] = []
            warnings: list[str] = []
            try:
                if self._stepper_axis_is_busy(axis_state):
                    message = self._stepper_axis_busy_reason("turntable", axis_state) or "turntable axis busy"
                    results["turntable"] = {"ok": True, "state": "busy", "skipped": message, "note": message}
                    warnings.append(f"turntable: {message}; motion is still running, command was not repeated")
                else:
                    unavailable = self._stepper_axis_unavailable_reason("turntable", axis_state)
                    if unavailable:
                        results["turntable"] = {"ok": False, "state": "unavailable", "error": unavailable}
                        errors.append(f"turntable: {unavailable}")
                    else:
                        current_angle = normalize_turntable_angle_deg(axis_state.get("actual", self.targets.turntable_deg), self.targets.turntable_deg)
                        target_angle = normalize_turntable_angle_deg(current_angle + float(delta_deg), current_angle)
                        self._clear_latched_stepper_fault("turntable", 0, axis_state)
                        self._inflight_store()["turntable"] = {
                            "target": target_angle,
                            "started_ms": monotonic_ms(),
                            "phase": "dispatching",
                        }
                        dispatch_ambiguous = False
                        try:
                            self._dispatch_stepper(0, target_angle, "deg")
                        except Exception as exc:
                            if not self._dispatch_result_is_ambiguous(exc):
                                self._inflight_store().pop("turntable", None)
                                raise
                            dispatch_ambiguous = True
                            self._inflight_store()["turntable"]["phase"] = "ack-uncertain"
                            results["turntable"] = pending_payload(
                                current_snapshot,
                                self._inflight_store()["turntable"],
                            )["results"]["turntable"]
                        if not dispatch_ambiguous:
                            self._inflight_store()["turntable"]["phase"] = "awaiting-confirmation"
                            turntable_state = self._wait_axis_target_reached(
                                "turntable",
                                target_angle,
                                STEPPER_POSITION_WARNING_DEG,
                                MOTION_DISPATCH_GRACE_MS,
                            )
                            confirmed_turntable, confirmed_error = self._axis_position_error(
                                turntable_state,
                                target_angle,
                                current_angle,
                            )
                            target_pending = bool(turntable_state.get("target_confirm_pending", False))
                            if target_pending:
                                self._inflight_store()["turntable"]["phase"] = str(
                                    turntable_state.get("target_confirm_reason") or "feedback-pending"
                                )
                            else:
                                self._inflight_store().pop("turntable", None)
                                self.targets.turntable_deg = normalize_turntable_angle_deg(target_angle, target_angle)
                            results["turntable"] = {
                                "ok": True,
                                "delta": float(delta_deg),
                                "target": target_angle if target_pending else self.targets.turntable_deg,
                                "actual": confirmed_turntable,
                                "error": confirmed_error,
                                "state": "pending" if target_pending else "reached",
                                "mode": "absolute-from-relative",
                            }
                            if target_pending:
                                reason = str(turntable_state.get("target_confirm_reason") or "feedback pending")
                                results["turntable"]["note"] = (
                                    f"{reason}: target={target_angle:.3f}deg actual={confirmed_turntable:.3f}deg"
                                )
            except Exception as exc:
                self._inflight_store().pop("turntable", None)
                error = self._motion_error_text(exc)
                results["turntable"] = {"ok": False, "error": error}
                errors.append(f"turntable: {error}")

            snapshot = self.snapshot()
            payload = {
                "ok": not errors,
                "backend": self.name,
                "results": results,
                "motion": snapshot["motion"],
            }
            annotate_axis_payload(payload, results, errors, warnings, "turntable relative move")
            return payload

    def move_height_relative(self, delta_mm: float) -> dict[str, Any]:
        def pending_payload(
            snapshot: dict[str, Any],
            inflight: dict[str, Any],
            note: str | None = None,
        ) -> dict[str, Any]:
            axis_state = snapshot.get("motion", {}).get("height", {})
            target = float(inflight.get("target", self.targets.height_mm))
            actual, error = self._axis_position_error(axis_state, target, self.targets.height_mm)
            reason = note or str(inflight.get("phase") or "feedback pending")
            results = {
                "height": {
                    "ok": True,
                    "target": target,
                    "actual": actual,
                    "error": error,
                    "state": "pending",
                    "mode": "absolute-from-actual",
                    "note": f"{reason}: target={target:.3f}mm actual={actual:.3f}mm",
                }
            }
            payload = {
                "ok": True,
                "backend": self.name,
                "results": results,
                "motion": snapshot.get("motion", {}),
            }
            annotate_axis_payload(payload, results, [], [], "height relative move")
            return payload

        if not self._probe_stepper_heartbeat_live():
            message = "RT-Thread heartbeat stopped; restart AMP firmware or reboot board"
            push_event(f"height relative move rejected: {message}", level="error")
            snapshot = self.snapshot()
            return {
                "ok": False,
                "backend": self.name,
                "results": {},
                "motion": snapshot["motion"],
                "errors": [message],
            }

        try:
            current_snapshot = self.snapshot()
            with self._lock:
                inflight = dict(self._inflight_store().get("height") or {})
            if inflight:
                return pending_payload(current_snapshot, inflight, "previous height command is still pending")
            current_snapshot, _ = self._wait_motion_axes_ready(("height",), current_snapshot)
            current_motion = current_snapshot.get("motion", {})
        except Exception:
            current_snapshot = self.snapshot()
            current_motion = current_snapshot.get("motion", {})

        axis_state = current_motion.get("height", {})
        results: dict[str, Any] = {}
        errors: list[str] = []
        try:
            try:
                reported_height = float(axis_state.get("actual"))
            except (TypeError, ValueError):
                reported_height = float("nan")
            with self._lock:
                confirmed_height_target = float(self.targets.height_mm)
                confirmed_turntable = float(self.targets.turntable_deg)
                confirmed_pan = float(self.targets.pan_deg)
                confirmed_tilt = float(self.targets.tilt_deg)
            if HEIGHT_MIN_MM <= reported_height <= HEIGHT_MAX_MM:
                current_height = reported_height
            else:
                current_height = clamp_value(
                    confirmed_height_target,
                    HEIGHT_MIN_MM,
                    HEIGHT_MAX_MM,
                    HEIGHT_MIN_MM,
                )
            raw_target_height = current_height + delta_mm
            target_height = raw_target_height
            if raw_target_height < HEIGHT_MIN_MM:
                target_height = HEIGHT_MIN_MM
                push_event(
                    f"height relative move clamped to 0mm: "
                    f"current={current_height:.3f}mm delta={delta_mm:.3f}mm raw_target={raw_target_height:.3f}mm",
                    level="warn",
                )
            elif abs(target_height) <= HEIGHT_ZERO_SNAP_MM:
                target_height = HEIGHT_MIN_MM
            if target_height > HEIGHT_MAX_MM:
                message = f"height software limit 0-{HEIGHT_MAX_MM:.0f}mm exceeded: target={target_height:.3f}mm"
                results["height"] = {"ok": False, "error": message}
                errors.append(message)
            elif self._stepper_axis_is_busy(axis_state):
                message = self._stepper_axis_busy_reason("height", axis_state) or "height axis busy"
                results["height"] = {"ok": True, "state": "pending", "target": target_height, "note": message}
            else:
                safety_targets = MotionTargets(
                    turntable_deg=confirmed_turntable,
                    height_mm=target_height,
                    pan_deg=confirmed_pan,
                    tilt_deg=confirmed_tilt,
                )
                safety_reasons = self._low_height_manual_block_reasons(
                    safety_targets,
                    current_motion,
                    {"turntable": False, "height": True, "pan": False, "tilt": False},
                )
                if safety_reasons.get("height"):
                    message = safety_reasons["height"]
                    results["height"] = {"ok": False, "state": "blocked", "error": message}
                    errors.append(f"height: {message}")
                else:
                    with self._stepper_command_lock():
                        with self._lock:
                            inflight = dict(self._inflight_store().get("height") or {})
                        if inflight:
                            return pending_payload(self.snapshot(), inflight, "previous height command is still pending")

                        axis_state = self._ensure_height_zero_ready(axis_state)
                        self._clear_latched_stepper_fault("height", 1, axis_state)
                        with self._lock:
                            self._inflight_store()["height"] = {
                                "target": float(target_height),
                                "started_ms": monotonic_ms(),
                                "phase": "dispatching",
                            }
                        try:
                            self._dispatch_stepper(1, target_height, "mm")
                        except Exception as exc:
                            if self._dispatch_result_is_ambiguous(exc):
                                with self._lock:
                                    entry = self._inflight_store().get("height")
                                    if entry is not None:
                                        entry["phase"] = "ack-uncertain"
                                        entry["last_error"] = str(exc)
                                return pending_payload(
                                    self.snapshot(),
                                    {"target": target_height, "phase": "ack-uncertain"},
                                    "command acceptance is uncertain; waiting for hardware position",
                                )
                            with self._lock:
                                self._inflight_store().pop("height", None)
                            raise
                        with self._lock:
                            entry = self._inflight_store().get("height")
                            if entry is not None:
                                entry["phase"] = "awaiting-confirmation"

                    height_state = self._wait_axis_target_reached(
                        "height",
                        target_height,
                        HEIGHT_POSITION_WARNING_MM,
                        HEIGHT_SEGMENT_CONFIRM_TIMEOUT_MS,
                    )
                    confirmed_height, confirmed_error = self._axis_position_error(
                        height_state,
                        target_height,
                        current_height,
                    )
                    target_pending = bool(height_state.get("target_confirm_pending", False))
                    if target_pending:
                        reason = str(height_state.get("target_confirm_reason") or "feedback pending")
                        with self._lock:
                            entry = self._inflight_store().get("height")
                            if entry is not None:
                                entry["phase"] = reason.replace(" ", "-")
                        results["height"] = {
                            "ok": True,
                            "delta": delta_mm,
                            "target": target_height,
                            "actual": confirmed_height,
                            "error": confirmed_error,
                            "state": "pending",
                            "mode": "absolute-from-actual",
                            "note": f"{reason}: target={target_height:.3f}mm actual={confirmed_height:.3f}mm",
                        }
                    else:
                        with self._lock:
                            self._set_confirmed_axis_target("height", confirmed_height)
                            self._inflight_store().pop("height", None)
                            committed_height = float(self.targets.height_mm)
                        results["height"] = {
                            "ok": True,
                            "delta": delta_mm,
                            "target": committed_height,
                            "actual": confirmed_height,
                            "error": confirmed_error,
                            "state": "reached",
                            "mode": "absolute-from-actual",
                        }
        except Exception as exc:
            with self._lock:
                entry = self._inflight_store().get("height")
                if entry is not None and str(entry.get("phase")) == "dispatching":
                    self._inflight_store().pop("height", None)
            error = self._motion_error_text(exc)
            results["height"] = {"ok": False, "error": error}
            errors.append(f"height: {error}")

        snapshot = self.snapshot()
        payload = {
            "ok": not errors,
            "backend": self.name,
            "results": results,
            "motion": snapshot["motion"],
        }
        annotate_axis_payload(payload, results, errors, [], "height relative move")
        return payload

    @staticmethod
    def _motion_error_text(exc: Exception, transport: str = "can") -> str:
        message = str(exc)
        if "failed: 1" in message:
            return f"{message}；轴正在运动或上一条命令未完成，请等待停止后再下发"
        if "failed: 6" in message:
            return (
                f"{message}；高度 HOME 禁用态坐标对齐失败："
                "stale following-error / alignment verification failed；"
                "CAN 通信可能仍正常，请核对 MSH F1H/3AH/31H/39H 回读"
            )
        if "failed: 5" in message:
            serial_bus = transport == "serial" or "gimbal" in message.lower()
            if serial_bus:
                return (
                    f"{message}；串口总线舵机无应答或急停阻断，检查急停输入/GND/TX-RX/"
                    "方向控制脚/转换板供电/舵机 ID/波特率"
                )
            return (
                f"{message}；硬件错误：CAN 总线没有应答，检查 24V 电机电源/"
                "CANH-CANL/终端电阻/电机节点 ID/波特率"
            )
        if "failed: 4" in message:
            serial_bus = transport == "serial" or "gimbal" in message.lower()
            if serial_bus:
                return (
                    f"{message}；参数错误：目标超出云台安全范围。低位要求高度 0-20mm 时 Tilt >= 0°，"
                    "Tilt 接近 0° 时 Pan 限制在 ±30°；高 Tilt >= 65° 时 Pan 必须保持在中心 ±1°"
                )
            return f"{message}；参数错误：绝对位置控制前需要先完成回零或设置零点"
        return message

    @staticmethod
    def _stepper_axis_context(
        axis: str,
        motor: int,
        axis_state: dict[str, Any] | None = None,
        status: dict[str, Any] | None = None,
    ) -> str:
        axis_state = axis_state or {}
        status = status or {}
        fields: list[tuple[str, Any]] = [
            ("axis", axis),
            ("motor", motor),
            ("node_id", axis_state.get("node_id")),
            ("heartbeat", status.get("heartbeat")),
            ("enabled", axis_state.get("enabled")),
            ("moving", axis_state.get("is_moving", axis_state.get("moving"))),
            ("homing", axis_state.get("homing")),
            ("zero_valid", axis_state.get("zero_valid")),
            ("last_result", axis_state.get("last_result")),
            ("last_error", axis_state.get("last_error")),
            ("can_error_count", axis_state.get("can_error_count")),
            ("actual_mdeg", axis_state.get("actual_mdeg")),
            ("actual_linear_um", axis_state.get("actual_linear_um")),
            ("actual", axis_state.get("actual")),
            ("target", axis_state.get("target")),
            ("last_seq", status.get("last_seq")),
            ("last_ack", status.get("last_ack")),
        ]
        parts = []
        for key, value in fields:
            if value is None:
                continue
            parts.append(f"{key}={value}")
        return " ".join(parts)

    def _clear_stepper_fault(self, axis: str, motor: int) -> None:
        clear_axis = getattr(self._motor, "clear_error_axis", None)
        if callable(clear_axis):
            clear_axis(motor)
        else:
            self._motor.clear_error()

    @staticmethod
    def _stepper_axis_has_latched_error(axis_state: dict[str, Any]) -> bool:
        if bool(axis_state.get("fault", False)):
            return True
        try:
            last_result = int(axis_state.get("last_result", 0) or 0)
            last_error = int(axis_state.get("last_error", 0) or 0)
            mks_status = int(axis_state.get("mks_status", 0) or 0)
        except (TypeError, ValueError):
            return True
        return (
            RtpaMotionBackend._rt_result_is_error(last_result)
            or RtpaMotionBackend._rt_result_is_error(last_error)
            or RtpaMotionBackend._mks_status_is_fault(mks_status)
        )

    @staticmethod
    def _mks_status_is_fault(mks_status: int) -> bool:
        # MKS returns 1 for an accepted/running status in several command paths;
        # treat only explicit failure statuses as live faults.
        return int(mks_status) not in (0, 1)

    @staticmethod
    def _rt_result_is_error(value: Any) -> bool:
        try:
            return int(value or 0) > 1
        except (TypeError, ValueError):
            return True

    def _stepper_result_is_historical(
        self,
        axis: str,
        status: dict[str, Any],
        last_result: int,
        last_error: int,
    ) -> bool:
        raw_failure = self._rt_result_is_error(last_result) or self._rt_result_is_error(last_error)
        store = getattr(self, "_stepper_result_epochs", None)
        if not isinstance(store, dict):
            store = {}
            self._stepper_result_epochs = store
        if not raw_failure:
            store.pop(axis, None)
            return False
        if "last_ack" not in status:
            return False
        try:
            command_ack = int(status.get("last_ack", 0) or 0)
        except (TypeError, ValueError):
            return False
        signature = (int(last_result), int(last_error))
        record = store.get(axis)
        if not isinstance(record, dict) or tuple(record.get("signature", ())) != signature:
            store[axis] = {"signature": signature, "command_ack": command_ack}
            return False
        command_result_available = "last_result" in status or "last_error" in status
        command_clean = (
            command_result_available
            and not self._rt_result_is_error(status.get("last_result", 0))
            and not self._rt_result_is_error(status.get("last_error", 0))
        )
        return bool(command_clean and command_ack != int(record.get("command_ack", command_ack)))

    @staticmethod
    def _stepper_axis_needs_clear(axis_state: dict[str, Any]) -> bool:
        try:
            last_result = int(axis_state.get("last_result", 0) or 0)
            last_error = int(axis_state.get("last_error", 0) or 0)
            mks_status = int(axis_state.get("mks_status", 0) or 0)
        except (TypeError, ValueError):
            return bool(axis_state.get("fault", False))
        if RtpaMotionBackend._mks_status_is_fault(mks_status):
            return True
        codes = {code for code in (last_result, last_error) if code != 0}
        if not codes:
            return bool(axis_state.get("fault", False))
        return 5 in codes

    def _clear_latched_stepper_fault(self, axis: str, motor: int, axis_state: dict[str, Any] | None = None) -> None:
        if axis_state is None or self._stepper_axis_needs_clear(axis_state):
            context = self._stepper_axis_context(axis, motor, axis_state)
            raise RuntimeError(f"{axis} fault latched; explicit clear or home required; {context}")

    @staticmethod
    def _stepper_axis_is_busy(axis_state: dict[str, Any]) -> bool:
        return bool(
            axis_state.get("is_moving", 0)
            or axis_state.get("moving", 0)
            or axis_state.get("homing", 0)
            or axis_state.get("target_confirm_pending", False)
            or axis_state.get("home_confirm_pending", False)
        )

    @staticmethod
    def _stepper_axis_unavailable_reason(axis: str, axis_state: dict[str, Any]) -> str:
        if not isinstance(axis_state, dict) or not axis_state:
            return f"{axis} axis unavailable: no RT status"
        enabled = axis_state.get("enabled")
        zero_valid = axis_state.get("zero_valid")
        node_id = axis_state.get("node_id", "?")
        can_errors = axis_state.get("can_error_count", "?")
        if enabled is False:
            return (
                f"{axis} axis unavailable: driver not enabled or no feedback "
                f"(node={node_id}, zero_valid={bool(zero_valid)}, can_errors={can_errors})"
            )
        if zero_valid is False:
            return (
                f"{axis} axis unavailable: zero is not valid "
                f"(node={node_id}, enabled={bool(enabled)}, can_errors={can_errors})"
            )
        return ""

    @staticmethod
    def _stepper_axis_busy_reason(axis: str, axis_state: dict[str, Any]) -> str:
        if bool(axis_state.get("homing", 0)):
            return f"{axis} axis homing"
        if bool(axis_state.get("is_moving", 0) or axis_state.get("moving", 0)):
            return f"{axis} axis moving"
        if bool(axis_state.get("target_confirm_pending", False)):
            reason = axis_state.get("target_confirm_reason") or "feedback pending"
            return f"{axis} axis target confirmation pending: {reason}"
        if bool(axis_state.get("home_confirm_pending", False)):
            return f"{axis} axis home confirmation pending"
        return ""

    @staticmethod
    def _height_zero_valid(axis_state: dict[str, Any]) -> bool:
        return bool(axis_state.get("zero_valid", False))

    @staticmethod
    def _height_actual_mm(axis_state: dict[str, Any], fallback: float = 0.0) -> float:
        try:
            return float(axis_state.get("actual", fallback))
        except (TypeError, ValueError):
            return float(fallback)

    @staticmethod
    def _command_ack_advanced(axis_state: dict[str, Any], command_ack_before: Any) -> bool:
        if command_ack_before is None or axis_state.get("command_ack") is None:
            return False
        try:
            return int(axis_state["command_ack"]) != int(command_ack_before)
        except (TypeError, ValueError):
            return False

    @classmethod
    def _height_home_confirmation_state(
        cls,
        axis_state: dict[str, Any],
        command_ack_before: Any,
    ) -> tuple[str, str]:
        if not cls._command_ack_advanced(axis_state, command_ack_before):
            return "pending", f"waiting for command_ack to advance from {command_ack_before}"

        command_ack = axis_state.get("command_ack")
        last_result = axis_state.get("last_result", 0)
        last_error = axis_state.get("last_error", 0)
        result_failure = (
            not bool(axis_state.get("result_historical", False))
            and (cls._rt_result_is_error(last_result) or cls._rt_result_is_error(last_error))
        )
        if axis_state.get("fault") is not False or result_failure:
            return (
                "failed",
                f"height home command failed: command_ack={command_ack} "
                f"fault={int(bool(axis_state.get('fault', False)))} "
                f"last_result={last_result} last_error={last_error}",
            )
        if cls._stepper_axis_is_busy(axis_state):
            return "pending", f"height home still running after command_ack={command_ack}"
        if axis_state.get("zero_valid") is not True:
            return "failed", f"height home command completed without zero_valid: command_ack={command_ack}"
        try:
            actual = float(axis_state["actual"])
            tolerance = max(
                0.001,
                float(axis_state.get("position_tolerance", HEIGHT_POSITION_WARNING_MM) or 0.0),
            )
        except (KeyError, TypeError, ValueError):
            return "failed", f"height home command returned invalid position: command_ack={command_ack}"
        if not math.isfinite(actual) or abs(actual) > tolerance:
            return (
                "failed",
                f"height home command stopped outside zero tolerance: command_ack={command_ack} "
                f"actual={actual:.3f} tolerance={tolerance:.3f}",
            )
        return "completed", "height home confirmed by fresh command ACK"

    def _read_axis_state(self, axis: str) -> dict[str, Any]:
        snapshot = self.snapshot()
        motion = snapshot.get("motion", {})
        state = motion.get(axis, {})
        return state if isinstance(state, dict) else {}

    @staticmethod
    def _axis_position_error(axis_state: dict[str, Any], target: float, fallback: float = 0.0) -> tuple[float, float]:
        try:
            actual = float(axis_state.get("actual", fallback))
        except (TypeError, ValueError):
            actual = float(fallback)
        return actual, abs(actual - float(target))

    @staticmethod
    def _axis_state_target_matches(axis_state: dict[str, Any], target: float, tolerance: float) -> bool:
        if "target" not in axis_state:
            return False
        try:
            reported_target = float(axis_state.get("target"))
        except (TypeError, ValueError):
            return False
        return abs(reported_target - float(target)) <= max(0.001, float(tolerance))

    def _wait_gimbal_axis_target_reached(
        self,
        axis: str,
        target: float,
        tolerance: float = GIMBAL_POSITION_WARNING_DEG,
        timeout_ms: int = GIMBAL_TRIM_CONFIRM_TIMEOUT_MS,
    ) -> dict[str, Any]:
        start = monotonic_ms()
        deadline = start + max(0, int(timeout_ms))
        target_seen_since: int | None = None
        state = self._read_axis_state(axis)
        last_actual, last_error = self._axis_position_error(state, target, target)

        def pending_state(reason: str) -> dict[str, Any]:
            pending = dict(state)
            pending.setdefault("actual", last_actual)
            pending["target_requested"] = float(target)
            pending["target_confirm_error"] = last_error
            pending["target_confirm_pending"] = True
            pending["target_confirm_reason"] = reason
            pending["target_confirm_target_matched"] = target_seen_since is not None
            return pending

        if "target" not in state:
            return pending_state("feedback pending")

        while True:
            now = monotonic_ms()
            busy = bool(
                state.get("is_moving", False)
                or state.get("moving", False)
                or state.get("homing", False)
                or state.get("home_confirm_pending", False)
            )
            fault = bool(state.get("fault", False))
            last_actual, last_error = self._axis_position_error(state, target, last_actual)
            target_matches = self._axis_state_target_matches(state, target, tolerance)
            if target_matches and target_seen_since is None:
                target_seen_since = now
            if target_matches and not busy and not fault:
                settled_ms = now - (target_seen_since or now)
                if last_error <= float(tolerance) or settled_ms >= GIMBAL_TRIM_SETTLE_MS:
                    confirmed = dict(state)
                    confirmed["target_requested"] = float(target)
                    confirmed["target_confirm_error"] = last_error
                    confirmed["target_confirm_pending"] = last_error > float(tolerance)
                    confirmed["target_confirm_reason"] = (
                        "outside tolerance" if last_error > float(tolerance) else "reached"
                    )
                    confirmed["target_confirm_target_matched"] = True
                    return confirmed
            if now >= deadline:
                reason = "outside tolerance" if target_seen_since is not None else "feedback pending"
                return pending_state(reason)
            time.sleep(MOTION_DISPATCH_POLL_MS / 1000.0)
            state = self._read_axis_state(axis)

    def _dispatch_gimbal_axis_with_trim(
        self,
        axis: int,
        target_deg: float,
        current_rtthread: dict[str, Any],
        axis_faulted: bool = False,
    ) -> dict[str, Any]:
        axis_name = "pan" if int(axis) == 0 else "tilt"
        result = self._dispatch_gimbal_axis(axis, target_deg, current_rtthread, axis_faulted)
        trim_count = 0
        while True:
            state = self._wait_gimbal_axis_target_reached(axis_name, target_deg)
            actual, error = self._axis_position_error(state, target_deg, target_deg)
            busy = bool(
                state.get("is_moving", False)
                or state.get("moving", False)
                or state.get("homing", False)
                or state.get("home_confirm_pending", False)
            )
            fault = bool(state.get("fault", False))
            target_matched = bool(state.get("target_confirm_target_matched", False))
            if error <= GIMBAL_POSITION_WARNING_DEG:
                result.update({
                    "actual": actual,
                    "error": error,
                    "tolerance": GIMBAL_POSITION_WARNING_DEG,
                    "trim_count": trim_count,
                    "state": "reached",
                })
                return result
            if busy or fault or not target_matched or trim_count >= max(0, GIMBAL_TRIM_RETRY_LIMIT):
                reason = str(state.get("target_confirm_reason") or "feedback pending")
                result.update({
                    "actual": actual,
                    "error": error,
                    "tolerance": GIMBAL_POSITION_WARNING_DEG,
                    "trim_count": trim_count,
                    "state": "pending",
                    "note": (
                        f"{reason}: target={float(target_deg):.3f}deg actual={actual:.3f}deg "
                        f"error={error:.3f}deg"
                    ),
                })
                if target_matched and not busy and not fault:
                    result["warning"] = (
                        f"gimbal position error {error:.3f}deg exceeds "
                        f"+/-{GIMBAL_POSITION_WARNING_DEG:.1f}deg after {trim_count} trim retries"
                    )
                return result
            trim_count += 1
            push_event(
                f"gimbal settle retry axis={axis_name} attempt={trim_count} "
                f"target={float(target_deg):.3f}deg actual={actual:.3f}deg error={error:.3f}deg",
                level="warn",
            )
            result = self._dispatch_gimbal_axis(axis, target_deg, current_rtthread, False)

    def _wait_axis_target_reached(
        self,
        axis: str,
        target: float,
        tolerance: float,
        timeout_ms: int,
    ) -> dict[str, Any]:
        start = monotonic_ms()
        deadline = start + max(0, int(timeout_ms))
        saw_motion = False
        stopped_miss_since: int | None = None
        last_miss_error: float | None = None
        state = self._read_axis_state(axis)
        last_actual, last_error = self._axis_position_error(state, target)
        previous_actual = last_actual
        if axis == "height" and state.get("zero_valid") is False:
            raise RuntimeError(
                f"height target confirm fault: zero_valid lost; "
                f"target={float(target):.3f}, actual={last_actual:.3f}"
            )

        def pending_state(reason: str) -> dict[str, Any]:
            pending = dict(state)
            pending.setdefault("actual", last_actual)
            pending["target_requested"] = float(target)
            pending["target_confirm_error"] = last_error
            pending["target_confirm_pending"] = True
            pending["target_confirm_reason"] = reason
            return pending

        while monotonic_ms() <= deadline:
            now = monotonic_ms()
            busy = bool(
                state.get("is_moving", 0)
                or state.get("moving", 0)
                or state.get("homing", 0)
                or state.get("home_confirm_pending", False)
            )
            fault = bool(state.get("fault", False))
            zero_invalid = axis == "height" and state.get("zero_valid") is False
            last_actual, last_error = self._axis_position_error(state, target, last_actual)
            position_changed = abs(last_actual - previous_actual) > max(0.001, float(tolerance) * 0.05)
            previous_actual = last_actual
            last_result = state.get("last_result", "")
            last_error_code = state.get("last_error", "")
            if (not busy) and (
                fault
                or zero_invalid
                or self._rt_result_is_error(last_result)
                or self._rt_result_is_error(last_error_code)
            ):
                if zero_invalid:
                    raise RuntimeError(
                        f"height target confirm fault: zero_valid lost; "
                        f"target={float(target):.3f}, actual={last_actual:.3f}"
                    )
                raise RuntimeError(
                    f"{axis} target confirm fault: target={float(target):.3f}, "
                    f"actual={last_actual:.3f}, error={last_error:.3f}, "
                    f"tolerance={float(tolerance):.3f}, fault={fault}, "
                    f"last_result={last_result}, last_error={last_error_code}"
                )
            if (last_error <= float(tolerance)) and not busy and not fault and not zero_invalid:
                confirmed = dict(state)
                confirmed["target_confirm_error"] = last_error
                return confirmed
            if busy or position_changed:
                saw_motion = True
                stopped_miss_since = None
                last_miss_error = None
            elif not saw_motion and ((now - start) >= MOTION_DISPATCH_GRACE_MS):
                return pending_state("feedback pending")
            elif saw_motion:
                if stopped_miss_since is None or (
                    last_miss_error is not None and abs(last_error - last_miss_error) > float(tolerance) * 0.25
                ):
                    stopped_miss_since = now
                    last_miss_error = last_error
                elif (now - stopped_miss_since) >= MOTION_STOPPED_CONFIRM_MS:
                    return pending_state("stopped before target confirmation")

            time.sleep(MOTION_DISPATCH_POLL_MS / 1000.0)
            state = self._read_axis_state(axis)

        if not saw_motion:
            return pending_state("feedback pending")
        return pending_state("target confirm timeout")

    def _wait_stepper_axis_ready(
        self,
        axis: str,
        axis_state: dict[str, Any] | None = None,
        timeout_ms: int = MOTION_DISPATCH_GRACE_MS,
    ) -> dict[str, Any]:
        state = axis_state or {}
        deadline = monotonic_ms() + max(0, int(timeout_ms))
        while self._stepper_axis_is_busy(state) and monotonic_ms() < deadline:
            time.sleep(MOTION_DISPATCH_POLL_MS / 1000.0)
            state = self._read_axis_state(axis)
        return state

    def _ensure_height_zero_ready(
        self,
        axis_state: dict[str, Any] | None = None,
        timeout_ms: int = HEIGHT_ZERO_CONFIRM_TIMEOUT_MS,
    ) -> dict[str, Any]:
        state = self._wait_stepper_axis_ready("height", axis_state, MOTION_DISPATCH_GRACE_MS)
        if self._stepper_axis_is_busy(state):
            raise RuntimeError(self._stepper_axis_busy_reason("height", state) or "height axis busy")
        if self._height_zero_valid(state):
            return state

        actual = self._height_actual_mm(state, self.targets.height_mm)
        raise RuntimeError(f"height axis not zeroed; run height home first: actual={actual:.3f}mm")

    def _wait_height_home_confirm(self, command_ack_before: Any, timeout_ms: int) -> dict[str, Any]:
        deadline = monotonic_ms() + max(0, int(timeout_ms))
        state = self._read_axis_state("height")
        while monotonic_ms() <= deadline:
            confirmation, detail = self._height_home_confirmation_state(state, command_ack_before)
            if confirmation == "completed":
                return state
            if confirmation == "failed":
                raise RuntimeError(detail)
            time.sleep(MOTION_DISPATCH_POLL_MS / 1000.0)
            state = self._read_axis_state("height")
        pending = dict(state)
        pending["home_confirm_pending"] = True
        pending["warning"] = (
            f"height home not yet confirmed after {int(timeout_ms)}ms; "
            f"{self._height_home_confirmation_state(state, command_ack_before)[1]}; "
            "status polling will continue"
        )
        return pending

    def _wait_motion_axes_ready(
        self,
        axes: tuple[str, ...],
        snapshot: dict[str, Any],
        timeout_ms: int = MOTION_DISPATCH_GRACE_MS,
    ) -> tuple[dict[str, Any], list[str]]:
        deadline = monotonic_ms() + int(timeout_ms)
        current_snapshot = snapshot
        while True:
            motion = current_snapshot.get("motion", {}) if isinstance(current_snapshot, dict) else {}
            busy: list[str] = []
            for axis in axes:
                axis_state = motion.get(axis, {}) if isinstance(motion, dict) else {}
                if self._stepper_axis_is_busy(axis_state):
                    reason = self._stepper_axis_busy_reason(axis, axis_state) or f"{axis} axis busy"
                    busy.append(f"{axis}: {reason}")
            if not busy:
                return current_snapshot, []
            if monotonic_ms() >= deadline:
                return current_snapshot, busy
            time.sleep(MOTION_DISPATCH_POLL_MS / 1000.0)
            try:
                current_snapshot = self.snapshot()
            except Exception:
                return current_snapshot, busy

    @staticmethod
    def _actual_axis_value(axis_state: dict[str, Any], fallback: float) -> float:
        try:
            return float(axis_state.get("actual", fallback))
        except (TypeError, ValueError):
            return fallback

    @staticmethod
    def _height_axis_trusted_for_safety(axis_state: dict[str, Any]) -> bool:
        if not isinstance(axis_state, dict):
            return False
        if bool(axis_state.get("fault", False)):
            return False
        if RtpaMotionBackend._stepper_axis_is_busy(axis_state):
            return False
        if not bool(axis_state.get("zero_valid", False)):
            return False
        try:
            last_result = int(axis_state.get("last_result", 0) or 0)
            last_error = int(axis_state.get("last_error", 0) or 0)
            mks_status = int(axis_state.get("mks_status", 0) or 0)
        except (TypeError, ValueError):
            return False
        return not (
            RtpaMotionBackend._rt_result_is_error(last_result)
            or RtpaMotionBackend._rt_result_is_error(last_error)
            or RtpaMotionBackend._mks_status_is_fault(mks_status)
        )

    @staticmethod
    def _gimbal_axis_trusted(axis_state: dict[str, Any]) -> bool:
        if not isinstance(axis_state, dict):
            return False
        if bool(axis_state.get("fault", False)):
            return False
        if not bool(axis_state.get("enabled", False)):
            return False
        backend = axis_state.get("backend")
        if backend is not None and str(backend).lower() != "live":
            return False
        if bool(axis_state.get("position_stale", False) or axis_state.get("feedback_stale", False)):
            return False
        try:
            if int(axis_state.get("serial_last_error", 0) or 0) != 0:
                return False
            flags = int(axis_state.get("flags", 0) or 0)
        except (TypeError, ValueError):
            return False
        if flags & (RTPA_GIMBAL_AXIS_FLAG_FAULT | RTPA_GIMBAL_AXIS_FLAG_ESTOP):
            return False
        try:
            actual = float(axis_state["actual"])
            target = float(axis_state.get("target", actual))
        except (KeyError, TypeError, ValueError):
            return False
        if not math.isfinite(actual) or not math.isfinite(target):
            return False
        return True

    def _low_height_manual_block_reasons(
        self,
        targets: MotionTargets,
        current_motion: dict[str, Any],
        requested_axes: dict[str, bool],
    ) -> dict[str, str]:
        reasons: dict[str, str] = {}
        height_state = current_motion.get("height", {})
        height_trusted = self._height_axis_trusted_for_safety(height_state)
        height_actual = self._actual_axis_value(height_state, targets.height_mm) if height_trusted else 0.0
        height_target = targets.height_mm if requested_axes.get("height") else height_actual
        pan_state = current_motion.get("pan", {})
        tilt_state = current_motion.get("tilt", {})
        pan_actual = self._actual_axis_value(pan_state, targets.pan_deg)
        tilt_actual = self._actual_axis_value(tilt_state, targets.tilt_deg)
        pan_trusted = self._gimbal_axis_trusted(pan_state)
        tilt_trusted = self._gimbal_axis_trusted(tilt_state)

        try:
            tilt_reported_target = float(tilt_state.get("target", tilt_actual))
        except (TypeError, ValueError):
            tilt_reported_target = tilt_actual
        if not math.isfinite(tilt_reported_target):
            tilt_reported_target = tilt_actual
        requested_tilt_high = bool(
            requested_axes.get("tilt")
            and targets.tilt_deg >= GIMBAL_HIGH_TILT_MIN_DEG
        )
        high_tilt_pan_guard_active = bool(
            (tilt_trusted and tilt_actual >= GIMBAL_HIGH_TILT_RELEASE_DEG)
            or tilt_reported_target >= GIMBAL_HIGH_TILT_MIN_DEG
            or requested_tilt_high
        )
        pan_for_tilt = targets.pan_deg if requested_axes.get("pan") else pan_actual
        if requested_axes.get("pan") and high_tilt_pan_guard_active:
            if not tilt_trusted:
                reasons["pan"] = "高 Tilt 防撞：Tilt 轴离线或故障，禁止 Pan 运动"
            elif (
                abs(pan_actual) > GIMBAL_HIGH_TILT_PAN_LIMIT_DEG
                or abs(targets.pan_deg) > GIMBAL_HIGH_TILT_PAN_LIMIT_DEG
            ):
                reasons["pan"] = (
                    f"高 Tilt 防撞：Tilt 实际角度达到 {GIMBAL_HIGH_TILT_RELEASE_DEG:.0f}°，"
                    f"或当前/请求目标达到 {GIMBAL_HIGH_TILT_MIN_DEG:.0f}° 时，"
                    f"Pan 必须保持在中心 ±{GIMBAL_HIGH_TILT_PAN_LIMIT_DEG:.0f}°；"
                    f"仅在 Tilt 实际角度低于 {GIMBAL_HIGH_TILT_RELEASE_DEG:.0f}° 且"
                    f"当前/请求目标低于 {GIMBAL_HIGH_TILT_MIN_DEG:.0f}° 后释放"
                )
        if requested_axes.get("tilt") and targets.tilt_deg >= GIMBAL_HIGH_TILT_MIN_DEG:
            if not pan_trusted:
                reasons["tilt"] = "高 Tilt 防撞：Pan 轴离线或故障，禁止继续抬升 Tilt"
            elif abs(pan_for_tilt) > GIMBAL_HIGH_TILT_PAN_LIMIT_DEG:
                reasons["tilt"] = (
                    f"高 Tilt 防撞：请求 Tilt 目标达到 {GIMBAL_HIGH_TILT_MIN_DEG:.0f}° 或以上时，"
                    f"请先让 Pan 回到中心 ±{GIMBAL_HIGH_TILT_PAN_LIMIT_DEG:.0f}°"
                )

        if height_target > GIMBAL_SAFE_HEIGHT_MAX_MM:
            return reasons

        if requested_axes.get("pan") and not tilt_trusted:
            reasons["pan"] = "低位防撞：Tilt 轴离线或故障，禁止云台 Pan 运动"
        if requested_axes.get("tilt"):
            tilt_target = targets.tilt_deg
            if tilt_target < GIMBAL_SAFE_TILT_MIN_DEG:
                reasons["tilt"] = f"低位防撞：Tilt 目标低于 {GIMBAL_SAFE_TILT_MIN_DEG:.1f}°，危险请求已拒绝"
            elif tilt_target <= GIMBAL_SAFE_TILT_EPS_DEG and abs(pan_actual) > GIMBAL_SAFE_PAN_LIMIT_DEG:
                reasons["tilt"] = "低位防撞：Pan 超出 +/-30°，禁止 Tilt 下压到接近 0°"
        if requested_axes.get("height") and height_target <= GIMBAL_SAFE_HEIGHT_MAX_MM:
            if not tilt_trusted:
                reasons["height"] = "低位防撞：Tilt 轴离线或故障，禁止高度轴下降到 20mm 以下"
            elif tilt_actual < GIMBAL_SAFE_TILT_MIN_DEG:
                reasons["height"] = f"低位防撞：Tilt 小于 {GIMBAL_SAFE_TILT_MIN_DEG:.1f}°，禁止高度轴下降到 20mm 以下"
            elif tilt_actual <= GIMBAL_SAFE_TILT_EPS_DEG and abs(pan_actual) > GIMBAL_SAFE_PAN_LIMIT_DEG:
                reasons["height"] = "低位防撞：Tilt 接近 0° 且 Pan 超出 +/-30°，禁止高度轴下降"
        return reasons

    def _height_home_block_reason(self, current_motion: dict[str, Any]) -> str:
        projected = MotionTargets(
            turntable_deg=self.targets.turntable_deg,
            height_mm=0.0,
            pan_deg=self.targets.pan_deg,
            tilt_deg=self.targets.tilt_deg,
        )
        reasons = self._low_height_manual_block_reasons(
            projected,
            current_motion,
            {"turntable": False, "height": True, "pan": False, "tilt": False},
        )
        return reasons.get("height", "")

    def _project_gimbal_targets_for_safety(
        self,
        targets: MotionTargets,
        current_motion: dict[str, Any],
        requested_axes: dict[str, bool],
    ) -> tuple[MotionTargets, list[str]]:
        height_state = current_motion.get("height", {})
        height_trusted = self._height_axis_trusted_for_safety(height_state)
        height_actual = self._actual_axis_value(height_state, targets.height_mm) if height_trusted else 0.0
        height_target = targets.height_mm if requested_axes.get("height") else height_actual
        pan_target = targets.pan_deg
        tilt_target = targets.tilt_deg
        warnings: list[str] = []

        if height_target <= GIMBAL_SAFE_HEIGHT_MAX_MM:
            if requested_axes.get("tilt") and tilt_target < GIMBAL_SAFE_TILT_MIN_DEG:
                warnings.append(
                    f"tilt: 低位防撞已将 Tilt 从 {tilt_target:.1f}° 调整到 {GIMBAL_SAFE_TILT_MIN_DEG:.1f}°"
                )
                tilt_target = GIMBAL_SAFE_TILT_MIN_DEG

            tilt_for_pan = (
                tilt_target
                if requested_axes.get("tilt")
                else self._actual_axis_value(current_motion.get("tilt", {}), targets.tilt_deg)
            )
            if requested_axes.get("pan") and tilt_for_pan <= GIMBAL_SAFE_TILT_EPS_DEG:
                safe_pan = clamp_value(
                    pan_target,
                    -GIMBAL_SAFE_PAN_WORKING_LIMIT_DEG,
                    GIMBAL_SAFE_PAN_WORKING_LIMIT_DEG,
                    0.0,
                )
                if safe_pan != pan_target:
                    warnings.append(
                        f"pan: 低位防撞已将 Pan 从 {pan_target:.1f}° 调整到 {safe_pan:.1f}°"
                    )
                    pan_target = safe_pan

        return (
            MotionTargets(
                turntable_deg=targets.turntable_deg,
                height_mm=targets.height_mm,
                pan_deg=pan_target,
                tilt_deg=tilt_target,
            ),
            warnings,
        )

    def _recover_latched_stepper_faults(self, status: dict[str, Any]) -> bool:
        motors = status.get("motors", [])
        if not isinstance(motors, list):
            return False

        now = monotonic_ms()
        recovered = False
        axis_map = (("turntable", 0), ("height", 1))
        recovery_last = getattr(self, "_stepper_recovery_last_ms", None)
        if recovery_last is None:
            recovery_last = {}
            self._stepper_recovery_last_ms = recovery_last
        recovery_block = getattr(self, "_stepper_recovery_block_until_ms", None)
        if recovery_block is None:
            recovery_block = {}
            self._stepper_recovery_block_until_ms = recovery_block
        cooldown_ms = int(getattr(self, "_stepper_recovery_cooldown_ms", 1000))
        failure_cooldown_ms = int(getattr(self, "_stepper_recovery_failure_cooldown_ms", max(cooldown_ms, 5000)))

        if any(self._stepper_axis_is_busy(motor) for motor in motors if isinstance(motor, dict)):
            return False

        for axis, motor in axis_map:
            if motor >= len(motors):
                continue
            axis_state = motors[motor] if isinstance(motors[motor], dict) else {}
            if not self._stepper_axis_needs_clear(axis_state):
                continue
            if self._stepper_axis_is_busy(axis_state):
                continue
            if now < int(recovery_block.get(motor, 0)):
                continue
            if now - int(recovery_last.get(motor, 0)) < cooldown_ms:
                continue

            recovery_last[motor] = now
            try:
                self._clear_stepper_fault(axis, motor)
                recovered = True
                recovery_block[motor] = now + cooldown_ms
                push_event(f"{axis} latched stepper fault auto-cleared", level="warn")
            except Exception as exc:
                recovery_block[motor] = now + failure_cooldown_ms
                context = self._stepper_axis_context(axis, motor, axis_state, status)
                push_event(
                    f"{axis} auto-clear latched fault failed: {self._motion_error_text(exc)}; "
                    f"{context}; next_retry_ms={failure_cooldown_ms}",
                    level="warn",
                )

        return recovered

    def _probe_stepper_axis_available(
        self,
        axis: str,
        motor: int,
        axis_state: dict[str, Any] | None = None,
    ) -> tuple[bool, str]:
        context = self._stepper_axis_context(axis, motor, axis_state)
        read_pos = getattr(self._motor, "read_pos", None)
        if not callable(read_pos):
            return True, ""

        try:
            read_pos(motor)
            return True, ""
        except Exception as exc:
            detail = f"{self._motion_error_text(exc)}; {context}"
            return False, detail

    def apply_control(
        self,
        control: dict[str, Any],
        *,
        require_safe_snapshot: bool = False,
    ) -> dict[str, Any]:
        with self._lock:
            next_targets = self._apply_targets(control)
            results: dict[str, Any] = {}
            errors: list[str] = []
            warnings: list[str] = []
            requested_axes = {
                "turntable": "turntable" in control,
                "height": "height" in control,
                "pan": "pan" in control,
                "tilt": "tilt" in control,
            }
            strict_linkage_error = ""
            if require_safe_snapshot and (requested_axes["pan"] or requested_axes["tilt"]):
                try:
                    final_linkage = self._read_linkage_status()
                except Exception as exc:
                    final_linkage = {"available": False, "busy": False, "error": str(exc)}
                if final_linkage.get("available") is not True:
                    strict_linkage_error = (
                        "linkage status unavailable before dispatch: "
                        f"{final_linkage.get('error') or 'unknown status'}"
                    )
                elif _linkage_is_busy(final_linkage):
                    strict_linkage_error = "linkage became busy before dispatch"
            stepper_requested = requested_axes["turntable"] or requested_axes["height"]
            stepper_live = self._probe_stepper_heartbeat_live() if stepper_requested else True
            snapshot_error = ""
            try:
                current_snapshot = self.snapshot()
                requested_motion_axes = tuple(axis for axis, requested in requested_axes.items() if requested)
                current_snapshot, busy_messages = self._wait_motion_axes_ready(requested_motion_axes, current_snapshot)
                current_motion = current_snapshot.get("motion", {})
                current_rtthread = current_snapshot.get("rtthread", {})
            except Exception as exc:
                current_motion = {}
                current_rtthread = {}
                busy_messages = []
                snapshot_error = str(exc) or exc.__class__.__name__

            busy_axis_messages = {
                message.partition(": ")[0]: message.partition(": ")[2] or message
                for message in busy_messages
            }
            for axis, inflight in self._inflight_store().items():
                if requested_axes.get(axis):
                    busy_axis_messages[axis] = (
                        f"{axis} axis target confirmation pending: "
                        f"{inflight.get('phase') or 'feedback pending'}"
                    )
            safety_block_reasons = self._low_height_manual_block_reasons(
                next_targets,
                current_motion,
                requested_axes,
            )
            if require_safe_snapshot and snapshot_error:
                reason = f"motion snapshot unavailable before dispatch: {snapshot_error}"
                for axis in ("pan", "tilt"):
                    if requested_axes[axis]:
                        safety_block_reasons[axis] = reason
            if strict_linkage_error:
                for axis in ("pan", "tilt"):
                    if requested_axes[axis]:
                        safety_block_reasons[axis] = strict_linkage_error
            projection_axes = {
                axis: requested and axis not in safety_block_reasons
                for axis, requested in requested_axes.items()
            }
            next_targets, safety_warnings = self._project_gimbal_targets_for_safety(
                next_targets,
                current_motion,
                projection_axes,
            )
            warnings.extend(safety_warnings)
            projected_block_reasons = self._low_height_manual_block_reasons(
                next_targets,
                current_motion,
                requested_axes,
            )
            for axis, reason in projected_block_reasons.items():
                safety_block_reasons.setdefault(axis, reason)

            stepper_message = "RT-Thread heartbeat stopped; restart AMP firmware or reboot board"

            def axis_faulted(axis: str) -> bool:
                axis_state = current_motion.get(axis, {})
                try:
                    serial_last_error = int(axis_state.get("serial_last_error", 0) or 0)
                except (TypeError, ValueError):
                    serial_last_error = 0
                if axis in {"pan", "tilt"} and serial_last_error == 4:
                    return False
                return bool(axis_state.get("fault", False))

            stepper_group = sum(1 for axis in ("turntable", "height") if requested_axes[axis]) > 1

            def skip_group_stepper_axis(axis: str, motor: int) -> bool:
                if not stepper_group:
                    return False
                ok, message = self._probe_stepper_axis_available(axis, motor, current_motion.get(axis, {}))
                if ok:
                    return False
                warning = f"{axis}: skipped unavailable axis - {message}"
                results[axis] = {"ok": True, "skipped": warning}
                warnings.append(warning)
                return True

            def skip_unavailable(axis: str) -> bool:
                if axis in ("turntable", "height"):
                    return False
                if self._linux_gimbal_enabled():
                    return False
                if current_rtthread.get("gimbal_abi") == "live":
                    return False
                if self._probe_gimbal_heartbeat_live():
                    current_rtthread["gimbal_abi"] = "live"
                    return False
                message = "gimbal ABI heartbeat stopped; skipped"
                results[axis] = {"ok": False, "error": message}
                errors.append(f"{axis}: {message}")
                return True

            def skip_busy(axis: str) -> bool:
                message = busy_axis_messages.get(axis)
                if not message:
                    return False
                warning = f"{axis}: {message}; motion is still running, command was not repeated"
                results[axis] = {"ok": True, "state": "busy", "skipped": message, "note": message}
                warnings.append(warning)
                return True

            def skip_safety(axis: str) -> bool:
                message = safety_block_reasons.get(axis)
                if not message:
                    return False
                results[axis] = {"ok": False, "state": "blocked", "error": message}
                errors.append(f"{axis}: {message}")
                push_event(f"{axis} blocked by low-height safety: {message}", level="warn")
                return True

            if requested_axes["height"] and not stepper_live:
                results["height"] = {"ok": False, "error": stepper_message}
                errors.append(f"height: {stepper_message}")
            elif requested_axes["height"] and not skip_unavailable("height") and not skip_busy("height") and not skip_safety("height"):
                try:
                    if not skip_group_stepper_axis("height", 1):
                        height_state = self._ensure_height_zero_ready(current_motion.get("height", {}))
                        self._clear_latched_stepper_fault("height", 1, height_state)
                        self._inflight_store()["height"] = {
                            "target": next_targets.height_mm,
                            "started_ms": monotonic_ms(),
                            "phase": "dispatching",
                        }
                        dispatch_ambiguous = False
                        try:
                            self._dispatch_stepper(1, next_targets.height_mm, "mm")
                        except Exception as exc:
                            if not self._dispatch_result_is_ambiguous(exc):
                                self._inflight_store().pop("height", None)
                                raise
                            dispatch_ambiguous = True
                            self._inflight_store()["height"]["phase"] = "ack-uncertain"
                            results["height"] = {
                                "ok": True,
                                "target": next_targets.height_mm,
                                "actual": self._height_actual_mm(height_state, self.targets.height_mm),
                                "state": "pending",
                                "note": "command acceptance is uncertain; waiting for hardware position",
                            }
                        if not dispatch_ambiguous:
                            self._inflight_store()["height"]["phase"] = "awaiting-confirmation"
                            height_state = self._wait_axis_target_reached(
                                "height",
                                next_targets.height_mm,
                                HEIGHT_POSITION_WARNING_MM,
                                MOTION_DISPATCH_GRACE_MS,
                            )
                            confirmed_height, confirmed_error = self._axis_position_error(
                                height_state,
                                next_targets.height_mm,
                                next_targets.height_mm,
                            )
                            target_pending = bool(height_state.get("target_confirm_pending", False))
                            results["height"] = {
                                "ok": True,
                                "target": next_targets.height_mm if target_pending else confirmed_height,
                                "actual": confirmed_height,
                                "error": confirmed_error,
                                "state": "pending" if target_pending else "reached",
                            }
                            if target_pending:
                                self._inflight_store()["height"]["phase"] = str(
                                    height_state.get("target_confirm_reason") or "feedback-pending"
                                )
                                reason = str(height_state.get("target_confirm_reason") or "feedback pending")
                                results["height"]["note"] = (
                                    f"{reason}: target={next_targets.height_mm:.3f}mm actual={confirmed_height:.3f}mm"
                                )
                            else:
                                self._inflight_store().pop("height", None)
                except Exception as exc:
                    self._inflight_store().pop("height", None)
                    error = self._motion_error_text(exc)
                    results["height"] = {"ok": False, "error": error}
                    errors.append(f"height: {error}")

            if requested_axes["turntable"] and not stepper_live:
                results["turntable"] = {"ok": False, "error": stepper_message}
                errors.append(f"turntable: {stepper_message}")
            elif requested_axes["turntable"] and not skip_unavailable("turntable") and not skip_busy("turntable"):
                try:
                    if not skip_group_stepper_axis("turntable", 0):
                        self._clear_latched_stepper_fault("turntable", 0, current_motion.get("turntable", {}))
                        self._inflight_store()["turntable"] = {
                            "target": next_targets.turntable_deg,
                            "started_ms": monotonic_ms(),
                            "phase": "dispatching",
                        }
                        dispatch_ambiguous = False
                        try:
                            self._dispatch_stepper(0, next_targets.turntable_deg, "deg")
                        except Exception as exc:
                            if not self._dispatch_result_is_ambiguous(exc):
                                self._inflight_store().pop("turntable", None)
                                raise
                            dispatch_ambiguous = True
                            self._inflight_store()["turntable"]["phase"] = "ack-uncertain"
                            results["turntable"] = {
                                "ok": True,
                                "target": next_targets.turntable_deg,
                                "actual": float(current_motion.get("turntable", {}).get("actual", self.targets.turntable_deg)),
                                "state": "pending",
                                "note": "command acceptance is uncertain; waiting for hardware position",
                            }
                        if not dispatch_ambiguous:
                            self._inflight_store()["turntable"]["phase"] = "awaiting-confirmation"
                            turntable_state = self._wait_axis_target_reached(
                                "turntable",
                                next_targets.turntable_deg,
                                STEPPER_POSITION_WARNING_DEG,
                                MOTION_DISPATCH_GRACE_MS,
                            )
                            confirmed_turntable, confirmed_error = self._axis_position_error(
                                turntable_state,
                                next_targets.turntable_deg,
                                next_targets.turntable_deg,
                            )
                            target_pending = bool(turntable_state.get("target_confirm_pending", False))
                            results["turntable"] = {
                                "ok": True,
                                "target": next_targets.turntable_deg if target_pending else confirmed_turntable,
                                "actual": confirmed_turntable,
                                "error": confirmed_error,
                                "state": "pending" if target_pending else "reached",
                            }
                            if target_pending:
                                self._inflight_store()["turntable"]["phase"] = str(
                                    turntable_state.get("target_confirm_reason") or "feedback-pending"
                                )
                                reason = str(turntable_state.get("target_confirm_reason") or "feedback pending")
                                results["turntable"]["note"] = (
                                    f"{reason}: target={next_targets.turntable_deg:.3f}deg actual={confirmed_turntable:.3f}deg"
                                )
                            else:
                                self._inflight_store().pop("turntable", None)
                except Exception as exc:
                    self._inflight_store().pop("turntable", None)
                    error = self._motion_error_text(exc)
                    results["turntable"] = {"ok": False, "error": error}
                    errors.append(f"turntable: {error}")

            if requested_axes["pan"] and not skip_unavailable("pan") and not skip_busy("pan") and not skip_safety("pan"):
                try:
                    results["pan"] = self._dispatch_gimbal_axis_with_trim(
                        0,
                        next_targets.pan_deg,
                        current_rtthread,
                        axis_faulted("pan"),
                    )
                    if results["pan"].get("state") == "pending":
                        self._inflight_store()["pan"] = {
                            "target": next_targets.pan_deg,
                            "started_ms": monotonic_ms(),
                            "phase": str(results["pan"].get("note") or "feedback-pending"),
                        }
                    else:
                        self._inflight_store().pop("pan", None)
                except Exception as exc:
                    error = self._motion_error_text(exc, transport="serial")
                    results["pan"] = {"ok": False, "error": error}
                    errors.append(f"pan: {error}")

            if requested_axes["tilt"] and not skip_unavailable("tilt") and not skip_busy("tilt") and not skip_safety("tilt"):
                try:
                    results["tilt"] = self._dispatch_gimbal_axis_with_trim(
                        1,
                        next_targets.tilt_deg,
                        current_rtthread,
                        axis_faulted("tilt"),
                    )
                    if results["tilt"].get("state") == "pending":
                        self._inflight_store()["tilt"] = {
                            "target": next_targets.tilt_deg,
                            "started_ms": monotonic_ms(),
                            "phase": str(results["tilt"].get("note") or "feedback-pending"),
                        }
                    else:
                        self._inflight_store().pop("tilt", None)
                except Exception as exc:
                    error = self._motion_error_text(exc, transport="serial")
                    results["tilt"] = {"ok": False, "error": error}
                    errors.append(f"tilt: {error}")

            def accepted_target(axis: str) -> bool:
                result = results.get(axis)
                return bool(
                    requested_axes.get(axis)
                    and isinstance(result, dict)
                    and result.get("ok") is True
                    and result.get("state") != "pending"
                    and not result.get("skipped")
                )

            def retained_target(axis: str, requested: float, current: float) -> float:
                if accepted_target(axis):
                    return requested
                if requested_axes.get(axis):
                    axis_state = current_motion.get(axis, {})
                    try:
                        return float(axis_state.get("actual", current))
                    except (TypeError, ValueError):
                        return current
                return current

            self.targets = MotionTargets(
                turntable_deg=retained_target("turntable", next_targets.turntable_deg, self.targets.turntable_deg),
                height_mm=retained_target("height", next_targets.height_mm, self.targets.height_mm),
                pan_deg=retained_target("pan", next_targets.pan_deg, self.targets.pan_deg),
                tilt_deg=retained_target("tilt", next_targets.tilt_deg, self.targets.tilt_deg),
            )
            snapshot = {"motion": current_motion} if require_safe_snapshot and snapshot_error else self.snapshot()
            payload = {
                "ok": not errors,
                "backend": self.name,
                "control": {
                    "turntable": self.targets.turntable_deg,
                    "height": self.targets.height_mm,
                    "pan": self.targets.pan_deg,
                    "tilt": self.targets.tilt_deg,
                },
                "results": results,
                "motion": snapshot["motion"],
            }
            annotate_axis_payload(payload, results, errors, warnings, "control")
            return payload

    def _stepper_axis_needs_clear(self, axis_state: dict[str, Any] | None) -> bool:
        if not isinstance(axis_state, dict):
            return True
        if bool(axis_state.get("fault", False)):
            return True
        try:
            last_result = int(axis_state.get("last_result", 0) or 0)
            last_error = int(axis_state.get("last_error", 0) or 0)
            mks_status = int(axis_state.get("mks_status", 0) or 0)
        except (TypeError, ValueError):
            return True
        result_failure = (
            not bool(axis_state.get("result_historical", False))
            and (
                self._rt_result_is_error(last_result)
                or self._rt_result_is_error(last_error)
            )
        )
        return result_failure or self._mks_status_is_fault(mks_status)

    def _home_stepper_axis(self, axis: str, motor: int, axis_state: dict[str, Any] | None = None) -> dict[str, Any]:
        current_ma = self._home_current_ma if axis == "height" else 0
        offset_counts = self._home_offset_counts if axis == "height" else 0
        # Height HOME performs its own fresh RT-side safety/driver preflight.
        # A stale Linux fault snapshot must not block the physical hard-stop HOME
        # with a second 8C clear transaction before the HOME command is dispatched.
        if axis != "height" and self._stepper_axis_needs_clear(axis_state):
            try:
                self._clear_stepper_fault(axis, motor)
            except Exception as exc:
                push_event(
                    f"{axis} home blocked because fault clear failed: {self._motion_error_text(exc)}",
                    level="error",
                )
                raise RuntimeError(f"{axis} home fault clear failed: {self._motion_error_text(exc)}") from exc
        axis_state = axis_state if isinstance(axis_state, dict) else {}
        command_ack_before = axis_state.get("command_ack") if axis == "height" else None
        rollback_actual = float(self.targets.height_mm)
        if (
            axis == "height"
            and axis_state.get("fault") is False
            and axis_state.get("zero_valid") is True
        ):
            candidate = self._height_actual_mm(axis_state, rollback_actual)
            if math.isfinite(candidate):
                rollback_actual = candidate
        if axis == "height":
            self._height_home_pending = {
                "command_ack_before": command_ack_before,
                "rollback_actual": rollback_actual,
            }

        try:
            dispatch_timeout: Exception | None = None
            try:
                self._motor.home(
                    motor,
                    current_ma=current_ma,
                    offset_counts=offset_counts,
                    timeout_ms=self._move_timeout_ms,
                )
            except Exception as exc:
                if axis != "height" or not self._dispatch_result_is_ambiguous(exc):
                    raise
                dispatch_timeout = exc
            if axis != "height":
                return {"ok": True, "target": 0.0, "mode": "home"}

            confirmed = self._wait_height_home_confirm(
                command_ack_before,
                HEIGHT_HOME_WEB_CONFIRM_TIMEOUT_MS,
            )
            confirmation, detail = self._height_home_confirmation_state(confirmed, command_ack_before)
            if dispatch_timeout is not None and confirmation == "pending":
                dispatch_accepted = (
                    self._command_ack_advanced(confirmed, command_ack_before)
                    and bool(confirmed.get("moving", False) or confirmed.get("homing", False))
                    and not bool(confirmed.get("fault", False))
                )
                if not dispatch_accepted:
                    raise dispatch_timeout
            common = {
                "ok": True,
                "accepted": True,
                "dispatched": True,
                "target": 0.0,
                "actual": self._height_actual_mm(confirmed, rollback_actual),
                "mode": "home",
                "command_ack_before": command_ack_before,
                "command_ack": confirmed.get("command_ack"),
                "rollback_actual": rollback_actual,
            }
            if confirmation == "failed":
                raise RuntimeError(detail)
            if confirmation != "completed":
                common.update({
                    "state": "pending",
                    "home_confirm": "pending",
                    "warning": str(
                        confirmed.get(
                            "warning",
                            "height home is awaiting a fresh command ACK and zero confirmation",
                        )
                    ),
                })
                if confirmed.get("zero_sync_pending"):
                    common["zero_sync"] = "pending"
                return common

            actual = self._height_actual_mm(confirmed, 0.0)
            self.targets.height_mm = actual
            self._height_home_pending = None
            common.update({
                "actual": actual,
                "state": "completed",
                "zero_valid": True,
            })
            return common
        except Exception:
            if axis == "height":
                self.targets.height_mm = rollback_actual
                self._height_home_pending = None
            raise

    def _prepare_height_home_gimbal(
        self,
        current_rtthread: dict[str, Any],
        current_motion: dict[str, Any],
    ) -> dict[str, Any] | None:
        if current_rtthread.get("gimbal_abi") != "live":
            return None

        tilt = current_motion.get("tilt", {})
        if not isinstance(tilt, dict) or not bool(tilt.get("enabled", False)) or bool(tilt.get("fault", False)):
            return None

        tilt_actual = self._actual_axis_value(tilt, self.targets.tilt_deg)
        try:
            tilt_target = float(tilt.get("target", tilt_actual))
        except (TypeError, ValueError):
            tilt_target = tilt_actual
        if tilt_actual >= HEIGHT_HOME_SAFE_TILT_MIN_DEG and tilt_target >= HEIGHT_HOME_SAFE_TILT_MIN_DEG:
            return None

        target = max(HEIGHT_HOME_SAFE_TILT_DEG, GIMBAL_POSITION_WARNING_DEG + 0.1)
        result = self._dispatch_gimbal_axis(
            1,
            target,
            current_rtthread,
            bool(tilt.get("fault", False)),
        )
        confirmed = self._wait_gimbal_axis_target_reached(
            "tilt",
            target,
            timeout_ms=HEIGHT_HOME_GIMBAL_CONFIRM_TIMEOUT_MS,
        )
        actual, error = self._axis_position_error(confirmed, target, tilt_actual)
        if (
            bool(confirmed.get("moving", False))
            or bool(confirmed.get("fault", False))
            or actual < HEIGHT_HOME_SAFE_TILT_MIN_DEG
        ):
            raise RuntimeError(
                f"height home safety correction failed: tilt target={target:.3f}deg "
                f"actual={actual:.3f}deg error={error:.3f}deg"
            )
        self.targets.tilt_deg = target
        result.update({"actual": actual, "error": error, "state": "reached", "mode": "height-home-safety"})
        return result

    def _turntable_power_on_zero(self, axis_state: dict[str, Any] | None = None) -> dict[str, Any]:
        axis_state = axis_state or {}
        self._motor.set_zero(0)
        self.targets.turntable_deg = 0.0
        return {
            "ok": True,
            "target": 0.0,
            "mode": "set-zero",
            "skipped": False,
            "stopped": False,
            "zero_sync": "rt-thread",
            "reason": "RT-Thread set_zero treats current turntable position as zero",
        }

    def clear_errors(self) -> dict[str, Any]:
        with self._home_command_lock():
            snapshot = self.snapshot()
            motion = snapshot.get("motion", {}) if isinstance(snapshot, dict) else {}
            if not isinstance(motion, dict):
                raise RuntimeError("motion status unavailable")
            busy = [axis for axis in ("turntable", "height", "pan", "tilt") if self._stepper_axis_is_busy(motion.get(axis, {}))]
            if busy:
                raise RuntimeError(f"cannot clear errors while axes are busy: {', '.join(busy)}")
            results: dict[str, dict[str, Any]] = {}
            errors: list[str] = []
            for axis, motor in (("turntable", 0), ("height", 1)):
                state = motion.get(axis, {})
                if not self._stepper_axis_needs_clear(state):
                    results[axis] = {"ok": True, "state": "healthy", "skipped": True}
                    continue
                try:
                    clear_axis = getattr(self._motor, "clear_error_axis", None)
                    if not callable(clear_axis):
                        raise RuntimeError("axis-specific stepper error clear is unavailable")
                    clear_axis(motor)
                    verified = self.snapshot().get("motion", {}).get(axis, {})
                    if self._stepper_axis_needs_clear(verified):
                        details = self._stepper_axis_context(axis, motor, verified if isinstance(verified, dict) else {}, {})
                        raise RuntimeError(f"axis-specific error clear returned but fault remains latched: {details}")
                    results[axis] = {"ok": True, "state": "cleared"}
                except Exception as exc:
                    message = self._motion_error_text(exc)
                    results[axis] = {"ok": False, "state": "failed", "error": message}
                    errors.append(f"{axis}: {message}")
            for axis, axis_id in (("pan", 0), ("tilt", 1)):
                state = motion.get(axis, {})
                latched = bool(state.get("fault", False)) or self._rt_result_is_error(state.get("last_result", 0)) or self._rt_result_is_error(state.get("last_error", 0))
                if not latched:
                    results[axis] = {"ok": True, "state": "healthy", "skipped": True}
                    continue
                try:
                    self._motor.gimbal_clear_error(axis_id)
                    results[axis] = {"ok": True, "state": "cleared"}
                except Exception as exc:
                    message = self._motion_error_text(exc)
                    results[axis] = {"ok": False, "state": "failed", "error": message}
                    errors.append(f"{axis}: {message}")
            return {"ok": not errors, "partial_ok": bool(errors) and any(item.get("ok") for item in results.values()), "backend": self.name, "results": results, "errors": errors}

    def home_axes(
        self,
        axes: tuple[str, ...],
        emit_events: bool = True,
    ) -> dict[str, Any]:
        with self._home_command_lock():
            stepper_live = self._probe_stepper_heartbeat_live()
            stepper_message = "RT-Thread heartbeat stopped; restart AMP firmware or reboot board"
            if not stepper_live and "height" in axes:
                push_event(f"home stepper axes unavailable: {stepper_message}", level="error")

            results: dict[str, Any] = {}
            errors: list[str] = []
            warnings: list[str] = []
            try:
                current_snapshot = self.snapshot()
                current_rtthread = current_snapshot.get("rtthread", {})
                current_motion = current_snapshot.get("motion", {})
            except Exception:
                current_rtthread = {}
                current_motion = {}

            def axis_moving(axis: str) -> bool:
                return bool(current_motion.get(axis, {}).get("moving", False))

            group_home = len(axes) > 1

            def mark_stepper_unavailable(axis: str) -> None:
                results[axis] = {"ok": False, "error": stepper_message}
                errors.append(f"{axis}: {stepper_message}")

            def skip_group_stepper_axis(axis: str, motor: int) -> bool:
                if not group_home:
                    return False
                ok, message = self._probe_stepper_axis_available(axis, motor, current_motion.get(axis, {}))
                if ok:
                    return False
                warning = f"{axis}: skipped unavailable axis - {message}"
                results[axis] = {"ok": True, "skipped": warning}
                warnings.append(warning)
                return True

            gimbal_live = current_rtthread.get("gimbal_abi") == "live"
            prehomed_gimbal_axes: set[str] = set()
            gimbal_home_block_reasons: list[str] = []

            def home_gimbal_axis(axis_name: str, axis_id: int) -> None:
                if gimbal_live or self._linux_gimbal_enabled():
                    try:
                        results[axis_name] = self._dispatch_gimbal_axis(
                            axis_id,
                            0.0,
                            current_rtthread,
                            bool(current_motion.get(axis_name, {}).get("fault", False)),
                        )
                        if axis_name == "pan":
                            self.targets.pan_deg = 0.0
                        else:
                            self.targets.tilt_deg = 0.0
                        results[axis_name]["mode"] = "home"
                        prehomed_gimbal_axes.add(axis_name)
                    except Exception as exc:
                        error = self._motion_error_text(exc, transport="serial")
                        results[axis_name] = {"ok": False, "error": error}
                        errors.append(f"{axis_name}: {error}")
                else:
                    results[axis_name] = {"ok": False, "target": 0.0, "skipped": "gimbal ABI unavailable"}
                    errors.append(f"{axis_name}: gimbal ABI unavailable")

            if group_home:
                if "pan" in axes:
                    home_gimbal_axis("pan", 0)
                if "tilt" in axes:
                    home_gimbal_axis("tilt", 1)
                if prehomed_gimbal_axes:
                    for axis_name in ("pan", "tilt"):
                        if axis_name not in prehomed_gimbal_axes:
                            continue
                        try:
                            confirmed = self._wait_gimbal_axis_target_reached(
                                axis_name,
                                0.0,
                                timeout_ms=HEIGHT_HOME_GIMBAL_CONFIRM_TIMEOUT_MS,
                            )
                            actual, error = self._axis_position_error(confirmed, 0.0, 0.0)
                            busy = bool(
                                confirmed.get("is_moving", False)
                                or confirmed.get("moving", False)
                                or confirmed.get("homing", False)
                                or confirmed.get("home_confirm_pending", False)
                            )
                            fault = bool(confirmed.get("fault", False))
                            pending = bool(confirmed.get("target_confirm_pending", False))
                            height_state = current_motion.get("height", {})
                            height_actual = self._actual_axis_value(height_state, self.targets.height_mm)
                            settled = _gimbal_home_axis_settled(
                                axis_name=axis_name,
                                target_deg=0.0,
                                actual_deg=actual,
                                height_mm=height_actual,
                                busy=busy,
                                fault=fault,
                                pending=pending,
                                target_matched=bool(confirmed.get("target_confirm_target_matched", False)),
                            )
                            if not settled:
                                reason = (
                                    f"{axis_name} gimbal home did not settle: target=0.000deg "
                                    f"actual={actual:.3f}deg error={error:.3f}deg "
                                    f"busy={int(busy)} fault={int(fault)} pending={int(pending)}"
                                )
                                prior = dict(results.get(axis_name, {}))
                                prior.update(confirmed)
                                prior.update({"ok": False, "error": reason, "mode": "home"})
                                results[axis_name] = prior
                                errors.append(reason)
                                gimbal_home_block_reasons.append(reason)
                            else:
                                prior = dict(results.get(axis_name, {}))
                                prior.update(confirmed)
                                prior.update(
                                    {
                                        "ok": True,
                                        "actual": actual,
                                        "error_deg": error,
                                        "state": "reached",
                                        "mode": "home",
                                    }
                                )
                                results[axis_name] = prior
                                if axis_name == "pan":
                                    self.targets.pan_deg = actual
                                else:
                                    self.targets.tilt_deg = actual
                        except Exception as exc:
                            reason = (
                                f"{axis_name} gimbal home did not settle: "
                                f"{self._motion_error_text(exc, transport='serial')}"
                            )
                            prior = dict(results.get(axis_name, {}))
                            prior.update({"ok": False, "error": reason, "mode": "home"})
                            results[axis_name] = prior
                            errors.append(reason)
                            gimbal_home_block_reasons.append(reason)

                for axis_name in ("pan", "tilt"):
                    if axis_name in axes and axis_name not in prehomed_gimbal_axes:
                        gimbal_home_block_reasons.append(f"{axis_name} gimbal home dispatch failed")

                if prehomed_gimbal_axes:
                    try:
                        current_snapshot = self.snapshot()
                        current_rtthread = current_snapshot.get("rtthread", {})
                        current_motion = current_snapshot.get("motion", {})
                    except Exception:
                        pass

            if "height" in axes:
                if not stepper_live:
                    mark_stepper_unavailable("height")
                elif gimbal_home_block_reasons:
                    message = "gimbal home did not settle before height home: " + "; ".join(
                        gimbal_home_block_reasons
                    )
                    results["height"] = {"ok": False, "target": 0.0, "error": message}
                    errors.append(f"height: {message}")
                elif group_home:
                    ok, message = self._probe_stepper_axis_available("height", 1, current_motion.get("height", {}))
                    if not ok:
                        push_event(
                            "height availability probe failed before home, forcing home attempt: "
                            + message,
                            level="warn",
                        )
                if not stepper_live or gimbal_home_block_reasons:
                    pass
                elif axis_moving("height"):
                    message = self._stepper_axis_busy_reason("height", current_motion.get("height", {})) or "height axis moving"
                    results["height"] = {
                        "ok": True,
                        "target": 0.0,
                        "state": "busy",
                        "skipped": message,
                        "warning": message,
                    }
                    warnings.append(f"height: {message}; home command was not repeated")
                else:
                    try:
                        correction = self._prepare_height_home_gimbal(current_rtthread, current_motion)
                        if correction is not None:
                            warnings.append(
                                "height: Tilt was corrected to a non-negative safety posture before homing"
                            )
                            current_snapshot = self.snapshot()
                            current_rtthread = current_snapshot.get("rtthread", current_rtthread)
                            current_motion = current_snapshot.get("motion", current_motion)
                        results["height"] = self._home_stepper_axis("height", 1, current_motion.get("height", {}))
                    except Exception as exc:
                        error = self._motion_error_text(exc)
                        results["height"] = {"ok": False, "error": error}
                        errors.append(f"height: {error}")

            if "turntable" in axes:
                if not stepper_live:
                    mark_stepper_unavailable("turntable")
                else:
                    try:
                        results["turntable"] = self._turntable_power_on_zero(current_motion.get("turntable", {}))
                    except Exception as exc:
                        error = self._motion_error_text(exc)
                        results["turntable"] = {"ok": False, "error": error}
                        errors.append(f"turntable: {error}")

            gimbal_live = current_rtthread.get("gimbal_abi") == "live"
            if "pan" in axes and "pan" not in results:
                if gimbal_live or self._linux_gimbal_enabled():
                    try:
                        results["pan"] = self._dispatch_gimbal_axis(
                            0,
                            0.0,
                            current_rtthread,
                            bool(current_motion.get("pan", {}).get("fault", False)),
                        )
                        self.targets.pan_deg = 0.0
                        results["pan"]["mode"] = "home"
                    except Exception as exc:
                        error = self._motion_error_text(exc, transport="serial")
                        results["pan"] = {"ok": False, "error": error}
                        errors.append(f"pan: {error}")
                else:
                    results["pan"] = {"ok": False, "target": 0.0, "skipped": "gimbal ABI unavailable"}
                    errors.append("pan: gimbal ABI unavailable")

            if "tilt" in axes and "tilt" not in results:
                if gimbal_live or self._linux_gimbal_enabled():
                    try:
                        results["tilt"] = self._dispatch_gimbal_axis(
                            1,
                            0.0,
                            current_rtthread,
                            bool(current_motion.get("tilt", {}).get("fault", False)),
                        )
                        self.targets.tilt_deg = 0.0
                        results["tilt"]["mode"] = "home"
                    except Exception as exc:
                        error = self._motion_error_text(exc, transport="serial")
                        results["tilt"] = {"ok": False, "error": error}
                        errors.append(f"tilt: {error}")
                else:
                    results["tilt"] = {"ok": False, "target": 0.0, "skipped": "gimbal ABI unavailable"}
                    errors.append("tilt: gimbal ABI unavailable")

            for axis, result in results.items():
                if not isinstance(result, dict) or not result.get("skipped"):
                    continue
                state = str(result.get("state") or "").strip().lower()
                if state in {"busy", "pending"}:
                    continue
                message = str(result.get("error") or result["skipped"])
                result["ok"] = False
                result["error"] = message
                if not any(error.startswith(f"{axis}:") for error in errors):
                    errors.append(f"{axis}: {message}")

            snapshot = self.snapshot()
            payload = {
                "ok": not errors,
                "backend": self.name,
                "results": results,
                "motion": snapshot["motion"],
            }
            if emit_events:
                annotate_axis_payload(payload, results, errors, warnings, "home")
            return payload

    def msh_exec(self, command: str, timeout_ms: int = 5000) -> dict[str, Any]:
        with self._lock:
            started = monotonic_ms()
            result = run_msh_exec_probe(command, timeout_ms)
            duration_ms = max(0, monotonic_ms() - started)
            return {
                "backend": self.name,
                "command": command,
                "duration_ms": duration_ms,
                **result,
            }

    def msh_console_log(self) -> dict[str, Any]:
        result = run_msh_console_log_probe()
        return {
            "backend": self.name,
            **result,
        }


def create_motion_backend() -> MotionBackend:
    mock_mode = os.environ.get("RTPA_DASHBOARD_MOCK", "").strip().lower() in {
        "1",
        "true",
        "yes",
        "on",
    }
    if mock_mode:
        return MockMotionBackend()

    if os.name != "posix":
        return UnavailableMotionBackend("RT shared-memory backend requires Linux")

    try:
        return RtpaMotionBackend()
    except Exception as exc:
        push_event(f"motion backend unavailable at startup: {exc}", level="error")
        return UnavailableMotionBackend(str(exc))


_PROBE_ONLY = any(
    flag in sys.argv
    for flag in (
        "--rtthread-runtime-probe",
        "--msh-exec-probe",
        "--msh-console-probe",
        "--gimbal-serial-scan",
        "--gimbal-serial-set-id",
        "--gimbal-serial-assign-ids",
    )
)
motion_backend = MockMotionBackend() if _PROBE_ONLY else create_motion_backend()
_motion_backend_recovery_lock = threading.RLock()
_last_motion_backend_recovery_ms = 0
MOTION_BACKEND_RECOVERY_COOLDOWN_MS = int(os.environ.get("RTPA_MOTION_BACKEND_RECOVERY_COOLDOWN_MS", "3000"))


def ensure_motion_backend_live(reason: str) -> MotionBackend:
    """Recover from startup-time hardware unavailability after RT shared memory becomes ready."""
    global motion_backend, capture_service, _last_motion_backend_recovery_ms

    if _PROBE_ONLY or os.name != "posix" or not isinstance(motion_backend, UnavailableMotionBackend):
        return motion_backend

    now_ms = monotonic_ms()
    if now_ms - _last_motion_backend_recovery_ms < MOTION_BACKEND_RECOVERY_COOLDOWN_MS:
        return motion_backend

    with _motion_backend_recovery_lock:
        if not isinstance(motion_backend, UnavailableMotionBackend):
            return motion_backend
        now_ms = monotonic_ms()
        if now_ms - _last_motion_backend_recovery_ms < MOTION_BACKEND_RECOVERY_COOLDOWN_MS:
            return motion_backend
        _last_motion_backend_recovery_ms = now_ms

        try:
            recovered = RtpaMotionBackend()
        except Exception as exc:
            push_event(f"motion backend recovery still unavailable during {reason}: {exc}", level="warn")
            return motion_backend

        motion_backend = recovered
        if "capture_service" in globals():
            capture_service = create_capture_service()
        push_event(f"motion backend recovered to RT live during {reason}", level="info")
        return motion_backend


class CaptureServiceUnavailable:
    def __init__(self, reason: str = "capture service unavailable") -> None:
        self.reason = reason

    def status(self) -> dict[str, Any]:
        return {
            "busy": False,
            "state": "unavailable",
            "step": "",
            "angle_deg": None,
            "session_dir": "",
            "error": self.reason,
            "updated_at": now_text(),
        }

    def scan_four_angles(self) -> dict[str, Any]:
        return {"ok": False, "error": self.reason, "capture": self.status()}

    def merge_current_session(self) -> dict[str, Any]:
        return {"ok": False, "error": self.reason, "capture": self.status()}


def create_capture_service() -> Any:
    if FourAngleCaptureService is None:
        reason = "capture_session.py not available"
        if _capture_service_import_error:
            reason = f"{reason}: {_capture_service_import_error}"
        return CaptureServiceUnavailable(reason)
    return FourAngleCaptureService(
        xtion_dir=XTion_DIR,
        motion_backend=motion_backend,
        allow_geometry_measurement=True,
    )


capture_service = CaptureServiceUnavailable("probe-only mode") if _PROBE_ONLY else create_capture_service()


def read_status() -> dict[str, Any]:
    backend = ensure_motion_backend_live("status")
    status_start_ms = monotonic_ms()
    last_mark_ms = status_start_ms
    timings: dict[str, int] = {}

    def mark_timing(name: str) -> None:
        nonlocal last_mark_ms
        now_ms = monotonic_ms()
        timings[name] = now_ms - last_mark_ms
        last_mark_ms = now_ms

    mem = read_memory()
    mark_timing("memory")
    measure = measurement_cache.get()
    mark_timing("measurement")
    motion_snapshot = backend.snapshot()
    mark_timing("motion_snapshot")
    linkage_status = motion_snapshot.get("linkage")
    if not isinstance(linkage_status, dict):
        linkage_status = _read_linkage_status()
    mark_timing("linkage")
    rtthread_status = dict(motion_snapshot.get("rtthread", {}))
    rtthread_status["runtime"] = read_rtthread_runtime()
    mark_timing("rtthread_runtime")
    msh_console_log = getattr(backend, "msh_console_log", None)
    if callable(msh_console_log):
        try:
            rtthread_status["msh_console"] = msh_console_log()
        except Exception as exc:
            rtthread_status["msh_console"] = {
                "ok": False,
                "available": False,
                "output": "",
                "write_seq": 0,
                "dropped": 0,
                "error": str(exc),
            }
    else:
        rtthread_status["msh_console"] = {
            "ok": False,
            "available": False,
            "output": "",
            "write_seq": 0,
            "dropped": 0,
            "error": "motion backend does not expose MSH console log",
        }
    mark_timing("msh_console")
    camera_snapshot = getattr(camera_monitor, "snapshot", None)
    camera_status = camera_snapshot() if callable(camera_snapshot) else camera_monitor.poll()
    mark_timing("camera_poll")
    stream = dict(camera_status.get("raw") or {})
    stream_width = int(stream.get("output_width") or stream.get("source_width") or 640)
    stream_height = int(stream.get("output_height") or stream.get("source_height") or 480)
    stream_fps = float(stream.get("fps") or 0.0)
    stream_backend = str(stream.get("backend") or "cpp-rga-mpp")
    if camera_status.get("state") == "dmesg_window_unavailable":
        stream_label = str(camera_status.get("reason") or DMESG_WINDOW_UNAVAILABLE_REASON)
    elif camera_status.get("state") == "offline":
        stream_label = "摄像头离线，显示 logo"
    elif camera_status.get("state") == "stale":
        stream_label = f"{stream_backend} {stream_width}x{stream_height}，画面停滞"
    else:
        stream_label = f"{stream_backend} {stream_width}x{stream_height}"
    if stream_fps > 0 and camera_status.get("rgb_live"):
        stream_label += f" @ {stream_fps:.1f}fps"
    ips = read_ip_addresses()
    mark_timing("ip")
    uptime_s = read_uptime()
    mark_timing("uptime")
    thermal = read_thermal()
    mark_timing("thermal")
    system_status = read_system_status()
    mark_timing("system")
    vision_media = read_vision_media(camera_status)
    mark_timing("vision_media")
    roi = estimate_turntable_roi(VISION_MEDIA["rgb"], VISION_MEDIA["depth"], camera_status)
    roi = _project_turntable_cylinder_roi(roi, motion_snapshot.get("motion", {}))
    mark_timing("vision_roi")
    capture_status = capture_service.status()
    mark_timing("capture_status")
    status = {
        "time": now_text(),
        "host": socket.gethostname(),
        "ips": ips,
        "uptime_s": uptime_s,
        "thermal": thermal,
        "memory": mem,
        "system": system_status,
        "rtthread": rtthread_status,
        "motion": motion_snapshot["motion"],
        "safety": dict(
            motion_snapshot.get("safety")
            or {"emergency_stop": False, "available": False, "source": "unavailable"}
        ),
        "motion_limits": motion_limits_snapshot(),
        "linkage": linkage_status,
        "background_action": background_action_runner.status_snapshot(),
        "vision": {
            "camera": "Xtion Pro Live",
            "rgb_mode": stream_label,
            "depth_mode": "深度画面 (Depth) 640 × 480@30fps",
            "media": vision_media,
            "camera_status": camera_status,
            "stream": stream,
            "roi": roi,
            "pipeline": "Open3D + NumPy + statistical outlier removal + AABB",
            "measurement": measure,
            "capture": capture_status,
        },
        "events": list(reversed(event_log)),
    }
    timings["total"] = monotonic_ms() - status_start_ms
    status["debug_timings_ms"] = timings
    return status


def _apply_preset_control(
    action: str,
    *,
    backend: MotionBackend | None = None,
    warnings: list[str] | None = None,
    clamped_axes: dict[str, dict[str, float]] | None = None,
) -> dict[str, Any] | None:
    selected_backend = backend or motion_backend
    snapshot = selected_backend.snapshot()["motion"]
    turntable_relative_presets = {
        "turntable-rel--10": -10.0,
        "turntable-rel-10": 10.0,
        "turntable-rel--45": -45.0,
        "turntable-rel-45": 45.0,
        "turntable-rel--90": -90.0,
        "turntable-rel-90": 90.0,
    }
    if action == "home":
        return {"turntable": 0.0, "height": 0.0, "pan": 0.0, "tilt": 0.0}
    if action == "height-home":
        return {"height": 0.0}
    if action in HEIGHT_RELATIVE_ACTIONS:
        current = float(snapshot["height"]["actual"])
        return {"height": clamp_value(current + HEIGHT_RELATIVE_ACTIONS[action], HEIGHT_MIN_MM, HEIGHT_MAX_MM, current)}
    if action.startswith("gimbal-"):
        try:
            delta = float(action.split("-", 1)[1])
        except ValueError:
            return None
        if abs(delta) <= 1e-9:
            return {"pan": 0.0}
        current = float(snapshot.get("pan", {}).get("actual", 0.0))
        return normalize_control_payload(
            {"pan": current + delta},
            warnings=warnings,
            clamped_axes=clamped_axes,
        )
    if action.startswith("tilt-"):
        try:
            delta = float(action.split("-", 1)[1])
        except ValueError:
            return None
        if abs(delta) <= 1e-9:
            return {"tilt": 0.0}
        current = float(snapshot.get("tilt", {}).get("actual", 0.0))
        return normalize_control_payload(
            {"tilt": current + delta},
            warnings=warnings,
            clamped_axes=clamped_axes,
        )
    if action in turntable_relative_presets:
        return {"turntable_relative": turntable_relative_presets[action]}
    if action.startswith("turntable-"):
        try:
            angle = float(action.split("-", 1)[1])
        except ValueError:
            return None
        return {"turntable": angle}
    return None


LINKAGE_BUSY_STATES = {
    "precheck",
    "safety_correct",
    "move_to_pose",
    "wait_stable",
    "capture_ready",
    "wait_capture_done",
    "next_step",
}
LINKAGE_BUSY_STATE_IDS = {1, 2, 3, 4, 5, 6, 7}


def _motion_action_requires_linkage_idle(action: str) -> bool:
    if action in {"apply-control", "home", "height-home", "turntable-zero", "scan-4"}:
        return True
    if action in HEIGHT_RELATIVE_ACTIONS:
        return True
    return action.startswith(("gimbal-", "tilt-", "turntable-"))


def _read_linkage_status(backend: MotionBackend | None = None) -> dict[str, Any]:
    selected_backend = backend or motion_backend
    status_fn = getattr(selected_backend, "linkage_status", None)
    if callable(status_fn):
        try:
            status = status_fn()
            if isinstance(status, dict):
                return status
        except Exception as exc:
            return {"available": False, "busy": False, "error": str(exc)}

    try:
        snapshot = selected_backend.snapshot()
    except Exception:
        return {"available": False, "busy": False}

    linkage = snapshot.get("linkage", {}) if isinstance(snapshot, dict) else {}
    return linkage if isinstance(linkage, dict) else {"available": False, "busy": False}


def _linkage_is_busy(status: dict[str, Any]) -> bool:
    if bool(status.get("busy", False)):
        return True
    raw_state = status.get("task_state", status.get("state", ""))
    try:
        if int(raw_state) in LINKAGE_BUSY_STATE_IDS:
            return True
    except (TypeError, ValueError):
        pass
    state = str(raw_state).lower()
    return state in LINKAGE_BUSY_STATES


def _reject_if_linkage_busy(
    action: str,
    *,
    backend: MotionBackend | None = None,
    require_available: bool = False,
) -> dict[str, Any] | None:
    if not _motion_action_requires_linkage_idle(action):
        return None

    selected_backend = backend or motion_backend
    linkage = _read_linkage_status(selected_backend)
    if require_available and linkage.get("available") is not True:
        detail = str(linkage.get("error") or "linkage status unavailable")
        message = f"联动状态不可用，运动已阻断: {detail}"
        push_event(f"motion blocked because linkage status is unavailable: {action}: {detail}", level="warn")
        return {
            "ok": False,
            "accepted": False,
            "dispatched": False,
            "action": action,
            "backend": selected_backend.name,
            "state": "blocked",
            "error": message,
            "errors": [message],
            "linkage": linkage,
        }
    if not _linkage_is_busy(linkage):
        return None

    message = "联动任务运行中，已阻断；仅允许急停、停止联动和状态查询"
    push_event(f"manual motion rejected during linkage: {action}", level="warn")
    return {
        "ok": False,
        "accepted": False,
        "dispatched": False,
        "action": action,
        "backend": selected_backend.name,
        "state": "busy",
        "error": message,
        "warning": message,
        "warnings": [message],
        "errors": [message],
        "linkage": linkage,
    }


def _axis_motion_busy(axis_state: dict[str, Any]) -> bool:
    if not isinstance(axis_state, dict):
        return False
    return bool(
        axis_state.get("moving")
        or axis_state.get("is_moving")
        or axis_state.get("homing")
        or axis_state.get("target_confirm_pending")
        or axis_state.get("home_confirm_pending")
    )


def _motion_busy_axes_for_action(action: str, control: dict[str, Any] | None = None) -> tuple[str, ...]:
    if action in HEIGHT_RELATIVE_ACTIONS or action == "height-home":
        return ("height",)
    if action == "turntable-zero" or action.startswith("turntable-"):
        return ("turntable",)
    if action.startswith("gimbal-"):
        return ("pan",)
    if action.startswith("tilt-"):
        return ("tilt",)
    if action == "home":
        return ("turntable", "height", "pan", "tilt")
    if action == "apply-control" and isinstance(control, dict):
        return tuple(axis for axis in ("turntable", "height", "pan", "tilt") if axis in control)
    return ()


def _reject_if_motion_axes_busy(action: str, axes: tuple[str, ...]) -> dict[str, Any] | None:
    if not axes:
        return None
    try:
        snapshot = motion_backend.snapshot()
        motion = snapshot.get("motion", {}) if isinstance(snapshot, dict) else {}
    except Exception:
        return None
    busy_axes = [
        axis
        for axis in axes
        if _axis_motion_busy(motion.get(axis, {}) if isinstance(motion, dict) else {})
    ]
    if not busy_axes:
        return None
    message = "；".join(f"{axis_display_name(axis)}正在运动，上一条命令未完成，未重复下发" for axis in busy_axes)
    push_event(f"manual motion rejected while axis busy: {action} - {message}", level="warn")
    return {
        "ok": True,
        "accepted": False,
        "dispatched": False,
        "action": action,
        "backend": motion_backend.name,
        "state": "busy",
        "busy_axes": busy_axes,
        "warning": message,
        "warnings": [message],
    }


def _run_scan_four_angles_action(action: str) -> dict[str, Any]:
    push_event("four-angle capture started")
    camera_status = camera_monitor.poll()
    if not bool(camera_status.get("rgb_live", False)) or not bool(camera_status.get("depth_live", False)):
        reason = str(camera_status.get("reason") or "RGB/Depth frame counters are not active")
        message = f"camera not ready; four-angle linkage was not started: {reason}"
        push_event(f"four-angle capture rejected: {message}", level="error")
        return {
            "ok": False,
            "action": action,
            "backend": motion_backend.name,
            "error": message,
            "camera_status": camera_status,
            "linkage_started": False,
        }
    try:
        motion_snapshot = motion_backend.snapshot()
    except Exception as exc:
        message = f"motion preflight unavailable; four-angle linkage was not started: {exc}"
        push_event(f"four-angle capture rejected: {message}", level="error")
        return {
            "ok": False,
            "action": action,
            "backend": motion_backend.name,
            "error": message,
            "linkage_started": False,
        }
    motion = motion_snapshot.get("motion", {}) if isinstance(motion_snapshot, dict) else {}
    blocked_axes: list[str] = []
    for axis in ("turntable", "height", "pan", "tilt"):
        state = motion.get(axis, {}) if isinstance(motion, dict) else {}
        if not isinstance(state, dict):
            blocked_axes.append(f"{axis}:status-unavailable")
            continue
        live_result_error = (
            not bool(state.get("result_historical", False))
            and (
                RtpaMotionBackend._rt_result_is_error(state.get("last_result", 0))
                or RtpaMotionBackend._rt_result_is_error(state.get("last_error", 0))
            )
        )
        if bool(state.get("moving", False) or state.get("homing", False)):
            blocked_axes.append(f"{axis}:moving")
        elif bool(state.get("fault", False)) or live_result_error:
            blocked_axes.append(f"{axis}:fault")
    safety = motion_snapshot.get("safety", {}) if isinstance(motion_snapshot, dict) else {}
    if isinstance(safety, dict) and bool(safety.get("emergency_stop", False)):
        blocked_axes.append("emergency-stop")
    if blocked_axes:
        message = (
            "motion preflight failed; clear live faults and wait for all axes to stop before scan: "
            + ", ".join(blocked_axes)
        )
        push_event(f"four-angle capture rejected: {message}", level="error")
        return {
            "ok": False,
            "action": action,
            "backend": motion_backend.name,
            "error": message,
            "linkage_started": False,
            "blocked_axes": blocked_axes,
        }
    restart_result: dict[str, Any]
    with _camera_process_lock:
        stop_camera_stream_for_capture()
        try:
            response = capture_service.scan_four_angles()
        finally:
            set_camera_stream_paused_for_capture(False)
            try:
                raw_restart_result = restart_camera_stream("four-angle capture finished", {})
                restart_result = raw_restart_result if isinstance(raw_restart_result, dict) else {
                    "ok": False,
                    "message": "camera restart returned an invalid result",
                }
            except Exception as exc:
                restart_result = {"ok": False, "message": str(exc)}
    response["action"] = action
    response["backend"] = motion_backend.name
    response["camera_restart"] = restart_result
    if not bool(restart_result.get("ok")):
        restart_message = str(restart_result.get("message") or "camera stream restart failed")
        recovery_error = f"camera stream recovery failed: {restart_message}"
        capture_error = str(response.get("error") or "")
        response["ok"] = False
        response["state"] = "error"
        response["camera_restart_failed"] = True
        response["camera_restart_error"] = restart_message
        response["error"] = f"{capture_error}; {recovery_error}" if capture_error else recovery_error
        capture_status_fn = getattr(capture_service, "status", None)
        try:
            current_capture = capture_status_fn() if callable(capture_status_fn) else {}
        except Exception:
            current_capture = {}
        capture_status = dict(current_capture) if isinstance(current_capture, dict) else {}
        capture_status.update({
            "busy": False,
            "state": "error",
            "step": "camera-restart-failed",
            "angle_deg": None,
            "session_dir": str(response.get("session_dir") or capture_status.get("session_dir") or ""),
            "error": response["error"],
            "camera_restart": restart_result,
        })
        response["capture"] = capture_status
        set_capture_state = getattr(capture_service, "_set_state", None)
        if callable(set_capture_state):
            state_updates = {
                key: capture_status[key]
                for key in ("busy", "state", "step", "angle_deg", "session_dir", "error", "camera_restart")
            }
            try:
                capture_lock = getattr(capture_service, "_lock", None)
                if capture_lock is None:
                    set_capture_state(**state_updates)
                else:
                    with capture_lock:
                        set_capture_state(**state_updates)
            except Exception as exc:
                push_event(f"capture status update failed after camera recovery failure: {exc}", level="warn")
        push_event(recovery_error, level="error")
    response_state = str(response.get("state") or "").strip().lower()
    measurement_unavailable = not response.get("camera_restart_failed") and (
        response_state in {"unavailable", "diagnostic_only"}
        or (
            response.get("ok") is True
            and response.get("final_result_available") is False
        )
    )
    if measurement_unavailable:
        data = measurement_cache.get(force=True)
        merge = response.get("merge") if isinstance(response.get("merge"), dict) else {}
        unavailable_reason = str(
            response.get("error")
            or response.get("final_result_reason")
            or merge.get("final_result_reason")
            or merge.get("reason")
            or merge.get("error")
            or "geometry measurement unavailable"
        )
        response["ok"] = False
        response["measurement"] = data
        response["measurement_available"] = False
        response["final_result_available"] = False
        response["state"] = "unavailable"
        response["error"] = unavailable_reason
        push_event(
            f"four-angle capture completed but measurement unavailable: {response['error']}",
            level="warn",
        )
        return response
    if response.get("ok") is False:
        push_event(f"four-angle capture failed: {response.get('error', 'unknown error')}", level="error")
        return response
    data = measurement_cache.get(force=True)
    response["measurement"] = data
    push_event("four-angle capture completed")
    return response


def _run_camera_reconnect_action() -> dict[str, Any]:
    capture = capture_service.status()
    if bool(capture.get("busy", False)):
        return {"ok": False, "action": "camera-reconnect", "backend": motion_backend.name, "error": "camera is owned by an active capture task"}
    set_camera_stream_paused_for_capture(False)
    restart_result = restart_camera_stream(
        "manual dashboard reconnect with dedicated USB port cycle",
        {"recovery_stage": "dedicated-port-cycle"},
    )
    if not isinstance(restart_result, dict):
        restart_result = {"ok": False, "message": "camera restart returned an invalid result"}
    restart_command_ok = bool(restart_result.get("ok", False))
    restart_message = str(restart_result.get("message") or "camera restart failed")
    deadline = monotonic_ms() + 30000
    status: dict[str, Any] = {}
    while monotonic_ms() <= deadline:
        status = camera_monitor.poll()
        if bool(status.get("rgb_live", False)) and bool(status.get("depth_live", False)):
            response = {"ok": True, "action": "camera-reconnect", "backend": motion_backend.name, "state": "completed", "restart": restart_result, "restart_command_ok": restart_command_ok, "camera_status": status}
            if restart_command_ok:
                push_event("manual camera reconnect confirmed: RGB/Depth frame counters active")
            else:
                warning = f"restart command reported failure but RGB/Depth recovered: {restart_message}"
                response["warnings"] = [warning]
                push_event(warning, level="warn")
            return response
        time.sleep(0.5)
    stream_reason = str(status.get("reason") or "RGB/Depth frame counters did not recover")
    reason = stream_reason if restart_command_ok else f"{restart_message}; {stream_reason}"
    push_event(f"manual camera reconnect verification failed: {reason}", level="error")
    return {"ok": False, "action": "camera-reconnect", "backend": motion_backend.name, "error": reason, "restart": restart_result, "camera_status": status}


def _finalize_home_payload(response: dict[str, Any]) -> dict[str, Any]:
    results = response.get("results", {}) if isinstance(response.get("results"), dict) else {}
    errors = [
        f"{axis}: {result.get('error', 'home failed')}"
        for axis, result in results.items()
        if isinstance(result, dict) and result.get("ok") is False
    ]
    warnings = [
        f"{axis}: {result.get('warning') or result.get('skipped')}"
        for axis, result in results.items()
        if isinstance(result, dict) and (result.get("warning") or result.get("skipped"))
    ]
    response["ok"] = not errors
    annotate_axis_payload(response, results, errors, warnings, "home")
    return response


def _wait_background_home_completion(response: dict[str, Any]) -> dict[str, Any]:
    results = response.get("results", {}) if isinstance(response.get("results"), dict) else {}
    pending = {
        axis
        for axis, result in results.items()
        if isinstance(result, dict) and result.get("ok") is True and result.get("state") == "pending"
    }
    if not pending:
        return _finalize_home_payload(response)

    deadline = monotonic_ms() + HEIGHT_HOME_BACKGROUND_CONFIRM_TIMEOUT_MS
    latest_snapshot: dict[str, Any] = {}
    last_details: dict[str, str] = {}

    def settle_height_target(item: dict[str, Any], actual: float | None = None) -> None:
        targets = getattr(motion_backend, "targets", None)
        if targets is not None and hasattr(targets, "height_mm"):
            fallback = float(getattr(targets, "height_mm", 0.0))
            value = item.get("rollback_actual", fallback) if actual is None else actual
            try:
                value_f = float(value)
            except (TypeError, ValueError):
                value_f = fallback
            if math.isfinite(value_f):
                targets.height_mm = clamp_value(value_f, HEIGHT_MIN_MM, HEIGHT_MAX_MM, fallback)
        if hasattr(motion_backend, "_height_home_pending"):
            motion_backend._height_home_pending = None

    while pending and monotonic_ms() <= deadline:
        try:
            latest_snapshot = motion_backend.snapshot()
        except Exception as exc:
            for axis in tuple(pending):
                item = dict(results.get(axis, {}))
                detail = f"home confirmation status failed: {exc}"
                item.update({"ok": False, "state": "failed", "mode": "home", "error": detail})
                results[axis] = item
                if axis == "height":
                    settle_height_target(item)
                pending.remove(axis)
            break
        motion = latest_snapshot.get("motion", {}) if isinstance(latest_snapshot, dict) else {}

        for axis in tuple(pending):
            state = motion.get(axis, {}) if isinstance(motion, dict) else {}
            item = dict(results.get(axis, {}))
            if axis == "height":
                command_ack_before = item.get("command_ack_before")
                if command_ack_before is None:
                    confirmation = "failed"
                    detail = "height home confirmation missing pre-command ACK"
                else:
                    confirmation, detail = RtpaMotionBackend._height_home_confirmation_state(
                        state if isinstance(state, dict) else {},
                        command_ack_before,
                    )
                last_details[axis] = detail
                if confirmation == "failed":
                    item.update({
                        "ok": False,
                        "state": "failed",
                        "mode": "home",
                        "actual": RtpaMotionBackend._height_actual_mm(state, item.get("rollback_actual", 0.0)),
                        "command_ack": state.get("command_ack") if isinstance(state, dict) else None,
                        "error": detail,
                    })
                    results[axis] = item
                    settle_height_target(item)
                    pending.remove(axis)
                    continue
                if confirmation == "completed":
                    actual = RtpaMotionBackend._height_actual_mm(state, 0.0)
                    for field in ("warning", "home_confirm", "zero_sync"):
                        item.pop(field, None)
                    item.update({
                        "ok": True,
                        "target": 0.0,
                        "actual": actual,
                        "mode": "home",
                        "state": "completed",
                        "zero_valid": True,
                        "command_ack": state.get("command_ack"),
                    })
                    results[axis] = item
                    settle_height_target(item, actual)
                    pending.remove(axis)
                continue

            moving = bool(state.get("moving", False) or state.get("homing", False))
            actual = float(state.get("actual", 0.0) or 0.0)
            tolerance = float(state.get("position_tolerance", 0.0) or 0.0)

            in_position = abs(actual) <= max(tolerance, 0.001)
            zero_ready = axis != "height" or bool(state.get("zero_valid", False))
            if not moving and zero_ready and in_position:
                results[axis] = {
                    "ok": True,
                    "target": 0.0,
                    "actual": actual,
                    "mode": "home",
                    "state": "completed",
                    "zero_valid": bool(state.get("zero_valid", False)) if axis == "height" else True,
                }
                pending.remove(axis)

        if pending:
            time.sleep(HEIGHT_HOME_BACKGROUND_POLL_MS / 1000.0)

    if pending:
        motion = latest_snapshot.get("motion", {}) if isinstance(latest_snapshot, dict) else {}
        for axis in pending:
            state = motion.get(axis, {}) if isinstance(motion, dict) else {}
            actual = float(state.get("actual", 0.0) or 0.0)
            item = dict(results.get(axis, {}))
            detail = (
                f"home confirmation timeout: actual={actual:.3f} moving={int(bool(state.get('moving', False)))} "
                f"homing={int(bool(state.get('homing', False)))} zero_valid={int(bool(state.get('zero_valid', False)))} "
                f"command_ack_before={item.get('command_ack_before')} command_ack={state.get('command_ack')} "
                f"last_result={state.get('last_result')} last_error={state.get('last_error')}; "
                f"{last_details.get(axis, 'confirmation pending')}"
            )
            item.update({"ok": False, "state": "failed", "mode": "home", "error": detail})
            results[axis] = item
            if axis == "height":
                settle_height_target(item)

    response["results"] = results
    if latest_snapshot:
        response["motion"] = latest_snapshot.get("motion", response.get("motion", {}))
    return _finalize_home_payload(response)


def _run_home_axes_action(action: str, axes: tuple[str, ...]) -> dict[str, Any]:
    home_axes = getattr(motion_backend, "home_axes", None)
    if isinstance(motion_backend, RtpaMotionBackend):
        response = motion_backend.home_axes(axes, emit_events=False)
        response = _wait_background_home_completion(response)
    else:
        response = home_axes(axes) if callable(home_axes) else motion_backend.apply_control(_apply_preset_control(action) or {})
    response["action"] = action
    response["backend"] = motion_backend.name
    return response


def _run_height_relative_action(action: str, delta_mm: float) -> dict[str, Any]:
    move_height_relative = getattr(motion_backend, "move_height_relative", None)
    if not callable(move_height_relative):
        response = motion_backend.apply_control(_apply_preset_control(action) or {})
        response["action"] = action
        response["backend"] = motion_backend.name
        return response

    response = move_height_relative(float(delta_mm))
    response["action"] = action
    response["backend"] = motion_backend.name
    return response


def _run_turntable_relative_action(action: str, delta_deg: float) -> dict[str, Any]:
    move_turntable_relative = getattr(motion_backend, "move_turntable_relative", None)
    if callable(move_turntable_relative):
        response = move_turntable_relative(delta_deg)
    else:
        current = motion_backend.snapshot().get("motion", {}).get("turntable", {}).get("actual", 0.0)
        target = normalize_turntable_angle_deg(float(current) + float(delta_deg))
        response = motion_backend.apply_control({"turntable": target})
    response["action"] = action
    response["backend"] = motion_backend.name
    return response


def _run_preset_control_action(
    action: str,
    control: dict[str, Any],
    backend: MotionBackend | None = None,
) -> dict[str, Any]:
    selected_backend = backend or motion_backend
    if isinstance(selected_backend, RtpaMotionBackend):
        response = selected_backend.apply_control(control, require_safe_snapshot=True)
    else:
        response = selected_backend.apply_control(control)
    response["action"] = action
    response["backend"] = selected_backend.name
    return response


def _attach_control_clamp_feedback(
    response: dict[str, Any],
    warnings: list[str],
    clamped_axes: dict[str, dict[str, float]],
) -> dict[str, Any]:
    if not warnings:
        return response
    response["clamped_axes"] = clamped_axes
    response["warnings"] = [*warnings, *response.get("warnings", [])]
    response.setdefault("warning", warnings[0])
    for warning in warnings:
        push_event(f"control clamped: {warning}", level="warn")
    return response


def _preflight_rtpa_control_safety(
    action: str,
    control: dict[str, Any],
    backend: MotionBackend | None = None,
    current_snapshot: dict[str, Any] | None = None,
) -> dict[str, Any] | None:
    selected_backend = backend or motion_backend
    if not isinstance(selected_backend, RtpaMotionBackend):
        return None

    backend = selected_backend
    requested_axes = {
        axis: axis in control
        for axis in ("turntable", "height", "pan", "tilt")
    }
    with backend._lock:
        targets = backend._apply_targets(control)
        try:
            safety_snapshot = current_snapshot if current_snapshot is not None else backend.snapshot()
            current_motion = safety_snapshot.get("motion", {})
        except Exception:
            current_motion = {}
        block_reasons = backend._low_height_manual_block_reasons(
            targets,
            current_motion,
            requested_axes,
        )

    results = {
        axis: {"ok": False, "state": "blocked", "error": block_reasons[axis]}
        for axis, requested in requested_axes.items()
        if requested and axis in block_reasons
    }
    if not results:
        return None

    errors = [f"{axis}: {result['error']}" for axis, result in results.items()]
    message = format_axis_messages(errors)
    push_event(f"{action} blocked before hardware dispatch: {message}", level="warn")
    return {
        "ok": False,
        "state": "blocked",
        "action": action,
        "backend": backend.name,
        "control": dict(control),
        "results": results,
        "motion": current_motion,
        "failed_axes": list(results),
        "error": message,
        "errors": errors,
    }


def _run_dynamic_preset_control_action(action: str, backend: MotionBackend) -> dict[str, Any]:
    blocked = _reject_if_linkage_busy(action, backend=backend, require_available=True)
    if blocked is not None:
        return blocked
    clamp_warnings: list[str] = []
    clamped_axes: dict[str, dict[str, float]] = {}
    preset = _apply_preset_control(
        action,
        backend=backend,
        warnings=clamp_warnings,
        clamped_axes=clamped_axes,
    )
    if preset is None:
        return {
            "ok": False,
            "action": action,
            "backend": backend.name,
            "error": f"unknown action: {action}",
        }
    control = normalize_control_payload(preset)

    def dispatch_after_final_arbitration() -> dict[str, Any]:
        final_linkage_block = _reject_if_linkage_busy(
            action,
            backend=backend,
            require_available=True,
        )
        if final_linkage_block is not None:
            return final_linkage_block
        try:
            final_snapshot = backend.snapshot()
            final_motion = final_snapshot.get("motion", {})
            if not isinstance(final_motion, dict) or any(
                not isinstance(final_motion.get(axis), dict) or "actual" not in final_motion[axis]
                for axis in ("height", "pan", "tilt")
            ):
                raise RuntimeError("motion axes missing from snapshot")
            if (
                isinstance(backend, RtpaMotionBackend)
                and final_snapshot.get("rtthread", {}).get("gimbal_abi") != "live"
            ):
                raise RuntimeError("RT gimbal feedback status is unavailable")
        except Exception as exc:
            message = f"运动状态不可用，安全仲裁失败: {exc}"
            requested_axes = [axis for axis in ("pan", "tilt") if axis in control]
            return {
                "ok": False,
                "state": "blocked",
                "action": action,
                "backend": backend.name,
                "control": dict(control),
                "results": {
                    axis: {"ok": False, "state": "blocked", "error": message}
                    for axis in requested_axes
                },
                "failed_axes": requested_axes,
                "error": message,
                "errors": [message],
            }
        safety_rejection = _preflight_rtpa_control_safety(
            action,
            control,
            backend,
            current_snapshot=final_snapshot,
        )
        if safety_rejection is not None:
            return safety_rejection
        return _run_preset_control_action(action, control, backend)

    if isinstance(backend, RtpaMotionBackend):
        with backend._linkage_start_command_lock():
            response = dispatch_after_final_arbitration()
    else:
        response = dispatch_after_final_arbitration()
    return _attach_control_clamp_feedback(response, clamp_warnings, clamped_axes)


def _valid_dynamic_preset_action(action: str) -> bool:
    prefix = "gimbal-" if action.startswith("gimbal-") else "tilt-" if action.startswith("tilt-") else ""
    if not prefix:
        return False
    try:
        delta = float(action[len(prefix):])
    except ValueError:
        return False
    return math.isfinite(delta)


def _height_relative_action_label(delta_mm: float) -> str:
    direction = "上升" if delta_mm >= 0 else "下降"
    amount = abs(float(delta_mm))
    amount_text = f"{amount:g}"
    return f"高度{direction}{amount_text}mm"


def _turntable_relative_action_label(delta_deg: float) -> str:
    sign = "+" if delta_deg >= 0 else "-"
    amount = abs(float(delta_deg))
    amount_text = f"{amount:g}"
    return f"turntable {sign}{amount_text}deg"


def handle_action(payload: dict[str, Any]) -> dict[str, Any]:
    action = str(payload.get("action", "unknown"))
    control = payload.get("control")
    if not isinstance(control, dict):
        control = {}

    if action.startswith(("gimbal-", "tilt-")):
        backend = motion_backend
        if not _valid_dynamic_preset_action(action):
            return {
                "ok": False,
                "action": action,
                "backend": backend.name,
                "state": "failed",
                "error": f"invalid preset action: {action}",
            }
        axis_label = "云台 Pan" if action.startswith("gimbal-") else "云台 Tilt"
        return background_action_runner.start(
            action,
            axis_label,
            lambda backend=backend: _run_dynamic_preset_control_action(action, backend),
        )

    ensure_motion_backend_live("action")

    if action == "events-clear":
        event_log.clear()
        return {"ok": True, "action": action, "events": [], "backend": motion_backend.name}

    if action == "measure-refresh":
        data = measurement_cache.get(force=True)
        push_event("measurement refreshed")
        return {"ok": True, "action": action, "measurement": data, "backend": motion_backend.name}

    if action == "linkage-abort":
        abort_linkage = getattr(motion_backend, "abort_linkage", None)
        if not callable(abort_linkage):
            message = "RT linkage abort backend unavailable"
            push_event(f"linkage abort rejected: {message}", level="error")
            return {"ok": False, "action": action, "backend": motion_backend.name, "errors": [message]}
        response = abort_linkage()
        response["action"] = action
        response["backend"] = motion_backend.name
        push_event("RT linkage abort requested", level="warn")
        return response

    background_busy = background_action_runner.busy_response(action)
    if background_busy is not None:
        return background_busy

    blocked = _reject_if_linkage_busy(action)
    if blocked is not None:
        return blocked

    if action == "errors-clear":
        blocked = _reject_if_motion_axes_busy(action, ("turntable", "height", "pan", "tilt"))
        if blocked is not None:
            return blocked
        clear_errors = getattr(motion_backend, "clear_errors", None)
        if not callable(clear_errors):
            return {"ok": False, "action": action, "backend": motion_backend.name, "error": "motion error-clear backend unavailable"}
        response = clear_errors()
        response["action"] = action
        response["backend"] = motion_backend.name
        push_event("hardware error clear completed with failures" if response.get("ok") is False else "hardware latched errors cleared", level="error" if response.get("ok") is False else "info")
        return response
    if action == "camera-reconnect":
        capture_status = capture_service.status()
        if bool(capture_status.get("busy", False)):
            return {"ok": False, "action": action, "backend": motion_backend.name, "error": "camera is owned by an active capture task"}
        return background_action_runner.start(action, "重新连接摄像头", _run_camera_reconnect_action)

    if action == "scan-4":
        return background_action_runner.start(
            action,
            "四角度采集",
            lambda: _run_scan_four_angles_action(action),
        )

    if action == "merge-ply":
        response = capture_service.merge_current_session()
        response["action"] = action
        response["backend"] = motion_backend.name
        if response.get("ok") is False:
            push_event(f"point cloud merge failed: {response.get('error', 'unknown error')}", level="error")
            return response
        data = measurement_cache.get(force=True)
        response["measurement"] = data
        push_event("point cloud merged")
        return response

    blocked = _reject_if_motion_axes_busy(action, _motion_busy_axes_for_action(action, control))
    if blocked is not None:
        return blocked

    if action == "apply-control":
        clamp_warnings: list[str] = []
        clamped_axes: dict[str, dict[str, float]] = {}
        control = normalize_control_payload(
            control,
            warnings=clamp_warnings,
            clamped_axes=clamped_axes,
        )
        safety_rejection = _preflight_rtpa_control_safety(action, control)
        if safety_rejection is not None:
            return _attach_control_clamp_feedback(
                safety_rejection,
                clamp_warnings,
                clamped_axes,
            )
        response = motion_backend.apply_control(control)
        response["action"] = action
        return _attach_control_clamp_feedback(response, clamp_warnings, clamped_axes)

    if action == "home":
        return background_action_runner.start(
            action,
            "全轴回零",
            lambda: _run_home_axes_action(action, ("turntable", "height", "pan", "tilt")),
        )

    if action == "height-home":
        return background_action_runner.start(
            action,
            "高度回零",
            lambda: _run_home_axes_action(action, ("height",)),
        )

    if action == "turntable-zero":
        home_axes = getattr(motion_backend, "home_axes", None)
        if callable(home_axes):
            response = home_axes(("turntable",))
        else:
            targets = getattr(motion_backend, "targets", None)
            if targets is not None and hasattr(targets, "turntable_deg"):
                targets.turntable_deg = 0.0
            response = {
                "ok": True,
                "backend": motion_backend.name,
                "results": {"turntable": {"ok": True, "mode": "software-zero"}},
            }
        response["action"] = action
        return response

    if action in HEIGHT_RELATIVE_ACTIONS:
        delta_mm = HEIGHT_RELATIVE_ACTIONS[action]
        return background_action_runner.start(
            action,
            _height_relative_action_label(delta_mm),
            lambda: _run_height_relative_action(action, delta_mm),
        )

    preset = _apply_preset_control(action)
    if preset is not None:
        if "turntable_relative" in preset:
            move_turntable_relative = getattr(motion_backend, "move_turntable_relative", None)
            if not callable(move_turntable_relative):
                message = "turntable relative move backend unavailable"
                push_event(f"control rejected: {message}", level="error")
                return {"ok": False, "action": action, "errors": [message], "backend": motion_backend.name}
            delta_deg = clamp_value(
                preset.get("turntable_relative"),
                TURNTABLE_RELATIVE_MIN_DEG,
                TURNTABLE_RELATIVE_MAX_DEG,
                0.0,
            )
            return background_action_runner.start(
                action,
                _turntable_relative_action_label(delta_deg),
                lambda: _run_turntable_relative_action(action, delta_deg),
            )
        preset = normalize_control_payload(preset)
        response = motion_backend.apply_control(preset)
        response["action"] = action
        return response

    message = f"unknown action: {action}"
    push_event(message, level="warn")
    return {"ok": False, "action": action, "mode": motion_backend.name, "error": message, "errors": [message]}


def normalize_msh_command(value: Any) -> str:
    command = str(value or "").strip()
    command = command.replace("\r", "").replace("\n", "")
    return command


def msh_requires_confirmation(command: str) -> bool:
    parts = command.strip().split()
    if not parts:
        return False
    name = parts[0]
    if name in MSH_READONLY_COMMANDS:
        return False
    if name in MSH_MUTATING_COMMANDS:
        return True
    return not any(name.startswith(prefix) for prefix in MSH_READONLY_PREFIXES)


def msh_allowed_while_linkage_busy(command: str) -> bool:
    parts = command.strip().split()
    if not parts:
        return False
    name = parts[0]
    if name in MSH_READONLY_COMMANDS or name in MSH_LINKAGE_STOP_ABORT_COMMANDS:
        return True
    if name == "rtpa_stepper" and len(parts) >= 2 and parts[1] in {"status", "stop"}:
        return True
    return any(name.startswith(prefix) for prefix in MSH_READONLY_PREFIXES)


def cleanup_msh_confirmations(now_ms: int) -> None:
    expired = [
        token
        for token, item in msh_confirmations.items()
        if int(item.get("expires_ms", 0)) <= now_ms
    ]
    for token in expired:
        msh_confirmations.pop(token, None)


def issue_msh_confirmation(command: str) -> str:
    now_ms = monotonic_ms()
    token = secrets.token_urlsafe(18)
    with msh_confirmation_lock:
        cleanup_msh_confirmations(now_ms)
        msh_confirmations[token] = {
            "command": command,
            "expires_ms": now_ms + RTPA_MSH_CONFIRM_TTL_MS,
        }
    return token


def consume_msh_confirmation(command: str, token: Any) -> bool:
    token_text = str(token or "").strip()
    if not token_text:
        return False

    now_ms = monotonic_ms()
    with msh_confirmation_lock:
        cleanup_msh_confirmations(now_ms)
        item = msh_confirmations.pop(token_text, None)
    return bool(item and item.get("command") == command)


def clamp_msh_timeout(value: Any) -> int:
    try:
        timeout = int(value)
    except (TypeError, ValueError):
        timeout = RTPA_MSH_TIMEOUT_DEFAULT_MS
    return int(clamp_value(timeout, RTPA_MSH_TIMEOUT_MIN_MS, RTPA_MSH_TIMEOUT_MAX_MS, RTPA_MSH_TIMEOUT_DEFAULT_MS))


def handle_msh(payload: dict[str, Any]) -> dict[str, Any]:
    ensure_motion_backend_live("msh")
    command = normalize_msh_command(payload.get("command"))
    timeout_ms = clamp_msh_timeout(payload.get("timeout_ms"))
    confirm_token = payload.get("confirm_token")

    if not command:
        return {"ok": False, "error": "empty command", "requires_confirmation": False}
    if len(command.encode("utf-8")) >= RTPA_MSH_CMD_MAX:
        return {
            "ok": False,
            "error": f"command too long; max {RTPA_MSH_CMD_MAX - 1} bytes",
            "requires_confirmation": False,
            "command": command,
        }

    allowed_while_motion_busy = msh_allowed_while_linkage_busy(command)
    if not allowed_while_motion_busy:
        background_busy = background_action_runner.busy_response("msh")
        if background_busy is not None:
            message = "自动任务运行中，MSH 运动命令已阻断；仅允许 STOP、ABORT、状态和只读诊断命令"
            push_event(f"msh motion rejected during background action: {command}", level="warn")
            return {
                "ok": False,
                "state": "busy",
                "error": message,
                "warning": message,
                "warnings": [message],
                "requires_confirmation": False,
                "command": command,
                "background_action": background_busy,
            }

        linkage = _read_linkage_status()
        if _linkage_is_busy(linkage):
            message = "联动任务运行中，MSH 运动命令已阻断；仅允许 STOP、ABORT、状态和只读诊断命令"
            push_event(f"msh motion rejected during linkage: {command}", level="warn")
            return {
                "ok": False,
                "state": "busy",
                "error": message,
                "warning": message,
                "warnings": [message],
                "requires_confirmation": False,
                "command": command,
                "linkage": linkage,
            }

    requires_confirmation = msh_requires_confirmation(command)
    if requires_confirmation and not consume_msh_confirmation(command, confirm_token):
        return {
            "ok": False,
            "error": "confirmation required before executing this MSH command",
            "requires_confirmation": True,
            "command": command,
            "confirm_token": issue_msh_confirmation(command),
            "confirm_ttl_ms": RTPA_MSH_CONFIRM_TTL_MS,
        }

    try:
        result = motion_backend.msh_exec(command, timeout_ms=timeout_ms)
    except Exception as exc:
        error_message = str(exc)
        if getattr(exc, "code", None) == -110:
            error_message = "MSH request timed out; RT-Thread command may still be running"
        push_event(f"msh failed: {command} - {exc}", level="error")
        return {
            "ok": False,
            "error": error_message,
            "requires_confirmation": requires_confirmation,
            "command": command,
            "timeout_ms": timeout_ms,
        }

    result.setdefault("command", command)
    result.setdefault("timeout_ms", timeout_ms)
    result["requires_confirmation"] = requires_confirmation
    level = "info" if result.get("ok") else "error"
    push_event(f"msh {command}: {'ok' if result.get('ok') else 'failed'}", level=level)
    return result


def content_type_for(path: Path) -> str:
    suffix = path.suffix.lower()
    return {
        ".html": "text/html; charset=utf-8",
        ".css": "text/css; charset=utf-8",
        ".js": "application/javascript; charset=utf-8",
        ".png": "image/png",
        ".jpg": "image/jpeg",
        ".jpeg": "image/jpeg",
        ".svg": "image/svg+xml",
    }.get(suffix, "application/octet-stream")


def media_info(path: Path, url: str) -> dict[str, Any]:
    try:
        stat = path.stat()
    except OSError:
        stat = None
    age_s = round(time.time() - stat.st_mtime, 1) if stat else None
    fresh = bool(stat) and age_s is not None and age_s <= VISION_STATIC_MAX_AGE_S
    return {
        "url": url,
        "exists": bool(stat),
        "fresh": fresh,
        "stale": bool(stat) and not fresh,
        "age_s": age_s,
        "mtime": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(stat.st_mtime)) if stat else "",
        "size_bytes": stat.st_size if stat else 0,
    }


_vision_roi_cache: dict[str, Any] = {"key": None, "roi": None}


def _apply_vision_roi_calibration(roi: dict[str, Any]) -> dict[str, Any]:
    calibrated = dict(roi)
    calibration = {
        "offset_x_px": int(VISION_ROI_OFFSET_X_PX),
        "offset_y_px": int(VISION_ROI_OFFSET_Y_PX),
        "expand_px": int(VISION_ROI_EXPAND_PX),
    }
    calibrated["calibration"] = calibration
    if not calibrated.get("visible"):
        return calibrated

    try:
        image_width = max(0, int(calibrated.get("image_width", 0)))
        image_height = max(0, int(calibrated.get("image_height", 0)))
        width = max(1, int(calibrated.get("w", 0)))
        height = max(1, int(calibrated.get("h", 0)))
        x = int(calibrated.get("x", 0)) + calibration["offset_x_px"] - calibration["expand_px"]
        y = int(calibrated.get("y", 0)) + calibration["offset_y_px"] - calibration["expand_px"]
    except (TypeError, ValueError):
        return calibrated
    if image_width <= 0 or image_height <= 0:
        return calibrated

    expanded_width = width + (2 * calibration["expand_px"])
    expanded_height = height + (2 * calibration["expand_px"])
    x = max(0, min(image_width - 1, x))
    y = max(0, min(image_height - 1, y))
    calibrated.update(
        {
            "x": x,
            "y": y,
            "w": max(1, min(expanded_width, image_width - x)),
            "h": max(1, min(expanded_height, image_height - y)),
        }
    )
    return calibrated


def _cache_vision_roi(cache_key: object, roi: dict[str, Any], live_source: str = "") -> dict[str, Any]:
    roi = dict(roi)
    previous = _vision_roi_cache.get("roi")
    if (
        live_source
        and _vision_roi_cache.get("live_source") == live_source
        and isinstance(previous, dict)
        and previous.get("visible")
        and roi.get("visible")
    ):
        try:
            previous_center = (
                float(previous["disk_center_x_px"]),
                float(previous["disk_center_y_px"]),
            )
            current_center = (
                float(roi["disk_center_x_px"]),
                float(roi["disk_center_y_px"]),
            )
            previous_diameter = float(previous["disk_diameter_px"])
            center_jump = math.hypot(
                current_center[0] - previous_center[0],
                current_center[1] - previous_center[1],
            )
        except (KeyError, TypeError, ValueError):
            center_jump = math.inf
            previous_diameter = 0.0
        if center_jump <= max(80.0, previous_diameter * 0.65):
            alpha = 0.35
            for key in (
                "x", "y", "w", "h",
                "disk_center_x_px", "disk_center_y_px", "disk_diameter_px",
            ):
                try:
                    value = (1.0 - alpha) * float(previous[key]) + alpha * float(roi[key])
                except (KeyError, TypeError, ValueError):
                    continue
                roi[key] = int(round(value)) if key in {"x", "y", "w", "h"} else round(value, 2)
    roi = _apply_vision_roi_calibration(roi)
    _vision_roi_cache.update(
        {
            "key": cache_key,
            "roi": dict(roi),
            "cached_at_ms": monotonic_ms(),
            "live_source": live_source,
        }
    )
    return dict(roi)


def _recent_live_vision_roi(live_source: str) -> dict[str, Any] | None:
    roi = _vision_roi_cache.get("roi")
    if not isinstance(roi, dict):
        return None
    cached_at = int(_vision_roi_cache.get("cached_at_ms", 0) or 0)
    if cached_at <= 0 or (monotonic_ms() - cached_at) > VISION_ROI_LIVE_CACHE_MS:
        return None
    key = _vision_roi_cache.get("key")
    key_source = key[0] if isinstance(key, tuple) and key else ""
    if _vision_roi_cache.get("live_source") == live_source or key_source == live_source:
        return dict(roi)
    return None


def _empty_vision_roi(reason: str = "") -> dict[str, Any]:
    return {
        "visible": False,
        "source": "depth-preview",
        "reason": reason,
        "x": 0,
        "y": 0,
        "w": 0,
        "h": 0,
        "image_width": 0,
        "image_height": 0,
        "confidence": 0.0,
        "updated_at": now_text(),
    }


def _project_turntable_cylinder_roi(
    roi: dict[str, Any],
    motion: dict[str, Any],
) -> dict[str, Any]:
    """Project the calibrated finite 3D turntable cylinder into the RGB frame."""
    if not roi.get("visible"):
        return roi
    try:
        calibration = json.loads((XTion_DIR / "turntable_roi.json").read_text(encoding="utf-8"))
        axis = calibration["axis"]
        pose = calibration["pose"]
        limits = calibration["pose_tolerance"]
        volume = calibration["roi"]
        point = tuple(float(value) for value in axis["point_mm"])
        direction = tuple(float(value) for value in axis["direction"])
        radius = float(volume["radius_mm"]) - float(volume.get("edge_margin_mm", 0.0))
        top_height = float(volume["max_height_mm"])
        actual_height = float(motion["height"]["actual"])
        actual_pan = float(motion["pan"]["actual"])
        actual_tilt = float(motion["tilt"]["actual"])
    except (KeyError, TypeError, ValueError, OSError, json.JSONDecodeError) as exc:
        projected = dict(roi)
        projected["projection"] = {"available": False, "reason": f"calibration_unavailable:{exc}"}
        return projected

    pose_errors = {
        "height_mm": abs(actual_height - float(pose["height_mm"])),
        "pan_deg": abs(((actual_pan - float(pose["pan_deg"]) + 180.0) % 360.0) - 180.0),
        "tilt_deg": abs(((actual_tilt - float(pose["tilt_deg"]) + 180.0) % 360.0) - 180.0),
    }
    capture_pose_valid = not any(
        pose_errors[key] > float(limits[key]) + 1e-9 for key in pose_errors
    )

    def rotate_x(vector: tuple[float, float, float], angle_deg: float) -> tuple[float, float, float]:
        angle = math.radians(angle_deg)
        cosine = math.cos(angle)
        sine = math.sin(angle)
        return (
            vector[0],
            vector[1] * cosine - vector[2] * sine,
            vector[1] * sine + vector[2] * cosine,
        )

    def rotate_y(vector: tuple[float, float, float], angle_deg: float) -> tuple[float, float, float]:
        angle = math.radians(angle_deg)
        cosine = math.cos(angle)
        sine = math.sin(angle)
        return (
            vector[0] * cosine + vector[2] * sine,
            vector[1],
            -vector[0] * sine + vector[2] * cosine,
        )

    direction = rotate_x(direction, actual_tilt - float(pose["tilt_deg"]))
    direction = rotate_y(direction, -(actual_pan - float(pose["pan_deg"])))

    norm = math.sqrt(sum(value * value for value in direction))
    if norm <= 1e-9 or radius <= 0.0:
        projected = dict(roi)
        projected["visible"] = False
        projected["reason"] = "invalid_cylinder_calibration"
        return projected
    axis_unit = tuple(value / norm for value in direction)
    reference = (0.0, 0.0, 1.0)
    radial_a = (
        axis_unit[1] * reference[2] - axis_unit[2] * reference[1],
        axis_unit[2] * reference[0] - axis_unit[0] * reference[2],
        axis_unit[0] * reference[1] - axis_unit[1] * reference[0],
    )
    radial_norm = math.sqrt(sum(value * value for value in radial_a))
    if radial_norm <= 1e-6:
        radial_a = (1.0, 0.0, 0.0)
    else:
        radial_a = tuple(value / radial_norm for value in radial_a)
    radial_b = (
        axis_unit[1] * radial_a[2] - axis_unit[2] * radial_a[1],
        axis_unit[2] * radial_a[0] - axis_unit[0] * radial_a[2],
        axis_unit[0] * radial_a[1] - axis_unit[1] * radial_a[0],
    )

    image_width = int(roi.get("image_width") or 640)
    image_height = int(roi.get("image_height") or 480)
    fx = 570.3422 * image_width / 640.0
    fy = 570.3422 * image_height / 480.0
    cx = image_width / 2.0
    cy = image_height / 2.0

    def project_ring(height_mm: float) -> list[list[float]]:
        center = tuple(point[i] + axis_unit[i] * height_mm for i in range(3))
        result: list[list[float]] = []
        for index in range(48):
            angle = math.tau * index / 48.0
            world = tuple(
                center[i]
                + radius * math.cos(angle) * radial_a[i]
                + radius * math.sin(angle) * radial_b[i]
                for i in range(3)
            )
            if world[2] <= 1e-6:
                continue
            result.append([cx + fx * world[0] / world[2], cy - fy * world[1] / world[2]])
        return result

    base_ring = project_ring(0.0)
    top_ring = project_ring(top_height)
    if len(base_ring) < 8 or len(top_ring) < 8:
        projected = dict(roi)
        projected["visible"] = False
        projected["reason"] = "cylinder_projection_behind_camera"
        return projected

    tracking_mode = "pose-adjusted-calibration"
    try:
        target_center = (
            float(roi["disk_center_x_px"]),
            float(roi["disk_center_y_px"]),
        )
        target_diameter = float(roi["disk_diameter_px"])
    except (KeyError, TypeError, ValueError):
        target_center = None
        target_diameter = 0.0

    if target_center is not None and target_diameter > 1.0:
        raw_min_x = min(value[0] for value in base_ring)
        raw_max_x = max(value[0] for value in base_ring)
        raw_center = (
            sum(value[0] for value in base_ring) / len(base_ring),
            sum(value[1] for value in base_ring) / len(base_ring),
        )
        scale = target_diameter / max(1e-6, raw_max_x - raw_min_x)

        def align_ring(values: list[list[float]]) -> list[list[float]]:
            return [
                [
                    round(target_center[0] + (value[0] - raw_center[0]) * scale, 2),
                    round(target_center[1] + (value[1] - raw_center[1]) * scale, 2),
                ]
                for value in values
            ]

        aligned_base = align_ring(base_ring)
        aligned_top = align_ring(top_ring)
        tracking_mode = "live-disk-uniform-scale"
    else:
        aligned_base = [[round(value[0], 2), round(value[1], 2)] for value in base_ring]
        aligned_top = [[round(value[0], 2), round(value[1], 2)] for value in top_ring]
    base_center = [
        round(sum(value[0] for value in aligned_base) / len(aligned_base), 2),
        round(sum(value[1] for value in aligned_base) / len(aligned_base), 2),
    ]
    top_center = [
        round(sum(value[0] for value in aligned_top) / len(aligned_top), 2),
        round(sum(value[1] for value in aligned_top) / len(aligned_top), 2),
    ]
    projected = dict(roi)
    projected["source"] = "calibrated-3d-cylinder"
    projected["projection"] = {
        "available": True,
        "coordinate_frame": "image_pixels",
        "source_coordinate_frame": "openni_depth_camera_world_mm",
        "image_width": image_width,
        "image_height": image_height,
        "base_ring": aligned_base,
        "top_ring": aligned_top,
        "base_center": base_center,
        "top_center": top_center,
        "pose_error": {key: round(value, 4) for key, value in pose_errors.items()},
        "pose_tolerance": {key: float(limits[key]) for key in pose_errors},
        "capture_pose_valid": capture_pose_valid,
        "tracking_mode": tracking_mode,
        "radius_mm": radius,
        "height_mm": top_height,
    }
    return projected


def _estimate_turntable_roi_from_rgb_image(image: Any, cache_key: object, source: str) -> dict[str, Any]:
    original_width, original_height = image.size
    width, height = original_width, original_height
    scale_x = 1.0
    scale_y = 1.0
    if width > VISION_ROI_RGB_SCAN_MAX_WIDTH and hasattr(image, "resize"):
        scan_width = max(1, VISION_ROI_RGB_SCAN_MAX_WIDTH)
        scan_height = max(1, int(round(height * scan_width / width)))
        image = image.resize((scan_width, scan_height))
        width, height = image.size
        scale_x = original_width / max(1, width)
        scale_y = original_height / max(1, height)
    pixels = image.tobytes()
    total = width * height
    expected_len = total * 3
    if len(pixels) < expected_len:
        roi = _empty_vision_roi("rgb image data incomplete")
        return _cache_vision_roi(cache_key, roi, source if source.startswith("live-") else "")

    visited = bytearray(total)
    best: tuple[float, int, int, int, int, int, float, float, float] | None = None

    def is_dark(idx: int) -> bool:
        off = idx * 3
        r = pixels[off]
        g = pixels[off + 1]
        b = pixels[off + 2]
        luma = (30 * r + 59 * g + 11 * b) // 100
        chroma = max(r, g, b) - min(r, g, b)
        return luma <= VISION_TURNTABLE_DARK_MAX and chroma <= VISION_TURNTABLE_CHROMA_MAX

    for start in range(total):
        if visited[start]:
            continue
        if not is_dark(start):
            visited[start] = 1
            continue

        stack = [start]
        visited[start] = 1
        count = 0
        min_x = width
        min_y = height
        max_x = 0
        max_y = 0
        sum_x = 0
        sum_y = 0
        row_min = [width] * height
        row_max = [-1] * height
        row_count = [0] * height

        while stack:
            idx = stack.pop()
            count += 1
            x = idx % width
            y = idx // width
            sum_x += x
            sum_y += y
            row_count[y] += 1
            if x < row_min[y]:
                row_min[y] = x
            if x > row_max[y]:
                row_max[y] = x
            if x < min_x:
                min_x = x
            if y < min_y:
                min_y = y
            if x > max_x:
                max_x = x
            if y > max_y:
                max_y = y

            if x > 0:
                nxt = idx - 1
                if not visited[nxt]:
                    visited[nxt] = 1
                    if is_dark(nxt):
                        stack.append(nxt)
            if x + 1 < width:
                nxt = idx + 1
                if not visited[nxt]:
                    visited[nxt] = 1
                    if is_dark(nxt):
                        stack.append(nxt)
            if y > 0:
                nxt = idx - width
                if not visited[nxt]:
                    visited[nxt] = 1
                    if is_dark(nxt):
                        stack.append(nxt)
            if y + 1 < height:
                nxt = idx + width
                if not visited[nxt]:
                    visited[nxt] = 1
                    if is_dark(nxt):
                        stack.append(nxt)

        if count < max(VISION_ROI_MIN_PIXELS, 1500):
            continue
        max_span = max((row_max[y] - row_min[y] + 1 for y in range(height)), default=0)
        broad_rows = [
            y for y in range(height)
            if row_max[y] >= row_min[y]
            and (row_max[y] - row_min[y] + 1) >= max_span * 0.55
        ]
        if not broad_rows:
            continue
        peak_rows = [
            y for y in broad_rows
            if (row_max[y] - row_min[y] + 1) >= max_span * 0.98
        ]
        shape_min_y = min(broad_rows)
        shape_max_y = max(broad_rows)
        shape_min_x = min(row_min[y] for y in broad_rows)
        shape_max_x = max(row_max[y] for y in broad_rows)
        box_w = shape_max_x - shape_min_x + 1
        box_h = shape_max_y - shape_min_y + 1
        shape_count = sum(row_count[y] for y in broad_rows)
        if box_w < width * 0.16 or box_h < height * 0.16:
            continue
        if box_w > width * 0.75 or box_h > height * 0.9:
            continue
        if shape_min_x <= 2 or shape_min_y <= 2 or shape_max_x >= width - 3:
            continue

        fill = shape_count / max(1, box_w * box_h)
        roundness = min(box_w, box_h) / max(box_w, box_h)
        if fill < 0.35 or roundness < 0.62:
            continue

        score = shape_count * fill * roundness
        center_x = (
            min(row_min[y] for y in peak_rows)
            + max(row_max[y] for y in peak_rows)
        ) / 2.0
        center_y = sum(peak_rows) / len(peak_rows)
        diameter = float(box_w)
        if best is None or score > best[0]:
            best = (
                score, shape_min_x, shape_min_y, shape_max_x, shape_max_y,
                shape_count, center_x, center_y, diameter,
            )

    if best is None:
        roi = _empty_vision_roi("turntable disk not found")
    else:
        score, min_x, min_y, max_x, max_y, count, center_x, center_y, diameter = best
        box_w = max_x - min_x + 1
        box_h = max_y - min_y + 1
        diameter = max(float(box_w), diameter)
        pad = max(12, int(round(diameter * 0.07)))
        radius = diameter / 2.0
        roi_x = max(0, int(round(center_x - radius - pad)))
        roi_y = max(0, int(round(center_y - radius - pad)))
        roi_w = min(width - roi_x, int(round(diameter + pad * 2)))
        roi_h = min(height - roi_y, int(round(diameter + pad * 2)))
        roi = {
            "visible": True,
            "source": source,
            "reason": "",
            "x": max(0, int(round(roi_x * scale_x))),
            "y": max(0, int(round(roi_y * scale_y))),
            "w": min(original_width, int(round(roi_w * scale_x))),
            "h": min(original_height, int(round(roi_h * scale_y))),
            "image_width": original_width,
            "image_height": original_height,
            "confidence": round(min(1.0, score / 50000.0), 3),
            "disk_center_x_px": round(center_x * scale_x, 2),
            "disk_center_y_px": round(center_y * scale_y, 2),
            "disk_diameter_px": round(diameter * scale_x, 2),
            "updated_at": now_text(),
        }

    return _cache_vision_roi(cache_key, roi, source if source.startswith("live-") else "")


def _estimate_depth_roi_from_image(image: Any, cache_key: object, source: str) -> dict[str, Any]:
    width, height = image.size
    pixels = image.tobytes()
    total = width * height
    visited = bytearray(total)
    best: tuple[int, int, int, int, int] | None = None

    for start, value in enumerate(pixels):
        if visited[start] or value > VISION_ROI_FOREGROUND_MAX:
            continue
        stack = [start]
        visited[start] = 1
        count = 0
        min_x = width
        min_y = height
        max_x = 0
        max_y = 0

        while stack:
            idx = stack.pop()
            count += 1
            x = idx % width
            y = idx // width
            if x < min_x:
                min_x = x
            if y < min_y:
                min_y = y
            if x > max_x:
                max_x = x
            if y > max_y:
                max_y = y

            if x > 0:
                nxt = idx - 1
                if not visited[nxt] and pixels[nxt] <= VISION_ROI_FOREGROUND_MAX:
                    visited[nxt] = 1
                    stack.append(nxt)
            if x + 1 < width:
                nxt = idx + 1
                if not visited[nxt] and pixels[nxt] <= VISION_ROI_FOREGROUND_MAX:
                    visited[nxt] = 1
                    stack.append(nxt)
            if y > 0:
                nxt = idx - width
                if not visited[nxt] and pixels[nxt] <= VISION_ROI_FOREGROUND_MAX:
                    visited[nxt] = 1
                    stack.append(nxt)
            if y + 1 < height:
                nxt = idx + width
                if not visited[nxt] and pixels[nxt] <= VISION_ROI_FOREGROUND_MAX:
                    visited[nxt] = 1
                    stack.append(nxt)

        box_w = max_x - min_x + 1
        box_h = max_y - min_y + 1
        if count < VISION_ROI_MIN_PIXELS or box_w < 12 or box_h < 12:
            continue
        if box_w <= 8 or box_h <= 8:
            continue
        if min_x == 0 and box_w < width * 0.08:
            continue
        if max_x == width - 1 and box_w < width * 0.08:
            continue
        if best is None or count > best[0]:
            best = (count, min_x, min_y, max_x, max_y)

    if best is None:
        roi = _empty_vision_roi("foreground region not found")
    else:
        count, min_x, min_y, max_x, max_y = best
        pad = 8
        min_x = max(0, min_x - pad)
        min_y = max(0, min_y - pad)
        max_x = min(width - 1, max_x + pad)
        max_y = min(height - 1, max_y + pad)
        roi = {
            "visible": True,
            "source": source,
            "reason": "",
            "x": min_x,
            "y": min_y,
            "w": max_x - min_x + 1,
            "h": max_y - min_y + 1,
            "image_width": width,
            "image_height": height,
            "confidence": round(min(1.0, count / 20000.0), 3),
            "updated_at": now_text(),
        }

    return _cache_vision_roi(cache_key, roi, source if source.startswith("live-") else "")


def estimate_depth_roi(path: Path, camera_status: dict[str, Any] | None = None) -> dict[str, Any]:
    camera_status = camera_status or {}
    raw = camera_status.get("raw") if isinstance(camera_status.get("raw"), dict) else {}
    frame_count = raw.get("depth_frame_count") or camera_status.get("depth", {}).get("frame_count")

    try:
        from PIL import Image
    except Exception as exc:
        return _empty_vision_roi(f"PIL unavailable: {exc}")

    if camera_status.get("depth_live"):
        cache_key = ("live-depth", frame_count)
        if _vision_roi_cache.get("key") == cache_key and isinstance(_vision_roi_cache.get("roi"), dict):
            return dict(_vision_roi_cache["roi"])
        try:
            with urlopen(XTion_DEPTH_SNAPSHOT_URL, timeout=0.45) as response:
                raw_image = response.read(1024 * 1024)
            image = Image.open(BytesIO(raw_image)).convert("L")
        except Exception as exc:
            roi = _empty_vision_roi(f"depth snapshot unavailable: {exc}")
            _vision_roi_cache.update({"key": cache_key, "roi": roi})
            return dict(roi)
        return _estimate_depth_roi_from_image(image, cache_key, "live-depth-foreground")

    try:
        stat = path.stat()
    except OSError:
        return _empty_vision_roi("depth preview unavailable")
    age_s = time.time() - stat.st_mtime
    if age_s > VISION_STATIC_MAX_AGE_S:
        return _empty_vision_roi("depth preview stale")

    cache_key = (str(path), stat.st_mtime_ns, stat.st_size)
    if _vision_roi_cache.get("key") == cache_key and isinstance(_vision_roi_cache.get("roi"), dict):
        return dict(_vision_roi_cache["roi"])

    try:
        image = Image.open(path).convert("L")
    except Exception as exc:
        roi = _empty_vision_roi(f"depth preview decode failed: {exc}")
        _vision_roi_cache.update({"key": cache_key, "roi": roi})
        return dict(roi)
    return _estimate_depth_roi_from_image(image, cache_key, "depth-preview-foreground")


def estimate_turntable_roi(rgb_path: Path, depth_path: Path, camera_status: dict[str, Any] | None = None) -> dict[str, Any]:
    camera_status = camera_status or {}
    raw = camera_status.get("raw") if isinstance(camera_status.get("raw"), dict) else {}
    frame_count = raw.get("frame_count") or camera_status.get("rgb", {}).get("frame_count")

    if camera_status.get("rgb_live"):
        cached = _recent_live_vision_roi("live-rgb-turntable")
        if cached is not None:
            return cached

    try:
        from PIL import Image
    except Exception:
        return estimate_depth_roi(depth_path, camera_status)

    if camera_status.get("rgb_live"):
        cache_key = ("live-rgb-turntable", frame_count)
        if _vision_roi_cache.get("key") == cache_key and isinstance(_vision_roi_cache.get("roi"), dict):
            return dict(_vision_roi_cache["roi"])
        try:
            with urlopen(XTion_RGB_SNAPSHOT_URL, timeout=0.45) as response:
                raw_image = response.read(1024 * 1024)
            image = Image.open(BytesIO(raw_image)).convert("RGB")
            roi = _estimate_turntable_roi_from_rgb_image(image, cache_key, "live-rgb-turntable")
            if roi.get("visible"):
                return roi
        except Exception:
            pass
        return estimate_depth_roi(depth_path, camera_status)

    try:
        stat = rgb_path.stat()
    except OSError:
        return estimate_depth_roi(depth_path, camera_status)
    age_s = time.time() - stat.st_mtime
    if age_s > VISION_STATIC_MAX_AGE_S:
        return estimate_depth_roi(depth_path, camera_status)

    cache_key = (str(rgb_path), stat.st_mtime_ns, stat.st_size, "turntable")
    if _vision_roi_cache.get("key") == cache_key and isinstance(_vision_roi_cache.get("roi"), dict):
        return dict(_vision_roi_cache["roi"])

    try:
        image = Image.open(rgb_path).convert("RGB")
    except Exception:
        return estimate_depth_roi(depth_path, camera_status)
    roi = _estimate_turntable_roi_from_rgb_image(image, cache_key, "rgb-turntable")
    if roi.get("visible"):
        return roi
    return estimate_depth_roi(depth_path, camera_status)


def read_vision_media(camera_status: dict[str, Any] | None = None) -> dict[str, Any]:
    camera_status = camera_status or {}
    rgb_live = bool(camera_status.get("rgb_live"))
    depth_live = bool(camera_status.get("depth_live"))
    return {
        "rgb": media_info(VISION_MEDIA["rgb"], "/api/vision/rgb"),
        "rgb_stream": {"url": "/api/vision/rgb-stream" if rgb_live else "", "live": rgb_live},
        "depth": media_info(VISION_MEDIA["depth"], "/api/vision/depth"),
        "depth_stream": {"url": "/api/vision/depth-stream" if depth_live else "", "live": depth_live},
        "pointcloud": media_info(VISION_MEDIA["pointcloud"], "/api/vision/pointcloud"),
    }


class DashboardHandler(BaseHTTPRequestHandler):
    server_version = "RTPADashboard/0.1"

    def log_message(self, fmt: str, *args: Any) -> None:
        # The dashboard is usually launched from ssh/setsid during demos.  Avoid
        # writing per-request logs to a possibly closed pipe; a BrokenPipe here
        # would abort the HTTP handler and make clients see an empty reply.
        return

    def send_json(self, payload: dict[str, Any], status: HTTPStatus = HTTPStatus.OK) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def send_file(self, file_path: Path, *, include_body: bool = True, cache_control: str = "no-cache") -> None:
        if not file_path.exists() or not file_path.is_file():
            self.send_error(HTTPStatus.NOT_FOUND)
            return

        data = b"" if not include_body else file_path.read_bytes()
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", content_type_for(file_path))
        self.send_header("Cache-Control", cache_control)
        self.send_header("Content-Length", str(file_path.stat().st_size if not include_body else len(data)))
        self.end_headers()
        if include_body:
            self.wfile.write(data)

    def vision_media_path(self, path: str) -> Path | None:
        if path == "/api/vision/rgb":
            return VISION_MEDIA["rgb"]
        if path == "/api/vision/depth":
            return VISION_MEDIA["depth"]
        if path == "/api/vision/pointcloud":
            return VISION_MEDIA["pointcloud"]
        return None

    def send_rgb_stream_redirect(self) -> None:
        host = self.headers.get("Host", "")
        hostname = host.split(":", 1)[0] if host else self.server.server_address[0]
        target = f"http://{hostname}:8080/stream.mjpg"
        self.send_response(HTTPStatus.FOUND)
        self.send_header("Location", target)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", "0")
        self.end_headers()

    def send_depth_stream_redirect(self) -> None:
        host = self.headers.get("Host", "")
        hostname = host.split(":", 1)[0] if host else self.server.server_address[0]
        target = f"http://{hostname}:8080/depth.mjpg"
        self.send_response(HTTPStatus.FOUND)
        self.send_header("Location", target)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", "0")
        self.end_headers()

    def do_HEAD(self) -> None:
        parsed = urlparse(self.path)
        if parsed.path == "/api/vision/rgb-stream":
            self.send_rgb_stream_redirect()
            return
        if parsed.path == "/api/vision/depth-stream":
            self.send_depth_stream_redirect()
            return

        media_path = self.vision_media_path(parsed.path)
        if media_path is not None:
            self.send_file(media_path, include_body=False, cache_control="no-store")
            return

        if parsed.path in {"/", "/index.html", "/status", "/status.html", "/control", "/control.html", "/msh", "/msh.html"}:
            file_path = STATIC_DIR / "index.html"
        else:
            file_path = (STATIC_DIR / parsed.path.lstrip("/")).resolve()

        if not file_path.exists() or not file_path.is_file():
            self.send_error(HTTPStatus.NOT_FOUND)
            return

        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", content_type_for(file_path))
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Content-Length", str(file_path.stat().st_size))
        self.end_headers()

    def do_GET(self) -> None:
        parsed = urlparse(self.path)
        path = parsed.path

        if path == "/api/status":
            self.send_json(read_status())
            return

        if path == "/api/measure":
            qs = parse_qs(parsed.query)
            force = qs.get("force", ["0"])[0] in {"1", "true", "yes"}
            self.send_json(measurement_cache.get(force=force))
            return

        if path == "/api/events":
            self.send_json({"events": list(reversed(event_log))})
            return

        if path == "/api/results":
            qs = parse_qs(parsed.query)
            try:
                limit = int(qs.get("limit", ["120"])[0])
            except (TypeError, ValueError):
                limit = 120
            self.send_json(list_capture_results(limit=limit))
            return

        if path == "/api/results/ply":
            qs = parse_qs(parsed.query)
            try:
                ply = result_ply_path(qs.get("session_id", [""])[0])
            except ValueError as exc:
                self.send_json({"ok": False, "error": str(exc)}, status=HTTPStatus.BAD_REQUEST)
                return
            except FileNotFoundError as exc:
                self.send_json({"ok": False, "error": str(exc)}, status=HTTPStatus.NOT_FOUND)
                return
            self.send_file(ply, cache_control="no-store")
            return

        if path == "/api/vision/rgb-stream":
            self.send_rgb_stream_redirect()
            return
        if path == "/api/vision/depth-stream":
            self.send_depth_stream_redirect()
            return

        media_path = self.vision_media_path(path)
        if media_path is not None:
            self.send_file(media_path, cache_control="no-store")
            return

        if path in {"/", "/index.html", "/status", "/status.html", "/control", "/control.html", "/msh", "/msh.html"}:
            file_path = STATIC_DIR / "index.html"
        else:
            file_path = (STATIC_DIR / path.lstrip("/")).resolve()
            if STATIC_DIR.resolve() not in file_path.parents and file_path != STATIC_DIR.resolve():
                self.send_error(HTTPStatus.FORBIDDEN)
                return

        if not file_path.exists() or not file_path.is_file():
            self.send_error(HTTPStatus.NOT_FOUND)
            return

        self.send_file(file_path)

    def do_POST(self) -> None:
        parsed = urlparse(self.path)
        length = int(self.headers.get("Content-Length", "0") or "0")
        raw = self.rfile.read(length) if length else b"{}"
        try:
            payload = json.loads(raw.decode("utf-8") or "{}")
        except json.JSONDecodeError:
            payload = {}

        if parsed.path == "/api/action":
            self.send_json(handle_action(payload))
            return

        if parsed.path == "/api/msh":
            self.send_json(handle_msh(payload))
            return

        if parsed.path == "/api/results/delete":
            try:
                response = delete_capture_result(str(payload.get("session_id", "")))
                self.send_json(response, status=HTTPStatus.OK if response.get("ok") else HTTPStatus.NOT_FOUND)
            except ValueError as exc:
                self.send_json({"ok": False, "error": str(exc)}, status=HTTPStatus.BAD_REQUEST)
            return

        if parsed.path == "/api/results/remeasure":
            try:
                response = remeasure_capture_result(str(payload.get("session_id", "")))
                self.send_json(response, status=HTTPStatus.OK if response.get("ok") else HTTPStatus.BAD_REQUEST)
            except ValueError as exc:
                self.send_json({"ok": False, "error": str(exc)}, status=HTTPStatus.BAD_REQUEST)
            return

        self.send_error(HTTPStatus.NOT_FOUND)


def warm_motion_backend_for_requests() -> dict[str, Any]:
    started = monotonic_ms()
    try:
        backend = ensure_motion_backend_live("startup-prewarm")
        if isinstance(backend, UnavailableMotionBackend) or getattr(backend, "name", "") == "unavailable":
            reason = getattr(backend, "reason", "motion backend is unavailable")
            raise RuntimeError(f"motion backend unavailable: {reason}")
        snapshot = backend.snapshot()
        if not isinstance(snapshot, dict):
            raise RuntimeError("motion backend prewarm returned invalid snapshot")
        elapsed_ms = monotonic_ms() - started
        push_event(f"motion backend prewarmed in {elapsed_ms} ms")
        return {"ok": True, "elapsed_ms": elapsed_ms}
    except Exception as exc:
        elapsed_ms = monotonic_ms() - started
        push_event(f"motion backend prewarm failed after {elapsed_ms} ms: {exc}", level="warn")
        return {"ok": False, "elapsed_ms": elapsed_ms, "error": str(exc)}


def wait_motion_backend_ready_for_startup(
    timeout_s: float = 30.0,
    interval_s: float = 1.0,
    sleep_fn: Callable[[float], None] = time.sleep,
) -> dict[str, Any]:
    deadline = time.monotonic() + max(0.0, float(timeout_s))
    result = warm_motion_backend_for_requests()
    while result.get("ok") is not True and time.monotonic() < deadline:
        sleep_fn(max(0.0, float(interval_s)))
        result = warm_motion_backend_for_requests()
    if result.get("ok") is not True:
        push_event(f"motion backend remained unavailable after startup wait: {result.get('error', 'unknown error')}", level="error")
    return result


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8088)
    parser.add_argument("--ply", default=str(DEFAULT_PLY))
    parser.add_argument("--rtthread-runtime-probe", action="store_true")
    parser.add_argument("--msh-exec-probe")
    parser.add_argument("--msh-console-probe", action="store_true")
    parser.add_argument("--msh-timeout-ms", type=int, default=RTPA_MSH_TIMEOUT_DEFAULT_MS)
    parser.add_argument("--gimbal-tty")
    parser.add_argument("--gimbal-baud", type=int, default=115200)
    parser.add_argument("--gimbal-scan-start", type=int, default=0)
    parser.add_argument("--gimbal-scan-end", type=int, default=253)
    parser.add_argument("--gimbal-serial-scan", action="store_true")
    parser.add_argument("--gimbal-serial-set-id", nargs=2, type=int, metavar=("CURRENT_ID", "NEW_ID"))
    parser.add_argument("--gimbal-serial-assign-ids", action="store_true")
    args = parser.parse_args()

    if args.rtthread_runtime_probe:
        print(json.dumps(_read_rtthread_runtime_direct()), flush=True)
        return 0

    if args.msh_exec_probe is not None:
        timeout_ms = clamp_msh_timeout(args.msh_timeout_ms)
        print(json.dumps(_msh_exec_direct(args.msh_exec_probe, timeout_ms)), flush=True)
        return 0

    if args.msh_console_probe:
        print(json.dumps(_msh_console_log_direct()), flush=True)
        return 0

    if args.gimbal_serial_scan or args.gimbal_serial_set_id or args.gimbal_serial_assign_ids:
        serial_backend = LinuxFsusGimbalSerialBackend(tty=args.gimbal_tty, baud=args.gimbal_baud)
        try:
            if args.gimbal_serial_scan:
                hits = serial_backend.scan_ids(args.gimbal_scan_start, args.gimbal_scan_end)
                print(json.dumps({"ok": True, "backend": serial_backend.name, "tty": serial_backend._resolve_tty(), "hits": hits}), flush=True)
                return 0
            if args.gimbal_serial_set_id:
                current_id, new_id = args.gimbal_serial_set_id
                print(json.dumps(serial_backend.set_servo_id(current_id, new_id)), flush=True)
                return 0
            if args.gimbal_serial_assign_ids:
                print(json.dumps(serial_backend.assign_two_servo_ids()), flush=True)
                return 0
        finally:
            serial_backend.close()

    measurement_cache.ply = Path(args.ply)
    wait_motion_backend_ready_for_startup()
    push_event("dashboard service started")
    camera_monitor.start()
    server: ThreadingHTTPServer | None = None
    try:
        server = ThreadingHTTPServer((args.host, args.port), DashboardHandler)
        print(f"dashboard: http://{args.host}:{args.port}", flush=True)
        print(f"dashboard: measurement source {measurement_cache.ply}", flush=True)
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        camera_monitor.stop()
        if server is not None:
            server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
