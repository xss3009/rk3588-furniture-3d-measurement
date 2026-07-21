#!/usr/bin/env python3
#
# Python wrapper for the RK3588 RTPA MKS CAN motor C API.
#

from __future__ import annotations

import ctypes
import errno
import json
import os
from typing import Dict, List, Optional


TURNTABLE = 0
TURN_TABLE = TURNTABLE
LINEAR = 1
ALL = 0xFFFFFFFF
PAN = 0
TILT = 1

DEFAULT_BITRATE = 500000
LOW_LATENCY_BITRATE = 1000000
DEFAULT_MOTION_TIMEOUT_MS = 30000
DEFAULT_LINKAGE_CAPTURE_TIMEOUT_MS = 120000

RTPA_STEPPER_MOTOR_COUNT = 2
RTPA_GIMBAL_AXIS_COUNT = 2
RTPA_MSH_OUTPUT_MAX = 0x8000
RTPA_MSH_CONSOLE_READ_MAX = 0x4000
RTPA_MSH_STATUS_DONE = 3
RTPA_LINKAGE_FLAG_BUSY = 1 << 0
RTPA_LINKAGE_FLAG_CAPTURE_READY = 1 << 1
RTPA_LINKAGE_STATE_IDLE = 0
RTPA_LINKAGE_STATE_DONE = 8
RTPA_LINKAGE_STATE_FAULT = 9
RTPA_LINKAGE_STATE_ABORTED = 10


class RtpaMotorError(RuntimeError):
    def __init__(
        self,
        operation: str,
        code: int,
        target: Optional[int] = None,
        actual: Optional[int] = None,
        error: Optional[int] = None,
    ):
        detail = ""
        if target is not None and actual is not None and error is not None:
            detail = f" target={target} actual={actual} error={error}"
        super().__init__(f"{operation} failed: {code}{detail}")
        self.operation = operation
        self.code = code
        self.target = target
        self.actual = actual
        self.error = error


class _Context(ctypes.Structure):
    pass


class _Options(ctypes.Structure):
    _fields_ = [
        ("shm_base", ctypes.c_uint32),
        ("shm_size", ctypes.c_uint32),
        ("timeout_ms", ctypes.c_uint32),
    ]


class _Calibration(ctypes.Structure):
    _fields_ = [
        ("turntable_scale_ppm", ctypes.c_uint32),
        ("linear_scale_ppm", ctypes.c_uint32),
    ]


class _MotorStatus(ctypes.Structure):
    _fields_ = [
        ("magic", ctypes.c_uint32),
        ("version", ctypes.c_uint32),
        ("size", ctypes.c_uint32),
        ("motor", ctypes.c_uint32),
        ("is_moving", ctypes.c_uint32),
        ("in_position", ctypes.c_uint32),
        ("enabled", ctypes.c_uint32),
        ("direction", ctypes.c_int32),
        ("target_pulses", ctypes.c_uint32),
        ("done_pulses", ctypes.c_uint32),
        ("last_result", ctypes.c_uint32),
        ("last_error", ctypes.c_uint32),
        ("move_count", ctypes.c_uint32),
        ("pulse_per_degree", ctypes.c_uint32),
        ("frequency_hz", ctypes.c_uint32),
        ("transport", ctypes.c_uint32),
        ("node_id", ctypes.c_uint32),
        ("can_bitrate", ctypes.c_uint32),
        ("mks_status", ctypes.c_uint32),
        ("zero_valid", ctypes.c_uint32),
        ("homing", ctypes.c_uint32),
        ("can_error_count", ctypes.c_uint32),
        ("actual_position_counts", ctypes.c_int64),
        ("target_position_counts", ctypes.c_int64),
        ("actual_mdeg", ctypes.c_int32),
        ("actual_linear_um", ctypes.c_int32),
    ]


class _StatusSnapshot(ctypes.Structure):
    _fields_ = [
        ("heartbeat", ctypes.c_uint32),
        ("last_seq", ctypes.c_uint32),
        ("last_ack", ctypes.c_uint32),
        ("last_result", ctypes.c_uint32),
        ("last_error", ctypes.c_uint32),
        ("motors", _MotorStatus * RTPA_STEPPER_MOTOR_COUNT),
    ]


class _GimbalAxisStatus(ctypes.Structure):
    _fields_ = [
        ("magic", ctypes.c_uint32),
        ("version", ctypes.c_uint32),
        ("size", ctypes.c_uint32),
        ("axis", ctypes.c_uint32),
        ("servo_id", ctypes.c_uint32),
        ("online", ctypes.c_uint32),
        ("enabled", ctypes.c_uint32),
        ("moving", ctypes.c_uint32),
        ("target_mdeg", ctypes.c_int32),
        ("actual_mdeg", ctypes.c_int32),
        ("speed_dps", ctypes.c_uint32),
        ("last_result", ctypes.c_uint32),
        ("last_error", ctypes.c_uint32),
        ("error_count", ctypes.c_uint32),
        ("recover_count", ctypes.c_uint32),
        ("voltage_mv", ctypes.c_uint32),
        ("current_ma", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("reserved0", ctypes.c_uint32),
        ("reserved1", ctypes.c_uint32),
    ]


class _GimbalStatusSnapshot(ctypes.Structure):
    _fields_ = [
        ("heartbeat", ctypes.c_uint32),
        ("last_seq", ctypes.c_uint32),
        ("last_ack", ctypes.c_uint32),
        ("last_result", ctypes.c_uint32),
        ("last_error", ctypes.c_uint32),
        ("axes", _GimbalAxisStatus * RTPA_GIMBAL_AXIS_COUNT),
    ]


class _MshExecResult(ctypes.Structure):
    _fields_ = [
        ("status", ctypes.c_uint32),
        ("result", ctypes.c_int32),
        ("flags", ctypes.c_uint32),
        ("output_len", ctypes.c_uint32),
        ("truncated", ctypes.c_uint32),
        ("started_tick", ctypes.c_uint32),
        ("finished_tick", ctypes.c_uint32),
        ("timeout_ms", ctypes.c_uint32),
    ]


class _LinkageStatus(ctypes.Structure):
    _fields_ = [
        ("magic", ctypes.c_uint32),
        ("version", ctypes.c_uint32),
        ("size", ctypes.c_uint32),
        ("heartbeat", ctypes.c_uint32),
        ("last_seq", ctypes.c_uint32),
        ("last_ack", ctypes.c_uint32),
        ("last_result", ctypes.c_uint32),
        ("last_error", ctypes.c_uint32),
        ("rt_boot_count", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("task_type", ctypes.c_uint32),
        ("task_state", ctypes.c_uint32),
        ("current_step", ctypes.c_uint32),
        ("capture_index", ctypes.c_uint32),
        ("capture_ready_seq", ctypes.c_uint32),
        ("capture_done_seq", ctypes.c_uint32),
        ("safety_state", ctypes.c_uint32),
        ("block_reason", ctypes.c_uint32),
        ("updated_tick", ctypes.c_uint32),
        ("started_tick", ctypes.c_uint32),
        ("deadline_tick", ctypes.c_uint32),
        ("stable_since_tick", ctypes.c_uint32),
        ("target_turntable_mdeg", ctypes.c_int32),
        ("target_height_um", ctypes.c_int32),
        ("target_pan_mdeg", ctypes.c_int32),
        ("target_tilt_mdeg", ctypes.c_int32),
        ("actual_turntable_mdeg", ctypes.c_int32),
        ("actual_height_um", ctypes.c_int32),
        ("actual_pan_mdeg", ctypes.c_int32),
        ("actual_tilt_mdeg", ctypes.c_int32),
        ("moving_flags", ctypes.c_uint32),
        ("fault_flags", ctypes.c_uint32),
        ("stable_flags", ctypes.c_uint32),
        ("abort_requested", ctypes.c_uint32),
        ("update_seq", ctypes.c_uint32),
        ("reserved", ctypes.c_uint32 * 13),
    ]


def _default_library_path() -> str:
    return os.path.join(os.path.dirname(os.path.abspath(__file__)), "librtpa_motor.so")


def _check_bitrate(bitrate: int) -> int:
    if bitrate not in (DEFAULT_BITRATE, LOW_LATENCY_BITRATE):
        raise ValueError("CAN bitrate must be 500000 or 1000000")
    return bitrate


def _check_ret(operation: str, ret: int) -> None:
    if ret != 0:
        raise RtpaMotorError(operation, ret)


def _motor_to_dict(status: _MotorStatus) -> Dict[str, int]:
    return {
        "magic": int(status.magic),
        "version": int(status.version),
        "size": int(status.size),
        "motor": int(status.motor),
        "is_moving": int(status.is_moving),
        "in_position": int(status.in_position),
        "enabled": int(status.enabled),
        "direction": int(status.direction),
        "target_pulses": int(status.target_pulses),
        "done_pulses": int(status.done_pulses),
        "last_result": int(status.last_result),
        "last_error": int(status.last_error),
        "move_count": int(status.move_count),
        "pulse_per_degree": int(status.pulse_per_degree),
        "frequency_hz": int(status.frequency_hz),
        "transport": int(status.transport),
        "node_id": int(status.node_id),
        "can_bitrate": int(status.can_bitrate),
        "mks_status": int(status.mks_status),
        "zero_valid": int(status.zero_valid),
        "homing": int(status.homing),
        "can_error_count": int(status.can_error_count),
        "actual_position_counts": int(status.actual_position_counts),
        "target_position_counts": int(status.target_position_counts),
        "actual_mdeg": int(status.actual_mdeg),
        "actual_linear_um": int(status.actual_linear_um),
    }


def _gimbal_axis_to_dict(status: _GimbalAxisStatus) -> Dict[str, int]:
    return {
        "magic": int(status.magic),
        "version": int(status.version),
        "size": int(status.size),
        "axis": int(status.axis),
        "servo_id": int(status.servo_id),
        "online": int(status.online),
        "enabled": int(status.enabled),
        "moving": int(status.moving),
        "target_mdeg": int(status.target_mdeg),
        "actual_mdeg": int(status.actual_mdeg),
        "speed_dps": int(status.speed_dps),
        "last_result": int(status.last_result),
        "last_error": int(status.last_error),
        "error_count": int(status.error_count),
        "recover_count": int(status.recover_count),
        "voltage_mv": int(status.voltage_mv),
        "current_ma": int(status.current_ma),
        "flags": int(status.flags),
    }


def _linkage_status_to_dict(status: _LinkageStatus) -> Dict[str, object]:
    flags = int(status.flags)
    state = int(status.task_state)
    return {
        "available": True,
        "magic": int(status.magic),
        "version": int(status.version),
        "size": int(status.size),
        "heartbeat": int(status.heartbeat),
        "last_seq": int(status.last_seq),
        "last_ack": int(status.last_ack),
        "last_result": int(status.last_result),
        "last_error": int(status.last_error),
        "rt_boot_count": int(status.rt_boot_count),
        "flags": flags,
        "busy": bool(flags & RTPA_LINKAGE_FLAG_BUSY)
        or state not in {
            RTPA_LINKAGE_STATE_IDLE,
            RTPA_LINKAGE_STATE_DONE,
            RTPA_LINKAGE_STATE_FAULT,
            RTPA_LINKAGE_STATE_ABORTED,
        },
        "capture_ready": bool(flags & RTPA_LINKAGE_FLAG_CAPTURE_READY),
        "task_type": int(status.task_type),
        "task_state": state,
        "current_step": int(status.current_step),
        "capture_index": int(status.capture_index),
        "capture_ready_seq": int(status.capture_ready_seq),
        "capture_done_seq": int(status.capture_done_seq),
        "safety_state": int(status.safety_state),
        "block_reason": int(status.block_reason),
        "updated_tick": int(status.updated_tick),
        "started_tick": int(status.started_tick),
        "deadline_tick": int(status.deadline_tick),
        "stable_since_tick": int(status.stable_since_tick),
        "target_turntable_mdeg": int(status.target_turntable_mdeg),
        "target_height_um": int(status.target_height_um),
        "target_pan_mdeg": int(status.target_pan_mdeg),
        "target_tilt_mdeg": int(status.target_tilt_mdeg),
        "actual_turntable_mdeg": int(status.actual_turntable_mdeg),
        "actual_height_um": int(status.actual_height_um),
        "actual_pan_mdeg": int(status.actual_pan_mdeg),
        "actual_tilt_mdeg": int(status.actual_tilt_mdeg),
        "moving_flags": int(status.moving_flags),
        "fault_flags": int(status.fault_flags),
        "stable_flags": int(status.stable_flags),
        "abort_requested": bool(status.abort_requested),
        "update_seq": int(status.update_seq),
        "target_turntable_deg": round((int(status.target_turntable_mdeg) % 360000) / 1000.0, 3),
        "actual_turntable_deg": round((int(status.actual_turntable_mdeg) % 360000) / 1000.0, 3),
    }


class RtpaMotor:
    def __init__(
        self,
        library_path: Optional[str] = None,
        shm_base: int = 0,
        shm_size: int = 0,
        timeout_ms: int = 0,
        bitrate: int = DEFAULT_BITRATE,
    ) -> None:
        self._ctx = ctypes.POINTER(_Context)()
        self._lib = ctypes.CDLL(library_path or _default_library_path())
        self._bind()

        options = _Options(shm_base, shm_size, timeout_ms)
        option_ptr = ctypes.byref(options) if any((shm_base, shm_size, timeout_ms)) else None
        ret = self._lib.rtpa_motor_open(ctypes.byref(self._ctx), option_ptr)
        _check_ret("rtpa_motor_open", ret)
        self.set_can_bitrate(bitrate)

    def _bind(self) -> None:
        ctx_p = ctypes.POINTER(_Context)

        self._lib.rtpa_motor_open.argtypes = [ctypes.POINTER(ctx_p), ctypes.POINTER(_Options)]
        self._lib.rtpa_motor_open.restype = ctypes.c_int
        self._lib.rtpa_motor_close.argtypes = [ctx_p]
        self._lib.rtpa_motor_close.restype = None
        self._lib.rtpa_motor_get_status.argtypes = [ctx_p, ctypes.POINTER(_StatusSnapshot)]
        self._lib.rtpa_motor_get_status.restype = ctypes.c_int
        self._lib.rtpa_motor_set_can_bitrate.argtypes = [ctx_p, ctypes.c_uint32]
        self._lib.rtpa_motor_set_can_bitrate.restype = ctypes.c_int
        self._lib.rtpa_motor_set_calibration.argtypes = [ctx_p, ctypes.POINTER(_Calibration)]
        self._lib.rtpa_motor_set_calibration.restype = ctypes.c_int
        self._lib.rtpa_motor_load_calibration_json.argtypes = [ctx_p, ctypes.c_char_p]
        self._lib.rtpa_motor_load_calibration_json.restype = ctypes.c_int
        self._lib.rtpa_motor_enable.argtypes = [ctx_p, ctypes.c_uint32]
        self._lib.rtpa_motor_enable.restype = ctypes.c_int
        self._lib.rtpa_motor_disable.argtypes = [ctx_p, ctypes.c_uint32]
        self._lib.rtpa_motor_disable.restype = ctypes.c_int
        self._lib.rtpa_motor_stop.argtypes = [ctx_p, ctypes.c_uint32]
        self._lib.rtpa_motor_stop.restype = ctypes.c_int
        self._lib.rtpa_motor_clear_error.argtypes = [ctx_p]
        self._lib.rtpa_motor_clear_error.restype = ctypes.c_int
        self._clear_error_axis_fn = getattr(self._lib, "rtpa_motor_clear_error_axis", None)
        if self._clear_error_axis_fn is not None:
            self._clear_error_axis_fn.argtypes = [ctx_p, ctypes.c_uint32]
            self._clear_error_axis_fn.restype = ctypes.c_int
        self._lib.rtpa_motor_set_zero.argtypes = [ctx_p, ctypes.c_uint32]
        self._lib.rtpa_motor_set_zero.restype = ctypes.c_int
        self._lib.rtpa_motor_read_pos.argtypes = [ctx_p, ctypes.c_uint32]
        self._lib.rtpa_motor_read_pos.restype = ctypes.c_int
        self._lib.rtpa_motor_home.argtypes = [
            ctx_p,
            ctypes.c_uint32,
            ctypes.c_uint32,
            ctypes.c_int64,
            ctypes.c_uint32,
        ]
        self._lib.rtpa_motor_home.restype = ctypes.c_int
        self._lib.rtpa_motor_move_rel_angle_mdeg.argtypes = [
            ctx_p,
            ctypes.c_uint32,
            ctypes.c_int32,
            ctypes.c_uint32,
            ctypes.c_uint32,
        ]
        self._lib.rtpa_motor_move_rel_angle_mdeg.restype = ctypes.c_int
        self._lib.rtpa_motor_move_abs_angle_mdeg.argtypes = self._lib.rtpa_motor_move_rel_angle_mdeg.argtypes
        self._lib.rtpa_motor_move_abs_angle_mdeg.restype = ctypes.c_int
        self._lib.rtpa_motor_move_rel_linear_um.argtypes = self._lib.rtpa_motor_move_rel_angle_mdeg.argtypes
        self._lib.rtpa_motor_move_rel_linear_um.restype = ctypes.c_int
        self._lib.rtpa_motor_move_abs_linear_um.argtypes = self._lib.rtpa_motor_move_rel_angle_mdeg.argtypes
        self._lib.rtpa_motor_move_abs_linear_um.restype = ctypes.c_int
        self._lib.rtpa_motor_move_rel_counts.argtypes = [
            ctx_p,
            ctypes.c_uint32,
            ctypes.c_int64,
            ctypes.c_uint32,
            ctypes.c_uint32,
        ]
        self._lib.rtpa_motor_move_rel_counts.restype = ctypes.c_int
        self._lib.rtpa_motor_move_abs_counts.argtypes = self._lib.rtpa_motor_move_rel_counts.argtypes
        self._lib.rtpa_motor_move_abs_counts.restype = ctypes.c_int
        for async_name in (
            "rtpa_motor_move_rel_angle_mdeg_async",
            "rtpa_motor_move_abs_angle_mdeg_async",
            "rtpa_motor_move_rel_linear_um_async",
            "rtpa_motor_move_abs_linear_um_async",
        ):
            async_fn = getattr(self._lib, async_name)
            async_fn.argtypes = self._lib.rtpa_motor_move_rel_angle_mdeg.argtypes
            async_fn.restype = ctypes.c_int
        for async_name in ("rtpa_motor_move_rel_counts_async", "rtpa_motor_move_abs_counts_async"):
            async_fn = getattr(self._lib, async_name)
            async_fn.argtypes = self._lib.rtpa_motor_move_rel_counts.argtypes
            async_fn.restype = ctypes.c_int
        self._lib.rtpa_gimbal_get_status.argtypes = [ctx_p, ctypes.POINTER(_GimbalStatusSnapshot)]
        self._lib.rtpa_gimbal_get_status.restype = ctypes.c_int
        self._lib.rtpa_gimbal_move_abs_mdeg.argtypes = [
            ctx_p,
            ctypes.c_uint32,
            ctypes.c_int32,
            ctypes.c_uint32,
            ctypes.c_uint32,
            ctypes.c_uint32,
            ctypes.c_uint32,
        ]
        self._lib.rtpa_gimbal_move_abs_mdeg.restype = ctypes.c_int
        self._lib.rtpa_gimbal_move_rel_mdeg.argtypes = self._lib.rtpa_gimbal_move_abs_mdeg.argtypes
        self._lib.rtpa_gimbal_move_rel_mdeg.restype = ctypes.c_int
        self._lib.rtpa_gimbal_move_abs_mdeg_async.argtypes = self._lib.rtpa_gimbal_move_abs_mdeg.argtypes
        self._lib.rtpa_gimbal_move_abs_mdeg_async.restype = ctypes.c_int
        self._lib.rtpa_gimbal_move_rel_mdeg_async.argtypes = self._lib.rtpa_gimbal_move_abs_mdeg.argtypes
        self._lib.rtpa_gimbal_move_rel_mdeg_async.restype = ctypes.c_int
        self._lib.rtpa_gimbal_stop.argtypes = [ctx_p, ctypes.c_uint32]
        self._lib.rtpa_gimbal_stop.restype = ctypes.c_int
        self._lib.rtpa_gimbal_damping.argtypes = [ctx_p, ctypes.c_uint32, ctypes.c_uint32]
        self._lib.rtpa_gimbal_damping.restype = ctypes.c_int
        self._lib.rtpa_gimbal_wheel.argtypes = [
            ctx_p,
            ctypes.c_uint32,
            ctypes.c_uint32,
            ctypes.c_uint32,
            ctypes.c_uint32,
        ]
        self._lib.rtpa_gimbal_wheel.restype = ctypes.c_int
        self._lib.rtpa_gimbal_read_angle.argtypes = [ctx_p, ctypes.c_uint32]
        self._lib.rtpa_gimbal_read_angle.restype = ctypes.c_int
        self._lib.rtpa_gimbal_clear_error.argtypes = [ctx_p, ctypes.c_uint32]
        self._lib.rtpa_gimbal_clear_error.restype = ctypes.c_int
        self._lib.rtpa_gimbal_read_param.argtypes = [
            ctx_p,
            ctypes.c_uint32,
            ctypes.c_uint32,
            ctypes.POINTER(ctypes.c_uint32),
            ctypes.POINTER(ctypes.c_uint32),
            ctypes.c_uint32,
        ]
        self._lib.rtpa_gimbal_read_param.restype = ctypes.c_int
        self._lib.rtpa_gimbal_write_param.argtypes = [
            ctx_p,
            ctypes.c_uint32,
            ctypes.c_uint32,
            ctypes.c_uint32,
            ctypes.c_uint32,
            ctypes.c_uint32,
        ]
        self._lib.rtpa_gimbal_write_param.restype = ctypes.c_int
        self._lib.rtpa_gimbal_set_id.argtypes = [ctx_p, ctypes.c_uint32, ctypes.c_uint32]
        self._lib.rtpa_gimbal_set_id.restype = ctypes.c_int
        self._lib.rtpa_gimbal_set_baud.argtypes = [ctx_p, ctypes.c_uint32, ctypes.c_uint32]
        self._lib.rtpa_gimbal_set_baud.restype = ctypes.c_int
        self._lib.rtpa_msh_exec.argtypes = [
            ctx_p,
            ctypes.c_char_p,
            ctypes.c_uint32,
            ctypes.c_void_p,
            ctypes.c_uint32,
            ctypes.POINTER(_MshExecResult),
        ]
        self._lib.rtpa_msh_exec.restype = ctypes.c_int
        self._msh_read_console_log_fn = getattr(self._lib, "rtpa_msh_read_console_log", None)
        if self._msh_read_console_log_fn is not None:
            self._msh_read_console_log_fn.argtypes = [
                ctx_p,
                ctypes.c_void_p,
                ctypes.c_uint32,
                ctypes.POINTER(ctypes.c_uint32),
                ctypes.POINTER(ctypes.c_uint32),
            ]
            self._msh_read_console_log_fn.restype = ctypes.c_int
        self._linkage_get_status_fn = getattr(self._lib, "rtpa_linkage_get_status", None)
        if self._linkage_get_status_fn is not None:
            self._linkage_get_status_fn.argtypes = [ctx_p, ctypes.POINTER(_LinkageStatus)]
            self._linkage_get_status_fn.restype = ctypes.c_int
        self._linkage_start_scan4_fn = getattr(self._lib, "rtpa_linkage_start_scan4", None)
        if self._linkage_start_scan4_fn is not None:
            self._linkage_start_scan4_fn.argtypes = [ctx_p, ctypes.c_uint32]
            self._linkage_start_scan4_fn.restype = ctypes.c_int
        self._linkage_abort_fn = getattr(self._lib, "rtpa_linkage_abort", None)
        if self._linkage_abort_fn is not None:
            self._linkage_abort_fn.argtypes = [ctx_p]
            self._linkage_abort_fn.restype = ctypes.c_int
        self._linkage_capture_done_fn = getattr(self._lib, "rtpa_linkage_mark_capture_done", None)
        if self._linkage_capture_done_fn is not None:
            self._linkage_capture_done_fn.argtypes = [ctx_p, ctypes.c_uint32]
            self._linkage_capture_done_fn.restype = ctypes.c_int

    def close(self) -> None:
        if getattr(self, "_ctx", None):
            self._lib.rtpa_motor_close(self._ctx)
            self._ctx = ctypes.POINTER(_Context)()

    def __enter__(self) -> "RtpaMotor":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    def __del__(self) -> None:
        self.close()

    def _call(self, name: str, *args) -> None:
        ret = getattr(self._lib, name)(self._ctx, *args)
        if ret == 0:
            return

        target: Optional[int] = None
        actual: Optional[int] = None
        error: Optional[int] = None
        try:
            if name.startswith("rtpa_motor_move_") and args:
                motor = int(args[0])
                axis_status = self.status()["motors"][motor]
                target = int(axis_status["target_position_counts"])
                actual = int(axis_status["actual_position_counts"])
            elif name.startswith("rtpa_gimbal_move_") and args:
                axis = int(args[0])
                axis_status = self.gimbal_status()["axes"][axis]
                target = int(axis_status["target_mdeg"])
                actual = int(axis_status["actual_mdeg"])
            if target is not None and actual is not None:
                error = target - actual
        except (IndexError, KeyError, RtpaMotorError):
            target = actual = error = None
        raise RtpaMotorError(name, ret, target=target, actual=actual, error=error)

    def set_can_bitrate(self, bitrate: int) -> None:
        ret = self._lib.rtpa_motor_set_can_bitrate(self._ctx, _check_bitrate(int(bitrate)))
        _check_ret("rtpa_motor_set_can_bitrate", ret)

    def set_calibration(self, turntable_scale_ppm: int = 1000000, linear_scale_ppm: int = 1000000) -> None:
        calibration = _Calibration(int(turntable_scale_ppm), int(linear_scale_ppm))
        ret = self._lib.rtpa_motor_set_calibration(self._ctx, ctypes.byref(calibration))
        _check_ret("rtpa_motor_set_calibration", ret)

    def load_calibration_json(self, path: str) -> Dict[str, int]:
        ret = self._lib.rtpa_motor_load_calibration_json(self._ctx, os.fsencode(path))
        _check_ret("rtpa_motor_load_calibration_json", ret)

        with open(path, "r", encoding="utf-8") as calibration_file:
            payload = json.load(calibration_file)
        config = payload.get("calibration", payload)
        return {
            "turntable_scale_ppm": int(config.get("turntable_scale_ppm", 1000000)),
            "linear_scale_ppm": int(config.get("linear_scale_ppm", 1000000)),
        }

    def status(self) -> Dict[str, object]:
        snapshot = _StatusSnapshot()
        ret = self._lib.rtpa_motor_get_status(self._ctx, ctypes.byref(snapshot))
        _check_ret("rtpa_motor_get_status", ret)
        motors: List[Dict[str, int]] = [_motor_to_dict(snapshot.motors[i]) for i in range(RTPA_STEPPER_MOTOR_COUNT)]
        return {
            "heartbeat": int(snapshot.heartbeat),
            "last_seq": int(snapshot.last_seq),
            "last_ack": int(snapshot.last_ack),
            "last_result": int(snapshot.last_result),
            "last_error": int(snapshot.last_error),
            "motors": motors,
        }

    def gimbal_status(self) -> Dict[str, object]:
        snapshot = _GimbalStatusSnapshot()
        ret = self._lib.rtpa_gimbal_get_status(self._ctx, ctypes.byref(snapshot))
        _check_ret("rtpa_gimbal_get_status", ret)
        axes: List[Dict[str, int]] = [_gimbal_axis_to_dict(snapshot.axes[i]) for i in range(RTPA_GIMBAL_AXIS_COUNT)]
        return {
            "heartbeat": int(snapshot.heartbeat),
            "last_seq": int(snapshot.last_seq),
            "last_ack": int(snapshot.last_ack),
            "last_result": int(snapshot.last_result),
            "last_error": int(snapshot.last_error),
            "axes": axes,
        }

    def enable(self, motor: int) -> None:
        self._call("rtpa_motor_enable", int(motor))

    def disable(self, motor: int) -> None:
        self._call("rtpa_motor_disable", int(motor))

    def stop(self, motor: int = ALL) -> None:
        self._call("rtpa_motor_stop", int(motor))

    def clear_error(self) -> None:
        ret = self._lib.rtpa_motor_clear_error(self._ctx)
        _check_ret("rtpa_motor_clear_error", ret)

    def clear_error_axis(self, motor: int) -> None:
        if self._clear_error_axis_fn is None:
            raise RtpaMotorError("rtpa_motor_clear_error_axis", -errno.ENOSYS)
        ret = self._clear_error_axis_fn(self._ctx, int(motor))
        _check_ret("rtpa_motor_clear_error_axis", ret)

    def set_zero(self, motor: int) -> None:
        self._call("rtpa_motor_set_zero", int(motor))

    def read_pos(self, motor: int) -> None:
        self._call("rtpa_motor_read_pos", int(motor))

    def home(self, motor: int, current_ma: int = 0, offset_counts: int = 0, timeout_ms: int = DEFAULT_MOTION_TIMEOUT_MS) -> None:
        ret = self._lib.rtpa_motor_home(
            self._ctx,
            int(motor),
            int(current_ma),
            int(offset_counts),
            int(timeout_ms),
        )
        _check_ret("rtpa_motor_home", ret)

    def move_rel_turntable_mdeg(self, mdeg: int, rpm: int = 0, timeout_ms: int = DEFAULT_MOTION_TIMEOUT_MS) -> None:
        self._call("rtpa_motor_move_rel_angle_mdeg", TURNTABLE, int(mdeg), int(rpm), int(timeout_ms))

    def move_abs_turntable_mdeg(self, mdeg: int, rpm: int = 0, timeout_ms: int = DEFAULT_MOTION_TIMEOUT_MS) -> None:
        self._call("rtpa_motor_move_abs_angle_mdeg", TURNTABLE, int(mdeg), int(rpm), int(timeout_ms))

    def move_rel_linear_um(self, um: int, rpm: int = 0, timeout_ms: int = DEFAULT_MOTION_TIMEOUT_MS) -> None:
        self._call("rtpa_motor_move_rel_linear_um", LINEAR, int(um), int(rpm), int(timeout_ms))

    def move_abs_linear_um(self, um: int, rpm: int = 0, timeout_ms: int = DEFAULT_MOTION_TIMEOUT_MS) -> None:
        self._call("rtpa_motor_move_abs_linear_um", LINEAR, int(um), int(rpm), int(timeout_ms))

    def move_rel_counts(self, motor: int, counts: int, rpm: int = 0, timeout_ms: int = DEFAULT_MOTION_TIMEOUT_MS) -> None:
        self._call("rtpa_motor_move_rel_counts", int(motor), int(counts), int(rpm), int(timeout_ms))

    def move_abs_counts(self, motor: int, counts: int, rpm: int = 0, timeout_ms: int = DEFAULT_MOTION_TIMEOUT_MS) -> None:
        self._call("rtpa_motor_move_abs_counts", int(motor), int(counts), int(rpm), int(timeout_ms))

    def move_rel_turntable_mdeg_async(self, mdeg: int, rpm: int = 0, timeout_ms: int = DEFAULT_MOTION_TIMEOUT_MS) -> None:
        self._call("rtpa_motor_move_rel_angle_mdeg_async", TURNTABLE, int(mdeg), int(rpm), int(timeout_ms))

    def move_abs_turntable_mdeg_async(self, mdeg: int, rpm: int = 0, timeout_ms: int = DEFAULT_MOTION_TIMEOUT_MS) -> None:
        self._call("rtpa_motor_move_abs_angle_mdeg_async", TURNTABLE, int(mdeg), int(rpm), int(timeout_ms))

    def move_rel_linear_um_async(self, um: int, rpm: int = 0, timeout_ms: int = DEFAULT_MOTION_TIMEOUT_MS) -> None:
        self._call("rtpa_motor_move_rel_linear_um_async", LINEAR, int(um), int(rpm), int(timeout_ms))

    def move_abs_linear_um_async(self, um: int, rpm: int = 0, timeout_ms: int = DEFAULT_MOTION_TIMEOUT_MS) -> None:
        self._call("rtpa_motor_move_abs_linear_um_async", LINEAR, int(um), int(rpm), int(timeout_ms))

    def move_rel_counts_async(self, motor: int, counts: int, rpm: int = 0, timeout_ms: int = DEFAULT_MOTION_TIMEOUT_MS) -> None:
        self._call("rtpa_motor_move_rel_counts_async", int(motor), int(counts), int(rpm), int(timeout_ms))

    def move_abs_counts_async(self, motor: int, counts: int, rpm: int = 0, timeout_ms: int = DEFAULT_MOTION_TIMEOUT_MS) -> None:
        self._call("rtpa_motor_move_abs_counts_async", int(motor), int(counts), int(rpm), int(timeout_ms))

    def gimbal_move_abs_mdeg(
        self,
        axis: int,
        target_mdeg: int,
        interval_ms: int = 0,
        velocity_dps: int = 0,
        power_mw: int = 0,
        timeout_ms: int = 0,
    ) -> None:
        self._call(
            "rtpa_gimbal_move_abs_mdeg",
            int(axis),
            int(target_mdeg),
            int(interval_ms),
            int(velocity_dps),
            int(power_mw),
            int(timeout_ms),
        )

    def gimbal_move_rel_mdeg(
        self,
        axis: int,
        delta_mdeg: int,
        interval_ms: int = 0,
        velocity_dps: int = 0,
        power_mw: int = 0,
        timeout_ms: int = 0,
    ) -> None:
        self._call(
            "rtpa_gimbal_move_rel_mdeg",
            int(axis),
            int(delta_mdeg),
            int(interval_ms),
            int(velocity_dps),
            int(power_mw),
            int(timeout_ms),
        )

    def gimbal_move_abs_mdeg_async(
        self,
        axis: int,
        target_mdeg: int,
        interval_ms: int = 0,
        velocity_dps: int = 0,
        power_mw: int = 0,
        timeout_ms: int = 0,
    ) -> None:
        self._call(
            "rtpa_gimbal_move_abs_mdeg_async",
            int(axis), int(target_mdeg), int(interval_ms),
            int(velocity_dps), int(power_mw), int(timeout_ms),
        )

    def gimbal_move_rel_mdeg_async(
        self,
        axis: int,
        delta_mdeg: int,
        interval_ms: int = 0,
        velocity_dps: int = 0,
        power_mw: int = 0,
        timeout_ms: int = 0,
    ) -> None:
        self._call(
            "rtpa_gimbal_move_rel_mdeg_async",
            int(axis), int(delta_mdeg), int(interval_ms),
            int(velocity_dps), int(power_mw), int(timeout_ms),
        )

    def gimbal_stop(self, axis: int) -> None:
        self._call("rtpa_gimbal_stop", int(axis))

    def gimbal_damping(self, axis: int, power_mw: int = 300) -> None:
        self._call("rtpa_gimbal_damping", int(axis), int(power_mw))

    def gimbal_wheel(self, axis: int, method: int, velocity_dps: int, value: int = 0) -> None:
        self._call("rtpa_gimbal_wheel", int(axis), int(method), int(velocity_dps), int(value))

    def gimbal_read_angle(self, axis: int) -> None:
        self._call("rtpa_gimbal_read_angle", int(axis))

    def gimbal_clear_error(self, axis: int) -> None:
        self._call("rtpa_gimbal_clear_error", int(axis))

    def gimbal_read_param(self, axis: int, param_id: int, timeout_ms: int = 0) -> Dict[str, int]:
        value = ctypes.c_uint32()
        value_len = ctypes.c_uint32()
        ret = self._lib.rtpa_gimbal_read_param(
            self._ctx,
            int(axis),
            int(param_id),
            ctypes.byref(value),
            ctypes.byref(value_len),
            int(timeout_ms),
        )
        _check_ret("rtpa_gimbal_read_param", ret)
        return {"value": int(value.value), "value_len": int(value_len.value)}

    def gimbal_write_param(
        self,
        axis: int,
        param_id: int,
        value: int,
        value_len: int = 1,
        timeout_ms: int = 0,
    ) -> None:
        self._call(
            "rtpa_gimbal_write_param",
            int(axis),
            int(param_id),
            int(value),
            int(value_len),
            int(timeout_ms),
        )

    def gimbal_set_id(self, axis: int, new_id: int) -> None:
        self._call("rtpa_gimbal_set_id", int(axis), int(new_id))

    def gimbal_set_baud(self, axis: int, baudrate: int) -> None:
        self._call("rtpa_gimbal_set_baud", int(axis), int(baudrate))

    def msh_exec(self, command: str, timeout_ms: int = 5000) -> Dict[str, object]:
        encoded = command.encode("utf-8")
        output = ctypes.create_string_buffer(RTPA_MSH_OUTPUT_MAX + 1)
        result = _MshExecResult()
        ret = self._lib.rtpa_msh_exec(
            self._ctx,
            encoded,
            int(timeout_ms),
            output,
            ctypes.sizeof(output),
            ctypes.byref(result),
        )
        _check_ret("rtpa_msh_exec", ret)
        text = output.value.decode("utf-8", errors="replace")
        return {
            "ok": int(result.status) == RTPA_MSH_STATUS_DONE and int(result.result) == 0,
            "status": int(result.status),
            "result": int(result.result),
            "flags": int(result.flags),
            "output_len": int(result.output_len),
            "truncated": bool(result.truncated),
            "started_tick": int(result.started_tick),
            "finished_tick": int(result.finished_tick),
            "timeout_ms": int(result.timeout_ms),
            "output": text,
        }

    def msh_console_log(self) -> Dict[str, object]:
        if self._msh_read_console_log_fn is None:
            return {"ok": False, "available": False, "output": "", "write_seq": 0, "dropped": 0}

        output = ctypes.create_string_buffer(RTPA_MSH_CONSOLE_READ_MAX + 1)
        write_seq = ctypes.c_uint32()
        dropped = ctypes.c_uint32()
        ret = self._msh_read_console_log_fn(
            self._ctx,
            output,
            ctypes.sizeof(output),
            ctypes.byref(write_seq),
            ctypes.byref(dropped),
        )
        if ret != 0:
            return {
                "ok": False,
                "available": False,
                "output": "",
                "write_seq": int(write_seq.value),
                "dropped": int(dropped.value),
                "error": ret,
            }
        return {
            "ok": True,
            "available": True,
            "output": output.value.decode("utf-8", errors="replace"),
            "write_seq": int(write_seq.value),
            "dropped": int(dropped.value),
        }

    def linkage_status(self) -> Dict[str, object]:
        if self._linkage_get_status_fn is None:
            return {"available": False, "busy": False, "error": "rtpa_linkage_get_status unavailable"}
        snapshot = _LinkageStatus()
        ret = self._linkage_get_status_fn(self._ctx, ctypes.byref(snapshot))
        _check_ret("rtpa_linkage_get_status", ret)
        return _linkage_status_to_dict(snapshot)

    def linkage_start_scan4(self, timeout_ms: int = DEFAULT_LINKAGE_CAPTURE_TIMEOUT_MS) -> None:
        if self._linkage_start_scan4_fn is None:
            raise RtpaMotorError("rtpa_linkage_start_scan4", -errno.ENODEV)
        ret = self._linkage_start_scan4_fn(self._ctx, int(timeout_ms))
        _check_ret("rtpa_linkage_start_scan4", ret)

    def linkage_abort(self) -> None:
        if self._linkage_abort_fn is None:
            raise RtpaMotorError("rtpa_linkage_abort", -errno.ENODEV)
        ret = self._linkage_abort_fn(self._ctx)
        _check_ret("rtpa_linkage_abort", ret)

    def linkage_mark_capture_done(self, capture_ready_seq: int) -> None:
        if self._linkage_capture_done_fn is None:
            raise RtpaMotorError("rtpa_linkage_mark_capture_done", -errno.ENODEV)
        ret = self._linkage_capture_done_fn(self._ctx, int(capture_ready_seq))
        _check_ret("rtpa_linkage_mark_capture_done", ret)
