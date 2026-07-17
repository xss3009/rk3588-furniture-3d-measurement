$ErrorActionPreference = 'Stop'

$root = Resolve-Path (Join-Path $PSScriptRoot '..\..\..\..')
$stepperPath = Join-Path $root 'bsp\rockchip\rk3588-64\applications\rtpa_stepper.c'
$mksPath = Join-Path $root 'bsp\rockchip\rk3588-64\applications\rtpa_mks_servo_can.c'

$stepper = Get-Content $stepperPath -Raw
$mks = Get-Content $mksPath -Raw

function Get-FunctionSlice(
    [string]$text,
    [string]$startMarker,
    [string]$endMarker,
    [string]$description
) {
    $start = $text.LastIndexOf($startMarker)
    if ($start -lt 0) {
        throw "$description start marker is missing."
    }

    $end = $text.IndexOf($endMarker, $start + $startMarker.Length)
    if ($end -lt 0) {
        throw "$description end marker is missing."
    }

    return $text.Substring($start, $end - $start)
}

function Require-Text([string]$text, [string]$pattern, [string]$message) {
    if ($text -notmatch $pattern) {
        throw $message
    }
}

function Reject-Text([string]$text, [string]$pattern, [string]$message) {
    if ($text -match $pattern) {
        throw $message
    }
}

$retry = Get-FunctionSlice `
    $stepper `
    'static rt_bool_t rtpa_stepper_retry_absolute_move_locked' `
    'static void rtpa_stepper_finish_move_locked' `
    'ID2 absolute retry function'

$move = Get-FunctionSlice `
    $stepper `
    'static rt_uint32_t rtpa_stepper_move_counts_locked' `
    'static rt_uint32_t rtpa_stepper_home_locked' `
    'production move function'

$zeroConfirm = Get-FunctionSlice `
    $stepper `
    'static rt_bool_t rtpa_stepper_confirm_linear_zero_locked' `
    'static rt_bool_t rtpa_stepper_complete_linear_home_locked' `
    'ID2 confirmed-zero helper'

$completeHome = Get-FunctionSlice `
    $stepper `
    'static rt_bool_t rtpa_stepper_complete_linear_home_locked' `
    'static rt_bool_t rtpa_stepper_recover_driver_locked' `
    'ID2 home completion function'

$homeFallback = Get-FunctionSlice `
    $stepper `
    'static void rtpa_stepper_home_fallback_update_locked' `
    'static rt_bool_t rtpa_stepper_home_status_update_locked' `
    'home fallback function'

$setZero = Get-FunctionSlice `
    $stepper `
    'static rt_uint32_t rtpa_stepper_set_zero_locked' `
    'static rt_uint32_t rtpa_stepper_read_pos_locked' `
    'manual set-zero function'

$pulseRelative = Get-FunctionSlice `
    $mks `
    'int rtpa_mks_servo_can_move_pulse_rel_start' `
    'int rtpa_mks_servo_can_queue_sync_move' `
    'MOVE_PULSE_REL 0xFD helper'

Require-Text $move `
    'motor_id\s*==\s*RTPA_STEPPER_MOTOR_LINEAR[\s\S]*rtpa_mks_servo_can_move_start\(&motor->cfg,\s*dispatch_absolute,\s*dispatch_counts,\s*dispatch_speed_rpm,\s*&mks_status\)' `
    'Production ID2 dispatch must consume and validate the immediate F4/F5 status reply.'
Reject-Text $move `
    'rtpa_mks_servo_can_move_nowait' `
    'Production move dispatch must not leave an ID2 F4/F5 reply unread.'

Require-Text $retry `
    'motor_id\s*!=\s*RTPA_STEPPER_MOTOR_TURNTABLE[\s\S]{0,260}return\s+RT_FALSE' `
    'ID2 must be rejected before the absolute physical retry path.'
Reject-Text $retry `
    'RTPA_STEPPER_MOTOR_LINEAR|absolute-retry-enable|f5-inflight-retry' `
    'ID2 must not retain a hidden automatic F5 resend path.'

Require-Text $zeroConfirm `
    'rtpa_mks_servo_can_set_zero_status\(&motor->cfg,\s*&status\)' `
    'ID2 zero must consume the immediate 0x92 status reply.'
Require-Text $zeroConfirm `
    'status\s*!=\s*1U' `
    'ID2 zero must reject a 0x92 status other than 1.'
Require-Text $zeroConfirm `
    'rtpa_mks_servo_can_read_position\(&motor->cfg,\s*&feedback\)' `
    'ID2 zero must verify the encoder position after 0x92 succeeds.'
Require-Text $zeroConfirm `
    'rtpa_stepper_abs_i64\(logical_counts\)\s*>\s*RTPA_MKS_LINEAR_ZERO_SNAP_COUNTS' `
    'ID2 zero must reject encoder readback outside the near-zero tolerance.'

Reject-Text $completeHome `
    'rtpa_stepper_confirm_linear_zero_locked|rtpa_mks_servo_can_set_zero' `
    'Mechanical HOME completion must not issue 92H or require a software set-zero operation.'
Require-Text $completeHome `
    'rtpa_stepper_restore_normal_reply_mode_locked\([\s\S]{0,180}"home-success"' `
    'ID2 HOME completion must restore mode00 before publishing completion.'
Require-Text $homeFallback `
    'rtpa_stepper_confirm_linear_zero_locked\(motor_id,\s*"home-fallback"\)' `
    'ID2 reverse-detection home fallback must use the confirmed-zero helper.'
Require-Text $setZero `
    'rtpa_stepper_confirm_linear_zero_locked\(motor_id,\s*"manual-set-zero"\)' `
    'Manual ID2 set-zero must require status and encoder confirmation.'
Require-Text $setZero `
    'motor_id\s*==\s*RTPA_STEPPER_MOTOR_TURNTABLE[\s\S]*rtpa_mks_servo_can_set_zero\(&motor->cfg\)' `
    'The existing turntable set-zero path must remain unchanged.'

Require-Text $pulseRelative `
    'return\s+-RT_ENOSYS\s*;' `
    'Unsupported 0xFD pulse-relative helper must return -RT_ENOSYS directly.'
if ([regex]::Matches($pulseRelative, '\breturn\b').Count -ne 1) {
    throw 'Unsupported 0xFD pulse-relative helper must have exactly one return path.'
}
Reject-Text $pulseRelative `
    '\brtpa_mks_write_frame\s*\(|\brtpa_mks_send\w*\s*\(|\brt_device_write\s*\(|\b\w*can\w*send\w*\s*\(' `
    'Unsupported 0xFD pulse-relative helper must not call any CAN transmit path.'

Write-Host 'Linear ID2 confirmed-command and confirmed-zero static tests passed.'
