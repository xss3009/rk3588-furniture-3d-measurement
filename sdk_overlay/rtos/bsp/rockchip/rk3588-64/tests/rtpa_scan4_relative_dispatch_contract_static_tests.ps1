$ErrorActionPreference = 'Stop'

. (Join-Path $PSScriptRoot 'rtpa_test_paths.ps1')
$bspDir = Resolve-RtpaBspRoot -StartPath $PSScriptRoot
$motion = Get-Content -Raw -LiteralPath (Join-Path $bspDir 'applications\rtpa_motion.c')
$stepper = Get-Content -Raw -LiteralPath (Join-Path $bspDir 'applications\rtpa_stepper.c')
$mks = Get-Content -Raw -LiteralPath (Join-Path $bspDir 'applications\rtpa_mks_servo_can.c')

function Get-FunctionSlice(
    [string]$Text,
    [string]$StartMarker,
    [string]$EndMarker,
    [string]$Description
) {
    $start = $Text.LastIndexOf($StartMarker)
    if ($start -lt 0) {
        throw "$Description start marker is missing: $StartMarker"
    }

    $end = $Text.IndexOf($EndMarker, $start + $StartMarker.Length)
    if ($end -lt 0) {
        throw "$Description end marker is missing: $EndMarker"
    }

    return $Text.Substring($start, $end - $start)
}

function Require-Match([string]$Text, [string]$Pattern, [string]$Message) {
    if ($Text -notmatch $Pattern) {
        throw $Message
    }
}

function Reject-Match([string]$Text, [string]$Pattern, [string]$Message) {
    if ($Text -match $Pattern) {
        throw $Message
    }
}

$scanStep = Get-FunctionSlice `
    $motion `
    'static void rtpa_motion_step_scan4' `
    'static void rtpa_motion_publish' `
    'scan4 state machine'
$stepperMove = Get-FunctionSlice `
    $stepper `
    'static rt_uint32_t rtpa_stepper_move_counts_locked' `
    'static rt_uint32_t rtpa_stepper_home_locked' `
    'stepper move dispatch'
$writeRetries = Get-FunctionSlice `
    $mks `
    'static rt_uint32_t rtpa_mks_write_retries_for_cmd' `
    'static rt_uint32_t rtpa_mks_status_timeout_for_cmd' `
    'MKS write retry policy'
$moveInternal = Get-FunctionSlice `
    $mks `
    'static int rtpa_mks_servo_can_move_internal' `
    'int rtpa_mks_servo_can_move(' `
    'MKS move encoder'

# Frame 1 is captured at the established zero and must not dispatch a move.
Require-Match $scanStep `
    'RTPA_LINKAGE_STATE_MOVE_TO_POSE:[\s\S]{0,500}g_rtpa_motion_capture_index\s*==\s*0U[\s\S]{0,300}RTPA_LINKAGE_STATE_WAIT_STABLE[\s\S]{0,120}break\s*;' `
    'scan4 frame 1 must enter WAIT_STABLE at zero without dispatching a move.'

# Frames 2-4 must each use the same +90 degree relative command.
Require-Match $motion `
    'static\s+rt_uint32_t\s+rtpa_motion_move_turntable_rel\s*\([\s\S]{0,500}cmd\.cmd\s*=\s*RTPA_STEPPER_CMD_MOVE_REL[\s\S]{0,300}cmd\.degrees_mdeg\s*=\s*delta_mdeg' `
    'scan4 must provide a turntable MOVE_REL helper.'
Require-Match $scanStep `
    'g_rtpa_motion_capture_index\s*==\s*0U[\s\S]{0,400}RTPA_LINKAGE_STATE_WAIT_STABLE[\s\S]{0,120}break\s*;[\s\S]{0,300}rtpa_motion_move_turntable_rel\s*\(\s*90000\s*\)' `
    'scan4 frames 2-4 must dispatch MOVE_REL +90000.'
Reject-Match $scanStep `
    'rtpa_motion_move_turntable_abs\s*\(' `
    'scan4 must not dispatch absolute turntable moves after the zero frame.'

# A relative turntable request must remain relative through the stepper layer.
Require-Match $stepperMove `
    'dispatch_absolute\s*=\s*absolute\s*;' `
    'Stepper dispatch must start from the caller absolute/relative mode.'
Require-Match $stepperMove `
    'if\s*\(\s*!absolute\s*&&\s*\(motor_id\s*==\s*RTPA_STEPPER_MOTOR_LINEAR\)\s*\)[\s\S]{0,160}dispatch_absolute\s*=\s*RT_TRUE\s*;' `
    'Only linear relative moves may be converted to absolute F5 dispatches.'
Reject-Match $stepperMove `
    'if\s*\(\s*!absolute\s*\)\s*\{\s*dispatch_absolute\s*=\s*RT_TRUE\s*;' `
    'Turntable relative moves must not be unconditionally converted to F5.'

# The wire encoder must map relative=false to F4, and one API call must have
# exactly one status-send site.
Require-Match $mks `
    '#define\s+RTPA_MKS_CMD_MOVE_REL\s+0xF4U' `
    'MKS relative position command must remain F4.'
Require-Match $moveInternal `
    'payload\[0\]\s*=\s*absolute\s*\?\s*RTPA_MKS_CMD_MOVE_ABS\s*:\s*RTPA_MKS_CMD_MOVE_REL\s*;' `
    'MKS move encoding must select F4 when absolute is false.'
if ([regex]::Matches($moveInternal, 'rtpa_mks_send_checked_with_status\s*\(').Count -ne 1) {
    throw 'One MKS move API call must contain exactly one low-level status-send site.'
}

# F4 is non-idempotent: a failed write must never replay it automatically.
Require-Match $mks `
    '#define\s+RTPA_MKS_CAN_MOVE_WRITE_RETRIES\s+1U' `
    'Position-command write retry count must remain exactly one.'
Require-Match $writeRetries `
    'rtpa_mks_is_position_move_cmd\s*\(\s*cmd\s*\)[\s\S]{0,120}return\s+RTPA_MKS_CAN_MOVE_WRITE_RETRIES\s*;' `
    'F4/F5 write policy must use the one-attempt position-command limit.'

# Linear relative motion still computes an absolute target and sends F5.
Require-Match $stepperMove `
    'target\s*=\s*absolute\s*\?\s*counts\s*:\s*\(motor->actual_position_counts\s*\+\s*counts\)' `
    'Linear relative target must be based on confirmed actual position.'
Require-Match $stepperMove `
    'motor_id\s*==\s*RTPA_STEPPER_MOTOR_LINEAR[\s\S]{0,220}dispatch_absolute\s*=\s*RT_TRUE[\s\S]{0,500}dispatch_counts\s*=\s*rtpa_stepper_logical_to_motor_counts\(motor_id,\s*target\)' `
    'Linear relative motion must convert its computed target to an F5 absolute dispatch.'

Write-Host 'scan4 relative-dispatch contract static tests passed.'
