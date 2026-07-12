$ErrorActionPreference = 'Stop'

$root = Resolve-Path (Join-Path $PSScriptRoot '..\..\..\..')
$motionPath = Join-Path $root 'bsp\rockchip\rk3588-64\applications\rtpa_motion.c'
$motionHeaderPath = Join-Path $root 'bsp\rockchip\rk3588-64\applications\rtpa_motion.h'
$stepperPath = Join-Path $root 'bsp\rockchip\rk3588-64\applications\rtpa_stepper.c'
$gimbalPath = Join-Path $root 'bsp\rockchip\rk3588-64\applications\rtpa_gimbal.c'
$motion = Get-Content $motionPath -Raw
$motionHeader = Get-Content $motionHeaderPath -Raw
$stepper = Get-Content $stepperPath -Raw
$gimbal = Get-Content $gimbalPath -Raw

function Require-Text($Text, $Pattern, $Message) {
    if ($Text -notmatch $Pattern) {
        throw $Message
    }
}

function Reject-Text($Text, $Pattern, $Message) {
    if ($Text -match $Pattern) {
        throw $Message
    }
}

Require-Text $motion 'RTPA_LINKAGE_CMD_CAPTURE_DONE[\s\S]*g_rtpa_motion_task_state\s*!=\s*RTPA_LINKAGE_STATE_WAIT_CAPTURE_DONE[\s\S]*RTPA_LINKAGE_RESULT_BAD_PARAM' `
    'CAPTURE_DONE must only be accepted while scan4 is waiting for the current capture.'
Require-Text $motion 'RTPA_LINKAGE_CMD_CAPTURE_DONE[\s\S]*cmd->capture_done_seq\s*!=\s*g_rtpa_motion_capture_ready_seq[\s\S]*RTPA_LINKAGE_RESULT_BAD_PARAM' `
    'CAPTURE_DONE must match the current capture_ready_seq exactly so stale done tokens cannot be pre-consumed.'
Require-Text $motion 'RTPA_LINKAGE_STATE_WAIT_CAPTURE_DONE[\s\S]*g_rtpa_motion_capture_done_seq\s*==\s*g_rtpa_motion_capture_ready_seq[\s\S]*RTPA_LINKAGE_STATE_NEXT_STEP' `
    'WAIT_CAPTURE_DONE must advance only on the exact current capture token.'
Reject-Text $motion 'g_rtpa_motion_capture_done_seq\s*>=\s*g_rtpa_motion_capture_ready_seq' `
    'WAIT_CAPTURE_DONE must not use >= because old oversized done_seq values can skip captures.'
Require-Text $motion 'RTPA_LINKAGE_SAFETY_AXIS_FAULT[\s\S]*rtpa_motion_fault\(RTPA_LINKAGE_RESULT_HW_ERROR\)' `
    'Linkage safety axis faults must enter FAULT instead of staying forever in SAFETY_CORRECT.'
Require-Text $motion 'RTPA_LINKAGE_STATE_CAPTURE_READY:[\s\S]*pose->moving_flags[\s\S]*pose->fault_flags[\s\S]*rtpa_motion_pose_within_target[\s\S]*g_rtpa_motion_task_state\s*=\s*RTPA_LINKAGE_STATE_WAIT_STABLE[\s\S]*g_rtpa_motion_capture_ready_seq\+\+' `
    'CAPTURE_READY must re-check motion/fault/tolerance and fall back to WAIT_STABLE before publishing capture_ready_seq.'
Require-Text $motionHeader 'rtpa_motion_external_motion_allowed' `
    'The RT linkage supervisor must expose one ownership gate for all external motion entry points.'
Require-Text $motionHeader 'rtpa_motion_internal_action_begin[\s\S]*rtpa_motion_internal_action_end' `
    'Linkage-owned motor actions must use an explicit internal-action scope.'
Require-Text $motion 'rtpa_motion_internal_action_begin\(\)[\s\S]{0,500}rtpa_stepper_exec_cmd[\s\S]{0,200}rtpa_motion_internal_action_end\(\)' `
    'scan4 stepper actions must run inside the linkage internal-action scope.'
Require-Text $motion 'rtpa_motion_internal_action_begin\(\)[\s\S]{0,500}rtpa_gimbal_set_target[\s\S]{0,200}rtpa_motion_internal_action_end\(\)' `
    'Linkage safety gimbal corrections must run inside the linkage internal-action scope.'
Require-Text $stepper 'rtpa_motion_external_motion_allowed\(\)[\s\S]{0,300}RTPA_STEPPER_RESULT_BUSY' `
    'Shared ABI, MSH, C, and Python stepper motion must be rejected while scan4 owns motion.'
Require-Text $gimbal 'rtpa_motion_external_motion_allowed\(\)[\s\S]{0,300}RTPA_GIMBAL_RESULT_BUSY' `
    'Shared ABI, MSH, C, and Python gimbal motion must be rejected while scan4 owns motion.'
Require-Text $stepper 'case\s+RTPA_STEPPER_CMD_STOP:' `
    'Stepper STOP must remain available while linkage owns motion.'
Require-Text $gimbal 'case\s+RTPA_GIMBAL_CMD_STOP:' `
    'Gimbal STOP must remain available while linkage owns motion.'

Write-Host 'RTPA linkage static tests passed.'
