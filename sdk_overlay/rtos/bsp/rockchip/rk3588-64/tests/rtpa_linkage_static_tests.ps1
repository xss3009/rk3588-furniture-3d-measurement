$ErrorActionPreference = 'Stop'

. (Join-Path $PSScriptRoot 'rtpa_test_paths.ps1')
$bspDir = Resolve-RtpaBspRoot -StartPath $PSScriptRoot
$motionPath = Join-Path $bspDir 'applications\rtpa_motion.c'
$motionHeaderPath = Join-Path $bspDir 'applications\rtpa_motion.h'
$stepperPath = Join-Path $bspDir 'applications\rtpa_stepper.c'
$gimbalPath = Join-Path $bspDir 'applications\rtpa_gimbal.c'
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

function Get-WaitStableBoundaryOutcome(
    [bool]$CaptureReady,
    [int64]$Now,
    [int64]$Deadline
) {
    if ($CaptureReady) {
        return 'CAPTURE_READY'
    }
    if (($Deadline -ne 0) -and ($Now -ge $Deadline)) {
        return 'TIMEOUT'
    }
    return 'WAIT_STABLE'
}

$boundaryTick = 1000
if ((Get-WaitStableBoundaryOutcome -CaptureReady $true -Now $boundaryTick -Deadline $boundaryTick) -ne 'CAPTURE_READY') {
    throw 'WAIT_STABLE must prefer capture_ready when stability and deadline are reached on the same tick.'
}
if ((Get-WaitStableBoundaryOutcome -CaptureReady $false -Now $boundaryTick -Deadline $boundaryTick) -ne 'TIMEOUT') {
    throw 'WAIT_STABLE must still time out at now == deadline when capture_ready is not reached.'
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
Require-Text $motion 'static\s+rt_bool_t\s+rtpa_motion_tick_reached[\s\S]{0,200}\(now\s*-\s*target\)\s*>=\s*0' `
    'The linkage deadline helper must treat now == deadline as reached.'
Require-Text $motion 'RTPA_LINKAGE_STATE_WAIT_STABLE:[\s\S]{0,1800}g_rtpa_motion_task_state\s*=\s*RTPA_LINKAGE_STATE_CAPTURE_READY;\s*break;\s*\}[\s\S]{0,500}g_rtpa_motion_deadline_tick[\s\S]{0,300}rtpa_motion_fault\(RTPA_LINKAGE_RESULT_TIMEOUT\)' `
    'WAIT_STABLE capture_ready success must exit before the same-tick deadline timeout check.'
Require-Text $motion 'static\s+void\s+rtpa_motion_fault\([\s\S]{0,300}rtpa_motion_stop_all\(\)[\s\S]{0,300}RTPA_LINKAGE_STATE_FAULT' `
    'Every linkage FAULT transition must stop all stepper and gimbal axes before publishing FAULT.'
Require-Text $motion 'void\s+rtpa_motion_poll\(void\)[\s\S]*rtpa_fsus_servo_estop_active\(\)[\s\S]{0,500}rtpa_motion_stop_all\(\)' `
    'The linkage supervisor must apply the GPIO emergency stop to CAN steppers as well as the serial gimbal.'
Require-Text $motion 'rtpa_motion_external_motion_allowed\(void\)[\s\S]{0,400}!g_rtpa_motion_estop_latched' `
    'External movement must remain blocked while the GPIO emergency stop is latched.'
Require-Text $motion 'RTPA_LINKAGE_STATE_WAIT_CAPTURE_DONE:[\s\S]{0,500}pose->fault_flags[\s\S]{0,300}rtpa_motion_fault\(RTPA_LINKAGE_RESULT_HW_ERROR\)' `
    'scan4 must stop immediately on an axis fault while waiting for capture_done.'
Require-Text $motion 'rtpa_motion_move_turntable_rel[\s\S]{0,500}RTPA_STEPPER_CMD_MOVE_REL' `
    'scan4 turntable steps must use the MKS F4 relative command path.'
Require-Text $motion 'RTPA_LINKAGE_STATE_MOVE_TO_POSE:[\s\S]{0,900}rtpa_motion_move_turntable_rel\(90000\)' `
    'Every non-zero scan4 step must dispatch exactly +90 degrees relative.'
Require-Text $motion 'scan4_angles_mdeg\[4\]\s*=\s*\{\s*0,\s*90000,\s*180000,\s*270000,?\s*\}' `
    'The logical scan targets must remain exactly 0/90/180/270 degrees.'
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
