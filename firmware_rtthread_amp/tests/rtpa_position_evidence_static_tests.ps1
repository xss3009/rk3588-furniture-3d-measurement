$ErrorActionPreference = 'Stop'

$bspDir = Split-Path -Parent $PSScriptRoot
$appDir = Join-Path $bspDir 'applications'
$stepperPath = Join-Path $appDir 'rtpa_stepper.c'
$stepperHeaderPath = Join-Path $appDir 'rtpa_stepper.h'
$motionPath = Join-Path $appDir 'rtpa_motion.c'

$stepper = Get-Content -LiteralPath $stepperPath -Raw
$stepperHeader = Get-Content -LiteralPath $stepperHeaderPath -Raw
$motion = Get-Content -LiteralPath $motionPath -Raw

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

function Get-Block($Text, $StartPattern, $EndPattern, $Name) {
    $start = [regex]::Match($Text, $StartPattern)
    if (-not $start.Success) {
        throw "$Name start marker is missing."
    }
    $tail = $Text.Substring($start.Index)
    $end = [regex]::Match($tail.Substring($start.Length), $EndPattern)
    if (-not $end.Success) {
        throw "$Name end marker is missing."
    }
    return $tail.Substring(0, $start.Length + $end.Index)
}

Require-Text $stepperHeader 'RTPA_STEPPER_POSITION_SOURCE_HARDWARE_0X31' `
    'Stepper API must distinguish hardware 0x31 position evidence from retained/software position.'
Require-Text $stepperHeader 'struct\s+rtpa_stepper_position_evidence[\s\S]*valid[\s\S]*source[\s\S]*sample_tick[\s\S]*generation' `
    'Stepper API must expose validity, source, sample tick, and generation to the RT motion supervisor.'
Require-Text $stepperHeader 'rtpa_stepper_get_position_evidence' `
    'Stepper API must provide a synchronized position-evidence snapshot.'

Require-Text $stepper 'rt_bool_t\s+position_valid[\s\S]*rt_uint32_t\s+position_source[\s\S]*rt_tick_t\s+position_sample_tick[\s\S]*rt_uint32_t\s+position_generation' `
    'Each stepper axis must retain explicit position-evidence metadata.'
Require-Text $stepper 'move_position_generation' `
    'Each motion command must remember the pre-command position generation.'
Require-Text $stepper 'static\s+void\s+rtpa_stepper_invalidate_position_evidence_locked' `
    'Stepper control must have one explicit evidence invalidation helper.'
Require-Text $stepper 'static\s+rt_bool_t\s+rtpa_stepper_commit_hardware_position_locked' `
    'All successful 0x31 reads must flow through one hardware-evidence commit helper.'

$fallback = Get-Block $stepper `
    'static\s+rt_bool_t\s+rtpa_stepper_position_probe_fallback_locked[^{]*\{' `
    'static\s+rt_bool_t\s+rtpa_stepper_confirm_linear_zero_locked' `
    'position fallback'
Require-Text $fallback 'rtpa_stepper_commit_hardware_position_locked' `
    'Position fallback must commit a successful turntable 0x31 sample as hardware evidence.'
Reject-Text $fallback 'keep software position[\s\S]{0,500}last_result\s*=\s*RTPA_STEPPER_RESULT_OK' `
    'Rejected fallback feedback must not convert retained software position into OK.'

$recovery = Get-Block $stepper `
    'static\s+rt_bool_t\s+rtpa_stepper_recover_driver_locked[^{]*\{' `
    'static\s+rt_uint32_t\s+rtpa_stepper_probe_driver_error_locked' `
    'driver recovery'
Require-Text $recovery 'rtpa_stepper_commit_hardware_position_locked' `
    'Driver recovery must commit successful 0x31 feedback for both axes.'
Require-Text $recovery '!motor->position_valid[\s\S]*recover_preserve_result\s*=\s*RT_TRUE' `
    'Driver recovery must preserve a non-OK result when no valid hardware position exists.'

$feedback = Get-Block $stepper `
    'static\s+rt_bool_t\s+rtpa_stepper_feedback_update_locked[^{]*\{' `
    'static\s+void\s+rtpa_stepper_home_fallback_update_locked' `
    'feedback update'
Require-Text $feedback 'rtpa_stepper_commit_hardware_position_locked' `
    'Normal 0x31 feedback must use the common hardware-evidence commit path.'

$move = Get-Block $stepper `
    'static\s+rt_uint32_t\s+rtpa_stepper_move_counts_locked[^{]*\{' `
    'static\s+rt_uint32_t\s+rtpa_stepper_home_locked' `
    'move dispatch'
Require-Text $move 'move_position_generation\s*=\s*motor->position_generation[\s\S]*rtpa_stepper_invalidate_position_evidence_locked' `
    'Successful motion dispatch must snapshot the prior generation and invalidate position evidence.'

$homeDispatch = Get-Block $stepper `
    'static\s+rt_uint32_t\s+rtpa_stepper_home_locked[^{]*\{' `
    'static\s+rt_uint32_t\s+rtpa_stepper_set_zero_locked' `
    'home dispatch'
Require-Text $homeDispatch 'RTPA_STEPPER_MOTOR_TURNTABLE[\s\S]*rtpa_stepper_invalidate_position_evidence_locked[\s\S]*rtpa_mks_servo_can_set_zero[\s\S]*rtpa_mks_servo_can_read_position[\s\S]*rtpa_stepper_commit_hardware_position_locked' `
    'Turntable HOME-as-zero must require a fresh 0x31 confirmation instead of publishing software zero.'
Require-Text $homeDispatch 'rtpa_mks_servo_can_home_once[\s\S]*move_position_generation\s*=\s*motor->position_generation[\s\S]*rtpa_stepper_invalidate_position_evidence_locked' `
    'Linear HOME dispatch must invalidate prior position evidence.'

$retry = Get-Block $stepper `
    'static\s+rt_bool_t\s+rtpa_stepper_retry_absolute_move_locked[^{]*\{' `
    'static\s+void\s+rtpa_stepper_finish_move_locked' `
    'absolute retry'
Require-Text $retry 'move_position_generation\s*=\s*motor->position_generation[\s\S]*rtpa_stepper_invalidate_position_evidence_locked' `
    'Every absolute resend must invalidate evidence and require feedback after that resend.'

$progress = Get-Block $stepper `
    'static\s+void\s+rtpa_stepper_update_progress_locked[^{]*\{' `
    'static\s+rt_uint32_t\s+rtpa_stepper_stop_locked' `
    'motion progress'
Require-Text $progress 'if\s*\(feedback_updated\s*&&[\s\S]{0,160}rtpa_stepper_position_evidence_fresh_locked\(motor\)[\s\S]{0,500}delta\s*<=\s*tolerance[\s\S]{0,900}rtpa_stepper_finish_move_locked' `
    'Generic completion must only compare actual to target after fresh post-command hardware feedback.'

$inPosition = Get-Block $stepper `
    'static\s+rt_bool_t\s+rtpa_stepper_is_in_position[^{]*\{' `
    'static\s+rt_int32_t\s+rtpa_stepper_linear_error_counts_to_um' `
    'in-position predicate'
Require-Text $inPosition 'rtpa_stepper_position_evidence_fresh_locked\(motor\)' `
    'Published in_position must require current hardware evidence.'

$setZero = Get-Block $stepper `
    'static\s+rt_uint32_t\s+rtpa_stepper_set_zero_locked[^{]*\{' `
    'static\s+rt_uint32_t\s+rtpa_stepper_read_pos_locked' `
    'set-zero'
Require-Text $setZero 'RTPA_STEPPER_MOTOR_TURNTABLE[\s\S]*rtpa_stepper_invalidate_position_evidence_locked[\s\S]*rtpa_mks_servo_can_read_position[\s\S]*rtpa_stepper_commit_hardware_position_locked' `
    'Turntable set-zero must invalidate old evidence and confirm zero with hardware 0x31 feedback.'
Require-Text $setZero 'rtpa_stepper_position_evidence_fresh_locked\(motor\)[\s\S]*last_result\s*=\s*RTPA_STEPPER_RESULT_OK' `
    'Turntable set-zero may report OK only after fresh hardware confirmation.'
Require-Text $setZero 'ret\s*=\s*rtpa_mks_servo_can_read_position[\s\S]{0,240}if\s*\(ret\s*!=\s*RT_EOK\)[\s\S]{0,360}motor->can_error_count\+\+' `
    'Turntable set-zero must count CAN errors only when the position transport fails.'
Require-Text $setZero 'else\s+if\s*\(!rtpa_stepper_commit_hardware_position_locked[\s\S]{0,560}rtpa_stepper_position_evidence_fresh_locked\(motor\)[\s\S]{0,560}motor->feedback_fail_count\+\+' `
    'A successful position transport with rejected evidence, freshness, or zero verification must be recorded as a feedback verification error.'

Require-Text $motion 'struct\s+rtpa_motion_pose[\s\S]*turntable_position_valid[\s\S]*turntable_position_source[\s\S]*turntable_position_sample_tick[\s\S]*turntable_position_generation' `
    'Motion pose must carry the turntable position evidence metadata.'
Require-Text $motion 'rtpa_stepper_get_position_evidence' `
    'Motion pose reads must obtain evidence from the synchronized stepper API.'
Require-Text $motion 'rtpa_motion_arm_turntable_evidence' `
    'scan4 must snapshot evidence before set-zero and every move command.'
Require-Text $motion 'static\s+rt_bool_t\s+rtpa_motion_turntable_evidence_fresh' `
    'Motion must have one source/freshness predicate for capture gating.'

$waitStable = Get-Block $motion `
    'case\s+RTPA_LINKAGE_STATE_WAIT_STABLE:\s*if\s*\(\(pose->fault_flags' `
    'case\s+RTPA_LINKAGE_STATE_CAPTURE_READY:\s*if\s*\(\(pose->moving_flags' `
    'WAIT_STABLE'
Require-Text $waitStable 'rtpa_motion_turntable_evidence_fresh\(pose\)' `
    'WAIT_STABLE must reject stale or non-hardware turntable position.'

$captureReady = Get-Block $motion `
    'case\s+RTPA_LINKAGE_STATE_CAPTURE_READY:\s*if\s*\(\(pose->moving_flags' `
    'case\s+RTPA_LINKAGE_STATE_WAIT_CAPTURE_DONE:' `
    'CAPTURE_READY'
Require-Text $captureReady 'rtpa_motion_turntable_evidence_fresh\(pose\)' `
    'CAPTURE_READY must re-check fresh hardware turntable evidence before publishing a token.'

$precheck = Get-Block $motion `
    'case\s+RTPA_LINKAGE_STATE_PRECHECK:\s*rtpa_motion_arm_turntable_evidence' `
    'case\s+RTPA_LINKAGE_STATE_SAFETY_CORRECT:' `
    'scan4 precheck'
Require-Text $precheck 'rtpa_motion_arm_turntable_evidence\(\)[\s\S]*rtpa_motion_set_turntable_zero\(\)' `
    'scan4 step0 must arm a new evidence generation before set-zero.'

Write-Host 'RTPA hardware position evidence static tests passed.'
