$ErrorActionPreference = 'Stop'

. (Join-Path $PSScriptRoot 'rtpa_test_paths.ps1')
$bspDir = Resolve-RtpaBspRoot -StartPath $PSScriptRoot
$appDir = Join-Path $bspDir 'applications'
$stepperPath = Join-Path $appDir 'rtpa_stepper.c'
$mksPath = Join-Path $appDir 'rtpa_mks_servo_can.c'
$mksHeaderPath = Join-Path $appDir 'rtpa_mks_servo_can.h'

$stepper = Get-Content $stepperPath -Raw
$mks = Get-Content $mksPath -Raw
$mksHeader = Get-Content $mksHeaderPath -Raw

function Require-Text($Text, $Pattern, $Message) {
    if ($Text -notmatch $Pattern) {
        throw $Message
    }
}

if ($stepper -match 'rtpa_stepper_prepare_motor_locked_ex[\s\S]*?rtpa_stepper_discard_target_mismatch_locked\(motor_id,\s*"prepare-new-command"\)') {
    throw 'Stepper prepare must preserve a failed target instead of converting it into a successful actual target.'
}
Require-Text $stepper 'rtpa_stepper_set_zero_locked[\s\S]*RTPA_STEPPER_MOTOR_TURNTABLE[\s\S]*rtpa_stepper_set_reply_mode_locked\(motor_id,\s*RT_TRUE,\s*RT_FALSE,\s*RT_TRUE' `
    'Turntable zero must retain immediate replies while disabling unused active completion reports.'

$progressStart = $stepper.IndexOf('static void rtpa_stepper_update_progress_locked')
$progressEnd = $stepper.IndexOf('static rt_uint32_t rtpa_stepper_stop_locked', $progressStart)
if (($progressStart -lt 0) -or ($progressEnd -lt 0)) {
    throw 'Stepper progress function is missing.'
}
$progress = $stepper.Substring($progressStart, $progressEnd - $progressStart)
$turntableStart = $progress.IndexOf(
    'if ((motor_id == RTPA_STEPPER_MOTOR_TURNTABLE) && motor->turntable_blind_move)'
)
$turntableEnd = $progress.IndexOf('if (motor->pulse_blind_move)', $turntableStart)
if (($turntableStart -lt 0) -or ($turntableEnd -lt 0)) {
    throw 'Turntable protected completion block is missing.'
}
$turntableBlind = $progress.Substring($turntableStart, $turntableEnd - $turntableStart)

if ($turntableBlind -match 'rtpa_mks_servo_can_read_move_status') {
    throw 'Turntable blind completion must not consume asynchronous F5 frames from the shared CAN RX FIFO.'
}
Require-Text $turntableBlind '!rtpa_tick_reached\(now,\s*motor->turntable_blind_done_tick\)[\s\S]*?return\s*;' `
    'Turntable blind wait must return without probing the CAN RX FIFO.'
Require-Text $turntableBlind 'rtpa_stepper_feedback_update_locked\(motor_id,\s*now,\s*RT_FALSE\)' `
    'Turntable completion must query position feedback after the blind wait.'
Require-Text $turntableBlind 'delta\s*<=\s*tolerance[\s\S]*?rtpa_stepper_finish_move_locked' `
    'Turntable completion must require verified position feedback within tolerance.'
if ($turntableBlind -match 'actual_position_counts\s*=\s*motor->target_position_counts') {
    throw 'Turntable completion must not synthesize actual position from the target.'
}

Require-Text $stepper 'RTPA_MKS_TURNTABLE_FULL_TURN_COUNTS[\s\S]*360LL[\s\S]*RTPA_MKS_TURNTABLE_COUNTS_PER_DEGREE' `
    'Turntable feedback expansion must derive one full platform turn from the installed 4096 counts/degree scale.'
Require-Text $stepper 'rtpa_stepper_unwrap_turntable_feedback_locked' `
    'Turntable feedback must be expanded to the nearest equivalent coordinate before completion checks.'
$commitStart = $stepper.LastIndexOf('static rt_bool_t rtpa_stepper_commit_hardware_position_locked')
$commitEnd = $stepper.IndexOf('static rt_uint8_t rtpa_stepper_linear_f5_checksum', $commitStart)
if (($commitStart -lt 0) -or ($commitEnd -lt 0)) {
    throw 'The centralized hardware position commit function is missing.'
}
$positionCommit = $stepper.Substring($commitStart, $commitEnd - $commitStart)
Require-Text $positionCommit 'rtpa_stepper_axis_is_turntable\(motor_id\)[\s\S]*rtpa_stepper_unwrap_turntable_feedback_locked[\s\S]*actual_position_counts\s*=\s*logical_counts' `
    'The production hardware-evidence path must unwrap turntable feedback before storing actual_position_counts.'
Require-Text $stepper 'rtpa_stepper_feedback_update_locked[\s\S]*rtpa_stepper_commit_hardware_position_locked' `
    'Normal motion feedback must use the centralized hardware-evidence commit path.'

$countsPerDegree = 4096L
$fullTurnCounts = 360L * $countsPerDegree
$rawMinus90 = -90L * $countsPerDegree
$target270 = 270L * $countsPerDegree
$expanded = $rawMinus90 + $fullTurnCounts
if ($expanded -ne $target270) {
    throw 'The captured -90 degree feedback must expand exactly to the 270 degree hardware target.'
}
if (($target270 - (180L * $countsPerDegree)) -ne (90L * $countsPerDegree)) {
    throw 'scan4 step 4 must be a +90 degree move from 180 to expanded 270, not a full-turn move.'
}

Write-Host 'Turntable completion static tests passed.'
