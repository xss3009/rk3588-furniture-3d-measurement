$ErrorActionPreference = 'Stop'

. (Join-Path $PSScriptRoot 'rtpa_test_paths.ps1')
$bspDir = Resolve-RtpaBspRoot -StartPath $PSScriptRoot
$stepperPath = Join-Path $bspDir 'applications\rtpa_stepper.c'
$stepper = Get-Content $stepperPath -Raw

if ($stepper -notmatch '#define\s+RTPA_MKS_LINEAR_MOVE_ASSUME_MARGIN_MS\s+1500U') {
    throw 'Linear blind wait must include a 1500ms acceleration/deceleration and query-settle margin.'
}

if ($stepper -notmatch '#define\s+RTPA_MKS_LINEAR_FEEDBACK_RETRY_MS\s+1000U') {
    throw 'Linear completion feedback retries must use an explicit 1000ms backoff.'
}

$progressStart = $stepper.IndexOf('static void rtpa_stepper_update_progress_locked')
if ($progressStart -lt 0) {
    throw 'Stepper progress function is missing.'
}

$progressEnd = $stepper.IndexOf('static rt_uint32_t rtpa_stepper_stop_locked', $progressStart)
if ($progressEnd -lt 0) {
    throw 'Stepper progress function end marker is missing.'
}

$progress = $stepper.Substring($progressStart, $progressEnd - $progressStart)
$linearStart = $progress.IndexOf('if ((motor_id == RTPA_STEPPER_MOTOR_LINEAR) && motor->linear_blind_move)')
if ($linearStart -lt 0) {
    throw 'Linear blind completion block is missing.'
}

$linear = $progress.Substring($linearStart)

if ($linear -notmatch 'timed_out[\s\S]{0,260}rtpa_stepper_fail_motion_locked') {
    throw 'Linear blind completion must retain an explicit overall timeout while feedback retries remain protected.'
}

if ($linear -notmatch 'now\s*=\s*rt_tick_get\(\);\s*timed_out\s*=\s*rtpa_tick_reached\(now,\s*motor->timeout_tick\);[\s\S]{0,260}if\s*\(timed_out\)') {
    throw 'Linear completion must refresh the RT tick after a blocking position query before timeout and retry scheduling.'
}

if ($linear -notmatch 'linear_blind_done_tick\s*=\s*now\s*\+\s*rt_tick_from_millisecond\(\(rt_int32_t\)RTPA_MKS_LINEAR_FEEDBACK_RETRY_MS\)') {
    throw 'Failed or mismatched linear completion feedback must re-arm the protected blind retry deadline.'
}

if ($linear -notmatch 'next_feedback_tick\s*=\s*motor->linear_blind_done_tick') {
    throw 'Linear completion retry must keep normal 200ms feedback polling disabled until the protected retry deadline.'
}

if ($stepper -notmatch 'rtpa_stepper_feedback_update_locked\s*\(\s*rt_uint32_t\s+motor_id,\s*rt_tick_t\s+now,\s*rt_bool_t\s+force\s*\)') {
    throw 'Feedback update must expose an explicit force flag so the one-shot no-progress check cannot be starved by completion retry throttling.'
}

$feedbackUpdateStart = $stepper.IndexOf('static rt_bool_t rtpa_stepper_feedback_update_locked')
if ($feedbackUpdateStart -lt 0) {
    throw 'Stepper feedback update function is missing.'
}

$feedbackUpdateEnd = $stepper.IndexOf('static rt_bool_t rtpa_stepper_home_status_update_locked', $feedbackUpdateStart)
if ($feedbackUpdateEnd -lt 0) {
    throw 'Stepper feedback update function end marker is missing.'
}

$feedbackUpdate = $stepper.Substring($feedbackUpdateStart, $feedbackUpdateEnd - $feedbackUpdateStart)
if ($feedbackUpdate -notmatch 'if\s*\(\s*!force\s*&&\s*!rtpa_tick_reached\(now,\s*motor->next_feedback_tick\)\s*\)') {
    throw 'Only forced feedback reads may bypass next_feedback_tick throttling.'
}

$noProgressStart = $linear.IndexOf('if ((motor->linear_no_progress_check_tick != 0U)')
if ($noProgressStart -lt 0) {
    throw 'Linear no-progress check is missing.'
}

$noProgressEnd = $linear.IndexOf('/* linear blind move waiting:', $noProgressStart)
if ($noProgressEnd -lt 0) {
    throw 'Linear no-progress check end marker is missing.'
}

$noProgress = $linear.Substring($noProgressStart, $noProgressEnd - $noProgressStart)
if ($noProgress -notmatch 'rtpa_stepper_feedback_update_locked\(motor_id,\s*now,\s*RT_TRUE\)') {
    throw 'The one-shot linear no-progress check must force a fresh position read even when completion retry moved next_feedback_tick.'
}

if ($stepper -notmatch 'rtpa_stepper_feedback_update_locked\(motor_id,\s*now,\s*RT_FALSE\)') {
    throw 'Normal feedback paths must continue to use throttled reads.'
}

if ($linear -match 'linear_blind_move\s*=\s*RT_FALSE[\s\S]{0,120}next_feedback_tick\s*=\s*now') {
    throw 'Linear completion feedback failure must not drop into immediate 200ms polling/resend mode.'
}

Write-Host 'Linear completion feedback retry static tests passed.'
