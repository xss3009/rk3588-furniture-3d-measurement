$ErrorActionPreference = 'Stop'

. (Join-Path $PSScriptRoot 'rtpa_test_paths.ps1')
$bspDir = Resolve-RtpaBspRoot -StartPath $PSScriptRoot
$stepperPath = Join-Path $bspDir 'applications\rtpa_stepper.c'
$stepper = Get-Content $stepperPath -Raw

if ($stepper -notmatch '#define\s+RTPA_MKS_LINEAR_HOME_WAIT_MIN_MS\s+1000U') {
    throw 'Linear HOME must keep a one-second minimum verification delay.'
}
if ($stepper -notmatch '#define\s+RTPA_MKS_LINEAR_HOME_WAIT_MARGIN_MS\s+1000U') {
    throw 'Linear HOME must include a one-second arrival margin.'
}
if ($stepper -match 'static\s+rt_uint32_t\s+rtpa_stepper_linear_home_wait_ms\s*\(') {
    throw 'Direct F1 HOME must not use a predicted blind completion wait.'
}
if ($stepper -notmatch 'rtpa_stepper_linear_home_run_status_update_locked[\s\S]*rtpa_mks_servo_can_read_run_status') {
    throw 'Linear HOME must poll physical F1 run status instead of predicting completion.'
}
if ($stepper -notmatch 'home_seen_run_status_5[\s\S]*RTPA_MKS_RUN_STATUS_STOPPED[\s\S]*rtpa_stepper_complete_linear_home_locked') {
    throw 'Linear HOME completion must be driven by the observed F1 5-to-1 transition.'
}
if ($stepper -notmatch 'home F1 observation timeout[\s\S]*rtpa_stepper_fail_motion_locked') {
    throw 'Linear HOME F1 observation must remain bounded by the command timeout.'
}

Write-Host 'Linear HOME F1-driven bounded-wait static tests passed.'
