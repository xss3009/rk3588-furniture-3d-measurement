$ErrorActionPreference = 'Stop'

$root = Resolve-Path (Join-Path $PSScriptRoot '..\..\..\..')
$stepperPath = Join-Path $root 'bsp\rockchip\rk3588-64\applications\rtpa_stepper.c'
$stepper = Get-Content $stepperPath -Raw

if ($stepper -notmatch '#define\s+RTPA_MKS_LINEAR_HOME_WAIT_MIN_MS\s+1000U') {
    throw 'Linear HOME must keep a one-second minimum verification delay.'
}
if ($stepper -notmatch '#define\s+RTPA_MKS_LINEAR_HOME_WAIT_MARGIN_MS\s+1000U') {
    throw 'Linear HOME must include a one-second arrival margin.'
}
if ($stepper -notmatch 'static\s+rt_uint32_t\s+rtpa_stepper_linear_home_wait_ms\s*\(') {
    throw 'Linear HOME needs a distance-aware wait calculator.'
}
if ($stepper -notmatch 'home_start_position_counts[\s\S]{0,500}RTPA_MKS_LINEAR_HOME_SPEED_RPM') {
    throw 'The HOME wait calculator must use the captured start position and configured HOME speed.'
}
if ($stepper -notmatch 'wait_ms\s*>\s*g_mks_linear_home_assume_done_ms[\s\S]{0,200}wait_ms\s*=\s*g_mks_linear_home_assume_done_ms') {
    throw 'The adaptive HOME wait must remain capped by the configured maximum.'
}
if ($stepper -notmatch 'rtpa_stepper_linear_home_wait_ms\(motor->home_start_position_counts,\s*motor->home_start_zero_valid\)') {
    throw 'Linear HOME polling must include whether the captured position is trusted.'
}
if ($stepper -notmatch 'if\s*\(!home_start_zero_valid\)[\s\S]{0,160}return\s+g_mks_linear_home_assume_done_ms') {
    throw 'Linear HOME must use the full configured wait when a driver reboot made the start position untrusted.'
}
if ($stepper -match 'motor->start_tick\s*\+\s*rtpa_stepper_ms_to_tick\(g_mks_linear_home_assume_done_ms\)') {
    throw 'Linear HOME must not blindly wait the full configured maximum at every height.'
}

Write-Host 'Linear HOME adaptive-wait static tests passed.'
