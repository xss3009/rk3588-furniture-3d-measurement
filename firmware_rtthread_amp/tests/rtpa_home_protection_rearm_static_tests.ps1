$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$stepperPath = Join-Path $root 'applications/rtpa_stepper.c'
$stepper = Get-Content -Raw -LiteralPath $stepperPath

function Require-Text([string]$text, [string]$pattern, [string]$message) {
    if ($text -notmatch $pattern) {
        throw $message
    }
}

$completeStart = $stepper.LastIndexOf('static rt_bool_t rtpa_stepper_complete_linear_home_locked(')
$completeEnd = $stepper.IndexOf('static rt_bool_t rtpa_stepper_recover_driver_locked(', $completeStart)
if (($completeStart -lt 0) -or ($completeEnd -lt 0)) {
    throw 'Linear HOME completion function markers are missing.'
}
$complete = $stepper.Substring($completeStart, $completeEnd - $completeStart)
Require-Text $complete `
    'home_protocol_complete' `
    'Direct HOME completion must require authoritative protocol evidence.'
Require-Text $complete `
    'rtpa_mks_servo_can_read_run_status[\s\S]*RTPA_MKS_RUN_STATUS_STOPPED' `
    'Direct HOME completion must still require final F1 stopped evidence.'
if ($complete -match '!motor->home_seen_run_status_5') {
    throw 'Direct HOME completion must not require observing transient F1 status=5.'
}
if ($complete -match 'rtpa_stepper_rearm_home_endpoint_locked|rtpa_mks_servo_can_clear_stall|rtpa_stepper_enable_checked_locked|rtpa_mks_servo_can_read_position_error') {
    throw 'Direct F1 HOME completion must not execute legacy endpoint rearm or 39H recovery.'
}

Write-Host 'Mechanical HOME direct-completion no-rearm static tests passed.'
