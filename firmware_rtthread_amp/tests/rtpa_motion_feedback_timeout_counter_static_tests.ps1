$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$source = Get-Content -Raw (Join-Path $root 'applications\rtpa_stepper.c')
$start = $source.IndexOf('static rt_bool_t rtpa_stepper_feedback_update_locked')
$end = $source.IndexOf('static void rtpa_stepper_home_fallback_update_locked', $start)
if ($start -lt 0 -or $end -le $start) {
    throw 'Unable to locate rtpa_stepper_feedback_update_locked.'
}
$fn = $source.Substring($start, $end - $start)

if ($fn -notmatch 'ret\s*!=\s*-RT_ETIMEOUT[\s\S]{0,180}motor->can_error_count\+\+') {
    throw 'Recoverable motion read-position timeout must not increment permanent CAN error count.'
}
if ($fn -notmatch 'motor->feedback_fail_count\+\+') {
    throw 'Transient feedback timeout must still advance the bounded feedback failure detector.'
}
if ($fn -notmatch 'motor->last_error\s*=\s*\(rt_uint32_t\)\(-ret\)') {
    throw 'Transient feedback timeout must remain observable through last_error while pending.'
}
if ($fn -notmatch 'CAN error count unchanged') {
    throw 'Transient feedback timeout handling must emit an explicit counter policy diagnostic.'
}

$probeStart = $source.LastIndexOf('static rt_bool_t rtpa_stepper_probe_axis_online_locked')
$probeEnd = $source.IndexOf('static void rtpa_stepper_watchdog_axis_locked', $probeStart)
if ($probeStart -lt 0 -or $probeEnd -le $probeStart) {
    throw 'Unable to locate rtpa_stepper_probe_axis_online_locked.'
}
$probeFn = $source.Substring($probeStart, $probeEnd - $probeStart)
if ($probeFn -notmatch 'ret\s*!=\s*-RT_ETIMEOUT[\s\S]{0,500}motor->can_error_count\+\+') {
    throw 'Recoverable idle F1 watchdog timeout must not increment permanent CAN error count.'
}
if ($probeFn -notmatch 'watchdog timeout is recoverable; CAN error count unchanged') {
    throw 'Idle F1 watchdog timeout must emit an explicit recoverable-counter diagnostic.'
}

Write-Host 'Motion feedback timeout counter static tests passed.'
