$ErrorActionPreference = 'Stop'

$repoRoot = Split-Path -Parent (Split-Path -Parent (Split-Path -Parent (Split-Path -Parent $PSScriptRoot)))
$stepperPath = Join-Path $repoRoot 'bsp\rockchip\rk3588-64\applications\rtpa_stepper.c'
$stepper = Get-Content -Raw -LiteralPath $stepperPath

$watchdogMatch = [regex]::Match(
    $stepper,
    'static\s+void\s+rtpa_stepper_watchdog_axis_locked\(rt_uint32_t motor_id, rt_tick_t now\)\s*\{(?<body>[\s\S]*?)static\s+rt_bool_t\s+rtpa_stepper_axis_is_turntable'
)
if (-not $watchdogMatch.Success) {
    throw 'Stepper axis watchdog function is missing.'
}
$watchdog = $watchdogMatch.Groups['body'].Value

if ($watchdog -match 'rtpa_stepper_probe_driver_error_locked') {
    throw 'Idle axis watchdog must not send the unsupported optional 0x3E stall query.'
}
if ($watchdog -notmatch 'rtpa_stepper_probe_axis_online_locked\(motor_id,\s*"watchdog-run-status"\)') {
    throw 'Idle axis watchdog must use the lightweight F1 run-status liveness probe for every CAN axis.'
}

$onlineMatch = [regex]::Match(
    $stepper,
    'static\s+rt_bool_t\s+rtpa_stepper_probe_axis_online_locked\(rt_uint32_t motor_id,\s*const char \*reason\)\s*\{(?<body>[\s\S]*?)static\s+void\s+rtpa_stepper_watchdog_axis_locked'
)
if (-not $onlineMatch.Success) {
    throw 'Stepper online liveness probe function is missing.'
}
$onlineProbe = $onlineMatch.Groups['body'].Value
if ($onlineProbe -notmatch 'rtpa_mks_servo_can_read_run_status') {
    throw 'Idle liveness probe must use F1 run status.'
}
if ($onlineProbe -match 'rtpa_mks_servo_can_read_position') {
    throw 'Idle liveness probe must not consume the MKS 0x31 position channel.'
}

$match = [regex]::Match(
    $stepper,
    'static\s+rt_uint32_t\s+rtpa_stepper_probe_driver_error_locked\(rt_uint32_t motor_id, const char \*reason\)(?<body>[\s\S]*?)static\s+rt_bool_t\s+rtpa_stepper_probe_axis_online_locked'
)
if (-not $match.Success) {
    throw 'MKS optional stall-status probe function is missing.'
}
$probe = $match.Groups['body'].Value

if ($probe -match 'if\s*\(\s*ret\s*!=\s*RT_EOK\s*\)\s*\{\s*motor->can_error_count\+\+') {
    throw 'Optional 0x3E failure increments CAN errors before fallback health is known.'
}
if ($probe -notmatch 'rtpa_stepper_position_probe_fallback_locked[\s\S]*fallback_ok') {
    throw 'Optional 0x3E failure must record whether the position fallback recovered the probe.'
}
if ($probe -notmatch 'fallback_ok[\s\S]*ret\s*!=\s*-RT_ETIMEOUT[\s\S]*motor->can_error_count\+\+') {
    throw 'Recovered non-timeout 0x3E protocol failures must still increment CAN errors.'
}
if ($probe -notmatch 'fallback_ok[\s\S]*RTPA_STEPPER_RESULT_OK[\s\S]*motor->can_error_count\+\+[\s\S]*RTPA_STEPPER_RESULT_HW_ERROR') {
    throw 'A failed 0x3E query with failed fallback must increment CAN errors and return hardware error.'
}
if ($probe -notmatch 'motor->stall_status\s*=\s*stall_status[\s\S]*stall_status\s*==\s*0U[\s\S]*rtpa_stepper_mark_stall_fault_locked[\s\S]*rtpa_stepper_recover_driver_locked') {
    throw 'A valid nonzero 0x3E status must still enter driver recovery.'
}

Write-Host 'RT optional stall-status probe static tests passed.'
