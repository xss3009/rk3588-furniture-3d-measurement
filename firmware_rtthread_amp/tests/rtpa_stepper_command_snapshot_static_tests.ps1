$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$stepperPath = Join-Path $root 'applications\rtpa_stepper.c'
$stepper = Get-Content -Raw -LiteralPath $stepperPath

function Slice([string]$text, [string]$startMarker, [string]$endMarker, [string]$name) {
    $start = $text.LastIndexOf($startMarker)
    if ($start -lt 0) { throw "$name start marker is missing." }
    $end = $text.IndexOf($endMarker, $start + $startMarker.Length)
    if ($end -lt 0) { throw "$name end marker is missing." }
    return $text.Substring($start, $end - $start)
}

function Require([string]$text, [string]$pattern, [string]$message) {
    if ($text -notmatch $pattern) { throw $message }
}

function Require-Order([string]$text, [string[]]$markers, [string]$message) {
    $offset = 0
    foreach ($marker in $markers) {
        $index = $text.IndexOf($marker, $offset)
        if ($index -lt 0) { throw "$message Missing or out of order: $marker" }
        $offset = $index + $marker.Length
    }
}

$poll = Slice $stepper `
    'void rtpa_stepper_poll(void)' `
    'static void rtpa_stepper_startup_stop_monitor_locked' `
    'stepper poll'
$homeFn = Slice $stepper `
    'static rt_uint32_t rtpa_stepper_home_locked' `
    'static rt_uint32_t rtpa_stepper_set_zero_locked' `
    'HOME command'

Require $poll 'struct\s+rtpa_stepper_cmd\s+cmd_snapshot\s*;' `
    'Stepper poll must process an immutable local command snapshot.'
Require-Order $poll @(
    'seq = block->cmd.seq',
    'rtpa_shm_barrier()',
    'cmd_snapshot = block->cmd',
    'rtpa_shm_barrier()',
    'rtpa_stepper_process_cmd_locked(&cmd_snapshot)'
) 'Stepper poll must snapshot the shared ABI command between memory barriers before a blocking handler.'
if ($poll -match 'rtpa_stepper_process_cmd_locked\s*\(\s*&block->cmd\s*\)') {
    throw 'Stepper poll must never retain a pointer to the Linux-writable command slot while blocking.'
}

Require $homeFn 'rt_uint32_t\s+motor_id\s*;' `
    'HOME must capture its validated motor index before any blocking CAN operation.'
Require-Order $homeFn @(
    'motor_id = cmd->motor',
    'if (motor_id >= RTPA_STEPPER_MOTOR_COUNT)',
    'motor = &g_motors[motor_id]',
    '"home-active-report"',
    'if (!motor->home_limit_configured_this_boot)',
    'rtpa_mks_servo_can_read_home_limit_once',
    'motor->home_limit_write_attempted_this_boot = RT_TRUE',
    'rtpa_mks_servo_can_set_home_limit_once',
    'home_limit_status != 1U',
    'motor->home_limit_configured_this_boot = RT_TRUE',
    'linear_home_failed:',
    'motor = &g_motors[motor_id]'
) 'HOME failure handling must use the entry-captured motor index after a one-shot 94H ACK failure.'
if ([regex]::Matches($homeFn, 'cmd->motor').Count -ne 1) {
    throw 'HOME must not reread a mutable command motor field after its entry snapshot.'
}

$failure = $homeFn.Substring($homeFn.LastIndexOf('linear_home_failed:'))
Require $failure 'rtpa_stepper_status_write\s*\(\s*motor_id\s*\)\s*;[\s\S]*return\s+motor->last_result\s*;' `
    'A synchronous HOME setup timeout must publish a failure and return normally.'
if ($failure -match 'rtpa_mks_servo_can_home_once|rt_hw_cpu_shutdown|RT_ASSERT') {
    throw 'A pre-91H HOME failure must not dispatch HOME or terminate the AMP.'
}
if ([regex]::Matches($homeFn, 'rtpa_mks_servo_can_read_home_limit_once\s*\(').Count -ne 1 -or
    [regex]::Matches($homeFn, 'rtpa_mks_servo_can_set_home_limit_once\s*\(').Count -ne 1) {
    throw 'HOME must use one persisted 94H read and one guarded physical write call site.'
}

Write-Host 'Stepper shared-command snapshot and guarded 94H failure static tests passed.'
