$ErrorActionPreference = 'Stop'

$root = Resolve-Path (Join-Path $PSScriptRoot '..\..\..\..')
$stepperPath = Join-Path $root 'bsp\rockchip\rk3588-64\applications\rtpa_stepper.c'
$mksPath = Join-Path $root 'bsp\rockchip\rk3588-64\applications\rtpa_mks_servo_can.c'

$stepper = Get-Content $stepperPath -Raw
$mks = Get-Content $mksPath -Raw

function Get-FunctionSlice(
    [string]$text,
    [string]$startMarker,
    [string]$endMarker,
    [string]$description
) {
    $start = $text.LastIndexOf($startMarker)
    if ($start -lt 0) {
        throw "$description start marker is missing."
    }

    $end = $text.IndexOf($endMarker, $start + $startMarker.Length)
    if ($end -lt 0) {
        throw "$description end marker is missing."
    }

    return $text.Substring($start, $end - $start)
}

$statusSend = Get-FunctionSlice `
    $mks `
    'static int rtpa_mks_send_checked_with_status' `
    'static int rtpa_mks_send_home_limit_checked' `
    'checked status send helper'

if ($statusSend -notmatch 'payload\[0\]\s*==\s*RTPA_MKS_CMD_MOVE_ABS') {
    throw 'F5 status timeout must have an explicit absolute-move uncertain-dispatch path.'
}
if ($statusSend -notmatch '\*status_out\s*=\s*1U') {
    throw 'F5 status timeout must publish accepted/pending status=1 so it is never confused with completion.'
}
if ($statusSend -match '\*status_out\s*=\s*2U') {
    throw 'F5 status timeout must not synthesize completion status=2.'
}
if ($statusSend -notmatch 'return\s+RT_EOK') {
    throw 'F5 status timeout must not reject an otherwise successful idempotent absolute dispatch.'
}
if ($statusSend -match 'payload\[0\]\s*==\s*RTPA_MKS_CMD_MOVE_REL[\s\S]{0,220}return\s+RT_EOK') {
    throw 'F4 relative motion must never inherit the F5 uncertain-dispatch acceptance path.'
}

$progress = Get-FunctionSlice `
    $stepper `
    'static void rtpa_stepper_update_progress_locked' `
    'static rt_uint32_t rtpa_stepper_stop_locked' `
    'stepper progress function'

$linearBlindStart = $progress.IndexOf(
    'if ((motor_id == RTPA_STEPPER_MOTOR_LINEAR) && motor->linear_blind_move)'
)
if ($linearBlindStart -lt 0) {
    throw 'Linear protected completion block is missing.'
}
$linearBlind = $progress.Substring($linearBlindStart)

if ($linearBlind -notmatch 'progress_delta\s*<\s*RTPA_MKS_LINEAR_NO_PROGRESS_MIN_DELTA_COUNTS[\s\S]*?rtpa_stepper_retry_absolute_move_locked\(motor_id,\s*now\)') {
    throw 'A no-progress F5 dispatch must use the bounded absolute-target retry path before faulting.'
}
$mismatchStart = $linearBlind.IndexOf('linear feedback mismatch after blind wait')
if ($mismatchStart -lt 0) {
    throw 'Linear blind completion mismatch branch is missing.'
}
$mismatchBlock = $linearBlind.Substring($mismatchStart, [Math]::Min(3000, $linearBlind.Length - $mismatchStart))
if ($mismatchBlock -notmatch 'rtpa_stepper_linear_driver_stopped_locked\(motor_id,[\s\S]*?rtpa_stepper_retry_absolute_move_locked\(motor_id,\s*now\)') {
    throw 'A stopped linear axis outside tolerance must resend the bounded absolute F5 target instead of polling forever.'
}
if ($stepper -notmatch '#define\s+RTPA_MKS_MOVE_RESEND_LIMIT\s+3U') {
    throw 'F5 recovery must retain a finite resend limit of three attempts.'
}

$retry = Get-FunctionSlice `
    $stepper `
    'static rt_bool_t rtpa_stepper_retry_absolute_move_locked' `
    'static void rtpa_stepper_finish_move_locked' `
    'absolute retry function'

if ($retry -notmatch '!motor->move_dispatch_absolute') {
    throw 'Retry must reject any command not recorded as absolute.'
}
if ($retry -notmatch 'motor->move_dispatch_pulse_rel') {
    throw 'Retry must reject pulse-relative commands.'
}
if ($retry -notmatch 'retry_counts\s*=\s*motor->move_dispatch_counts') {
    throw 'Retry must derive each bounded F5 target from the stored absolute target.'
}
if ($retry -notmatch 'motor_id\s*==\s*RTPA_STEPPER_MOTOR_TURNTABLE[\s\S]*retry_counts\s*\+=\s*1LL[\s\S]*retry_counts\s*-=\s*1LL[\s\S]*retry_counts\s*\+=\s*2LL') {
    throw 'Turntable F5 recovery must avoid resending the same silently ignored raw target.'
}
if ($retry -notmatch 'motor_id\s*==\s*RTPA_STEPPER_MOTOR_LINEAR[\s\S]*retry_counts\s*\+=\s*1LL[\s\S]*retry_counts\s*-=\s*1LL[\s\S]*retry_counts\s*\+=\s*2LL') {
    throw 'Linear F5 recovery must dither a silently ignored raw target within position tolerance.'
}
if ($retry -match 'rtpa_stepper_reboot_driver_locked') {
    throw 'An in-flight F5 retry must never reboot the driver and destroy its absolute position origin.'
}
if ($retry -notmatch 'rtpa_mks_servo_can_move_start\(&motor->cfg,\s*RT_TRUE,\s*retry_counts') {
    throw 'Retry must dispatch the selected bounded F5 retry target.'
}

$retryCountMarker = 'motor->move_resend_count++;'
$retryCountIndex = $retry.IndexOf($retryCountMarker)
$firstHardwareCallIndex = $retry.IndexOf('rtpa_stepper_enable_checked_locked')
if (($retryCountIndex -lt 0) -or
    ($firstHardwareCallIndex -lt 0) -or
    ($retryCountIndex -gt $firstHardwareCallIndex)) {
    throw 'Every F5 resend attempt, including a failed hardware dispatch, must consume the finite retry budget.'
}
if ([regex]::Matches($retry, [regex]::Escape($retryCountMarker)).Count -ne 1) {
    throw 'F5 resend attempt count must be incremented exactly once per helper invocation.'
}

Write-Host 'F5 ACK-loss recovery static tests passed.'
