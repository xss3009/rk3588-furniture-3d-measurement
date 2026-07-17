$ErrorActionPreference = 'Stop'

. (Join-Path $PSScriptRoot 'rtpa_test_paths.ps1')
$bspDir = Resolve-RtpaBspRoot -StartPath $PSScriptRoot
$stepperPath = Join-Path $bspDir 'applications\rtpa_stepper.c'
$mksPath = Join-Path $bspDir 'applications\rtpa_mks_servo_can.c'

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

function Get-BracedBlockAfter([string]$text, [string]$marker) {
    $markerIndex = $text.IndexOf($marker)
    if ($markerIndex -lt 0) { throw "Missing block marker: $marker" }
    $openIndex = $text.IndexOf('{', $markerIndex + $marker.Length)
    if ($openIndex -lt 0) { throw "Missing opening brace after: $marker" }
    $depth = 0
    for ($i = $openIndex; $i -lt $text.Length; $i++) {
        if ($text[$i] -eq '{') { $depth++ }
        elseif ($text[$i] -eq '}') {
            $depth--
            if ($depth -eq 0) { return $text.Substring($openIndex, $i - $openIndex + 1) }
        }
    }
    throw "Missing closing brace after: $marker"
}

$statusSend = Get-FunctionSlice `
    $mks `
    'static int rtpa_mks_send_checked_with_status' `
    'static int rtpa_mks_send_home_limit_checked' `
    'checked status send helper'

if ($statusSend -match 'payload\[0\]\s*==\s*RTPA_MKS_CMD_MOVE_ABS[\s\S]{0,900}\*status_out\s*=\s*1U') {
    throw 'F5 status timeout must not synthesize accepted/pending status=1.'
}
if ($statusSend -match 'F5 dispatch uncertain[\s\S]{0,200}return\s+RT_EOK') {
    throw 'F5 status timeout must not return synthetic transport success.'
}
if ($statusSend -match 'payload\[0\]\s*==\s*RTPA_MKS_CMD_MOVE_REL[\s\S]{0,900}\*status_out\s*=\s*1U') {
    throw 'F4 status timeout must not synthesize accepted status.'
}

$progress = Get-FunctionSlice `
    $stepper `
    'static void rtpa_stepper_update_progress_locked' `
    'static rt_uint32_t rtpa_stepper_stop_locked' `
    'stepper progress function'

$linearMarker = 'if ((motor_id == RTPA_STEPPER_MOTOR_LINEAR) && motor->linear_blind_move)'
$linearBlindStart = $progress.IndexOf($linearMarker)
if ($linearBlindStart -lt 0) {
    throw 'Linear protected completion block is missing.'
}
$linearBlind = Get-BracedBlockAfter $progress $linearMarker

if ($linearBlind -notmatch 'progress_delta\s*<\s*RTPA_MKS_LINEAR_NO_PROGRESS_MIN_DELTA_COUNTS[\s\S]*?linear F5 remains unconfirmed; STOP without redispatch[\s\S]*?rtpa_stepper_fail_motion_locked') {
    throw 'A no-progress linear F5 must STOP and fail without a second physical dispatch.'
}
if ($linearBlind -match 'rtpa_stepper_retry_absolute_move_locked\(motor_id,\s*now\)') {
    throw 'Linear blind completion must never enter the physical F5 resend helper.'
}
$mismatchStart = $linearBlind.IndexOf('linear feedback mismatch after blind wait')
if ($mismatchStart -lt 0) {
    throw 'Linear blind completion mismatch branch is missing.'
}
$mismatchBlock = $linearBlind.Substring($mismatchStart, [Math]::Min(3000, $linearBlind.Length - $mismatchStart))
if ($mismatchBlock -notmatch 'rtpa_stepper_linear_driver_stopped_locked\(motor_id,[\s\S]*?STOP without F5 redispatch[\s\S]*?rtpa_stepper_fail_motion_locked') {
    throw 'A stopped linear axis outside tolerance must fail safely without resending F5.'
}
if ($stepper -notmatch '#define\s+RTPA_MKS_MOVE_RESEND_LIMIT\s+3U') {
    throw 'F5 recovery must retain a finite resend limit of three attempts.'
}

$retry = Get-FunctionSlice `
    $stepper `
    'static rt_bool_t rtpa_stepper_retry_absolute_move_locked' `
    'static void rtpa_stepper_finish_move_locked' `
    'absolute retry function'

if ($retry -notmatch 'motor_id\s*!=\s*RTPA_STEPPER_MOTOR_TURNTABLE[\s\S]{0,260}return\s+RT_FALSE') {
    throw 'The physical absolute retry helper must reject the linear axis before CAN dispatch.'
}
if ($retry -notmatch '!motor->move_dispatch_absolute') {
    throw 'Retry must reject any command not recorded as absolute.'
}
if ($retry -notmatch 'motor->move_dispatch_pulse_rel') {
    throw 'Retry must reject pulse-relative commands.'
}
if ($retry -notmatch 'retry_counts\s*=\s*motor->move_dispatch_counts') {
    throw 'Retry must derive each bounded F5 target from the stored absolute target.'
}
if ($retry -notmatch 'retry_counts\s*\+=\s*1LL[\s\S]*retry_counts\s*-=\s*1LL[\s\S]*retry_counts\s*\+=\s*2LL') {
    throw 'Turntable F5 recovery must avoid resending the same silently ignored raw target.'
}
if ($retry -match 'RTPA_STEPPER_MOTOR_LINEAR|absolute-retry-enable|f5-inflight-retry') {
    throw 'Turntable retry code must not retain any hidden linear F5 resend path.'
}
if ($retry -match 'rtpa_stepper_reboot_driver_locked') {
    throw 'An in-flight F5 retry must never reboot the driver and destroy its absolute position origin.'
}
if ($retry -notmatch 'rtpa_mks_servo_can_move_start\(&motor->cfg,\s*RT_TRUE,\s*retry_counts') {
    throw 'Retry must dispatch the selected bounded F5 retry target.'
}

$retryCountMarker = 'motor->move_resend_count++;'
$retryCountIndex = $retry.IndexOf($retryCountMarker)
$firstHardwareCallIndex = $retry.IndexOf('rtpa_mks_servo_can_move_start')
if (($retryCountIndex -lt 0) -or
    ($firstHardwareCallIndex -lt 0) -or
    ($retryCountIndex -gt $firstHardwareCallIndex)) {
    throw 'Every F5 resend attempt, including a failed hardware dispatch, must consume the finite retry budget.'
}
if ([regex]::Matches($retry, [regex]::Escape($retryCountMarker)).Count -ne 1) {
    throw 'F5 resend attempt count must be incremented exactly once per helper invocation.'
}

Write-Host 'F5 ACK-loss recovery static tests passed.'
