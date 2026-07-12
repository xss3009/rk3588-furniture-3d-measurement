$ErrorActionPreference = 'Stop'

$root = Resolve-Path (Join-Path $PSScriptRoot '..\..\..\..')
$stepperPath = Join-Path $root 'bsp\rockchip\rk3588-64\applications\rtpa_stepper.c'
$stepper = Get-Content -LiteralPath $stepperPath -Raw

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

$retry = Get-FunctionSlice `
    $stepper `
    'static rt_bool_t rtpa_stepper_retry_absolute_move_locked' `
    'static void rtpa_stepper_finish_move_locked' `
    'generic absolute retry function'

if ($retry -match 'motor_id\s*!=\s*RTPA_STEPPER_MOTOR_(LINEAR|TURNTABLE)') {
    throw 'The absolute retry helper must not reject either controlled CAN axis.'
}
if ($retry -notmatch '!motor->move_dispatch_absolute') {
    throw 'The retry helper must reject commands that were not dispatched as absolute.'
}
if ($retry -notmatch 'motor->move_dispatch_pulse_rel') {
    throw 'The retry helper must reject the disabled pulse-relative command path.'
}
if ($retry -notmatch 'rt_int64_t\s+retry_counts') {
    throw 'The retry helper must keep a separate raw F5 retry target.'
}
if ($retry -notmatch 'retry_counts\s*=\s*motor->move_dispatch_counts') {
    throw 'Every retry must start from the original stored absolute target.'
}
if ($retry -notmatch 'motor_id\s*==\s*RTPA_STEPPER_MOTOR_TURNTABLE[\s\S]*motor->move_resend_count\s*==\s*1U[\s\S]*retry_counts\s*\+=\s*1LL[\s\S]*motor->move_resend_count\s*==\s*2U[\s\S]*retry_counts\s*-=\s*1LL[\s\S]*retry_counts\s*\+=\s*2LL') {
    throw 'Turntable retries must dither silent F5 targets by +1, -1, then +2 counts.'
}
if ($retry -notmatch 'rtpa_mks_servo_can_move_start\(&motor->cfg,\s*RT_TRUE,\s*retry_counts') {
    throw 'The retry helper must dispatch the bounded retry target.'
}
if ($retry -match 'motor->target_position_counts\s*=') {
    throw 'Retry dithering must not change the original completion target.'
}
if ($retry -notmatch 'motor_id\s*==\s*RTPA_STEPPER_MOTOR_TURNTABLE[\s\S]*turntable_blind_wait_ms[\s\S]*turntable_blind_move\s*=\s*RT_TRUE') {
    throw 'A turntable retry must re-arm the protected turntable completion window.'
}
if ($retry -notmatch 'motor_id\s*==\s*RTPA_STEPPER_MOTOR_LINEAR[\s\S]*linear_blind_wait_ms[\s\S]*linear_blind_move\s*=\s*RT_TRUE') {
    throw 'The existing protected linear retry window must remain intact.'
}

$progress = Get-FunctionSlice `
    $stepper `
    'static void rtpa_stepper_update_progress_locked' `
    'static rt_uint32_t rtpa_stepper_stop_locked' `
    'stepper progress function'

if ($progress -notmatch 'move_resend_count\s*<\s*RTPA_MKS_MOVE_RESEND_LIMIT[\s\S]*rtpa_stepper_retry_absolute_move_locked\(motor_id,\s*now\)') {
    throw 'Unchanged verified feedback must invoke the generic absolute-target retry helper.'
}
if ($progress -notmatch '!motor->move_dispatch_absolute\s*\|\|\s*motor->move_dispatch_pulse_rel[\s\S]{0,220}move_resend_count\s*=\s*RTPA_MKS_MOVE_RESEND_LIMIT') {
    throw 'Only non-idempotent relative/pulse commands may disable automatic resend.'
}
if ($stepper -notmatch '#define\s+RTPA_MKS_MOVE_RESEND_LIMIT\s+3U') {
    throw 'Absolute F5 retries must remain bounded to three attempts.'
}

Write-Host 'Turntable absolute retry static tests passed.'
