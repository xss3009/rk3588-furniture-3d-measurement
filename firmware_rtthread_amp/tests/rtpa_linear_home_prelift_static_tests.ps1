$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$path = Join-Path $root 'applications/rtpa_stepper.c'
$text = Get-Content -Raw -LiteralPath $path

if ($text -match 'RTPA_MKS_LINEAR_HOME_PRELIFT|rtpa_stepper_linear_home_prelift_locked|rtpa_stepper_linear_home_align_unknown_position_locked') {
    throw 'Height HOME must not retain temporary-zero, unknown-alignment, or pre-lift code.'
}

$start = $text.LastIndexOf('static rt_uint32_t rtpa_stepper_home_locked')
$end = $text.IndexOf('static rt_uint32_t rtpa_stepper_set_zero_locked', $start)
if (($start -lt 0) -or ($end -lt 0)) {
    throw 'Unable to isolate the height HOME function.'
}
$homeFunction = $text.Substring($start, $end - $start)
$linearStart = $homeFunction.IndexOf('/* Linear mechanical origin HOME')
if ($linearStart -lt 0) {
    throw 'Linear mechanical origin HOME marker is missing.'
}
$linear = $homeFunction.Substring($linearStart)

foreach ($forbidden in @(
    'rtpa_mks_servo_can_set_zero',
    'rtpa_mks_servo_can_read_position_error',
    'rtpa_mks_servo_can_move',
    'rtpa_mks_servo_can_enable(',
    'rtpa_mks_servo_can_read_stall_once',
    'rtpa_mks_servo_can_clear_stall_once',
    'rtpa_stepper_prepare_motor_locked',
    'rtpa_stepper_linear_motion_preflight_locked'
)) {
    if ($linear.Contains($forbidden)) {
        throw "Height HOME must not use $forbidden."
    }
}

if ($linear -notmatch 'rtpa_mks_servo_can_disable_once[\s\S]*rt_thread_mdelay\(RTPA_MKS_HOME_DISABLE_SETTLE_MS\)[\s\S]*"home-active-report"[\s\S]*rtpa_mks_servo_can_set_home_params[\s\S]*if\s*\(!motor->home_limit_configured_this_boot\)[\s\S]*rtpa_mks_servo_can_read_home_limit_once[\s\S]*if\s*\(motor->home_limit_write_attempted_this_boot\)[\s\S]*home_limit_write_attempted_this_boot\s*=\s*RT_TRUE[\s\S]*rtpa_mks_servo_can_set_home_limit_once[\s\S]*home_limit_status\s*!=\s*1U[\s\S]*home_limit_configured_this_boot\s*=\s*RT_TRUE[\s\S]*rtpa_mks_servo_can_read_home_status[\s\S]*rtpa_mks_servo_can_enable_once[\s\S]*rtpa_mks_servo_can_home_once') {
    throw 'Height HOME must use strict disable ACK/settle/configuration, strict F3 enable ACK, then one direct 91H without 3EH/3DH.'
}
if ($linear -match '"home-config-read"') {
    throw 'Height HOME must not return to mode00 before 90H/94H/3BH.'
}
if ($linear -notmatch 'rtpa_stepper_set_reply_mode_locked\(motor_id,\s*RT_TRUE,\s*RT_TRUE,\s*RT_FALSE,\s*RT_FALSE,\s*"home-active-report"[\s\S]*rtpa_mks_servo_can_set_home_params') {
    throw 'Height HOME must require a real active-report ACK before 90H and all later HOME traffic.'
}
if ([regex]::Matches($linear, 'rtpa_mks_servo_can_read_home_limit_once\s*\(').Count -ne 1 -or
    [regex]::Matches($linear, 'rtpa_mks_servo_can_set_home_limit_once\s*\(').Count -ne 1) {
    throw 'Height HOME must contain one persisted 94H read and one guarded physical write call site.'
}
if ($linear -match 'home_limit_(?:write_attempted|configured)_this_boot\s*=\s*RT_FALSE') {
    throw 'Height HOME must not re-arm either per-RT-boot 94H state bit.'
}
if ($linear -notmatch 'motor->zero_valid\s*=\s*RT_FALSE[\s\S]*rtpa_mks_servo_can_home_once') {
    throw 'Height zero must remain invalid until mechanical HOME has been dispatched and completed.'
}

Write-Host 'Linear HOME no-prelift and read-before-optional-94H static tests passed.'
