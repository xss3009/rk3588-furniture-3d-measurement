$ErrorActionPreference = 'Stop'

$root = Resolve-Path (Join-Path $PSScriptRoot '..\..\..\..')
$path = Join-Path $root 'bsp\rockchip\rk3588-64\applications\rtpa_stepper.c'
$text = Get-Content $path -Raw

if ($text -notmatch '#define\s+RTPA_MKS_LINEAR_HOME_PRELIFT_UM\s+10000') {
    throw 'Untrusted low-end HOME must lift 10 mm away from the mechanical stop first.'
}
if ($text -notmatch '#define\s+RTPA_MKS_LINEAR_HOME_PRELIFT_ZERO_SETTLE_MS\s+500U') {
    throw 'The temporary zero command must settle for 500 ms before pre-lift motion.'
}
if ($text -notmatch '#define\s+RTPA_MKS_LINEAR_HOME_PRELIFT_RETRY_MS\s+2000U') {
    throw 'A no-progress pre-lift must retry once after two seconds.'
}
if ($text -notmatch 'static\s+rt_bool_t\s+rtpa_stepper_linear_home_prelift_locked\s*\(') {
    throw 'The low-end HOME pre-lift helper is missing.'
}

$helperStart = $text.LastIndexOf('static rt_bool_t rtpa_stepper_linear_home_prelift_locked')
$helperEnd = $text.IndexOf('static ', $helperStart + 20)
if (($helperStart -lt 0) -or ($helperEnd -lt 0)) {
    throw 'Unable to isolate the low-end HOME pre-lift helper.'
}
$helper = $text.Substring($helperStart, $helperEnd - $helperStart)

foreach ($required in @(
    'rtpa_mks_servo_can_set_zero',
    'rtpa_mks_servo_can_move_start',
    'rtpa_mks_servo_can_read_position',
    'rtpa_stepper_linear_driver_stopped_locked',
    'RTPA_MKS_LINEAR_TARGET_TOLERANCE_COUNTS'
)) {
    if (-not $helper.Contains($required)) {
        throw "HOME pre-lift helper must use $required."
    }
}

$setZero = $helper.IndexOf('rtpa_mks_servo_can_set_zero')
$settle = $helper.IndexOf('rt_thread_mdelay(RTPA_MKS_LINEAR_HOME_PRELIFT_ZERO_SETTLE_MS)')
$readback = $helper.IndexOf('rtpa_mks_servo_can_read_position')
$reenable = $helper.IndexOf('rtpa_stepper_enable_checked_locked')
$workMode = $helper.IndexOf('rtpa_mks_servo_can_set_work_mode')
$syncMode = $helper.IndexOf('rtpa_mks_servo_can_set_sync_enabled')
$move = $helper.IndexOf('rtpa_mks_servo_can_move_start')
if (($setZero -lt 0) -or ($settle -lt 0) -or ($readback -lt 0) -or
    ($reenable -lt 0) -or ($workMode -lt 0) -or ($syncMode -lt 0) -or ($move -lt 0) -or
    ($setZero -gt $settle) -or ($settle -gt $readback) -or ($readback -gt $move)) {
    throw 'HOME pre-lift must settle and read back temporary zero before F5 dispatch.'
}
if (($readback -gt $reenable) -or ($reenable -gt $workMode) -or
    ($workMode -gt $syncMode) -or ($syncMode -gt $move)) {
    throw 'HOME pre-lift must re-enable and restore work/sync mode after temporary zero.'
}
if ($helper -notmatch 'prelift_retried[\s\S]*RTPA_MKS_LINEAR_HOME_PRELIFT_RETRY_MS[\s\S]*dispatch_target\s*\+\s*1') {
    throw 'HOME pre-lift must dither the F5 wire target by one count on its sole retry.'
}

$homeStart = $text.LastIndexOf('static rt_uint32_t rtpa_stepper_home_locked')
$homeEnd = $text.IndexOf('static rt_uint32_t rtpa_stepper_set_zero_locked', $homeStart + 20)
$homeFunction = $text.Substring($homeStart, $homeEnd - $homeStart)
$preliftCall = $homeFunction.IndexOf('rtpa_stepper_linear_home_prelift_locked')
$captureStart = $homeFunction.IndexOf('motor->home_start_position_counts = motor->actual_position_counts;')
$clearZero = $homeFunction.IndexOf('motor->zero_valid = RT_FALSE;', $captureStart)
if (($preliftCall -lt 0) -or ($captureStart -lt 0) -or ($clearZero -lt 0) -or
    ($preliftCall -gt $captureStart) -or ($captureStart -gt $clearZero)) {
    throw 'HOME must pre-lift, then capture the real departure point, then invalidate zero.'
}
if ($homeFunction -notmatch '!motor->zero_valid[\s\S]{0,350}RTPA_MKS_LINEAR_HOME_ENDPOINT_MAX_UM[\s\S]{0,350}rtpa_stepper_linear_home_prelift_locked') {
    throw 'Pre-lift must run only for an untrusted low-end start.'
}

Write-Host 'Linear HOME low-end pre-lift static tests passed.'
