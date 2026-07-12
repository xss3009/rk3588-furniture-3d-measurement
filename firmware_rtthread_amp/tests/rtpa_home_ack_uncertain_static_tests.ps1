$ErrorActionPreference = 'Stop'

$root = Resolve-Path (Join-Path $PSScriptRoot '..\..\..\..')
$canPath = Join-Path $root 'bsp\rockchip\rk3588-64\applications\rtpa_mks_servo_can.c'
$stepperPath = Join-Path $root 'bsp\rockchip\rk3588-64\applications\rtpa_stepper.c'
$can = Get-Content $canPath -Raw
$stepper = Get-Content $stepperPath -Raw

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
    $can `
    'static int rtpa_mks_send_checked_with_status' `
    'static int rtpa_mks_verify_home_limit_readback_locked' `
    'checked status send helper'

if ($statusSend -notmatch 'ret\s*==\s*-RT_ETIMEOUT[\s\S]*RTPA_MKS_CMD_HOME') {
    throw 'HOME ACK timeout must enter the uncertain-dispatch path.'
}
if ($statusSend -notmatch 'RTPA_MKS_CMD_HOME[\s\S]{0,700}\*status_out\s*=\s*1U') {
    throw 'HOME ACK timeout must publish pending status=1, never completion.'
}
if ($statusSend -match 'RTPA_MKS_CMD_HOME[\s\S]{0,700}\*status_out\s*=\s*2U') {
    throw 'HOME ACK timeout must never synthesize completion status=2.'
}
if ($statusSend -notmatch 'HOME dispatch uncertain, defer to strict 3BH confirmation') {
    throw 'HOME ACK timeout must clearly identify strict 3BH confirmation.'
}

$uncertainStart = $statusSend.IndexOf('if ((ret == -RT_ETIMEOUT)')
$uncertainEnd = $statusSend.IndexOf('(void)rtpa_mks_recover_can_locked', $uncertainStart)
if (($uncertainStart -lt 0) -or ($uncertainEnd -lt 0)) {
    throw 'Uncertain-dispatch or recovery marker is missing.'
}
$uncertain = $statusSend.Substring($uncertainStart, $uncertainEnd - $uncertainStart)
if ($uncertain -match 'rtpa_mks_recover_can_locked') {
    throw 'HOME uncertain dispatch must not reset CAN before status confirmation.'
}
if ($uncertain -notmatch 'return\s+RT_EOK') {
    throw 'HOME uncertain dispatch must keep the axis pending for confirmation.'
}
if ($stepper -notmatch '#define\s+RTPA_MKS_LINEAR_HOME_CURRENT_MA\s+800U') {
    throw 'HOME current must retain the working-baseline and driver-persisted 800 mA value.'
}
if ($stepper -notmatch '#define\s+RTPA_MKS_HOME_STATUS_CONFIRM_ATTEMPTS\s+5U') {
    throw 'HOME completion must use bounded 3BH retries.'
}

$homeComplete = Get-FunctionSlice `
    $stepper `
    'static rt_bool_t rtpa_stepper_complete_linear_home_locked' `
    'static rt_bool_t rtpa_stepper_recover_driver_locked' `
    'linear home completion function'

if ($homeComplete -notmatch 'limit_status\s*!=\s*1U[\s\S]{0,700}return\s+RT_FALSE') {
    throw 'HOME uncertain dispatch must still require driver-confirmed 3BH success.'
}
if ($homeComplete -notmatch 'rtpa_stepper_confirm_linear_home_position_locked') {
    throw 'HOME completion must still require stable endpoint feedback.'
}
if ($homeComplete -notmatch 'rtpa_stepper_confirm_linear_zero_locked') {
    throw 'HOME completion must still require zero readback.'
}

Write-Host 'HOME ACK-loss uncertain-dispatch static tests passed.'
