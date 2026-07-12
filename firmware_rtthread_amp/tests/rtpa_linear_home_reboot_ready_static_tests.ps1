$ErrorActionPreference = 'Stop'

$root = Resolve-Path (Join-Path $PSScriptRoot '..\..\..\..')
$stepperPath = Join-Path $root 'bsp\rockchip\rk3588-64\applications\rtpa_stepper.c'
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

function Require-Text([string]$text, [string]$pattern, [string]$message) {
    if ($text -notmatch $pattern) {
        throw $message
    }
}

function Reject-Text([string]$text, [string]$pattern, [string]$message) {
    if ($text -match $pattern) {
        throw $message
    }
}

function Require-Order(
    [string]$text,
    [string[]]$markers,
    [string]$message
) {
    $offset = 0
    foreach ($marker in $markers) {
        $index = $text.IndexOf($marker, $offset)
        if ($index -lt 0) {
            throw "$message Missing marker: $marker"
        }
        $offset = $index + $marker.Length
    }
}

$homeFunction = Get-FunctionSlice `
    $stepper `
    'static rt_uint32_t rtpa_stepper_home_locked' `
    'static rt_uint32_t rtpa_stepper_set_zero_locked' `
    'home command function'

Reject-Text $homeFunction `
    'rtpa_stepper_pre_home_reboot_locked' `
    'ID2 HOME must not reboot the MKS driver before configuring and starting homing.'
Reject-Text $homeFunction `
    'rtpa_mks_servo_can_reboot' `
    'ID2 HOME must not send the 0x41 driver reboot command.'
Require-Text $homeFunction `
    '"home-prepare",\s*RT_FALSE\)' `
    'HOME prepare must fail closed if the configured ID2 node does not reply.'
Reject-Text $homeFunction `
    '"home-prepare",\s*RT_TRUE\)' `
    'HOME must not ignore a prepare-time probe failure.'
Require-Text $homeFunction `
    'rtpa_mks_servo_can_set_home_limit\([\s\S]*if\s*\(\s*setup_ret\s*!=\s*RT_EOK\s*\)[\s\S]*ret\s*=\s*setup_ret' `
    'ID2 HOME must fail closed when the driver rejects the home-limit configuration.'
Reject-Text $homeFunction `
    'linear home limit failed[\s\S]{0,240}continue GoHome' `
    'ID2 HOME must never continue GoHome after the home-limit configuration fails.'

Require-Order $homeFunction @(
    'rtpa_stepper_prepare_motor_locked_ex',
    'rtpa_stepper_enable_checked_locked',
    'rtpa_mks_servo_can_set_home_params',
    'rtpa_mks_servo_can_set_home_limit',
    'rtpa_mks_servo_can_home'
) 'ID2 HOME command ordering must remain prepare -> enable -> 0x90 -> 0x94 -> 0x91.'

Write-Host 'Linear ID2 no-pre-home-reboot static tests passed.'
