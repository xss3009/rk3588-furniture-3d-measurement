$ErrorActionPreference = 'Stop'

$bspDir = Split-Path -Parent $PSScriptRoot
$stepperPath = Join-Path $bspDir 'applications\rtpa_stepper.c'
if (-not (Test-Path $stepperPath)) {
    . (Join-Path $PSScriptRoot 'rtpa_test_paths.ps1')
$bspDir = Resolve-RtpaBspRoot -StartPath $PSScriptRoot
    $stepperPath = Join-Path $bspDir 'applications\rtpa_stepper.c'
}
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

$move = Get-FunctionSlice `
    $stepper `
    'static rt_uint32_t rtpa_stepper_move_counts_locked' `
    'static rt_uint32_t rtpa_stepper_home_locked' `
    'stepper move dispatch'

if ($move -notmatch 'target\s*=\s*absolute\s*\?\s*counts\s*:\s*\(motor->actual_position_counts\s*\+\s*counts\)') {
    throw 'Relative targets must be based on the last confirmed actual position.'
}
$linearRelativeProtected = `
    ($move -match '!absolute[\s\S]{0,100}RTPA_STEPPER_MOTOR_LINEAR[\s\S]{0,300}dispatch_absolute\s*=\s*RT_TRUE') -or `
    ($move -match 'if\s*\(motor_id\s*==\s*RTPA_STEPPER_MOTOR_LINEAR\)[\s\S]{0,800}dispatch_absolute\s*=\s*RT_TRUE[\s\S]{0,300}logical_to_motor_counts\(motor_id,\s*target\)')
if (-not $linearRelativeProtected) {
    throw 'Linear relative moves must keep the protected F5 absolute-target conversion.'
}
if ($move -notmatch '!absolute[\s\S]{0,100}RTPA_STEPPER_MOTOR_TURNTABLE[\s\S]{0,400}dispatch_absolute\s*=\s*RT_FALSE[\s\S]{0,400}dispatch_counts\s*=\s*motor_counts') {
    throw 'Turntable relative moves must remain F4 relative commands.'
}
if ($move -match 'dispatch_pulse_rel\s*=\s*RT_TRUE') {
    throw 'Normal motion must not re-enable the unsafe pulse-relative path.'
}
if ($move -notmatch 'motor->target_position_counts\s*=\s*target') {
    throw 'The recorded target must remain the single computed absolute target.'
}

Write-Host 'Turntable F4 relative dispatch static tests passed.'
