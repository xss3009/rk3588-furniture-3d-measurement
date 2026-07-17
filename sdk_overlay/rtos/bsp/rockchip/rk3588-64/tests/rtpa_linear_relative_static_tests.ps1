$ErrorActionPreference = 'Stop'

$bspDir = Split-Path -Parent $PSScriptRoot
$stepperPath = Join-Path $bspDir 'applications\rtpa_stepper.c'
if (-not (Test-Path $stepperPath)) {
    . (Join-Path $PSScriptRoot 'rtpa_test_paths.ps1')
$bspDir = Resolve-RtpaBspRoot -StartPath $PSScriptRoot
    $stepperPath = Join-Path $bspDir 'applications\rtpa_stepper.c'
}
$stepper = Get-Content $stepperPath -Raw

if ($stepper -notmatch 'if\s*\(\s*!absolute\s*\)[\s\S]{0,300}dispatch_absolute\s*=\s*RT_TRUE[\s\S]{0,300}dispatch_counts\s*=\s*rtpa_stepper_logical_to_motor_counts\s*\(\s*motor_id\s*,\s*target\s*\)') {
    throw 'Relative requests must keep relative UI semantics but dispatch the verified MKS F5 absolute target computed from actual+delta.'
}

if ($stepper -notmatch 'target\s*=\s*absolute\s*\?\s*counts\s*:\s*\(motor->actual_position_counts\s*\+\s*counts\)') {
    throw 'Linear relative moves still need a software target computed from actual+delta for completion checking.'
}

if ($stepper -match 'rtpa_mks_servo_can_move_pulse_rel_start\s*\(') {
    throw 'The stepper control path must not dispatch the unsafe MKS 0xFD pulse-relative command.'
}

Write-Host 'Linear relative static tests passed.'
