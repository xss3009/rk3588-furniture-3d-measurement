$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$stepperPath = Join-Path $root 'applications/rtpa_stepper.c'
$stepper = Get-Content -Raw -LiteralPath $stepperPath

function Function-Body([string]$signature, [string]$nextSignature) {
    $start = $stepper.LastIndexOf($signature)
    if ($start -lt 0) { throw "Missing function: $signature" }
    $end = $stepper.IndexOf($nextSignature, $start + $signature.Length)
    if ($end -lt 0) { throw "Missing next function after: $signature" }
    return $stepper.Substring($start, $end - $start)
}

$recovery = Function-Body `
    'static rt_bool_t rtpa_stepper_recover_driver_locked' `
    'static rt_uint32_t rtpa_stepper_probe_driver_error_locked'
$manual = Function-Body `
    'static int mks_reboot_axis' `
    'static int mks_reboot0'

if ($recovery -match 'reboot_driver|rtpa_mks_servo_can_reboot') {
    throw 'Production recovery must never dispatch MKS 41H.'
}
if ($stepper -match 'static rt_bool_t rtpa_stepper_reboot_driver_locked') {
    throw 'The legacy automatic reboot helper must be removed from production firmware.'
}
if ([regex]::Matches($stepper, 'rtpa_mks_servo_can_reboot\(').Count -ne 1) {
    throw 'MKS 41H must have exactly one explicit manual-maintenance call site.'
}
if ($manual -notmatch 'axis->moving\s*\|\|\s*axis->homing\s*\|\|\s*axis->recovering') {
    throw 'Manual MKS reboot must reject moving, homing, or recovering axes.'
}
if ($manual.IndexOf('axis->moving || axis->homing || axis->recovering') -gt
    $manual.IndexOf('rtpa_mks_servo_can_reboot')) {
    throw 'Manual MKS reboot busy checks must happen before 41H dispatch.'
}
if ($manual -notmatch 'axis->zero_valid\s*=\s*RT_FALSE' -or
    $manual -notmatch 'axis->target_position_counts\s*=\s*reboot_position') {
    throw 'Manual MKS reboot must invalidate zero and align the software target to readback only.'
}
if ($manual -match 'rtpa_mks_servo_can_(?:enable|move|home)|rtpa_stepper_(?:enable|move|home)') {
    throw 'Manual MKS reboot must not enable, move, HOME, or replay an old target.'
}

Write-Host 'No automatic MKS 41H recovery static tests passed.'
