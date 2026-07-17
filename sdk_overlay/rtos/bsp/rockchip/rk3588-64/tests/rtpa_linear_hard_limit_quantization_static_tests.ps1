$ErrorActionPreference = 'Stop'

$bspDir = Resolve-Path (Join-Path $PSScriptRoot '..')
$stepperPath = Join-Path $bspDir 'applications\rtpa_stepper.c'
$stepper = Get-Content $stepperPath -Raw

$countsPerRev = [int64]16384
$umPerRev = [int64]10000
$minUm = [int64]0
$maxUm = [int64]399000
$guardCounts = [int64]64

function Convert-UmToCounts([int64]$Um) {
    return [int64][math]::Truncate(($Um * $countsPerRev) / $umPerRev)
}

function Convert-CountsToUm([int64]$Counts) {
    return [int64][math]::Truncate(($Counts * $umPerRev) / $countsPerRev)
}

function Require-Equal($Actual, $Expected, [string]$Message) {
    if ($Actual -ne $Expected) {
        throw "$Message expected=$Expected actual=$Actual"
    }
}

$requestedMaxCounts = Convert-UmToCounts $maxUm
$requestedMaxRoundTripUm = Convert-CountsToUm $requestedMaxCounts
$maxReportableCounts = [int64][math]::Floor(((($maxUm + 1) * $countsPerRev) - 1) / $umPerRev)
$safeMinCounts = (Convert-UmToCounts $minUm) + $guardCounts
$safeMaxCounts = $maxReportableCounts - $guardCounts

Require-Equal $requestedMaxCounts 653721 '399000 um command conversion changed.'
Require-Equal $requestedMaxRoundTripUm 398999 '399000 um round trip must remain inward.'
Require-Equal $maxReportableCounts 653723 'Largest raw count reporting at most 399000 um changed.'
Require-Equal $safeMinCounts 64 'Lower hard-boundary safe count changed.'
Require-Equal (Convert-CountsToUm $safeMinCounts) 39 'Lower safe target report changed.'
Require-Equal $safeMaxCounts 653659 'Upper hard-boundary maximum safe count changed.'
Require-Equal (Convert-CountsToUm $safeMaxCounts) 398961 'Upper safe target report changed.'
Require-Equal (Convert-CountsToUm ($safeMinCounts - $guardCounts)) 0 'Lower guard can report below 0 um.'
Require-Equal (Convert-CountsToUm ($safeMaxCounts + $guardCounts)) 399000 'Upper guard can report above 399000 um.'

$guardUm = $guardCounts * $umPerRev / $countsPerRev
if ([math]::Abs($guardUm - 39.0625) -gt 0.0000001) {
    throw "64-count guard must equal exactly 39.0625 um; actual=$guardUm"
}

if ($stepper -notmatch '#define\s+RTPA_MKS_LINEAR_HARD_LIMIT_GUARD_COUNTS\s+RTPA_MKS_LINEAR_LIMIT_TOLERANCE_COUNTS') {
    throw 'Linear hard-boundary guard must reuse the existing 64-count limit tolerance.'
}
if ($stepper -notmatch 'static\s+void\s+rtpa_stepper_quantize_linear_hard_limit_target_locked') {
    throw 'Linear hard-boundary inward quantizer is missing.'
}
if ($stepper -notmatch 'max_reportable_counts[\s\S]{0,500}RTPA_MKS_LINEAR_LIMIT_MAX_UM\s*\+\s*1LL[\s\S]{0,300}RTPA_MKS_ENCODER_COUNTS_PER_REV[\s\S]{0,300}RTPA_MKS_LINEAR_UM_PER_REV') {
    throw 'Upper safe count must be derived from the largest count that still reports at most 399000 um.'
}
if ($stepper -notmatch '\*target\s*==\s*min_counts[\s\S]{0,300}\*target\s*=\s*min_counts\s*\+\s*RTPA_MKS_LINEAR_HARD_LIMIT_GUARD_COUNTS') {
    throw 'A 0 um command must quantize one existing guard quantum into the safe range.'
}
if ($stepper -notmatch '\*target\s*==\s*requested_max_counts[\s\S]{0,300}\*target\s*=\s*max_reportable_counts\s*-\s*RTPA_MKS_LINEAR_HARD_LIMIT_GUARD_COUNTS') {
    throw 'A 399000 um command must quantize to the maximum count with one guard quantum of headroom.'
}
if ($stepper -notmatch 'rtpa_stepper_apply_linear_limit_locked[\s\S]{0,1200}rtpa_stepper_quantize_linear_hard_limit_target_locked\(&target\)') {
    throw 'Hard-boundary quantization must run after validating the public 0..399000 um request.'
}
if ($stepper -notmatch 'motor_id\s*==\s*RTPA_STEPPER_MOTOR_LINEAR[\s\S]{0,180}dispatch_absolute[\s\S]{0,300}dispatch_counts\s*=\s*rtpa_stepper_logical_to_motor_counts\(motor_id,\s*target\)') {
    throw 'Linear absolute F5 dispatch must use the inward-quantized logical target.'
}

Write-Host 'Linear hard-limit quantization static tests passed.'
