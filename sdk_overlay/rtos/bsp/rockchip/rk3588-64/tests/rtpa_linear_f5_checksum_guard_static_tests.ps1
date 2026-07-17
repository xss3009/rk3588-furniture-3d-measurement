$ErrorActionPreference = 'Stop'

. (Join-Path $PSScriptRoot 'rtpa_test_paths.ps1')
$bspDir = Resolve-RtpaBspRoot -StartPath $PSScriptRoot
$stepperPath = Join-Path $bspDir 'applications\rtpa_stepper.c'
$stepper = Get-Content $stepperPath -Raw
$forbiddenChecksums = @(0x88, 0xA0, 0xCF, 0xF3, 0x90)

function Get-F5Checksum(
    [int64]$Counts,
    [int]$NodeId = 2,
    [int]$SpeedRpm = 500,
    [int]$Accel = 4
) {
    $raw = [uint32]($Counts -band 0xFFFFFF)
    $sum = (
        $NodeId +
        0xF5 +
        (($SpeedRpm -shr 8) -band 0xFF) +
        ($SpeedRpm -band 0xFF) +
        ($Accel -band 0xFF) +
        (($raw -shr 16) -band 0xFF) +
        (($raw -shr 8) -band 0xFF) +
        ($raw -band 0xFF)
    )
    return ($sum -band 0xFF)
}

function Get-SanitizedCounts(
    [int64]$Counts,
    [int64]$MinCounts,
    [int64]$MaxCounts
) {
    if ((Get-F5Checksum -Counts $Counts) -notin $forbiddenChecksums) {
        return $Counts
    }
    if ($Counts -lt $MaxCounts) {
        return ($Counts + 1)
    }
    if ($Counts -gt $MinCounts) {
        return ($Counts - 1)
    }
    throw 'No bounded one-count checksum escape is available.'
}

$linear25mmCounts = [int64]40960
if ($linear25mmCounts -ne 0x00A000) {
    throw 'The 25 mm checksum regression vector must remain 40960 / 0x00A000 counts.'
}

$knownBadTargets = @(
    @{ Counts = 0x00CCCC; Checksum = 0x88 },
    @{ Counts = 0x00E1B7; Checksum = 0x88 },
    @{ Counts = 0x03218C; Checksum = 0xA0 },
    @{ Counts = -0x2000; Checksum = 0xCF },
    @{ Counts = 0x000003; Checksum = 0xF3 },
    @{ Counts = $linear25mmCounts; Checksum = 0x90 }
)
foreach ($vector in $knownBadTargets) {
    $target = [int64]$vector.Counts
    $expectedChecksum = [int]$vector.Checksum
    if ((Get-F5Checksum -Counts $target) -ne $expectedChecksum) {
        throw ('Regression vector {0} no longer produces checksum 0x{1:X2}.' -f $target, $expectedChecksum)
    }

    $sanitized = Get-SanitizedCounts -Counts $target -MinCounts 0 -MaxCounts 0x09F999
    if ([math]::Abs($sanitized - $target) -gt 1) {
        throw ('Target 0x{0:X6} was adjusted by more than one count.' -f $target)
    }
    if ((Get-F5Checksum -Counts $sanitized) -in $forbiddenChecksums) {
        throw ('Target {0} still produces a forbidden checksum after sanitization.' -f $target)
    }
}

$upperBound = 0x09F999
$upperEscape = Get-SanitizedCounts -Counts $upperBound -MinCounts 0 -MaxCounts $upperBound
if (($upperEscape -lt 0) -or ($upperEscape -gt $upperBound)) {
    throw 'Upper-bound checksum escape exceeded the physical range.'
}

if ($stepper -notmatch '#define\s+RTPA_MKS_LINEAR_F5_FORBIDDEN_CHECKSUM_1\s+0x88U') {
    throw 'The ID2 F5 0x88 checksum guard constant is missing.'
}
if ($stepper -notmatch '#define\s+RTPA_MKS_LINEAR_F5_FORBIDDEN_CHECKSUM_2\s+0xCFU') {
    throw 'The ID2 F5 0xCF checksum guard constant is missing.'
}
if ($stepper -notmatch '#define\s+RTPA_MKS_LINEAR_F5_FORBIDDEN_CHECKSUM_3\s+0xA0U') {
    throw 'The ID2 F5 0xA0 checksum guard constant is missing.'
}
if ($stepper -notmatch '#define\s+RTPA_MKS_LINEAR_F5_FORBIDDEN_CHECKSUM_4\s+0xF3U') {
    throw 'The ID2 F5 0xF3 checksum guard constant is missing.'
}
if ($stepper -notmatch '#define\s+RTPA_MKS_LINEAR_F5_FORBIDDEN_CHECKSUM_5\s+0x90U') {
    throw 'The ID2 F5 0x90 checksum guard constant is missing.'
}
if ($stepper -notmatch 'static\s+rt_bool_t\s+rtpa_stepper_sanitize_linear_f5_target_locked') {
    throw 'The linear F5 target sanitizer is missing.'
}
if ($stepper -notmatch 'motor_id\s*==\s*RTPA_STEPPER_MOTOR_LINEAR[\s\S]{0,260}dispatch_absolute[\s\S]{0,260}rtpa_stepper_sanitize_linear_f5_target_locked') {
    throw 'The sanitizer must be restricted to the linear absolute-dispatch path.'
}
if ($stepper -notmatch 'rtpa_stepper_sanitize_linear_f5_target_locked\([\s\S]{0,320}&dispatch_counts\)\)\s*\{[\s\S]{0,800}rtpa_stepper_low_height_gimbal_guard_locked\(motor_id,\s*target,\s*"move-sanitized"\)') {
    throw 'A checksum-adjusted F5 target must be rechecked against the low-height gimbal safety envelope.'
}
if ($stepper -notmatch 'motor->target_position_counts\s*=\s*target') {
    throw 'Completion must retain the sanitized logical target.'
}
if ($stepper -notmatch 'motor->move_dispatch_counts\s*=\s*dispatch_counts') {
    throw 'F5 retry state must retain the sanitized physical dispatch target.'
}
if ($stepper -notmatch 'F5 forbidden checksum avoided') {
    throw 'The checksum escape must leave a diagnostic log.'
}

Write-Host 'Linear ID2 F5 checksum guard static tests passed.'
