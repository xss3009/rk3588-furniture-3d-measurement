$ErrorActionPreference = 'Stop'

$gimbalPath = Join-Path $PSScriptRoot '..\applications\rtpa_gimbal.c'
$gimbal = Get-Content -LiteralPath $gimbalPath -Raw

function Assert-Contains {
    param([string]$Text, [string]$Pattern, [string]$Message)

    if ($Text -notmatch $Pattern) {
        throw $Message
    }
}

function Assert-Ordered {
    param(
        [string]$Text,
        [string]$FirstPattern,
        [string]$SecondPattern,
        [string]$Message
    )

    $first = [regex]::Match($Text, $FirstPattern)
    $second = [regex]::Match($Text, $SecondPattern)
    if ((-not $first.Success) -or (-not $second.Success) -or
        ($first.Index -ge $second.Index)) {
        throw $Message
    }
}

function Get-FunctionSlice {
    param(
        [string]$Text,
        [string]$StartPattern,
        [string]$EndPattern,
        [string]$Description
    )

    $start = [regex]::Match($Text, $StartPattern)
    if (-not $start.Success) {
        throw "$Description start marker is missing."
    }

    $tail = $Text.Substring($start.Index + $start.Length)
    $end = [regex]::Match($tail, $EndPattern)
    if (-not $end.Success) {
        throw "$Description end marker is missing."
    }

    return $Text.Substring($start.Index, $start.Length + $end.Index)
}

function Test-HighTiltActive {
    param(
        [int64]$ActualMdeg,
        [int64]$LogicalTargetMdeg,
        [int64]$ProjectedMdeg
    )

    return (($ActualMdeg -ge 60000) -or
            ($LogicalTargetMdeg -ge 65000) -or
            ($ProjectedMdeg -ge 65000))
}

function Test-InitialPanGuard {
    param(
        [int64]$PanTargetMdeg,
        [int64]$TiltActualMdeg,
        [int64]$TiltLogicalTargetMdeg,
        [int64]$TiltProjectedMdeg
    )

    $active = Test-HighTiltActive `
        -ActualMdeg $TiltActualMdeg `
        -LogicalTargetMdeg $TiltLogicalTargetMdeg `
        -ProjectedMdeg $TiltProjectedMdeg
    if ($active -and ([math]::Abs($PanTargetMdeg) -gt 1000)) {
        return 'BAD_PARAM'
    }

    return 'OK'
}

$activeVectors = @(
    @{ Name = 'measured release boundary'; Actual = 60000; Logical = 64999; Projected = 64999; Active = $true },
    @{ Name = 'persistent 65 degree logical target'; Actual = 64800; Logical = 65000; Projected = 64800; Active = $true },
    @{ Name = 'pending 65 degree projected target'; Actual = 59999; Logical = 64999; Projected = 65000; Active = $true },
    @{ Name = 'release only below both thresholds'; Actual = 59999; Logical = 64999; Projected = 64999; Active = $false }
)

foreach ($vector in $activeVectors) {
    $active = Test-HighTiltActive `
        -ActualMdeg $vector.Actual `
        -LogicalTargetMdeg $vector.Logical `
        -ProjectedMdeg $vector.Projected
    if ($active -ne $vector.Active) {
        throw ("High-Tilt vector '{0}' expected active={1}, got {2}." -f
               $vector.Name, $vector.Active, $active)
    }
}

$guardVectors = @(
    @{ Name = '64.8 degree feedback retains 65 degree logical latch'; Pan = -10000; Actual = 64800; Logical = 65000; Projected = 64800; Result = 'BAD_PARAM' },
    @{ Name = 'positive pan center boundary'; Pan = 1000; Actual = 64800; Logical = 65000; Projected = 64800; Result = 'OK' },
    @{ Name = 'negative pan center boundary'; Pan = -1000; Actual = 64800; Logical = 65000; Projected = 64800; Result = 'OK' },
    @{ Name = 'pan releases after lower target and feedback'; Pan = -10000; Actual = 59999; Logical = 64999; Projected = 64999; Result = 'OK' }
)

foreach ($vector in $guardVectors) {
    $result = Test-InitialPanGuard `
        -PanTargetMdeg $vector.Pan `
        -TiltActualMdeg $vector.Actual `
        -TiltLogicalTargetMdeg $vector.Logical `
        -TiltProjectedMdeg $vector.Projected
    if ($result -ne $vector.Result) {
        throw ("Initial Pan guard vector '{0}' expected {1}, got {2}." -f
               $vector.Name, $vector.Result, $result)
    }
}

$highTiltActive = Get-FunctionSlice `
    $gimbal `
    'static\s+rt_bool_t\s+rtpa_gimbal_high_tilt_active_locked' `
    'static\s+rt_bool_t\s+rtpa_gimbal_pan_centered_for_high_tilt_locked' `
    'High-Tilt activity helper'
$targetGuard = Get-FunctionSlice `
    $gimbal `
    'static\s+rt_uint32_t\s+rtpa_gimbal_guard_target_locked' `
    'static\s+rt_uint32_t\s+rtpa_gimbal_guard_wheel_locked' `
    'Gimbal target guard'
$start = Get-FunctionSlice `
    $gimbal `
    'static\s+rt_uint32_t\s+rtpa_gimbal_start_locked' `
    'static\s+rt_uint32_t\s+rtpa_gimbal_resume_locked' `
    'Gimbal initial target path'

Assert-Contains $gimbal `
    '(?m)^#define\s+RTPA_GIMBAL_HIGH_TILT_MDEG\s+65000\s*$' `
    'High-Tilt entry threshold must remain 65000 mdeg.'
Assert-Contains $gimbal `
    '(?m)^#define\s+RTPA_GIMBAL_HIGH_TILT_RELEASE_MDEG\s+60000\s*$' `
    'High-Tilt release/hysteresis threshold must be 60000 mdeg.'
Assert-Contains $gimbal `
    '(?m)^#define\s+RTPA_GIMBAL_HIGH_TILT_PAN_LIMIT_MDEG\s+1000\s*$' `
    'High-Tilt Pan target limit must remain +/-1000 mdeg.'

Assert-Contains $highTiltActive `
    'actual_mdeg\s*>=\s*RTPA_GIMBAL_HIGH_TILT_RELEASE_MDEG' `
    'High-Tilt must remain active while measured Tilt is at or above the 60 degree release threshold.'
Assert-Contains $highTiltActive `
    'target_mdeg\s*>=\s*RTPA_GIMBAL_HIGH_TILT_MDEG' `
    'High-Tilt activity must retain the persistent logical Tilt target after TARGET_PENDING clears.'
Assert-Contains $highTiltActive `
    'projected_mdeg\s*>=\s*RTPA_GIMBAL_HIGH_TILT_MDEG' `
    'High-Tilt activity must anticipate a pending projected Tilt target.'

Assert-Contains $targetGuard `
    'axis_id\s*==\s*RTPA_GIMBAL_AXIS_PAN[\s\S]*rtpa_gimbal_high_tilt_active_locked\(\)[\s\S]*rtpa_gimbal_abs32\(target_mdeg\)\s*>\s*RTPA_GIMBAL_HIGH_TILT_PAN_LIMIT_MDEG[\s\S]*return\s+RTPA_GIMBAL_RESULT_BAD_PARAM' `
    'The target guard must return BAD_PARAM for a Pan target outside +/-1 degree while High-Tilt is active.'
Assert-Ordered $start `
    'rtpa_gimbal_guard_target_locked\(axis_id,\s*target_mdeg\)' `
    'axis->target_mdeg\s*=\s*\(rt_int32_t\)target_mdeg' `
    'The initial logical target guard must run before accepting and storing a Pan target.'
Assert-Contains $start `
    'rtpa_gimbal_guard_target_locked\(axis_id,\s*target_mdeg\)[\s\S]*ret\s*!=\s*\(int\)RTPA_GIMBAL_RESULT_OK[\s\S]*return\s+\(rt_uint32_t\)ret' `
    'The initial target path must return the guard BAD_PARAM result directly.'

Write-Host 'Firmware RTPA gimbal High-Tilt hysteresis static tests passed.'
