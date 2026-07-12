$ErrorActionPreference = 'Stop'

$bspDir = Split-Path -Parent $PSScriptRoot
if (-not (Test-Path (Join-Path $bspDir 'applications\rtpa_stepper.c'))) {
    $root = Resolve-Path (Join-Path $PSScriptRoot '..\..\..\..')
    $bspDir = Join-Path $root 'bsp\rockchip\rk3588-64'
}
$appDir = Join-Path $bspDir 'applications'
$mksHeaderPath = Join-Path $appDir 'rtpa_mks_servo_can.h'
$mksSourcePath = Join-Path $appDir 'rtpa_mks_servo_can.c'

$mksHeader = Get-Content $mksHeaderPath -Raw
$mksSource = Get-Content $mksSourcePath -Raw
$stepperPath = Join-Path $appDir 'rtpa_stepper.c'
$stepperSource = Get-Content $stepperPath -Raw

function Get-TextBetween($Text, $StartPattern, $EndPattern, $Name) {
    $startMatch = [regex]::Match($Text, $StartPattern)
    if (-not $startMatch.Success) {
        throw "$Name start marker is missing."
    }

    $endMatch = [regex]::Match($Text.Substring($startMatch.Index + $startMatch.Length), $EndPattern)
    if (-not $endMatch.Success) {
        throw "$Name end marker is missing."
    }

    $length = $startMatch.Length + $endMatch.Index
    return $Text.Substring($startMatch.Index, $length)
}

if ($mksHeader -notmatch 'RTPA_MKS_TURNTABLE_PULSES_PER_MOTOR_REV\s+800U') {
    throw 'Turntable scale must preserve the original STM32 project value: 800 pulses per motor revolution.'
}
if ($mksHeader -notmatch 'RTPA_MKS_TURNTABLE_PULSES_PER_PLATFORM_DEGREE\s+200U') {
    throw 'Turntable scale must preserve the original STM32 project value: 200 motor pulses per platform degree.'
}
if ($mksHeader -notmatch 'RTPA_MKS_TURNTABLE_COUNTS_PER_DEGREE\s+4096\b') {
    throw 'Turntable installed 90:1 reduction requires 4096 encoder counts per platform degree.'
}
if ($mksHeader -notmatch 'RTPA_MKS_TURNTABLE_FEEDBACK_COUNTS_PER_DEGREE\s+4096\b') {
    throw 'MKS 0x31 is real encoder position, so feedback must use the same 4096 counts/platform-degree scale.'
}
if ($mksHeader -notmatch 'RTPA_MKS_LINEAR_PULSES_PER_MOTOR_REV\s+800U') {
    throw 'Linear scale must preserve 800 pulses per motor revolution.'
}
if ($mksHeader -notmatch 'RTPA_MKS_LINEAR_PULSES_PER_MM\s+80U') {
    throw 'Linear scale must preserve 80 pulses per millimeter.'
}
if ($mksHeader -notmatch 'RTPA_MKS_LINEAR_UM_PER_REV\s+10000U') {
    throw 'Linear 800 pulses/rev divided by 80 pulses/mm requires 10 mm per motor revolution.'
}

if ($mksSource -notmatch 'rtpa_mks_turntable_mdeg_to_counts[\s\S]*mdeg\s*\*\s*RTPA_MKS_TURNTABLE_COUNTS_PER_DEGREE[\s\S]*\/\s*1000LL') {
    throw 'Turntable mdeg->counts conversion must derive counts from RTPA_MKS_TURNTABLE_COUNTS_PER_DEGREE.'
}

if ($mksSource -notmatch 'rtpa_mks_turntable_counts_to_mdeg[\s\S]*counts\s*\*\s*1000LL[\s\S]*\/\s*RTPA_MKS_TURNTABLE_COUNTS_PER_DEGREE') {
    throw 'Turntable counts->mdeg conversion must derive degrees from RTPA_MKS_TURNTABLE_COUNTS_PER_DEGREE.'
}

if ($stepperSource -notmatch 'rtpa_stepper_motor_to_logical_counts[\s\S]*rtpa_stepper_axis_is_turntable[\s\S]*RTPA_MKS_TURNTABLE_FEEDBACK_COUNTS_PER_DEGREE') {
    throw 'Turntable raw feedback must be converted back to logical command counts before target comparison.'
}

if ($mksSource -match 'move-status timeout accepted') {
    throw 'MKS MOVE_REL/MOVE_ABS status timeout must not be accepted as success; unconfirmed commands create fake moving/fake success states.'
}

if ($mksSource -match 'home: status timeout accepted') {
    throw 'MKS home status timeout must not be accepted as success; homing must be confirmed by the driver path or fail clearly.'
}

$moveDispatch = Get-TextBetween $stepperSource 'static\s+rt_uint32_t\s+rtpa_stepper_move_counts_locked' 'static\s+rt_uint32_t\s+rtpa_stepper_home_locked' 'Stepper move dispatch path'
if ($moveDispatch -notmatch 'motor_id\s*==\s*RTPA_STEPPER_MOTOR_LINEAR[\s\S]*rtpa_mks_servo_can_move_start') {
    throw 'Linear moves should keep the verified F5 start/blind-wait path.'
}

if ($moveDispatch -notmatch 'else[\s\S]*rtpa_mks_servo_can_move\(&motor->cfg,\s*dispatch_absolute,\s*dispatch_counts,\s*dispatch_speed_rpm\)') {
    throw 'Manual turntable moves must use the immediate F4/F5 path; sync-mode 4B is reserved for dual-axis queued moves with confirmed status=5.'
}

if ($moveDispatch -match 'motor_id\s*==\s*RTPA_STEPPER_MOTOR_TURNTABLE[\s\S]*rtpa_mks_servo_can_sync_run') {
    throw 'Manual turntable moves must not send 4B sync-run unless the driver explicitly confirmed a queued sync command.'
}

Write-Host 'Mechanical scale static test passed: turntable=4096 counts/degree, linear=10 mm/rev.'
