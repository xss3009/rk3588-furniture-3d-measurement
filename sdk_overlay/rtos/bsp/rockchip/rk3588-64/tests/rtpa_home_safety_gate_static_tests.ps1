$ErrorActionPreference = 'Stop'

. (Join-Path $PSScriptRoot 'rtpa_test_paths.ps1')
$bspDir = Resolve-RtpaBspRoot -StartPath $PSScriptRoot
$motionPath = Join-Path $bspDir 'applications\rtpa_motion.c'
$stepperPath = Join-Path $bspDir 'applications\rtpa_stepper.c'
$motion = Get-Content $motionPath -Raw
$stepper = Get-Content $stepperPath -Raw
$failures = [System.Collections.Generic.List[string]]::new()

function Get-FunctionSlice(
    [string]$text,
    [string]$startMarker,
    [string]$endMarker,
    [string]$description
) {
    $start = $text.IndexOf($startMarker)
    if ($start -lt 0) {
        throw "$description start marker is missing."
    }

    $end = $text.IndexOf($endMarker, $start + $startMarker.Length)
    if ($end -lt 0) {
        throw "$description end marker is missing."
    }

    return $text.Substring($start, $end - $start)
}

function Get-RegexFunctionSlice(
    [string]$text,
    [string]$startPattern,
    [string]$endPattern,
    [string]$description
) {
    $startMatch = [regex]::Match($text, $startPattern)
    if (-not $startMatch.Success) {
        throw "$description function definition is missing."
    }
    $endMatch = [regex]::Match(
        $text.Substring($startMatch.Index + $startMatch.Length),
        $endPattern
    )
    if (-not $endMatch.Success) {
        throw "$description end function is missing."
    }
    return $text.Substring(
        $startMatch.Index,
        $startMatch.Length + $endMatch.Index
    )
}

function Check-Text([string]$text, [string]$pattern, [string]$message) {
    if ($text -notmatch $pattern) {
        $failures.Add($message)
    }
}

$poseStruct = Get-FunctionSlice `
    $motion `
    'struct rtpa_motion_pose' `
    'static const rt_int32_t g_rtpa_motion_scan4_angles_mdeg' `
    'motion pose structure'
$readPose = Get-FunctionSlice `
    $motion `
    'static void rtpa_motion_read_pose' `
    'static rt_uint32_t rtpa_motion_set_turntable_zero' `
    'motion pose reader'
$lowHeight = Get-FunctionSlice `
    $motion `
    'static rt_uint32_t rtpa_motion_low_height_safety_correct' `
    'static void rtpa_motion_fault' `
    'low-height safety correction'
$homeEntry = Get-RegexFunctionSlice `
    $stepper `
    'static\s+rt_uint32_t\s+rtpa_stepper_home_locked\([^;]*\)\s*\{' `
    'static\s+rt_uint32_t\s+rtpa_stepper_set_zero_locked\(' `
    'stepper HOME entry'
$stepperLowHeight = Get-RegexFunctionSlice `
    $stepper `
    'static\s+rt_uint32_t\s+rtpa_stepper_low_height_gimbal_guard_locked\([^;]*\)\s*\{' `
    'static\s+void\s+rtpa_stepper_status_write\(' `
    'stepper low-height guard'
$inPosition = Get-RegexFunctionSlice `
    $stepper `
    'static\s+rt_bool_t\s+rtpa_stepper_is_in_position\([^;]*\)\s*\{' `
    'static\s+rt_int32_t\s+rtpa_stepper_linear_error_counts_to_um\(' `
    'stepper in-position predicate'

Check-Text $poseStruct `
    'rt_bool_t\s+height_homing\s*;' `
    'The linkage pose must retain whether the height axis is physically homing.'
Check-Text $readPose `
    'pose->height_homing\s*=\s*height->homing\s*\?\s*RT_TRUE\s*:\s*RT_FALSE\s*;' `
    'The linkage pose reader must publish height HOME state from the stepper ABI.'

$stopGuards = [regex]::Matches($lowHeight, 'if\s*\(\s*\(\(pose->moving_flags\s*&\s*RTPA_LINKAGE_MOVING_HEIGHT\)\s*!=\s*0U\)\s*&&\s*!height_moving_up_out\s*\)\s*\{\s*\(void\)rtpa_stepper_stop\(RTPA_STEPPER_MOTOR_LINEAR\);')
if ($stopGuards.Count -ne 2) {
    $failures.Add("Expected exactly two low-height rail STOP paths; found $($stopGuards.Count).")
}

Check-Text $homeEntry `
    'motor_id\s*=\s*cmd->motor[\s\S]*rtpa_stepper_low_height_gimbal_guard_locked\(motor_id,\s*0,\s*"home"\)' `
    'Linear HOME must snapshot its motor and validate the zero-height gimbal envelope before sending GoHome.'
Check-Text $stepperLowHeight `
    'tilt->actual_mdeg\s*<\s*RTPA_MKS_SAFE_TILT_MIN_MDEG' `
    'Low-height safety must reject any negative actual Tilt without using motion tolerance.'
Check-Text $stepperLowHeight `
    'tilt->target_mdeg\s*<\s*RTPA_MKS_SAFE_TILT_MIN_MDEG' `
    'Low-height safety must reject any negative target Tilt without using motion tolerance.'
Check-Text $stepperLowHeight `
    'target_counts\s*>\s*g_motors\[motor_id\]\.actual_position_counts[\s\S]{0,160}RTPA_STEPPER_RESULT_OK' `
    'Any positive height move away from the lower stop must remain available as an escape motion.'
if ($stepperLowHeight -match 'SAFE_TILT_MIN_MDEG\s*-\s*RTPA_MKS_SAFE_TILT_TOL_MDEG') {
    $failures.Add('Collision boundaries must not subtract the +/-0.5 degree positioning tolerance.')
}
Check-Text $lowHeight `
    'height_moving_up_out[\s\S]*pose->target_height_um\s*>\s*pose->height_um' `
    'The supervisor must recognize every positive height move as an upward escape.'
if ($lowHeight -match 'height_moving_up_out[\s\S]{0,260}target_height_um\s*>\s*RTPA_MOTION_SAFE_HEIGHT_UM') {
    $failures.Add('An upward escape must not require one command to jump directly above 20mm.')
}
Check-Text $inPosition `
    '!motor->zero_valid\s*\|\|\s*motor->homing\s*\|\|\s*motor->moving' `
    'An unhomed, homing, or moving axis must never publish in_position=1.'

if ($failures.Count -gt 0) {
    throw "Height HOME safety-gate invariants are missing:`n - $($failures -join "`n - ")"
}

Write-Host 'Height HOME safety-gate static tests passed.'
