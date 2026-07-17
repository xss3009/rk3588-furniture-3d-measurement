$ErrorActionPreference = 'Stop'

. (Join-Path $PSScriptRoot 'rtpa_test_paths.ps1')
$bspDir = Resolve-RtpaBspRoot -StartPath $PSScriptRoot
$stepperPath = Join-Path $bspDir 'applications\rtpa_stepper.c'
$stepper = Get-Content $stepperPath -Raw
$failures = [System.Collections.Generic.List[string]]::new()

function Get-FunctionByMarker(
    [string]$text,
    [string]$marker,
    [string]$endMarker,
    [string]$description
) {
    $markerIndex = $text.LastIndexOf($marker)
    if ($markerIndex -lt 0) {
        throw "$description marker is missing."
    }

    $start = $text.LastIndexOf('static ', $markerIndex)
    $end = $text.IndexOf($endMarker, $markerIndex + $marker.Length)
    if (($start -lt 0) -or ($end -lt 0)) {
        throw "$description boundaries are missing."
    }

    return $text.Substring($start, $end - $start)
}

function Check-Text([string]$text, [string]$pattern, [string]$message) {
    if ($text -notmatch $pattern) {
        $failures.Add($message)
    }
}

$waitHelper = Get-FunctionByMarker `
    $stepper `
    'mks_wait_axis_result(rt_uint32_t motor, rt_uint32_t timeout_ms)' `
    'static int mks_move_axis' `
    'MSH motion wait helper'
$home1 = Get-FunctionByMarker `
    $stepper `
    'mks_home1(int argc, char **argv)' `
    'MSH_CMD_EXPORT(mks_home1' `
    'mks_home1 command'

Check-Text $waitHelper `
    'static\s+rt_uint32_t\s+mks_wait_axis_result\s*\(' `
    'mks_wait_axis_result must return the hardware motion result instead of void.'
Check-Text $waitHelper `
    'return\s+result\s*;' `
    'mks_wait_axis_result must return the result from rtpa_stepper_wait_motion_done.'

$startResult = [regex]::Match(
    $home1,
    '(?<name>[A-Za-z_][A-Za-z0-9_]*)\s*=\s*rtpa_stepper_home_locked\s*\(\s*&cmd\s*\)\s*;'
)
if (-not $startResult.Success) {
    $failures.Add('mks_home1 must capture the synchronous rtpa_stepper_home_locked result.')
} else {
    $resultName = [regex]::Escape($startResult.Groups['name'].Value)
    Check-Text $home1 `
        "if\s*\(\s*$resultName\s*!=\s*RTPA_STEPPER_RESULT_OK\s*\)\s*\{[\s\S]*?return\s+(?:\(int\)\s*)?$resultName\s*;" `
        'mks_home1 must immediately return a nonzero synchronous HOME start failure.'
}

Check-Text $home1 `
    'return\s+(?:\(int\)\s*)?mks_wait_axis_result\s*\(\s*1U\s*,\s*RTPA_MKS_LINEAR_HOME_TIMEOUT_MS\s*\)\s*;' `
    'mks_home1 must return the nonzero asynchronous HOME/wait result to MSH.'

if ($failures.Count -gt 0) {
    throw "mks_home1 return propagation invariants are missing:`n - $($failures -join "`n - ")"
}

Write-Host 'mks_home1 return propagation static tests passed.'
