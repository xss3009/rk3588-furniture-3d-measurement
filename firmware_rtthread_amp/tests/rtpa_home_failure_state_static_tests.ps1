$ErrorActionPreference = 'Stop'

$root = Resolve-Path (Join-Path $PSScriptRoot '..\..\..\..')
$stepperPath = Join-Path $root 'bsp\rockchip\rk3588-64\applications\rtpa_stepper.c'
$stepper = Get-Content $stepperPath -Raw
$failures = [System.Collections.Generic.List[string]]::new()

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

function Get-BracedBlockAfter([string]$text, [string]$marker) {
    $markerIndex = $text.IndexOf($marker)
    if ($markerIndex -lt 0) {
        return $null
    }

    $openIndex = $text.IndexOf('{', $markerIndex + $marker.Length)
    if ($openIndex -lt 0) {
        return $null
    }

    $depth = 0
    for ($i = $openIndex; $i -lt $text.Length; $i++) {
        if ($text[$i] -eq '{') {
            $depth++
        } elseif ($text[$i] -eq '}') {
            $depth--
            if ($depth -eq 0) {
                return $text.Substring($openIndex, $i - $openIndex + 1)
            }
        }
    }

    return $null
}

function Check-Text([string]$text, [string]$pattern, [string]$message) {
    if (($null -eq $text) -or ($text -notmatch $pattern)) {
        $failures.Add($message)
    }
}

$failMotion = Get-FunctionSlice `
    $stepper `
    'static void rtpa_stepper_fail_motion_locked(rt_uint32_t motor_id, rt_uint32_t error)' `
    'static void rtpa_stepper_abort_motion_locked' `
    'motion failure function'
$abortMotion = Get-FunctionSlice `
    $stepper `
    'static void rtpa_stepper_abort_motion_locked' `
    'static void rtpa_stepper_clear_home_fallback_locked' `
    'motion abort function'
$stopMotion = Get-FunctionSlice `
    $stepper `
    'static rt_uint32_t rtpa_stepper_stop_locked' `
    'static rt_uint32_t rtpa_stepper_enable_locked' `
    'motion stop function'
$homeCommand = Get-FunctionSlice `
    $stepper `
    'static rt_uint32_t rtpa_stepper_home_locked' `
    'static rt_uint32_t rtpa_stepper_set_zero_locked' `
    'HOME command function'
$waitMotion = Get-FunctionSlice `
    $stepper `
    'static rt_uint32_t rtpa_stepper_wait_motion_done' `
    'void rtpa_stepper_poll' `
    'motion wait function'

$failHomeBlock = Get-BracedBlockAfter $failMotion 'if (was_homing)'
Check-Text $failHomeBlock `
    'motor->initialized\s*=\s*RT_FALSE\s*;' `
    'rtpa_stepper_fail_motion_locked must clear initialized when the failed motion was HOME.'
Check-Text $failHomeBlock `
    'motor->zero_valid\s*=\s*RT_FALSE\s*;' `
    'rtpa_stepper_fail_motion_locked must clear zero_valid when the failed motion was HOME.'

$abortHomeBlock = Get-BracedBlockAfter $abortMotion 'if (was_homing)'
Check-Text $abortHomeBlock `
    'motor->zero_valid\s*=\s*RT_FALSE\s*;' `
    'rtpa_stepper_abort_motion_locked must clear zero_valid when the aborted motion was HOME.'
Check-Text $abortMotion `
    'motor->initialized\s*=\s*RT_FALSE\s*;' `
    'rtpa_stepper_abort_motion_locked must clear initialized after a hardware abort.'

Check-Text $stopMotion `
    'rt_bool_t\s+was_homing\s*;[\s\S]*was_homing\s*=\s*motor->homing\s*;' `
    'rtpa_stepper_stop_locked must preserve whether STOP interrupted HOME.'
$stopHomeBlock = Get-BracedBlockAfter $stopMotion 'if (was_homing)'
Check-Text $stopHomeBlock `
    'motor->initialized\s*=\s*RT_FALSE\s*;' `
    'STOP during HOME must clear initialized.'
Check-Text $stopHomeBlock `
    'motor->zero_valid\s*=\s*RT_FALSE\s*;' `
    'STOP during HOME must clear zero_valid.'

$homeFailureMatch = [regex]::Match(
    $homeCommand,
    'if\s*\(\s*ret\s*==\s*RT_EOK\s*\)\s*\{(?<success>[\s\S]*?motor->homing\s*=\s*RT_TRUE\s*;[\s\S]*?)\}\s*else\s*\{(?<failure>[\s\S]*?)\}'
)
$homeFailureBlock = if ($homeFailureMatch.Success) {
    $homeFailureMatch.Groups['failure'].Value
} else {
    $null
}
Check-Text $homeFailureBlock `
    'motor->initialized\s*=\s*RT_FALSE\s*;' `
    'A synchronous HOME start/setup failure must clear initialized.'
Check-Text $homeFailureBlock `
    'motor->zero_valid\s*=\s*RT_FALSE\s*;' `
    'A synchronous HOME start/setup failure must clear zero_valid.'

$waitTimeoutBlock = Get-BracedBlockAfter `
    $waitMotion `
    'if (rtpa_tick_reached(rt_tick_get(), deadline))'
Check-Text $waitTimeoutBlock `
    'rtpa_stepper_lock\s*\(\s*\)\s*;[\s\S]*rtpa_stepper_fail_motion_locked\s*\(\s*motor_id\s*,\s*RTPA_STEPPER_RESULT_HW_ERROR\s*\)\s*;[\s\S]*rtpa_stepper_status_write\s*\(\s*motor_id\s*\)\s*;[\s\S]*rtpa_stepper_unlock\s*\(\s*\)\s*;' `
    'A HOME wait timeout must fail the live motion under the stepper lock so HOME state is invalidated.'

if ($failures.Count -gt 0) {
    throw "HOME failure state invariants are missing:`n - $($failures -join "`n - ")"
}

Write-Host 'HOME failure state invalidation static tests passed.'
