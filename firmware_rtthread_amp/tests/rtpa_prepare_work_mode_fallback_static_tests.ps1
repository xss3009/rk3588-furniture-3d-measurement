$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$stepperPath = Join-Path $root 'applications/rtpa_stepper.c'
$stepper = Get-Content -Raw -LiteralPath $stepperPath

function Get-FunctionSlice(
    [string]$Text,
    [string]$StartMarker,
    [string]$EndMarker,
    [string]$Description
) {
    $start = $Text.IndexOf($StartMarker)
    if ($start -lt 0) {
        throw "$Description start marker is missing."
    }

    $end = $Text.IndexOf($EndMarker, $start + $StartMarker.Length)
    if ($end -lt 0) {
        throw "$Description end marker is missing."
    }

    return $Text.Substring($start, $end - $start)
}

function Require-Text([string]$Text, [string]$Pattern, [string]$Message) {
    if ($Text -notmatch $Pattern) {
        throw $Message
    }
}

$prepare = Get-FunctionSlice `
    $stepper `
    'static rt_uint32_t rtpa_stepper_prepare_motor_locked_ex' `
    'static rt_uint32_t rtpa_stepper_prepare_motor_locked' `
    'stepper motor prepare function'
$workModeFailure = Get-FunctionSlice `
    $prepare `
    'ret = rtpa_mks_servo_can_set_work_mode' `
    'if (motor->initialized && !motor->enabled)' `
    'prepare set-work-mode failure handling'

if ($workModeFailure -match 'motor->can_error_count\+\+;[\s\S]*rtpa_stepper_position_probe_fallback_locked') {
    throw 'Prepare must not count a missing 0x82 status reply before position fallback determines node health.'
}
Require-Text $workModeFailure `
    'fallback_ok\s*=\s*rtpa_stepper_position_probe_fallback_locked\(motor_id,\s*"prepare-work-mode"\)' `
    'Prepare must record whether the 0x31 position fallback recovered the 0x82 failure.'
Require-Text $workModeFailure `
    'if\s*\(fallback_ok\)[\s\S]*if\s*\(ret\s*!=\s*-RT_ETIMEOUT\)[\s\S]*motor->can_error_count\+\+' `
    'A recovered non-timeout 0x82 protocol error must still increment the CAN error count.'
Require-Text $workModeFailure `
    'if\s*\(ret\s*!=\s*-RT_ETIMEOUT\)[\s\S]*motor->can_error_count\+\+[\s\S]*else\s*\{[\s\S]*CAN error count unchanged' `
    'A recovered 0x82 status timeout must leave the CAN error count unchanged.'
Require-Text $workModeFailure `
    'if\s*\(fallback_ok\)[\s\S]*RTPA_STEPPER_RESULT_OK[\s\S]*else\s*\{[\s\S]*motor->can_error_count\+\+[\s\S]*RTPA_STEPPER_RESULT_HW_ERROR' `
    'A failed position fallback must still count the 0x82 failure and retain a hardware error result.'

Write-Host 'Prepare work-mode position fallback static tests passed.'
