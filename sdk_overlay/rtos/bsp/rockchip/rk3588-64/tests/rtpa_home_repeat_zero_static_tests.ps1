$ErrorActionPreference = 'Stop'

. (Join-Path $PSScriptRoot 'rtpa_test_paths.ps1')
$bspDir = Resolve-RtpaBspRoot -StartPath $PSScriptRoot
$stepperPath = Join-Path $bspDir 'applications\rtpa_stepper.c'
$stepper = Get-Content $stepperPath -Raw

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

$homeCommand = Get-FunctionSlice `
    $stepper `
    'static rt_uint32_t rtpa_stepper_home_locked' `
    'static rt_uint32_t rtpa_stepper_set_zero_locked' `
    'home command'

$homeComplete = Get-FunctionSlice `
    $stepper `
    'static rt_bool_t rtpa_stepper_complete_linear_home_locked' `
    'static rt_bool_t rtpa_stepper_recover_driver_locked' `
    'linear home completion'
$homeProtocol = Get-FunctionSlice `
    $stepper `
    'static rt_bool_t rtpa_stepper_linear_home_protocol_update_locked' `
    'static rt_bool_t rtpa_stepper_linear_home_run_status_update_locked' `
    'linear home protocol update'

if ($stepper -notmatch 'rt_int64_t\s+home_start_position_counts\s*;') {
    throw 'The motor state must retain the position sampled before HOME dispatch.'
}
if ($stepper -notmatch 'rt_bool_t\s+home_start_zero_valid\s*;') {
    throw 'The motor state must retain whether HOME started from a trusted zero.'
}

$capturePosition = $homeCommand.IndexOf('motor->home_start_position_counts = motor->actual_position_counts;')
$captureZero = $homeCommand.IndexOf('motor->home_start_zero_valid = motor->zero_valid')
$clearZero = $homeCommand.IndexOf('motor->zero_valid = RT_FALSE;', $captureZero)
if (($capturePosition -lt 0) -or ($captureZero -lt 0) -or ($clearZero -lt 0) -or
    ($capturePosition -gt $clearZero) -or ($captureZero -gt $clearZero)) {
    throw 'HOME must snapshot position and zero validity before clearing zero_valid.'
}

if ($homeComplete -match 'home_start_position_counts\s*=\s*motor->actual_position_counts') {
    throw 'HOME completion must not sample the start position after motion has finished.'
}
if ($homeProtocol -notmatch 'event_status\s*==\s*0U[\s\S]{0,220}home_reported_failure\s*=\s*RT_TRUE[\s\S]{0,160}zero_valid\s*=\s*RT_FALSE') {
    throw 'A failed 91H event must still fail HOME and invalidate zero state.'
}
if ($homeProtocol -notmatch 'event_status\s*==\s*2U[\s\S]{0,220}!motor->home_start_confirmed[\s\S]{0,260}home_reported_failure\s*=\s*RT_TRUE[\s\S]{0,280}home_protocol_complete\s*=\s*RT_TRUE') {
    throw 'Repeat HOME status=2 must require current-command status=1 evidence.'
}
if ($homeProtocol -match 'rtpa_mks_servo_can_(?:read_run_status|read_home_status|probe_home_evidence_once)\s*\(') {
    throw 'Repeat HOME protocol processing must not issue periodic F1/3BH probes.'
}
if ($homeComplete -notmatch 'home_protocol_complete') {
    throw 'Repeat HOME must still require authoritative protocol completion.'
}
if ($homeComplete -match '!motor->home_seen_run_status_5') {
    throw 'Repeat HOME must not require observing transient F1 status=5.'
}
if ($homeComplete -notmatch 'rtpa_stepper_confirm_linear_home_position_locked') {
    throw 'Repeat HOME must still require bounded stable 31H endpoint feedback.'
}
if ($homeComplete -notmatch 'RTPA_MKS_HOME_POSITION_TOLERANCE_COUNTS[\s\S]*rtpa_stepper_commit_hardware_position_locked') {
    throw 'Repeat HOME must commit a final near-zero hardware position.'
}
if ($homeComplete -notmatch 'rtpa_mks_servo_can_read_run_status[\s\S]*run_status\s*!=\s*RTPA_MKS_RUN_STATUS_STOPPED') {
    throw 'Repeat HOME must still require a final F1 stopped readback.'
}
if ([regex]::Matches($homeCommand, 'rtpa_mks_servo_can_home_once\s*\(').Count -ne 1) {
    throw 'Repeat HOME must retain exactly one physical 91H call site.'
}

Write-Host 'Repeat-at-trusted-zero HOME static tests passed.'
