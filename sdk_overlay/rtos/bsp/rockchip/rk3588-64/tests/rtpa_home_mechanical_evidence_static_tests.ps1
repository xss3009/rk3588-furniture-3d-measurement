$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$stepperPath = Join-Path $root 'applications/rtpa_stepper.c'
$stepper = Get-Content -Raw -LiteralPath $stepperPath

function Require-Text([string]$text, [string]$pattern, [string]$message) {
    if ($text -notmatch $pattern) {
        throw $message
    }
}

$start = $stepper.LastIndexOf('static rt_bool_t rtpa_stepper_complete_linear_home_locked(')
$end = $stepper.IndexOf('static rt_bool_t rtpa_stepper_recover_driver_locked(', $start)
if (($start -lt 0) -or ($end -lt 0)) {
    throw 'Linear HOME completion function markers are missing.'
}
$complete = $stepper.Substring($start, $end - $start)
$protocolStart = $stepper.LastIndexOf('static rt_bool_t rtpa_stepper_linear_home_protocol_update_locked(')
$protocolEnd = $stepper.IndexOf('static rt_bool_t rtpa_stepper_linear_home_run_status_update_locked(', $protocolStart)
if (($protocolStart -lt 0) -or ($protocolEnd -lt 0)) {
    throw 'Linear HOME protocol function markers are missing.'
}
$protocol = $stepper.Substring($protocolStart, $protocolEnd - $protocolStart)

Require-Text $complete `
    'motor->home_protocol_complete' `
    'HOME completion must require authoritative 91H status=2 evidence.'
if ($complete -match '!motor->home_seen_run_status_5') {
    throw 'F1 status=5 must remain diagnostic rather than mandatory.'
}
Require-Text $protocol `
    'event_status\s*==\s*1U[\s\S]{0,180}home_start_confirmed\s*=\s*RT_TRUE' `
    'A delayed 91H status=1 must remain current-command start evidence.'
Require-Text $protocol `
    'event_status\s*==\s*2U[\s\S]{0,220}if\s*\(\s*!motor->home_start_confirmed\s*\)[\s\S]{0,260}home_reported_failure\s*=\s*RT_TRUE[\s\S]{0,260}home_protocol_complete\s*=\s*RT_TRUE' `
    '91H status=2 must fail closed without status=1 and complete only a confirmed current HOME.'
if ($protocol -match 'rtpa_mks_servo_can_(?:read_run_status|read_home_status|probe_home_evidence_once)\s*\(') {
    throw 'The active HOME protocol updater must not issue periodic F1/3BH queries.'
}
Require-Text $complete `
    'rtpa_mks_servo_can_read_position[\s\S]*rtpa_stepper_commit_hardware_position_locked[\s\S]*rtpa_mks_servo_can_read_run_status[\s\S]*run_status\s*!=\s*RTPA_MKS_RUN_STATUS_STOPPED' `
    'HOME completion must require fresh 31H hardware position and a final F1 stopped result.'
if ($complete -match 'rtpa_mks_servo_can_clear_stall|rtpa_mks_servo_can_read_position_error|rtpa_stepper_rearm_home_endpoint_locked|rtpa_mks_servo_can_stop|rtpa_mks_servo_can_set_zero') {
    throw 'HOME completion must not use 3DH, 39H, endpoint rearm, F7, or 92H.'
}

Write-Host 'Linear HOME mechanical-evidence static tests passed.'
