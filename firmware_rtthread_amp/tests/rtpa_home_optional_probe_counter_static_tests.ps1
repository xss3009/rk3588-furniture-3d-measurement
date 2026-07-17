$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$stepper = Get-Content -Raw -LiteralPath (Join-Path $root 'applications/rtpa_stepper.c')

function Require-Text([string]$text, [string]$pattern, [string]$message) {
    if ($text -notmatch $pattern) {
        throw $message
    }
}

$lossyStart = $stepper.LastIndexOf('static rt_bool_t rtpa_stepper_confirm_linear_home_position_lossy_locked(')
$lossyEnd = $stepper.IndexOf('static rt_bool_t rtpa_stepper_rearm_home_endpoint_locked(', $lossyStart)
$protocolStart = $stepper.LastIndexOf('static rt_bool_t rtpa_stepper_linear_home_protocol_update_locked(')
$protocolEnd = $stepper.IndexOf('static rt_bool_t rtpa_stepper_linear_home_run_status_update_locked(', $protocolStart)
if (($lossyStart -lt 0) -or ($lossyEnd -lt 0) -or ($protocolStart -lt 0) -or ($protocolEnd -lt 0)) {
    throw 'HOME optional-probe function markers are missing.'
}
$lossy = $stepper.Substring($lossyStart, $lossyEnd - $lossyStart)
$protocol = $stepper.Substring($protocolStart, $protocolEnd - $protocolStart)

Require-Text $lossy `
    'ret\s*!=\s*RT_EOK[\s\S]{0,220}ret\s*!=\s*-RT_ETIMEOUT[\s\S]{0,180}motor->can_error_count\+\+' `
    'Recoverable 31H timeout samples must not increment the permanent CAN error counter.'
if ($protocol -match 'motor->can_error_count\+\+') {
    throw 'Queued HOME event handling must not increment the permanent CAN error counter.'
}
Require-Text $protocol `
    'event_status\s*==\s*0U[\s\S]{0,220}home_reported_failure\s*=\s*RT_TRUE[\s\S]{0,160}zero_valid\s*=\s*RT_FALSE' `
    'A failed 91H event must fail HOME and invalidate zero.'
Require-Text $protocol `
    'rtpa_mks_servo_can_take_home_event' `
    'The protocol poller must preserve the authoritative asynchronous 91H completion path.'
if ($protocol -match 'rtpa_mks_servo_can_(?:read_run_status|read_home_status|probe_home_evidence_once)\s*\(') {
    throw 'The active HOME protocol updater must not issue optional F1/3BH probes.'
}
Require-Text $protocol `
    'event_status\s*==\s*2U[\s\S]{0,220}!motor->home_start_confirmed[\s\S]{0,260}home_reported_failure\s*=\s*RT_TRUE[\s\S]{0,280}home_protocol_complete\s*=\s*RT_TRUE' `
    'Status=2 must complete only after current-command status=1 evidence.'

Write-Host 'HOME optional-probe error-counter static tests passed.'
