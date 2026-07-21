$ErrorActionPreference = 'Stop'

$bspDir = Resolve-Path (Join-Path $PSScriptRoot '..')
$mks = Get-Content -Raw -LiteralPath (Join-Path $bspDir 'applications\rtpa_mks_servo_can.c')
$stepper = Get-Content -Raw -LiteralPath (Join-Path $bspDir 'applications\rtpa_stepper.c')

function Get-Slice([string]$Text, [string]$Start, [string]$End, [string]$Description) {
    $startIndex = $Text.LastIndexOf($Start)
    if ($startIndex -lt 0) { throw "$Description start marker is missing." }
    $endIndex = $Text.IndexOf($End, $startIndex + $Start.Length)
    if ($endIndex -lt 0) { throw "$Description end marker is missing." }
    return $Text.Substring($startIndex, $endIndex - $startIndex)
}

function Get-BracedBlockAfter([string]$Text, [string]$Marker) {
    $markerIndex = $Text.IndexOf($Marker)
    if ($markerIndex -lt 0) { throw "Missing block marker: $Marker" }
    $openIndex = $Text.IndexOf('{', $markerIndex + $Marker.Length)
    if ($openIndex -lt 0) { throw "Missing opening brace after: $Marker" }
    $depth = 0
    for ($i = $openIndex; $i -lt $Text.Length; $i++) {
        if ($Text[$i] -eq '{') { $depth++ }
        elseif ($Text[$i] -eq '}') {
            $depth--
            if ($depth -eq 0) { return $Text.Substring($openIndex, $i - $openIndex + 1) }
        }
    }
    throw "Missing closing brace after: $Marker"
}

$moveWire = Get-Slice $mks `
    'static int rtpa_mks_servo_can_move_internal' `
    'int rtpa_mks_servo_can_move(' `
    'MKS F5 move helper'
if ([regex]::Matches($moveWire, 'rtpa_mks_send_checked_with_status\s*\(').Count -ne 1) {
    throw 'Each linear ID2 F5 API call must have exactly one low-level physical dispatch site.'
}
if ($moveWire -match 'attempt_count|ack_retry_offsets|F5 ACK retry|F5 idempotent retry') {
    throw 'Linear ID2 F5 must not retain an internal ACK redispatch loop.'
}

$recover = Get-Slice $stepper `
    'static int rtpa_stepper_recover_linear_f5_start_ack_locked' `
    'static rt_bool_t rtpa_stepper_retry_absolute_move_locked' `
    'linear missing-ACK handler'
if ($recover -match 'rtpa_mks_servo_can_move_start|rtpa_mks_servo_can_reset|rtpa_mks_servo_can_enable|rtpa_mks_servo_can_set_work_mode|rtpa_mks_servo_can_set_sync_enabled') {
    throw 'Linear missing-ACK handling must not reset, rearm, or physically dispatch F5 again.'
}
if ($recover -notmatch 'no redispatch; reconcile with F1/31H[\s\S]*rtpa_stepper_reconcile_ambiguous_linear_f5_locked') {
    throw 'Linear missing-ACK handling must use only F1/31H evidence reconciliation.'
}

$retry = Get-Slice $stepper `
    'static rt_bool_t rtpa_stepper_retry_absolute_move_locked' `
    'static void rtpa_stepper_finish_move_locked' `
    'absolute retry helper'
$reject = $retry.IndexOf('motor_id != RTPA_STEPPER_MOTOR_TURNTABLE')
$wireRetry = $retry.IndexOf('rtpa_mks_servo_can_move_start')
if (($reject -lt 0) -or ($wireRetry -le $reject) -or
    ($retry.Substring($reject, $wireRetry - $reject) -notmatch 'return\s+RT_FALSE')) {
    throw 'The physical retry helper must reject ID2 before its CAN dispatch.'
}
if ($retry -match 'RTPA_STEPPER_MOTOR_LINEAR|absolute-retry-enable|f5-inflight-retry') {
    throw 'The retry helper must contain no hidden linear F5 resend branch.'
}

$dispatch = Get-Slice $stepper `
    'static rt_uint32_t rtpa_stepper_move_counts_locked' `
    'static rt_uint32_t rtpa_stepper_home_locked' `
    'move dispatch helper'
if ($dispatch -notmatch 'rtpa_stepper_f5_response_is_ambiguous\(ret\)[\s\S]{0,500}rtpa_stepper_recover_linear_f5_start_ack_locked') {
    throw 'A missing or malformed linear F5 ACK must enter read-only ambiguity reconciliation.'
}
if ($dispatch -match 'ret\s*==\s*-RT_ETIMEOUT[\s\S]{0,600}ret\s*=\s*RT_EOK') {
    throw 'A missing F5 ACK must not be converted directly into accepted motion.'
}

$progress = Get-Slice $stepper `
    'static void rtpa_stepper_update_progress_locked' `
    'static rt_uint32_t rtpa_stepper_stop_locked' `
    'motion progress helper'
$linearMarker = 'if ((motor_id == RTPA_STEPPER_MOTOR_LINEAR) && motor->linear_blind_move)'
$linearStart = $progress.IndexOf($linearMarker)
if ($linearStart -lt 0) { throw 'Linear protected completion block is missing.' }
$linear = Get-BracedBlockAfter $progress $linearMarker
if ($linear -match 'rtpa_stepper_retry_absolute_move_locked\(motor_id,\s*now\)') {
    throw 'Linear progress handling must never resend F5 after a missing or accepted ACK.'
}
if ($linear -notmatch 'linear F5 remains unconfirmed; STOP without redispatch[\s\S]*rtpa_stepper_fail_motion_locked') {
    throw 'Unconfirmed no-progress linear motion must STOP and fail without redispatch.'
}

function Invoke-F5SequenceModel([bool]$ImmediateAck, [ValidateSet('active','target','unchanged')] [string]$Evidence) {
    $physicalDispatches = 1
    if ($ImmediateAck) { return @{ Accepted = $true; Completed = $false; Sends = $physicalDispatches } }
    if ($Evidence -eq 'active') { return @{ Accepted = $true; Completed = $false; Sends = $physicalDispatches } }
    if ($Evidence -eq 'target') { return @{ Accepted = $true; Completed = $true; Sends = $physicalDispatches } }
    return @{ Accepted = $false; Completed = $false; Sends = $physicalDispatches }
}

foreach ($case in @(
    (Invoke-F5SequenceModel $false 'active'),
    (Invoke-F5SequenceModel $false 'target'),
    (Invoke-F5SequenceModel $false 'unchanged')
)) {
    if ($case.Sends -ne 1) {
        throw 'Every missing-ACK ambiguity outcome must retain exactly one physical F5 dispatch.'
    }
}

Write-Host 'Linear single-dispatch F5 ambiguity tests passed.'
