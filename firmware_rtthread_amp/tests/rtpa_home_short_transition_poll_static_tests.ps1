$ErrorActionPreference = 'Stop'

. (Join-Path $PSScriptRoot 'rtpa_test_paths.ps1')
$bspDir = Resolve-RtpaBspRoot -StartPath $PSScriptRoot
$stepperPath = Join-Path $bspDir 'applications\rtpa_stepper.c'
$stepper = Get-Content -Raw -LiteralPath $stepperPath

function Get-Slice([string]$text, [string]$startMarker, [string]$endMarker) {
    $start = $text.LastIndexOf($startMarker)
    if ($start -lt 0) { throw "Missing start marker: $startMarker" }
    $end = $text.IndexOf($endMarker, $start + $startMarker.Length)
    if ($end -lt 0) { throw "Missing end marker: $endMarker" }
    return $text.Substring($start, $end - $start)
}

$protocol = Get-Slice `
    $stepper `
    'static rt_bool_t rtpa_stepper_linear_home_protocol_update_locked' `
    'static rt_bool_t rtpa_stepper_linear_home_run_status_update_locked'
$runStatus = Get-Slice `
    $stepper `
    'static rt_bool_t rtpa_stepper_linear_home_run_status_update_locked' `
    'static void rtpa_stepper_update_progress_locked'
$homeCommand = Get-Slice `
    $stepper `
    'static rt_uint32_t rtpa_stepper_home_locked' `
    'static rt_uint32_t rtpa_stepper_set_zero_locked'

if ($stepper -match '#define\s+RTPA_MKS_HOME_START_STATUS_POLL_MS\b') {
    throw 'HOME start must not restore the legacy periodic startup F1 cadence.'
}
if ($stepper -notmatch '#define\s+RTPA_MKS_HOME_EVENT_POLL_MS\s+50U' -or
    $stepper -notmatch '#define\s+RTPA_MKS_HOME_START_WAIT_MS\s+3000U') {
    throw 'Short HOME transitions require a 50 ms event cadence within the full 3000 ms start window.'
}
if ([regex]::Matches($protocol, 'rtpa_mks_servo_can_take_home_event\s*\(').Count -ne 1 -or
    $protocol -match 'rtpa_mks_servo_can_(?:read_run_status|read_home_status|probe_home_evidence_once)\s*\(') {
    throw 'The active HOME protocol updater must only consume queued 91H events.'
}
$protocolCall = $runStatus.IndexOf('rtpa_stepper_linear_home_protocol_update_locked')
$completeGate = $runStatus.IndexOf(
    'if (!motor->home_protocol_complete)',
    [Math]::Max(0, $protocolCall))
$firstF1 = $runStatus.IndexOf(
    'rtpa_mks_servo_can_read_run_status',
    [Math]::Max(0, $completeGate))
if (($protocolCall -lt 0) -or ($completeGate -le $protocolCall) -or
    ($firstF1 -le $completeGate)) {
    throw 'Periodic F1 must remain behind the 91H protocol-complete gate.'
}
$preF1 = $runStatus.Substring(0, $firstF1)
if ($preF1 -match 'rtpa_mks_servo_can_(?:read_run_status|read_home_status)\s*\(' -or
    $preF1 -notmatch 'if\s*\(\s*!motor->home_protocol_complete\s*\)\s*\{\s*return\s+RT_TRUE\s*;') {
    throw 'Before status=2, HOME must return after event processing without periodic F1 or 3BH.'
}

$waitStart = $homeCommand.IndexOf('home_start_wait_start_tick = rt_tick_get();')
$fallbackStart = $homeCommand.IndexOf(
    'if (home_start_wait_expired && !home_start_confirmed)',
    [Math]::Max(0, $waitStart))
$finalGate = $homeCommand.IndexOf(
    'if ((ret != RT_EOK) || !home_start_confirmed)',
    [Math]::Max(0, $fallbackStart))
if (($waitStart -lt 0) -or ($fallbackStart -le $waitStart) -or
    ($finalGate -le $fallbackStart)) {
    throw 'Unable to isolate the event-only start wait and timeout fallback.'
}
$eventWait = $homeCommand.Substring($waitStart, $fallbackStart - $waitStart)
$fallback = $homeCommand.Substring($fallbackStart, $finalGate - $fallbackStart)
if ([regex]::Matches($eventWait, 'rtpa_mks_servo_can_take_home_event\s*\(').Count -ne 1 -or
    $eventWait -match 'rtpa_mks_servo_can_(?:probe_home_evidence_once|read_run_status|read_home_status|home_once)\s*\(') {
    throw 'The 3000 ms start wait must be event-only and must not issue F1, 3BH, or another 91H.'
}
if ([regex]::Matches($fallback, 'rtpa_mks_servo_can_probe_home_evidence_once\s*\(').Count -ne 1 -or
    $fallback -match 'rtpa_mks_servo_can_(?:home_once|read_run_status|read_home_status)\s*\(') {
    throw 'Only the expired start wait may run one combined F1/3BH fallback probe.'
}
if ($homeCommand -notmatch 'motor->home_next_protocol_tick\s*=\s*motor->start_tick\s*;' -or
    $homeCommand -notmatch 'motor->next_feedback_tick\s*=\s*motor->start_tick\s*;') {
    throw 'Accepted HOME must schedule immediate event processing without bypassing its completion gate.'
}

Write-Host 'HOME short-transition event polling static tests passed.'
