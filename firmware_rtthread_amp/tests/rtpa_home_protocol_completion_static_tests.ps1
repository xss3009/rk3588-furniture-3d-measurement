$ErrorActionPreference = 'Stop'

. (Join-Path $PSScriptRoot 'rtpa_test_paths.ps1')
$bspDir = Resolve-RtpaBspRoot -StartPath $PSScriptRoot
$stepperPath = Join-Path $bspDir 'applications\rtpa_stepper.c'
$canPath = Join-Path $bspDir 'applications\rtpa_mks_servo_can.c'
$headerPath = Join-Path $bspDir 'applications\rtpa_mks_servo_can.h'
$stepper = Get-Content -Raw -LiteralPath $stepperPath
$can = Get-Content -Raw -LiteralPath $canPath
$header = Get-Content -Raw -LiteralPath $headerPath

function Get-Slice([string]$text, [string]$startMarker, [string]$endMarker) {
    $start = $text.LastIndexOf($startMarker)
    if ($start -lt 0) { throw "Missing start marker: $startMarker" }
    $end = $text.IndexOf($endMarker, $start + $startMarker.Length)
    if ($end -lt 0) { throw "Missing end marker: $endMarker" }
    return $text.Substring($start, $end - $start)
}

$homeCommand = Get-Slice $stepper 'static rt_uint32_t rtpa_stepper_home_locked' 'static rt_uint32_t rtpa_stepper_set_zero_locked'
$protocol = Get-Slice $stepper 'static rt_bool_t rtpa_stepper_linear_home_protocol_update_locked' 'static rt_bool_t rtpa_stepper_linear_home_run_status_update_locked'
$runStatus = Get-Slice $stepper 'static rt_bool_t rtpa_stepper_linear_home_run_status_update_locked' 'static void rtpa_stepper_update_progress_locked'
$completion = Get-Slice $stepper 'static rt_bool_t rtpa_stepper_complete_linear_home_locked' 'static rt_bool_t rtpa_stepper_recover_driver_locked'
$homeLimitOnce = Get-Slice $can 'int rtpa_mks_servo_can_set_home_limit_once' 'int rtpa_mks_servo_can_read_config('
$homeOnce = Get-Slice $can 'int rtpa_mks_servo_can_home_once' 'int rtpa_mks_servo_can_home('
$takeEvent = Get-Slice $can 'int rtpa_mks_servo_can_take_home_event' 'int rtpa_mks_servo_can_home_once'

foreach ($field in @(
    'home_ack_status',
    'home_protocol_complete',
    'home_seen_limit_in_progress',
    'home_protocol_trusted_this_boot',
    'home_next_protocol_tick'
)) {
    if ($stepper -notmatch "\b$field\b") { throw "HOME protocol state is missing $field." }
}

if ($header -notmatch 'rtpa_mks_servo_can_take_home_event') {
    throw 'The CAN API must expose a non-commanding 91H completion-event reader.'
}
if ($header -notmatch 'rtpa_mks_servo_can_set_home_limit_once') {
    throw 'The CAN API must expose a strict single-attempt 94H write.'
}
if ([regex]::Matches($homeLimitOnce, 'rtpa_mks_send_checked_once_locked\s*\(').Count -ne 1 -or
    $homeLimitOnce -match 'rtpa_mks_send_checked\s*\(|read_home_limit|recover_can|hard_reopen|servo_can_(?:reset|reboot)|for\s*\(|while\s*\(') {
    throw '94H must perform one physical write and no retry, readback, or recovery.'
}
if ($homeLimitOnce -notmatch 'rxmsg\.len\s*!=\s*3U[\s\S]*rxmsg\.data\[1\]\s*!=\s*1U[\s\S]*rtpa_mks_checksum') {
    throw '94H completion must require the documented three-byte checksum-valid status=1 ACK.'
}
if ($can -notmatch 'rtpa_mks_capture_home_event_locked') {
    throw 'CAN receive/drain paths must preserve asynchronous 91H completion events.'
}
if ($can -notmatch 'rtpa_mks_drain_rx_locked\([\s\S]*?rtpa_mks_capture_home_event_locked') {
    throw 'RX draining must latch a valid 91H status before discarding the frame.'
}
if ($can -notmatch 'rtpa_mks_read_frame\([\s\S]*?rtpa_mks_capture_home_event_locked') {
    throw 'Frame reads must latch an interleaved 91H completion event.'
}
if ($homeOnce -notmatch '\*status_out\s*=\s*rxmsg\.data\[1\][\s\S]*rxmsg\.data\[1\]\s*==\s*1U[\s\S]*return\s+RT_EOK' -or
    $homeOnce -notmatch 'rxmsg\.data\[1\]\s*>\s*2U') {
    throw 'The initial 91H transaction must preserve valid raw 0/1/2 and return success only for status=1.'
}

if ($takeEvent -notmatch 'g_home_event_mask[\s\S]*event_bit[\s\S]*g_home_event_mask\s*&=\s*\(rt_uint8_t\)~event_bit') {
    throw 'Each queued 91H status bit must be consumed exactly once without dropping its peers.'
}

if ($homeCommand -notmatch 'motor->home_ack_status\s*=\s*home_ack_status') {
    throw 'The current command must retain its validated 91H status.'
}
$linearStart = $homeCommand.IndexOf('/* Linear mechanical origin HOME')
if ($linearStart -lt 0) { throw 'Linear mechanical HOME branch is missing.' }
$linearHomeCommand = $homeCommand.Substring($linearStart)
if ($linearHomeCommand -notmatch 'rtpa_stepper_set_reply_mode_locked\(motor_id,\s*RT_TRUE,\s*RT_TRUE,\s*RT_FALSE') {
    throw 'Mechanical HOME must enable validated replies and active completion reports before 91H.'
}
$ownedIndex = $linearHomeCommand.IndexOf('motor->home_active_report_enabled = RT_TRUE')
$activeIndex = $linearHomeCommand.IndexOf('"home-active-report"', $ownedIndex)
$homeParamsIndex = $linearHomeCommand.IndexOf('rtpa_mks_servo_can_set_home_params', $activeIndex)
$configuredGuard = $linearHomeCommand.IndexOf('if (!motor->home_limit_configured_this_boot)', $homeParamsIndex)
if ($configuredGuard -le $homeParamsIndex) { throw 'Mechanical HOME is missing the per-boot configured guard.' }
$readbackIndex = $linearHomeCommand.IndexOf('rtpa_mks_servo_can_read_home_limit_once', $configuredGuard)
if ($readbackIndex -le $configuredGuard) { throw 'Mechanical HOME is missing persisted 94H readback.' }
$attemptedGuard = $linearHomeCommand.IndexOf('if (motor->home_limit_write_attempted_this_boot)', $readbackIndex)
$attemptedLatch = $linearHomeCommand.IndexOf('motor->home_limit_write_attempted_this_boot = RT_TRUE', $attemptedGuard)
$writeIndex = $linearHomeCommand.IndexOf('rtpa_mks_servo_can_set_home_limit_once', $attemptedLatch)
$ackGate = $linearHomeCommand.IndexOf('home_limit_status != 1U', $writeIndex)
$configuredLatch = $linearHomeCommand.IndexOf('motor->home_limit_configured_this_boot = RT_TRUE', $ackGate)
$statusIndex = $linearHomeCommand.IndexOf('rtpa_mks_servo_can_read_home_status', $configuredLatch)
if (($ownedIndex -lt 0) -or ($activeIndex -le $ownedIndex) -or
    ($homeParamsIndex -le $activeIndex) -or ($configuredGuard -le $homeParamsIndex) -or
    ($readbackIndex -le $configuredGuard) -or ($attemptedGuard -le $readbackIndex) -or
    ($attemptedLatch -le $attemptedGuard) -or ($writeIndex -le $attemptedLatch) -or
    ($ackGate -le $writeIndex) -or ($configuredLatch -le $ackGate)) {
    throw 'Mechanical HOME must ACK active 8CH, read persisted 94H, then latch at most one mismatched write per boot.'
}
if ($statusIndex -lt 0) { throw 'Mechanical HOME is missing the pre-command 3BH snapshot.' }
$writeGate = $linearHomeCommand.Substring($configuredGuard, $statusIndex - $configuredGuard)
if ($writeGate -notmatch 'if\s*\(motor->home_limit_write_attempted_this_boot\)[\s\S]*goto\s+linear_home_failed' -or
    $writeGate -notmatch 'if\s*\(\(ret\s*!=\s*RT_EOK\)\s*\|\|\s*\(home_limit_status\s*!=\s*1U\)\)[\s\S]*goto\s+linear_home_failed') {
    throw 'Uncertain or failed 94H must branch to failure before 3BH, active 8CH, and 91H.'
}
if ([regex]::Matches($linearHomeCommand, 'rtpa_mks_servo_can_read_home_limit_once\s*\(').Count -ne 1 -or
    [regex]::Matches($linearHomeCommand, 'rtpa_mks_servo_can_set_home_limit_once\s*\(').Count -ne 1) {
    throw 'Mechanical HOME must use one persisted 94H read and one guarded physical write call site.'
}
if (($ownedIndex -lt 0) -or ($ownedIndex -ge $activeIndex)) {
    throw 'Mechanical HOME must own active-report cleanup before sending 8CH.'
}
$homeIndex = $linearHomeCommand.IndexOf('rtpa_mks_servo_can_home_once', $activeIndex)
if ($homeIndex -le $activeIndex) {
    throw 'Active completion reporting must be enabled before all HOME configuration traffic and the single 91H command.'
}
if ([regex]::Matches($linearHomeCommand, 'rtpa_mks_servo_can_home_once\s*\(').Count -ne 1) {
    throw 'Mechanical HOME must retain exactly one physical 91H call site.'
}
$firstMoving = $linearHomeCommand.IndexOf('motor->moving = RT_TRUE', $homeIndex)
$startAckGate = if ($firstMoving -gt $homeIndex) {
    $linearHomeCommand.Substring($homeIndex, $firstMoving - $homeIndex)
} else { '' }
if (($firstMoving -le $homeIndex) -or
    ($startAckGate -notmatch 'if\s*\(\(ret\s*!=\s*RT_EOK\)\s*\|\|\s*!home_start_confirmed\)[\s\S]{0,500}goto\s+linear_home_failed') -or
    ($startAckGate -notmatch '\(ret\s*==\s*RT_EOK\)\s*&&\s*\(home_ack_status\s*==\s*1U\)[\s\S]{0,240}home_start_confirmed\s*=\s*RT_TRUE') -or
    ($startAckGate -notmatch 'motor->home_ack_status\s*=\s*home_ack_status')) {
    throw 'Initial 91H must preserve raw status and require current-command status=1 start evidence before publishing HOME busy state.'
}
if ($linearHomeCommand -match 'home_ack_status\s*==\s*2U[\s\S]{0,240}home_protocol_complete\s*=\s*RT_TRUE') {
    throw 'Initial 91H status=2 must remain pending until current-cycle status=1 start evidence exists.'
}
$waitStart = $linearHomeCommand.IndexOf('home_start_wait_start_tick = rt_tick_get();', $homeIndex)
$fallbackStart = $linearHomeCommand.IndexOf(
    'if (home_start_wait_expired && !home_start_confirmed)',
    [Math]::Max(0, $waitStart))
$startGate = $linearHomeCommand.IndexOf(
    'if ((ret != RT_EOK) || !home_start_confirmed)',
    [Math]::Max(0, $fallbackStart))
if (($waitStart -lt 0) -or ($fallbackStart -le $waitStart) -or
    ($startGate -le $fallbackStart)) {
    throw 'Unable to isolate the event-only start wait and its timeout fallback.'
}
$eventWait = $linearHomeCommand.Substring($waitStart, $fallbackStart - $waitStart)
$timeoutFallback = $linearHomeCommand.Substring($fallbackStart, $startGate - $fallbackStart)
if ([regex]::Matches($eventWait, 'rtpa_mks_servo_can_take_home_event\s*\(').Count -ne 1 -or
    $eventWait -match 'rtpa_mks_servo_can_(?:probe_home_evidence_once|read_run_status|read_home_status|home_once)\s*\(') {
    throw 'The full 3000 ms start wait must consume 91H events without periodic F1/3BH or another 91H.'
}
if ([regex]::Matches($timeoutFallback, 'rtpa_mks_servo_can_probe_home_evidence_once\s*\(').Count -ne 1 -or
    $timeoutFallback -match 'rtpa_mks_servo_can_(?:home_once|read_run_status|read_home_status)\s*\(') {
    throw 'Only timeout may authorize one combined F1/3BH fallback probe.'
}

foreach ($required in @(
    'rtpa_mks_servo_can_take_home_event',
    'event_status == 0U',
    'home_start_confirmed = RT_FALSE',
    'event_status == 1U',
    'home_start_confirmed = RT_TRUE',
    'event_status == 2U',
    'if (!motor->home_start_confirmed)',
    'home_protocol_complete = RT_TRUE',
    'home_protocol_trusted_this_boot = RT_TRUE',
    'home_reported_failure = RT_TRUE'
)) {
    if (-not $protocol.Contains($required)) { throw "HOME protocol updater is missing: $required" }
}
if ($protocol -match 'rtpa_mks_servo_can_(?:read_run_status|read_home_status|probe_home_evidence_once)\s*\(') {
    throw 'The active HOME protocol updater must not issue periodic F1/3BH probes.'
}

$event1Start = $protocol.IndexOf('if (event_status == 1U)')
$event2Start = $protocol.IndexOf('if (event_status == 2U)')
$event2End = $protocol.IndexOf('home unsupported 91H event=', $event2Start)
if (($event1Start -lt 0) -or ($event2Start -le $event1Start) -or
    ($event2End -le $event2Start)) {
    throw 'Unable to isolate asynchronous 91H status=2 handling.'
}
$event1 = $protocol.Substring($event1Start, $event2Start - $event1Start)
$event2 = $protocol.Substring($event2Start, $event2End - $event2Start)
if ($event1 -notmatch 'home_start_confirmed\s*=\s*RT_TRUE' -or
    $event1 -match 'home_protocol_complete\s*=\s*RT_TRUE') {
    throw 'Asynchronous 91H status=1 must confirm start without synthesizing completion.'
}
if ($event2 -notmatch 'if\s*\(\s*!motor->home_start_confirmed\s*\)[\s\S]{0,260}home_reported_failure\s*=\s*RT_TRUE[\s\S]{0,300}home_protocol_complete\s*=\s*RT_TRUE[\s\S]{0,180}home_protocol_trusted_this_boot\s*=\s*RT_TRUE') {
    throw 'After status=1, asynchronous 91H status=2 must complete HOME; without status=1 it must fail closed.'
}

if ($completion -notmatch 'motor->home_protocol_complete') {
    throw 'HOME completion must require authoritative protocol completion.'
}
$positionEvidence = $completion.IndexOf('rtpa_stepper_confirm_linear_home_position_locked')
$protocolGate = $completion.Substring(0, $positionEvidence)
if ($protocolGate -notmatch '!motor->homing\s*\|\|\s*!motor->home_protocol_complete[\s\S]{0,180}return\s+RT_FALSE') {
    throw 'F1 stopped and near-zero 31H must not reach zero publication without authoritative protocol completion.'
}
$protocolUpdate = $runStatus.IndexOf('rtpa_stepper_linear_home_protocol_update_locked')
$completionGate = $runStatus.IndexOf(
    'if (!motor->home_protocol_complete)',
    [Math]::Max(0, $protocolUpdate))
$firstRuntimeF1 = $runStatus.IndexOf(
    'rtpa_mks_servo_can_read_run_status',
    [Math]::Max(0, $completionGate))
if (($protocolUpdate -lt 0) -or ($completionGate -le $protocolUpdate) -or
    ($firstRuntimeF1 -le $completionGate)) {
    throw 'Runtime F1 polling must remain disabled until 91H status=2 completes the protocol.'
}
$stopped = $runStatus.IndexOf('if (run_status == RTPA_MKS_RUN_STATUS_STOPPED)', $firstRuntimeF1)
$finish = $runStatus.IndexOf('rtpa_stepper_finish_home_locked', $stopped)
if (($stopped -lt 0) -or ($finish -le $stopped) -or
    ($runStatus.Substring($stopped, $finish - $stopped) -notmatch '!motor->home_protocol_complete[\s\S]{0,500}return\s+RT_TRUE')) {
    throw 'Stopped F1 must await status1-correlated 91H status2 before finish_home can publish zero_valid/OK.'
}
if ($completion -match '!motor->home_seen_run_status_5') {
    throw 'F1 status=5 is diagnostic and must not be a mandatory completion prerequisite.'
}
if ($completion -notmatch 'rtpa_stepper_confirm_linear_home_position_locked[\s\S]*rtpa_mks_servo_can_read_position[\s\S]*rtpa_mks_servo_can_read_run_status[\s\S]*RTPA_MKS_RUN_STATUS_STOPPED') {
    throw 'Protocol completion must still require three stable 31H samples and final F1=1.'
}

Write-Host 'HOME protocol-authoritative completion static tests passed.'
