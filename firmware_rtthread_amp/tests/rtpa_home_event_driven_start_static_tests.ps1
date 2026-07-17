$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$stepperPath = Join-Path $root 'applications\rtpa_stepper.c'
$mksPath = Join-Path $root 'applications\rtpa_mks_servo_can.c'
$stepper = Get-Content -Raw -LiteralPath $stepperPath
$mks = Get-Content -Raw -LiteralPath $mksPath

function Get-Slice(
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

function Test-UsesFullStartWait([string]$text, [string]$window) {
    if ($window -match 'rtpa_stepper_ms_to_tick\(\s*3000U\s*\)') {
        return $true
    }
    $definitions = [regex]::Matches(
        $text,
        '#define\s+(RTPA_[A-Z0-9_]*HOME[A-Z0-9_]*(?:WAIT|TIMEOUT|EVIDENCE)[A-Z0-9_]*)\s+3000U')
    foreach ($definition in $definitions) {
        if ($window.Contains($definition.Groups[1].Value)) {
            return $true
        }
    }
    return $false
}

$homeDispatch = Get-Slice $stepper 'static rt_uint32_t rtpa_stepper_home_locked' 'static rt_uint32_t rtpa_stepper_set_zero_locked' 'linear HOME dispatch'
$protocol = Get-Slice $stepper 'static rt_bool_t rtpa_stepper_linear_home_protocol_update_locked' 'static rt_bool_t rtpa_stepper_linear_home_run_status_update_locked' 'linear HOME protocol update'
$capture = Get-Slice $mks 'static void rtpa_mks_capture_home_event_locked' 'static void rtpa_mks_drain_rx_locked' 'HOME event capture'
$takeEvent = Get-Slice $mks 'int rtpa_mks_servo_can_take_home_event' 'int rtpa_mks_servo_can_home_once' 'HOME event pop'

$violations = @()
$homeCall = $homeDispatch.IndexOf('ret = rtpa_mks_servo_can_home_once')
$finalGate = $homeDispatch.IndexOf(
    'if ((ret != RT_EOK) || !home_start_confirmed)',
    [Math]::Max(0, $homeCall))
if (($homeCall -lt 0) -or ($finalGate -le $homeCall)) {
    $violations += 'Cannot isolate the 91H start-decision window.'
}
else {
    $startDecision = $homeDispatch.Substring(
        $homeCall,
        $finalGate - $homeCall)
    if ($startDecision -notmatch '\(ret\s*==\s*RT_EOK\)\s*&&\s*\(home_ack_status\s*==\s*1U\)[\s\S]{0,320}?home_start_confirmed\s*=\s*RT_TRUE\s*;') {
        $violations += 'A synchronous validated 91H status=1 must directly confirm HOME start.'
    }

    $timeoutMatch = [regex]::Match(
        $startDecision,
        'ret\s*==\s*-RT_ETIMEOUT')
    if (-not $timeoutMatch.Success) {
        $violations += 'The 91H synchronous-timeout start-wait branch is missing.'
    }
    else {
        $timeoutWindow = $startDecision.Substring($timeoutMatch.Index)
        $deadlineMarker = $timeoutWindow.IndexOf(
            'home_start_wait_expired = RT_TRUE;')
        if ($deadlineMarker -lt 0) {
            $violations += 'The timeout branch must mark the full event-only deadline before fallback probing.'
            $preDeadline = $timeoutWindow
            $postDeadline = ''
        }
        else {
            $preDeadline = $timeoutWindow.Substring(0, $deadlineMarker)
            $postDeadline = $timeoutWindow.Substring($deadlineMarker)
        }

        if (-not (Test-UsesFullStartWait $stepper $preDeadline)) {
            $violations += 'The event-only start wait must retain a full 3000 ms deadline before cleanup.'
        }
        $waitLoopStart = $timeoutWindow.IndexOf('while (!home_start_confirmed)')
        $fallbackStart = $timeoutWindow.IndexOf(
            'if (home_start_wait_expired && !home_start_confirmed)',
            [Math]::Max(0, $waitLoopStart))
        if (($waitLoopStart -lt 0) -or ($fallbackStart -le $waitLoopStart)) {
            $violations += 'Cannot isolate the event-only start wait loop.'
        }
        else {
            $waitLoop = $timeoutWindow.Substring(
                $waitLoopStart,
                $fallbackStart - $waitLoopStart)
            $deadlineExit = [regex]::Match(
                $waitLoop,
                'if\s*\(\s*rtpa_tick_reached\s*\([\s\S]{0,200}?home_start_wait_deadline\s*\)\s*\)\s*\{\s*home_start_wait_expired\s*=\s*RT_TRUE\s*;\s*break\s*;\s*\}')
            $nonTimeoutDelay = [regex]::Match(
                $waitLoop,
                'rt_thread_(?:m)?delay\s*\(')
            if (($waitLoop -notmatch 'rt_tick_get\s*\(\)') -or
                (-not $deadlineExit.Success) -or
                (-not $nonTimeoutDelay.Success) -or
                ($nonTimeoutDelay.Index -le
                 ($deadlineExit.Index + $deadlineExit.Length))) {
                $violations += 'The timeout branch must use a wall-clock deadline and delay only on the non-expired path.'
            }
        }

        $unexpectedCanCalls = @(
            [regex]::Matches(
                $preDeadline,
                '\b(rtpa_mks_servo_can_[A-Za-z0-9_]+)\s*\(') |
                ForEach-Object { $_.Groups[1].Value } |
                Where-Object {
                    $_ -ne 'rtpa_mks_servo_can_take_home_event'
                } |
                Sort-Object -Unique
        )
        if ($unexpectedCanCalls.Count -ne 0) {
            $violations += ('Before the 3000 ms deadline HOME may only take events; forbidden CAN calls: ' +
                ($unexpectedCanCalls -join ', '))
        }
        if ($preDeadline -match 'goto\s+linear_home_failed') {
            $violations += 'The timeout wait must not enter F7/F3 cleanup before its full deadline.'
        }

        $takeMatch = [regex]::Match(
            $preDeadline,
            'rtpa_mks_servo_can_take_home_event\s*\(\s*&motor->cfg\s*,\s*&([A-Za-z_][A-Za-z0-9_]*)\s*\)')
        if (-not $takeMatch.Success) {
            $violations += 'The timeout wait must observe delayed 91H events with take_home_event.'
        }
        else {
            $eventName = [regex]::Escape($takeMatch.Groups[1].Value)
            if ($timeoutWindow -notmatch ("if\s*\(\s*" + $eventName +
                "\s*==\s*1U\s*\)[\s\S]{0,240}?home_start_confirmed\s*=\s*RT_TRUE\s*;")) {
                $violations += 'A delayed 91H status=1 must confirm HOME start.'
            }
            $status2 = [regex]::Match(
                $timeoutWindow,
                "if\s*\(\s*$eventName\s*==\s*2U\s*\)")
            if (-not $status2.Success) {
                $violations += 'The timeout wait must preserve status=2 pending start evidence.'
            }
            else {
                $status2Length = [Math]::Min(
                    400,
                    $timeoutWindow.Length - $status2.Index)
                $status2Block = $timeoutWindow.Substring(
                    $status2.Index,
                    $status2Length)
                if ($status2Block -match 'home_start_confirmed\s*=\s*RT_TRUE') {
                    $violations += 'An isolated delayed status=2 must not synthesize HOME start.'
                }
            }
        }
    }
}

$protocolTake = [regex]::Match(
    $protocol,
    'rtpa_mks_servo_can_take_home_event\s*\(\s*&motor->cfg\s*,\s*&([A-Za-z_][A-Za-z0-9_]*)\s*\)')
if (-not $protocolTake.Success) {
    $violations += 'The runtime HOME protocol updater must consume delayed 91H events.'
}
else {
    $protocolEvent = [regex]::Escape($protocolTake.Groups[1].Value)
    $event1 = [regex]::Match(
        $protocol,
        "if\s*\(\s*$protocolEvent\s*==\s*1U\s*\)")
    $event2 = [regex]::Match(
        $protocol,
        "if\s*\(\s*$protocolEvent\s*==\s*2U\s*\)")
    if ((-not $event1.Success) -or
        (-not $event2.Success) -or
        ($event1.Index -ge $event2.Index)) {
        $violations += 'Runtime HOME events must handle status=1 before status=2.'
    }
    else {
        $event1Block = $protocol.Substring(
            $event1.Index,
            $event2.Index - $event1.Index)
        if ($event1Block -notmatch 'motor->home_start_confirmed\s*=\s*RT_TRUE') {
            $violations += 'Runtime delayed 91H status=1 must confirm HOME start.'
        }

        $event2End = $protocol.IndexOf(
            'if (motor->home_protocol_complete',
            $event2.Index)
        if ($event2End -lt 0) {
            $event2End = $protocol.Length
        }
        $event2Block = $protocol.Substring(
            $event2.Index,
            $event2End - $event2.Index)
        if ($event2Block -notmatch 'if\s*\(\s*!motor->home_start_confirmed\s*\)[\s\S]*home_reported_failure\s*=\s*RT_TRUE') {
            $violations += 'An isolated runtime status=2 must remain rejected without status=1.'
        }
        if ($event2Block -notmatch 'home_protocol_complete\s*=\s*RT_TRUE') {
            $violations += 'Status=2 after accepted status=1 must complete the HOME protocol.'
        }
    }
}

if ($capture -notmatch 'g_home_event_mask\s*\|=') {
    $violations += 'A 1|2 event batch must preserve both bits instead of overwriting one.'
}
$startedIndex = $takeEvent.IndexOf('RTPA_MKS_HOME_EVENT_STARTED')
$completedIndex = $takeEvent.IndexOf('RTPA_MKS_HOME_EVENT_COMPLETED')
if (($startedIndex -lt 0) -or ($completedIndex -le $startedIndex)) {
    $violations += 'A queued 1|2 batch must pop status=1 before status=2.'
}
if ($takeEvent -notmatch 'g_home_event_mask\s*&=\s*\(rt_uint8_t\)~event_bit') {
    $violations += 'Taking status=1 must leave a queued peer status=2 available.'
}

if ($violations.Count -ne 0) {
    throw ('HOME event-driven start contract failed:' +
        [Environment]::NewLine + ' - ' +
        ($violations -join ([Environment]::NewLine + ' - ')))
}

Write-Host 'HOME event-driven start static tests passed.'
