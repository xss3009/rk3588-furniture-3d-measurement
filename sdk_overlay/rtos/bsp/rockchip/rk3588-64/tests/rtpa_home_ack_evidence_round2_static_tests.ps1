$ErrorActionPreference = 'Stop'

# Round two protects the protocol boundary that caused the live MKS node to
# stop answering: one HOME write, event-only start wait, then one bounded probe.
$eventTest = Join-Path $PSScriptRoot 'rtpa_home_event_driven_start_static_tests.ps1'
& $eventTest

$root = Split-Path -Parent $PSScriptRoot
$stepperPath = Join-Path $root 'applications/rtpa_stepper.c'
$mksPath = Join-Path $root 'applications/rtpa_mks_servo_can.c'
$headerPath = Join-Path $root 'applications/rtpa_mks_servo_can.h'
$stepper = Get-Content -Raw -LiteralPath $stepperPath
$mks = Get-Content -Raw -LiteralPath $mksPath
$header = Get-Content -Raw -LiteralPath $headerPath

function Get-Slice([string]$Text, [string]$Start, [string]$End, [string]$Name) {
    $startIndex = $Text.LastIndexOf($Start)
    if ($startIndex -lt 0) { throw "$Name start marker is missing." }
    $endIndex = $Text.IndexOf($End, $startIndex + $Start.Length)
    if ($endIndex -lt 0) { throw "$Name end marker is missing." }
    return $Text.Substring($startIndex, $endIndex - $startIndex)
}

$homeDispatch = Get-Slice $stepper `
    'static rt_uint32_t rtpa_stepper_home_locked' `
    'static rt_uint32_t rtpa_stepper_set_zero_locked' `
    'HOME dispatch'
$homeOnce = Get-Slice $mks `
    'int rtpa_mks_servo_can_home_once' `
    'int rtpa_mks_servo_can_home(' `
    'single HOME write'
$probe = Get-Slice $mks `
    'int rtpa_mks_servo_can_probe_home_evidence_once' `
    'int rtpa_mks_servo_can_read_home_status' `
    'fallback evidence probe'
$reset = Get-Slice $stepper `
    'static void rtpa_stepper_reset_home_transient_locked' `
    'static void rtpa_stepper_clear_move_resend_locked' `
    'HOME reset'
$violations = [System.Collections.Generic.List[string]]::new()

if ($stepper -match 'RTPA_MKS_HOME_ACK_EVIDENCE_') {
    $violations.Add('obsolete 10x100ms active-evidence constants remain in the firmware')
}
if ([regex]::Matches($homeDispatch, 'rtpa_mks_servo_can_home_once\s*\(').Count -ne 1) {
    $violations.Add('HOME dispatch must contain exactly one physical 91H call site')
}
if ($homeDispatch -notmatch 'RTPA_MKS_HOME_START_WAIT_MS') {
    $violations.Add('HOME dispatch is missing the 3-second event-only start deadline')
}
$homeCall = $homeDispatch.IndexOf('ret = rtpa_mks_servo_can_home_once')
$expired = $homeDispatch.IndexOf('home_start_wait_expired = RT_TRUE;', [Math]::Max(0, $homeCall))
$fallback = $homeDispatch.IndexOf('rtpa_mks_servo_can_probe_home_evidence_once', [Math]::Max(0, $expired))
if (($homeCall -lt 0) -or ($expired -le $homeCall) -or ($fallback -le $expired)) {
    $violations.Add('fallback evidence probe must occur only after the full event-only deadline')
}
else {
    $preDeadline = $homeDispatch.Substring($homeCall, $expired - $homeCall)
    $forbidden = @(
        'rtpa_mks_servo_can_read_run_status',
        'rtpa_mks_servo_can_read_home_status',
        'rtpa_mks_servo_can_probe_home_evidence_once'
    )
    foreach ($name in $forbidden) {
        if ($preDeadline -match [regex]::Escape($name)) {
            $violations.Add("$name must not run before the 3-second HOME event deadline")
        }
    }
    $waitBranch = $homeDispatch.Substring($homeCall)
    if ($preDeadline -notmatch 'rtpa_mks_servo_can_take_home_event' -or
        $preDeadline -notmatch 'rtpa_tick_reached' -or
        $waitBranch -notmatch 'rt_thread_mdelay') {
        $violations.Add('pre-deadline HOME wait must consume events against a wall-clock deadline')
    }
    if ([regex]::Matches($homeDispatch.Substring($expired), 'rtpa_mks_servo_can_probe_home_evidence_once\s*\(').Count -ne 1) {
        $violations.Add('HOME may perform at most one combined fallback evidence probe')
    }
}

if ([regex]::Matches($homeOnce, 'rtpa_mks_send_checked_once_locked\s*\(').Count -ne 1 -or
    $homeOnce -match 'rtpa_mks_send_checked\s*\(|hard_reopen|recover_can|for\s*\(|while\s*\(') {
    $violations.Add('91H must remain a single physical write with no retry or reopen')
}
if ([regex]::Matches($probe, 'rtpa_mks_send_checked_once_locked\s*\(').Count -ne 2 -or
    $probe -match 'rtpa_mks_send_checked\s*\(|hard_reopen|recover_can|for\s*\(|while\s*\(') {
    $violations.Add('fallback probe must issue exactly one F1 and one 3BH write')
}
if ($header -notmatch 'RTPA_MKS_HOME_EVENT_FAILED' -or
    $header -notmatch 'RTPA_MKS_HOME_EVENT_STARTED' -or
    $header -notmatch 'RTPA_MKS_HOME_EVENT_COMPLETED') {
    $violations.Add('HOME event ABI bits are incomplete')
}
if ($reset -notmatch 'home_ack_status\s*=\s*0U' -or
    $reset -notmatch 'home_start_confirmed\s*=\s*RT_FALSE' -or
    $reset -notmatch 'home_next_protocol_tick\s*=\s*0U') {
    $violations.Add('HOME transient reset does not clear command-local evidence')
}
if ($stepper -match 'rtpa_mks_servo_can_move_pulse_relative\s*\(') {
    $violations.Add('0xFD pulse-relative motion must not be callable from the stepper control path')
}
if ($homeDispatch -notmatch 'linear_home_failed:[\s\S]*rtpa_stepper_reset_home_transient_locked\(motor\)') {
    $violations.Add('HOME failure path must reset transient state')
}
if ($violations.Count -ne 0) {
    throw ($violations -join [Environment]::NewLine)
}

Write-Host 'HOME ACK evidence round-2 event-driven static tests passed.'
