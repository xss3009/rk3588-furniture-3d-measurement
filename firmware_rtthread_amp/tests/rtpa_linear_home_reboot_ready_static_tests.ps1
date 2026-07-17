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

function Require-Text([string]$text, [string]$pattern, [string]$message) {
    if ($text -notmatch $pattern) {
        throw $message
    }
}

function Reject-Text([string]$text, [string]$pattern, [string]$message) {
    if ($text -match $pattern) {
        throw $message
    }
}

function Require-Order(
    [string]$text,
    [string[]]$markers,
    [string]$message
) {
    $offset = 0
    foreach ($marker in $markers) {
        $index = $text.IndexOf($marker, $offset)
        if ($index -lt 0) {
            throw "$message Missing marker: $marker"
        }
        $offset = $index + $marker.Length
    }
}

$homeFunction = Get-FunctionSlice `
    $stepper `
    'static rt_uint32_t rtpa_stepper_home_locked' `
    'static rt_uint32_t rtpa_stepper_set_zero_locked' `
    'home command function'

Reject-Text $homeFunction `
    'rtpa_stepper_pre_home_reboot_locked' `
    'ID2 HOME must not reboot the MKS driver before configuring and starting homing.'
Reject-Text $homeFunction `
    'rtpa_mks_servo_can_reboot' `
    'ID2 HOME must not send the 0x41 driver reboot command.'
Reject-Text $homeFunction `
    'rtpa_stepper_prepare_motor_locked|rtpa_stepper_enable_checked_locked|rtpa_mks_servo_can_enable\s*\(' `
    'ID2 mechanical HOME must not use ordinary prepare/preflight or retry-capable enable paths.'
Require-Text $homeFunction `
    'rtpa_mks_servo_can_read_run_status[\s\S]*run_status\s*!=\s*RTPA_MKS_RUN_STATUS_STOPPED' `
    'ID2 HOME must fail closed unless fresh F1H proves stopped.'
Require-Text $homeFunction `
    'rtpa_mks_servo_can_read_run_status[\s\S]*if\s*\(ret\s*==\s*-RT_ETIMEOUT\)[\s\S]*rtpa_mks_servo_can_reset\(cmd->can_bitrate\)[\s\S]*rtpa_stepper_invalidate_reply_mode_locked\(motor\)[\s\S]*rtpa_stepper_set_reply_mode_locked\(motor_id,\s*RT_TRUE,\s*RT_FALSE,\s*RT_TRUE,\s*RT_TRUE,\s*"home-f1-recover"\)[\s\S]*rtpa_mks_servo_can_read_run_status' `
    'ID2 HOME must recover one transient initial F1 timeout with one hard reopen, confirmed mode00, and one read-only retry.'
if ([regex]::Matches($homeFunction, 'rtpa_mks_servo_can_reset\s*\(').Count -ne 1) {
    throw 'ID2 HOME must contain exactly one bounded CAN hard-reopen call site.'
}
$homeOnceIndex = $homeFunction.IndexOf('ret = rtpa_mks_servo_can_home_once')
$eventWaitStart = $homeFunction.IndexOf(
    'home_start_wait_start_tick = rt_tick_get();',
    [Math]::Max(0, $homeOnceIndex))
$fallbackStart = $homeFunction.IndexOf(
    'if (home_start_wait_expired && !home_start_confirmed)',
    [Math]::Max(0, $eventWaitStart))
$ackEvidenceEnd = $homeFunction.IndexOf(
    'if ((ret != RT_EOK) || !home_start_confirmed)',
    [Math]::Max(0, $fallbackStart))
if (($homeOnceIndex -lt 0) -or ($eventWaitStart -le $homeOnceIndex) -or
    ($fallbackStart -le $eventWaitStart) -or
    ($ackEvidenceEnd -le $fallbackStart)) {
    throw 'Unable to isolate pre-91H F1 recovery from post-91H ACK-loss evidence.'
}
$pre91Dispatch = $homeFunction.Substring(0, $homeOnceIndex)
$eventWait = $homeFunction.Substring(
    $eventWaitStart,
    $fallbackStart - $eventWaitStart)
$timeoutFallback = $homeFunction.Substring(
    $fallbackStart,
    $ackEvidenceEnd - $fallbackStart)
if ([regex]::Matches($pre91Dispatch, 'rtpa_mks_servo_can_read_run_status\s*\(').Count -ne 2) {
    throw 'ID2 HOME pre-dispatch must contain exactly the initial F1 and one recovery F1.'
}
if ([regex]::Matches($homeFunction, 'rtpa_mks_servo_can_home_once\s*\(').Count -ne 1) {
    throw 'ID2 HOME must contain exactly one physical 91H call site.'
}
if ([regex]::Matches($eventWait, 'rtpa_mks_servo_can_take_home_event\s*\(').Count -ne 1 -or
    $eventWait -notmatch 'RTPA_MKS_HOME_START_WAIT_MS' -or
    $eventWait -notmatch 'home_start_wait_expired\s*=\s*RT_TRUE' -or
    $eventWait -match 'rtpa_mks_servo_can_(?:probe_home_evidence_once|read_run_status|read_home_status|home_once|reset)\s*\(') {
    throw 'Before the 3000 ms deadline, ACK-loss recovery must only consume queued 91H events.'
}
if ([regex]::Matches($timeoutFallback, 'rtpa_mks_servo_can_probe_home_evidence_once\s*\(').Count -ne 1 -or
    $timeoutFallback -match 'rtpa_mks_servo_can_(?:read_run_status|read_home_status|home_once|reset)\s*\(') {
    throw 'Only an expired 91H wait may perform one combined F1/3BH fallback probe.'
}
Reject-Text ($eventWait + $timeoutFallback) `
    'rtpa_mks_servo_can_reset|rtpa_mks_servo_can_home_once' `
    'Post-91H evidence must not reopen CAN or redispatch HOME.'
Require-Text $homeFunction `
    'if\s*\(ret\s*==\s*-RT_ETIMEOUT\)[\s\S]*rtpa_mks_servo_can_read_run_status[\s\S]*if\s*\(ret\s*!=\s*RT_EOK\)[\s\S]*goto\s+linear_home_failed[\s\S]*run_status\s*!=\s*RTPA_MKS_RUN_STATUS_STOPPED' `
    'A failed recovery F1 must stop before the stopped-state gate and before every physical HOME command.'
Require-Text $homeFunction `
    'if\s*\(!motor->home_limit_configured_this_boot\)[\s\S]*rtpa_mks_servo_can_read_home_limit_once[\s\S]*(?:\(\s*rt_int64_t\s*\)\s*)?persisted_home_offset\s*==\s*RTPA_MKS_LINEAR_HOME_RETRACE_COUNTS[\s\S]*persisted_home_current_ma\s*==\s*RTPA_MKS_LINEAR_HOME_CURRENT_MA[\s\S]*if\s*\(motor->home_limit_write_attempted_this_boot\)[\s\S]*home_limit_write_attempted_this_boot\s*=\s*RT_TRUE[\s\S]*rtpa_mks_servo_can_set_home_limit_once[\s\S]*home_limit_status\s*!=\s*1U[\s\S]*home_limit_configured_this_boot\s*=\s*RT_TRUE' `
    'ID2 HOME must accept persisted 512/800 without writing, otherwise latch at most one 94H attempt this boot.'
if ([regex]::Matches($homeFunction, 'rtpa_mks_servo_can_set_home_limit_once\s*\(').Count -ne 1) {
    throw 'ID2 HOME must contain exactly one physical 94H write call site.'
}
$writeGateStart = $homeFunction.IndexOf('if (!motor->home_limit_configured_this_boot)')
$writeGateEnd = $homeFunction.IndexOf('rtpa_mks_servo_can_read_home_status', $writeGateStart)
if (($writeGateStart -lt 0) -or ($writeGateEnd -le $writeGateStart)) {
    throw 'Unable to isolate the ID2 94H write gate.'
}
$writeGate = $homeFunction.Substring($writeGateStart, $writeGateEnd - $writeGateStart)
Reject-Text $writeGate `
    'rtpa_mks_servo_can_reset|rtpa_mks_servo_can_reboot|for\s*\(|while\s*\(' `
    'The ID2 94H write gate must not retry, recover, reopen, reboot, or loop.'

Require-Order $homeFunction @(
    'rtpa_mks_servo_can_set_work_mode',
    'rtpa_mks_servo_can_read_run_status',
    'rtpa_mks_servo_can_transaction_begin',
    'rtpa_mks_servo_can_stop_once',
    'rtpa_mks_servo_can_disable_once',
    'rt_thread_mdelay(RTPA_MKS_HOME_DISABLE_SETTLE_MS)',
    'motor->home_active_report_enabled = RT_TRUE',
    '"home-active-report"',
    'rtpa_mks_servo_can_set_home_params',
    'rt_thread_mdelay(RTPA_MKS_HOME_PARAM_APPLY_DELAY_MS)',
    'if (!motor->home_limit_configured_this_boot)',
    'rtpa_mks_servo_can_read_home_limit_once',
    'if (motor->home_limit_write_attempted_this_boot)',
    'motor->home_limit_write_attempted_this_boot = RT_TRUE',
    'rtpa_mks_servo_can_set_home_limit_once',
    'home_limit_status != 1U',
    'motor->home_limit_configured_this_boot = RT_TRUE',
    'rtpa_mks_servo_can_read_home_status',
    'rtpa_mks_servo_can_enable_once',
    'rtpa_mks_servo_can_home_once'
) 'ID2 HOME ordering must remain F1 -> transaction -> F7 -> F3 disable ACK -> settle -> configuration -> 3BH -> F3 enable ACK -> single 91H.'

if ([regex]::Matches($homeFunction, 'rtpa_mks_servo_can_read_stall_once\s*\(').Count -ne 0 -or
    [regex]::Matches($homeFunction, 'rtpa_mks_servo_can_clear_stall_once\s*\(').Count -ne 0 -or
    [regex]::Matches($homeFunction, 'rt_thread_mdelay\(RTPA_MKS_HOME_DISABLE_SETTLE_MS\)').Count -ne 1 -or
    [regex]::Matches($homeFunction, 'rtpa_mks_servo_can_enable_once\s*\(').Count -ne 1) {
    throw 'ID2 HOME must contain no 3EH/3DH dispatch dependency, one disable settle, and one strict F3 enable call site.'
}

$activePattern = 'rtpa_stepper_set_reply_mode_locked\s*\(\s*motor_id\s*,\s*RT_TRUE\s*,\s*RT_TRUE\s*,\s*RT_FALSE\s*,\s*RT_FALSE\s*,\s*"home-active-report"'
if ($homeFunction -match '"home-config-read"') {
    throw 'ID2 HOME must not return to mode00 before 90H/94H/3BH.'
}
if ([regex]::Matches($homeFunction, $activePattern).Count -ne 1) {
    throw 'ID2 HOME must contain exactly one forced active-report transition immediately before 91H.'
}

Require-Text $homeFunction `
    'if\s*\(\(ret\s*!=\s*RT_EOK\)\s*\|\|\s*!home_start_confirmed\)[\s\S]{0,400}goto\s+linear_home_failed' `
    'Missing or uncertain 91H start evidence must fail closed through common HOME cleanup.'
$failureStart = $homeFunction.IndexOf('linear_home_failed:')
if ($failureStart -lt 0) {
    throw 'ID2 HOME common failure cleanup is missing.'
}
$failure = $homeFunction.Substring($failureStart)
Require-Text $failure `
    'rtpa_stepper_reset_home_transient_locked\(motor\)[\s\S]*rtpa_mks_servo_can_stop_once[\s\S]*if\s*\(home_f3_enable_confirmed\)[\s\S]*rtpa_mks_servo_can_disable_once[\s\S]*rtpa_mks_servo_can_transaction_end' `
    'Rejected HOME must clear transient state and preserve bounded F7/F3/transaction cleanup.'

Write-Host 'Linear ID2 no-pre-home-reboot static tests passed.'
