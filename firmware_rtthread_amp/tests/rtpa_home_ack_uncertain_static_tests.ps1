$ErrorActionPreference = 'Stop'

. (Join-Path $PSScriptRoot 'rtpa_test_paths.ps1')
$bspDir = Resolve-RtpaBspRoot -StartPath $PSScriptRoot
$canPath = Join-Path $bspDir 'applications\rtpa_mks_servo_can.c'
$stepperPath = Join-Path $bspDir 'applications\rtpa_stepper.c'
$can = Get-Content $canPath -Raw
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

$statusSend = Get-FunctionSlice `
    $can `
    'static int rtpa_mks_send_checked_with_status' `
    'static int rtpa_mks_verify_home_limit_readback_locked' `
    'checked status send helper'

if ($statusSend -match 'RTPA_MKS_CMD_HOME[\s\S]{0,900}\*status_out\s*=\s*1U') {
    throw 'HOME ACK timeout must not synthesize pending status=1.'
}
if ($statusSend -match 'RTPA_MKS_CMD_HOME[\s\S]{0,700}\*status_out\s*=\s*2U') {
    throw 'HOME ACK timeout must never synthesize completion status=2.'
}
if ($statusSend -match 'HOME dispatch uncertain[\s\S]{0,200}return\s+RT_EOK') {
    throw 'HOME ACK timeout must return failure instead of synthetic transport success.'
}
if ($stepper -notmatch '#define\s+RTPA_MKS_LINEAR_HOME_CURRENT_MA\s+800U') {
    throw 'HOME current must retain the working-baseline and driver-persisted 800 mA value.'
}
if ($stepper -notmatch '#define\s+RTPA_MKS_HOME_START_WAIT_MS\s+3000U' -or
    $stepper -notmatch '#define\s+RTPA_MKS_HOME_START_EVENT_POLL_MS\s+50U' -or
    $stepper -notmatch '#define\s+RTPA_MKS_HOME_START_FALLBACK_READ_TIMEOUT_MS\s+300U') {
    throw '91H ACK-loss recovery must use a full 3000 ms event wait and one bounded fallback read timeout.'
}

$homeComplete = Get-FunctionSlice `
    $stepper `
    'static rt_bool_t rtpa_stepper_complete_linear_home_locked' `
    'static rt_bool_t rtpa_stepper_recover_driver_locked' `
    'linear home completion function'

if ($homeComplete -notmatch 'rtpa_stepper_confirm_linear_home_position_locked') {
    throw 'HOME completion must still require stable endpoint feedback.'
}
if ($homeComplete -notmatch 'rtpa_mks_servo_can_read_position[\s\S]*RTPA_MKS_HOME_POSITION_TOLERANCE_COUNTS[\s\S]*rtpa_stepper_commit_hardware_position_locked') {
    throw 'HOME completion must require a final hardware 31H readback at mechanical zero.'
}
if ($homeComplete -notmatch 'rtpa_mks_servo_can_read_run_status[\s\S]*run_status\s*!=\s*RTPA_MKS_RUN_STATUS_STOPPED') {
    throw 'HOME completion must require a final F1 stopped readback.'
}

function Get-HomeAckLossViolations([string]$text) {
    $violations = [System.Collections.Generic.List[string]]::new()
    try {
        $dispatch = Get-FunctionSlice `
            $text `
            'static rt_uint32_t rtpa_stepper_home_locked' `
            'static rt_uint32_t rtpa_stepper_set_zero_locked' `
            'linear HOME dispatch'
        $protocol = Get-FunctionSlice `
            $text `
            'static rt_bool_t rtpa_stepper_linear_home_protocol_update_locked' `
            'static rt_bool_t rtpa_stepper_linear_home_run_status_update_locked' `
            'linear HOME protocol update'
        $resetHome = Get-FunctionSlice `
            $text `
            'static void rtpa_stepper_reset_home_transient_locked' `
            'static void rtpa_stepper_clear_move_resend_locked' `
            'HOME state reset'
    }
    catch {
        $violations.Add($_.Exception.Message)
        return @($violations)
    }

    if ($text -notmatch '#define\s+RTPA_MKS_HOME_START_WAIT_MS\s+3000U' -or
        $text -notmatch '#define\s+RTPA_MKS_HOME_START_EVENT_POLL_MS\s+50U' -or
        $text -notmatch '#define\s+RTPA_MKS_HOME_START_FALLBACK_READ_TIMEOUT_MS\s+300U') {
        $violations.Add('The event wait is not fixed at 3000 ms with one bounded fallback timeout.')
    }
    if ($text -notmatch 'rt_bool_t\s+home_start_confirmed\s*;') {
        $violations.Add('The motor state lacks home_start_confirmed.')
    }
    if ([regex]::Matches($dispatch, 'rtpa_mks_servo_can_home_once\s*\(').Count -ne 1) {
        $violations.Add('HOME dispatch must contain exactly one physical 91H call site.')
    }

    $homeOnce = $dispatch.IndexOf('ret = rtpa_mks_servo_can_home_once')
    $waitStart = $dispatch.IndexOf(
        'home_start_wait_start_tick = rt_tick_get();',
        [Math]::Max(0, $homeOnce))
    $fallbackStart = $dispatch.IndexOf(
        'if (home_start_wait_expired && !home_start_confirmed)',
        [Math]::Max(0, $waitStart))
    $finalGate = $dispatch.IndexOf(
        'if ((ret != RT_EOK) || !home_start_confirmed)',
        [Math]::Max(0, $fallbackStart))
    $transactionEnd = $dispatch.IndexOf(
        'rtpa_mks_servo_can_transaction_end()',
        [Math]::Max(0, $finalGate))
    if (($homeOnce -lt 0) -or ($waitStart -le $homeOnce) -or
        ($fallbackStart -le $waitStart) -or ($finalGate -le $fallbackStart) -or
        ($transactionEnd -le $finalGate)) {
        $violations.Add('Cannot isolate 91H -> event wait -> timeout fallback -> final gate -> transaction end.')
    }
    else {
        $preWait = $dispatch.Substring($homeOnce, $waitStart - $homeOnce)
        if ($preWait -notmatch '\(ret\s*==\s*RT_EOK\)\s*&&\s*\(home_ack_status\s*==\s*1U\)[\s\S]{0,240}home_start_confirmed\s*=\s*RT_TRUE') {
            $violations.Add('Validated synchronous status=1 does not confirm current HOME start.')
        }
        $eventWait = $dispatch.Substring($waitStart, $fallbackStart - $waitStart)
        if ([regex]::Matches($eventWait, 'rtpa_mks_servo_can_take_home_event\s*\(').Count -ne 1 -or
            $eventWait -match 'rtpa_mks_servo_can_(?:probe_home_evidence_once|read_run_status|read_home_status|home_once)\s*\(') {
            $violations.Add('Before the 3000 ms deadline HOME must only consume queued 91H events.')
        }
        if ($eventWait -notmatch 'home_event_status\s*==\s*0U[\s\S]{0,160}ret\s*=\s*-RT_ERROR[\s\S]{0,80}break' -or
            $eventWait -notmatch 'home_event_status\s*==\s*1U[\s\S]{0,160}home_start_confirmed\s*=\s*RT_TRUE[\s\S]{0,100}ret\s*=\s*RT_EOK' -or
            $eventWait -notmatch 'home_event_status\s*==\s*2U[\s\S]{0,160}delayed_home_complete_pending\s*=\s*RT_TRUE') {
            $violations.Add('The event wait must fail status=0, accept status=1, and hold status=2 pending.')
        }
        $deadlineExit = [regex]::Match(
            $eventWait,
            'home_start_wait_now\s*=\s*rt_tick_get\s*\(\)[\s\S]{0,180}rtpa_tick_reached\s*\([\s\S]{0,160}home_start_wait_deadline\s*\)[\s\S]{0,120}home_start_wait_expired\s*=\s*RT_TRUE\s*;\s*break\s*;')
        $delay = [regex]::Match(
            $eventWait,
            'rt_thread_(?:m)?delay\s*\(\s*RTPA_MKS_HOME_START_EVENT_POLL_MS\s*\)')
        if ($eventWait -notmatch 'RTPA_MKS_HOME_START_WAIT_MS' -or
            (-not $deadlineExit.Success) -or (-not $delay.Success) -or
            ($delay.Index -le ($deadlineExit.Index + $deadlineExit.Length))) {
            $violations.Add('The full start wait must use a tick deadline and delay only on the non-expired path.')
        }
        $fallback = $dispatch.Substring($fallbackStart, $finalGate - $fallbackStart)
        if ([regex]::Matches($fallback, 'rtpa_mks_servo_can_probe_home_evidence_once\s*\(').Count -ne 1 -or
            $fallback -match 'rtpa_mks_servo_can_(?:home_once|take_home_event|read_run_status|read_home_status)\s*\(') {
            $violations.Add('Only timeout may authorize one combined F1/3BH fallback probe.')
        }
        if ($fallback -notmatch 'RTPA_MKS_HOME_EVENT_FAILED[\s\S]{0,160}ret\s*=\s*-RT_ERROR' -or
            $fallback -notmatch 'RTPA_MKS_HOME_EVENT_STARTED[\s\S]{0,160}home_start_confirmed\s*=\s*RT_TRUE' -or
            $fallback -notmatch 'RTPA_MKS_HOME_EVENT_COMPLETED[\s\S]{0,160}delayed_home_complete_pending\s*=\s*RT_TRUE') {
            $violations.Add('The timeout fallback does not preserve failed/started/completed event semantics.')
        }
        if ($fallback -notmatch 'run_status\s*==\s*RTPA_MKS_RUN_STATUS_HOMING[\s\S]{0,180}home_start_confirmed\s*=\s*RT_TRUE' -or
            $fallback -notmatch 'precommand_limit_status\s*!=\s*0U[\s\S]{0,180}limit_status\s*==\s*0U[\s\S]{0,180}home_start_confirmed\s*=\s*RT_TRUE') {
            $violations.Add('The one fallback does not require valid F1=5 or a fresh nonzero-to-zero 3BH transition.')
        }
        if ($fallback -notmatch 'home_start_confirmed\s*&&\s*delayed_home_complete_pending[\s\S]{0,160}home_protocol_complete\s*=\s*RT_TRUE') {
            $violations.Add('Pending status=2 can complete without confirmed current start.')
        }
        if ($dispatch.Substring($finalGate, $transactionEnd - $finalGate) -notmatch 'goto\s+linear_home_failed') {
            $violations.Add('Missing start evidence does not fail closed before HOME is published active.')
        }
    }

    if ($dispatch -notmatch 'motor->home_ack_status\s*=\s*home_ack_status\s*;') {
        $violations.Add('The raw home_once ACK byte is not preserved.')
    }
    if ($dispatch -match 'motor->home_ack_status\s*=\s*1U\s*;') {
        $violations.Add('The stepper synthesizes home_ack_status=1.')
    }
    if ($resetHome -notmatch 'motor->home_start_confirmed\s*=\s*RT_FALSE') {
        $violations.Add('Common HOME state reset does not clear start confirmation.')
    }
    if ($dispatch -notmatch 'linear_home_failed:\s*motor\s*=\s*&g_motors\[motor_id\];\s*rtpa_stepper_reset_home_transient_locked\(motor\)') {
        $violations.Add('HOME rejection/failure does not clear start confirmation.')
    }
    if ($dispatch -notmatch 'rtpa_stepper_clear_home_fallback_locked\(motor\);\s*motor->home_start_confirmed\s*=\s*home_start_confirmed') {
        $violations.Add('Accepted HOME does not publish confirmation after common reset.')
    }
    if ($protocol -notmatch 'event_status\s*==\s*0U[\s\S]{0,220}home_reported_failure\s*=\s*RT_TRUE[\s\S]{0,160}zero_valid\s*=\s*RT_FALSE' -or
        $protocol -notmatch 'event_status\s*==\s*1U[\s\S]{0,160}home_start_confirmed\s*=\s*RT_TRUE' -or
        $protocol -notmatch 'event_status\s*==\s*2U[\s\S]{0,220}!motor->home_start_confirmed[\s\S]{0,260}home_reported_failure\s*=\s*RT_TRUE[\s\S]{0,280}home_protocol_complete\s*=\s*RT_TRUE') {
        $violations.Add('Runtime status=0/1/2 handling is not ordered and fail-closed for the current command.')
    }
    if ($protocol -match 'rtpa_mks_servo_can_(?:read_run_status|read_home_status|probe_home_evidence_once)\s*\(') {
        $violations.Add('The active HOME protocol updater issues a periodic F1/3BH query.')
    }

    return @($violations)
}

$violations = @(Get-HomeAckLossViolations $stepper)
if ($violations.Count -ne 0) {
    throw ($violations -join [Environment]::NewLine)
}

$mutations = @(
    @(
        'duplicate physical 91H',
        '(ret\s*=\s*rtpa_mks_servo_can_home_once\([^;]+;)',
        '$1 $1'
    ),
    @(
        'shortened event deadline',
        '#define\s+RTPA_MKS_HOME_START_WAIT_MS\s+3000U',
        '#define RTPA_MKS_HOME_START_WAIT_MS 2999U'
    ),
    @(
        'missing non-timeout event delay',
        'rt_thread_mdelay\s*\(RTPA_MKS_HOME_START_EVENT_POLL_MS\)\s*;',
        'rt_thread_yield();'
    ),
    @(
        'missing fallback F1 evidence',
        'home_evidence\.run_status\s*==\s*RTPA_MKS_RUN_STATUS_HOMING',
        'home_evidence.run_status == RTPA_MKS_RUN_STATUS_STOPPED'
    ),
    @(
        'stale 3BH zero accepted',
        '\(precommand_limit_status\s*!=\s*0U\)\s*&&',
        '(RT_TRUE) &&'
    ),
    @(
        'delayed status1 ignored',
        '(if\s*\(home_event_status\s*==\s*1U\)\s*\{\s*)home_start_confirmed\s*=\s*RT_TRUE\s*;',
        '$1home_start_confirmed = RT_FALSE;'
    ),
    @(
        'fallback before deadline',
        'if\s*\(home_start_wait_expired\s*&&\s*!home_start_confirmed\)',
        'if (!home_start_confirmed)'
    ),
    @(
        'synthetic raw ACK',
        'motor->home_ack_status\s*=\s*home_ack_status\s*;',
        'motor->home_ack_status = 1U;'
    ),
    @(
        'status2 bypasses start gate',
        'if\s*\(!motor->home_start_confirmed\)',
        'if (RT_FALSE)'
    ),
    @(
        'failed event keeps zero',
        '(if\s*\(event_status\s*==\s*0U\)[\s\S]{0,220}motor->home_reported_failure\s*=\s*RT_TRUE\s*;\s*)motor->zero_valid\s*=\s*RT_FALSE\s*;',
        '$1motor->zero_valid = RT_TRUE;'
    ),
    @(
        'failure keeps stale start confirmation',
        '(linear_home_failed:\s*motor\s*=\s*&g_motors\[motor_id\];\s*)rtpa_stepper_reset_home_transient_locked\(motor\)\s*;',
        '$1'
    )
)

foreach ($mutation in $mutations) {
    $regex = [regex]::new($mutation[1])
    if ($regex.Matches($stepper).Count -ne 1) {
        throw "Mutation fixture '$($mutation[0])' must match exactly once."
    }
    $mutant = $regex.Replace($stepper, $mutation[2], 1)
    if (@(Get-HomeAckLossViolations $mutant).Count -eq 0) {
        throw "Static checks failed to kill mutation: $($mutation[0])"
    }
}

Write-Host 'HOME ACK-loss event-driven uncertain-dispatch static tests passed.'
