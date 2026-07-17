$ErrorActionPreference = 'Stop'

. (Join-Path $PSScriptRoot 'rtpa_test_paths.ps1')
$bspDir = Resolve-RtpaBspRoot -StartPath $PSScriptRoot
$stepperPath = Join-Path $bspDir 'applications\rtpa_stepper.c'
$canPath = Join-Path $bspDir 'applications\rtpa_mks_servo_can.c'
$stepper = Get-Content $stepperPath -Raw
$can = Get-Content $canPath -Raw

function Get-Slice([string]$text, [string]$startMarker, [string]$endMarker, [string]$name) {
    $start = $text.LastIndexOf($startMarker)
    if ($start -lt 0) { throw "$name start marker is missing." }
    $end = $text.IndexOf($endMarker, $start + $startMarker.Length)
    if ($end -lt 0) { throw "$name end marker is missing." }
    return $text.Substring($start, $end - $start)
}

function Require([string]$text, [string]$pattern, [string]$message) {
    if ($text -notmatch $pattern) { throw $message }
}

function Reject([string]$text, [string]$pattern, [string]$message) {
    if ($text -match $pattern) { throw $message }
}

function Require-Order([string]$text, [string[]]$markers, [string]$message) {
    $offset = 0
    foreach ($marker in $markers) {
        $index = $text.IndexOf($marker, $offset)
        if ($index -lt 0) { throw "$message Missing marker: $marker" }
        $offset = $index + $marker.Length
    }
}

$homePoll = Get-Slice `
    $stepper `
    'static rt_bool_t rtpa_stepper_linear_home_run_status_update_locked' `
    'static void rtpa_stepper_update_progress_locked' `
    'linear HOME F1 poller'
$homeComplete = Get-Slice `
    $stepper `
    'static rt_bool_t rtpa_stepper_complete_linear_home_locked' `
    'static rt_bool_t rtpa_stepper_recover_driver_locked' `
    'linear HOME completion verifier'
$homeProtocol = Get-Slice `
    $stepper `
    'static rt_bool_t rtpa_stepper_linear_home_protocol_update_locked' `
    'static rt_bool_t rtpa_stepper_linear_home_run_status_update_locked' `
    'linear HOME protocol verifier'
$homeCommand = Get-Slice `
    $stepper `
    'static rt_uint32_t rtpa_stepper_home_locked' `
    'static rt_uint32_t rtpa_stepper_set_zero_locked' `
    'linear HOME command'
$progress = Get-Slice `
    $stepper `
    'static void rtpa_stepper_update_progress_locked' `
    'static rt_uint32_t rtpa_stepper_stop_locked' `
    'motion progress worker'
$preflight = Get-Slice `
    $stepper `
    'static rt_uint32_t rtpa_stepper_linear_motion_preflight_locked' `
    'static int rtpa_stepper_enable_checked_locked' `
    'linear motion preflight'
$move = Get-Slice `
    $stepper `
    'static rt_uint32_t rtpa_stepper_move_counts_locked' `
    'static rt_uint32_t rtpa_stepper_home_locked' `
    'motion command'
$txSelector = Get-Slice `
    $can `
    'static rt_bool_t rtpa_mks_should_log_tx' `
    'static rt_bool_t rtpa_mks_is_position_move_cmd' `
    'CAN TX log selector'

Require $stepper 'rt_bool_t\s+home_seen_run_status_5\s*;' 'HOME state must persist whether F1 status=5 was observed.'
Require $stepper 'rt_uint8_t\s+home_last_run_status\s*;' 'HOME state must retain the latest F1 status for evidence.'
Require $stepper 'rt_bool_t\s+home_stop_settle_pending\s*;' 'HOME state must retain whether the post-stop settle window is armed.'
Require $stepper '#define\s+RTPA_MKS_RUN_STATUS_HOMING\s+5U' 'F1 status=5 must remain the documented HOME-running state.'
Require $stepper '#define\s+RTPA_MKS_HOME_POSITION_SETTLE_MS\s+2000U' 'HOME must wait two seconds after F1 stopped before requesting endpoint evidence.'
Require $txSelector 'RTPA_MKS_CMD_READ_RUN_STATUS' 'Every HOME F1 request must be visible in the CAN TX evidence log.'

Require-Order $homePoll @(
    'rtpa_stepper_linear_home_protocol_update_locked',
    'if (!motor->home_protocol_complete)',
    'rtpa_mks_servo_can_read_run_status',
    'run_status == RTPA_MKS_RUN_STATUS_HOMING',
    'motor->home_seen_run_status_5 = RT_TRUE',
    'run_status == RTPA_MKS_RUN_STATUS_STOPPED',
    '!motor->home_protocol_complete',
    '!motor->home_stop_settle_pending',
    'motor->home_stop_settle_pending = RT_TRUE',
    'RTPA_MKS_HOME_POSITION_SETTLE_MS',
    'motor->home_stop_settle_pending = RT_FALSE',
    'rtpa_stepper_complete_linear_home_locked',
    'rtpa_stepper_finish_home_locked'
) 'HOME must retain F1=5 as diagnostic evidence while gating completion on authoritative protocol state.'
Require $homePoll 'RTPA_MKS_RUN_STATUS_ACCELERATING[\s\S]*RTPA_MKS_RUN_STATUS_DECELERATING[\s\S]*RTPA_MKS_RUN_STATUS_FULL_SPEED' 'F1 status 2/3/4 must remain observable motion states.'
$activeStart = $homePoll.IndexOf('if ((run_status == RTPA_MKS_RUN_STATUS_ACCELERATING)')
$stoppedStart = $homePoll.IndexOf('if (run_status == RTPA_MKS_RUN_STATUS_STOPPED)', $activeStart)
if (($activeStart -lt 0) -or ($stoppedStart -le $activeStart)) {
    throw 'Unable to isolate the F1 status 2/3/4 branch.'
}
$activeBlock = $homePoll.Substring($activeStart, $stoppedStart - $activeStart)
Reject $activeBlock 'home_seen_run_status_5\s*=\s*RT_TRUE' 'F1 status 2/3/4 must not synthesize the required status=5 evidence.'

Require-Order $homeComplete @(
    'motor->home_protocol_complete',
    'rtpa_mks_servo_can_read_position',
    'rtpa_stepper_commit_hardware_position_locked',
    'rtpa_mks_servo_can_read_run_status',
    'run_status != RTPA_MKS_RUN_STATUS_STOPPED'
) 'After authoritative protocol completion, HOME must require fresh 31H and a final stopped F1 before publishing zero.'
Reject $homeComplete 'rtpa_mks_servo_can_clear_stall|rtpa_mks_servo_can_read_position_error|rtpa_stepper_rearm_home_endpoint_locked|rtpa_mks_servo_can_stop|rtpa_mks_servo_can_set_zero' 'HOME completion must not use 3DH/39H/endpoint rearm/F7/92H.'
Require $homeProtocol 'event_status\s*==\s*0U[\s\S]{0,220}home_reported_failure\s*=\s*RT_TRUE[\s\S]{0,160}zero_valid\s*=\s*RT_FALSE' 'A 91H failed event must fail HOME and invalidate zero.'
Require $homeProtocol 'event_status\s*==\s*1U[\s\S]{0,160}home_start_confirmed\s*=\s*RT_TRUE' 'A delayed 91H status=1 must confirm the current HOME start.'
Require $homeProtocol 'event_status\s*==\s*2U[\s\S]{0,220}!motor->home_start_confirmed[\s\S]{0,260}home_reported_failure\s*=\s*RT_TRUE[\s\S]{0,280}home_protocol_complete\s*=\s*RT_TRUE' '91H status=2 must fail closed without current-command status=1 and otherwise complete HOME.'
Reject $homeProtocol 'rtpa_mks_servo_can_(?:read_run_status|read_home_status|probe_home_evidence_once)\s*\(' 'HOME protocol polling must consume events without periodic F1 or 3BH.'
Reject $homeComplete '!motor->home_seen_run_status_5' 'F1 status=5 must not remain a mandatory completion prerequisite.'

$homeDispatchStateStart = $homeCommand.IndexOf('motor->home_start_position_counts')
$homeDispatchStateEnd = $homeCommand.IndexOf('motor->next_feedback_tick', $homeDispatchStateStart)
if (($homeDispatchStateStart -lt 0) -or ($homeDispatchStateEnd -le $homeDispatchStateStart)) {
    throw 'Unable to isolate the current 91H state initialization and observer schedule.'
}
$homeDispatchState = $homeCommand.Substring(
    $homeDispatchStateStart,
    ($homeDispatchStateEnd - $homeDispatchStateStart) +
    'motor->next_feedback_tick'.Length)
Require-Order $homeDispatchState @(
    'motor->home_seen_run_status_5 = RT_FALSE',
    'motor->home_last_run_status = 0U',
    'rtpa_mks_servo_can_home_once',
    'if ((ret != RT_EOK) || !home_start_confirmed)',
    'rtpa_mks_servo_can_transaction_end',
    'rtpa_stepper_clear_home_fallback_locked(motor)',
    'motor->home_start_confirmed = home_start_confirmed',
    'motor->next_feedback_tick'
) 'A new 91H must reset old evidence before dispatch, gate acceptance, then schedule observation.'
if ([regex]::Matches($homeCommand, 'rtpa_mks_servo_can_home_once\s*\(').Count -ne 1) {
    throw 'Linear HOME must contain exactly one physical 91H call site.'
}
Require $progress 'rtpa_stepper_linear_home_run_status_update_locked' 'Linear HOME progress must process 91H events before final F1/31H verification.'
Reject $progress 'blind wait done, verify driver before success' 'The old 30-second blind HOME completion path must be removed.'
Require $progress 'timed_out[\s\S]*rtpa_stepper_fail_motion_locked' 'HOME timeout without authoritative completion evidence must fail closed.'

Require-Order $move @(
    'if (absolute && !motor->zero_valid)',
    'rtpa_stepper_linear_motion_preflight_locked',
    'rtpa_stepper_prepare_motor_locked',
    'rtpa_mks_servo_can_move_start'
) 'An absolute move must reject an invalid zero before any prepare or movement traffic.'
Require $preflight 'rtpa_mks_servo_can_read_run_status' 'Linear motion preflight must prove F1 stopped.'
Require $preflight 'rtpa_mks_servo_can_read_position_error' '39H may remain as a diagnostic read.'
Require $preflight '39H diagnostic only' '39H must be explicitly logged as diagnostic-only evidence.'
Require $preflight 'rtpa_mks_servo_can_read_position' 'Linear motion preflight must acquire fresh 31H hardware position.'
Require $preflight 'rtpa_stepper_commit_hardware_position_locked' 'Linear motion preflight must publish the fresh 31H sample.'
Reject $preflight 'RTPA_MKS_LINEAR_SAFE_RECOVER_ERROR_LIMIT' 'A stale 39H commanded-actual value must not block ordinary motion.'

Write-Host 'HOME protocol completion, F1 diagnostics, and 39H diagnostic-only static tests passed.'
