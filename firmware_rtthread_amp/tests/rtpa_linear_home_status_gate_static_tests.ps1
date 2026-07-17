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

$homeLimitOnce = Get-FunctionSlice `
    $can `
    'int rtpa_mks_servo_can_set_home_limit_once' `
    'int rtpa_mks_servo_can_read_config(' `
    'single-attempt home-limit write helper'

$homeComplete = Get-FunctionSlice `
    $stepper `
    'static rt_bool_t rtpa_stepper_complete_linear_home_locked' `
    'static rt_bool_t rtpa_stepper_recover_driver_locked' `
    'linear home completion function'

$homeCommand = Get-FunctionSlice `
    $stepper `
    'static rt_uint32_t rtpa_stepper_home_locked' `
    'static rt_uint32_t rtpa_stepper_set_zero_locked' `
    'linear home command function'
$homeProtocol = Get-FunctionSlice `
    $stepper `
    'static rt_bool_t rtpa_stepper_linear_home_protocol_update_locked' `
    'static rt_bool_t rtpa_stepper_linear_home_run_status_update_locked' `
    'linear home protocol function'

Require-Text $stepper `
    '#define\s+RTPA_MKS_LINEAR_HOME_RETRACE_COUNTS\s+512LL' `
    'Node-2 mechanical home must use the already-persisted 0x00000200 retrace distance.'
Require-Text $stepper `
    '#define\s+RTPA_MKS_LINEAR_HOME_CURRENT_MA\s+800U' `
    'Node-2 mechanical home must retain the working-baseline and persisted 800 mA current.'
$homeLimitFrame = @(0x94, 0x00, 0x00, 0x02, 0x00, 0x03, 0x20)
$homeLimitChecksum = 2
foreach ($byte in $homeLimitFrame) {
    $homeLimitChecksum = ($homeLimitChecksum + $byte) -band 0xFF
}
if ($homeLimitChecksum -ne 0xBB) {
    throw 'Node-2 persisted 94H frame checksum must be 0xBB.'
}
Require-Text $stepper `
    '#define\s+RTPA_MKS_HOME_PARAM_APPLY_DELAY_MS\s+3000U' `
    'MKS V1.0.9 must receive a three-second persistence window between 0x90 and the one-shot 0x94 write.'
Require-Text $stepper `
    '#define\s+RTPA_MKS_HOME_LIMIT_APPLY_DELAY_MS\s+3000U' `
    'The acknowledged 0x94 write must settle before 3BH.'

foreach ($required in @(
    'cfg->node_id != 2U',
    'status_out == RT_NULL',
    '*status_out = 0U',
    'payload[0] = RTPA_MKS_CMD_SET_HOME_LIMIT',
    'payload[6] = (rt_uint8_t)(current_ma & 0xFFU)',
    'rtpa_mks_drain_rx_locked',
    'rtpa_mks_send_checked_once_locked',
    'rtpa_mks_read_frame',
    'rxmsg.id != 2U',
    'rxmsg.len != 3U',
    'rxmsg.data[0] != RTPA_MKS_CMD_SET_HOME_LIMIT',
    'rxmsg.data[1] != 1U',
    'rtpa_mks_checksum',
    '*status_out = rxmsg.data[1]',
    'home-limit-once-ack'
)) {
    if (-not $homeLimitOnce.Contains($required)) {
        throw "Single-attempt 94H write/ACK is missing: $required"
    }
}
if ([regex]::Matches($homeLimitOnce, 'rtpa_mks_send_checked_once_locked\s*\(').Count -ne 1 -or
    $homeLimitOnce -match 'rtpa_mks_send_checked\s*\(|read_home_limit|recover_can|hard_reopen|servo_can_(?:reset|reboot)|for\s*\(|while\s*\(') {
    throw '94H must write once and must not retry, read back, recover CAN, reopen, or reboot.'
}

Require-Order $homeCommand @(
    'rtpa_mks_servo_can_set_work_mode',
    'rtpa_mks_servo_can_read_run_status',
    'rtpa_mks_servo_can_disable_once',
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
    'rtpa_mks_servo_can_home_once',
    'motor->moving = RT_TRUE;',
    'motor->homing = RT_TRUE;'
) 'Linear HOME must ACK active reporting before safe configuration, then publish motion only after the single 91H ACK.'
if ([regex]::Matches($homeCommand, 'rtpa_mks_servo_can_read_home_limit_once\s*\(').Count -ne 1 -or
    [regex]::Matches($homeCommand, 'rtpa_mks_servo_can_set_home_limit_once\s*\(').Count -ne 1) {
    throw 'Production HOME must contain one persisted 94H read and one guarded physical write call site.'
}
Reject-Text $homeCommand `
    'home_limit_(?:write_attempted|configured)_this_boot\s*=\s*RT_FALSE' `
    'Production HOME must not re-arm either per-RT-boot 94H state bit.'
Require-Text $stepper `
    'int\s+rtpa_stepper_init\s*\([\s\S]*home_limit_write_attempted_this_boot\s*=\s*RT_FALSE[\s\S]*home_limit_configured_this_boot\s*=\s*RT_FALSE' `
    'RT stepper startup must reset both per-motor 94H state bits.'
Reject-Text $homeCommand `
    'rtpa_stepper_linear_home_prelift_locked|rtpa_stepper_linear_home_align_unknown_position_locked|rtpa_mks_servo_can_read_position_error' `
    'Linear HOME must not retain pre-lift, temporary alignment, or a 39H gate.'
$failedOffset = $homeCommand.IndexOf('linear_home_failed:')
if ($failedOffset -lt 0) { throw 'Linear HOME failure cleanup label is missing.' }
$failedHome = $homeCommand.Substring($failedOffset)
Require-Order $failedHome @(
    'rtpa_mks_servo_can_stop_once',
    'cleanup_disable_ret = rtpa_mks_servo_can_disable_once',
    'if (cleanup_disable_ret == RT_EOK)',
    'motor->enabled = RT_FALSE',
    'motor->enabled = RT_TRUE',
    'rtpa_stepper_restore_normal_reply_mode_locked',
    'if ((stop_ret != RT_EOK) || (cleanup_disable_ret != RT_EOK) ||',
    'motor->moving = RT_FALSE',
    'motor->homing = RT_FALSE',
    'motor->zero_valid = RT_FALSE',
    'motor->last_result = RTPA_STEPPER_RESULT_HW_ERROR',
    'return motor->last_result'
) 'Enabled HOME setup/91H failure must make one F7/F3-disable/mode00 cleanup sequence, then latch fault/idle.'
$cleanupStop = $failedHome.IndexOf('rtpa_mks_servo_can_stop_once')
$cleanupDisable = $failedHome.IndexOf('cleanup_disable_ret = rtpa_mks_servo_can_disable_once')
if (($cleanupStop -lt 0) -or ($cleanupDisable -le $cleanupStop) -or
    ($failedHome.Substring($cleanupStop, $cleanupDisable - $cleanupStop) -match
     'motor->enabled\s*=\s*RT_FALSE')) {
    throw 'F7 alone must not publish the HOME motor as disabled before cleanup F3 ACK.'
}
Reject-Text $failedHome `
    'if\s*\(\(stop_ret\s*!=\s*RT_EOK\)[\s\S]{0,200}motor->(?:moving|homing)\s*=\s*RT_TRUE' `
    'Failed HOME cleanup must not remain logically moving or homing.'

Require-Order $homeComplete @(
    'motor->home_protocol_complete',
    'rtpa_stepper_confirm_linear_home_position_locked',
    'rtpa_mks_servo_can_read_position',
    'rtpa_stepper_commit_hardware_position_locked',
    'rtpa_mks_servo_can_read_run_status',
    'run_status != RTPA_MKS_RUN_STATUS_STOPPED'
) 'Mechanical HOME completion must require authoritative protocol evidence, fresh 31H, and a final stopped F1.'
Require-Text $homeProtocol `
    'event_status\s*==\s*0U[\s\S]{0,220}home_reported_failure\s*=\s*RT_TRUE[\s\S]{0,160}zero_valid\s*=\s*RT_FALSE' `
    'A failed 91H event must fail HOME and invalidate zero.'
Require-Text $homeProtocol `
    'event_status\s*==\s*1U[\s\S]{0,160}home_start_confirmed\s*=\s*RT_TRUE[\s\S]*event_status\s*==\s*2U[\s\S]{0,220}!motor->home_start_confirmed[\s\S]{0,260}home_reported_failure\s*=\s*RT_TRUE[\s\S]{0,280}home_protocol_complete\s*=\s*RT_TRUE' `
    '91H status=2 must complete only after current-command status=1 evidence.'
Reject-Text $homeProtocol `
    'rtpa_mks_servo_can_(?:read_run_status|read_home_status|probe_home_evidence_once)\s*\(' `
    'The active HOME protocol updater must not issue periodic F1/3BH probes.'
if ([regex]::Matches($homeCommand, 'rtpa_mks_servo_can_home_once\s*\(').Count -ne 1) {
    throw 'Linear HOME must retain exactly one physical 91H call site.'
}
if ($homeComplete -match '!motor->home_seen_run_status_5') {
    throw 'F1 status=5 must not be a mandatory completion gate.'
}
Reject-Text $homeComplete `
    'rtpa_mks_servo_can_clear_stall|rtpa_mks_servo_can_read_position_error|rtpa_stepper_rearm_home_endpoint_locked|rtpa_mks_servo_can_stop|rtpa_mks_servo_can_set_zero' `
    'Mechanical HOME completion must not depend on 3DH, 39H, endpoint rearm, F7, or 92H.'

Write-Host 'Linear one-shot home-limit write and F1-transition mechanical gate static tests passed.'
