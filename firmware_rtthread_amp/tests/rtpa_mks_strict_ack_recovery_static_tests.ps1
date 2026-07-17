$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$mksPath = Join-Path $root 'applications/rtpa_mks_servo_can.c'
$stepperPath = Join-Path $root 'applications/rtpa_stepper.c'
$mks = Get-Content -Raw -LiteralPath $mksPath
$stepper = Get-Content -Raw -LiteralPath $stepperPath

function Get-Slice(
    [string]$Text,
    [string]$Start,
    [string]$End,
    [string]$Description
) {
    $startIndex = $Text.LastIndexOf($Start)
    if ($startIndex -lt 0) {
        throw "$Description start marker is missing."
    }
    $endIndex = $Text.IndexOf($End, $startIndex + $Start.Length)
    if ($endIndex -lt 0) {
        throw "$Description end marker is missing."
    }
    return $Text.Substring($startIndex, $endIndex - $startIndex)
}

$timeout = Get-Slice $mks `
    'static rt_uint32_t rtpa_mks_status_timeout_for_cmd' `
    'static rt_err_t rtpa_mks_hard_reopen_locked' `
    'MKS status timeout selector'
if ($timeout -notmatch 'RTPA_MKS_CMD_MOVE_REL[\s\S]*RTPA_MKS_CMD_MOVE_ABS[\s\S]*300U') {
    throw 'F4/F5 initial ACK timeout must stay within the 500 ms manual-control start budget.'
}

$send = Get-Slice $mks `
    'static int rtpa_mks_send_checked_with_status' `
    'static int rtpa_mks_send_home_limit_checked' `
    'MKS checked status sender'
if ($send -match 'payload\[0\]\s*==\s*RTPA_MKS_CMD_MOVE_ABS[\s\S]{0,900}\*status_out\s*=\s*1U') {
    throw 'Missing F5 ACK must not be converted into accepted status=1.'
}
if ($send -match 'F5 dispatch uncertain[\s\S]{0,200}return\s+RT_EOK') {
    throw 'Missing F5 ACK must return a transport failure, not synthetic success.'
}

$replyMode = Get-Slice $mks `
    'int rtpa_mks_servo_can_set_reply_mode_confirmed' `
    'int rtpa_mks_servo_can_set_reply_mode(' `
    '8CH reply-mode handshake'
if ($replyMode -notmatch 'if\s*\(cfg\s*==\s*RT_NULL\)[\s\S]{0,240}\*ack_generation_out\s*=\s*0U[\s\S]{0,240}rtpa_mks_servo_can_init') {
    throw 'The 8CH API must initialize its ACK generation output to zero before CAN work.'
}
if ($mks -notmatch '#define\s+RTPA_MKS_REPLY_MODE_ACK_ATTEMPTS\s+2U') {
    throw 'Idempotent 8CH must have exactly two bounded ACK attempts.'
}
if ([regex]::Matches($replyMode, 'rtpa_mks_send_checked\s*\(').Count -ne 1) {
    throw '8CH retry must reuse one bounded send call site instead of duplicating dispatch paths.'
}
if ($replyMode -notmatch 'for\s*\([^;]+;[^;]*RTPA_MKS_REPLY_MODE_ACK_ATTEMPTS[\s\S]*ret\s*!=\s*-RT_ETIMEOUT[\s\S]*return\s+ret[\s\S]*rtpa_mks_hard_reopen_locked\(g_can_bitrate,\s*"reply-mode-timeout"\)[\s\S]*continue') {
    throw 'Only a missing 8CH ACK may hard-reopen CAN and retry the same idempotent command once.'
}
if ($replyMode -notmatch 'ret\s*!=\s*-RT_ETIMEOUT[\s\S]*return\s+ret') {
    throw 'A non-timeout 8CH failure must fail closed without retry.'
}
if ($replyMode -notmatch 'attempt\s*\+\s*1U\)?\s*>=\s*RTPA_MKS_REPLY_MODE_ACK_ATTEMPTS[\s\S]*reply_enabled\s*&&\s*!active_report_enabled[\s\S]*\*ack_generation_out\s*=\s*0U[\s\S]*return\s+RT_EOK') {
    throw 'Only mode00 may accept a missing second 8CH ACK provisionally, with generation zero.'
}
if ($replyMode -notmatch 'reply_enabled\s*&&\s*!active_report_enabled[\s\S]*return\s+RT_EOK[\s\S]*return\s+ret') {
    throw 'Active-report 8CH timeout must remain a hard failure after the bounded attempts.'
}

$move = Get-Slice $mks `
    'static int rtpa_mks_servo_can_move_internal' `
    'int rtpa_mks_servo_can_move(' `
    'MKS move dispatch helper'
if ($move -notmatch 'RTPA_MKS_F5_ACK_RETRY_LIMIT') {
    throw 'Idempotent F5 must have a finite ACK retry budget.'
}
if ($move -notmatch 'ack_retry_offsets[\s\S]*0LL[\s\S]*1LL[\s\S]*-1LL[\s\S]*2LL') {
    throw 'Turntable F5 ACK retries must retain the existing 0,+1,-1,+2 count sequence.'
}
if ($move -notmatch 'cfg->node_id\s*==\s*RTPA_MKS_LINEAR_NODE_ID[\s\S]{0,180}attempt_count\s*=\s*1U') {
    throw 'Linear F5 must make one exact low-level ACK attempt before controlled stepper recovery.'
}
if ($move -notmatch 'absolute[\s\S]*ret\s*==\s*-RT_ETIMEOUT[\s\S]*continue') {
    throw 'Only an absolute F5 timeout may continue into the bounded ACK retry.'
}

$moveStart = Get-Slice $mks `
    'int rtpa_mks_servo_can_move_start' `
    'int rtpa_mks_servo_can_read_move_status' `
    'ordinary F5 start wrapper'
if ($moveStart -notmatch 'rtpa_mks_servo_can_move_internal\(cfg,\s*absolute,\s*counts,\s*speed_rpm,\s*RT_FALSE,\s*RT_FALSE,\s*status_out\)') {
    throw 'Ordinary F5 start must reject status=5; only the explicit synchronous queue API may accept it.'
}
if ($moveStart -notmatch 'cancel_ret\s*=\s*rtpa_mks_servo_can_stop\(cfg\)[\s\S]{0,300}sync_ret\s*=\s*rtpa_mks_servo_can_set_sync_enabled\(cfg,\s*RT_FALSE\)') {
    throw 'A rejected status=5 must record both emergency-stop and sync-off cancellation results.'
}
if ($moveStart -notmatch '\(cancel_ret\s*!=\s*RT_EOK\)[\s\S]{0,160}\(sync_ret\s*!=\s*RT_EOK\)[\s\S]{0,220}ret\s*=\s*-RT_ETIMEOUT') {
    throw 'Unconfirmed cancellation of a queued F5 must return an ambiguous result so the stepper remains tracked busy.'
}

$stop = Get-Slice $mks `
    'int rtpa_mks_servo_can_stop' `
    'int rtpa_mks_servo_can_read_stall_status' `
    'F7 emergency stop'
if ($stop -notmatch 'rtpa_mks_send_checked_with_status\(cfg->node_id,\s*payload,\s*1U,\s*&status') {
    throw 'F7 emergency stop must wait for the driver status reply instead of confirming only local CAN TX.'
}
if ($stop -notmatch 'status\s*!=\s*1U[\s\S]{0,220}return\s+-RT_ERROR') {
    throw 'F7 emergency stop must reject any driver status other than success=1.'
}

$homeOnce = Get-Slice $mks `
    'int rtpa_mks_servo_can_home_once' `
    'int rtpa_mks_servo_can_home(' `
    'single-attempt 91H HOME'
if ($homeOnce -notmatch 'rtpa_mks_send_checked_once_locked') {
    throw 'Mechanical HOME 91H must use the one-write sender.'
}
if ($homeOnce -match 'rtpa_mks_send_checked\s*\(|recover_can|hard_reopen|for\s*\(|while\s*\(') {
    throw 'Mechanical HOME 91H must not retry or recover CAN.'
}
if ($homeOnce -notmatch 'rtpa_mks_checksum[\s\S]*rxmsg\.len\s*!=\s*3U[\s\S]*rxmsg\.data\[0\]\s*!=\s*RTPA_MKS_CMD_HOME[\s\S]*!checksum_ok') {
    throw 'Mechanical HOME 91H must strictly validate checksum, DLC, and function code before trusting raw status.'
}

$prepare = Get-Slice $stepper `
    'static rt_uint32_t rtpa_stepper_prepare_motor_locked_ex' `
    'static rt_uint32_t rtpa_stepper_prepare_motor_locked' `
    'MKS motor prepare helper'
if ($prepare -notmatch 'rtpa_stepper_set_reply_mode_locked\(motor_id,\s*RT_TRUE,\s*RT_FALSE,\s*RT_TRUE') {
    throw 'Ordinary MKS prepare must restore the proven reply=1 active=0 baseline before F5.'
}
if ($prepare -match 'rtpa_stepper_set_reply_mode_locked\(motor_id,\s*RT_TRUE,\s*RT_TRUE') {
    throw 'Temporary HOME active reporting must not leak into ordinary F5 preparation.'
}

$linearAckRecovery = Get-Slice $stepper `
    'static int rtpa_stepper_recover_linear_f5_start_ack_locked' `
    'static rt_bool_t rtpa_stepper_retry_absolute_move_locked' `
    'linear missing-ACK ambiguity handler'
if ($linearAckRecovery -match 'rtpa_mks_servo_can_move_start|rtpa_mks_servo_can_reset|rtpa_mks_servo_can_enable|rtpa_mks_servo_can_set_work_mode') {
    throw 'A missing linear F5 ACK must never trigger a second physical dispatch or driver rearm.'
}
if ($linearAckRecovery -notmatch 'rtpa_stepper_reconcile_ambiguous_linear_f5_locked') {
    throw 'A missing linear F5 ACK must be reconciled read-only through F1/31H feedback.'
}

$retry = Get-Slice $stepper `
    'static rt_bool_t rtpa_stepper_retry_absolute_move_locked' `
    'static void rtpa_stepper_finish_move_locked' `
    'absolute retry helper'
$linearReject = $retry.IndexOf('motor_id != RTPA_STEPPER_MOTOR_TURNTABLE')
$physicalRetry = $retry.IndexOf('rtpa_mks_servo_can_move_start')
if (($linearReject -lt 0) -or ($physicalRetry -lt 0) -or ($linearReject -gt $physicalRetry) -or
    ($retry.Substring($linearReject, $physicalRetry - $linearReject) -notmatch 'return\s+RT_FALSE')) {
    throw 'Linear F5 must be rejected from the physical resend helper before another CAN dispatch.'
}

$dispatch = Get-Slice $stepper `
    'static rt_uint32_t rtpa_stepper_move_counts_locked' `
    'static rt_uint32_t rtpa_stepper_home_locked' `
    'normal stepper dispatch'
if ($dispatch -match '\(void\)rtpa_mks_servo_can_set_sync_enabled\(&motor->cfg,\s*RT_FALSE\)') {
    throw 'Normal linear F5 dispatch must not ignore failure to disable synchronous queue mode.'
}
if ($dispatch -notmatch 'ret\s*=\s*rtpa_mks_servo_can_set_sync_enabled\(&motor->cfg,\s*RT_FALSE\)[\s\S]{0,400}if\s*\(ret\s*!=\s*RT_EOK\)') {
    throw 'Normal linear F5 dispatch must require an acknowledged sync-off state before sending F5.'
}

$fallback = Get-Slice $stepper `
    'static rt_bool_t rtpa_stepper_position_probe_fallback_locked' `
    'static rt_bool_t rtpa_stepper_confirm_linear_zero_locked' `
    'position fallback'
if ($fallback -match 'motor->stall_status\s*=\s*0U') {
    throw 'A successful 0x31 fallback must not clear an unverified stall/protection state.'
}

$reboot = Get-Slice $stepper `
    'static int mks_reboot_axis' `
    'static int mks_reboot0' `
    'MKS maintenance reboot'
foreach ($required in @(
    'rtpa_mks_servo_can_read_run_status',
    'rtpa_mks_servo_can_read_position',
    'axis->zero_valid = RT_FALSE',
    'axis->actual_position_counts = 0',
    'axis->target_position_counts = 0',
    'rtpa_stepper_status_write(motor)'
)) {
    if ($reboot -notmatch [regex]::Escape($required)) {
        throw "MKS reboot must verify the restarted node and invalidate stale RT coordinates: missing $required"
    }
}

Write-Host 'MKS strict ACK and recovery static tests passed.'
