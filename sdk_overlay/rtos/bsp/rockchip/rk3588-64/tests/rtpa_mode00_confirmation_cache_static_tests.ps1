$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$path = Join-Path $root 'applications/rtpa_stepper.c'
$source = Get-Content -Raw -LiteralPath $path

function Get-Slice(
    [string]$Text,
    [string]$Start,
    [string]$End,
    [string]$Description
) {
    $startIndex = $Text.LastIndexOf($Start)
    if ($startIndex -lt 0) { throw "$Description start marker is missing." }
    $endIndex = $Text.IndexOf($End, $startIndex + $Start.Length)
    if ($endIndex -lt 0) { throw "$Description end marker is missing." }
    return $Text.Substring($startIndex, $endIndex - $startIndex)
}

foreach ($field in @(
    'reply_mode_known',
    'reply_enabled',
    'active_report_enabled',
    'reply_mode_can_generation'
)) {
    if ($source -notmatch "\b$field\b") {
        throw "MKS reply-mode cache is missing state field: $field"
    }
}

$helper = Get-Slice $source `
    'static int rtpa_stepper_set_reply_mode_locked' `
    'static rt_bool_t rtpa_stepper_restore_normal_reply_mode_locked' `
    'cached 8CH helper'
foreach ($required in @(
    'reply_mode_known',
    'reply_enabled',
    'active_report_enabled',
    'allow_cached',
    'rtpa_mks_servo_can_set_reply_mode_confirmed',
    'rtpa_stepper_invalidate_reply_mode_locked'
)) {
    if (-not $helper.Contains($required)) {
        throw "Cached 8CH helper is missing: $required"
    }
}
if ($helper -notmatch 'allow_cached[\s\S]{0,700}reply_mode_known[\s\S]{0,700}skip cached 8CH') {
    throw 'A matching known reply mode must bypass the physical 8CH transaction.'
}
if ($helper -notmatch 'ret\s*==\s*RT_EOK\)\s*&&\s*\(ack_generation\s*!=\s*0U\)[\s\S]{0,600}reply_mode_known\s*=\s*RT_TRUE[\s\S]{0,300}reply_enabled\s*=\s*reply_enabled[\s\S]{0,300}active_report_enabled\s*=\s*active_report_enabled') {
    throw 'Only a positive 8CH ACK may populate all three reply-mode cache fields.'
}
if ($helper -notmatch 'else\s*\{[\s\S]{0,180}rtpa_stepper_invalidate_reply_mode_locked[\s\S]{0,300}ret\s*==\s*RT_EOK[\s\S]{0,160}ack_generation\s*==\s*0U') {
    throw 'A provisionally accepted mode00 without ACK must remain unknown and uncached.'
}
if ($helper -notmatch 'rtpa_mks_servo_can_get_generation[\s\S]{0,700}reply_mode_can_generation\s*==') {
    throw 'A cached 8CH state must only be reused in the same CAN generation.'
}
if ($helper -notmatch 'rtpa_mks_servo_can_set_reply_mode_confirmed\([\s\S]{0,300}&ack_generation') {
    throw 'The cache helper must receive the ACK generation from the locked 8CH transaction.'
}
if ($helper -notmatch 'ret\s*==\s*RT_EOK[\s\S]{0,700}reply_mode_can_generation\s*=\s*ack_generation') {
    throw 'A positive 8CH ACK must bind the cache to its exact locked generation.'
}
if ($helper -notmatch 'rt_bool_t\s+allow_provisional' -or
    $helper -notmatch '!allow_provisional[\s\S]{0,400}return\s+-RT_ETIMEOUT') {
    throw 'The shared 8CH helper must reject generation-zero provisional mode00 unless the caller explicitly opts in.'
}
if ($helper -match 'ret\s*==\s*RT_EOK[\s\S]{0,250}rtpa_mks_servo_can_get_generation') {
    throw 'The cache must not re-read generation after the 8CH API releases the CAN lock.'
}
if ([regex]::Matches($source, 'rtpa_mks_servo_can_set_reply_mode_confirmed\s*\(').Count -ne 1) {
    throw 'Every 8CH transaction in rtpa_stepper.c must pass through the cache-updating helper.'
}

$restore = Get-Slice $source `
    'static rt_bool_t rtpa_stepper_restore_normal_reply_mode_locked' `
    'static void rtpa_stepper_fail_motion_locked' `
    'HOME mode00 restore'
if ($restore -notmatch 'rtpa_mks_servo_can_restore_home_reply_mode_once' -or
    $restore -match 'rtpa_stepper_set_reply_mode_locked|rtpa_mks_servo_can_set_reply_mode_confirmed') {
    throw 'HOME restore must use only the dedicated one-shot reply=1 active_report=0 API.'
}
if ($restore -notmatch 'ret\s*==\s*-RT_ETIMEOUT[\s\S]{0,500}rtpa_stepper_invalidate_reply_mode_locked[\s\S]{0,300}home_active_report_enabled\s*=\s*RT_FALSE[\s\S]{0,500}return\s+RT_TRUE') {
    throw 'A missing HOME mode00 ACK must remain uncached and must not block authoritative HOME completion.'
}

$prepare = Get-Slice $source `
    'static rt_uint32_t rtpa_stepper_prepare_motor_locked_ex' `
    'static rt_uint32_t rtpa_stepper_prepare_motor_locked' `
    'normal motion prepare'
foreach ($required in @(
    'mode00_provisional',
    'rtpa_stepper_reply_mode_confirmed_locked',
    'rtpa_mks_servo_can_restore_home_reply_mode_once',
    'rtpa_stepper_invalidate_reply_mode_locked',
    'rtpa_mks_servo_can_read_run_status',
    'run_status != RTPA_MKS_RUN_STATUS_STOPPED'
)) {
    if (-not $prepare.Contains($required)) {
        throw "Linear move prepare is missing its one-shot mode00/F1 fallback: $required"
    }
}
if ($prepare -notmatch 'motor_id\s*==\s*RTPA_STEPPER_MOTOR_LINEAR[\s\S]{0,1600}rtpa_mks_servo_can_restore_home_reply_mode_once') {
    throw 'Only linear move prepare may use the dedicated one-shot mode00 fallback.'
}
if ($prepare -notmatch 'ret\s*==\s*-RT_ETIMEOUT[\s\S]{0,900}rtpa_mks_servo_can_read_run_status[\s\S]{0,700}run_status\s*!=\s*RTPA_MKS_RUN_STATUS_STOPPED[\s\S]{0,700}RTPA_STEPPER_RESULT_BUSY[\s\S]{0,900}mode00_provisional\s*=\s*RT_TRUE') {
    throw 'A missing linear mode00 ACK must continue only after one F1 stopped confirmation.'
}
if ($prepare -notmatch 'else[\s\S]{0,500}rtpa_stepper_set_reply_mode_locked\(motor_id,\s*RT_TRUE,\s*RT_FALSE,\s*RT_TRUE,\s*RT_FALSE,') {
    throw 'Non-linear axes must retain the confirmed cached mode00 path.'
}
$prepareModeCall = $prepare.IndexOf('rtpa_mks_servo_can_restore_home_reply_mode_once')
$prepareFirstFollowupIo = $prepare.IndexOf(
    'rtpa_mks_servo_can_discard_home_events',
    $prepareModeCall)
if (($prepareModeCall -lt 0) -or ($prepareFirstFollowupIo -le $prepareModeCall)) {
    throw 'Normal motion prepare is missing the mode00-to-followup-I/O ordering markers.'
}
$prepareConfirmationGate = $prepare.Substring(
    $prepareModeCall,
    $prepareFirstFollowupIo - $prepareModeCall)
if ($prepareConfirmationGate -match 'rtpa_mks_hard_reopen|set_reply_mode_confirmed' -or
    $prepareConfirmationGate -notmatch 'mode00_provisional') {
    throw 'Linear mode00 fallback must be single-shot and explicitly track its F1-confirmed provisional state.'
}

if ($source -match '\(void\)rtpa_stepper_set_reply_mode_locked') {
    throw 'No command path may ignore the reply-mode helper result.'
}
$provisionalCallPattern = 'rtpa_stepper_set_reply_mode_locked\(\s*[^,]+\s*,\s*RT_TRUE\s*,\s*RT_FALSE\s*,\s*(?:RT_TRUE|RT_FALSE)\s*,\s*RT_TRUE\s*,'
if ([regex]::Matches($source, $provisionalCallPattern).Count -ne 1) {
    throw 'Only HOME F1 recovery may use the generic provisional mode00 path.'
}

$homeSlice = Get-Slice $source `
    'static rt_uint32_t rtpa_stepper_home_locked' `
    'static rt_uint32_t rtpa_stepper_set_zero_locked' `
    'linear HOME'
if ($homeSlice -notmatch 'rtpa_stepper_set_reply_mode_locked\([\s\S]{0,180}RT_TRUE,\s*RT_TRUE,\s*RT_FALSE') {
    throw 'HOME active-report mode must require an ACK and update the cache.'
}

$reboot = Get-Slice $source `
    'static int mks_reboot_axis' `
    'static int mks_reboot0' `
    'MKS soft reboot'
if ($reboot -notmatch 'rtpa_stepper_invalidate_reply_mode_locked') {
    throw 'MKS soft reboot must invalidate cached reply-mode state.'
}

if ($source -match 'rtpa_stepper_can_(?:init|reset)_and_invalidate_reply_modes') {
    throw 'CAN lifecycle code must not mutate every motor cache outside the stepper state lock.'
}

$mksPath = Join-Path $root 'applications/rtpa_mks_servo_can.c'
$mksHeaderPath = Join-Path $root 'applications/rtpa_mks_servo_can.h'
$mks = Get-Content -Raw -LiteralPath $mksPath
$mksHeader = Get-Content -Raw -LiteralPath $mksHeaderPath
$replyMode = Get-Slice $mks `
    'int rtpa_mks_servo_can_set_reply_mode_confirmed' `
    'int rtpa_mks_servo_can_set_reply_mode(' `
    'confirmed 8CH reply-mode setter'
$mode00Once = Get-Slice $mks `
    'int rtpa_mks_servo_can_restore_home_reply_mode_once' `
    'int rtpa_mks_servo_can_set_reply_mode_confirmed' `
    'single-shot mode00 setter'
if (([regex]::Matches($mode00Once, 'rtpa_mks_send_checked_once_locked\s*\(').Count -ne 1) -or
    $mode00Once -match 'hard_reopen|recover_can|for\s*\(|while\s*\(|rtpa_mks_send_checked\s*\(') {
    throw 'The linear mode00 fallback must send exactly once without retry or CAN reopen.'
}
$ackAssignmentPattern = '\*ack_generation_out\s*=\s*g_can_generation\s*;'
if (($mks -notmatch '#define\s+RTPA_MKS_REPLY_MODE_ACK_ATTEMPTS\s+2U') -or
    ($replyMode -notmatch 'for\s*\(attempt\s*=\s*0U;[\s\S]{0,180}RTPA_MKS_REPLY_MODE_ACK_ATTEMPTS') -or
    ($replyMode -notmatch 'mode00 accepted provisionally without ACK[\s\S]{0,180}return\s+RT_EOK')) {
    throw 'The regression fixture must retain the two-no-ACK mode00 provisional result that strict restore rejects.'
}

function Test-AckGenerationOrdering([string]$Text) {
    $ackAssignmentMatches = [regex]::Matches($Text, $ackAssignmentPattern)
    $statusRejectIndex = $Text.IndexOf('if (status != 1U)')
    $successReturnIndex = $Text.LastIndexOf('return RT_EOK;')
    $successUnlockIndex = if ($successReturnIndex -ge 0) {
        $Text.LastIndexOf('rtpa_mks_unlock();', $successReturnIndex)
    } else {
        -1
    }
    $ackAssignmentIndex = $Text.IndexOf('*ack_generation_out = g_can_generation')
    return (($ackAssignmentMatches.Count -eq 1) -and
            ($statusRejectIndex -ge 0) -and
            ($ackAssignmentIndex -gt $statusRejectIndex) -and
            ($successUnlockIndex -gt $ackAssignmentIndex) -and
            ($successReturnIndex -gt $successUnlockIndex))
}

if (-not (Test-AckGenerationOrdering $replyMode)) {
    throw 'A successful 8CH ACK must capture g_can_generation exactly once before releasing the CAN lock.'
}
if ($mksHeader -notmatch 'rt_uint32_t\s+rtpa_mks_servo_can_get_generation\s*\(\s*void\s*\)') {
    throw 'The MKS interface must expose a read-only CAN generation counter.'
}
if ($mksHeader -notmatch 'rtpa_mks_servo_can_set_reply_mode_confirmed\s*\([^;]*rt_uint32_t\s*\*ack_generation_out') {
    throw 'The MKS interface must return the generation that produced a validated 8CH ACK.'
}
if ($mks -notmatch 'static\s+rt_uint32_t\s+g_can_generation') {
    throw 'The MKS backend must own a CAN generation counter.'
}
$hardReopen = Get-Slice $mks `
    'static rt_err_t rtpa_mks_hard_reopen_locked' `
    'static rt_err_t rtpa_mks_recover_can_locked' `
    'MKS internal hard reopen'
if ($hardReopen -notmatch 'rtpa_mks_bump_can_generation_locked[\s\S]{0,700}rt_device_close') {
    throw 'Every internal hard-reopen attempt must invalidate cached protocol state before closing CAN.'
}
$canInit = Get-Slice $mks `
    'int rtpa_mks_servo_can_init' `
    'int rtpa_mks_servo_can_reset' `
    'MKS CAN initialization'
if ($canInit -notmatch 'g_can_dev\s*==\s*RT_NULL[\s\S]{0,300}rtpa_mks_bump_can_generation_locked[\s\S]{0,500}rt_device_open') {
    throw 'A CAN open attempt must advance generation before any partial device change.'
}
if ($canInit -notmatch 'g_can_bitrate\s*!=\s*baud[\s\S]{0,300}rtpa_mks_bump_can_generation_locked[\s\S]{0,600}RT_CAN_CMD_SET_BAUD') {
    throw 'A bitrate reconfiguration attempt must advance generation before partial configuration.'
}
$recover = Get-Slice $mks `
    'static rt_err_t rtpa_mks_recover_can_locked' `
    'static int rtpa_mks_send_checked_once_locked' `
    'MKS CAN recovery'
if ($recover -notmatch 'rtpa_mks_bump_can_generation_locked[\s\S]{0,500}RT_CAN_CMD_SET_BAUD') {
    throw 'CAN recovery must advance generation before reconfiguring the controller.'
}

$move = Get-Slice $source `
    'static rt_uint32_t rtpa_stepper_move_counts_locked' `
    'static rt_uint32_t rtpa_stepper_home_locked' `
    'normal move'
$prepareIndex = $move.IndexOf('rtpa_stepper_prepare_motor_locked')
$f5Index = $move.IndexOf('rtpa_mks_servo_can_move_start')
if (($prepareIndex -lt 0) -or ($f5Index -le $prepareIndex)) {
    throw 'F5 must remain ordered after the cached mode00 prepare gate.'
}
$transactionBegin = $move.IndexOf('rtpa_mks_servo_can_transaction_begin')
$transactionHeld = $move.IndexOf('transaction_held = RT_TRUE')
$transactionEndAfterF5 = $move.IndexOf('rtpa_mks_servo_can_transaction_end', $f5Index)
if (($transactionBegin -lt 0) -or ($transactionHeld -le $transactionBegin) -or
    ($prepareIndex -le $transactionHeld) -or ($f5Index -le $prepareIndex) -or
    ($transactionEndAfterF5 -le $f5Index)) {
    throw 'Reply-mode cache validation through F5 dispatch must share one MKS transaction.'
}
$moveTransactionProbe = $move.Substring(
    $transactionHeld,
    $transactionEndAfterF5 - $transactionHeld)
$earlyReturnCount = [regex]::Matches(
    $moveTransactionProbe,
    '\breturn\b').Count
$releasedEarlyReturnCount = [regex]::Matches(
    $moveTransactionProbe,
    'rtpa_mks_servo_can_transaction_end\s*\(\s*\)\s*;\s*\breturn\b').Count
if ($moveTransactionProbe -match '\bgoto\b') {
    throw 'Move dispatch must not bypass transaction cleanup with goto while the MKS transaction is held.'
}
if (($earlyReturnCount -eq 0) -or
    ($releasedEarlyReturnCount -ne $earlyReturnCount)) {
    throw 'Every move early return after transaction_held=true must release the MKS transaction first.'
}
if ($move -match 'retry[\s\S]{0,300}RTPA_STEPPER_MOTOR_LINEAR[\s\S]{0,500}rtpa_mks_servo_can_move_start') {
    throw 'Linear F5 ACK loss must not introduce a second physical F5 dispatch.'
}

Write-Host 'Mode00 confirmation cache static tests passed.'
