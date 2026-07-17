$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$mksPath = Join-Path $root 'applications/rtpa_mks_servo_can.c'
$mksHeaderPath = Join-Path $root 'applications/rtpa_mks_servo_can.h'
$stepperPath = Join-Path $root 'applications/rtpa_stepper.c'
$mks = Get-Content -Raw -LiteralPath $mksPath
$mksHeader = Get-Content -Raw -LiteralPath $mksHeaderPath
$stepper = Get-Content -Raw -LiteralPath $stepperPath

function Function-Body([string]$text, [string]$signature, [string]$nextSignature) {
    $start = $text.IndexOf($signature)
    if ($start -lt 0) { throw "Missing function: $signature" }
    $end = $text.IndexOf($nextSignature, $start + $signature.Length)
    if ($end -lt 0) { throw "Missing next function after: $signature" }
    return $text.Substring($start, $end - $start)
}

$sendOnce = Function-Body $mks `
    'static int rtpa_mks_send_checked_once_locked' `
    'static int rtpa_mks_write_frame'
if (($sendOnce | Select-String -Pattern 'rt_device_write' -AllMatches).Matches.Count -ne 1) {
    throw 'The diagnostic sender must perform exactly one CAN write attempt.'
}
if ($sendOnce -match 'recover_can|hard_reopen|for\s*\(|while\s*\(') {
    throw 'The diagnostic sender must not retry, recover, hard-reopen, or loop.'
}

$stallDiag = Function-Body $mks `
    'int rtpa_mks_servo_can_read_stall_diagnostic' `
    'int rtpa_mks_servo_can_clear_stall'
if ($stallDiag -notmatch 'rtpa_mks_send_checked_once_locked') {
    throw 'The raw stall diagnostic must use the single-attempt sender.'
}
if ($stallDiag -match 'rtpa_mks_send_checked\(') {
    throw 'The raw stall diagnostic must not use the recovering sender.'
}

$versionDiag = Function-Body $mks `
    'int rtpa_mks_servo_can_read_version' `
    'int rtpa_mks_servo_can_probe_crc'
if ($versionDiag -notmatch 'rtpa_mks_send_checked_once_locked') {
    throw 'The version diagnostic must use the single-attempt sender.'
}
if ($versionDiag -match 'rtpa_mks_send_checked\(') {
    throw 'The version diagnostic must not use the recovering sender.'
}

$linearDiag = Function-Body $stepper `
    'static int mks_diag1' `
    'static int mks_read0'
if ($mksHeader -notmatch 'RTPA_MKS_POSITION_ERROR_COUNTS_PER_REV\s+51200U') {
    throw 'MKS 39H must retain its manual-defined 51200 error counts per motor revolution.'
}
if ($linearDiag -notmatch 'rtpa_stepper_linear_error_counts_to_um\(position_error\)') {
    throw 'The node-2 diagnostic must use the dedicated 39H error conversion.'
}
if ($linearDiag -match 'rtpa_mks_linear_counts_to_um\(\(rt_int64_t\)position_error\)') {
    throw 'MKS 39H error must not use the unrelated 31H encoder-position scale.'
}
if ($linearDiag -match 'error_mdeg') {
    throw 'The linear node-2 diagnostic must not label following error as an angle.'
}

$readPosition = Function-Body $stepper `
    'static rt_uint32_t rtpa_stepper_read_pos_locked' `
    'int rtpa_stepper_move'
if ($readPosition -notmatch 'rtpa_stepper_hw_init_locked\(can_bitrate\)') {
    throw 'READ_POS must initialize only the CAN transport before issuing 31H.'
}
if ($readPosition -notmatch 'rtpa_mks_servo_can_read_position') {
    throw 'READ_POS must issue the 31H position query.'
}
foreach ($forbidden in @(
    'rtpa_stepper_prepare_motor_locked',
    'rtpa_stepper_linear_motion_preflight_locked',
    'rtpa_mks_servo_can_set_reply_mode',
    'rtpa_mks_servo_can_set_work_mode',
    'rtpa_mks_servo_can_set_sync_enable',
    'rtpa_mks_servo_can_enable',
    'rtpa_mks_servo_can_read_position_error'
)) {
    if ($readPosition -match [regex]::Escape($forbidden)) {
        throw "READ_POS must be non-mutating and must not call $forbidden."
    }
}

$expectedUm = [math]::Truncate(27436L * 10000L / 51200L)
if ($expectedUm -ne 5358) {
    throw "39H reference conversion mismatch: expected 5358 um, got $expectedUm"
}

if ($stepper -notmatch 'MSH_CMD_EXPORT\(mks_stallraw1,') {
    throw 'The raw read-only stall command must remain exported.'
}

Write-Output 'MKS read-only diagnostic static tests passed.'
