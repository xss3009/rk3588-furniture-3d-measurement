$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$mks = Get-Content -Raw -LiteralPath (Join-Path $root 'applications/rtpa_mks_servo_can.c')
$stepper = Get-Content -Raw -LiteralPath (Join-Path $root 'applications/rtpa_stepper.c')

function Get-Slice([string]$Text, [string]$Start, [string]$End) {
    $startIndex = $Text.LastIndexOf($Start)
    if ($startIndex -lt 0) { throw "missing start marker: $Start" }
    $endIndex = $Text.IndexOf($End, $startIndex + $Start.Length)
    if ($endIndex -lt 0) { throw "missing end marker: $End" }
    return $Text.Substring($startIndex, $endIndex - $startIndex)
}

$send = Get-Slice $mks 'static int rtpa_mks_send_checked_with_status' 'static int rtpa_mks_send_home_limit_checked'
if ($send -notmatch 'rtpa_mks_is_position_move_cmd[\s\S]{0,900}\*status_out\s*=\s*1U[\s\S]{0,300}position dispatch uncertain[\s\S]{0,200}return\s+RT_EOK') {
    throw 'Missing F4/F5 ACK must defer one accepted dispatch to position feedback.'
}
if ($send -match 'position dispatch uncertain[\s\S]{0,300}(recover_can|hard_reopen)') {
    throw 'Ambiguous F4/F5 ACK must not reset or reopen CAN.'
}

$move = Get-Slice $mks 'static int rtpa_mks_servo_can_move_internal' 'int rtpa_mks_servo_can_move('
if ($move -match 'ack_retry_offsets|RTPA_MKS_F5_ACK_RETRY_LIMIT|F5 ACK retry|F5 idempotent retry') {
    throw 'Low-level F5 dispatch must not replay target offsets.'
}
if ([regex]::Matches($move, 'rtpa_mks_send_checked_with_status\s*\(').Count -ne 1) {
    throw 'Each move API call must have exactly one low-level CAN dispatch site.'
}

$replyMode = Get-Slice $mks 'int rtpa_mks_servo_can_set_reply_mode_confirmed' 'int rtpa_mks_servo_can_set_reply_mode('
if ($replyMode -match 'rtpa_mks_hard_reopen_locked|rtpa_mks_recover_can_locked') {
    throw '8CH ACK retry must not reset or reopen the shared CAN controller.'
}

$prepare = Get-Slice $stepper 'static rt_uint32_t rtpa_stepper_prepare_motor_locked_ex' 'static rt_uint32_t rtpa_stepper_prepare_motor_locked'
$fast = $prepare.IndexOf('motor_id == RTPA_STEPPER_MOTOR_TURNTABLE')
$reply = $prepare.IndexOf('rtpa_stepper_set_reply_mode_locked')
if (($fast -lt 0) -or ($reply -lt 0) -or ($fast -gt $reply)) {
    throw 'Initialized turntable fast path must run before reply-mode dispatch.'
}
if ($prepare -notmatch 'motor_id\s*==\s*RTPA_STEPPER_MOTOR_TURNTABLE[\s\S]{0,420}motor->initialized[\s\S]{0,420}return\s+RTPA_STEPPER_RESULT_OK') {
    throw 'Initialized idle turntable must bypass repeated preparation.'
}

Write-Host 'Turntable single-dispatch static tests passed.'
