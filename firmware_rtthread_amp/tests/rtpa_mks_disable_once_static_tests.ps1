$ErrorActionPreference = 'Stop'

. (Join-Path $PSScriptRoot 'rtpa_test_paths.ps1')
$bspDir = Resolve-RtpaBspRoot -StartPath $PSScriptRoot
$stepperPath = Join-Path $bspDir 'applications\rtpa_stepper.c'
$mksPath = Join-Path $bspDir 'applications\rtpa_mks_servo_can.c'
$mksHeaderPath = Join-Path $bspDir 'applications\rtpa_mks_servo_can.h'
$stepper = Get-Content -Raw -LiteralPath $stepperPath
$mks = Get-Content -Raw -LiteralPath $mksPath
$mksHeader = Get-Content -Raw -LiteralPath $mksHeaderPath

if ($mksHeader -notmatch 'rtpa_mks_servo_can_disable_once') {
    throw 'MKS header must expose the node2 single-attempt disable operation.'
}

$strictStart = $mks.IndexOf('static int rtpa_mks_servo_can_set_enable_once')
$strictEnd = $mks.IndexOf('int rtpa_mks_servo_can_disable_once', $strictStart)
if (($strictStart -lt 0) -or ($strictEnd -lt 0)) {
    throw 'Shared node2 single-attempt F3 implementation is missing.'
}
$strictF3 = $mks.Substring($strictStart, $strictEnd - $strictStart)
foreach ($required in @(
    'cfg->node_id != 2U',
    'payload[0] = RTPA_MKS_CMD_ENABLE',
    'payload[1] = enable ? 0x01U : 0x00U',
    'rtpa_mks_send_checked_once_locked',
    'rtpa_mks_read_frame',
    'rxmsg.len != 3U',
    'rxmsg.data[0] != RTPA_MKS_CMD_ENABLE',
    'rxmsg.data[1] != 1U',
    'rxmsg.data[2] != 0xF6U',
    'rtpa_mks_checksum'
)) {
    if (-not $strictF3.Contains($required)) {
        throw "Shared node2 single-attempt F3 is missing: $required"
    }
}
if (([regex]::Matches($strictF3, 'payload\[0\]\s*=\s*RTPA_MKS_CMD_ENABLE')).Count -ne 1 -or
    ([regex]::Matches($strictF3, 'rtpa_mks_send_checked_once_locked\s*\(')).Count -ne 1) {
    throw 'Shared node2 single-attempt F3 helper must prepare and send exactly one F3H command.'
}
if ($strictF3 -match 'rtpa_mks_send_checked\s*\(|rtpa_mks_send_checked_with_status|rtpa_mks_write_frame|rtpa_mks_recover_can_locked|rtpa_mks_servo_can_(enable|move|home|reboot)\s*\(|for\s*\(|while\s*\(') {
    throw 'Shared node2 single-attempt F3 helper must not retry, recover CAN, loop, move, home, or reboot.'
}
$disableStart = $mks.IndexOf('int rtpa_mks_servo_can_disable_once')
$disableEnd = $mks.IndexOf('int rtpa_mks_servo_can_enable_once', $disableStart)
if (($disableStart -lt 0) -or ($disableEnd -lt 0)) {
    throw 'Node2 single-attempt disable wrapper is missing.'
}
$disable = $mks.Substring($disableStart, $disableEnd - $disableStart)
if ($disable -notmatch 'rtpa_mks_servo_can_set_enable_once\(cfg,\s*RT_FALSE,\s*"disable-once-ack"\)') {
    throw 'Node2 single-attempt disable must reuse the strict F3 helper with value 00.'
}

$commandStart = $stepper.IndexOf('static int mks_dis1')
$commandEnd = $stepper.IndexOf('static int mks_stop', $commandStart)
if (($commandStart -lt 0) -or ($commandEnd -lt 0)) {
    throw 'mks_dis1 command block is missing.'
}
$command = $stepper.Substring($commandStart, $commandEnd - $commandStart)
foreach ($required in @(
    'rtpa_motion_external_motion_allowed',
    'rtpa_stepper_lock',
    'axis->moving',
    'axis->homing',
    'axis->recovering',
    'rtpa_mks_servo_can_read_run_status',
    'run_status != RTPA_MKS_RUN_STATUS_STOPPED',
    'rtpa_mks_servo_can_disable_once',
    'rt_uint8_t post_enabled_status = 1U',
    'int post_enabled_ret = -RT_ERROR',
    'if (disable_ret == RT_EOK)',
    'axis->enabled = RT_FALSE',
    'rtpa_mks_servo_can_read_enable_status',
    'post-confirm unavailable',
    'post_enabled_status != 0U',
    'axis->enabled = RT_TRUE'
)) {
    if (-not $command.Contains($required)) {
        throw "mks_dis1 is missing its fail-closed gate/action: $required"
    }
}
$runRead = $command.IndexOf('rtpa_mks_servo_can_read_run_status')
$dispatch = $command.IndexOf('rtpa_mks_servo_can_disable_once')
$enableRead = $command.IndexOf('rtpa_mks_servo_can_read_enable_status')
if (($runRead -lt 0) -or ($dispatch -lt 0) -or ($enableRead -lt 0) -or
    ($runRead -gt $dispatch) -or ($dispatch -gt $enableRead)) {
    throw 'mks_dis1 must verify F1H stopped, dispatch F3H once, then read 3AH.'
}
$preDispatch = $command.Substring(0, $dispatch)
if ($preDispatch -match 'read_enable_status|axis->enabled') {
    throw 'mks_dis1 must not require pre-disable 3AH evidence or software enabled state.'
}
if (([regex]::Matches($command, 'rtpa_mks_servo_can_read_enable_status')).Count -ne 1) {
    throw 'mks_dis1 must issue at most one 3AH read, only after the F3H ACK.'
}
if (([regex]::Matches($command, 'rtpa_mks_servo_can_disable_once')).Count -ne 1) {
    throw 'mks_dis1 must dispatch the single-attempt disable exactly once.'
}
if ($command -match 'mks_enable_axis|rtpa_mks_servo_can_enable\s*\(|rtpa_stepper_prepare_motor|rtpa_mks_servo_can_(move|home|reboot)\s*\(|mks_clear_stall|mks_force_clear') {
    throw 'mks_dis1 must not enter generic enable, prepare, clear, move, home, or reboot paths.'
}
if ($stepper -match 'RTPA_MKS_DISABLE_ONCE_PREFLIGHT_SETTLE_MS') {
    throw 'The obsolete pre-disable 3AH settle gate must be removed.'
}
if ($stepper -notmatch 'MSH_CMD_EXPORT\(mks_dis1,\s*disable MKS node2 linear once with strict ACK\)') {
    throw 'MSH must export mks_dis1 as the strict single-attempt node2 disable command.'
}

Write-Host 'MKS node2 single-attempt disable static tests passed.'
