$ErrorActionPreference = "Stop"

$source = Get-Content -Raw (Join-Path $PSScriptRoot "..\applications\rtpa_mks_servo_can.c")

if ($source -notmatch '#define RTPA_MKS_READ_TIMEOUT_REOPEN_LIMIT\s+2U') {
    throw "CAN position timeout hard-reopen threshold must be two consecutive reads"
}
if ($source -notmatch 'static rt_err_t rtpa_mks_hard_reopen_locked') {
    throw "missing locked CAN close/open recovery helper"
}
if ($source -notmatch 'rt_device_close\(g_can_dev\)') {
    throw "CAN recovery must close the RT-Thread CAN device"
}
if ($source -notmatch 'rt_device_open\(g_can_dev, RT_DEVICE_FLAG_INT_RX \| RT_DEVICE_FLAG_INT_TX\)') {
    throw "CAN recovery must recreate interrupt RX/TX FIFOs"
}

$readStart = $source.IndexOf('int rtpa_mks_servo_can_read_position(')
$readEnd = $source.IndexOf('int rtpa_mks_servo_can_read_version(', $readStart)
if ($readStart -lt 0 -or $readEnd -le $readStart) {
    throw "cannot locate read_position implementation"
}
$readFn = $source.Substring($readStart, $readEnd - $readStart)
if ($readFn -notmatch 'g_read_position_timeout_streak\+\+') {
    throw "read_position must count consecutive receive timeouts"
}
if ($readFn -notmatch 'rtpa_mks_hard_reopen_locked\(g_can_bitrate, "read-pos-timeout"\)') {
    throw "read_position must hard-reopen CAN after repeated timeouts"
}
if ($readFn -notmatch 'g_read_position_timeout_streak = 0U;') {
    throw "successful position feedback must clear the timeout streak"
}
if ($readFn -match 'actual_position_counts\s*=\s*.*target') {
    throw "position recovery must never copy a software target into actual feedback"
}

Write-Output "CAN RX hard-reopen static tests passed."
