$ErrorActionPreference = 'Stop'

. (Join-Path $PSScriptRoot 'rtpa_test_paths.ps1')
$bspDir = Resolve-RtpaBspRoot -StartPath $PSScriptRoot
$source = Get-Content -Raw -LiteralPath (Join-Path $bspDir 'applications\rtpa_mks_servo_can.c')
$functionStart = $source.IndexOf('static int rtpa_mks_send_home_limit_checked(')
$functionEnd = $source.IndexOf('int rtpa_mks_servo_can_init(', $functionStart)
if ($functionStart -lt 0 -or $functionEnd -lt 0) {
    throw 'home-limit checked helper markers are missing.'
}
$function = $source.Substring($functionStart, $functionEnd - $functionStart)

function Require-Text([string]$text, [string]$pattern, [string]$message) {
    if ($text -notmatch $pattern) {
        throw $message
    }
}

Require-Text $function `
    'rtpa_mks_verify_home_limit_readback_locked\s*\(\s*node_id[\s\S]*?payload[\s\S]*?status_out\s*\)' `
    'The 0x94 helper must pre-read persisted parameters before writing.'
Require-Text $function `
    'if\s*\(\s*ret\s*==\s*RT_EOK\s*\)[\s\S]*?persisted 0x94 already matches; skip write[\s\S]*?return\s+RT_EOK' `
    'A matching persisted 0x94 configuration must skip the duplicate write.'
Require-Text $function `
    'rtpa_mks_drain_rx_locked\s*\(\s*\)[\s\S]*?rtpa_mks_send_checked' `
    'A mismatched or unavailable pre-read must continue through the existing write path.'
Require-Text $function `
    'rtpa_mks_verify_home_limit_readback_locked\s*\(\s*node_id[\s\S]*?payload[\s\S]*?status_out\s*\)[\s\S]*?rtpa_mks_drain_rx_locked' `
    'The pre-read must occur before the write-path RX drain.'

Write-Host 'Home-limit persisted pre-read static tests passed.'
