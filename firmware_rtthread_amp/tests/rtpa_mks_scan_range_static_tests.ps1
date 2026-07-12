$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$source = Get-Content -Raw -LiteralPath (Join-Path $root 'applications/rtpa_stepper.c')

if ($source -notmatch 'mks_scan_parse_args[\s\S]*argc[\s\S]*start_id[\s\S]*end_id[\s\S]*timeout_ms') {
    throw 'MKS scan command must parse an optional start ID, end ID and timeout.'
}
if ($source -notmatch '\*start_id\s*>\s*\*end_id') {
    throw 'MKS scan command must reject a reversed ID range.'
}
if ($source -notmatch '\*timeout_ms\s*<\s*10U[\s\S]*\*timeout_ms\s*>\s*500U') {
    throw 'MKS scan timeout must remain inside 10..500 ms per ID.'
}
if ($source -notmatch 'rtpa_mks_servo_can_scan\(RTPA_MKS_DEFAULT_BITRATE,\s*start_id,\s*end_id,\s*RT_FALSE,\s*timeout_ms\)') {
    throw 'mks_scan500 must pass the validated range to the CAN scanner.'
}
if ($source -notmatch 'usage: mks_scan500 \[START_ID END_ID \[TIMEOUT_MS\]\]') {
    throw 'mks_scan500 must print its parameterized usage on invalid input.'
}

Write-Host 'MKS parameterized scan static tests passed.'
