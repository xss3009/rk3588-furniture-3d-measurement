$ErrorActionPreference = 'Stop'

. (Join-Path $PSScriptRoot 'rtpa_test_paths.ps1')
$bspDir = Resolve-RtpaBspRoot -StartPath $PSScriptRoot
$gimbalPath = Join-Path $bspDir 'applications\rtpa_gimbal.c'
$gimbal = Get-Content $gimbalPath -Raw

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

$parse = Get-FunctionSlice `
    $gimbal `
    'static int gimbal_parse_axis' `
    'static int gimbal_parse_raw_id' `
    'gimbal axis parser'

if ($parse -notmatch 'rt_strcmp\(text,\s*"pan"\)[\s\S]{0,180}RTPA_GIMBAL_AXIS_PAN') {
    throw 'The MSH axis parser must map pan explicitly to axis 0.'
}
if ($parse -notmatch 'rt_strcmp\(text,\s*"tilt"\)[\s\S]{0,180}RTPA_GIMBAL_AXIS_TILT') {
    throw 'The MSH axis parser must map tilt explicitly to axis 1.'
}
if ($parse -notmatch 'strtoul\(text,\s*&end,\s*0\)') {
    throw 'Numeric axis parsing must retain an end pointer.'
}
if ($parse -notmatch 'end\s*==\s*text') {
    throw 'A non-numeric token must never silently parse as axis 0.'
}
if ($parse -notmatch '\*end\s*!=\s*''\\0''') {
    throw 'Numeric axis parsing must reject trailing characters.'
}

Write-Host 'Gimbal MSH axis parser static tests passed.'
