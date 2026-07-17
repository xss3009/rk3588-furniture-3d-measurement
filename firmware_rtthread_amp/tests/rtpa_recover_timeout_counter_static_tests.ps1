$ErrorActionPreference = 'Stop'

$bspDir = Resolve-Path (Join-Path $PSScriptRoot '..')
$stepperPath = Join-Path $bspDir 'applications\rtpa_stepper.c'
$stepper = Get-Content -Raw -LiteralPath $stepperPath

function Get-Slice([string]$Text, [string]$Start, [string]$End, [string]$Description) {
    $startIndex = $Text.LastIndexOf($Start)
    if ($startIndex -lt 0) { throw "$Description start marker is missing." }
    $endIndex = $Text.IndexOf($End, $startIndex + $Start.Length)
    if ($endIndex -lt 0) { throw "$Description end marker is missing." }
    return $Text.Substring($startIndex, $endIndex - $startIndex)
}

$recover = Get-Slice $stepper 'static rt_bool_t rtpa_stepper_recover_driver_locked' 'static rt_uint32_t rtpa_stepper_probe_driver_error_locked' 'driver recovery helper'
$readIndex = $recover.IndexOf('rtpa_mks_servo_can_read_stall_status')
$fallbackIndex = $recover.IndexOf('rtpa_stepper_position_probe_fallback_locked', $readIndex)
if (($readIndex -lt 0) -or ($fallbackIndex -lt 0)) {
    throw 'Recover read-stall/fallback sequence is missing.'
}
$beforeFallback = $recover.Substring($readIndex, $fallbackIndex - $readIndex)
if ($beforeFallback -match 'can_error_count\+\+') {
    throw 'Recoverable stall-read timeout must not increment the persistent CAN error counter before fallback evidence is known.'
}
if ($recover -notmatch 'stall_read_ret\s*!=\s*-RT_ETIMEOUT[\s\S]{0,220}can_error_count\+\+') {
    throw 'Recovered non-timeout stall protocol errors must still increment the persistent CAN error counter.'
}
if ($recover -notmatch '!rtpa_stepper_position_probe_fallback_locked[\s\S]{0,260}can_error_count\+\+') {
    throw 'A stall read with no reliable position fallback must increment the persistent CAN error counter.'
}
if ($recover -notmatch 'stall_read_ret\s*!=\s*-RT_ETIMEOUT[\s\S]{0,500}else\s*\{[\s\S]{0,300}CAN error count unchanged') {
    throw 'Recovered stall-read timeout must leave an explicit unchanged-counter diagnostic.'
}

function Get-RecoveredErrorDelta([int]$ReadRet, [bool]$FallbackOk) {
    if (-not $FallbackOk) { return 1 }
    if ($ReadRet -ne -2) { return 1 }
    return 0
}

if ((Get-RecoveredErrorDelta -ReadRet -2 -FallbackOk $true) -ne 0) {
    throw 'ETIMEOUT plus reliable fallback must not pollute can_error_count.'
}
if ((Get-RecoveredErrorDelta -ReadRet -3 -FallbackOk $true) -ne 1) {
    throw 'Recovered non-timeout protocol errors must count.'
}
if ((Get-RecoveredErrorDelta -ReadRet -2 -FallbackOk $false) -ne 1) {
    throw 'ETIMEOUT without replacement evidence must count.'
}

Write-Host 'Recoverable stall-timeout CAN counter tests passed.'
