$ErrorActionPreference = 'Stop'

$root = Resolve-Path (Join-Path $PSScriptRoot '..\..\..\..')
$stepperPath = Join-Path $root 'bsp\rockchip\rk3588-64\applications\rtpa_stepper.c'
$testPath = Join-Path $PSScriptRoot 'rtpa_home_protocol_transition_test.c'
$stepper = Get-Content -Raw -LiteralPath $stepperPath

function Get-Slice([string]$text, [string]$startMarker, [string]$endMarker) {
    $start = $text.LastIndexOf($startMarker)
    if ($start -lt 0) { throw "Missing start marker: $startMarker" }
    $end = $text.IndexOf($endMarker, $start + $startMarker.Length)
    if ($end -lt 0) { throw "Missing end marker: $endMarker" }
    return $text.Substring($start, $end - $start)
}

$homeCommand = Get-Slice $stepper 'static rt_uint32_t rtpa_stepper_home_locked' 'static rt_uint32_t rtpa_stepper_set_zero_locked'
$protocol = Get-Slice $stepper 'static rt_bool_t rtpa_stepper_linear_home_protocol_update_locked' 'static rt_bool_t rtpa_stepper_linear_home_run_status_update_locked'

foreach ($field in @(
    'home_precommand_limit_status_valid',
    'home_precommand_limit_status',
    'home_stale_limit_grace_deadline',
    'home_stale_limit_grace_expired_logged'
)) {
    if ($stepper -notmatch "\b$field\b") {
        throw "HOME stale-status correlation state is missing $field."
    }
}

if ($stepper -notmatch '#define\s+RTPA_MKS_HOME_STALE_STATUS_GRACE_MS\s+\d+U') {
    throw 'HOME stale 3BH=2 handling must define a bounded grace window.'
}

$baselineRead = $homeCommand.IndexOf('rtpa_mks_servo_can_read_home_status')
$homeDispatch = $homeCommand.IndexOf('rtpa_mks_servo_can_home_once')
if (($baselineRead -lt 0) -or ($homeDispatch -le $baselineRead)) {
    throw 'Mechanical HOME must snapshot 3BH before the single 91H dispatch.'
}
if ($homeCommand -notmatch 'home_precommand_limit_status\s*=\s*precommand_limit_status') {
    throw 'The pre-command 3BH limit status must be retained for correlation.'
}
if ($homeCommand -notmatch 'home_stale_limit_grace_deadline\s*=\s*motor->start_tick\s*\+') {
    throw 'An accepted 91H command must start the bounded stale-status grace window.'
}

if ($protocol -notmatch 'rtpa_home_limit_transition\(\s*motor->home_seen_limit_in_progress') {
    throw 'The live 3BH path must use the command-correlated transition classifier.'
}
if ($protocol -notmatch 'RTPA_HOME_LIMIT_FAILURE[\s\S]*home_reported_failure\s*=\s*RT_TRUE') {
    throw 'Only a classified current-cycle 0-to-2 transition may report 3BH failure.'
}
if ($protocol -match 'if\s*\(limit_status\s*==\s*2U\)\s*\{\s*motor->home_reported_failure\s*=\s*RT_TRUE') {
    throw 'An uncorrelated 3BH=2 must not immediately abort HOME.'
}
if ($protocol -notmatch 'stale pre-command 3BH=2 unchanged') {
    throw 'Stale 3BH=2 must be logged as unconfirmed rather than failure.'
}
if ($protocol -notmatch 'stale 3BH grace expired; await correlated 91H or 3BH transition until timeout') {
    throw 'Grace expiry must remain unconfirmed until the bounded HOME timeout.'
}
if ($protocol -notmatch 'event_status\s*==\s*0U[\s\S]*home_reported_failure\s*=\s*RT_TRUE') {
    throw 'A command-correlated active 91H status=0 must remain authoritative failure.'
}

$resolvedTestPath = (Resolve-Path -LiteralPath $testPath).ProviderPath
$uncPrefix = '\\wsl.localhost\Ubuntu-20.04'
if ($resolvedTestPath.StartsWith($uncPrefix, [System.StringComparison]::OrdinalIgnoreCase)) {
    $linuxTestPath = $resolvedTestPath.Substring($uncPrefix.Length).Replace('\', '/')
} else {
    $linuxTestPath = (& wsl.exe -d Ubuntu-20.04 -- wslpath -u -- $resolvedTestPath).Trim()
}
if (-not $linuxTestPath) { throw 'Could not resolve the transition test path in WSL.' }
$linuxBinary = "/tmp/rtpa_home_protocol_transition_test_$PID"

& wsl.exe -d Ubuntu-20.04 -- gcc -std=c99 -Wall -Wextra -Werror $linuxTestPath -o $linuxBinary
if ($LASTEXITCODE -ne 0) { throw 'Failed to compile HOME transition test.' }
& wsl.exe -d Ubuntu-20.04 -- $linuxBinary
if ($LASTEXITCODE -ne 0) { throw 'HOME transition test failed.' }

Write-Host 'HOME stale-status correlation tests passed.'
