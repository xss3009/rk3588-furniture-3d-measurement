$ErrorActionPreference = 'Stop'

$scriptPath = Join-Path $PSScriptRoot 'rtpa_height_live_cycle_test.ps1'
$source = Get-Content -Raw -LiteralPath $scriptPath
$tokens = $null
$parseErrors = $null
[void][System.Management.Automation.Language.Parser]::ParseFile(
    $scriptPath,
    [ref]$tokens,
    [ref]$parseErrors
)
if ($parseErrors.Count -ne 0) {
    throw "Height live-cycle script has PowerShell parse errors: $($parseErrors -join '; ')"
}

function Require-Pattern([string]$Pattern, [string]$Message) {
    if ($source -notmatch $Pattern) {
        throw $Message
    }
}

function Reject-Pattern([string]$Pattern, [string]$Message) {
    if ($source -match $Pattern) {
        throw $Message
    }
}

function Get-FunctionBlock([string]$Name) {
    $match = [regex]::Match(
        $source,
        "(?ms)^function\s+$([regex]::Escape($Name))\s*\{.*?(?=^function\s+|\z)"
    )
    if (-not $match.Success) {
        throw "Missing function: $Name"
    }
    return $match.Value
}

$logger = Get-FunctionBlock 'Write-TestLog'
if (($logger -match 'Tee-Object') -and ($logger -notmatch 'Out-Null')) {
    throw 'Logging must not leak strings into function return pipelines used for stop verification.'
}
$heightState = Get-FunctionBlock 'Get-HeightState'
foreach ($required in @(
    'ExpectedBootCount',
    'ExpectedCanErrorCount',
    'LastHeartbeat',
    'telemetry_stale',
    'boot_changed',
    'can_error_count_changed'
)) {
    if (-not $heightState.Contains($required)) {
        throw "Cross-operation telemetry guard is missing: $required"
    }
}

Require-Pattern `
    '\[ValidateSet\(''Range'',\s*''Home''\)\]\s*\[string\]\$TestMode\s*=\s*''Range''' `
    'The hardware script must distinguish Range and Home, with Range as the safe default.'
foreach ($target in @('0(?:\.0)?', '25(?:\.0)?', '50(?:\.0)?', '100(?:\.0)?',
                      '200(?:\.0)?', '300(?:\.0)?', '375(?:\.0)?', '399(?:\.0)?')) {
    Require-Pattern $target "Default range matrix is missing target $target mm."
}
Require-Pattern `
    '\$HomeStartMm\s*=\s*@\(25(?:\.0)?,\s*200(?:\.0)?,\s*375(?:\.0)?\)' `
    'HOME mode must distinguish low, middle, and high starting positions.'

$safeStop = Get-FunctionBlock 'Invoke-SafeStopAndVerify'
foreach ($required in @(
    'stop all',
    'Invoke-RemoteStepperStatus',
    'last_seq',
    'last_ack',
    'motors[1]',
    'is_moving',
    'homing',
    'verified'
)) {
    if (-not $safeStop.Contains($required)) {
        throw "Safe stop must issue and verify stop evidence: $required"
    }
}
$rawStatus = Get-FunctionBlock 'Invoke-RemoteStepperStatus'
if (-not $rawStatus.Contains('status --json')) {
    throw 'Stop verification probe must use the read-only raw stepper JSON status command.'
}

$fail = Get-FunctionBlock 'Stop-HeightTest'
foreach ($required in @('Invoke-SafeStopAndVerify', 'safe_stop_ok', 'throw')) {
    if (-not $fail.Contains($required)) {
        throw "Failure path must stop, record verification, and throw: $required"
    }
}

$nextSeq = Get-FunctionBlock 'Get-NextCommandSeq'
if (($nextSeq -notmatch '0xFFFFFFFF') -or ($nextSeq -notmatch 'return\s+1')) {
    throw 'Expected command seq must implement uint32 wrap while skipping zero.'
}

$accepted = Get-FunctionBlock 'Assert-DispatchAccepted'
foreach ($required in @('response.ok', 'results.height', 'result.ok', 'busy', 'skipped', 'blocked', 'target')) {
    if (-not $accepted.Contains($required)) {
        throw "Dispatch acceptance gate is missing: $required"
    }
}

$wait = Get-FunctionBlock 'Wait-HeightOperation'
foreach ($required in @(
    'telemetry_missing',
    'telemetry_stale',
    'boot_changed',
    'can_error_count_changed',
    'axis_fault',
    'operation_timeout',
    'expectedSeq',
    'command_ack',
    'freshHeartbeat',
    'newPositionSamples',
    'direction',
    'reportedTargetMatches',
    'stableSamples',
    'last_result',
    'last_error',
    'mks_status'
)) {
    if (-not $wait.Contains($required)) {
        throw "Strict operation monitor is missing: $required"
    }
}
if ($wait -notmatch 'newPositionSamples\s+-ge\s+3') {
    throw 'PASS must require at least three distinct post-dispatch position samples.'
}
if ($wait -notmatch 'stableSamples\s+-ge\s+3') {
    throw 'PASS must require three consecutive in-tolerance fresh samples.'
}

foreach ($function in @('Get-RangeRoute', 'Invoke-HeightTarget', 'Invoke-HeightHome')) {
    [void](Get-FunctionBlock $function)
}
Require-Pattern `
    'if\s*\(\$TestMode\s+-eq\s+''Home''\)' `
    'Main execution must have an explicit HOME branch.'
Require-Pattern `
    "-TestKind\s+'range'" `
    'Range evidence records must be distinguishable from HOME records.'
Require-Pattern `
    "-TestKind\s+'home'" `
    'HOME evidence records must be distinguishable from range records.'

Reject-Pattern `
    '\$stableSamples\s+-lt\s+2' `
    'Two stable samples are insufficient for hardware acceptance.'
Reject-Pattern `
    '(?ms)\$passed\s*=\s*\(\s*\$telemetryState.*?\$positionError\s+-le\s+\$ToleranceMm\s*\)' `
    'The legacy final-position-only PASS predicate must not remain.'

Write-Host 'Height live-cycle strict acceptance static tests passed.'
