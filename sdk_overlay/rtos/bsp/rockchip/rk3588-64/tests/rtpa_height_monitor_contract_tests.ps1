$ErrorActionPreference = 'Stop'

$contractPath = Join-Path $PSScriptRoot 'rtpa_height_monitor_contract.ps1'
$monitorPath = Join-Path $PSScriptRoot 'rtpa_height_live_cycle_test.ps1'
$fixturePath = Join-Path $PSScriptRoot 'testdata\rtpa_height_monitor_idle_replay.json'

if (-not (Test-Path -LiteralPath $contractPath)) {
    throw 'Height telemetry contract module is missing.'
}

. $contractPath
$fixture = Get-Content -Raw -LiteralPath $fixturePath | ConvertFrom-Json
$states = @($fixture.valid_idle | ForEach-Object { ConvertTo-HeightTelemetry -Status $_ })
$validated = @(Test-HeightIdleSamples -Samples $states -MinimumSamples 3 -RequireZeroValid)
if ($validated.Count -ne 3) {
    throw 'Three complete consecutive idle samples must pass replay validation.'
}

foreach ($caseName in @('missing_can_error', 'string_can_error')) {
    $failed = $false
    try {
        ConvertTo-HeightTelemetry -Status $fixture.$caseName | Out-Null
    } catch {
        if ($_.Exception.Message -notlike 'telemetry_missing:*') {
            throw "Replay $caseName failed for the wrong reason: $($_.Exception.Message)"
        }
        $failed = $true
    }
    if (-not $failed) {
        throw "Replay $caseName must fail as telemetry_missing."
    }
}

$monitor = Get-Content -Raw -LiteralPath $monitorPath
foreach ($required in @(
    'Test-HeightIdleSamples',
    'telemetry_missing',
    'Invoke-SafeStop',
    "telemetry_state = 'telemetry_missing'",
    'safe_stop_issued = $true',
    'command_seq_before',
    'command_ack_before',
    'command_seq_after',
    'command_ack_after'
)) {
    if (-not $monitor.Contains($required)) {
        throw "Height monitor is missing contract behavior: $required"
    }
}

if ($monitor -match '\[int\]\s*\$height\.can_error_count|can_error_count\s*=\s*\[int\]\s*\$height') {
    throw 'Height monitor must not coerce a missing CAN error field into a numeric value.'
}

Write-Host 'Height telemetry contract idle replay tests passed.'
