param(
    [string]$BaseUrl = 'http://192.168.3.156:8088',
    [string]$OutputDir = '',
    [ValidateSet('Range', 'Home')]
    [string]$TestMode = 'Range',
    [int]$Rounds = 3,
    [double[]]$RangeTargetsMm = @(0, 25, 50, 100, 200, 300, 375, 399),
    [double[]]$HomeStartMm = @(25, 200, 375),
    [double]$ToleranceMm = 0.1,
    [int]$MoveTimeoutSec = 35,
    [int]$PollIntervalMs = 100,
    [int]$TelemetryStaleTimeoutMs = 2000,
    [int]$StopVerifyTimeoutSec = 8,
    [int]$PreflightSamples = 3,
    [int]$PreflightIntervalMs = 600,
    [string]$SshUser = 'cat',
    [string]$RemoteStepperCli = '/home/cat/rtpa_dashboard/tools/rtpa_stepper_cli'
)

$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'
. (Join-Path $PSScriptRoot 'rtpa_height_monitor_contract.ps1')

if ($Rounds -lt 1) { throw 'Rounds must be at least 1.' }
if ($ToleranceMm -le 0.0) { throw 'ToleranceMm must be positive.' }
if ($PollIntervalMs -lt 20) { throw 'PollIntervalMs must be at least 20 ms.' }
if ($TelemetryStaleTimeoutMs -le $PollIntervalMs) {
    throw 'TelemetryStaleTimeoutMs must be greater than PollIntervalMs.'
}
if (-not $OutputDir) {
    $OutputDir = Join-Path $PSScriptRoot 'height_live_results'
}
New-Item -ItemType Directory -Path $OutputDir -Force | Out-Null

$stamp = Get-Date -Format 'yyyyMMdd_HHmmss'
$prefix = "height_live_$($TestMode.ToLowerInvariant())_$stamp"
$csvPath = Join-Path $OutputDir "$prefix.csv"
$jsonPath = Join-Path $OutputDir "$prefix.json"
$logPath = Join-Path $OutputDir "$prefix.log"
$mshPath = Join-Path $OutputDir "${prefix}_msh.log"
$records = [System.Collections.Generic.List[object]]::new()
$script:SafeStopPerformed = $false
$script:ExpectedBootCount = $null
$script:ExpectedCanErrorCount = $null
$script:LastHeartbeat = $null
$script:LastHeartbeatChangedAt = Get-Date

function Write-TestLog {
    param([string]$Message)

    $line = '{0} {1}' -f (Get-Date -Format 'yyyy-MM-dd HH:mm:ss.fff'), $Message
    Add-Content -LiteralPath $logPath -Value $line
    Write-Host $line
}

function Get-BoardStatus {
    Invoke-RestMethod -Uri "$BaseUrl/api/status" -TimeoutSec 8
}

function Get-HeightState {
    $status = Get-BoardStatus
    $telemetry = ConvertTo-HeightTelemetry -Status $status
    $now = Get-Date

    if ($null -eq $script:ExpectedBootCount) {
        $script:ExpectedBootCount = [int64]$telemetry.boot_count
    } elseif ([int64]$telemetry.boot_count -ne [int64]$script:ExpectedBootCount) {
        throw "boot_changed: expected=$($script:ExpectedBootCount) actual=$($telemetry.boot_count)"
    }
    if ($null -eq $script:ExpectedCanErrorCount) {
        $script:ExpectedCanErrorCount = [int64]$telemetry.can_error_count
    } elseif ([int64]$telemetry.can_error_count -ne [int64]$script:ExpectedCanErrorCount) {
        throw (
            "can_error_count_changed: expected=$($script:ExpectedCanErrorCount) " +
            "actual=$($telemetry.can_error_count)"
        )
    }
    if ($null -eq $script:LastHeartbeat) {
        $script:LastHeartbeat = [int64]$telemetry.heartbeat
        $script:LastHeartbeatChangedAt = $now
    } elseif ([int64]$telemetry.heartbeat -lt [int64]$script:LastHeartbeat) {
        throw "telemetry_stale: heartbeat regressed from $($script:LastHeartbeat) to $($telemetry.heartbeat)"
    } elseif ([int64]$telemetry.heartbeat -eq [int64]$script:LastHeartbeat) {
        if (($now - $script:LastHeartbeatChangedAt).TotalMilliseconds -ge $TelemetryStaleTimeoutMs) {
            throw "telemetry_stale: heartbeat=$($telemetry.heartbeat) did not advance"
        }
    } else {
        $script:LastHeartbeat = [int64]$telemetry.heartbeat
        $script:LastHeartbeatChangedAt = $now
    }
    return $telemetry
}

function Invoke-RemoteStepperStatus {
    $boardHost = ([uri]$BaseUrl).Host
    $remote = "$SshUser@$boardHost"
    $output = @(& ssh `
        -o BatchMode=yes `
        -o ConnectTimeout=5 `
        $remote `
        "sudo -n $RemoteStepperCli status --json" 2>&1)
    $exitCode = $LASTEXITCODE
    if ($exitCode -ne 0) {
        return [pscustomobject]@{
            ok = $false
            exit_code = $exitCode
            output = ($output -join "`n")
            status = $null
        }
    }

    $jsonLine = @($output | Where-Object { $_.TrimStart().StartsWith('{') } | Select-Object -Last 1)
    if ($jsonLine.Count -ne 1) {
        return [pscustomobject]@{
            ok = $false
            exit_code = $exitCode
            output = ($output -join "`n")
            status = $null
        }
    }
    try {
        $status = $jsonLine[0] | ConvertFrom-Json
    } catch {
        return [pscustomobject]@{
            ok = $false
            exit_code = $exitCode
            output = ($output -join "`n")
            status = $null
        }
    }
    return [pscustomobject]@{
        ok = $true
        exit_code = $exitCode
        output = ($output -join "`n")
        status = $status
    }
}

function Invoke-SafeStopAndVerify {
    param([string]$Reason)

    $boardHost = ([uri]$BaseUrl).Host
    $remote = "$SshUser@$boardHost"
    $stopOutput = @(& ssh `
        -o BatchMode=yes `
        -o ConnectTimeout=5 `
        $remote `
        "sudo -n $RemoteStepperCli stop all" 2>&1)
    $stopExitCode = $LASTEXITCODE
    $deadline = (Get-Date).AddSeconds($StopVerifyTimeoutSec)
    $verified = $false
    $verificationError = 'status verification was not completed'
    $lastStatusOutput = ''

    do {
        $probe = Invoke-RemoteStepperStatus
        $lastStatusOutput = [string]$probe.output
        if ($probe.ok -and ($null -ne $probe.status)) {
            $motors = @($probe.status.motors)
            if ($motors.Count -gt 1) {
                $height = $motors[1]
                $seqStopped = ([int64]$probe.status.last_seq -eq [int64]$probe.status.last_ack)
                $axisStopped = ([int]$height.is_moving -eq 0) -and ([int]$height.homing -eq 0)
                if ($seqStopped -and $axisStopped) {
                    $verified = $true
                    $verificationError = ''
                    break
                }
                $verificationError = (
                    "raw status not stopped: last_seq=$($probe.status.last_seq) " +
                    "last_ack=$($probe.status.last_ack) is_moving=$($height.is_moving) homing=$($height.homing)"
                )
            } else {
                $verificationError = 'raw status did not contain motors[1]'
            }
        } else {
            $verificationError = "raw status failed: $lastStatusOutput"
        }
        Start-Sleep -Milliseconds 200
    } while ((Get-Date) -lt $deadline)

    $result = [pscustomobject]@{
        ok = ($stopExitCode -eq 0) -and $verified
        stop_ok = ($stopExitCode -eq 0)
        verified = $verified
        exit_code = $stopExitCode
        output = ($stopOutput -join "`n")
        status_output = $lastStatusOutput
        verification_error = $verificationError
    }
    Write-TestLog (
        "safe_stop reason=$Reason stop_exit=$stopExitCode verified=$verified " +
        "error=$verificationError output=$($result.output -replace "`r?`n", ' | ')"
    )
    return $result
}

function Write-EvidenceRecord {
    param(
        [string]$TestKind,
        [string]$CaseName,
        [int]$Round,
        [double]$TargetMm,
        [object]$Before,
        [object]$Last,
        [object]$Response,
        [int64]$ExpectedSeq,
        [int]$FreshSamples,
        [int]$NewPositionSamples,
        [int]$StableSamples,
        [bool]$Passed,
        [string]$TelemetryState = 'ok',
        [string]$FailureReason = '',
        [object]$SafeStop = $null,
        [long]$DurationMs = 0
    )

    $record = [pscustomobject]@{
        timestamp = Get-Date -Format 'yyyy-MM-dd HH:mm:ss.fff'
        test_kind = $TestKind
        case = $CaseName
        round = $Round
        commanded_target_mm = $TargetMm
        start_actual_mm = if ($null -ne $Before) { $Before.actual } else { $null }
        final_reported_target_mm = if ($null -ne $Last) { $Last.target } else { $null }
        final_actual_mm = if ($null -ne $Last) { $Last.actual } else { $null }
        final_error_mm = if ($null -ne $Last) { $Last.actual - $TargetMm } else { $null }
        command_seq_before = if ($null -ne $Before) { $Before.command_seq } else { $null }
        command_ack_before = if ($null -ne $Before) { $Before.command_ack } else { $null }
        expected_seq = $ExpectedSeq
        command_seq_after = if ($null -ne $Last) { $Last.command_seq } else { $null }
        command_ack_after = if ($null -ne $Last) { $Last.command_ack } else { $null }
        heartbeat_before = if ($null -ne $Before) { $Before.heartbeat } else { $null }
        heartbeat_after = if ($null -ne $Last) { $Last.heartbeat } else { $null }
        boot_count = if ($null -ne $Last) { $Last.boot_count } elseif ($null -ne $Before) { $Before.boot_count } else { $null }
        fresh_samples = $FreshSamples
        new_position_samples = $NewPositionSamples
        stable_samples = $StableSamples
        moving = if ($null -ne $Last) { $Last.moving } else { $null }
        homing = if ($null -ne $Last) { $Last.homing } else { $null }
        fault = if ($null -ne $Last) { $Last.fault } else { $null }
        zero_valid = if ($null -ne $Last) { $Last.zero_valid } else { $null }
        last_result = if ($null -ne $Last) { $Last.last_result } else { $null }
        last_error = if ($null -ne $Last) { $Last.last_error } else { $null }
        mks_status = if ($null -ne $Last) { $Last.mks_status } else { $null }
        can_error_before = if ($null -ne $Before) { $Before.can_error_count } else { $null }
        can_error_after = if ($null -ne $Last) { $Last.can_error_count } else { $null }
        response_ok = if ($null -ne $Response) { [bool]$Response.ok } else { $false }
        response_state = if ($null -ne $Response) { [string]$Response.state } else { '' }
        duration_ms = $DurationMs
        telemetry_state = $TelemetryState
        safe_stop_issued = ($null -ne $SafeStop)
        safe_stop_ok = if ($null -ne $SafeStop) { [bool]$SafeStop.ok } else { $null }
        failure_reason = $FailureReason
        passed = $Passed
    }
    $records.Add($record)
    $record | Export-Csv -LiteralPath $csvPath -NoTypeInformation -Append
    return $record
}

function Stop-HeightTest {
    param(
        [string]$Reason,
        [string]$TestKind = 'infrastructure',
        [string]$CaseName = 'failure',
        [int]$Round = 0,
        [double]$TargetMm = 0.0,
        [object]$Before = $null,
        [object]$Last = $null,
        [object]$Response = $null,
        [int64]$ExpectedSeq = 0,
        [int]$FreshSamples = 0,
        [int]$NewPositionSamples = 0,
        [int]$StableSamples = 0,
        [long]$DurationMs = 0
    )

    $script:SafeStopPerformed = $true
    $telemetry_state = 'telemetry_missing'
    if ($Reason -ne 'telemetry_missing') { $telemetry_state = $Reason }
    $safe_stop_issued = $true
    $safeStop = Invoke-SafeStopAndVerify -Reason $Reason
    [void](Write-EvidenceRecord `
        -TestKind $TestKind `
        -CaseName $CaseName `
        -Round $Round `
        -TargetMm $TargetMm `
        -Before $Before `
        -Last $Last `
        -Response $Response `
        -ExpectedSeq $ExpectedSeq `
        -FreshSamples $FreshSamples `
        -NewPositionSamples $NewPositionSamples `
        -StableSamples $StableSamples `
        -Passed $false `
        -TelemetryState $telemetry_state `
        -FailureReason $Reason `
        -SafeStop $safeStop `
        -DurationMs $DurationMs)
    $safe_stop_ok = [bool]$safeStop.ok
    throw (
        "Height acceptance stopped: reason=$Reason safe_stop_issued=$safe_stop_issued " +
        "safe_stop_ok=$safe_stop_ok"
    )
}

function Get-NextCommandSeq {
    param([int64]$Current)

    if (($Current -lt 0) -or ($Current -ge 0xFFFFFFFF)) {
        return 1
    }
    $next = $Current + 1
    if ($next -eq 0) { return 1 }
    return $next
}

function Assert-DispatchAccepted {
    param(
        [object]$response,
        [string]$TestKind,
        [double]$TargetMm,
        [object]$Before,
        [string]$CaseName,
        [int]$Round
    )

    if (($null -eq $response) -or (-not [bool]$response.ok)) {
        Stop-HeightTest -Reason 'dispatch_response_not_ok' -TestKind $TestKind `
            -CaseName $CaseName -Round $Round -TargetMm $TargetMm -Before $Before -Response $response
    }
    $responseState = [string]$response.state
    if ($responseState -in @('busy', 'skipped', 'blocked')) {
        Stop-HeightTest -Reason "dispatch_$responseState" -TestKind $TestKind `
            -CaseName $CaseName -Round $Round -TargetMm $TargetMm -Before $Before -Response $response
    }

    $result = $null
    if ($null -ne $response.results) {
        $result = $response.results.height
    }
    if ($TestKind -eq 'range') {
        if (($null -eq $result) -or (-not [bool]$result.ok)) {
            Stop-HeightTest -Reason 'height_result_not_ok' -TestKind $TestKind `
                -CaseName $CaseName -Round $Round -TargetMm $TargetMm -Before $Before -Response $response
        }
        $resultState = [string]$result.state
        if (($resultState -in @('busy', 'skipped', 'blocked')) -or $result.skipped) {
            Stop-HeightTest -Reason "height_result_$resultState" -TestKind $TestKind `
                -CaseName $CaseName -Round $Round -TargetMm $TargetMm -Before $Before -Response $response
        }
        if (($null -eq $result.target) -or
            ([math]::Abs([double]$result.target - $TargetMm) -gt $ToleranceMm)) {
            Stop-HeightTest -Reason 'response_target_mismatch' -TestKind $TestKind `
                -CaseName $CaseName -Round $Round -TargetMm $TargetMm -Before $Before -Response $response
        }
    } elseif (($null -ne $result) -and
              ((-not [bool]$result.ok) -or ([string]$result.state -in @('busy', 'skipped', 'blocked')) -or $result.skipped)) {
        Stop-HeightTest -Reason 'home_result_rejected' -TestKind $TestKind `
            -CaseName $CaseName -Round $Round -TargetMm $TargetMm -Before $Before -Response $response
    }
    return $result
}

function Wait-HeightOperation {
    param(
        [object]$Before,
        [object]$Response,
        [double]$TargetMm,
        [int]$Direction,
        [string]$TestKind,
        [string]$CaseName,
        [int]$Round,
        [Diagnostics.Stopwatch]$Watch
    )

    $expectedSeq = Get-NextCommandSeq -Current ([int64]$Before.command_seq)
    $deadline = (Get-Date).AddSeconds($MoveTimeoutSec)
    $last = $Before
    $previousHeartbeat = [int64]$Before.heartbeat
    $freshHeartbeat = $previousHeartbeat
    $lastFreshAt = Get-Date
    $freshSamples = 0
    $newPositionSamples = 0
    $stableSamples = 0
    $lastDistinctActual = [double]$Before.actual
    $directionSlackMm = [math]::Max(0.002, $ToleranceMm * 0.1)
    $positionSampleEpsilonMm = 0.001
    $sawExpectedSeq = $false
    $sawAxisActivity = $false
    $reportedTargetMatches = $false

    while ((Get-Date) -lt $deadline) {
        Start-Sleep -Milliseconds $PollIntervalMs
        try {
            $last = Get-HeightState
        } catch {
            $telemetryFailure = 'telemetry_missing'
            if ($_.Exception.Message -like 'telemetry_stale:*') {
                $telemetryFailure = 'telemetry_stale'
            } elseif ($_.Exception.Message -like 'boot_changed:*') {
                $telemetryFailure = 'boot_changed'
            } elseif ($_.Exception.Message -like 'can_error_count_changed:*') {
                $telemetryFailure = 'can_error_count_changed'
            }
            Stop-HeightTest -Reason $telemetryFailure -TestKind $TestKind `
                -CaseName $CaseName -Round $Round -TargetMm $TargetMm -Before $Before `
                -Last $last -Response $Response -ExpectedSeq $expectedSeq `
                -FreshSamples $freshSamples -NewPositionSamples $newPositionSamples `
                -StableSamples $stableSamples -DurationMs $Watch.ElapsedMilliseconds
        }

        if ([int64]$last.boot_count -ne [int64]$Before.boot_count) {
            Stop-HeightTest -Reason 'boot_changed' -TestKind $TestKind `
                -CaseName $CaseName -Round $Round -TargetMm $TargetMm -Before $Before `
                -Last $last -Response $Response -ExpectedSeq $expectedSeq -DurationMs $Watch.ElapsedMilliseconds
        }
        if ([int64]$last.can_error_count -ne [int64]$Before.can_error_count) {
            Stop-HeightTest -Reason 'can_error_count_changed' -TestKind $TestKind `
                -CaseName $CaseName -Round $Round -TargetMm $TargetMm -Before $Before `
                -Last $last -Response $Response -ExpectedSeq $expectedSeq -DurationMs $Watch.ElapsedMilliseconds
        }
        if ($last.fault) {
            Stop-HeightTest -Reason 'axis_fault' -TestKind $TestKind `
                -CaseName $CaseName -Round $Round -TargetMm $TargetMm -Before $Before `
                -Last $last -Response $Response -ExpectedSeq $expectedSeq -DurationMs $Watch.ElapsedMilliseconds
        }
        if ([int64]$last.heartbeat -lt $previousHeartbeat) {
            Stop-HeightTest -Reason 'telemetry_stale' -TestKind $TestKind `
                -CaseName $CaseName -Round $Round -TargetMm $TargetMm -Before $Before `
                -Last $last -Response $Response -ExpectedSeq $expectedSeq -DurationMs $Watch.ElapsedMilliseconds
        }
        if ([int64]$last.heartbeat -eq $previousHeartbeat) {
            if (((Get-Date) - $lastFreshAt).TotalMilliseconds -ge $TelemetryStaleTimeoutMs) {
                Stop-HeightTest -Reason 'telemetry_stale' -TestKind $TestKind `
                    -CaseName $CaseName -Round $Round -TargetMm $TargetMm -Before $Before `
                    -Last $last -Response $Response -ExpectedSeq $expectedSeq -DurationMs $Watch.ElapsedMilliseconds
            }
            continue
        }

        $previousHeartbeat = [int64]$last.heartbeat
        $freshHeartbeat = $previousHeartbeat
        $lastFreshAt = Get-Date
        $freshSamples++

        $seq = [int64]$last.command_seq
        $ack = [int64]$last.command_ack
        if (($seq -ne [int64]$Before.command_seq) -and ($seq -ne $expectedSeq)) {
            Stop-HeightTest -Reason 'command_seq_not_exactly_plus_one' -TestKind $TestKind `
                -CaseName $CaseName -Round $Round -TargetMm $TargetMm -Before $Before `
                -Last $last -Response $Response -ExpectedSeq $expectedSeq -DurationMs $Watch.ElapsedMilliseconds
        }
        if (($ack -ne [int64]$Before.command_ack) -and ($ack -ne $expectedSeq)) {
            Stop-HeightTest -Reason 'command_ack_unexpected' -TestKind $TestKind `
                -CaseName $CaseName -Round $Round -TargetMm $TargetMm -Before $Before `
                -Last $last -Response $Response -ExpectedSeq $expectedSeq -DurationMs $Watch.ElapsedMilliseconds
        }
        if ($seq -eq $expectedSeq) { $sawExpectedSeq = $true }
        if ($last.moving -or $last.homing) { $sawAxisActivity = $true }

        $positionDelta = [double]$last.actual - $lastDistinctActual
        if ([math]::Abs($positionDelta) -gt $positionSampleEpsilonMm) {
            if (($Direction * $positionDelta) -lt (-1.0 * $directionSlackMm)) {
                Stop-HeightTest -Reason 'wrong_direction' -TestKind $TestKind `
                    -CaseName $CaseName -Round $Round -TargetMm $TargetMm -Before $Before `
                    -Last $last -Response $Response -ExpectedSeq $expectedSeq `
                    -FreshSamples $freshSamples -NewPositionSamples $newPositionSamples `
                    -StableSamples $stableSamples -DurationMs $Watch.ElapsedMilliseconds
            }
            $newPositionSamples++
            $lastDistinctActual = [double]$last.actual
        }

        $reportedTargetMatches = [math]::Abs([double]$last.target - $TargetMm) -le $ToleranceMm
        $codesAreZero = ([int]$last.last_result -eq 0) -and
            ([int]$last.last_error -eq 0) -and ([int]$last.mks_status -eq 0)
        $arrived = $sawExpectedSeq -and
            ($seq -eq $expectedSeq) -and ($ack -eq $expectedSeq) -and
            (-not $last.moving) -and (-not $last.homing) -and (-not $last.fault) -and
            $last.zero_valid -and $reportedTargetMatches -and $codesAreZero -and
            ([math]::Abs([double]$last.actual - $TargetMm) -le $ToleranceMm)
        if ($arrived) {
            $stableSamples++
        } else {
            $stableSamples = 0
        }

        if (($stableSamples -ge 3) -and ($newPositionSamples -ge 3) -and
            $sawAxisActivity -and ($freshHeartbeat -gt [int64]$Before.heartbeat)) {
            return [pscustomobject]@{
                last = $last
                expected_seq = $expectedSeq
                fresh_samples = $freshSamples
                new_position_samples = $newPositionSamples
                stable_samples = $stableSamples
                reported_target_matches = $reportedTargetMatches
                direction = $Direction
            }
        }
    }

    Stop-HeightTest -Reason 'operation_timeout' -TestKind $TestKind `
        -CaseName $CaseName -Round $Round -TargetMm $TargetMm -Before $Before `
        -Last $last -Response $Response -ExpectedSeq $expectedSeq `
        -FreshSamples $freshSamples -NewPositionSamples $newPositionSamples `
        -StableSamples $stableSamples -DurationMs $Watch.ElapsedMilliseconds
}

function Assert-HeightReady {
    param([object]$State, [string]$Context)

    if ([int64]$State.command_seq -ne [int64]$State.command_ack) {
        throw "$Context command_seq and command_ack differ."
    }
    if ($State.moving -or $State.homing -or $State.fault) {
        throw "$Context axis is not idle."
    }
    if (-not $State.zero_valid) {
        throw "$Context zero_valid is false."
    }
    if (([int]$State.last_result -ne 0) -or ([int]$State.last_error -ne 0) -or
        ([int]$State.mks_status -ne 0)) {
        throw "$Context result/error/mks is nonzero."
    }
}

function Invoke-HeightTarget {
    param(
        [double]$TargetMm,
        [string]$CaseName,
        [int]$Round
    )

    $before = Get-HeightState
    Assert-HeightReady -State $before -Context $CaseName
    $delta = $TargetMm - [double]$before.actual
    if ([math]::Abs($delta) -le $ToleranceMm) {
        throw "Refusing old-state/no-op range PASS for $CaseName at $($before.actual) mm."
    }
    $direction = if ($delta -gt 0.0) { 1 } else { -1 }
    $body = @{
        action = 'apply-control'
        control = @{ height = $TargetMm }
    } | ConvertTo-Json -Depth 4

    $watch = [Diagnostics.Stopwatch]::StartNew()
    try {
        $response = Invoke-RestMethod -Method Post -Uri "$BaseUrl/api/action" `
            -ContentType 'application/json' -Body $body -TimeoutSec 15
    } catch {
        Stop-HeightTest -Reason 'dispatch_transport_error' -TestKind 'range' `
            -CaseName $CaseName -Round $Round -TargetMm $TargetMm -Before $before `
            -DurationMs $watch.ElapsedMilliseconds
    }
    [void](Assert-DispatchAccepted -response $response -TestKind 'range' `
        -TargetMm $TargetMm -Before $before -CaseName $CaseName -Round $Round)
    $evidence = Wait-HeightOperation -Before $before -Response $response `
        -TargetMm $TargetMm -Direction $direction -TestKind 'range' `
        -CaseName $CaseName -Round $Round -Watch $watch
    $watch.Stop()

    [void](Write-EvidenceRecord -TestKind 'range' -CaseName $CaseName -Round $Round `
        -TargetMm $TargetMm -Before $before -Last $evidence.last -Response $response `
        -ExpectedSeq $evidence.expected_seq -FreshSamples $evidence.fresh_samples `
        -NewPositionSamples $evidence.new_position_samples -StableSamples $evidence.stable_samples `
        -Passed $true -DurationMs $watch.ElapsedMilliseconds)
    Write-TestLog (
        "test_kind=range case=$CaseName round=$Round start=$($before.actual) " +
        "target=$TargetMm actual=$($evidence.last.actual) seq=$($before.command_seq)->$($evidence.last.command_seq) " +
        "fresh=$($evidence.fresh_samples) positions=$($evidence.new_position_samples) pass=True"
    )
}

function Invoke-HeightHome {
    param(
        [string]$CaseName,
        [int]$Round
    )

    $before = Get-HeightState
    Assert-HeightReady -State $before -Context $CaseName
    if ([double]$before.actual -le $ToleranceMm) {
        throw "Refusing old-state/no-op HOME PASS for $CaseName at $($before.actual) mm."
    }
    $body = @{ action = 'height-home' } | ConvertTo-Json
    $watch = [Diagnostics.Stopwatch]::StartNew()
    try {
        $response = Invoke-RestMethod -Method Post -Uri "$BaseUrl/api/action" `
            -ContentType 'application/json' -Body $body -TimeoutSec 15
    } catch {
        Stop-HeightTest -Reason 'home_dispatch_transport_error' -TestKind 'home' `
            -CaseName $CaseName -Round $Round -TargetMm 0.0 -Before $before `
            -DurationMs $watch.ElapsedMilliseconds
    }
    [void](Assert-DispatchAccepted -response $response -TestKind 'home' `
        -TargetMm 0.0 -Before $before -CaseName $CaseName -Round $Round)
    $evidence = Wait-HeightOperation -Before $before -Response $response `
        -TargetMm 0.0 -Direction -1 -TestKind 'home' `
        -CaseName $CaseName -Round $Round -Watch $watch
    $watch.Stop()

    [void](Write-EvidenceRecord -TestKind 'home' -CaseName $CaseName -Round $Round `
        -TargetMm 0.0 -Before $before -Last $evidence.last -Response $response `
        -ExpectedSeq $evidence.expected_seq -FreshSamples $evidence.fresh_samples `
        -NewPositionSamples $evidence.new_position_samples -StableSamples $evidence.stable_samples `
        -Passed $true -DurationMs $watch.ElapsedMilliseconds)
    Write-TestLog (
        "test_kind=home case=$CaseName round=$Round start=$($before.actual) target=0 " +
        "actual=$($evidence.last.actual) seq=$($before.command_seq)->$($evidence.last.command_seq) " +
        "fresh=$($evidence.fresh_samples) positions=$($evidence.new_position_samples) pass=True"
    )
}

function Get-RangeRoute {
    param([double[]]$Targets)

    if ($Targets.Count -lt 2) { throw 'RangeTargetsMm must contain at least two targets.' }
    foreach ($target in $Targets) {
        if (($target -lt 0.0) -or ($target -gt 399.0)) {
            throw "Range target is outside 0..399 mm: $target"
        }
    }
    $forward = @($Targets)
    $reverse = [System.Collections.Generic.List[double]]::new()
    for ($index = $Targets.Count - 2; $index -ge 0; $index--) {
        $reverse.Add([double]$Targets[$index])
    }
    return @($forward + $reverse.ToArray())
}

$script:RunStartedAt = Get-Date -Format 'yyyy-MM-dd HH:mm:ss.fff'
try {
    $idleSamples = [System.Collections.Generic.List[object]]::new()
    for ($sampleIndex = 0; $sampleIndex -lt $PreflightSamples; $sampleIndex++) {
        $idleSamples.Add((Get-HeightState))
        if (($sampleIndex + 1) -lt $PreflightSamples) {
            Start-Sleep -Milliseconds $PreflightIntervalMs
        }
    }
    $validatedIdle = @(Test-HeightIdleSamples -Samples $idleSamples.ToArray() `
        -MinimumSamples $PreflightSamples -RequireZeroValid)
    $initial = $validatedIdle[-1]
    Assert-HeightReady -State $initial -Context 'preflight'
    Write-TestLog (
        "preflight mode=$TestMode samples=$PreflightSamples actual=$($initial.actual) " +
        "heartbeat=$($initial.heartbeat) boot=$($initial.boot_count) " +
        "seq=$($initial.command_seq) ack=$($initial.command_ack)"
    )

    if ($TestMode -eq 'Home') {
        foreach ($startMm in $HomeStartMm) {
            if (($startMm -le $ToleranceMm) -or ($startMm -gt 399.0)) {
                throw "HOME start must be inside ($ToleranceMm, 399] mm: $startMm"
            }
            for ($round = 1; $round -le $Rounds; $round++) {
                $state = Get-HeightState
                Assert-HeightReady -State $state -Context "home-setup-$($startMm)mm"
                if ([math]::Abs([double]$state.actual - $startMm) -gt $ToleranceMm) {
                    Invoke-HeightTarget -TargetMm $startMm `
                        -CaseName "home-setup-$($startMm)mm" -Round $round
                }
                Invoke-HeightHome -CaseName "home-from-$($startMm)mm" -Round $round
            }
        }
    } else {
        $route = @(Get-RangeRoute -Targets $RangeTargetsMm)
        for ($round = 1; $round -le $Rounds; $round++) {
            for ($routeIndex = 0; $routeIndex -lt $route.Count; $routeIndex++) {
                $targetMm = [double]$route[$routeIndex]
                $state = Get-HeightState
                Assert-HeightReady -State $state -Context "range-anchor-$($targetMm)mm"
                if ([math]::Abs([double]$state.actual - $targetMm) -le $ToleranceMm) {
                    if ($routeIndex -eq 0) {
                        Write-TestLog "range anchor round=$round target=$targetMm actual=$($state.actual); no PASS recorded"
                        continue
                    }
                    throw "Unexpected no-op route point round=$round index=$routeIndex target=$targetMm"
                }
                Invoke-HeightTarget -TargetMm $targetMm `
                    -CaseName "range-$($targetMm)mm" -Round $round
            }
        }
    }

    $finalStatus = Get-BoardStatus
    $finalStatus.rtthread.msh_console.output | Set-Content -LiteralPath $mshPath
    $summary = [pscustomobject]@{
        started_at = $script:RunStartedAt
        finished_at = Get-Date -Format 'yyyy-MM-dd HH:mm:ss.fff'
        board = $BaseUrl
        test_mode = $TestMode
        rounds = $Rounds
        range_targets_mm = $RangeTargetsMm
        home_start_mm = $HomeStartMm
        tolerance_mm = $ToleranceMm
        total_operations = $records.Count
        passed_operations = @($records | Where-Object passed).Count
        failed_operations = @($records | Where-Object { -not $_.passed }).Count
        max_abs_error_mm = if ($records.Count -gt 0) {
            [math]::Round(($records | Where-Object passed | ForEach-Object {
                [math]::Abs([double]$_.final_error_mm)
            } | Measure-Object -Maximum).Maximum, 4)
        } else { $null }
        csv = $csvPath
        log = $logPath
        msh_log = $mshPath
    }
    $summary | ConvertTo-Json -Depth 6 | Set-Content -LiteralPath $jsonPath
    $summary | ConvertTo-Json -Depth 6
} catch {
    $failure = $_
    if (-not $script:SafeStopPerformed) {
        $script:SafeStopPerformed = $true
        $safeStop = Invoke-SafeStopAndVerify -Reason 'unhandled_test_failure'
        Write-TestLog "unhandled_failure safe_stop_ok=$($safeStop.ok) error=$($failure.Exception.Message)"
        if (-not $safeStop.ok) {
            throw "Height test failed and stop verification failed: $($failure.Exception.Message); $($safeStop.verification_error)"
        }
    }
    throw $failure
}
