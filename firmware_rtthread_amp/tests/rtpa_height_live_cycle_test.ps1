param(
    [string]$BaseUrl = 'http://192.168.3.156:8088',
    [string]$OutputDir = '',
    [double]$BaselineMm = 30.0,
    [int]$Rounds = 5,
    [double[]]$MagnitudesMm = @(2.0, 5.0, 10.0, 25.0),
    [double]$ToleranceMm = 0.1,
    [int]$MoveTimeoutSec = 35
)

$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'

if (-not $OutputDir) {
    $OutputDir = Join-Path $PSScriptRoot 'height_live_results'
}
New-Item -ItemType Directory -Path $OutputDir -Force | Out-Null

$stamp = Get-Date -Format 'yyyyMMdd_HHmmss'
$csvPath = Join-Path $OutputDir "height_live_cycle_$stamp.csv"
$jsonPath = Join-Path $OutputDir "height_live_cycle_$stamp.json"
$logPath = Join-Path $OutputDir "height_live_cycle_$stamp.log"
$mshPath = Join-Path $OutputDir "height_live_cycle_${stamp}_msh.log"
$records = [System.Collections.Generic.List[object]]::new()

function Write-TestLog {
    param([string]$Message)

    $line = '{0} {1}' -f (Get-Date -Format 'yyyy-MM-dd HH:mm:ss.fff'), $Message
    $line | Tee-Object -FilePath $logPath -Append
}

function Get-BoardStatus {
    Invoke-RestMethod -Uri "$BaseUrl/api/status" -TimeoutSec 8
}

function Get-HeightState {
    $status = Get-BoardStatus
    $height = $status.motion.height
    [pscustomobject]@{
        board_status = $status
        target = [double]$height.target
        actual = [double]$height.actual
        error = [double]$height.error
        moving = [bool]$height.moving
        homing = [bool]$height.homing
        fault = [bool]$height.fault
        zero_valid = [bool]$height.zero_valid
        last_result = [int]$height.last_result
        last_error = [int]$height.last_error
        mks_status = [int]$height.mks_status
        can_error_count = [int]$height.can_error_count
        heartbeat = [int64]$status.rtthread.runtime.heartbeat
        boot_count = [int]$status.rtthread.runtime.boot_count
    }
}

function Invoke-HeightTarget {
    param(
        [double]$TargetMm,
        [string]$CaseName,
        [int]$Round,
        [double]$RequestedDeltaMm
    )

    $before = Get-HeightState
    if (-not $before.zero_valid) {
        throw "Height zero is invalid before ${CaseName}."
    }
    if ($before.fault -or $before.moving -or $before.homing) {
        throw "Height is not ready before ${CaseName}: moving=$($before.moving) homing=$($before.homing) fault=$($before.fault)."
    }

    $body = @{
        action = 'apply-control'
        control = @{ height = $TargetMm }
    } | ConvertTo-Json -Depth 4

    $watch = [Diagnostics.Stopwatch]::StartNew()
    $response = Invoke-RestMethod `
        -Method Post `
        -Uri "$BaseUrl/api/action" `
        -ContentType 'application/json' `
        -Body $body `
        -TimeoutSec 15
    $dispatchMs = $watch.ElapsedMilliseconds
    $deadline = (Get-Date).AddSeconds($MoveTimeoutSec)
    $stableSamples = 0
    $last = $before

    do {
        Start-Sleep -Milliseconds 250
        $last = Get-HeightState
        $positionError = [math]::Abs($last.actual - $TargetMm)
        $arrived = (
            -not $last.moving -and
            -not $last.homing -and
            -not $last.fault -and
            $last.zero_valid -and
            $positionError -le $ToleranceMm
        )
        if ($arrived) {
            $stableSamples++
        } else {
            $stableSamples = 0
        }

        if ($last.fault) {
            break
        }
    } while ($stableSamples -lt 2 -and (Get-Date) -lt $deadline)

    $watch.Stop()
    $finalError = $last.actual - $TargetMm
    $passed = (
        $stableSamples -ge 2 -and
        -not $last.moving -and
        -not $last.homing -and
        -not $last.fault -and
        $last.zero_valid -and
        [math]::Abs($finalError) -le $ToleranceMm
    )

    $record = [pscustomobject]@{
        timestamp = Get-Date -Format 'yyyy-MM-dd HH:mm:ss.fff'
        case = $CaseName
        round = $Round
        requested_delta_mm = [math]::Round($RequestedDeltaMm, 4)
        start_actual_mm = [math]::Round($before.actual, 4)
        commanded_target_mm = [math]::Round($TargetMm, 4)
        final_reported_target_mm = [math]::Round($last.target, 4)
        final_actual_mm = [math]::Round($last.actual, 4)
        final_error_mm = [math]::Round($finalError, 4)
        dispatch_ms = $dispatchMs
        total_ms = $watch.ElapsedMilliseconds
        moving = $last.moving
        homing = $last.homing
        fault = $last.fault
        zero_valid = $last.zero_valid
        last_result = $last.last_result
        last_error = $last.last_error
        mks_status = $last.mks_status
        can_error_before = $before.can_error_count
        can_error_after = $last.can_error_count
        can_error_delta = $last.can_error_count - $before.can_error_count
        heartbeat = $last.heartbeat
        boot_count = $last.boot_count
        api_ok = [bool]$response.ok
        api_pending_axes = (($response.pending_axes | ForEach-Object { [string]$_ }) -join ',')
        passed = $passed
    }
    $records.Add($record)
    $record | Export-Csv -LiteralPath $csvPath -NoTypeInformation -Append

    Write-TestLog (
        (
            'case={0} round={1} start={2:F3} target={3:F3} actual={4:F3} error={5:F3} ' +
            'dispatch={6}ms total={7}ms moving={8} fault={9} canerr={10}->{11} pass={12}'
        ) -f
            $CaseName,
            $Round,
            $before.actual,
            $TargetMm,
            $last.actual,
            $finalError,
            $dispatchMs,
            $watch.ElapsedMilliseconds,
            $last.moving,
            $last.fault,
            $before.can_error_count,
            $last.can_error_count,
            $passed
    )

    if (-not $passed) {
        throw (
            "Height move failed: case=$CaseName round=$Round target=$TargetMm " +
            "actual=$($last.actual) error=$finalError moving=$($last.moving) " +
            "fault=$($last.fault) result=$($last.last_result) last_error=$($last.last_error)"
        )
    }
}

$initial = Get-HeightState
Write-TestLog (
    "preflight actual=$($initial.actual) zero=$($initial.zero_valid) moving=$($initial.moving) " +
    "fault=$($initial.fault) heartbeat=$($initial.heartbeat) boot=$($initial.boot_count)"
)
if (-not $initial.zero_valid -or $initial.fault -or $initial.moving -or $initial.homing) {
    throw 'Height preflight failed.'
}

if ([math]::Abs($initial.actual - $BaselineMm) -gt $ToleranceMm) {
    Invoke-HeightTarget `
        -TargetMm $BaselineMm `
        -CaseName 'establish-baseline' `
        -Round 0 `
        -RequestedDeltaMm ($BaselineMm - $initial.actual)
}

foreach ($magnitude in $MagnitudesMm) {
    for ($round = 1; $round -le $Rounds; $round++) {
        Invoke-HeightTarget `
            -TargetMm ($BaselineMm + $magnitude) `
            -CaseName "+$($magnitude)mm" `
            -Round $round `
            -RequestedDeltaMm $magnitude
        Invoke-HeightTarget `
            -TargetMm $BaselineMm `
            -CaseName "-$($magnitude)mm" `
            -Round $round `
            -RequestedDeltaMm (-$magnitude)
    }
}

$finalStatus = Get-BoardStatus
$finalStatus.rtthread.msh_console.output | Set-Content -LiteralPath $mshPath
$summary = [pscustomobject]@{
    started_at = $records[0].timestamp
    finished_at = Get-Date -Format 'yyyy-MM-dd HH:mm:ss.fff'
    board = $BaseUrl
    baseline_mm = $BaselineMm
    rounds = $Rounds
    magnitudes_mm = $MagnitudesMm
    tolerance_mm = $ToleranceMm
    total_moves = $records.Count
    passed_moves = @($records | Where-Object passed).Count
    failed_moves = @($records | Where-Object { -not $_.passed }).Count
    max_abs_error_mm = [math]::Round(
        ($records | ForEach-Object { [math]::Abs($_.final_error_mm) } | Measure-Object -Maximum).Maximum,
        4
    )
    max_duration_ms = ($records | Measure-Object -Property total_ms -Maximum).Maximum
    max_can_error_delta = ($records | Measure-Object -Property can_error_delta -Maximum).Maximum
    csv = $csvPath
    log = $logPath
    msh_log = $mshPath
}
$summary | ConvertTo-Json -Depth 6 | Set-Content -LiteralPath $jsonPath
$summary | ConvertTo-Json -Depth 6
