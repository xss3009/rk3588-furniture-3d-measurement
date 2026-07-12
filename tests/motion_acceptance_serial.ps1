param(
    [string]$BaseUrl = "http://192.168.3.156:8088",
    [ValidateSet("status", "turntable-smoke", "height-smoke", "gimbal-smoke", "scan4-smoke", "all")]
    [string]$TestSet = "status",
    [switch]$Armed,
    [string]$OutDir = "",
    [int]$Repeat = 1,
    [int]$TurntableRepeat = 0,
    [int]$HeightRepeat = 0,
    [int]$GimbalRepeat = 0,
    [int]$Scan4Repeat = 3,
    [int]$PollIntervalMs = 500,
    [int]$IdleStablePolls = 2,
    [int]$ActionTimeoutSec = 90,
    [int]$HeightHomeTimeoutSec = 150,
    [int]$Scan4TimeoutSec = 360,
    [int]$HttpTimeoutSec = 10
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

$script:AllRows = New-Object System.Collections.Generic.List[object]
$script:JsonlPath = ""
$script:CsvPath = ""
$script:FailureCount = 0
$script:StepCounter = 0

function Join-Url {
    param([string]$Root, [string]$Path)
    return ($Root.TrimEnd("/") + "/" + $Path.TrimStart("/"))
}

function Get-Field {
    param($Object, [string]$Name, $Default = $null)
    if ($null -eq $Object) { return $Default }
    if ($Object -is [System.Collections.IDictionary] -and $Object.Contains($Name)) {
        return $Object[$Name]
    }
    $prop = $Object.PSObject.Properties[$Name]
    if ($null -ne $prop) { return $prop.Value }
    return $Default
}

function Convert-ToDoubleOrNull {
    param($Value)
    if ($null -eq $Value) { return $null }
    try { return [double]$Value } catch { return $null }
}

function Get-AxisState {
    param($Status, [string]$Axis)
    $motion = Get-Field $Status "motion" $null
    return Get-Field $motion $Axis $null
}

function Test-AxisBusy {
    param($Status, [string[]]$Axes)
    foreach ($axis in $Axes) {
        $state = Get-AxisState $Status $axis
        if ([bool](Get-Field $state "moving" $false)) { return $true }
        if ([bool](Get-Field $state "is_moving" $false)) { return $true }
        if ([bool](Get-Field $state "homing" $false)) { return $true }
    }
    return $false
}

function Test-LinkageBusy {
    param($Status)
    $linkage = Get-Field $Status "linkage" $null
    if ([bool](Get-Field $linkage "busy" $false)) { return $true }
    $taskState = Get-Field $linkage "task_state" ""
    $busyIds = @(1, 2, 3, 4, 5, 6, 7)
    try {
        if ($busyIds -contains [int]$taskState) { return $true }
    } catch {
    }
    $busyNames = @("precheck", "safety_correct", "move_to_pose", "wait_stable", "capture_ready", "wait_capture_done", "next_step")
    return ($busyNames -contains ([string]$taskState).ToLowerInvariant())
}

function Get-Status {
    param([string]$Root)
    $url = Join-Url $Root "/api/status"
    return Invoke-RestMethod -Method Get -Uri $url -TimeoutSec $HttpTimeoutSec
}

function Invoke-Action {
    param([string]$Root, [string]$Action)
    if (-not $Armed) {
        throw "Internal guard: Invoke-Action called without -Armed."
    }
    $url = Join-Url $Root "/api/action"
    $body = @{ action = $Action } | ConvertTo-Json -Compress
    return Invoke-RestMethod -Method Post -Uri $url -Body $body -ContentType "application/json" -TimeoutSec $HttpTimeoutSec
}

function Get-StatusSummary {
    param($Status)
    $rt = Get-Field $Status "rtthread" $null
    $runtime = Get-Field $rt "runtime" $null
    $linkage = Get-Field $Status "linkage" $null
    return [pscustomobject]@{
        heartbeat              = Get-Field $runtime "heartbeat" $null
        rt_available           = Get-Field $runtime "available" $null
        rt_version             = Get-Field $runtime "version" $null
        rt_size                = Get-Field $runtime "size" $null
        rt_boot_count          = Get-Field $runtime "boot_count" $null
        stepper_abi            = Get-Field $rt "stepper_abi" $null
        gimbal_abi             = Get-Field $rt "gimbal_abi" $null
        linkage_available      = Get-Field $linkage "available" $null
        linkage_version        = Get-Field $linkage "version" $null
        linkage_size           = Get-Field $linkage "size" $null
        linkage_heartbeat      = Get-Field $linkage "heartbeat" $null
        linkage_last_result    = Get-Field $linkage "last_result" $null
        linkage_last_error     = Get-Field $linkage "last_error" $null
        linkage_capture_ready  = Get-Field $linkage "capture_ready_seq" $null
        linkage_capture_done   = Get-Field $linkage "capture_done_seq" $null
    }
}

function Get-ExpectedTarget {
    param($Status, [string]$Axis, $Fallback)
    $state = Get-AxisState $Status $Axis
    $target = Convert-ToDoubleOrNull (Get-Field $state "target" $null)
    if ($null -ne $target) { return $target }
    return $Fallback
}

function Get-AxisErrorAbs {
    param($Status, [string]$Axis, $ExpectedTarget)
    $state = Get-AxisState $Status $Axis
    $actual = Convert-ToDoubleOrNull (Get-Field $state "actual" $null)
    if (($null -eq $actual) -or ($null -eq $ExpectedTarget)) { return $null }
    return [math]::Abs($actual - [double]$ExpectedTarget)
}

function Test-ActionResultOk {
    param($Result)
    if ($null -eq $Result) { return $null }
    $ok = Get-Field $Result "ok" $null
    if ($null -ne $ok) { return [bool]$ok }
    $state = [string](Get-Field $Result "state" "")
    if ($state -eq "busy") { return $false }
    $errors = Get-Field $Result "errors" $null
    if (($null -ne $errors) -and ($errors.Count -gt 0)) { return $false }
    return $true
}

function ConvertTo-FlatRows {
    param(
        $Status,
        [string]$Phase,
        [string]$TestSetName,
        [string]$Action,
        [string[]]$Axes,
        [int]$StepIndex,
        [int]$RepeatIndex,
        [long]$ElapsedMs,
        [long]$TotalElapsedMs,
        $ActionResult = $null,
        [string]$Outcome = "",
        [string]$Failure = "",
        [string]$ExpectedAxis = "",
        $ExpectedTarget = $null,
        $Tolerance = $null
    )

    $summary = Get-StatusSummary $Status
    $linkage = Get-Field $Status "linkage" $null
    $rows = New-Object System.Collections.Generic.List[object]
    foreach ($axis in @("turntable", "height", "pan", "tilt")) {
        $state = Get-AxisState $Status $axis
        $actual = Convert-ToDoubleOrNull (Get-Field $state "actual" $null)
        $target = Convert-ToDoubleOrNull (Get-Field $state "target" $null)
        $expectedForAxis = $null
        $errorAbs = $null
        $withinTolerance = $null
        if ($axis -eq $ExpectedAxis) {
            $expectedForAxis = $ExpectedTarget
            $errorAbs = Get-AxisErrorAbs $Status $axis $ExpectedTarget
            if (($null -ne $errorAbs) -and ($null -ne $Tolerance)) {
                $withinTolerance = ($errorAbs -le [double]$Tolerance)
            }
        }

        $rows.Add([pscustomobject]@{
            timestamp              = (Get-Date).ToString("o")
            phase                  = $Phase
            test_set               = $TestSetName
            armed                  = [bool]$Armed
            action                 = $Action
            step_index             = $StepIndex
            repeat_index           = $RepeatIndex
            axis                   = $axis
            active_axis            = ($Axes -contains $axis)
            expected_axis          = $ExpectedAxis
            expected_target        = $expectedForAxis
            tolerance              = $Tolerance
            target                 = $target
            actual                 = $actual
            axis_error_abs         = $errorAbs
            within_tolerance       = $withinTolerance
            reported_error         = Get-Field $state "error" $null
            unit                   = Get-Field $state "unit" $null
            moving                 = [bool](Get-Field $state "moving" (Get-Field $state "is_moving" $false))
            homing                 = [bool](Get-Field $state "homing" $false)
            fault                  = [bool](Get-Field $state "fault" $false)
            enabled                = Get-Field $state "enabled" $null
            zero_valid             = Get-Field $state "zero_valid" $null
            last_result            = Get-Field $state "last_result" $null
            last_error             = Get-Field $state "last_error" $null
            can_error_count        = Get-Field $state "can_error_count" (Get-Field $state "serial_error_count" $null)
            heartbeat              = $summary.heartbeat
            rt_available           = $summary.rt_available
            rt_version             = $summary.rt_version
            rt_size                = $summary.rt_size
            rt_boot_count          = $summary.rt_boot_count
            stepper_abi            = $summary.stepper_abi
            gimbal_abi             = $summary.gimbal_abi
            linkage_available      = $summary.linkage_available
            linkage_version        = $summary.linkage_version
            linkage_size           = $summary.linkage_size
            linkage_heartbeat      = $summary.linkage_heartbeat
            linkage_busy           = [bool](Get-Field $linkage "busy" $false)
            linkage_flags          = Get-Field $linkage "flags" $null
            linkage_moving         = Get-Field $linkage "moving_flags" $null
            linkage_fault          = Get-Field $linkage "fault_flags" $null
            linkage_stable         = Get-Field $linkage "stable_flags" $null
            linkage_ready          = [bool](Get-Field $linkage "capture_ready" $false)
            linkage_abort          = [bool](Get-Field $linkage "abort_requested" $false)
            linkage_state          = Get-Field $linkage "task_state" $null
            linkage_step           = Get-Field $linkage "current_step" $null
            linkage_index          = Get-Field $linkage "capture_index" $null
            capture_ready_seq      = Get-Field $linkage "capture_ready_seq" $null
            capture_done_seq       = Get-Field $linkage "capture_done_seq" $null
            elapsed_ms             = $ElapsedMs
            total_elapsed_ms       = $TotalElapsedMs
            action_ok              = Test-ActionResultOk $ActionResult
            action_state           = Get-Field $ActionResult "state" $null
            action_error           = Get-Field $ActionResult "error" $null
            outcome                = $Outcome
            failure                = $Failure
        })
    }
    return $rows
}

function Write-Rows {
    param([object[]]$Rows)
    foreach ($row in $Rows) {
        $script:AllRows.Add($row) | Out-Null
        $json = $row | ConvertTo-Json -Compress -Depth 10
        Add-Content -LiteralPath $script:JsonlPath -Value $json -Encoding UTF8
    }
}

function Write-StatusRows {
    param($Status, [string]$Phase, [string]$Outcome = "ok", [string]$Failure = "")
    Write-Rows (ConvertTo-FlatRows $Status $Phase $TestSet "" @() 0 0 0 ([int64]((Get-Date) - $script:RunStart).TotalMilliseconds) $null $Outcome $Failure)
}

function Wait-Ready {
    param(
        [string]$Reason,
        [string[]]$Axes,
        [int]$StepIndex,
        [int]$RepeatIndex,
        [string]$Action,
        [datetime]$ActionStart,
        [datetime]$RunStart,
        [int]$TimeoutSec,
        [string]$ExpectedAxis = "",
        $ExpectedTarget = $null,
        $Tolerance = $null
    )

    $deadline = (Get-Date).AddSeconds($TimeoutSec)
    $stable = 0
    do {
        $status = Get-Status $BaseUrl
        $busy = Test-AxisBusy $status $Axes
        if ($Action -eq "scan-4" -or $Axes.Count -gt 1) {
            $busy = $busy -or (Test-LinkageBusy $status)
        }

        $elapsed = [int64]((Get-Date) - $ActionStart).TotalMilliseconds
        $total = [int64]((Get-Date) - $RunStart).TotalMilliseconds
        Write-Rows (ConvertTo-FlatRows $status $Reason $TestSet $Action $Axes $StepIndex $RepeatIndex $elapsed $total $null "" "" $ExpectedAxis $ExpectedTarget $Tolerance)

        if (-not $busy) {
            $stable += 1
            if ($stable -ge $IdleStablePolls) { return $status }
        } else {
            $stable = 0
        }

        Start-Sleep -Milliseconds $PollIntervalMs
    } while ((Get-Date) -lt $deadline)

    throw "Timed out waiting for $Reason action=$Action axes=$($Axes -join ',') after ${TimeoutSec}s"
}

function New-Step {
    param(
        [string]$TestSetName,
        [string]$Action,
        [string[]]$Axes,
        [string]$ExpectedAxis = "",
        [double]$Delta = 0.0,
        $ExpectedTarget = $null,
        $Tolerance = $null,
        [int]$Timeout = 0,
        [switch]$ExpectReject
    )
    if ($Timeout -le 0) { $Timeout = $ActionTimeoutSec }
    return [pscustomobject]@{
        test_set        = $TestSetName
        action          = $Action
        axes            = $Axes
        expected_axis   = $ExpectedAxis
        delta           = $Delta
        expected_target = $ExpectedTarget
        tolerance       = $Tolerance
        timeout         = $Timeout
        expect_reject   = [bool]$ExpectReject
    }
}

function Get-RepeatForSet {
    param($Step)
    $Name = [string]$Step.test_set
    $Action = [string]$Step.action
    if (($Action -eq "turntable-zero") -or ($Action -eq "height-home")) {
        return 1
    }
    switch ($Name) {
        "turntable-smoke" { if ($TurntableRepeat -gt 0) { return $TurntableRepeat }; return $Repeat }
        "height-smoke" { if ($HeightRepeat -gt 0) { return $HeightRepeat }; return $Repeat }
        "gimbal-smoke" { if ($GimbalRepeat -gt 0) { return $GimbalRepeat }; return $Repeat }
        "scan4-smoke" { return $Scan4Repeat }
        default { return 1 }
    }
}

function Get-TestSteps {
    param([string]$Name)
    $sets = if ($Name -eq "all") {
        @("turntable-smoke", "height-smoke", "gimbal-smoke", "scan4-smoke")
    } else {
        @($Name)
    }

    $steps = New-Object System.Collections.Generic.List[object]
    foreach ($set in $sets) {
        switch ($set) {
            "status" {
            }
            "turntable-smoke" {
                $steps.Add((New-Step $set "turntable-zero" @("turntable") "turntable" 0.0 0.0 0.3 $ActionTimeoutSec)) | Out-Null
                foreach ($deg in @(10, -10, 45, -45, 90, -90)) {
                    $action = if ($deg -lt 0) { "turntable-rel-$deg" } else { "turntable-rel-$deg" }
                    $steps.Add((New-Step $set $action @("turntable") "turntable" ([double]$deg) $null 0.3 $ActionTimeoutSec)) | Out-Null
                }
            }
            "height-smoke" {
                for ($i = 0; $i -lt 3; $i++) {
                    $steps.Add((New-Step $set "height-home" @("height") "height" 0.0 0.0 0.1 $HeightHomeTimeoutSec)) | Out-Null
                }
                foreach ($mm in @(25, 50, 75, 100, -25, -50, -75, -100)) {
                    $action = if ($mm -lt 0) { "height-down-$([math]::Abs($mm))" } else { "height-up-$mm" }
                    $steps.Add((New-Step $set $action @("height") "height" ([double]$mm) $null 0.1 $ActionTimeoutSec)) | Out-Null
                }
            }
            "gimbal-smoke" {
                foreach ($deg in @(0, 5, -5, 10, -10)) {
                    $action = if ($deg -eq 0) { "gimbal-0" } else { "gimbal-$deg" }
                    $steps.Add((New-Step $set $action @("pan") "pan" ([double]$deg) $null 0.5 $ActionTimeoutSec)) | Out-Null
                }
                foreach ($deg in @(0, 5, -5, 10, -10)) {
                    $action = if ($deg -eq 0) { "tilt-0" } else { "tilt-$deg" }
                    $expectReject = ($deg -lt 0)
                    $steps.Add((New-Step $set $action @("tilt") "tilt" ([double]$deg) $null 0.5 $ActionTimeoutSec -ExpectReject:$expectReject)) | Out-Null
                }
            }
            "scan4-smoke" {
                $steps.Add((New-Step $set "scan-4" @("turntable", "height", "pan", "tilt") "" 0.0 $null $null $Scan4TimeoutSec)) | Out-Null
            }
        }
    }
    return $steps
}

function Resolve-StepExpectedTarget {
    param($Step, $PreStatus)
    if ($null -ne $Step.expected_target) {
        return [double]$Step.expected_target
    }
    if ([string]::IsNullOrWhiteSpace([string]$Step.expected_axis)) {
        return $null
    }
    $current = Get-ExpectedTarget $PreStatus ([string]$Step.expected_axis) 0.0
    if ($null -eq $current) { return $null }
    return ([double]$current + [double]$Step.delta)
}

function Get-ActionFailure {
    param($ActionResult, [bool]$ExpectReject)
    $ok = Test-ActionResultOk $ActionResult
    $state = [string](Get-Field $ActionResult "state" "")
    $errorText = [string](Get-Field $ActionResult "error" "")
    $errors = Get-Field $ActionResult "errors" $null
    if ($ExpectReject) {
        if (($ok -eq $false) -or ($state -eq "rejected") -or ($state -eq "blocked") -or ($errorText.Length -gt 0) -or (($null -ne $errors) -and ($errors.Count -gt 0))) {
            return ""
        }
        return "expected rejection, but action result looked accepted"
    }
    if ($ok -eq $false) {
        return "action returned not-ok state=$state error=$errorText"
    }
    if ($state -eq "busy") {
        return "action returned busy"
    }
    return ""
}

function Run-Step {
    param($Step, [int]$RepeatIndex)

    $script:StepCounter += 1
    $stepIndex = $script:StepCounter
    $action = [string]$Step.action
    $axes = [string[]]$Step.axes
    $timeout = [int]$Step.timeout
    $expectedAxis = [string]$Step.expected_axis
    $tolerance = $Step.tolerance
    $actionStart = Get-Date
    $result = $null
    $failure = ""
    $outcome = "ok"
    $expectedTarget = $null

    Write-Host ("[{0}/{1}] {2} repeat={3} action={4}" -f $stepIndex, $script:PlannedStepCount, $Step.test_set, $RepeatIndex, $action)

    try {
        $preStatus = Wait-Ready "pre-action-idle" $axes $stepIndex $RepeatIndex $action $actionStart $script:RunStart $ActionTimeoutSec
        $expectedTarget = Resolve-StepExpectedTarget $Step $preStatus

        if (-not $Armed) {
            $status = Get-Status $BaseUrl
            Write-Rows (ConvertTo-FlatRows $status "dry-run-skip" $TestSet $action $axes $stepIndex $RepeatIndex 0 ([int64]((Get-Date) - $script:RunStart).TotalMilliseconds) $null "dry-run" "" $expectedAxis $expectedTarget $tolerance)
            return
        }

        $result = Invoke-Action $BaseUrl $action
        $status = Get-Status $BaseUrl
        $failure = Get-ActionFailure $result ([bool]$Step.expect_reject)
        if ($failure.Length -gt 0) {
            $outcome = "failed"
            $script:FailureCount += 1
        }
        Write-Rows (ConvertTo-FlatRows $status "post-action" $TestSet $action $axes $stepIndex $RepeatIndex 0 ([int64]((Get-Date) - $script:RunStart).TotalMilliseconds) $result $outcome $failure $expectedAxis $expectedTarget $tolerance)

        if ([bool]$Step.expect_reject) {
            return
        }

        $finalStatus = Wait-Ready "post-action-idle" $axes $stepIndex $RepeatIndex $action $actionStart $script:RunStart $timeout $expectedAxis $expectedTarget $tolerance
        if (-not [string]::IsNullOrWhiteSpace($expectedAxis) -and ($null -ne $tolerance) -and ($null -ne $expectedTarget)) {
            $err = Get-AxisErrorAbs $finalStatus $expectedAxis $expectedTarget
            if (($null -eq $err) -or ($err -gt [double]$tolerance)) {
                $outcome = "failed"
                $failure = "axis $expectedAxis error $err exceeds tolerance $tolerance target $expectedTarget"
                $script:FailureCount += 1
            }
        }
        Write-Rows (ConvertTo-FlatRows $finalStatus "step-final" $TestSet $action $axes $stepIndex $RepeatIndex ([int64]((Get-Date) - $actionStart).TotalMilliseconds) ([int64]((Get-Date) - $script:RunStart).TotalMilliseconds) $result $outcome $failure $expectedAxis $expectedTarget $tolerance)
    } catch {
        $outcome = "failed"
        $failure = $_.Exception.Message
        $script:FailureCount += 1
        try {
            $status = Get-Status $BaseUrl
            Write-Rows (ConvertTo-FlatRows $status "step-exception" $TestSet $action $axes $stepIndex $RepeatIndex ([int64]((Get-Date) - $actionStart).TotalMilliseconds) ([int64]((Get-Date) - $script:RunStart).TotalMilliseconds) $result $outcome $failure $expectedAxis $expectedTarget $tolerance)
        } catch {
            Write-Rows (ConvertTo-FlatRows ([pscustomobject]@{}) "step-exception-no-status" $TestSet $action $axes $stepIndex $RepeatIndex ([int64]((Get-Date) - $actionStart).TotalMilliseconds) ([int64]((Get-Date) - $script:RunStart).TotalMilliseconds) $result $outcome $failure $expectedAxis $expectedTarget $tolerance)
        }
        Write-Warning ("Step failed but run will continue: action={0} failure={1}" -f $action, $failure)
    }
}

$script:RunStart = Get-Date
if ([string]::IsNullOrWhiteSpace($OutDir)) {
    $OutDir = Join-Path $PSScriptRoot "acceptance_logs"
}
New-Item -ItemType Directory -Path $OutDir -Force | Out-Null

$stamp = $script:RunStart.ToString("yyyyMMdd_HHmmss")
$safeTestSet = $TestSet.Replace("-", "_")
$script:JsonlPath = Join-Path $OutDir "motion_acceptance_${safeTestSet}_${stamp}.jsonl"
$script:CsvPath = Join-Path $OutDir "motion_acceptance_${safeTestSet}_${stamp}.csv"

Write-Host "motion acceptance serial"
Write-Host "BaseUrl: $BaseUrl"
Write-Host "TestSet: $TestSet"
Write-Host "Armed: $([bool]$Armed)"
Write-Host "Default safety: without -Armed this script sends no POST /api/action requests."
Write-Host "JSONL: $script:JsonlPath"
Write-Host "CSV: $script:CsvPath"

try {
    $status = Get-Status $BaseUrl
    Write-StatusRows $status "status-precheck" "ok" ""
    $summary = Get-StatusSummary $status
    Write-Host ("Status heartbeat={0} stepper_abi={1} gimbal_abi={2} rt_version={3} linkage_available={4} linkage_version={5}" -f `
        $summary.heartbeat, $summary.stepper_abi, $summary.gimbal_abi, $summary.rt_version, $summary.linkage_available, $summary.linkage_version)
} catch {
    $script:FailureCount += 1
    Write-Rows (ConvertTo-FlatRows ([pscustomobject]@{}) "status-precheck-exception" $TestSet "" @() 0 0 0 ([int64]((Get-Date) - $script:RunStart).TotalMilliseconds) $null "failed" $_.Exception.Message)
    Write-Warning ("Status precheck failed: {0}" -f $_.Exception.Message)
}

$baseSteps = @(Get-TestSteps $TestSet)
$expanded = New-Object System.Collections.Generic.List[object]
foreach ($step in $baseSteps) {
    $repeatForStep = Get-RepeatForSet $step
    for ($r = 1; $r -le $repeatForStep; $r++) {
        $expanded.Add([pscustomobject]@{ step = $step; repeat_index = $r }) | Out-Null
    }
}
$script:PlannedStepCount = $expanded.Count

if (($expanded.Count -gt 0) -and (-not $Armed)) {
    Write-Host "Dry-run only: -Armed was not supplied, so no POST /api/action requests will be sent."
}

foreach ($entry in $expanded) {
    Run-Step $entry.step ([int]$entry.repeat_index)
}

try {
    $status = Get-Status $BaseUrl
    Write-StatusRows $status "status-final" "ok" ""
} catch {
    $script:FailureCount += 1
    Write-Warning ("Final status failed: {0}" -f $_.Exception.Message)
}

$script:AllRows | Export-Csv -LiteralPath $script:CsvPath -NoTypeInformation -Encoding UTF8
Write-Host "Done. Failures recorded: $script:FailureCount"
Write-Host "JSONL: $script:JsonlPath"
Write-Host "CSV: $script:CsvPath"
if ($script:FailureCount -gt 0) {
    exit 1
}
