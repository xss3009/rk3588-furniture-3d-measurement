[CmdletBinding()]
param(
    [string]$BaseUrl = "http://192.168.3.156:8088",

    [ValidateSet("turntable", "height", "gimbal", "scan4", "status")]
    [string]$Mode = "status",

    [ValidateRange(1, 999)]
    [int]$Repeat = 1
)

$ErrorActionPreference = "Stop"
$ProgressPreference = "SilentlyContinue"

$script:PollIntervalMs = 250
$script:ScanPollIntervalMs = 500
$script:ScanStartGraceMs = 30000
$script:PreflightTimeoutMs = 30000
$script:AxisTimeoutMs = 65000
$script:Scan4TimeoutMs = 240000
$script:HadFailure = $false

function Join-ApiUrl {
    param(
        [string]$Root,
        [string]$Path
    )
    return ($Root.TrimEnd("/") + "/" + $Path.TrimStart("/"))
}

function Get-Prop {
    param(
        [object]$Object,
        [string]$Name,
        [object]$Default = $null
    )
    if ($null -eq $Object) { return $Default }
    $prop = $Object.PSObject.Properties[$Name]
    if ($null -eq $prop) { return $Default }
    return $prop.Value
}

function Get-PathValue {
    param(
        [object]$Object,
        [string[]]$Path,
        [object]$Default = $null
    )
    $current = $Object
    foreach ($part in $Path) {
        if ($null -eq $current) { return $Default }
        $current = Get-Prop $current $part $null
    }
    if ($null -eq $current) { return $Default }
    return $current
}

function Convert-ToBool {
    param([object]$Value)
    if ($null -eq $Value) { return $false }
    if ($Value -is [bool]) { return [bool]$Value }
    try {
        return ([double]$Value) -ne 0.0
    } catch {
        $text = ([string]$Value).Trim().ToLowerInvariant()
        return @("true", "yes", "y", "on") -contains $text
    }
}

function Convert-ToDoubleOrNull {
    param([object]$Value)
    if ($null -eq $Value) { return $null }
    if (($Value -is [string]) -and [string]::IsNullOrWhiteSpace($Value)) { return $null }
    try {
        return [double]::Parse([string]$Value, [System.Globalization.CultureInfo]::InvariantCulture)
    } catch {
        try {
            return [double]$Value
        } catch {
            return $null
        }
    }
}

function Normalize-AngleDeg {
    param([object]$Value)
    $numeric = Convert-ToDoubleOrNull $Value
    if ($null -eq $numeric) { $numeric = 0.0 }
    $normalized = ($numeric + 180.0) % 360.0
    if ($normalized -lt 0.0) { $normalized += 360.0 }
    $normalized -= 180.0
    if (([Math]::Abs($normalized + 180.0) -lt 0.000001) -and ($numeric -gt 0.0)) {
        $normalized = 180.0
    }
    return [Math]::Round($normalized, 3)
}

function Clamp-Double {
    param(
        [object]$Value,
        [double]$Min,
        [double]$Max,
        [double]$Default
    )
    $numeric = Convert-ToDoubleOrNull $Value
    if ($null -eq $numeric) { $numeric = $Default }
    return [Math]::Min($Max, [Math]::Max($Min, $numeric))
}

function Convert-MdegToDeg {
    param([object]$Value)
    $numeric = Convert-ToDoubleOrNull $Value
    if ($null -eq $numeric) { return $null }
    return [Math]::Round($numeric / 1000.0, 3)
}

function Convert-UmToMm {
    param([object]$Value)
    $numeric = Convert-ToDoubleOrNull $Value
    if ($null -eq $numeric) { return $null }
    return [Math]::Round($numeric / 1000.0, 3)
}

function Invoke-Status {
    $uri = Join-ApiUrl $BaseUrl "/api/status"
    return Invoke-RestMethod -Method Get -Uri $uri -TimeoutSec 15 -Headers @{ "Cache-Control" = "no-store" }
}

function Invoke-DashboardAction {
    param([string]$Action)
    $uri = Join-ApiUrl $BaseUrl "/api/action"
    $body = @{ action = $Action } | ConvertTo-Json -Compress
    $timeoutSec = 75
    if ($Action -eq "scan-4") { $timeoutSec = 190 }
    return Invoke-RestMethod -Method Post -Uri $uri -ContentType "application/json; charset=utf-8" -Body $body -TimeoutSec $timeoutSec
}

function Get-AxisState {
    param(
        [object]$Status,
        [string]$Axis
    )
    return Get-PathValue $Status @("motion", $Axis) $null
}

function Get-AxisActual {
    param(
        [object]$Status,
        [string]$Axis
    )
    return Convert-ToDoubleOrNull (Get-Prop (Get-AxisState $Status $Axis) "actual" $null)
}

function Get-AxisTarget {
    param(
        [object]$Status,
        [string]$Axis
    )
    return Convert-ToDoubleOrNull (Get-Prop (Get-AxisState $Status $Axis) "target" $null)
}

function Get-AxisTolerance {
    param(
        [object]$AxisState,
        [string]$Axis
    )
    $fromStatus = Convert-ToDoubleOrNull (Get-Prop $AxisState "position_tolerance" $null)
    if (($null -ne $fromStatus) -and ($fromStatus -gt 0.0)) {
        return [Math]::Abs($fromStatus)
    }
    if ($Axis -eq "height") { return 0.1 }
    if (($Axis -eq "pan") -or ($Axis -eq "tilt")) { return 0.5 }
    return 0.3
}

function Test-AxisBusy {
    param([object]$AxisState)
    return (
        (Convert-ToBool (Get-Prop $AxisState "moving" $false)) -or
        (Convert-ToBool (Get-Prop $AxisState "is_moving" $false)) -or
        (Convert-ToBool (Get-Prop $AxisState "homing" $false)) -or
        (Convert-ToBool (Get-Prop $AxisState "target_confirm_pending" $false))
    )
}

function Test-LinkageBusy {
    param([object]$Status)
    $linkage = Get-Prop $Status "linkage" $null
    if (Convert-ToBool (Get-Prop $linkage "busy" $false)) { return $true }
    $rawState = Get-Prop $linkage "task_state" (Get-Prop $linkage "state" "")
    $stateNumber = Convert-ToDoubleOrNull $rawState
    if (($null -ne $stateNumber) -and ($stateNumber -ge 1) -and ($stateNumber -le 7)) { return $true }
    $stateText = ([string]$rawState).Trim().ToLowerInvariant()
    return @(
        "precheck",
        "safety_correct",
        "move_to_pose",
        "wait_stable",
        "capture_ready",
        "wait_capture_done",
        "next_step"
    ) -contains $stateText
}

function Test-CaptureBusy {
    param([object]$Status)
    return Convert-ToBool (Get-PathValue $Status @("vision", "capture", "busy") $false)
}

function Get-AllBusyReasons {
    param([object]$Status)
    $reasons = New-Object System.Collections.Generic.List[string]
    foreach ($axis in @("turntable", "height", "pan", "tilt")) {
        $axisState = Get-AxisState $Status $axis
        if (Test-AxisBusy $axisState) {
            $reasons.Add("$axis busy")
        }
    }
    if (Test-LinkageBusy $Status) { $reasons.Add("linkage busy") }
    if (Test-CaptureBusy $Status) { $reasons.Add("capture busy") }
    return $reasons
}

function Get-PositionError {
    param(
        [string]$Axis,
        [object]$Actual,
        [object]$Target
    )
    $actualNumber = Convert-ToDoubleOrNull $Actual
    $targetNumber = Convert-ToDoubleOrNull $Target
    if (($null -eq $actualNumber) -or ($null -eq $targetNumber)) { return $null }
    if ($Axis -eq "turntable") {
        return [Math]::Round((Normalize-AngleDeg ($actualNumber - $targetNumber)), 4)
    }
    return [Math]::Round(($actualNumber - $targetNumber), 4)
}

function Get-RecentEvents {
    param([object]$Status)
    $events = Get-Prop $Status "events" @()
    $items = @()
    foreach ($event in @($events | Select-Object -First 6)) {
        $items += [ordered]@{
            time = Get-Prop $event "time" ""
            level = Get-Prop $event "level" ""
            message = Get-Prop $event "message" ""
        }
    }
    return $items
}

function New-AxesSummary {
    param([object]$Status)
    $axes = [ordered]@{}
    foreach ($axis in @("turntable", "height", "pan", "tilt")) {
        $axisState = Get-AxisState $Status $axis
        $axes[$axis] = [ordered]@{
            target = Get-Prop $axisState "target" $null
            actual = Get-Prop $axisState "actual" $null
            error = Get-Prop $axisState "error" $null
            moving = Convert-ToBool (Get-Prop $axisState "moving" $false)
            homing = Convert-ToBool (Get-Prop $axisState "homing" $false)
            fault = Convert-ToBool (Get-Prop $axisState "fault" $false)
            fault_latched = Convert-ToBool (Get-Prop $axisState "fault_latched" $false)
            target_confirm_pending = Convert-ToBool (Get-Prop $axisState "target_confirm_pending" $false)
            position_tolerance = Get-Prop $axisState "position_tolerance" $null
            unit = Get-Prop $axisState "unit" ""
        }
    }
    return $axes
}

function New-LinkageSummary {
    param([object]$Status)
    $linkage = Get-Prop $Status "linkage" $null
    return [ordered]@{
        available = Get-Prop $linkage "available" $null
        busy = Convert-ToBool (Get-Prop $linkage "busy" $false)
        state = Get-Prop $linkage "state" $null
        task_state = Get-Prop $linkage "task_state" $null
        capture_index = Get-Prop $linkage "capture_index" $null
        capture_ready_seq = Get-Prop $linkage "capture_ready_seq" $null
        capture_done_seq = Get-Prop $linkage "capture_done_seq" $null
        target_turntable_deg = Convert-MdegToDeg (Get-Prop $linkage "target_turntable_mdeg" $null)
        actual_turntable_deg = Convert-MdegToDeg (Get-Prop $linkage "actual_turntable_mdeg" $null)
        actual_height_mm = Convert-UmToMm (Get-Prop $linkage "actual_height_um" $null)
        actual_pan_deg = Convert-MdegToDeg (Get-Prop $linkage "actual_pan_mdeg" $null)
        actual_tilt_deg = Convert-MdegToDeg (Get-Prop $linkage "actual_tilt_mdeg" $null)
        moving_flags = Get-Prop $linkage "moving_flags" $null
        fault_flags = Get-Prop $linkage "fault_flags" $null
        block_reason = Get-Prop $linkage "block_reason" $null
        error = Get-Prop $linkage "error" $null
    }
}

function New-CaptureSummary {
    param([object]$Status)
    $capture = Get-PathValue $Status @("vision", "capture") $null
    return [ordered]@{
        busy = Convert-ToBool (Get-Prop $capture "busy" $false)
        state = Get-Prop $capture "state" $null
        step = Get-Prop $capture "step" $null
        angle_deg = Get-Prop $capture "angle_deg" $null
        session_dir = Get-Prop $capture "session_dir" $null
        error = Get-Prop $capture "error" $null
        updated_at = Get-Prop $capture "updated_at" $null
    }
}

function New-StatusSummary {
    param([object]$Status)
    $rt = Get-Prop $Status "rtthread" $null
    $runtime = Get-Prop $rt "runtime" $null
    return [ordered]@{
        time = Get-Prop $Status "time" ""
        rtthread = [ordered]@{
            heartbeat = Get-Prop $runtime "heartbeat" $null
            runtime_available = Get-Prop $runtime "available" $null
            stepper_abi = Get-Prop $rt "stepper_abi" ""
            gimbal_abi = Get-Prop $rt "gimbal_abi" ""
            amp = Get-Prop $rt "amp" ""
        }
        linkage = New-LinkageSummary $Status
        capture = New-CaptureSummary $Status
        axes = New-AxesSummary $Status
        recent_events = Get-RecentEvents $Status
    }
}

function Show-Status {
    param([object]$Status)
    $rt = Get-Prop $Status "rtthread" $null
    $runtime = Get-Prop $rt "runtime" $null
    $linkage = Get-Prop $Status "linkage" $null
    $stepperAbi = [string](Get-Prop $rt "stepper_abi" "")
    $gimbalAbi = [string](Get-Prop $rt "gimbal_abi" "")
    $linkageAvailable = Get-Prop $linkage "available" $null
    $linkageLive = ($linkageAvailable -ne $false)
    $stepperLive = ($stepperAbi -eq "live")
    $gimbalLive = (($gimbalAbi -eq "live") -or ($gimbalAbi -eq "linux-serial"))

    Write-Host ("RT heartbeat={0} runtime_available={1}" -f (Get-Prop $runtime "heartbeat" "--"), (Get-Prop $runtime "available" $null))
    Write-Host ("stepper live={0} abi={1}; gimbal live={2} abi={3}; linkage live={4} busy={5} state={6}" -f `
        $stepperLive, $stepperAbi, $gimbalLive, $gimbalAbi, $linkageLive, (Test-LinkageBusy $Status), (Get-Prop $linkage "task_state" (Get-Prop $linkage "state" "")))

    foreach ($axis in @("turntable", "height", "pan", "tilt")) {
        $axisState = Get-AxisState $Status $axis
        Write-Host ("{0}: target={1} actual={2} moving={3} fault={4} unit={5}" -f `
            $axis,
            (Get-Prop $axisState "target" $null),
            (Get-Prop $axisState "actual" $null),
            (Test-AxisBusy $axisState),
            (Convert-ToBool (Get-Prop $axisState "fault" $false)),
            (Get-Prop $axisState "unit" ""))
    }
}

function Write-JsonLine {
    param([object]$Record)
    $json = $Record | ConvertTo-Json -Depth 16 -Compress
    [Console]::Out.WriteLine($json)
}

function Wait-ReadyForCommand {
    $watch = [System.Diagnostics.Stopwatch]::StartNew()
    $lastStatus = $null
    $lastReasons = @()
    while ($watch.ElapsedMilliseconds -le $script:PreflightTimeoutMs) {
        $lastStatus = Invoke-Status
        $lastReasons = @(Get-AllBusyReasons $lastStatus)
        if ($lastReasons.Count -eq 0) {
            return [pscustomobject]@{
                ok = $true
                status = $lastStatus
                reason = ""
            }
        }
        Start-Sleep -Milliseconds $script:PollIntervalMs
    }
    return [pscustomobject]@{
        ok = $false
        status = $lastStatus
        reason = ($lastReasons -join "; ")
    }
}

function New-CommandSpec {
    param(
        [string]$Axis,
        [string]$Command,
        [double]$ExpectedTarget
    )
    return [pscustomobject]@{
        axis = $Axis
        command = $Command
        expected_target = $ExpectedTarget
    }
}

function Get-TurntableCommandSpec {
    param([object]$Status)
    $actual = Get-AxisActual $Status "turntable"
    if ($null -eq $actual) { $actual = 0.0 }
    $delta = 10.0
    if (($actual -gt 0.0) -or ($actual -gt 170.0)) { $delta = -10.0 }
    if ($actual -lt -170.0) { $delta = 10.0 }
    $command = "turntable-rel-10"
    if ($delta -lt 0.0) { $command = "turntable-rel--10" }
    return New-CommandSpec "turntable" $command (Normalize-AngleDeg ($actual + $delta))
}

function Get-HeightCommandSpec {
    param([object]$Status)
    $actual = Get-AxisActual $Status "height"
    if ($null -eq $actual) { $actual = 0.0 }
    $delta = 25.0
    if (($actual -ge 374.0) -or (($actual -gt 200.0) -and ($actual -gt 25.0))) {
        $delta = -25.0
    }
    $command = "height-up-25"
    if ($delta -lt 0.0) { $command = "height-down-25" }
    return New-CommandSpec "height" $command (Clamp-Double ($actual + $delta) 0.0 399.0 $actual)
}

function Get-PanCommandSpec {
    param([object]$Status)
    $actual = Get-AxisActual $Status "pan"
    if ($null -eq $actual) { $actual = 0.0 }
    $height = Get-AxisActual $Status "height"
    if ($null -eq $height) { $height = 399.0 }
    $tilt = Get-AxisActual $Status "tilt"
    if ($null -eq $tilt) { $tilt = 90.0 }
    if (($height -le 20.0) -and ($tilt -le 5.0) -and ([Math]::Abs($actual) -gt 30.0)) {
        return New-CommandSpec "pan" "gimbal-0" 0.0
    }
    $delta = 5.0
    if (($actual -gt 0.0) -or ($actual -ge 175.0)) { $delta = -5.0 }
    if ($actual -le -175.0) { $delta = 5.0 }
    $command = "gimbal-5"
    if ($delta -lt 0.0) { $command = "gimbal--5" }
    return New-CommandSpec "pan" $command (Clamp-Double ($actual + $delta) -180.0 180.0 $actual)
}

function Get-TiltCommandSpec {
    param([object]$Status)
    $actual = Get-AxisActual $Status "tilt"
    if ($null -eq $actual) { $actual = 0.0 }
    $height = Get-AxisActual $Status "height"
    if ($null -eq $height) { $height = 399.0 }
    if (($height -le 20.0) -and ($actual -lt 0.0)) {
        return New-CommandSpec "tilt" "tilt-0" 0.0
    }
    $delta = 5.0
    if ($actual -ge 175.0) {
        $delta = -5.0
    } elseif (($height -gt 20.0) -and ($actual -gt 20.0)) {
        $delta = -5.0
    }
    $command = "tilt-5"
    if ($delta -lt 0.0) { $command = "tilt--5" }
    return New-CommandSpec "tilt" $command (Clamp-Double ($actual + $delta) -180.0 180.0 $actual)
}

function Resolve-TargetFromResponse {
    param(
        [object]$Response,
        [string]$Axis,
        [double]$Fallback
    )
    foreach ($path in @(
        @("results", $Axis, "target"),
        @("control", $Axis),
        @("motion", $Axis, "target")
    )) {
        $value = Convert-ToDoubleOrNull (Get-PathValue $Response $path $null)
        if ($null -ne $value) { return $value }
    }
    return $Fallback
}

function Get-ActionFailureText {
    param(
        [object]$Response,
        [string]$Axis
    )
    $parts = New-Object System.Collections.Generic.List[string]
    $axisResult = Get-PathValue $Response @("results", $Axis) $null
    foreach ($value in @(
        (Get-Prop $Response "error" $null),
        (Get-Prop $Response "warning" $null),
        (Get-Prop $Response "message" $null),
        (Get-Prop $axisResult "error" $null),
        (Get-Prop $axisResult "warning" $null),
        (Get-Prop $axisResult "note" $null),
        (Get-Prop $axisResult "skipped" $null)
    )) {
        if (($null -ne $value) -and (-not [string]::IsNullOrWhiteSpace([string]$value))) {
            $parts.Add([string]$value)
        }
    }
    foreach ($name in @("errors", "warnings")) {
        foreach ($item in @((Get-Prop $Response $name @()))) {
            if (($null -ne $item) -and (-not [string]::IsNullOrWhiteSpace([string]$item))) {
                $parts.Add([string]$item)
            }
        }
    }
    if ($parts.Count -eq 0) { return "action was rejected or not accepted" }
    return ($parts -join "; ")
}

function Test-ActionAcceptedForAxis {
    param(
        [object]$Response,
        [string]$Axis
    )
    if ($null -eq $Response) { return $false }
    if ((Get-Prop $Response "ok" $true) -eq $false) { return $false }
    $state = ([string](Get-Prop $Response "state" "")).ToLowerInvariant()
    if ($state -eq "busy") { return $false }
    $axisResult = Get-PathValue $Response @("results", $Axis) $null
    if ($null -ne $axisResult) {
        if ((Get-Prop $axisResult "ok" $true) -eq $false) { return $false }
        if (Get-Prop $axisResult "skipped" $null) { return $false }
        $axisState = ([string](Get-Prop $axisResult "state" "")).ToLowerInvariant()
        if ($axisState -eq "busy") { return $false }
    }
    return $true
}

function Test-AxisReached {
    param(
        [object]$Status,
        [string]$Axis,
        [double]$ExpectedTarget
    )
    $axisState = Get-AxisState $Status $Axis
    if ($null -eq $axisState) {
        return [pscustomobject]@{
            ok = $false
            done = $true
            actual = $null
            target = $ExpectedTarget
            error = $null
            failure = "axis state missing"
        }
    }

    $actual = Get-AxisActual $Status $Axis
    $target = $ExpectedTarget
    $errorValue = Get-PositionError $Axis $actual $target
    $busy = Test-AxisBusy $axisState
    $fault = Convert-ToBool (Get-Prop $axisState "fault" $false)
    $pending = Convert-ToBool (Get-Prop $axisState "target_confirm_pending" $false)
    $tolerance = Get-AxisTolerance $axisState $Axis

    $withinTolerance = $false
    if ($null -ne $errorValue) {
        $withinTolerance = ([Math]::Abs($errorValue) -le $tolerance)
    }
    $ok = (($null -ne $actual) -and (-not $busy) -and (-not $fault) -and (-not $pending) -and $withinTolerance)
    $failure = ""
    if ($fault) { $failure = "axis fault" }
    elseif ($pending) { $failure = "target confirmation pending" }
    elseif (-not $withinTolerance) { $failure = "target not reached" }

    return [pscustomobject]@{
        ok = $ok
        done = ($ok -or $fault)
        actual = $actual
        target = $target
        error = $errorValue
        failure = $failure
    }
}

function New-AxisRecord {
    param(
        [string]$Axis,
        [string]$Command,
        [object]$BeforeActual,
        [object]$Target,
        [object]$Actual,
        [object]$ErrorValue,
        [int64]$ElapsedMs,
        [bool]$Ok,
        [object]$Status,
        [string]$Failure = "",
        [object]$ActionResponse = $null
    )
    $summary = New-StatusSummary $Status
    if ($Failure) { $summary["failure"] = $Failure }
    if ($null -ne $ActionResponse) {
        $summary["action_response"] = [ordered]@{
            ok = Get-Prop $ActionResponse "ok" $null
            action = Get-Prop $ActionResponse "action" $null
            state = Get-Prop $ActionResponse "state" $null
            accepted = Get-Prop $ActionResponse "accepted" $null
            background = Get-Prop $ActionResponse "background" $null
            error = Get-Prop $ActionResponse "error" $null
            warning = Get-Prop $ActionResponse "warning" $null
            busy_action = Get-Prop $ActionResponse "busy_action" $null
            errors = Get-Prop $ActionResponse "errors" @()
            warnings = Get-Prop $ActionResponse "warnings" @()
        }
    }

    return [ordered]@{
        axis = $Axis
        command = $Command
        before_actual = $BeforeActual
        target = $Target
        actual = $Actual
        error = $ErrorValue
        elapsed_ms = $ElapsedMs
        ok = $Ok
        raw_status_summary = $summary
    }
}

function Invoke-MotionCommand {
    param(
        [object]$Spec,
        [int]$TimeoutMs = $script:AxisTimeoutMs
    )
    $ready = Wait-ReadyForCommand
    $beforeStatus = $ready.status
    $beforeActual = Get-AxisActual $beforeStatus $Spec.axis

    if (-not $ready.ok) {
        $script:HadFailure = $true
        Write-JsonLine (New-AxisRecord $Spec.axis $Spec.command $beforeActual $Spec.expected_target $beforeActual (Get-PositionError $Spec.axis $beforeActual $Spec.expected_target) 0 $false $beforeStatus ("preflight busy; command not sent: " + $ready.reason))
        return
    }

    $beforeAxisState = Get-AxisState $beforeStatus $Spec.axis
    if (Convert-ToBool (Get-Prop $beforeAxisState "fault" $false)) {
        $script:HadFailure = $true
        Write-JsonLine (New-AxisRecord $Spec.axis $Spec.command $beforeActual $Spec.expected_target $beforeActual (Get-PositionError $Spec.axis $beforeActual $Spec.expected_target) 0 $false $beforeStatus "preflight axis fault; command not sent")
        return
    }

    $watch = [System.Diagnostics.Stopwatch]::StartNew()
    $response = $null
    try {
        $response = Invoke-DashboardAction $Spec.command
    } catch {
        $statusAfterError = Invoke-Status
        $actualAfterError = Get-AxisActual $statusAfterError $Spec.axis
        $script:HadFailure = $true
        Write-JsonLine (New-AxisRecord $Spec.axis $Spec.command $beforeActual $Spec.expected_target $actualAfterError (Get-PositionError $Spec.axis $actualAfterError $Spec.expected_target) $watch.ElapsedMilliseconds $false $statusAfterError ("POST /api/action failed: " + $_.Exception.Message))
        return
    }

    if (-not (Test-ActionAcceptedForAxis $response $Spec.axis)) {
        $statusAfterReject = Invoke-Status
        $actualAfterReject = Get-AxisActual $statusAfterReject $Spec.axis
        $failure = Get-ActionFailureText $response $Spec.axis
        $script:HadFailure = $true
        Write-JsonLine (New-AxisRecord $Spec.axis $Spec.command $beforeActual $Spec.expected_target $actualAfterReject (Get-PositionError $Spec.axis $actualAfterReject $Spec.expected_target) $watch.ElapsedMilliseconds $false $statusAfterReject $failure $response)
        return
    }

    $expectedTarget = Resolve-TargetFromResponse $response $Spec.axis $Spec.expected_target
    $lastStatus = $null
    $lastCheck = $null
    while ($watch.ElapsedMilliseconds -le $TimeoutMs) {
        $lastStatus = Invoke-Status
        $lastCheck = Test-AxisReached $lastStatus $Spec.axis $expectedTarget
        if ($lastCheck.ok) {
            Write-JsonLine (New-AxisRecord $Spec.axis $Spec.command $beforeActual $lastCheck.target $lastCheck.actual $lastCheck.error $watch.ElapsedMilliseconds $true $lastStatus "" $response)
            return
        }
        if ($lastCheck.done -and (-not $lastCheck.ok)) {
            $script:HadFailure = $true
            Write-JsonLine (New-AxisRecord $Spec.axis $Spec.command $beforeActual $lastCheck.target $lastCheck.actual $lastCheck.error $watch.ElapsedMilliseconds $false $lastStatus $lastCheck.failure $response)
            return
        }
        Start-Sleep -Milliseconds $script:PollIntervalMs
    }

    if ($null -eq $lastStatus) { $lastStatus = Invoke-Status }
    if ($null -eq $lastCheck) { $lastCheck = Test-AxisReached $lastStatus $Spec.axis $expectedTarget }
    $script:HadFailure = $true
    Write-JsonLine (New-AxisRecord $Spec.axis $Spec.command $beforeActual $lastCheck.target $lastCheck.actual $lastCheck.error $watch.ElapsedMilliseconds $false $lastStatus ("timeout waiting for target reached: " + $lastCheck.failure) $response)
}

function Get-Scan4ActualObject {
    param([object]$Status)
    return [ordered]@{
        turntable = Get-AxisActual $Status "turntable"
        height = Get-AxisActual $Status "height"
        pan = Get-AxisActual $Status "pan"
        tilt = Get-AxisActual $Status "tilt"
    }
}

function Get-Scan4TargetObject {
    param([object]$Status)
    $linkage = Get-Prop $Status "linkage" $null
    $capture = Get-PathValue $Status @("vision", "capture") $null
    return [ordered]@{
        capture_angle_deg = Get-Prop $capture "angle_deg" $null
        linkage_target_turntable_deg = Convert-MdegToDeg (Get-Prop $linkage "target_turntable_mdeg" $null)
        linkage_capture_index = Get-Prop $linkage "capture_index" $null
        linkage_task_state = Get-Prop $linkage "task_state" (Get-Prop $linkage "state" $null)
    }
}

function Get-Scan4FailureText {
    param(
        [object]$Status,
        [object]$Response = $null
    )
    $capture = New-CaptureSummary $Status
    $linkage = New-LinkageSummary $Status
    $parts = New-Object System.Collections.Generic.List[string]
    foreach ($value in @(
        (Get-Prop $Response "error" $null),
        (Get-Prop $Response "warning" $null),
        $capture.error,
        $linkage.error
    )) {
        if (($null -ne $value) -and (-not [string]::IsNullOrWhiteSpace([string]$value))) {
            $parts.Add([string]$value)
        }
    }
    foreach ($event in @(Get-RecentEvents $Status)) {
        $level = [string]$event.level
        $message = [string]$event.message
        if (($level -eq "error") -or ($message -match "(failed|failure|fault|timeout|error|stopped|rejected)")) {
            $parts.Add($message)
        }
    }
    if ($parts.Count -eq 0) { return "scan4 did not reach complete state" }
    return ($parts -join "; ")
}

function Invoke-Scan4Command {
    $ready = Wait-ReadyForCommand
    $beforeStatus = $ready.status
    $beforeActual = Get-Scan4ActualObject $beforeStatus
    $beforeCapture = New-CaptureSummary $beforeStatus
    $beforeCaptureSessionDir = [string]$beforeCapture.session_dir

    if (-not $ready.ok) {
        $script:HadFailure = $true
        Write-JsonLine (New-AxisRecord "scan4" "scan-4" $beforeActual (Get-Scan4TargetObject $beforeStatus) (Get-Scan4ActualObject $beforeStatus) ("preflight busy; command not sent: " + $ready.reason) 0 $false $beforeStatus)
        return
    }

    $watch = [System.Diagnostics.Stopwatch]::StartNew()
    $response = $null
    try {
        $response = Invoke-DashboardAction "scan-4"
    } catch {
        $statusAfterError = Invoke-Status
        $script:HadFailure = $true
        Write-JsonLine (New-AxisRecord "scan4" "scan-4" $beforeActual (Get-Scan4TargetObject $statusAfterError) (Get-Scan4ActualObject $statusAfterError) ("POST /api/action failed: " + $_.Exception.Message) $watch.ElapsedMilliseconds $false $statusAfterError)
        return
    }

    if (((Get-Prop $response "ok" $true) -eq $false) -or (([string](Get-Prop $response "state" "")).ToLowerInvariant() -eq "busy")) {
        $statusAfterReject = Invoke-Status
        $script:HadFailure = $true
        Write-JsonLine (New-AxisRecord "scan4" "scan-4" $beforeActual (Get-Scan4TargetObject $statusAfterReject) (Get-Scan4ActualObject $statusAfterReject) (Get-ActionFailureText $response "scan4") $watch.ElapsedMilliseconds $false $statusAfterReject "" $response)
        return
    }

    $lastStatus = $null
    $sawFreshStart = $false
    $activeSessionDir = ""
    while ($watch.ElapsedMilliseconds -le $script:Scan4TimeoutMs) {
        $lastStatus = Invoke-Status
        $capture = New-CaptureSummary $lastStatus
        $linkage = New-LinkageSummary $lastStatus
        $state = ([string]$capture.state).Trim().ToLowerInvariant()
        $busy = (Test-CaptureBusy $lastStatus) -or (Test-LinkageBusy $lastStatus)
        $captureSessionDir = [string]$capture.session_dir
        $sessionChanged = (
            ($captureSessionDir -ne "") -and
            ($captureSessionDir -ne $beforeCaptureSessionDir)
        )
        if ($sessionChanged -or (($state -in @("running", "busy", "working", "accepted")) -and $busy)) {
            $sawFreshStart = $true
            if ($sessionChanged) { $activeSessionDir = $captureSessionDir }
        }
        $terminalBelongsToScan = (
            $sawFreshStart -and
            $sessionChanged -and
            (($activeSessionDir -eq "") -or ($captureSessionDir -eq $activeSessionDir))
        )
        $linkageComplete = (
            (-not $busy) -and
            ([int]$linkage.task_state -eq 8) -and
            ([int]$linkage.capture_index -eq 4) -and
            ([int]$linkage.capture_ready_seq -eq 4) -and
            ([int]$linkage.capture_done_seq -eq 4) -and
            ([int]$linkage.fault_flags -eq 0)
        )
        if ($terminalBelongsToScan -and $linkageComplete -and ($state -in @("complete", "completed", "done", "ready", "captured"))) {
            Write-JsonLine (New-AxisRecord "scan4" "scan-4" $beforeActual (Get-Scan4TargetObject $lastStatus) (Get-Scan4ActualObject $lastStatus) "" $watch.ElapsedMilliseconds $true $lastStatus "" $response)
            return
        }
        if ($terminalBelongsToScan -and (-not $busy) -and ($state -in @("error", "failed", "failure", "unavailable"))) {
            $failure = Get-Scan4FailureText $lastStatus $response
            $script:HadFailure = $true
            Write-JsonLine (New-AxisRecord "scan4" "scan-4" $beforeActual (Get-Scan4TargetObject $lastStatus) (Get-Scan4ActualObject $lastStatus) $failure $watch.ElapsedMilliseconds $false $lastStatus "" $response)
            return
        }
        if ((-not $busy) -and ($watch.ElapsedMilliseconds -gt $script:ScanStartGraceMs) -and ($state -notin @("running", "busy", "working", "accepted"))) {
            $failure = Get-Scan4FailureText $lastStatus $response
            $script:HadFailure = $true
            Write-JsonLine (New-AxisRecord "scan4" "scan-4" $beforeActual (Get-Scan4TargetObject $lastStatus) (Get-Scan4ActualObject $lastStatus) $failure $watch.ElapsedMilliseconds $false $lastStatus "" $response)
            return
        }
        Start-Sleep -Milliseconds $script:ScanPollIntervalMs
    }

    if ($null -eq $lastStatus) { $lastStatus = Invoke-Status }
    $failureText = "timeout waiting for scan4 complete"
    $script:HadFailure = $true
    Write-JsonLine (New-AxisRecord "scan4" "scan-4" $beforeActual (Get-Scan4TargetObject $lastStatus) (Get-Scan4ActualObject $lastStatus) $failureText $watch.ElapsedMilliseconds $false $lastStatus)
}

Write-Host ("BaseUrl={0}; Mode={1}; Repeat={2}" -f $BaseUrl, $Mode, $Repeat)
$initialStatus = Invoke-Status
Show-Status $initialStatus

if ($Mode -eq "status") {
    for ($i = 2; $i -le $Repeat; $i++) {
        Start-Sleep -Milliseconds 500
        Write-Host ("status repeat {0}/{1}" -f $i, $Repeat)
        Show-Status (Invoke-Status)
    }
    exit 0
}

for ($i = 1; $i -le $Repeat; $i++) {
    Write-Host ("motion repeat {0}/{1}: {2}" -f $i, $Repeat, $Mode)
    if ($Mode -eq "turntable") {
        Invoke-MotionCommand (Get-TurntableCommandSpec (Invoke-Status))
    } elseif ($Mode -eq "height") {
        Invoke-MotionCommand (Get-HeightCommandSpec (Invoke-Status))
    } elseif ($Mode -eq "gimbal") {
        Invoke-MotionCommand (Get-PanCommandSpec (Invoke-Status))
        Invoke-MotionCommand (Get-TiltCommandSpec (Invoke-Status))
    } elseif ($Mode -eq "scan4") {
        Invoke-Scan4Command
    }
}

if ($script:HadFailure) {
    exit 1
}
exit 0
