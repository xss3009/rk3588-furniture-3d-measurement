$ErrorActionPreference = 'Stop'

function Throw-TelemetryMissing {
    param(
        [string]$Path,
        [string]$Detail
    )

    throw [System.IO.InvalidDataException]::new("telemetry_missing: $Path $Detail")
}

function Get-RequiredTelemetryProperty {
    param(
        [object]$Object,
        [string]$Name,
        [string]$Path
    )

    if ($null -eq $Object) {
        Throw-TelemetryMissing -Path $Path -Detail 'parent object is null'
    }
    $property = $Object.PSObject.Properties[$Name]
    if (($null -eq $property) -or ($null -eq $property.Value)) {
        Throw-TelemetryMissing -Path "$Path.$Name" -Detail 'field is absent or null'
    }
    return $property.Value
}

function Test-JsonNumericValue {
    param([object]$Value)

    return (
        $Value -is [byte] -or
        $Value -is [sbyte] -or
        $Value -is [int16] -or
        $Value -is [uint16] -or
        $Value -is [int32] -or
        $Value -is [uint32] -or
        $Value -is [int64] -or
        $Value -is [uint64] -or
        $Value -is [single] -or
        $Value -is [double] -or
        $Value -is [decimal]
    )
}

function Get-RequiredNumericTelemetry {
    param(
        [object]$Object,
        [string]$Name,
        [string]$Path
    )

    $value = Get-RequiredTelemetryProperty -Object $Object -Name $Name -Path $Path
    if (-not (Test-JsonNumericValue -Value $value)) {
        Throw-TelemetryMissing -Path "$Path.$Name" -Detail "expected JSON number, got $($value.GetType().FullName)"
    }
    return $value
}

function Get-RequiredBooleanTelemetry {
    param(
        [object]$Object,
        [string]$Name,
        [string]$Path
    )

    $value = Get-RequiredTelemetryProperty -Object $Object -Name $Name -Path $Path
    if ($value -isnot [bool]) {
        Throw-TelemetryMissing -Path "$Path.$Name" -Detail "expected JSON boolean, got $($value.GetType().FullName)"
    }
    return [bool]$value
}

function ConvertTo-HeightTelemetry {
    param([Parameter(Mandatory)][object]$Status)

    $rtthread = Get-RequiredTelemetryProperty -Object $Status -Name 'rtthread' -Path 'status'
    $stepperAbi = Get-RequiredTelemetryProperty -Object $rtthread -Name 'stepper_abi' -Path 'status.rtthread'
    if (($stepperAbi -isnot [string]) -or ($stepperAbi -ne 'live')) {
        Throw-TelemetryMissing -Path 'status.rtthread.stepper_abi' -Detail "expected live, got $stepperAbi"
    }
    $runtime = Get-RequiredTelemetryProperty -Object $rtthread -Name 'runtime' -Path 'status.rtthread'
    $motion = Get-RequiredTelemetryProperty -Object $Status -Name 'motion' -Path 'status'
    $height = Get-RequiredTelemetryProperty -Object $motion -Name 'height' -Path 'status.motion'

    return [pscustomobject]@{
        board_status = $Status
        target = [double](Get-RequiredNumericTelemetry -Object $height -Name 'target' -Path 'status.motion.height')
        actual = [double](Get-RequiredNumericTelemetry -Object $height -Name 'actual' -Path 'status.motion.height')
        error = [double](Get-RequiredNumericTelemetry -Object $height -Name 'error' -Path 'status.motion.height')
        moving = Get-RequiredBooleanTelemetry -Object $height -Name 'moving' -Path 'status.motion.height'
        homing = Get-RequiredBooleanTelemetry -Object $height -Name 'homing' -Path 'status.motion.height'
        fault = Get-RequiredBooleanTelemetry -Object $height -Name 'fault' -Path 'status.motion.height'
        zero_valid = Get-RequiredBooleanTelemetry -Object $height -Name 'zero_valid' -Path 'status.motion.height'
        last_result = [int](Get-RequiredNumericTelemetry -Object $height -Name 'last_result' -Path 'status.motion.height')
        last_error = [int](Get-RequiredNumericTelemetry -Object $height -Name 'last_error' -Path 'status.motion.height')
        mks_status = [int](Get-RequiredNumericTelemetry -Object $height -Name 'mks_status' -Path 'status.motion.height')
        can_error_count = [int64](Get-RequiredNumericTelemetry -Object $height -Name 'can_error_count' -Path 'status.motion.height')
        command_seq = [int64](Get-RequiredNumericTelemetry -Object $height -Name 'command_seq' -Path 'status.motion.height')
        command_ack = [int64](Get-RequiredNumericTelemetry -Object $height -Name 'command_ack' -Path 'status.motion.height')
        heartbeat = [int64](Get-RequiredNumericTelemetry -Object $runtime -Name 'heartbeat' -Path 'status.rtthread.runtime')
        boot_count = [int64](Get-RequiredNumericTelemetry -Object $runtime -Name 'boot_count' -Path 'status.rtthread.runtime')
    }
}

function Test-HeightIdleSamples {
    param(
        [Parameter(Mandatory)][object[]]$Samples,
        [int]$MinimumSamples = 3,
        [switch]$RequireZeroValid
    )

    if ($Samples.Count -lt $MinimumSamples) {
        throw "telemetry_missing: idle preflight requires at least $MinimumSamples consecutive samples"
    }

    $first = $Samples[0]
    $previousHeartbeat = [int64]$first.heartbeat - 1
    foreach ($sample in $Samples) {
        if ([int64]$sample.heartbeat -le $previousHeartbeat) {
            throw 'telemetry_stale: heartbeat did not strictly increase across idle samples'
        }
        if ([int64]$sample.boot_count -ne [int64]$first.boot_count) {
            throw 'telemetry_reset: boot_count changed across idle samples'
        }
        if ([int64]$sample.command_seq -ne [int64]$sample.command_ack) {
            throw 'telemetry_pending: command_seq and command_ack differ during idle preflight'
        }
        if ([int64]$sample.can_error_count -ne 0) {
            throw "can_error_count: idle preflight counter=$($sample.can_error_count)"
        }
        if ($sample.moving -or $sample.homing -or $sample.fault) {
            throw 'axis_not_idle: moving, homing, or fault is active'
        }
        if ($RequireZeroValid -and -not $sample.zero_valid) {
            throw 'zero_invalid: height zero is not valid'
        }
        $previousHeartbeat = [int64]$sample.heartbeat
    }

    return $Samples
}
