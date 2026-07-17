$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$stepperPath = Join-Path $root 'applications/rtpa_stepper.c'
$mksPath = Join-Path $root 'applications/rtpa_mks_servo_can.c'
$stepper = Get-Content -Raw -LiteralPath $stepperPath
$mks = Get-Content -Raw -LiteralPath $mksPath
$failures = [System.Collections.Generic.List[string]]::new()

function Add-Failure([string]$Message) {
    $script:failures.Add($Message)
}

function Get-Slice(
    [string]$Text,
    [string]$Start,
    [string]$End,
    [string]$Description
) {
    $startIndex = $Text.LastIndexOf($Start)
    if ($startIndex -lt 0) { throw "$Description start marker is missing." }
    $endIndex = $Text.IndexOf($End, $startIndex + $Start.Length)
    if ($endIndex -lt 0) { throw "$Description end marker is missing." }
    return $Text.Substring($startIndex, $endIndex - $startIndex)
}

function Split-CArguments([string]$Text) {
    $arguments = [System.Collections.Generic.List[string]]::new()
    $depth = 0
    $start = 0
    $quote = [char]0
    $escaped = $false
    for ($index = 0; $index -lt $Text.Length; $index++) {
        $ch = $Text[$index]
        if ($quote -ne [char]0) {
            if ($escaped) {
                $escaped = $false
            } elseif ($ch -eq '\') {
                $escaped = $true
            } elseif ($ch -eq $quote) {
                $quote = [char]0
            }
            continue
        }
        if (($ch -eq '"') -or ($ch -eq "'")) {
            $quote = $ch
        } elseif ($ch -eq '(') {
            $depth++
        } elseif ($ch -eq ')') {
            $depth--
        } elseif (($ch -eq ',') -and ($depth -eq 0)) {
            $arguments.Add($Text.Substring($start, $index - $start).Trim())
            $start = $index + 1
        }
    }
    $arguments.Add($Text.Substring($start).Trim())
    return $arguments.ToArray()
}

function Get-CFunctionCalls([string]$Text, [string]$Name) {
    $calls = [System.Collections.Generic.List[object]]::new()
    $pattern = "\b$([regex]::Escape($Name))\s*\("
    foreach ($match in [regex]::Matches($Text, $pattern)) {
        $lineStart = $Text.LastIndexOf("`n", [Math]::Max(0, $match.Index - 1)) + 1
        $prefix = $Text.Substring($lineStart, $match.Index - $lineStart)
        if ($prefix -match '^\s*(?:static\s+)?(?:int|void|rt_\w+)\s+$') {
            continue
        }
        $open = $Text.IndexOf('(', $match.Index)
        $depth = 1
        $quote = [char]0
        $escaped = $false
        $close = -1
        for ($index = $open + 1; $index -lt $Text.Length; $index++) {
            $ch = $Text[$index]
            if ($quote -ne [char]0) {
                if ($escaped) {
                    $escaped = $false
                } elseif ($ch -eq '\') {
                    $escaped = $true
                } elseif ($ch -eq $quote) {
                    $quote = [char]0
                }
                continue
            }
            if (($ch -eq '"') -or ($ch -eq "'")) {
                $quote = $ch
            } elseif ($ch -eq '(') {
                $depth++
            } elseif ($ch -eq ')') {
                $depth--
                if ($depth -eq 0) {
                    $close = $index
                    break
                }
            }
        }
        if ($close -lt 0) { throw "Unterminated call to $Name." }
        $argumentText = $Text.Substring($open + 1, $close - $open - 1)
        $calls.Add([pscustomobject]@{
            Index = $match.Index
            End = $close + 1
            Arguments = @(Split-CArguments $argumentText)
        })
    }
    return $calls.ToArray()
}

function Test-OrderedMarkers([string]$Text, [string[]]$Markers) {
    $offset = 0
    foreach ($marker in $Markers) {
        $index = $Text.IndexOf($marker, $offset)
        if ($index -lt 0) { return $false }
        $offset = $index + $marker.Length
    }
    return $true
}

$homeCommand = Get-Slice $stepper `
    'static rt_uint32_t rtpa_stepper_home_locked' `
    'static rt_uint32_t rtpa_stepper_set_zero_locked' `
    'linear HOME'
$linearStart = $homeCommand.IndexOf('/* Linear mechanical origin HOME')
if ($linearStart -lt 0) { throw 'Linear HOME branch marker is missing.' }
$linear = $homeCommand.Substring($linearStart)

$replyCalls = @(Get-CFunctionCalls $stepper 'rtpa_stepper_set_reply_mode_locked')
foreach ($call in $replyCalls) {
    if ($call.Arguments.Count -ne 6) {
        Add-Failure "Reply-mode helper call at offset $($call.Index) must have six arguments."
    }
}
$provisionalCalls = @($replyCalls | Where-Object {
    ($_.Arguments.Count -eq 6) -and ($_.Arguments[4] -eq 'RT_TRUE')
})
$restoreStart = $stepper.LastIndexOf('static rt_bool_t rtpa_stepper_restore_normal_reply_mode_locked')
$restoreEnd = $stepper.IndexOf('static void rtpa_stepper_fail_motion_locked', $restoreStart)
$homeStart = $stepper.LastIndexOf('static rt_uint32_t rtpa_stepper_home_locked')
$homeEnd = $stepper.IndexOf('static rt_uint32_t rtpa_stepper_set_zero_locked', $homeStart)
$restoreCalls = @($replyCalls | Where-Object {
    ($_.Index -gt $restoreStart) -and ($_.Index -lt $restoreEnd)
})
if ($restoreCalls.Count -ne 0) {
    Add-Failure 'HOME mode00 restore must not enter the generic retrying reply-mode helper.'
}
$homeCleanupCalls = @(Get-CFunctionCalls $stepper 'rtpa_mks_servo_can_restore_home_reply_mode_once' | Where-Object {
    ($_.Index -gt $restoreStart) -and ($_.Index -lt $restoreEnd)
})
if (($homeCleanupCalls.Count -ne 1) -or
    ($homeCleanupCalls[0].Arguments.Count -ne 2)) {
    Add-Failure 'HOME mode00 restore must make exactly one dedicated 8C(1,0) cleanup attempt.'
}
$restoreText = $stepper.Substring($restoreStart, $restoreEnd - $restoreStart)
if ($restoreText -notmatch 'ret\s*==\s*-RT_ETIMEOUT[\s\S]{0,500}rtpa_stepper_invalidate_reply_mode_locked[\s\S]{0,300}home_active_report_enabled\s*=\s*RT_FALSE[\s\S]{0,500}return\s+RT_TRUE') {
    Add-Failure 'HOME mode00 timeout must warn, invalidate cache/ownership, and remain non-blocking.'
}
foreach ($call in $provisionalCalls) {
    $isRecovery = ($call.Index -gt $homeStart) -and ($call.Index -lt $homeEnd) -and
        ($call.Arguments[5] -eq '"home-f1-recover"')
    if (-not $isRecovery) {
        Add-Failure "Provisional reply-mode call is outside HOME F1 recovery; first argument was '$($call.Arguments[0])'."
    }
}
if ($provisionalCalls.Count -ne 1) {
    Add-Failure "Only HOME F1 recovery may accept provisional mode00; found $($provisionalCalls.Count) calls."
}

foreach ($probeFirstArgument in @('motor_id', 'RTPA_STEPPER_MOTOR_LINEAR', 'g_axis', '(motor_id + 1U)')) {
    $probe = "void probe(void) { rtpa_stepper_set_reply_mode_locked($probeFirstArgument, RT_TRUE, RT_FALSE, RT_FALSE, RT_TRUE, `"bad-provisional`" ); }"
    $probeCalls = @(Get-CFunctionCalls $probe 'rtpa_stepper_set_reply_mode_locked')
    if (($probeCalls.Count -ne 1) -or ($probeCalls[0].Arguments[0] -ne $probeFirstArgument) -or
        ($probeCalls[0].Arguments[4] -ne 'RT_TRUE')) {
        throw "Call parser failed the varied-first-argument probe: $probeFirstArgument"
    }
}

$replyHelperStart = $stepper.LastIndexOf('static int rtpa_stepper_set_reply_mode_locked')
$replyHelperEnd = $stepper.IndexOf('static rt_bool_t rtpa_stepper_restore_normal_reply_mode_locked', $replyHelperStart)
$confirmedCalls = @(Get-CFunctionCalls $stepper 'rtpa_mks_servo_can_set_reply_mode_confirmed')
if (($confirmedCalls.Count -ne 1) -or ($confirmedCalls[0].Index -le $replyHelperStart) -or
    ($confirmedCalls[0].Index -ge $replyHelperEnd)) {
    Add-Failure 'The private confirmed 8CH API may only be called inside rtpa_stepper_set_reply_mode_locked.'
}
if (@(Get-CFunctionCalls $stepper 'rtpa_mks_servo_can_set_reply_mode').Count -ne 0) {
    Add-Failure 'rtpa_stepper.c must not bypass the reply-mode helper through the public unconfirmed 8CH wrapper.'
}

$privateMksHelpers = @(
    'rtpa_mks_write_frame',
    'rtpa_mks_send_checked_once_locked',
    'rtpa_mks_read_frame',
    'rtpa_mks_drain_rx_locked',
    'rtpa_mks_verify_home_limit_readback_locked',
    'rtpa_mks_send_home_limit_checked'
)
foreach ($sourceFile in Get-ChildItem -LiteralPath (Join-Path $root 'applications') -File -Filter '*.c') {
    if ($sourceFile.FullName -eq $mksPath) { continue }
    $otherSource = Get-Content -Raw -LiteralPath $sourceFile.FullName
    foreach ($helperName in $privateMksHelpers) {
        if ($otherSource -match "\b$([regex]::Escape($helperName))\s*\(") {
            Add-Failure "$($sourceFile.Name) illegally calls private MKS helper $helperName."
        }
    }
}
$privateReadbackOwnerStart = $mks.IndexOf('static int rtpa_mks_send_home_limit_checked')
$privateReadbackOwnerEnd = $mks.IndexOf('int rtpa_mks_servo_can_init', $privateReadbackOwnerStart)
$privateReadbackCalls = @(Get-CFunctionCalls $mks 'rtpa_mks_verify_home_limit_readback_locked')
if (($privateReadbackOwnerStart -lt 0) -or ($privateReadbackOwnerEnd -le $privateReadbackOwnerStart) -or
    ($privateReadbackCalls.Count -eq 0)) {
    Add-Failure 'Unable to isolate the private 94H readback helper owner.'
} else {
    foreach ($call in $privateReadbackCalls) {
        if (($call.Index -le $privateReadbackOwnerStart) -or
            ($call.Index -ge $privateReadbackOwnerEnd)) {
            Add-Failure 'Private rtpa_mks_verify_home_limit_readback_locked may only be called by rtpa_mks_send_home_limit_checked.'
        }
    }
}

$activeCalls = @(Get-CFunctionCalls $linear 'rtpa_stepper_set_reply_mode_locked' | Where-Object {
    ($_.Arguments.Count -eq 6) -and
    ($_.Arguments[1] -eq 'RT_TRUE') -and
    ($_.Arguments[2] -eq 'RT_TRUE')
})
if ($activeCalls.Count -ne 1) {
    Add-Failure "Linear HOME must contain exactly one active-report 8CH call; found $($activeCalls.Count)."
} else {
    $activeCall = $activeCalls[0]
    if (($activeCall.Arguments[3] -ne 'RT_FALSE') -or
        ($activeCall.Arguments[4] -ne 'RT_FALSE') -or
        ($activeCall.Arguments[5] -ne '"home-active-report"')) {
        Add-Failure 'HOME active-report 8CH must bypass cache and reject provisional/no-ACK success.'
    }
    $ownership = $linear.LastIndexOf('motor->home_active_report_enabled = RT_TRUE', $activeCall.Index)
    if ($ownership -lt 0) {
        Add-Failure 'HOME must claim active-report cleanup ownership before sending 8CH.'
    }
    $first90 = $linear.IndexOf('rtpa_mks_servo_can_set_home_params')
    $gateEnd = if ($first90 -gt $activeCall.End) { $first90 } else { $linear.Length }
    $ackGate = $linear.Substring($activeCall.Index, $gateEnd - $activeCall.Index)
    if ($ackGate -notmatch 'if\s*\(\s*ret\s*!=\s*RT_EOK\s*\)[\s\S]*?goto\s+linear_home_failed') {
        Add-Failure 'HOME must reject active-report 8CH without a real ACK before any 90H/94H/3BH/91H traffic.'
    }
}

if (-not (Test-OrderedMarkers $linear @(
    '"home-active-report"',
    'rtpa_mks_servo_can_set_home_params',
    'rt_thread_mdelay(RTPA_MKS_HOME_PARAM_APPLY_DELAY_MS)',
    'rtpa_mks_servo_can_read_home_limit_once',
    'rtpa_mks_servo_can_set_home_limit_once',
    'rtpa_mks_servo_can_read_home_status',
    'rtpa_mks_servo_can_home_once'
))) {
    Add-Failure 'HOME ordering must be ACKed active 8CH -> 90H -> settle -> 00H/94H readback -> optional one-shot 94H -> 3BH -> single 91H.'
}
if ($linear -match '"home-config-read"') {
    Add-Failure 'HOME must not switch back to mode00 before 90H/94H/3BH after active reporting is ACKed.'
}

$readIndex = $linear.IndexOf('rtpa_mks_servo_can_read_home_limit_once')
$writeIndex = $linear.IndexOf('rtpa_mks_servo_can_set_home_limit_once')
$readbackCalls = @(Get-CFunctionCalls $linear 'rtpa_mks_servo_can_read_home_limit_once')
if (($readbackCalls.Count -ne 1) -or ($readbackCalls[0].Arguments.Count -ne 4)) {
    Add-Failure 'HOME must read persisted 94H values exactly once before deciding whether to write.'
} else {
    $readbackCall = $readbackCalls[0]
    $returnOutput = [regex]::Match($readbackCall.Arguments[1], '^&(?<name>[A-Za-z_][A-Za-z0-9_]*)$')
    $currentOutput = [regex]::Match($readbackCall.Arguments[2], '^&(?<name>[A-Za-z_][A-Za-z0-9_]*)$')
    if (-not $returnOutput.Success -or -not $currentOutput.Success -or
        ($readbackCall.Arguments[3] -ne 'RTPA_MKS_HOME_CONFIG_ACK_TIMEOUT_MS')) {
        Add-Failure 'HOME 00H/94H readback must expose return-count/current outputs with a bounded timeout.'
    } else {
        $returnName = [regex]::Escape($returnOutput.Groups['name'].Value)
        $currentName = [regex]::Escape($currentOutput.Groups['name'].Value)
        $matchingReadbackPattern =
            "if\s*\([\s\S]{0,300}$returnName[\s\S]{0,300}" +
            '(?:RTPA_MKS_LINEAR_HOME_RETRACE_COUNTS|offset)[\s\S]{0,300}' +
            "$currentName[\s\S]{0,300}" +
            '(?:RTPA_MKS_LINEAR_HOME_CURRENT_MA|current_ma)[\s\S]{0,300}\)\s*\{[\s\S]{0,800}' +
            'home_limit_configured_this_boot\s*=\s*RT_TRUE[\s\S]{0,800}\}\s*else\s*\{'
        $matchingReadback = [regex]::Match($linear, $matchingReadbackPattern)
        if (($linear -notmatch 'offset\s*=\s*RTPA_MKS_LINEAR_HOME_RETRACE_COUNTS') -or
            ($linear -notmatch 'current_ma\s*=\s*RTPA_MKS_LINEAR_HOME_CURRENT_MA') -or
            (-not $matchingReadback.Success) -or
            ($writeIndex -le ($matchingReadback.Index + $matchingReadback.Length))) {
            Add-Failure 'A checksum-valid persisted 512/800 readback must mark the boot configured and enter no-write branch.'
        }
    }
}
if (($readIndex -lt 0) -or ($writeIndex -le $readIndex)) {
    Add-Failure 'The optional one-shot 94H write must occur only after the persisted-value readback.'
} else {
    $mismatchGate = $linear.Substring($readIndex, $writeIndex - $readIndex)
    if (($mismatchGate -notmatch 'if\s*\(motor->home_limit_write_attempted_this_boot\)[\s\S]{0,500}goto\s+linear_home_failed') -or
        ($mismatchGate -notmatch 'home_limit_write_attempted_this_boot\s*=\s*RT_TRUE')) {
        Add-Failure 'A mismatched readback must reject a consumed per-boot guard, then latch before one 94H write.'
    }
}
if ([regex]::Matches($linear, 'rtpa_mks_servo_can_set_home_limit_once\s*\(').Count -ne 1) {
    Add-Failure 'Linear HOME must contain exactly one guarded physical 94H write call site.'
}
if ($linear -match 'home_limit_(?:write_attempted|configured)_this_boot\s*=\s*RT_FALSE') {
    Add-Failure 'HOME must not re-arm either per-boot 94H guard.'
}

$recover = Get-Slice $stepper `
    'static rt_bool_t rtpa_stepper_recover_driver_locked' `
    'static rt_uint32_t rtpa_stepper_probe_driver_error_locked' `
    'driver recovery helper'
$recoverModeCalls = @(Get-CFunctionCalls $recover 'rtpa_stepper_set_reply_mode_locked')
$stallRead = $recover.IndexOf('rtpa_mks_servo_can_read_stall_status')
if (($recoverModeCalls.Count -ne 1) -or ($stallRead -le $recoverModeCalls[0].End)) {
    Add-Failure 'Unable to isolate recovery mode00 handling before later CAN I/O.'
} else {
    $modeGate = $recover.Substring(
        $recoverModeCalls[0].End,
        $stallRead - $recoverModeCalls[0].End)
    if ($modeGate -notmatch 'if\s*\(ret\s*!=\s*RT_EOK\)[\s\S]{0,800}last_result\s*=\s*RTPA_STEPPER_RESULT_HW_ERROR[\s\S]{0,800}initialized\s*=\s*RT_FALSE[\s\S]{0,500}rtpa_stepper_status_write[\s\S]{0,500}return\s+RT_FALSE') {
        Add-Failure 'Recovery mode00 failure must publish a hardware fault and return false before later CAN I/O.'
    }
    if ($modeGate -match '\brtpa_mks_servo_can_\w+\s*\(|\breturn\s+RT_TRUE\b|recover ok|\bcontinue\b') {
        Add-Failure 'Recovery mode00 failure gate must not perform later CAN I/O or report success/continue.'
    }
}

foreach ($commandSpec in @(
    @('static int mks_home_limit1', 'static int mks_home_read1', 'rtpa_mks_servo_can_set_home_limit'),
    @('static int mks_home_limit_once1', 'static int mks_reboot_axis', 'rtpa_mks_servo_can_set_home_limit_once')
)) {
    $command = Get-Slice $stepper $commandSpec[0] $commandSpec[1] $commandSpec[0]
    $physicalWrite = $command.IndexOf($commandSpec[2])
    $guard = $command.IndexOf('home_limit_write_attempted_this_boot')
    $latch = $command.IndexOf('home_limit_write_attempted_this_boot = RT_TRUE')
    $guardBranch = [regex]::Match(
        $command,
        'if\s*\([^)]*home_limit_(?:configured|write_attempted)_this_boot[^)]*home_limit_(?:configured|write_attempted)_this_boot[^)]*\)\s*\{[\s\S]{0,700}rtpa_stepper_unlock\s*\(\s*\)\s*;\s*return')
    if (($physicalWrite -lt 0) -or ($guard -lt 0) -or ($latch -le $guard) -or ($physicalWrite -le $latch)) {
        Add-Failure "$($commandSpec[0]) must hold the stepper lock, reject a prior per-boot 94H attempt, and latch before writing."
    }
    if ((-not $guardBranch.Success) -or ($latch -le ($guardBranch.Index + $guardBranch.Length))) {
        Add-Failure "$($commandSpec[0]) must exit on a consumed configured/attempted guard before latching or writing."
    }
    if (($command -notmatch 'rtpa_stepper_lock\s*\(') -or
        ($command -notmatch 'rtpa_stepper_unlock\s*\(')) {
        Add-Failure "$($commandSpec[0]) must enforce the shared 94H guard under the stepper lock."
    }
}

$pulseRelative = Get-Slice $mks `
    'int rtpa_mks_servo_can_move_pulse_rel_start' `
    'int rtpa_mks_servo_can_queue_sync_move' `
    'disabled 0xFD helper'
if ($pulseRelative -match '\brtpa_mks_write_frame\s*\(|\brtpa_mks_send\w*\s*\(|\brt_device_write\s*\(') {
    Add-Failure 'Disabled 0xFD helper must not call write_frame or any other CAN transmit path.'
}
if ([regex]::Matches($pulseRelative, '\breturn\b').Count -ne 1 -or
    $pulseRelative -notmatch 'return\s+-RT_ENOSYS\s*;') {
    Add-Failure 'Disabled 0xFD helper must remain a single direct -RT_ENOSYS return.'
}

if ($failures.Count -gt 0) {
    throw "HOME active/readback/guard invariants are missing:`n - $($failures -join "`n - ")"
}

Write-Host 'HOME active-report, persisted-readback, per-boot guard, and private-helper static tests passed.'
