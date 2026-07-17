$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$stepperPath = Join-Path $root 'applications/rtpa_stepper.c'
$source = Get-Content -Raw -LiteralPath $stepperPath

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

function Get-Violations([string]$Text) {
    $violations = [System.Collections.Generic.List[string]]::new()
    $homeCommand = Get-Slice $Text `
        'static rt_uint32_t rtpa_stepper_home_locked' `
        'static rt_uint32_t rtpa_stepper_set_zero_locked' `
        'linear HOME command'

    $notStoppedStart = $homeCommand.IndexOf('if (run_status != RTPA_MKS_RUN_STATUS_STOPPED)')
    $transactionBegin = if ($notStoppedStart -ge 0) {
        $homeCommand.IndexOf('rtpa_mks_servo_can_transaction_begin()', $notStoppedStart)
    } else {
        -1
    }
    if (($notStoppedStart -lt 0) -or ($transactionBegin -le $notStoppedStart)) {
        $violations.Add('Linear HOME F1-not-stopped branch could not be isolated.')
    } else {
        $notStopped = $homeCommand.Substring(
            $notStoppedStart,
            $transactionBegin - $notStoppedStart)
        if ($notStopped -match 'motor->(?:moving|homing)\s*=\s*RT_TRUE') {
            $violations.Add('F1-not-stopped must not register an unissued HOME as moving or homing.')
        }
        foreach ($forbidden in @(
            'rtpa_mks_servo_can_stop_once\s*\(',
            'rtpa_mks_servo_can_disable_once\s*\(',
            'rtpa_mks_servo_can_enable_once\s*\(',
            'rtpa_mks_servo_can_home_once\s*\('
        )) {
            if ($notStopped -match $forbidden) {
                $violations.Add("F1-not-stopped must not dispatch CAN command: $forbidden")
            }
        }
        foreach ($required in @(
            'motor->moving = RT_FALSE',
            'motor->homing = RT_FALSE',
            'motor->initialized = RT_FALSE',
            'rtpa_stepper_reset_home_transient_locked(motor)',
            'return RTPA_STEPPER_RESULT_BUSY'
        )) {
            if (-not $notStopped.Contains($required)) {
                $violations.Add("F1-not-stopped fail-closed state is missing: $required")
            }
        }
    }

    $transactionHeld = if ($transactionBegin -ge 0) {
        $homeCommand.IndexOf('home_dispatch_transaction_held = RT_TRUE', $transactionBegin)
    } else {
        -1
    }
    $stopOnce = if ($transactionBegin -ge 0) {
        $homeCommand.IndexOf('rtpa_mks_servo_can_stop_once', $transactionBegin)
    } else {
        -1
    }
    $homeOnce = if ($transactionBegin -ge 0) {
        $homeCommand.IndexOf('rtpa_mks_servo_can_home_once', $transactionBegin)
    } else {
        -1
    }
    $successEnd = if ($homeOnce -ge 0) {
        $homeCommand.IndexOf('rtpa_mks_servo_can_transaction_end()', $homeOnce)
    } else {
        -1
    }
    $failedLabel = $homeCommand.IndexOf('linear_home_failed:')
    if (($transactionBegin -le $notStoppedStart) -or
        ($transactionHeld -le $transactionBegin) -or
        ($stopOnce -le $transactionHeld) -or
        ($homeOnce -le $transactionBegin) -or ($successEnd -le $homeOnce)) {
        $violations.Add('Linear HOME must hold one CAN transaction from before F7 through the 91H ACK.')
    }
    if ([regex]::Matches($homeCommand, 'rtpa_mks_servo_can_transaction_begin\s*\(').Count -ne 1) {
        $violations.Add('Linear HOME must have exactly one dispatch transaction begin call.')
    }
    if ($homeCommand -notmatch 'home_dispatch_transaction_held\s*=\s*RT_TRUE') {
        $violations.Add('Linear HOME must track dispatch transaction ownership.')
    }
    if ($failedLabel -lt 0) {
        $violations.Add('Linear HOME failure label is missing.')
    } else {
        $dispatch = if (($transactionBegin -ge 0) -and ($failedLabel -gt $transactionBegin)) {
            $homeCommand.Substring($transactionBegin, $failedLabel - $transactionBegin)
        } else {
            ''
        }
        $dispatchEnds = [regex]::Matches(
            $dispatch,
            'rtpa_mks_servo_can_transaction_end\s*\(\s*\)')
        $dispatchReturns = [regex]::Matches($dispatch, 'return\s+[^;]+;')
        $dispatchGotos = [regex]::Matches($dispatch, 'goto\s+([A-Za-z_]\w*)\s*;')
        $successEndInDispatch = $dispatch.IndexOf('rtpa_mks_servo_can_transaction_end()')
        $successClearInDispatch = if ($successEndInDispatch -ge 0) {
            $dispatch.IndexOf('home_dispatch_transaction_held = RT_FALSE', $successEndInDispatch)
        } else {
            -1
        }
        $successReturnInDispatch = if ($successClearInDispatch -ge 0) {
            $dispatch.IndexOf('return motor->last_result', $successClearInDispatch)
        } else {
            -1
        }
        if (($dispatchEnds.Count -ne 1) -or ($dispatchReturns.Count -ne 1) -or
            ($successEndInDispatch -lt 0) -or
            ($successClearInDispatch -le $successEndInDispatch) -or
            ($successReturnInDispatch -le $successClearInDispatch) -or
            ($dispatchReturns[0].Index -ne $successReturnInDispatch)) {
            $violations.Add('Successful HOME dispatch must release exactly once before its only return.')
        }
        foreach ($goto in $dispatchGotos) {
            if ($goto.Groups[1].Value -ne 'linear_home_failed') {
                $violations.Add("Held HOME transaction has an unexpected goto target: $($goto.Groups[1].Value)")
            }
        }

        $failed = $homeCommand.Substring($failedLabel)
        $failureReturns = [regex]::Matches($failed, 'return\b[^;]*;')
        $failureGotos = [regex]::Matches($failed, 'goto\s+([A-Za-z_]\w*)\s*;')
        $failureEnds = [regex]::Matches(
            $failed,
            'rtpa_mks_servo_can_transaction_end\s*\(\s*\)')
        $failureReleases = [regex]::Matches(
            $failed,
            'if\s*\(home_dispatch_transaction_held\)\s*\{\s*' +
            'rtpa_mks_servo_can_transaction_end\(\);\s*' +
            'home_dispatch_transaction_held\s*=\s*RT_FALSE;\s*\}')
        if (($failureGotos.Count -ne 0) -or
            ($failureReturns.Count -ne 2) -or
            ($failureEnds.Count -ne $failureReturns.Count) -or
            ($failureReleases.Count -ne $failureReturns.Count)) {
            $violations.Add('Every HOME dispatch failure must release the CAN transaction exactly once.')
        } else {
            for ($index = 0; $index -lt $failureReturns.Count; $index++) {
                $pathStart = if ($index -eq 0) {
                    0
                } else {
                    $failureReturns[$index - 1].Index + $failureReturns[$index - 1].Length
                }
                if (($failureReleases[$index].Index -lt $pathStart) -or
                    ($failureReleases[$index].Index -ge $failureReturns[$index].Index)) {
                    $violations.Add("HOME failure return $($index + 1) must follow its own guarded transaction release.")
                }
            }
        }
    }

    foreach ($entry in @(
        @('static int mks_home_limit1', 'static int mks_home_read1', 'mks_home_limit1'),
        @('static int mks_home_limit_once1', 'static int mks_reboot_axis', 'mks_home_limit_once1')
    )) {
        $diag = Get-Slice $Text $entry[0] $entry[1] $entry[2]
        $write = $diag.IndexOf('rtpa_mks_servo_can_set_home_limit_once')
        $safeGate = $diag.IndexOf('RTPA_MKS_LINEAR_HOME_RETRACE_COUNTS')
        $safeCurrent = $diag.IndexOf('RTPA_MKS_LINEAR_HOME_CURRENT_MA')
        if (($safeGate -lt 0) -or ($safeCurrent -lt 0) -or
            ($safeGate -ge $write) -or ($safeCurrent -ge $write)) {
            $violations.Add("$($entry[2]) must reject non-baseline 94H values before any physical write.")
        }
        if ($diag -notmatch 'return_counts\s*!=\s*RTPA_MKS_LINEAR_HOME_RETRACE_COUNTS[\s\S]*current_ma\s*!=\s*RTPA_MKS_LINEAR_HOME_CURRENT_MA[\s\S]*return\s+0') {
            $violations.Add("$($entry[2]) must allow only the fixed 512-count/800-mA safety baseline.")
        }
    }

    return $violations
}

$violations = @(Get-Violations $source)
if ($violations.Count -gt 0) {
    throw "HOME dispatch isolation invariants are missing:`n - $($violations -join "`n - ")"
}

$mutations = @(
    @(
        'fake F1 busy state',
        '(if\s*\(run_status\s*!=\s*RTPA_MKS_RUN_STATUS_STOPPED\)\s*\{\s*)motor->moving\s*=\s*RT_FALSE;\s*motor->homing\s*=\s*RT_FALSE;',
        '$1motor->moving = RT_TRUE;`n        motor->homing = RT_TRUE;'
    ),
    @(
        'F1 busy dispatches F7',
        '(if\s*\(run_status\s*!=\s*RTPA_MKS_RUN_STATUS_STOPPED\)\s*\{\s*motor->moving\s*=\s*RT_FALSE;\s*motor->homing\s*=\s*RT_FALSE;)',
        ('$1' + [Environment]::NewLine + '        (void)rtpa_mks_servo_can_stop_once(&motor->cfg);')
    ),
    @(
        'F1 busy dispatches F3 disable',
        '(if\s*\(run_status\s*!=\s*RTPA_MKS_RUN_STATUS_STOPPED\)\s*\{\s*motor->moving\s*=\s*RT_FALSE;\s*motor->homing\s*=\s*RT_FALSE;)',
        ('$1' + [Environment]::NewLine + '        (void)rtpa_mks_servo_can_disable_once(&motor->cfg);')
    ),
    @(
        'F1 busy dispatches F3 enable',
        '(if\s*\(run_status\s*!=\s*RTPA_MKS_RUN_STATUS_STOPPED\)\s*\{\s*motor->moving\s*=\s*RT_FALSE;\s*motor->homing\s*=\s*RT_FALSE;)',
        ('$1' + [Environment]::NewLine + '        (void)rtpa_mks_servo_can_enable_once(&motor->cfg);')
    ),
    @(
        'F1 busy dispatches 91H',
        '(if\s*\(run_status\s*!=\s*RTPA_MKS_RUN_STATUS_STOPPED\)\s*\{\s*motor->moving\s*=\s*RT_FALSE;\s*motor->homing\s*=\s*RT_FALSE;)',
        ('$1' + [Environment]::NewLine + '        (void)rtpa_mks_servo_can_home_once(&motor->cfg, &home_ack_status);')
    ),
    @(
        'missing HOME transaction',
        '(mks1 home origin gate: F1 not stopped[\s\S]{0,300}return\s+RTPA_STEPPER_RESULT_BUSY;\s*\}\s*)ret\s*=\s*rtpa_mks_servo_can_transaction_begin\(\);',
        '$1ret = RT_EOK;'
    ),
    @(
        'return while HOME transaction is held',
        '(home_dispatch_transaction_held\s*=\s*RT_TRUE;)',
        ('$1' + [Environment]::NewLine + '    return RTPA_STEPPER_RESULT_BUSY;')
    ),
    @(
        'return before HOME failure cleanup',
        '(linear_home_failed:\s*)',
        ('$1' + [Environment]::NewLine +
        '    return RTPA_STEPPER_RESULT_BUSY;' + [Environment]::NewLine)
    ),
    @(
        'double release on HOME success',
        ('(rtpa_mks_servo_can_transaction_end\(\);\s*)' +
        '(home_dispatch_transaction_held\s*=\s*RT_FALSE;\s*' +
        'motor->last_result\s*=\s*RTPA_STEPPER_RESULT_OK;)'),
        (('$1rtpa_mks_servo_can_transaction_end();') +
        [Environment]::NewLine + '    $2')
    ),
    @(
        'diagnostic 94H accepts arbitrary values',
        'if\s*\(\(return_counts\s*!=\s*RTPA_MKS_LINEAR_HOME_RETRACE_COUNTS\)\s*\|\|\s*\(current_ma\s*!=\s*RTPA_MKS_LINEAR_HOME_CURRENT_MA\)\)',
        'if (RT_FALSE)'
    )
)
foreach ($mutation in $mutations) {
    $mutant = ([regex]$mutation[1]).Replace($source, $mutation[2], 1)
    if ($mutant -eq $source) {
        throw "Mutation fixture did not match source: $($mutation[0])"
    }
    if (@(Get-Violations $mutant).Count -eq 0) {
        throw "Static checks failed to kill mutation: $($mutation[0])"
    }
}

Write-Host 'HOME F1-busy, 94H baseline and dispatch transaction isolation tests passed.'
