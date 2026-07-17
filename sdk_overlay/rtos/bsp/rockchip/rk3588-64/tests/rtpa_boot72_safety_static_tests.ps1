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
    $recover = Get-Slice $Text `
        'static rt_bool_t rtpa_stepper_recover_driver_locked' `
        'static rt_uint32_t rtpa_stepper_probe_driver_error_locked' `
        'driver recovery helper'
    $homeCommand = Get-Slice $Text `
        'static rt_uint32_t rtpa_stepper_home_locked' `
        'static rt_uint32_t rtpa_stepper_set_zero_locked' `
        'linear HOME command'
    $failMotion = Get-Slice $Text `
        'static void rtpa_stepper_fail_motion_locked' `
        'static void rtpa_stepper_abort_motion_locked' `
        'motion failure cleanup'
    $stop = Get-Slice $Text `
        'static rt_uint32_t rtpa_stepper_stop_locked' `
        'static rt_uint32_t rtpa_stepper_enable_locked' `
        'explicit STOP cleanup'
    $diag94 = @(
        (Get-Slice $Text 'static int mks_home_limit1' 'static int mks_home_read1' 'mks_home_limit1'),
        (Get-Slice $Text 'static int mks_home_limit_once1' 'static int mks_reboot_axis' 'mks_home_limit_once1')
    )

    foreach ($command in $diag94) {
        $guard = $command.IndexOf('home_limit_configured_this_boot')
        $attempted = $command.IndexOf('home_limit_write_attempted_this_boot', $guard)
        $latch = $command.IndexOf('home_limit_write_attempted_this_boot = RT_TRUE', $attempted)
        $write = if ($latch -ge 0) {
            $command.IndexOf('rtpa_mks_servo_can_set_home_limit_once', $latch)
        } else {
            -1
        }
        $configured = if ($write -ge 0) {
            $command.IndexOf('home_limit_configured_this_boot = RT_TRUE', $write)
        } else {
            -1
        }
        if (($guard -lt 0) -or ($attempted -lt 0) -or ($latch -le $attempted) -or
            ($write -le $latch) -or ($configured -le $write)) {
            $violations.Add('Every diagnostic 94H writer must share configured/attempted, latch attempted, use one-shot I/O, and configure only afterward.')
        }
        if ($command -match 'rtpa_mks_servo_can_set_home_limit(?!_once)\s*\(') {
            $violations.Add('Diagnostic 94H must not use the retry-capable writer.')
        }
    }

    $recoverMode = $recover.IndexOf('rtpa_stepper_set_reply_mode_locked')
    $recoverIo = $recover.IndexOf('rtpa_mks_servo_can_read_stall_status', $recoverMode)
    if (($recoverMode -lt 0) -or ($recoverIo -le $recoverMode)) {
        $violations.Add('Recovery mode00 gate could not be isolated before later I/O.')
    } else {
        $modeGate = $recover.Substring($recoverMode, $recoverIo - $recoverMode)
        if ($modeGate -notmatch 'RT_TRUE,\s*RT_FALSE,\s*RT_TRUE,\s*RT_FALSE,') {
            $violations.Add('Non-HOME recovery must reject provisional mode00.')
        }
        if ($modeGate -notmatch 'rtpa_stepper_reply_mode_confirmed_locked[\s\S]{0,300}ret\s*=\s*-RT_ETIMEOUT') {
            $violations.Add('Recovery must independently reject an unconfirmed mode00 postcondition.')
        }
        if ($modeGate -notmatch 'if\s*\(ret\s*!=\s*RT_EOK\)[\s\S]*return\s+RT_FALSE') {
            $violations.Add('Recovery must stop before later I/O when mode00 is unconfirmed.')
        }
    }

    foreach ($cleanup in @($failMotion, $stop)) {
        $restore = $cleanup.IndexOf('rtpa_stepper_restore_normal_reply_mode_locked')
        $idle = $cleanup.IndexOf('motor->moving = RT_FALSE', $restore)
        if (($restore -lt 0) -or ($idle -le $restore)) {
            $violations.Add('HOME cleanup must converge to idle after its one restore attempt.')
        }
        $cleanupTail = if ($restore -ge 0) { $cleanup.Substring($restore) } else { $cleanup }
        if ($cleanupTail -match 'motor->moving\s*=\s*RT_TRUE[\s\S]{0,300}motor->homing\s*=\s*RT_TRUE') {
            $violations.Add('HOME cleanup failure must not publish fake in-flight motion.')
        }
    }

    $failedLabel = $homeCommand.IndexOf('linear_home_failed:')
    if ($failedLabel -lt 0) {
        $violations.Add('Linear HOME failure cleanup is missing.')
    } else {
        $failed = $homeCommand.Substring($failedLabel)
        $cleanupFailure = $failed.IndexOf(
            'if ((stop_ret != RT_EOK) || (cleanup_disable_ret != RT_EOK) ||')
        $cleanupReturn = $failed.IndexOf(
            'return motor->last_result',
            [Math]::Max(0, $cleanupFailure))
        if (($cleanupFailure -lt 0) -or ($cleanupReturn -le $cleanupFailure)) {
            $violations.Add('Linear HOME cleanup-failure branch is missing.')
        } else {
            $cleanupGate = $failed.Substring($cleanupFailure, $cleanupReturn - $cleanupFailure)
            if (($cleanupGate -notmatch 'motor->moving\s*=\s*RT_FALSE') -or
                ($cleanupGate -notmatch 'motor->homing\s*=\s*RT_FALSE') -or
                ($cleanupGate -notmatch 'last_result\s*=\s*RTPA_STEPPER_RESULT_HW_ERROR')) {
                $violations.Add('91H/restore failure must publish stable fault/idle before returning.')
            }
            if ($cleanupGate -match 'motor->(?:moving|homing)\s*=\s*RT_TRUE') {
                $violations.Add('91H/restore failure must never remain logically busy.')
            }
            if ($cleanupGate -match 'motor->enabled\s*=\s*RT_FALSE') {
                $violations.Add('Cleanup failure must not fake disabled outside a confirmed cleanup F3 ACK.')
            }
        }
        $cleanupStop = $failed.IndexOf('rtpa_mks_servo_can_stop_once')
        $cleanupDisable = $failed.IndexOf(
            'cleanup_disable_ret = rtpa_mks_servo_can_disable_once',
            [Math]::Max(0, $cleanupStop))
        $cleanupDisableAck = $failed.IndexOf(
            'if (cleanup_disable_ret == RT_EOK)',
            [Math]::Max(0, $cleanupDisable))
        $cleanupDisabled = $failed.IndexOf(
            'motor->enabled = RT_FALSE',
            [Math]::Max(0, $cleanupDisableAck))
        $cleanupEnabledUnknown = $failed.IndexOf(
            'motor->enabled = RT_TRUE',
            [Math]::Max(0, $cleanupDisabled))
        if (($cleanupStop -lt 0) -or ($cleanupDisable -le $cleanupStop) -or
            ($cleanupDisableAck -le $cleanupDisable) -or
            ($cleanupDisabled -le $cleanupDisableAck) -or
            ($cleanupEnabledUnknown -le $cleanupDisabled)) {
            $violations.Add('Enabled HOME failure must use one F7 then one F3 disable with ACK-only disabled state.')
        }
    }

    $disable = $homeCommand.IndexOf('rtpa_mks_servo_can_disable_once(&motor->cfg)')
    $disableSettle = $homeCommand.IndexOf(
        'rt_thread_mdelay(RTPA_MKS_HOME_DISABLE_SETTLE_MS)',
        [Math]::Max(0, $disable))
    $homeStatus = $homeCommand.IndexOf(
        'rtpa_mks_servo_can_read_home_status',
        [Math]::Max(0, $disableSettle))
    $enable = $homeCommand.IndexOf(
        'rtpa_mks_servo_can_enable_once(&motor->cfg)',
        [Math]::Max(0, $homeStatus))
    $homeOnce = $homeCommand.IndexOf(
        'rtpa_mks_servo_can_home_once',
        [Math]::Max(0, $homeStatus))
    if (($disable -lt 0) -or ($disableSettle -le $disable) -or
        ($homeStatus -le $disableSettle) -or ($enable -le $homeStatus) -or
        ($homeOnce -le $enable)) {
        $violations.Add('Linear HOME must order strict F3 disable ACK/settle/configuration/3BH/F3 enable ACK/single 91H.')
    } else {
        $disableGate = $homeCommand.Substring($disable, $disableSettle - $disable)
        if (($disableGate -notmatch 'if\s*\(ret\s*!=\s*RT_EOK\)[\s\S]{0,300}goto\s+linear_home_failed') -or
            ($disableGate -notmatch 'motor->enabled\s*=\s*RT_FALSE')) {
            $violations.Add('F3 disable must ACK and publish disabled before the Wrong Protect release settle.')
        }
        $enableGate = $homeCommand.Substring($enable, $homeOnce - $enable)
        if ($enableGate -notmatch 'if\s*\(ret\s*!=\s*RT_EOK\)[\s\S]{0,500}goto\s+linear_home_failed') {
            $violations.Add('A failed strict F3 enable must make 91H unreachable.')
        }
    }
    if ($homeCommand -match 'rtpa_mks_servo_can_(?:read_stall_once|clear_stall_once)\s*\(') {
        $violations.Add('Linear HOME must not depend on 3EH/3DH after F3 disable has released Wrong Protect.')
    }
    if ([regex]::Matches($homeCommand, 'rt_thread_mdelay\(RTPA_MKS_HOME_DISABLE_SETTLE_MS\)').Count -ne 1) {
        $violations.Add('Linear HOME must contain exactly one post-disable Wrong Protect release settle.')
    }
    if ([regex]::Matches($homeCommand, 'rtpa_mks_servo_can_enable_once\(&motor->cfg\)').Count -ne 1) {
        $violations.Add('Linear HOME must contain exactly one strict F3 enable call.')
    }
    if ([regex]::Matches($homeCommand, 'rtpa_mks_servo_can_home_once\s*\(').Count -ne 1) {
        $violations.Add('Linear HOME must retain exactly one physical 91H call site.')
    }

    return $violations
}

$violations = @(Get-Violations $source)
if ($violations.Count -gt 0) {
    throw "boot72 RT safety invariants are missing:`n - $($violations -join "`n - ")"
}

$mutations = @(
    @(
        'provisional recovery',
        '(rtpa_stepper_set_reply_mode_locked\(motor_id,\s*RT_TRUE,\s*RT_FALSE,\s*RT_TRUE,\s*)RT_FALSE(,\s*reason\);)',
        '$1RT_TRUE$2'
    ),
    @(
        'HOME fake busy',
        '(linear_home_failed:[\s\S]*?if\s*\(\(stop_ret\s*!=\s*RT_EOK\)[\s\S]{0,160}\{[\s\S]{0,100})motor->moving\s*=\s*RT_FALSE;\s*motor->homing\s*=\s*RT_FALSE;',
        '$1motor->moving = RT_TRUE;`n        motor->homing = RT_TRUE;'
    ),
    @(
        'missing HOME enable',
        'ret\s*=\s*rtpa_mks_servo_can_enable_once\(&motor->cfg\);',
        'ret = RT_EOK;'
    ),
    @(
        'HOME depends on 3EH',
        '(ret\s*=\s*rtpa_mks_servo_can_enable_once\(&motor->cfg\);)',
        ('ret = rtpa_mks_servo_can_read_stall_once(&motor->cfg, &home_stall_before);' +
        [Environment]::NewLine + '    $1')
    ),
    @(
        'missing HOME disable settle',
        'rt_thread_mdelay\(RTPA_MKS_HOME_DISABLE_SETTLE_MS\);',
        '(void)0;'
    ),
    @(
        'ignored HOME disable failure',
        '(rtpa_mks_servo_can_disable_once\(&motor->cfg\)[\s\S]{0,300}if\s*\(ret\s*!=\s*RT_EOK\)\s*\{[\s\S]{0,200}?)goto\s+linear_home_failed;',
        '$1(void)0;'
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

Write-Host 'boot72 94H/mode00/HOME fault-idle/F3-enable static tests passed.'
