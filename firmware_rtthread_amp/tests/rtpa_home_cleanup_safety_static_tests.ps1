$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$stepperPath = Join-Path $root 'applications/rtpa_stepper.c'
$mksPath = Join-Path $root 'applications/rtpa_mks_servo_can.c'
$headerPath = Join-Path $root 'applications/rtpa_mks_servo_can.h'
$stepper = Get-Content -Raw -LiteralPath $stepperPath
$mks = Get-Content -Raw -LiteralPath $mksPath
$header = Get-Content -Raw -LiteralPath $headerPath

function Get-SliceOrEmpty(
    [string]$Text,
    [string]$Start,
    [string]$End
) {
    $startIndex = $Text.LastIndexOf($Start)
    if ($startIndex -lt 0) { return '' }
    $endIndex = $Text.IndexOf($End, $startIndex + $Start.Length)
    if ($endIndex -lt 0) { return '' }
    return $Text.Substring($startIndex, $endIndex - $startIndex)
}

function Get-Violations(
    [string]$Stepper,
    [string]$Mks,
    [string]$Header
) {
    $violations = [System.Collections.Generic.List[string]]::new()
    $apiName = 'rtpa_mks_servo_can_restore_home_reply_mode_once'

    if ($Header -notmatch "\b$apiName\b") {
        $violations.Add('MKS header is missing the HOME-only one-shot mode00 cleanup API.')
    }
    $modeOnce = Get-SliceOrEmpty $Mks `
        "int $apiName" `
        'int rtpa_mks_servo_can_set_reply_mode_confirmed'
    if ([string]::IsNullOrEmpty($modeOnce)) {
        $violations.Add('HOME-only one-shot mode00 cleanup implementation is missing.')
    } else {
        foreach ($required in @(
            'cfg->node_id != 2U',
            'payload[0] = RTPA_MKS_CMD_REPLY_MODE',
            'payload[1] = 1U',
            'payload[2] = 0U',
            'rtpa_mks_drain_rx_locked',
            'rtpa_mks_send_checked_once_locked',
            'rtpa_mks_read_frame',
            'rxmsg.data[0] != RTPA_MKS_CMD_REPLY_MODE',
            'rxmsg.data[1] != 1U',
            '*ack_generation_out = g_can_generation'
        )) {
            if (-not $modeOnce.Contains($required)) {
                $violations.Add("HOME one-shot mode00 API is missing: $required")
            }
        }
        if ([regex]::Matches($modeOnce, 'rtpa_mks_send_checked_once_locked\s*\(').Count -ne 1) {
            $violations.Add('HOME mode00 cleanup must make exactly one low-level 8C write attempt.')
        }
        if ($modeOnce -match 'rtpa_mks_hard_reopen_locked|rtpa_mks_recover_can_locked|RTPA_MKS_REPLY_MODE_ACK_ATTEMPTS|for\s*\(|while\s*\(|rtpa_mks_send_checked\s*\(') {
            $violations.Add('HOME mode00 cleanup must not retry, recover, hard-reopen, or loop.')
        }
    }

    $restore = Get-SliceOrEmpty $Stepper `
        'static rt_bool_t rtpa_stepper_restore_normal_reply_mode_locked' `
        'static void rtpa_stepper_fail_motion_locked'
    if ([string]::IsNullOrEmpty($restore)) {
        $violations.Add('Stepper HOME mode00 cleanup helper is missing.')
    } else {
        if ($restore -notmatch 'rtpa_mks_servo_can_restore_home_reply_mode_once') {
            $violations.Add('Stepper HOME cleanup must use the dedicated one-shot mode00 API.')
        }
        if ($restore -match 'rtpa_stepper_set_reply_mode_locked|rtpa_mks_servo_can_set_reply_mode_confirmed|hard_reopen') {
            $violations.Add('Stepper HOME cleanup must not enter the generic retrying 8C path.')
        }
        if ($restore -notmatch 'ret\s*==\s*-RT_ETIMEOUT[\s\S]{0,500}rtpa_stepper_invalidate_reply_mode_locked\(motor\)[\s\S]{0,300}home_active_report_enabled\s*=\s*RT_FALSE[\s\S]{0,500}HOME mode00 ACK missing[\s\S]{0,300}return\s+RT_TRUE') {
            $violations.Add('A missing HOME mode00 ACK must warn, invalidate cache/ownership, and remain non-blocking.')
        }
        if ($restore -notmatch 'ack_generation\s*!=\s*0U[\s\S]{0,500}reply_mode_known\s*=\s*RT_TRUE[\s\S]{0,300}reply_enabled\s*=\s*RT_TRUE[\s\S]{0,300}active_report_enabled\s*=\s*RT_FALSE[\s\S]{0,300}reply_mode_can_generation\s*=\s*ack_generation') {
            $violations.Add('Only an ACKed HOME mode00 cleanup may cache normal reply mode.')
        }
    }

    $completion = Get-SliceOrEmpty $Stepper `
        'static rt_bool_t rtpa_stepper_complete_linear_home_locked' `
        'static rt_bool_t rtpa_stepper_recover_driver_locked'
    if ($completion -notmatch 'rtpa_stepper_restore_normal_reply_mode_locked[\s\S]{0,1200}return\s+RT_TRUE') {
        $violations.Add('Authoritative HOME completion must continue through the non-blocking cleanup helper.')
    }

    $homeCommand = Get-SliceOrEmpty $Stepper `
        'static rt_uint32_t rtpa_stepper_home_locked' `
        'static rt_uint32_t rtpa_stepper_set_zero_locked'
    foreach ($required in @(
        'home_f3_disable_confirmed',
        'home_f3_enable_confirmed',
        'cleanup_disable_ret',
        'home_f3_disable_confirmed = RT_TRUE',
        'home_f3_enable_confirmed = RT_TRUE'
    )) {
        if (-not $homeCommand.Contains($required)) {
            $violations.Add("HOME F3 cleanup state is missing: $required")
        }
    }
    $failedIndex = $homeCommand.IndexOf('linear_home_failed:')
    $failed = if ($failedIndex -ge 0) { $homeCommand.Substring($failedIndex) } else { '' }
    $cleanupStop = $failed.IndexOf('rtpa_mks_servo_can_stop_once')
    $cleanupDisable = $failed.IndexOf('cleanup_disable_ret = rtpa_mks_servo_can_disable_once', [Math]::Max(0, $cleanupStop))
    $cleanupDisableAck = $failed.IndexOf('if (cleanup_disable_ret == RT_EOK)', [Math]::Max(0, $cleanupDisable))
    $disabledFalse = $failed.IndexOf('motor->enabled = RT_FALSE', [Math]::Max(0, $cleanupDisableAck))
    $disableFailedElse = $failed.IndexOf('else', [Math]::Max(0, $disabledFalse))
    $enabledConservative = $failed.IndexOf('motor->enabled = RT_TRUE', [Math]::Max(0, $disableFailedElse))
    if (($cleanupStop -lt 0) -or ($cleanupDisable -le $cleanupStop) -or
        ($cleanupDisableAck -le $cleanupDisable) -or ($disabledFalse -le $cleanupDisableAck) -or
        ($disableFailedElse -le $disabledFalse) -or ($enabledConservative -le $disableFailedElse)) {
        $violations.Add('Enabled HOME failure must order one F7, one F3 disable, ACK-only disabled state, and conservative enabled fallback.')
    } else {
        $beforeDisable = $failed.Substring($cleanupStop, $cleanupDisable - $cleanupStop)
        if ($beforeDisable -match 'motor->enabled\s*=\s*RT_FALSE') {
            $violations.Add('F7 alone must never publish the HOME motor as disabled.')
        }
    }
    if ([regex]::Matches($failed, 'rtpa_mks_servo_can_stop_once\s*\(').Count -ne 1 -or
        [regex]::Matches($failed, 'rtpa_mks_servo_can_disable_once\s*\(').Count -ne 1) {
        $violations.Add('Synchronous HOME failure cleanup must contain one F7 and one conditional F3 disable call site.')
    }
    if ($failed -notmatch 'home_f3_enable_confirmed[\s\S]{0,900}cleanup_disable_ret\s*!=\s*RT_EOK') {
        $violations.Add('A failed cleanup disable must participate in the cleanup-failure result.')
    }
    if ([regex]::Matches($failed, 'motor->enabled\s*=\s*RT_FALSE').Count -ne 1) {
        $violations.Add('HOME failure cleanup may publish disabled only at the cleanup F3 ACK site.')
    }

    return $violations
}

$violations = @(Get-Violations $stepper $mks $header)
if ($violations.Count -gt 0) {
    throw "HOME cleanup safety invariants are missing:`n - $($violations -join "`n - ")"
}

$mutations = @(
    @(
        'mks',
        'retrying HOME mode00 write',
        '(int\s+rtpa_mks_servo_can_restore_home_reply_mode_once[\s\S]*?)rtpa_mks_send_checked_once_locked',
        '$1rtpa_mks_send_checked'
    ),
    @(
        'mks',
        'HOME mode00 hard reopen',
        '(int\s+rtpa_mks_servo_can_restore_home_reply_mode_once[\s\S]*?rtpa_mks_lock\(\);)',
        ('$1' + [Environment]::NewLine +
        '    (void)rtpa_mks_hard_reopen_locked(g_can_bitrate, "bad-home-cleanup");')
    ),
    @(
        'stepper',
        'mode00 timeout blocks HOME success',
        '(HOME mode00 ACK missing[\s\S]{0,300})return\s+RT_TRUE;',
        '$1return RT_FALSE;'
    ),
    @(
        'stepper',
        'F7 publishes fake disabled',
        '(stop_ret\s*=\s*rtpa_mks_servo_can_stop_once\(&motor->cfg\);)',
        ('$1' + [Environment]::NewLine + '        motor->enabled = RT_FALSE;')
    ),
    @(
        'stepper',
        'missing cleanup F3 disable',
        'cleanup_disable_ret\s*=\s*rtpa_mks_servo_can_disable_once\(&motor->cfg\);',
        'cleanup_disable_ret = RT_EOK;'
    ),
    @(
        'stepper',
        'cleanup disable failure fakes disabled',
        '(if\s*\(cleanup_disable_ret\s*==\s*RT_EOK\))',
        'if (RT_TRUE)'
    ),
    @(
        'stepper',
        'cleanup disable failure drops conservative enabled state',
        '(if\s*\(cleanup_disable_ret\s*==\s*RT_EOK\)[\s\S]{0,500}else\s*\{\s*)motor->enabled\s*=\s*RT_TRUE;',
        '$1(void)0;'
    )
)
foreach ($mutation in $mutations) {
    $mutantStepper = $stepper
    $mutantMks = $mks
    if ($mutation[0] -eq 'mks') {
        $mutantMks = ([regex]$mutation[2]).Replace($mks, $mutation[3], 1)
        $matched = ($mutantMks -ne $mks)
    } else {
        $mutantStepper = ([regex]$mutation[2]).Replace($stepper, $mutation[3], 1)
        $matched = ($mutantStepper -ne $stepper)
    }
    if (-not $matched) {
        throw "Mutation fixture did not match source: $($mutation[1])"
    }
    if (@(Get-Violations $mutantStepper $mutantMks $header).Count -eq 0) {
        throw "Static checks failed to kill mutation: $($mutation[1])"
    }
}

Write-Host 'HOME one-shot mode00 and F3 cleanup state static tests passed.'
