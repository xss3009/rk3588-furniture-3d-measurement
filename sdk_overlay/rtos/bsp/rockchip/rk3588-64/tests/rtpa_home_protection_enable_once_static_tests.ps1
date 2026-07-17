$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$stepperPath = Join-Path $root 'applications/rtpa_stepper.c'
$mksPath = Join-Path $root 'applications/rtpa_mks_servo_can.c'
$headerPath = Join-Path $root 'applications/rtpa_mks_servo_can.h'
$stepper = Get-Content -Raw -LiteralPath $stepperPath
$mks = Get-Content -Raw -LiteralPath $mksPath
$header = Get-Content -Raw -LiteralPath $headerPath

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

foreach ($api in @(
    'rtpa_mks_servo_can_enable_once',
    'rtpa_mks_servo_can_read_stall_once'
)) {
    if ($header -notmatch "\b$api\b") {
        throw "MKS header is missing strict HOME API: $api"
    }
}

$strictF3 = Get-Slice $mks `
    'static int rtpa_mks_servo_can_set_enable_once' `
    'int rtpa_mks_servo_can_disable_once' `
    'strict node2 F3 helper'
foreach ($required in @(
    'cfg->node_id != 2U',
    'payload[0] = RTPA_MKS_CMD_ENABLE',
    'payload[1] = enable ? 0x01U : 0x00U',
    'rtpa_mks_send_checked_once_locked',
    'rtpa_mks_read_frame',
    'rxmsg.len != 3U',
    'rxmsg.data[0] != RTPA_MKS_CMD_ENABLE',
    'rxmsg.data[1] != 1U',
    'rtpa_mks_checksum'
)) {
    if (-not $strictF3.Contains($required)) {
        throw "Strict node2 F3 helper is missing: $required"
    }
}
if (([regex]::Matches($strictF3, 'rtpa_mks_send_checked_once_locked\s*\(').Count -ne 1) -or
    ($strictF3 -match 'rtpa_mks_send_checked\s*\(|rtpa_mks_send_checked_with_status|rtpa_mks_write_frame|recover_can|for\s*\(|while\s*\(')) {
    throw 'Strict node2 F3 helper must make one TX without retry/recovery/loop paths.'
}

$disableOnce = Get-Slice $mks `
    'int rtpa_mks_servo_can_disable_once' `
    'int rtpa_mks_servo_can_enable_once' `
    'strict F3 disable wrapper'
$enableOnce = Get-Slice $mks `
    'int rtpa_mks_servo_can_enable_once' `
    'int rtpa_mks_servo_can_enable(' `
    'strict F3 enable wrapper'
if ($disableOnce -notmatch 'rtpa_mks_servo_can_set_enable_once\(cfg,\s*RT_FALSE,\s*"disable-once-ack"\)') {
    throw 'Strict F3 disable must reuse the shared one-shot helper with value 00.'
}
if ($enableOnce -notmatch 'rtpa_mks_servo_can_set_enable_once\(cfg,\s*RT_TRUE,\s*"enable-once-ack"\)') {
    throw 'Strict F3 enable must reuse the shared one-shot helper with value 01.'
}

$stallOnce = Get-Slice $mks `
    'int rtpa_mks_servo_can_read_stall_once' `
    'int rtpa_mks_servo_can_read_stall_status' `
    'strict node2 3EH reader'
foreach ($required in @(
    'cfg->node_id != 2U',
    'RTPA_MKS_CMD_READ_STALL',
    'rtpa_mks_send_checked_once_locked',
    'rtpa_mks_read_frame',
    'rxmsg.len != 3U',
    'rxmsg.data[0] != RTPA_MKS_CMD_READ_STALL',
    'rxmsg.data[1] > 1U',
    'rtpa_mks_checksum',
    '*status = rxmsg.data[1]'
)) {
    if (-not $stallOnce.Contains($required)) {
        throw "Strict node2 3EH reader is missing: $required"
    }
}
if (([regex]::Matches($stallOnce, 'rtpa_mks_send_checked_once_locked\s*\(').Count -ne 1) -or
    ($stallOnce -match 'rtpa_mks_send_checked\s*\(|rtpa_mks_write_frame|recover_can|for\s*\(|while\s*\(')) {
    throw 'Each strict node2 3EH read must make one TX without retry/recovery/loop paths.'
}

$homeCommand = Get-Slice $stepper `
    'static rt_uint32_t rtpa_stepper_home_locked' `
    'static rt_uint32_t rtpa_stepper_set_zero_locked' `
    'linear HOME command'

function Get-HomeDispatchViolations([string]$HomeCommand) {
    $violations = [System.Collections.Generic.List[string]]::new()
    $failureLabel = $HomeCommand.IndexOf('linear_home_failed:')
    if ($failureLabel -lt 0) {
        $violations.Add('Linear HOME failure cleanup label is missing.')
        return $violations
    }
    $dispatchPath = $HomeCommand.Substring(0, $failureLabel)
    $failurePath = $HomeCommand.Substring($failureLabel)
    $markers = @(
        'rtpa_mks_servo_can_disable_once',
        'rt_thread_mdelay(RTPA_MKS_HOME_DISABLE_SETTLE_MS)',
        'rtpa_mks_servo_can_set_home_params',
        'rtpa_mks_servo_can_read_home_limit_once',
        'rtpa_mks_servo_can_set_home_limit_once',
        'rtpa_mks_servo_can_read_home_status',
        'rtpa_mks_servo_can_enable_once',
        'rtpa_mks_servo_can_home_once'
    )
    $offset = 0
    foreach ($marker in $markers) {
        $index = $HomeCommand.IndexOf($marker, $offset)
        if ($index -lt 0) {
            $violations.Add("Linear HOME disable/enable order is missing: $marker")
            break
        }
        $offset = $index + $marker.Length
    }

    foreach ($spec in @(
        @('rt_thread_mdelay\(RTPA_MKS_HOME_DISABLE_SETTLE_MS\)', 1),
        @('rtpa_mks_servo_can_read_stall_once\s*\(', 0),
        @('rtpa_mks_servo_can_clear_stall_once\s*\(', 0),
        @('rtpa_mks_servo_can_enable_once\s*\(', 1),
        @('rtpa_mks_servo_can_home_once\s*\(', 1)
    )) {
        $count = [regex]::Matches($HomeCommand, $spec[0]).Count
        if ($count -ne $spec[1]) {
            $violations.Add("Linear HOME call count mismatch for $($spec[0]): expected $($spec[1]), got $count")
        }
    }
    if ([regex]::Matches($dispatchPath, 'rtpa_mks_servo_can_disable_once\s*\(').Count -ne 1) {
        $violations.Add('Linear HOME dispatch must contain exactly one pre-HOME F3 disable.')
    }
    if ([regex]::Matches($failurePath, 'rtpa_mks_servo_can_disable_once\s*\(').Count -ne 1) {
        $violations.Add('Linear HOME failure cleanup must contain exactly one conditional F3 disable.')
    }
    if ($failurePath -notmatch 'if\s*\(home_f3_enable_confirmed\)[\s\S]*rtpa_mks_servo_can_disable_once[\s\S]*cleanup_disable_ret\s*==\s*RT_EOK[\s\S]*motor->enabled\s*=\s*RT_FALSE[\s\S]*else[\s\S]*motor->enabled\s*=\s*RT_TRUE') {
        $violations.Add('Failure cleanup must disable only after confirmed enable, clear enabled only on ACK, and preserve true/unknown on failure.')
    }

    $disable = $HomeCommand.IndexOf('rtpa_mks_servo_can_disable_once')
    $disableSettle = $HomeCommand.IndexOf(
        'rt_thread_mdelay(RTPA_MKS_HOME_DISABLE_SETTLE_MS)',
        [Math]::Max(0, $disable))
    $strictEnable = $HomeCommand.IndexOf(
        'rtpa_mks_servo_can_enable_once',
        [Math]::Max(0, $disableSettle))
    $homeDispatch = $HomeCommand.IndexOf(
        'rtpa_mks_servo_can_home_once',
        [Math]::Max(0, $strictEnable))
    if (($disable -ge 0) -and ($disableSettle -gt $disable)) {
        $disableGate = $HomeCommand.Substring($disable, $disableSettle - $disable)
        if (($disableGate -notmatch 'if\s*\(ret\s*!=\s*RT_EOK\)[\s\S]*goto\s+linear_home_failed') -or
            ($disableGate -notmatch 'motor->enabled\s*=\s*RT_FALSE')) {
            $violations.Add('Strict F3 disable ACK must fail closed before the Wrong Protect release settle.')
        }
    }
    if (($strictEnable -ge 0) -and ($homeDispatch -gt $strictEnable)) {
        $enableGate = $HomeCommand.Substring($strictEnable, $homeDispatch - $strictEnable)
        if ($enableGate -notmatch 'if\s*\(ret\s*!=\s*RT_EOK\)[\s\S]*goto\s+linear_home_failed') {
            $violations.Add('Strict F3 enable failure must stop before 91H.')
        }
    }
    if (($HomeCommand -match 'rtpa_mks_servo_can_(?:read_stall_once|clear_stall_once)\s*\(') -or
        ($HomeCommand -match 'rtpa_mks_servo_can_clear_stall\s*\(') -or
        ($HomeCommand -match 'rtpa_mks_servo_can_enable\s*\(')) {
        $violations.Add('Linear HOME must not depend on 3EH/3DH or retry-capable protection/enable APIs.')
    }
    return $violations
}

$violations = @(Get-HomeDispatchViolations $homeCommand)
if ($violations.Count -gt 0) {
    throw "Linear HOME disable-release invariants are missing:`n - $($violations -join "`n - ")"
}

$mutations = @(
    @(
        'HOME depends on 3EH',
        '(ret\s*=\s*rtpa_mks_servo_can_enable_once\(&motor->cfg\);)',
        ('ret = rtpa_mks_servo_can_read_stall_once(&motor->cfg, &home_stall_before);' +
        [Environment]::NewLine + '    $1')
    ),
    @(
        'HOME depends on 3DH',
        '(ret\s*=\s*rtpa_mks_servo_can_enable_once\(&motor->cfg\);)',
        ('ret = rtpa_mks_servo_can_clear_stall_once(&motor->cfg);' +
        [Environment]::NewLine + '    $1')
    ),
    @(
        'missing post-disable settle',
        'rt_thread_mdelay\(RTPA_MKS_HOME_DISABLE_SETTLE_MS\);',
        '(void)0;'
    ),
    @(
        'ignored F3 disable ACK failure',
        '(rtpa_mks_servo_can_disable_once\(&motor->cfg\)[\s\S]{0,300}if\s*\(ret\s*!=\s*RT_EOK\)\s*\{[\s\S]{0,200}?)goto\s+linear_home_failed;',
        '$1(void)0;'
    ),
    @(
        'missing strict F3 enable',
        'ret\s*=\s*rtpa_mks_servo_can_enable_once\(&motor->cfg\);',
        'ret = RT_EOK;'
    ),
    @(
        'missing conditional cleanup F3 disable',
        '(linear_home_failed:[\s\S]*?)cleanup_disable_ret\s*=\s*rtpa_mks_servo_can_disable_once\(&motor->cfg\);',
        '$1cleanup_disable_ret = RT_EOK;'
    ),
    @(
        'cleanup lies about failed F3 disable',
        '(else\s*\{\s*)motor->enabled\s*=\s*RT_TRUE;',
        '$1motor->enabled = RT_FALSE;'
    ),
    @(
        'duplicate 91H dispatch',
        '(ret\s*=\s*rtpa_mks_servo_can_home_once\(&motor->cfg,\s*&home_ack_status\);)',
        ('$1' + [Environment]::NewLine + '    $1')
    )
)
foreach ($mutation in $mutations) {
    $mutant = ([regex]$mutation[1]).Replace($homeCommand, $mutation[2], 1)
    if ($mutant -eq $homeCommand) {
        throw "Mutation fixture did not match HOME source: $($mutation[0])"
    }
    if (@(Get-HomeDispatchViolations $mutant).Count -eq 0) {
        throw "Static checks failed to kill HOME mutation: $($mutation[0])"
    }
}

Write-Host 'Linear HOME F3-disable release/no-3EH-3DH/F3-enable static tests passed.'
