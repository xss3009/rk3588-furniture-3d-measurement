$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$stepperPath = Join-Path $root 'applications/rtpa_stepper.c'
$mksPath = Join-Path $root 'applications/rtpa_mks_servo_can.c'
$headerPath = Join-Path $root 'applications/rtpa_mks_servo_can.h'
$stepper = Get-Content -Raw -LiteralPath $stepperPath
$mks = Get-Content -Raw -LiteralPath $mksPath
$header = Get-Content -Raw -LiteralPath $headerPath

function Slice([string]$text, [string]$startMarker, [string]$endMarker) {
    $start = $text.LastIndexOf($startMarker)
    if ($start -lt 0) { throw "Missing marker: $startMarker" }
    $end = $text.IndexOf($endMarker, $start + $startMarker.Length)
    if ($end -lt 0) { throw "Missing marker after $startMarker`: $endMarker" }
    return $text.Substring($start, $end - $start)
}

function Require([string]$text, [string]$pattern, [string]$message) {
    if ($text -notmatch $pattern) { throw $message }
}

if ($stepper -match 'rtpa_stepper_linear_home_align_unknown_position_locked|rtpa_stepper_linear_home_prelift_locked|RTPA_MKS_LINEAR_HOME_PRELIFT_UM') {
    throw 'Production firmware must not retain unknown-position alignment or HOME pre-lift code.'
}

Require $header `
    'rtpa_mks_servo_can_home_once' `
    'The MKS API must expose a single-attempt node2 91H operation.'
Require $header `
    'rtpa_mks_servo_can_stop_once' `
    'The MKS API must expose a strict single-attempt node2 F7 STOP operation.'
Require $header `
    'rtpa_mks_servo_can_set_home_limit_once' `
    'The MKS API must expose a strict single-attempt 8-byte 94H write operation.'

$homeOnce = Slice $mks `
    'int rtpa_mks_servo_can_home_once' `
    'int rtpa_mks_servo_can_home('
foreach ($required in @(
    'rt_bool_t checksum_ok;',
    'cfg->node_id != 2U',
    'payload[0] = RTPA_MKS_CMD_HOME',
    'payload[1] = 0x00U',
    'rtpa_mks_send_checked_once_locked',
    'rtpa_mks_read_frame',
    'rxmsg.len != 3U',
    'rxmsg.data[0] != RTPA_MKS_CMD_HOME',
    'rtpa_mks_checksum',
    'home-once-ack'
)) {
    if (-not $homeOnce.Contains($required)) {
        throw "Single-attempt 91H is missing: $required"
    }
}
if ([regex]::Matches($homeOnce, 'rtpa_mks_send_checked_once_locked\s*\(').Count -ne 1) {
    throw '91H must perform exactly one low-level CAN write.'
}
if ($homeOnce -match 'rtpa_mks_send_checked\s*\(|recover_can|hard_reopen|for\s*\(|while\s*\(') {
    throw '91H must not retry, recover CAN, reopen, or loop.'
}
$rejectedLog = $homeOnce.IndexOf('mks home-once rejected raw frame:')
if ($rejectedLog -lt 0) {
    throw 'A non-success or invalid raw 91H frame must be logged in full.'
}
foreach ($required in @(
    'rxmsg.data[1] > 2U',
    '*status_out = rxmsg.data[1]',
    'rxmsg.data[1] == 1U',
    'rxmsg.id',
    'rxmsg.len',
    'rxmsg.data[0]',
    'rxmsg.data[1]',
    'rxmsg.data[2]',
    'status=%u',
    'checksum=%s',
    'checksum_ok ? "ok" : "bad"'
)) {
    if (-not $homeOnce.Contains($required)) {
        throw "Raw initial 91H evidence is missing: $required"
    }
}
if ($homeOnce -notmatch '\*status_out\s*=\s*rxmsg\.data\[1\][\s\S]{0,260}rxmsg\.data\[1\]\s*==\s*1U[\s\S]{0,300}return\s+RT_EOK') {
    throw 'Valid raw status 0/1/2 must be retained while only status=1 succeeds.'
}

$stopOnce = Slice $mks `
    'int rtpa_mks_servo_can_stop_once' `
    'int rtpa_mks_servo_can_stop('
foreach ($required in @(
    'cfg->node_id != 2U',
    'payload[0] = RTPA_MKS_CMD_EMERGENCY_STOP',
    'rtpa_mks_drain_rx_locked',
    'rtpa_mks_send_checked_once_locked',
    'rtpa_mks_read_frame',
    'rxmsg.id != cfg->node_id',
    'rxmsg.len != 3U',
    'rxmsg.data[0] != RTPA_MKS_CMD_EMERGENCY_STOP',
    'rxmsg.data[1] != 1U',
    'rtpa_mks_checksum',
    'stop-once-ack'
)) {
    if (-not $stopOnce.Contains($required)) {
        throw "Single-attempt F7 STOP is missing: $required"
    }
}
if ([regex]::Matches($stopOnce, 'rtpa_mks_send_checked_once_locked\s*\(').Count -ne 1) {
    throw 'Pre-HOME F7 STOP must perform exactly one low-level CAN write.'
}
if ($stopOnce -match 'rtpa_mks_send_checked\s*\(|recover_can|hard_reopen|for\s*\(|while\s*\(') {
    throw 'Pre-HOME F7 STOP must not retry, recover CAN, reopen, or loop.'
}

$homeLimitOnce = Slice $mks `
    'int rtpa_mks_servo_can_set_home_limit_once' `
    'int rtpa_mks_servo_can_read_config('
foreach ($required in @(
    'cfg->node_id != 2U',
    'status_out == RT_NULL',
    '*status_out = 0U',
    'payload[0] = RTPA_MKS_CMD_SET_HOME_LIMIT',
    'payload[6] = (rt_uint8_t)(current_ma & 0xFFU)',
    'rtpa_mks_drain_rx_locked',
    'rtpa_mks_send_checked_once_locked',
    'rtpa_mks_read_frame',
    'rxmsg.id != 2U',
    'rxmsg.len != 3U',
    'rxmsg.data[0] != RTPA_MKS_CMD_SET_HOME_LIMIT',
    'rxmsg.data[1] != 1U',
    'rtpa_mks_checksum',
    '*status_out = rxmsg.data[1]',
    'home-limit-once-ack'
)) {
    if (-not $homeLimitOnce.Contains($required)) {
        throw "Strict single-attempt 94H write/ACK is missing: $required"
    }
}
if ([regex]::Matches($homeLimitOnce, 'rtpa_mks_send_checked_once_locked\s*\(').Count -ne 1) {
    throw '94H must perform exactly one low-level CAN write of its seven data bytes plus checksum.'
}
if ($homeLimitOnce -match 'rtpa_mks_send_checked\s*\(|read_home_limit|recover_can|hard_reopen|servo_can_(?:reset|reboot)|for\s*\(|while\s*\(') {
    throw 'Production 94H write must not retry, read back, recover CAN, reopen, reboot, or loop.'
}

$homeFunction = Slice $stepper `
    'static rt_uint32_t rtpa_stepper_home_locked' `
    'static rt_uint32_t rtpa_stepper_set_zero_locked'
$linearStart = $homeFunction.IndexOf('/* Linear mechanical origin HOME')
if ($linearStart -lt 0) {
    throw 'Linear mechanical origin HOME marker is missing.'
}
$linear = $homeFunction.Substring($linearStart)
foreach ($forbidden in @(
    'rtpa_stepper_linear_home_align_unknown_position_locked',
    'rtpa_stepper_linear_home_prelift_locked',
    'rtpa_stepper_linear_motion_preflight_locked',
    'rtpa_stepper_prepare_motor_locked',
    'rtpa_stepper_enable_checked_locked',
    'rtpa_mks_servo_can_set_zero',
    'rtpa_mks_servo_can_read_position_error',
    'rtpa_mks_servo_can_enable(',
    'rtpa_mks_servo_can_move',
    'rtpa_mks_servo_can_read_stall_once',
    'rtpa_mks_servo_can_clear_stall_once',
    'RTPA_MKS_CMD_MOVE_ABS',
    '0xF5',
    '0xFD'
)) {
    if ($linear.Contains($forbidden)) {
        throw "Origin HOME must not use forbidden alignment/prelift/motion path: $forbidden"
    }
}

foreach ($required in @(
    'rtpa_mks_servo_can_read_run_status',
    'run_status != RTPA_MKS_RUN_STATUS_STOPPED',
    'rtpa_mks_servo_can_stop_once',
    'rtpa_mks_servo_can_disable_once',
    'rt_thread_mdelay(RTPA_MKS_HOME_DISABLE_SETTLE_MS)',
    'rtpa_mks_servo_can_set_work_mode',
    '"home-active-report"',
    'rtpa_mks_servo_can_set_home_params',
    'if (!motor->home_limit_configured_this_boot)',
    'rtpa_mks_servo_can_read_home_limit_once',
    'if (motor->home_limit_write_attempted_this_boot)',
    'home_limit_write_attempted_this_boot = RT_TRUE',
    'rtpa_mks_servo_can_set_home_limit_once',
    'home_limit_status != 1U',
    'home_config_verify_failed = RT_TRUE',
    'home_limit_configured_this_boot = RT_TRUE',
    'rtpa_mks_servo_can_read_home_status',
    'rtpa_mks_servo_can_enable_once',
    'rtpa_mks_servo_can_home_once'
)) {
    if (-not $linear.Contains($required)) {
        throw "Origin HOME is missing its fail-closed sequence: $required"
    }
}

Require $linear `
    'home_dir\s*=\s*RTPA_MKS_LINEAR_HOME_DIR' `
    'Origin HOME direction must be the fixed verified direction.'
Require $linear `
    'current_ma\s*=\s*RTPA_MKS_LINEAR_HOME_CURRENT_MA' `
    'Origin HOME current must be the fixed 800 mA safety value.'
Require $linear `
    'offset\s*=\s*RTPA_MKS_LINEAR_HOME_RETRACE_COUNTS' `
    'Origin HOME retrace must use the working-baseline 512-count value.'
Require $linear `
    'rtpa_mks_servo_can_set_home_params\s*\([\s\S]*?0U,\s*home_dir,\s*RTPA_MKS_LINEAR_HOME_SPEED_RPM,\s*0U,\s*1U\s*\)' `
    '90H must configure trigger=0, fixed direction, 150 RPM, end-limit=0, and mechanical mode=1.'
Require $linear `
    'rtpa_stepper_set_reply_mode_locked\(motor_id,\s*RT_TRUE,\s*RT_TRUE,\s*RT_FALSE,\s*RT_FALSE,\s*"home-active-report"' `
    'Origin HOME must require a real active-report ACK before 90H/94H/3BH/91H.'
if ($linear -match '"home-config-read"') {
    throw 'Origin HOME must not return to mode00 before HOME configuration traffic.'
}
if ($linear -match 'cmd->accel|cmd->home_current_ma|cmd->home_offset_counts') {
    throw 'Origin HOME safety parameters must not be caller-overridable.'
}

$ordered = @(
    'rtpa_mks_servo_can_set_work_mode',
    'rtpa_mks_servo_can_read_run_status',
    'run_status != RTPA_MKS_RUN_STATUS_STOPPED',
    'rtpa_mks_servo_can_stop_once',
    'rtpa_mks_servo_can_disable_once',
    'rt_thread_mdelay(RTPA_MKS_HOME_DISABLE_SETTLE_MS)',
    '"home-active-report"',
    'rtpa_mks_servo_can_set_home_params',
    'if (!motor->home_limit_configured_this_boot)',
    'rtpa_mks_servo_can_read_home_limit_once',
    'if (motor->home_limit_write_attempted_this_boot)',
    'motor->home_limit_write_attempted_this_boot = RT_TRUE',
    'rtpa_mks_servo_can_set_home_limit_once',
    'home_limit_status != 1U',
    'home_config_verify_failed = RT_TRUE',
    'motor->home_limit_configured_this_boot = RT_TRUE',
    'rtpa_mks_servo_can_read_home_status',
    'rtpa_mks_servo_can_enable_once',
    'rtpa_mks_servo_can_home_once'
)
$offsetIndex = 0
foreach ($marker in $ordered) {
    $next = $linear.IndexOf($marker, $offsetIndex)
    if ($next -lt 0) { throw "Origin HOME sequence is out of order at $marker" }
    $offsetIndex = $next + $marker.Length
}
$failureLabel = $linear.IndexOf('linear_home_failed:')
if ($failureLabel -lt 0) {
    throw 'Origin HOME failure cleanup label is missing.'
}
$dispatchPath = $linear.Substring(0, $failureLabel)
$failurePath = $linear.Substring($failureLabel)
if ([regex]::Matches($dispatchPath, 'rtpa_mks_servo_can_stop_once\s*\(').Count -ne 1 -or
    [regex]::Matches($dispatchPath, 'rtpa_mks_servo_can_disable_once\s*\(').Count -ne 1 -or
    [regex]::Matches($failurePath, 'rtpa_mks_servo_can_disable_once\s*\(').Count -ne 1 -or
    [regex]::Matches($linear, 'rt_thread_mdelay\(RTPA_MKS_HOME_DISABLE_SETTLE_MS\)').Count -ne 1 -or
    [regex]::Matches($linear, 'rtpa_mks_servo_can_read_home_limit_once\s*\(').Count -ne 1 -or
    [regex]::Matches($linear, 'rtpa_mks_servo_can_set_home_limit_once\s*\(').Count -ne 1 -or
    [regex]::Matches($linear, 'rtpa_mks_servo_can_read_stall_once\s*\(').Count -ne 0 -or
    [regex]::Matches($linear, 'rtpa_mks_servo_can_clear_stall_once\s*\(').Count -ne 0 -or
    [regex]::Matches($linear, 'rtpa_mks_servo_can_enable_once\s*\(').Count -ne 1 -or
    [regex]::Matches($linear, 'rtpa_mks_servo_can_home_once\s*\(').Count -ne 1) {
    throw 'Origin HOME must contain one dispatch F7/F3 disable/settle, one conditional cleanup F3 disable, strict 94H, no 3EH/3DH dependency, one F3 enable, and one 91H.'
}
if ($failurePath -notmatch 'if\s*\(home_f3_enable_confirmed\)[\s\S]*rtpa_mks_servo_can_disable_once[\s\S]*cleanup_disable_ret\s*==\s*RT_EOK[\s\S]*motor->enabled\s*=\s*RT_FALSE[\s\S]*else[\s\S]*motor->enabled\s*=\s*RT_TRUE') {
    throw 'Origin HOME failure cleanup must track the confirmed F3 state instead of reporting a false disabled state.'
}
$preHomeStop = $linear.IndexOf('rtpa_mks_servo_can_stop_once')
$disable = $linear.IndexOf('rtpa_mks_servo_can_disable_once', $preHomeStop)
$stopFailure = $linear.IndexOf('goto linear_home_failed;', $preHomeStop)
if (($preHomeStop -lt 0) -or ($stopFailure -le $preHomeStop) -or
    ($disable -le $stopFailure)) {
    throw 'A failed pre-HOME F7 ACK must terminate HOME before F3 and all later CAN traffic.'
}
if ($linear -match 'home_limit_(?:write_attempted|configured)_this_boot\s*=\s*RT_FALSE') {
    throw 'Production HOME must not re-arm either per-RT-boot 94H state bit.'
}
Require $linear `
    'home_config_verify_failed[\s\S]*RTPA_STEPPER_RESULT_HOME_ALIGNMENT_ERROR' `
    'A failed or uncertain 94H write gate must publish result code 6, not a CAN hardware error.'
$dispatch = $linear.IndexOf('rtpa_mks_servo_can_home_once')
$movingTrue = $linear.IndexOf('motor->moving = RT_TRUE;', $dispatch)
$homingTrue = $linear.IndexOf('motor->homing = RT_TRUE;', $dispatch)
if (($dispatch -lt 0) -or ($movingTrue -lt 0) -or ($homingTrue -lt 0)) {
    throw 'HOME may publish physical motion only after the 91H ACK.'
}

Write-Host 'Direct mechanical origin HOME static tests passed.'
