$ErrorActionPreference = 'Stop'

$root = Resolve-Path (Join-Path $PSScriptRoot '..\..\..\..')
$canPath = Join-Path $root 'bsp\rockchip\rk3588-64\applications\rtpa_mks_servo_can.c'
$stepperPath = Join-Path $root 'bsp\rockchip\rk3588-64\applications\rtpa_stepper.c'
$can = Get-Content $canPath -Raw
$stepper = Get-Content $stepperPath -Raw

function Get-FunctionSlice(
    [string]$text,
    [string]$startMarker,
    [string]$endMarker,
    [string]$description
) {
    $start = $text.LastIndexOf($startMarker)
    if ($start -lt 0) {
        throw "$description start marker is missing."
    }

    $end = $text.IndexOf($endMarker, $start + $startMarker.Length)
    if ($end -lt 0) {
        throw "$description end marker is missing."
    }

    return $text.Substring($start, $end - $start)
}

function Require-Text([string]$text, [string]$pattern, [string]$message) {
    if ($text -notmatch $pattern) {
        throw $message
    }
}

function Reject-Text([string]$text, [string]$pattern, [string]$message) {
    if ($text -match $pattern) {
        throw $message
    }
}

function Require-Order(
    [string]$text,
    [string[]]$markers,
    [string]$message
) {
    $offset = 0
    foreach ($marker in $markers) {
        $index = $text.IndexOf($marker, $offset)
        if ($index -lt 0) {
            throw "$message Missing marker: $marker"
        }
        $offset = $index + $marker.Length
    }
}

$homeLimit = Get-FunctionSlice `
    $can `
    'int rtpa_mks_servo_can_set_home_limit(const struct rtpa_mks_motor_cfg *cfg,' `
    'int rtpa_mks_servo_can_home' `
    'home-limit configuration function'

$writeRetries = Get-FunctionSlice `
    $can `
    'static rt_uint32_t rtpa_mks_write_retries_for_cmd' `
    'static rt_uint32_t rtpa_mks_status_timeout_for_cmd' `
    'CAN command write-retry selector'

$homeLimitWait = Get-FunctionSlice `
    $can `
    'static int rtpa_mks_send_home_limit_checked' `
    'int rtpa_mks_servo_can_init' `
    'home-limit long-wait helper'

$homeLimitReadback = Get-FunctionSlice `
    $can `
    'static int rtpa_mks_verify_home_limit_readback_locked' `
    'static int rtpa_mks_send_home_limit_checked' `
    'home-limit readback verification helper'

$homeComplete = Get-FunctionSlice `
    $stepper `
    'static rt_bool_t rtpa_stepper_complete_linear_home_locked' `
    'static rt_bool_t rtpa_stepper_recover_driver_locked' `
    'linear home completion function'

Require-Text $stepper `
    '#define\s+RTPA_MKS_LINEAR_HOME_RETRACE_COUNTS\s+512LL' `
    'Node-2 mechanical home must retain the verified 512-count retrace distance.'
Require-Text $stepper `
    '#define\s+RTPA_MKS_LINEAR_HOME_CURRENT_MA\s+800U' `
    'Node-2 mechanical home must retain the working-baseline and persisted 800 mA current.'
Require-Text $stepper `
    '#define\s+RTPA_MKS_HOME_PARAM_APPLY_DELAY_MS\s+3000U' `
    'MKS V1.0.9 must receive a three-second persistence window between 0x90 and 0x94.'
Require-Text $can `
    '#define\s+RTPA_MKS_HOME_LIMIT_RETRIES\s+[2-9][0-9]*U' `
    'Home-limit persistence must use a bounded retry count greater than one.'
Require-Text $can `
    '#define\s+RTPA_MKS_HOME_LIMIT_RETRY_MS\s+[1-9][0-9]*U' `
    'Home-limit retries must have a nonzero settling delay.'
Require-Text $writeRetries `
    'cmd\s*==\s*RTPA_MKS_CMD_SET_HOME_LIMIT[\s\S]*return\s+1U' `
    'Each 0x94 attempt must perform exactly one low-level CAN write.'
Require-Text $homeLimitWait `
    'for\s*\([\s\S]*RTPA_MKS_HOME_LIMIT_RETRIES' `
    'The home-limit helper must retry a lost 0x94 status response a bounded number of times.'
Require-Text $homeLimitWait `
    'rtpa_mks_send_checked\(' `
    'Every home-limit retry must resend the same checked 0x94 frame.'
Require-Text $homeLimitWait `
    'rtpa_mks_read_frame\([\s\S]*RTPA_MKS_CMD_SET_HOME_LIMIT[\s\S]*3U' `
    'Every home-limit attempt must wait for the documented three-byte status response.'
Require-Text $homeLimitWait `
    'rxmsg\.len\s*!=\s*3U' `
    'The documented 0x94 status response must be rejected unless its DLC is exactly three.'
Require-Text $homeLimitWait `
    'rtpa_mks_checksum\(' `
    'Every received home-limit reply must pass checksum validation.'
Require-Text $homeLimitWait `
    'rtpa_mks_drain_rx_locked\(' `
    'Every retry must discard stale frames before resending 0x94.'
Require-Text $homeLimitWait `
    'rt_thread_mdelay\(RTPA_MKS_HOME_LIMIT_RETRY_MS\)' `
    'The helper must delay between retries instead of flooding the CAN node.'
Require-Text $homeLimitWait `
    'rtpa_mks_verify_home_limit_readback_locked\(' `
    'A missing 0x94 status reply must trigger strict readback verification.'
Require-Text $homeLimitWait `
    'return\s+ret' `
    'The helper must return failure after exhausting retries.'
Require-Text $homeLimit `
    'rtpa_mks_send_home_limit_checked\(' `
    'set_home_limit must use the bounded status-confirmed helper.'

Require-Text $homeLimitReadback `
    'read_payload\[0\]\s*=\s*0x00U[\s\S]*read_payload\[1\]\s*=\s*RTPA_MKS_CMD_SET_HOME_LIMIT' `
    'Readback verification must issue the documented 00H 94H configuration query.'
Require-Text $homeLimitReadback `
    'rxmsg\.len\s*!=\s*8U' `
    'Readback verification must require the complete eight-byte 0x94 response.'
Require-Text $homeLimitReadback `
    'rtpa_mks_checksum\(' `
    'Readback verification must reject a response with an invalid checksum.'
Require-Text $homeLimitReadback `
    'rt_memcmp\(&rxmsg\.data\[1\],\s*&write_payload\[1\],\s*6U\)' `
    'Readback verification must compare all six persisted parameter bytes.'
Require-Text $homeLimitReadback `
    '\*status_out\s*=\s*1U' `
    'A verified readback must synthesize success status for the caller.'
Require-Text $homeLimitReadback `
    'return\s+RT_EOK' `
    'Only a fully matching readback may return success.'

Require-Text $homeComplete `
    'rtpa_mks_servo_can_read_home_status\(' `
    'Linear home completion must read the driver mechanical-home status.'
Require-Text $homeComplete `
    'limit_status\s*==\s*2U[\s\S]{0,700}motor->zero_valid\s*=\s*RT_FALSE[\s\S]{0,700}return\s+RT_FALSE' `
    'The documented 3BH HOME-failed status must reject HOME.'
Require-Text $homeComplete `
    '!home_status_valid[\s\S]*home_start_position_counts\s*<=[\s\S]*RTPA_MKS_LINEAR_HOME_ENDPOINT_MAX_UM[\s\S]*zero_valid\s*=\s*RT_FALSE[\s\S]*return\s+RT_FALSE' `
    'Unreadable 3BH may fall back only when the starting position proves real HOME travel.'
Require-Text $homeComplete `
    'start-to-end endpoint evidence confirmed without 3BH' `
    'The fallback path must identify the stronger start-to-end evidence requirement.'
Require-Text $stepper `
    '#define\s+RTPA_MKS_HOME_POSITION_CONFIRM_MAX_ATTEMPTS\s+20U' `
    'Endpoint confirmation must tolerate bounded intermittent position-read loss.'
Require-Order $homeComplete @(
    'rtpa_mks_servo_can_read_home_status',
    'if (!home_status_valid)',
    'if (home_status_valid && (limit_status == 2U))',
    'rtpa_stepper_confirm_linear_home_position_lossy_locked',
    'rtpa_mks_servo_can_stop',
    'rtpa_stepper_confirm_linear_zero_locked'
) 'Mechanical HOME evidence must happen before stop/rearm/set-zero.'

Write-Host 'Linear home-limit long-wait and mechanical-status gate static tests passed.'
