$ErrorActionPreference = 'Stop'

$root = Resolve-Path (Join-Path $PSScriptRoot '..\..\..\..')
$stepperPath = Join-Path $root 'bsp\rockchip\rk3588-64\applications\rtpa_stepper.c'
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

$homePositionConfirm = Get-FunctionSlice `
    $stepper `
    'static rt_bool_t rtpa_stepper_confirm_linear_home_position_locked' `
    'static rt_bool_t rtpa_stepper_confirm_linear_home_position_lossy_locked' `
    'strict direct 31H home-position confirmation'

$lossyHomePositionConfirm = Get-FunctionSlice `
    $stepper `
    'static rt_bool_t rtpa_stepper_confirm_linear_home_position_lossy_locked' `
    'static rt_bool_t rtpa_stepper_complete_linear_home_locked' `
    'loss-tolerant direct 31H home-position confirmation'

$homeComplete = Get-FunctionSlice `
    $stepper `
    'static rt_bool_t rtpa_stepper_complete_linear_home_locked' `
    'static rt_bool_t rtpa_stepper_recover_driver_locked' `
    'linear home completion'

$homeCommand = Get-FunctionSlice `
    $stepper `
    'static rt_uint32_t rtpa_stepper_home_locked' `
    'static rt_uint32_t rtpa_stepper_set_zero_locked' `
    'home command'

$rawCommand = Get-FunctionSlice `
    $stepper `
    'static int mks_posraw1' `
    'static int mks_read0' `
    'raw node2 position command'

Require-Text $stepper `
    '#define\s+RTPA_MKS_HOME_POSITION_TOLERANCE_COUNTS\s+64LL' `
    'The secondary endpoint-stability tolerance must remain 64 counts.'
Require-Text $stepper `
    '#define\s+RTPA_MKS_HOME_POSITION_STABLE_POLLS\s+3U' `
    'The secondary home-position confirmation must require three samples.'
Require-Text $stepper `
    '#define\s+RTPA_MKS_HOME_POSITION_CONFIRM_POLL_MS\s+\d+U' `
    'The direct position confirmations must be separated by a bounded delay.'
Require-Text $stepper `
    '#define\s+RTPA_MKS_LINEAR_HOME_ENDPOINT_MAX_UM\s+5000LL' `
    'The secondary endpoint evidence must be restricted to the low-end mechanical home region.'

Require-Text $homePositionConfirm `
    'rtpa_mks_servo_can_read_position\(' `
    'Each secondary confirmation sample must come directly from MKS 31H.'
Require-Text $homePositionConfirm `
    'for\s*\(\s*poll\s*=\s*0U;\s*poll\s*<\s*RTPA_MKS_HOME_POSITION_STABLE_POLLS' `
    'The secondary confirmation must perform the configured number of direct samples.'
Require-Text $homePositionConfirm `
    'ret\s*!=\s*RT_EOK[\s\S]*return\s+RT_FALSE' `
    'Any failed 31H read must reject the secondary confirmation.'
Require-Text $homePositionConfirm `
    'rtpa_stepper_linear_feedback_in_range\(logical_counts\)[\s\S]*return\s+RT_FALSE' `
    'Every endpoint sample must remain inside the configured linear travel range.'
Require-Text $homePositionConfirm `
    'logical_counts\s*>\s*rtpa_mks_linear_um_to_counts\(\s*\(rt_int32_t\)RTPA_MKS_LINEAR_HOME_ENDPOINT_MAX_UM\s*\)[\s\S]*return\s+RT_FALSE' `
    'A stable position away from the low-end mechanical home region must be rejected.'
Require-Text $homePositionConfirm `
    'rtpa_stepper_abs_i64\(logical_counts\s*-\s*previous_counts\)\s*>\s*RTPA_MKS_HOME_POSITION_TOLERANCE_COUNTS[\s\S]*return\s+RT_FALSE' `
    'Consecutive endpoint samples must remain inside the stability tolerance.'
Reject-Text $homePositionConfirm `
    'rtpa_stepper_abs_i64\(logical_counts\)\s*>\s*RTPA_MKS_HOME_POSITION_TOLERANCE_COUNTS' `
    'Mechanical endpoint evidence must not require the pre-zero encoder coordinate to already be zero.'
Require-Text $homePositionConfirm `
    'rt_thread_mdelay\(RTPA_MKS_HOME_POSITION_CONFIRM_POLL_MS\)' `
    'Stable samples must not be taken back-to-back without a delay.'
Reject-Text $homePositionConfirm `
    'rtpa_stepper_finish_home_locked|rtpa_mks_servo_can_set_zero|motor->actual_position_counts\s*=' `
    'The evidence collector must not establish or mutate the software zero.'

Require-Text $lossyHomePositionConfirm `
    'attempt\s*<\s*RTPA_MKS_HOME_POSITION_CONFIRM_MAX_ATTEMPTS' `
    'Loss-tolerant endpoint confirmation must have a finite attempt limit.'
Require-Text $lossyHomePositionConfirm `
    'ret\s*!=\s*RT_EOK[\s\S]{0,300}continue' `
    'An intermittent 31H timeout must consume an attempt and continue.'
Require-Text $lossyHomePositionConfirm `
    'stable_samples\+\+' `
    'Loss-tolerant confirmation must count stable successful samples.'
Require-Text $lossyHomePositionConfirm `
    'stable_samples\s*>=\s*RTPA_MKS_HOME_POSITION_STABLE_POLLS' `
    'Loss-tolerant confirmation must still require the configured stable sample count.'
Reject-Text $lossyHomePositionConfirm `
    'rtpa_stepper_finish_home_locked|rtpa_mks_servo_can_set_zero|zero_valid\s*=' `
    'Loss-tolerant evidence collection must not establish a software zero.'

Require-Text $homeComplete `
    'limit_status\s*==\s*2U[\s\S]{0,700}motor->initialized\s*=\s*RT_FALSE[\s\S]{0,300}motor->zero_valid\s*=\s*RT_FALSE[\s\S]{0,700}return\s+RT_FALSE' `
    'An explicit 3BH HOME-failed status must invalidate initialization and zero state.'
Require-Text $homeComplete `
    'home_status_valid\s*&&\s*\(limit_status\s*==\s*0U\)[\s\S]*return\s+RT_FALSE' `
    'An in-progress 3BH status must not be accepted as completed homing.'
Require-Text $homeComplete `
    '!motor->home_start_zero_valid[\s\S]{0,900}rtpa_stepper_linear_driver_stopped_locked' `
    'Unreadable 3BH with no travel evidence must require an explicit F1 stopped result.'
Reject-Text $homeComplete `
    'start position lacks travel evidence' `
    'A low-end HOME after reboot must not fail before hardware F1 and endpoint validation.'

$homeConfirmCalls = ([regex]::Matches(
    $homeComplete,
    'rtpa_stepper_confirm_linear_home_position_locked\('
)).Count
if ($homeConfirmCalls -ne 2) {
    throw "Linear HOME must confirm endpoint position exactly twice on the status=1 path; found $homeConfirmCalls calls."
}

$lossyHomeConfirmCalls = ([regex]::Matches(
    $homeComplete,
    'rtpa_stepper_confirm_linear_home_position_lossy_locked\('
)).Count
if ($lossyHomeConfirmCalls -ne 2) {
    throw "Linear HOME must confirm endpoint position exactly twice on the loss-tolerant path; found $lossyHomeConfirmCalls calls."
}

Require-Order $homeComplete @(
    'rtpa_mks_servo_can_read_home_status',
    'if (!home_status_valid)',
    'if (home_status_valid && (limit_status == 2U))',
    'rtpa_stepper_confirm_linear_home_position_lossy_locked',
    'rtpa_mks_servo_can_stop',
    'rt_thread_mdelay(RTPA_MKS_HOME_REARM_SETTLE_MS)',
    'rtpa_stepper_confirm_linear_home_position_lossy_locked',
    'rtpa_stepper_confirm_linear_zero_locked'
) 'Mechanical endpoint evidence must be confirmed both before and after stop, before set-zero.'

$failMotion = Get-FunctionSlice `
    $stepper `
    'static void rtpa_stepper_fail_motion_locked' `
    'static void rtpa_stepper_abort_motion_locked' `
    'motion failure cleanup'

Require-Text $failMotion `
    'ret\s*=\s*rtpa_mks_servo_can_stop\(&motor->cfg\)' `
    'A failed HOME must always attempt to stop the physical axis.'
Reject-Text $failMotion `
    'if\s*\(\s*motor->initialized\s*\)\s*\{[\s\S]*rtpa_mks_servo_can_stop' `
    'The physical stop attempt must not depend on the software initialized flag.'

$homeSetZeroCalls = ([regex]::Matches($homeCommand, 'rtpa_mks_servo_can_set_zero')).Count
if ($homeSetZeroCalls -ne 1) {
    throw "HOME must contain only the turntable zero command; found $homeSetZeroCalls set-zero calls."
}
Require-Text $homeCommand `
    'cmd->motor\s*==\s*RTPA_STEPPER_MOTOR_TURNTABLE[\s\S]{0,500}rtpa_mks_servo_can_set_zero' `
    'Only the turntable HOME branch may clear the driver position before returning.'

Require-Text $rawCommand `
    'rtpa_mks_servo_can_read_position\(' `
    'mks_posraw1 must read the hardware position directly.'
Require-Text $rawCommand `
    'raw_motor' `
    'mks_posraw1 must print the unmodified motor-side count.'
Reject-Text $rawCommand `
    'motor->actual_position_counts\s*=|motor->target_position_counts\s*=|zero_valid\s*=' `
    'mks_posraw1 must not mutate software motion or zero state.'
Require-Text $stepper `
    'MSH_CMD_EXPORT\(mks_posraw1,' `
    'The direct node2 position diagnostic must be exported to MSH.'

Write-Host 'Linear home direct-position fallback static tests passed.'
