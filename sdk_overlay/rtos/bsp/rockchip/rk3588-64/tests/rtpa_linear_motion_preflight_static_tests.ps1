$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$path = Join-Path $root 'applications/rtpa_stepper.c'
$source = Get-Content -Raw -LiteralPath $path

if ($source -match 'RTPA_MKS_LINEAR_DRIVER_ERROR_LIMIT|rtpa_stepper_linear_driver_error_exceeded_locked') {
    throw 'The obsolete fail-open 4096-count guard must not coexist with the shared 512-count fail-closed preflight.'
}

function Function-Body([string]$signature, [string]$nextSignature) {
    $start = $source.LastIndexOf($signature)
    if ($start -lt 0) { throw "Missing function: $signature" }
    $end = $source.IndexOf($nextSignature, $start + $signature.Length)
    if ($end -lt 0) { throw "Missing next function after: $signature" }
    return $source.Substring($start, $end - $start)
}

$preflight = Function-Body `
    'static rt_uint32_t rtpa_stepper_linear_motion_preflight_locked' `
    'static int rtpa_stepper_enable_checked_locked'
foreach ($required in @(
    'rtpa_mks_servo_can_read_run_status',
    'rtpa_mks_servo_can_read_position_error',
    '39H diagnostic only',
    'rtpa_mks_servo_can_read_position',
    'rtpa_stepper_commit_hardware_position_locked',
    'run_ret != RT_EOK',
    'run_status != RTPA_MKS_RUN_STATUS_STOPPED',
    'position_ret != RT_EOK',
    'motor->initialized = RT_FALSE',
    'motor->zero_valid = RT_FALSE',
    'RTPA_STEPPER_RESULT_HW_ERROR'
)) {
    if (-not $preflight.Contains($required)) {
        throw "Linear motion preflight is missing required fail-closed behavior: $required"
    }
}
if ($preflight -match 'RTPA_MKS_LINEAR_SAFE_RECOVER_ERROR_LIMIT') {
    throw '39H commanded-actual diagnostic data must not block ordinary motion.'
}

$checkedEnable = Function-Body `
    'static int rtpa_stepper_enable_checked_locked' `
    'static rt_bool_t rtpa_stepper_retry_absolute_move_locked'
if ($checkedEnable -notmatch 'rtpa_stepper_linear_motion_preflight_locked[\s\S]{0,220}rtpa_mks_servo_can_enable\(&motor->cfg,\s*RT_TRUE\)') {
    throw 'Every ordinary linear enable must pass the shared preflight wrapper.'
}

$move = Function-Body `
    'static rt_uint32_t rtpa_stepper_move_counts_locked' `
    'static rt_uint32_t rtpa_stepper_home_locked'
$moveGate = $move.IndexOf('rtpa_stepper_linear_motion_preflight_locked')
$movePrepare = $move.IndexOf('rtpa_stepper_prepare_motor_locked')
if (($moveGate -lt 0) -or ($movePrepare -lt 0) -or ($moveGate -gt $movePrepare)) {
    throw 'Linear move must pass hardware protection preflight before prepare/enable traffic.'
}
$zeroGate = $move.IndexOf('if (absolute && !motor->zero_valid)')
if (($zeroGate -lt 0) -or ($zeroGate -gt $moveGate)) {
    throw 'Absolute motion must reject an invalid software zero before preflight or prepare traffic.'
}
if ($move -match 'send move anyway') {
    throw 'Linear movement must never continue to F5 after rearm or work-mode setup fails.'
}
$rearmStart = $move.IndexOf('ret = rtpa_stepper_enable_checked_locked')
$moveStart = $move.IndexOf('rtpa_mks_servo_can_move_start', $rearmStart)
if (($rearmStart -lt 0) -or ($moveStart -lt 0)) {
    throw 'Linear movement is missing the checked rearm or F5 dispatch path.'
}
$rearmBlock = $move.Substring($rearmStart, $moveStart - $rearmStart)
if ($rearmBlock -notmatch 'if\s*\(ret\s*!=\s*RT_EOK\)[\s\S]*return\s+RTPA_STEPPER_RESULT_HW_ERROR') {
    throw 'A failed linear rearm must publish failure and return before F5 dispatch.'
}

$homeBody = Function-Body `
    'static rt_uint32_t rtpa_stepper_home_locked' `
    'static rt_uint32_t rtpa_stepper_set_zero_locked'
if ($homeBody -match 'rtpa_stepper_linear_motion_preflight_locked|rtpa_stepper_prepare_motor_locked_ex') {
    throw 'Origin HOME must not use the ordinary 39H motion preflight or prepare/enable path.'
}
if ($homeBody -notmatch 'rtpa_mks_servo_can_read_run_status[\s\S]*rtpa_mks_servo_can_disable_once[\s\S]*rtpa_mks_servo_can_home_once') {
    throw 'Origin HOME must retain its F1 stopped, strict F3 disable, and direct 91H gates.'
}

$enable = Function-Body `
    'static rt_uint32_t rtpa_stepper_enable_locked' `
    'static rt_uint32_t rtpa_stepper_move_counts_locked'
if ($enable -notmatch 'enable\s*&&[\s\S]{0,180}rtpa_stepper_linear_motion_preflight_locked') {
    throw 'Linear enable must be blocked by hardware protection preflight.'
}
if ($enable -notmatch 'if\s*\(!enable\)[\s\S]{0,500}rtpa_stepper_hw_init_locked[\s\S]{0,500}rtpa_mks_servo_can_enable\(&motor->cfg,\s*RT_FALSE\)') {
    throw 'DISABLE must bypass prepare and directly disable after CAN initialization.'
}

$stop = Function-Body `
    'static rt_uint32_t rtpa_stepper_stop_locked' `
    'static rt_uint32_t rtpa_stepper_enable_locked'
if ($stop -match 'rtpa_stepper_prepare_motor_locked') {
    throw 'STOP must never call prepare because prepare can enable the protected motor.'
}
if ($stop -notmatch 'rtpa_stepper_hw_init_locked[\s\S]{0,500}rtpa_mks_servo_can_stop') {
    throw 'STOP must initialize CAN and directly send the stop command.'
}

$retry = Function-Body `
    'static rt_bool_t rtpa_stepper_retry_absolute_move_locked' `
    'static rt_bool_t rtpa_stepper_position_probe_fallback_locked'
if ($retry -notmatch 'motor_id\s*!=\s*RTPA_STEPPER_MOTOR_TURNTABLE[\s\S]{0,260}return\s+RT_FALSE') {
    throw 'Linear motion must be rejected before the physical absolute resend path.'
}
if ($retry -match 'rtpa_stepper_linear_motion_preflight_locked|rtpa_stepper_linear_driver_error_exceeded_locked') {
    throw 'Turntable-only retry must not retain any linear preflight or legacy 39H retry path.'
}

$setZero = Function-Body `
    'static rt_uint32_t rtpa_stepper_set_zero_locked' `
    'static rt_uint32_t rtpa_stepper_read_pos_locked'
$zeroGate = $setZero.IndexOf('rtpa_stepper_linear_motion_preflight_locked')
$zeroPrepare = $setZero.IndexOf('rtpa_stepper_prepare_motor_locked')
if (($zeroGate -lt 0) -or ($zeroPrepare -lt 0) -or ($zeroGate -gt $zeroPrepare)) {
    throw 'Linear set-zero must pass hardware protection preflight before prepare traffic.'
}

$dual = Function-Body `
    'static rt_uint32_t mks_dual_move_counts_checked_locked' `
    'static rt_uint32_t mks_dual_estimate_axis_wait_ms'
$dualGate = $dual.IndexOf('rtpa_stepper_linear_motion_preflight_locked')
$dualPrepare = $dual.IndexOf('rtpa_stepper_prepare_motor_locked')
if (($dualGate -lt 0) -or ($dualPrepare -lt 0) -or ($dualGate -gt $dualPrepare)) {
    throw 'Dual-axis linear movement must preflight before prepare or movement.'
}

$diagMove = Function-Body `
    'static int mks_linear_diag_move' `
    'static int mks_f4diag1'
$diagGate = $diagMove.IndexOf('rtpa_stepper_linear_motion_preflight_locked')
$diagEnable = $diagMove.IndexOf('rtpa_stepper_enable_checked_locked')
if (($diagGate -lt 0) -or ($diagEnable -lt 0) -or ($diagGate -gt $diagEnable)) {
    throw 'F4/F5 diagnostics must preflight before enabling or moving ID2.'
}

$zeroDiag = Function-Body `
    'static int mks_zero_diag1' `
    'static int mks_stall_axis'
$zeroDiagGate = $zeroDiag.IndexOf('rtpa_stepper_linear_motion_preflight_locked')
$zeroDiagEnable = $zeroDiag.IndexOf('rtpa_stepper_enable_checked_locked')
if (($zeroDiagGate -lt 0) -or ($zeroDiagEnable -lt 0) -or ($zeroDiagGate -gt $zeroDiagEnable)) {
    throw 'Set-zero diagnostics must preflight before enabling or writing zero.'
}

if ($preflight -notmatch 'motor->moving\s*=\s*\(run_status\s*!=\s*RTPA_MKS_RUN_STATUS_STOPPED\)') {
    throw 'A successful F1H non-stopped response must be published as hardware moving.'
}
if ($preflight -notmatch 'motor->homing\s*=\s*\(run_status\s*==\s*RTPA_MKS_RUN_STATUS_HOMING\)') {
    throw 'A successful F1H homing response must be published as hardware homing.'
}
if ($preflight -notmatch 'motor->enabled\s*=\s*motor->moving') {
    throw 'Published enable state must remain true when F1H proves hardware motion.'
}

Write-Output 'Linear fail-closed motion preflight static tests passed.'
