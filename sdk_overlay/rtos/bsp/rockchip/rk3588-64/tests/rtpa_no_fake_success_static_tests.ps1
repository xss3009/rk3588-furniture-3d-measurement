$ErrorActionPreference = 'Stop'

. (Join-Path $PSScriptRoot 'rtpa_test_paths.ps1')
$bspDir = Resolve-RtpaBspRoot -StartPath $PSScriptRoot
$repoRoot = Resolve-RtpaRepositoryRoot -StartPath $PSScriptRoot
$stepperPath = Join-Path $bspDir 'applications\rtpa_stepper.c'
$dashboardPath = Join-Path $repoRoot 'linux_dashboard\dashboard_server.py'
$appPath = Join-Path $repoRoot 'linux_dashboard\static\app.js'

$stepper = Get-Content $stepperPath -Raw
$dashboard = Get-Content $dashboardPath -Raw
$app = Get-Content $appPath -Raw

function Get-Block($Text, $StartPattern, $EndPattern) {
    $start = [regex]::Match($Text, $StartPattern)
    if (-not $start.Success) {
        throw "Missing block start: $StartPattern"
    }
    $tail = $Text.Substring($start.Index)
    $end = [regex]::Match($tail, $EndPattern)
    if (-not $end.Success) {
        throw "Missing block end after $StartPattern"
    }
    return $tail.Substring(0, $end.Index)
}

$finishMove = Get-Block $stepper `
    'static\s+void\s+rtpa_stepper_finish_move_locked' `
    'static\s+void\s+rtpa_stepper_finish_home_locked'
if ($finishMove -match 'actual_position_counts\s*=\s*motor->target_position_counts') {
    throw 'Move completion must not synthesize actual=target; actual position must come from verified driver feedback or explicit zero/home.'
}

if ($stepper -notmatch 'static\s+rt_bool_t\s+rtpa_stepper_linear_driver_stopped_locked') {
    throw 'Linear completion must expose an explicit MKS run-status confirmation helper.'
}
$stoppedBeforeFinish = [regex]::Matches(
    $stepper,
    'if\s*\(!rtpa_stepper_linear_driver_stopped_locked\(motor_id,'
)
if ($stoppedBeforeFinish.Count -lt 2) {
    throw 'Both protected and normal linear completion paths must require F1 stopped before publishing success.'
}

$prepareMotor = Get-Block $stepper `
    'static\s+rt_uint32_t\s+rtpa_stepper_prepare_motor_locked_ex' `
    'static\s+rt_uint32_t\s+rtpa_stepper_prepare_motor_locked'
if ($prepareMotor -match 'rtpa_stepper_discard_target_mismatch_locked') {
    throw 'Generic motor preparation must not silently discard an unresolved target or clear its error.'
}

$failMotion = Get-Block $stepper `
    'static\s+void\s+rtpa_stepper_fail_motion_locked' `
    'static\s+void\s+rtpa_stepper_abort_motion_locked'
if ($failMotion -match 'target_position_counts\s*=\s*motor->actual_position_counts') {
    throw 'Motion failure must preserve the requested target for diagnostics.'
}
if ($failMotion -notmatch 'last_result\s*=\s*RTPA_STEPPER_RESULT_HW_ERROR' -or
    $failMotion -notmatch 'last_error\s*=\s*error') {
    throw 'Motion failure must publish an explicit non-OK result and error.'
}

$abortMotion = Get-Block $stepper `
    'static\s+void\s+rtpa_stepper_abort_motion_locked' `
    'static\s+void\s+rtpa_stepper_clear_home_fallback_locked'
if ($abortMotion -match 'target_position_counts\s*=\s*motor->actual_position_counts') {
    throw 'Motion abort must preserve the requested target for diagnostics.'
}
if ($abortMotion -notmatch 'last_result\s*=\s*RTPA_STEPPER_RESULT_HW_ERROR' -or
    $abortMotion -notmatch 'last_error\s*=\s*error') {
    throw 'Motion abort must publish an explicit non-OK result and error.'
}

$linearHome = Get-Block $stepper `
    'static\s+rt_bool_t\s+rtpa_stepper_complete_linear_home_locked' `
    'static\s+rt_bool_t\s+rtpa_stepper_recover_driver_locked'
if ($linearHome -match 'accept software zero[\s\S]{0,260}return\s+RT_TRUE') {
    throw 'Linear home completion must not report success when set-zero/read-position failed.'
}

$mksPath = Join-Path $bspDir 'applications\rtpa_mks_servo_can.c'
$mks = Get-Content $mksPath -Raw
$isPositionMove = Get-Block $mks `
    'static\s+rt_bool_t\s+rtpa_mks_is_position_move_cmd' `
    'static\s+rt_uint32_t\s+rtpa_mks_write_retries_for_cmd'
if ($isPositionMove -match 'MOVE_PULSE_REL') {
    throw 'Disabled 0xFD pulse-relative command must not be classified as a position move.'
}
$statusTimeout = Get-Block $mks `
    'static\s+rt_uint32_t\s+rtpa_mks_status_timeout_for_cmd' `
    'static\s+rt_err_t\s+rtpa_mks_recover_can_locked'
if ($statusTimeout -match 'MOVE_PULSE_REL') {
    throw 'Disabled 0xFD pulse-relative command must not use normal move status timeout handling.'
}
$pulseCli = Get-Block $stepper `
    'static\s+int\s+mks_pulse0' `
    'MSH_CMD_EXPORT\(mks_pulse0'
if ($pulseCli -match 'rtpa_stepper_prepare_motor_locked|move_pulse_rel_start|rtpa_stepper_read_pos_locked') {
    throw 'mks_pulse0 must be an inert disabled diagnostic and must not prepare motors or call 0xFD.'
}

$axisBusy = Get-Block $dashboard `
    'def\s+_axis_motion_busy' `
    'def\s+_motion_busy_axes_for_action'
foreach ($field in @('target_confirm_pending', 'home_confirm_pending')) {
    if ($axisBusy -notmatch [regex]::Escape($field)) {
        throw "Dashboard same-axis busy guard must treat $field as busy."
    }
}

$stepperBusy = Get-Block $dashboard `
    'def\s+_stepper_axis_is_busy' `
    'def\s+_stepper_axis_busy_reason'
foreach ($field in @('target_confirm_pending', 'home_confirm_pending')) {
    if ($stepperBusy -notmatch [regex]::Escape($field)) {
        throw "RT stepper backend busy guard must treat $field as busy."
    }
}

$axisIsBusy = Get-Block $app `
    'function\s+axisIsBusy' `
    'function\s+axisBusyText'
foreach ($field in @('target_confirm_pending', 'home_confirm_pending')) {
    if ($axisIsBusy -notmatch [regex]::Escape($field)) {
        throw "Frontend axisIsBusy must treat $field as busy."
    }
}

$actionResultState = Get-Block $app `
    'function\s+actionResultState' `
    'function\s+actionResultEvent'
if ($actionResultState -notmatch 'background' -or $actionResultState -notmatch 'running|accepted') {
    throw 'Frontend actionResultState must classify background/running accepted commands as busy, not ok.'
}

$actionResultMessage = Get-Block $app `
    'function\s+actionResultMessage' `
    'function\s+actionErrorDetail'
if ($actionResultMessage -notmatch 'background' -or $actionResultMessage -notmatch 'running|accepted') {
    throw 'Frontend actionResultMessage must not display accepted background motion as completed.'
}

$waitCaptureReady = Get-Block $dashboard `
    'def\s+wait_linkage_capture_ready' `
    'def\s+mark_linkage_capture_done'
foreach ($field in @('task_type', 'RTPA_LINKAGE_TASK_SCAN4', 'RTPA_LINKAGE_STATE_WAIT_CAPTURE_DONE', 'capture_ready', 'stable_flags', 'moving_flags', 'fault_flags', 'block_reason')) {
    if ($waitCaptureReady -notmatch [regex]::Escape($field)) {
        throw "Dashboard capture_ready wait must validate $field before accepting a token."
    }
}

Write-Host 'No fake-success static tests passed.'
