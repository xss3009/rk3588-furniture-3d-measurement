$ErrorActionPreference = 'Stop'

$root = Resolve-Path (Join-Path $PSScriptRoot '..\..\..\..')
$stepperPath = Join-Path $root 'bsp\rockchip\rk3588-64\applications\rtpa_stepper.c'
$mksPath = Join-Path $root 'bsp\rockchip\rk3588-64\applications\rtpa_mks_servo_can.c'
$mksHeaderPath = Join-Path $root 'bsp\rockchip\rk3588-64\applications\rtpa_mks_servo_can.h'

$stepper = Get-Content $stepperPath -Raw
$mks = Get-Content $mksPath -Raw
$mksHeader = Get-Content $mksHeaderPath -Raw

function Require-Text([string]$text, [string]$pattern, [string]$message) {
    if ($text -notmatch $pattern) {
        throw $message
    }
}

Require-Text $mksHeader `
    'rtpa_mks_servo_can_set_zero_status\s*\([^;]*rt_uint8_t\s*\*status_out\s*\)' `
    'MKS API must expose a status-confirmed 0x92 diagnostic helper.'

Require-Text $mks `
    'rtpa_mks_servo_can_set_zero_status[\s\S]*rtpa_mks_send_checked_with_status[\s\S]*status\s*!=\s*1U' `
    'The 0x92 diagnostic helper must consume the reply and reject status other than 1.'

Require-Text $stepper `
    '#define\s+RTPA_MKS_LINEAR_DIAG_MAX_UM\s+5000' `
    'ID2 protocol diagnostics must be limited to at most 5 mm.'

Require-Text $stepper `
    'mks_linear_diag_move[\s\S]*motor->moving\s*\|\|\s*motor->homing' `
    'ID2 protocol diagnostics must reject concurrent motion or homing.'

Require-Text $stepper `
    'mks_linear_diag_move[\s\S]*delta_um\s*>\s*RTPA_MKS_LINEAR_DIAG_MAX_UM[\s\S]*delta_um\s*<\s*-RTPA_MKS_LINEAR_DIAG_MAX_UM' `
    'ID2 protocol diagnostics must reject movement beyond +/-5 mm.'

Require-Text $stepper `
    'mks_linear_diag_move[\s\S]*rtpa_mks_servo_can_read_position[\s\S]*before' `
    'ID2 protocol diagnostics must read the encoder position before motion.'

Require-Text $stepper `
    'mks_linear_diag_move[\s\S]*rtpa_mks_servo_can_set_reply_mode\([^;]*RT_TRUE,\s*RT_FALSE\)' `
    'ID2 protocol diagnostics must request immediate command replies without active completion reports.'

Require-Text $stepper `
    'mks_linear_diag_move[\s\S]*rtpa_mks_servo_can_set_work_mode\([^;]*RTPA_MKS_WORK_MODE_SR_VFOC\)' `
    'ID2 protocol diagnostics must explicitly select SR_vFOC mode.'

Require-Text $stepper `
    'mks_linear_diag_move[\s\S]*rtpa_mks_servo_can_set_sync_enabled\([^;]*RT_FALSE\)' `
    'ID2 protocol diagnostics must explicitly disable synchronous motion.'

Require-Text $stepper `
    'mks_linear_diag_move[\s\S]*rtpa_mks_servo_can_move_start\([^;]*absolute[^;]*&status\)' `
    'ID2 protocol diagnostics must consume the immediate F4/F5 status reply.'

Require-Text $stepper `
    'mks_linear_diag_move[\s\S]*rtpa_mks_servo_can_read_position[\s\S]*after' `
    'ID2 protocol diagnostics must read the encoder position after motion.'

Require-Text $stepper `
    'mks_zero_diag1[\s\S]*rtpa_mks_servo_can_set_zero_status\([^;]*&status\)' `
    'The ID2 zero diagnostic must print the confirmed 0x92 status.'

Require-Text $stepper `
    'MSH_CMD_EXPORT\(mks_f4diag1,\s*diagnose MKS node2 F4 relative move status\)' `
    'MSH must export the ID2 F4 diagnostic command.'

Require-Text $stepper `
    'MSH_CMD_EXPORT\(mks_f5diag1,\s*diagnose MKS node2 F5 absolute move status\)' `
    'MSH must export the ID2 F5 diagnostic command.'

Require-Text $stepper `
    'MSH_CMD_EXPORT\(mks_zero_diag1,\s*diagnose MKS node2 92 set-zero status\)' `
    'MSH must export the ID2 0x92 diagnostic command.'

Write-Host 'Linear MKS protocol diagnostic static tests passed.'
