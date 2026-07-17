$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$stepperPath = Join-Path $root 'applications/rtpa_stepper.c'
$stepper = Get-Content -Raw -LiteralPath $stepperPath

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

$helperStart = $stepper.IndexOf('static void rtpa_stepper_startup_sync_axis_locked(')
if ($helperStart -lt 0) {
    throw 'The fail-closed stepper startup synchronization helper is missing.'
}
$helperEnd = $stepper.IndexOf('int rtpa_stepper_init(', $helperStart)
if ($helperEnd -lt 0) {
    throw 'The read-only stepper startup synchronization helper end marker is missing.'
}
$helper = $stepper.Substring($helperStart, $helperEnd - $helperStart)

Require-Text $helper `
    'rtpa_mks_servo_can_read_run_status\s*\(\s*&motor->cfg\s*,\s*&run_status\s*\)' `
    'Startup synchronization must read the physical run state.'
Require-Text $stepper `
    'rt_bool_t\s+startup_stop_pending\s*;' `
    'A reboot-discovered moving axis needs a persistent unresolved STOP state.'
Require-Text $helper `
    'run_status\s*!=\s*RTPA_MKS_RUN_STATUS_STOPPED[\s\S]*rtpa_mks_servo_can_stop\s*\(\s*&motor->cfg\s*\)' `
    'Startup synchronization must issue an explicit safe STOP when F1 reports motion.'
Require-Text $helper `
    'motor->startup_stop_pending\s*=\s*RT_TRUE' `
    'Startup STOP must remain unresolved until stopped F1 and fresh position are both confirmed.'
Require-Text $helper `
    'motor->moving\s*=\s*RT_TRUE[\s\S]*motor->last_result\s*=\s*RTPA_STEPPER_RESULT_BUSY' `
    'A reboot-discovered moving axis must remain visibly busy while STOP is unresolved.'
Require-Text $helper `
    'rtpa_stepper_startup_stop_monitor_locked\s*\(\s*motor_id\s*,\s*rt_tick_get\(\)\s*\)' `
    'Startup synchronization must immediately attempt STOP confirmation in the worker thread.'
Reject-Text $helper `
    'set_reply_mode|set_work_mode|set_sync_enabled|enable_checked|move_start|home\s*\(|set_zero|reboot|servo_can_(?:move|enable)' `
    'Startup synchronization may only read state or issue STOP; it must never move, home, enable, zero, or reconfigure a motor.'

$monitorStart = $stepper.LastIndexOf('static void rtpa_stepper_startup_stop_monitor_locked(')
$monitorEnd = $stepper.IndexOf('static void rtpa_stepper_startup_sync_axis_locked(', $monitorStart)
if (($monitorStart -lt 0) -or ($monitorEnd -lt 0)) {
    throw 'The persistent startup STOP confirmation monitor is missing.'
}
$monitor = $stepper.Substring($monitorStart, $monitorEnd - $monitorStart)
Require-Text $monitor `
    'rtpa_mks_servo_can_read_run_status\s*\(\s*&motor->cfg\s*,\s*&run_status\s*\)' `
    'Startup STOP monitor must confirm F1 state.'
Require-Text $monitor `
    'run_status\s*!=\s*RTPA_MKS_RUN_STATUS_STOPPED[\s\S]*rtpa_mks_servo_can_stop\s*\(\s*&motor->cfg\s*\)' `
    'Startup STOP monitor must keep the axis busy and repeat only the safe STOP while F1 reports motion.'
Require-Text $monitor `
    'rtpa_mks_servo_can_read_position\s*\(\s*&motor->cfg\s*,\s*&feedback\s*\)' `
    'Startup STOP monitor must obtain fresh 31H after F1 reports stopped.'
Require-Text $monitor `
    'rtpa_stepper_commit_hardware_position_locked\s*\(' `
    'Startup STOP monitor must commit fresh hardware-backed position evidence.'
Require-Text $monitor `
    'motor->target_position_counts\s*=\s*motor->actual_position_counts[\s\S]*motor->startup_stop_pending\s*=\s*RT_FALSE[\s\S]*motor->moving\s*=\s*RT_FALSE' `
    'Only stopped F1 plus fresh 31H may clear startup busy state and adopt the idle target.'
Reject-Text $monitor `
    'set_reply_mode|set_work_mode|set_sync_enabled|enable_checked|move_start|home\s*\(|set_zero|reboot|servo_can_(?:move|enable)' `
    'Startup STOP monitor may only read state or issue STOP.'

$initStart = $stepper.IndexOf('int rtpa_stepper_init(')
$initEnd = $stepper.IndexOf('int rtpa_stepper_get_position_evidence(', $initStart)
if (($initStart -lt 0) -or ($initEnd -lt 0)) {
    throw 'rtpa_stepper_init function markers are missing.'
}
$init = $stepper.Substring($initStart, $initEnd - $initStart)

Require-Text $init `
    'rtpa_stepper_hw_init_locked\s*\(\s*RTPA_MKS_DEFAULT_BITRATE\s*\)' `
    'Stepper initialization must open the CAN transport before read-only synchronization.'
Require-Text $init `
    'g_startup_sync_pending\s*=\s*RT_TRUE' `
    'Stepper initialization must hand read-only synchronization to the worker.'
Reject-Text $init `
    'rtpa_stepper_startup_sync(?:_axis_locked|_locked)?\s*\(' `
    'The 2 KiB init thread must not invoke startup synchronization directly or through its wrapper.'

$pollStart = $stepper.IndexOf('void rtpa_stepper_poll(void)')
$pollEnd = $stepper.LastIndexOf('static void rtpa_stepper_startup_stop_monitor_locked(')
if (($pollStart -lt 0) -or ($pollEnd -lt 0)) {
    throw 'rtpa_stepper_poll function markers are missing.'
}
$poll = $stepper.Substring($pollStart, $pollEnd - $pollStart)

Require-Text $poll `
    'g_startup_sync_pending[\s\S]*rtpa_stepper_startup_sync_locked\s*\(\s*\)[\s\S]*g_startup_sync_pending\s*=\s*RT_FALSE' `
    'The initialized stepper worker must synchronize every configured CAN axis exactly once.'
Require-Text $poll `
    'startup_stop_pending[\s\S]*rtpa_stepper_startup_stop_monitor_locked\s*\(\s*i\s*,\s*now\s*\)[\s\S]*continue\s*;' `
    'Normal completion logic must not run while startup STOP confirmation is unresolved.'

$processStart = $stepper.LastIndexOf('static rt_uint32_t rtpa_stepper_process_cmd_locked(')
$processEnd = $stepper.IndexOf('static rt_uint32_t rtpa_stepper_wait_motion_done', $processStart)
if (($processStart -lt 0) -or ($processEnd -lt 0)) {
    throw 'Stepper command dispatcher markers are missing.'
}
$process = $stepper.Substring($processStart, $processEnd - $processStart)
Require-Text $process `
    'cmd->cmd\s*!=\s*RTPA_STEPPER_CMD_STOP[\s\S]*startup_stop_pending[\s\S]*return\s+RTPA_STEPPER_RESULT_BUSY' `
    'Only STOP may be accepted while a reboot-discovered motion remains unresolved.'

$stopStart = $stepper.LastIndexOf('static rt_uint32_t rtpa_stepper_stop_locked(')
$stopEnd = $stepper.IndexOf('static rt_uint32_t rtpa_stepper_enable_locked', $stopStart)
if (($stopStart -lt 0) -or ($stopEnd -lt 0)) {
    throw 'Stepper STOP function markers are missing.'
}
$stop = $stepper.Substring($stopStart, $stopEnd - $stopStart)
Require-Text $stop `
    'if\s*\(\s*motor->startup_stop_pending\s*\)[\s\S]*motor->moving\s*=\s*RT_TRUE[\s\S]*motor->last_error\s*=\s*RTPA_STEPPER_RESULT_HW_ERROR' `
    'A repeated safe STOP must keep unresolved startup motion visible as busy/fault until F1 confirmation.'

Write-Host 'Fail-closed stepper startup synchronization static tests passed.'
