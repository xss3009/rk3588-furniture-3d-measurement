$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$source = Get-Content -Raw -LiteralPath (Join-Path $root 'applications/rtpa_stepper.c')
$start = $source.LastIndexOf('static rt_uint32_t rtpa_stepper_home_locked')
$end = $source.IndexOf('static rt_uint32_t rtpa_stepper_set_zero_locked', $start)
if (($start -lt 0) -or ($end -le $start)) {
    throw 'Unable to isolate HOME implementation.'
}
$homeText = $source.Substring($start, $end - $start)

$linear = $homeText.Substring($homeText.IndexOf('/* Linear mechanical origin HOME'))
$hwInit = $linear.IndexOf('rtpa_stepper_hw_init_locked')
$mode = $linear.IndexOf('rtpa_mks_servo_can_set_work_mode')
$f1 = $linear.IndexOf('rtpa_mks_servo_can_read_run_status')
$f7 = $linear.IndexOf('rtpa_mks_servo_can_stop_once')
$f3 = $linear.IndexOf('rtpa_mks_servo_can_disable_once')
$homeParams = $linear.IndexOf('rtpa_mks_servo_can_set_home_params')
$homeLimit = $linear.IndexOf('rtpa_mks_servo_can_set_home_limit_once')
$homeOnce = $linear.IndexOf('rtpa_mks_servo_can_home_once')

if (($hwInit -lt 0) -or ($mode -le $hwInit) -or ($f1 -le $mode) -or
    ($f7 -le $mode) -or ($f3 -le $mode) -or ($homeParams -le $mode) -or
    ($homeLimit -le $mode) -or ($homeOnce -le $mode)) {
    throw 'Linear HOME must set and ACK SR_vFOC (82H) before F1/F7/F3/90H/94H/91H.'
}

$modeBlock = $linear.Substring($mode, [Math]::Min(700, $linear.Length - $mode))
if ($modeBlock -notmatch 'if\s*\(ret\s*!=\s*RT_EOK\)[\s\S]{0,220}goto\s+linear_home_failed') {
    throw '82H mode setup must fail closed before any HOME motion command.'
}

Write-Host 'Linear HOME work-mode-first static tests passed.'
