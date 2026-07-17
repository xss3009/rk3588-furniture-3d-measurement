$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$stepperPath = Join-Path $root 'applications/rtpa_stepper.c'
$stepper = Get-Content -Raw -LiteralPath $stepperPath

$start = $stepper.LastIndexOf('static rt_uint32_t rtpa_stepper_home_locked')
$end = $stepper.IndexOf('static rt_uint32_t rtpa_stepper_set_zero_locked', $start)
if (($start -lt 0) -or ($end -le $start)) {
    throw 'Cannot isolate linear HOME dispatch.'
}
$homeDispatch = $stepper.Substring($start, $end - $start)

if ($stepper -notmatch '#define\s+RTPA_MKS_HOME_ENABLE_SETTLE_MS\s+700U') {
    throw 'HOME must retain the working-baseline 700 ms enable settle.'
}

$enable = $homeDispatch.IndexOf('ret = rtpa_mks_servo_can_enable_once(&motor->cfg);')
$enableAccepted = $homeDispatch.IndexOf('home_f3_enable_confirmed = RT_TRUE;', $enable)
$settle = $homeDispatch.IndexOf('rt_thread_mdelay(RTPA_MKS_HOME_ENABLE_SETTLE_MS);', $enableAccepted)
$homeOnce = $homeDispatch.IndexOf('ret = rtpa_mks_servo_can_home_once(&motor->cfg, &home_ack_status);', $settle)

if (($enable -lt 0) -or ($enableAccepted -le $enable) -or
    ($settle -le $enableAccepted) -or ($homeOnce -le $settle)) {
    throw 'HOME order must be F3 enable ACK -> 700 ms settle -> one-shot 91H.'
}
if ([regex]::Matches($homeDispatch, 'rtpa_mks_servo_can_home_once\s*\(').Count -ne 1) {
    throw 'Enable settling must not add another physical 91H dispatch.'
}
if ($homeDispatch -notmatch 'strict F3 enable status=1 ACK verified; settle=%u ms before 91H') {
    throw 'HOME diagnostics must report the enable settle before 91H.'
}

Write-Host 'HOME enable-settle static tests passed.'
