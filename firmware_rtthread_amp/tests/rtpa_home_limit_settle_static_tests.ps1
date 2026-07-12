$ErrorActionPreference = 'Stop'

$root = Resolve-Path (Join-Path $PSScriptRoot '..\..\..\..')
$stepperPath = Join-Path $root 'bsp\rockchip\rk3588-64\applications\rtpa_stepper.c'
$stepper = Get-Content $stepperPath -Raw

if ($stepper -notmatch '#define\s+RTPA_MKS_HOME_LIMIT_APPLY_DELAY_MS\s+3000U') {
    throw 'MKS V1.0.9 must settle for three seconds between 0x94 and 0x91.'
}
if ($stepper -notmatch 'rtpa_mks_servo_can_set_home_limit[\s\S]{0,900}rt_thread_mdelay\(RTPA_MKS_HOME_LIMIT_APPLY_DELAY_MS\)[\s\S]{0,300}rtpa_mks_servo_can_home') {
    throw 'The 0x94 persistence delay must remain directly before the 0x91 HOME dispatch.'
}
Write-Host 'HOME 0x94-to-0x91 settling-delay static tests passed.'
