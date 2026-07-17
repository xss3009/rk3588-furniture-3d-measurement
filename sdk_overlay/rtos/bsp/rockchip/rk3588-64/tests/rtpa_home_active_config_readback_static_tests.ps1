$ErrorActionPreference = 'Stop'

. (Join-Path $PSScriptRoot 'rtpa_test_paths.ps1')
$bspDir = Resolve-RtpaBspRoot -StartPath $PSScriptRoot
$stepper = Get-Content -Raw -LiteralPath (Join-Path $bspDir 'applications\rtpa_stepper.c')

function Get-Slice(
    [string]$Text,
    [string]$StartMarker,
    [string]$EndMarker,
    [string]$Description
) {
    $start = $Text.LastIndexOf($StartMarker)
    if ($start -lt 0) { throw "$Description start marker is missing." }
    $end = $Text.IndexOf($EndMarker, $start + $StartMarker.Length)
    if ($end -lt 0) { throw "$Description end marker is missing." }
    return $Text.Substring($start, $end - $start)
}

function Require-Text([string]$Text, [string]$Pattern, [string]$Message) {
    if ($Text -notmatch $Pattern) { throw $Message }
}

function Reject-Text([string]$Text, [string]$Pattern, [string]$Message) {
    if ($Text -match $Pattern) { throw $Message }
}

function Require-Order([string]$Text, [string[]]$Markers, [string]$Message) {
    $offset = 0
    foreach ($marker in $Markers) {
        $index = $Text.IndexOf($marker, $offset)
        if ($index -lt 0) { throw "$Message Missing marker: $marker" }
        $offset = $index + $marker.Length
    }
}

$homeFunction = Get-Slice $stepper `
    'static rt_uint32_t rtpa_stepper_home_locked' `
    'static rt_uint32_t rtpa_stepper_set_zero_locked' `
    'linear HOME'

Require-Order $homeFunction @(
    'rtpa_mks_servo_can_set_work_mode',
    'motor->home_active_report_enabled = RT_TRUE',
    '"home-active-report"',
    'rtpa_mks_servo_can_set_home_params',
    'rtpa_mks_servo_can_read_home_limit_once',
    'rtpa_mks_servo_can_read_home_status',
    'rtpa_mks_servo_can_home_once'
) 'HOME must use 82H -> active 8CH -> 90H -> 94H readback/config -> 3BH -> one 91H.'

Require-Text $homeFunction `
    'rtpa_stepper_set_reply_mode_locked\(motor_id,\s*RT_TRUE,\s*RT_TRUE,\s*RT_FALSE,\s*RT_FALSE,\s*"home-active-report"\)[\s\S]*?if\s*\(ret\s*!=\s*RT_EOK\)[\s\S]*?goto\s+linear_home_failed' `
    'The active-report 8CH must require an ACK and fail closed before 90H/94H/91H.'
Reject-Text $homeFunction `
    '"home-config-read"' `
    'HOME must not send a mode00 8CH before 90H or 94H.'

$read = $homeFunction.IndexOf('rtpa_mks_servo_can_read_home_limit_once')
$write = $homeFunction.IndexOf('rtpa_mks_servo_can_set_home_limit_once', $read)
$status = $homeFunction.IndexOf('rtpa_mks_servo_can_read_home_status', $read)
if (($read -lt 0) -or ($write -le $read) -or ($status -le $write)) {
    throw 'Unable to isolate the 94H read/optional-write gate.'
}
$configGate = $homeFunction.Substring($read, $status - $read)
Require-Text $configGate `
    'if\s*\(ret\s*!=\s*RT_EOK\)[\s\S]*?home_config_verify_failed\s*=\s*RT_TRUE[\s\S]*?goto\s+linear_home_failed' `
    'An unavailable 94H readback must fail closed without a blind write.'
Require-Text $configGate `
    'persisted_home_offset[\s\S]*?==\s*RTPA_MKS_LINEAR_HOME_RETRACE_COUNTS[\s\S]*?persisted_home_current_ma[\s\S]*?==\s*RTPA_MKS_LINEAR_HOME_CURRENT_MA[\s\S]*?home_limit_configured_this_boot\s*=\s*RT_TRUE' `
    'Matching persisted 512-count/800-mA 94H values must mark configuration valid.'
Require-Text $configGate `
    'persisted 94H matches; skip write' `
    'The matching 94H path must explicitly log that no write was sent.'
Require-Text $configGate `
    'else[\s\S]*?home_limit_write_attempted_this_boot[\s\S]*?=\s*RT_TRUE[\s\S]*?rtpa_mks_servo_can_set_home_limit_once[\s\S]*?home_limit_status\s*!=\s*1U[\s\S]*?goto\s+linear_home_failed' `
    'Only a mismatched readback may consume the one bounded 94H write and it must require status=1.'
if ([regex]::Matches($homeFunction, 'rtpa_mks_servo_can_read_home_limit_once\s*\(').Count -ne 1) {
    throw 'HOME must contain exactly one 94H readback call site.'
}
if ([regex]::Matches($homeFunction, 'rtpa_mks_servo_can_set_home_limit_once\s*\(').Count -ne 1) {
    throw 'HOME must contain exactly one bounded 94H write call site.'
}
if ([regex]::Matches($homeFunction, 'rtpa_mks_servo_can_home_once\s*\(').Count -ne 1) {
    throw 'HOME must contain exactly one physical 91H call site.'
}

$failed = $homeFunction.Substring($homeFunction.IndexOf('linear_home_failed:'))
Require-Text $failed `
    'home_active_report_enabled[\s\S]*?rtpa_mks_servo_can_stop[\s\S]*?rtpa_stepper_restore_normal_reply_mode_locked' `
    'Every failure after active 8CH ownership must STOP as needed and restore mode00.'

$mshLegacy = Get-Slice $stepper `
    'static int mks_home_limit1' `
    'static int mks_home_read1' `
    'mks_home_limit1'
Require-Text $mshLegacy `
    'home_limit_configured_this_boot\s*\|\|\s*g_motors\[1\]\.home_limit_write_attempted_this_boot[\s\S]*?guard rejected' `
    'The legacy MSH 94H write must reject a consumed per-boot guard.'
Require-Order $mshLegacy @(
    'home_limit_write_attempted_this_boot = RT_TRUE',
    'rtpa_mks_servo_can_set_home_limit',
    'home_limit_configured_this_boot = RT_TRUE'
) 'The legacy MSH 94H write must latch attempted before I/O and configured only after success.'

$mshOnce = Get-Slice $stepper `
    'static int mks_home_limit_once1' `
    'static int mks_reboot_axis' `
    'mks_home_limit_once1'
Require-Text $mshOnce `
    'home_limit_configured_this_boot\s*\|\|\s*g_motors\[1\]\.home_limit_write_attempted_this_boot[\s\S]*?guard rejected' `
    'The MSH 94H write must reject a consumed per-boot guard.'
Require-Order $mshOnce @(
    'home_limit_write_attempted_this_boot = RT_TRUE',
    'rtpa_mks_servo_can_set_home_limit_once',
    'home_limit_configured_this_boot = RT_TRUE'
) 'The MSH 94H write must latch attempted before I/O and configured only after status=1.'

$recover = Get-Slice $stepper `
    'static rt_bool_t rtpa_stepper_recover_driver_locked' `
    'static rt_uint32_t rtpa_stepper_probe_driver_error_locked' `
    'driver recovery'
$modeFailure = $recover.IndexOf('if (ret != RT_EOK)')
$stallRead = $recover.IndexOf('rtpa_mks_servo_can_read_stall_status')
if (($modeFailure -lt 0) -or ($stallRead -le $modeFailure)) {
    throw 'Unable to isolate recovery mode00 failure handling.'
}
$modeGate = $recover.Substring($modeFailure, $stallRead - $modeFailure)
Require-Text $modeGate `
    'initialized\s*=\s*RT_FALSE[\s\S]*?rtpa_stepper_status_write[\s\S]*?return\s+RT_FALSE' `
    'Recovery must abort before all later CAN I/O when mode00 setup fails.'
Reject-Text $modeGate `
    'continue' `
    'Recovery must not describe a failed mode00 transition as safe to continue.'

Write-Host 'HOME active-first 94H readback and fail-closed bypass static tests passed.'
