$ErrorActionPreference = 'Stop'

. (Join-Path $PSScriptRoot 'rtpa_test_paths.ps1')
$bspDir = Resolve-RtpaBspRoot -StartPath $PSScriptRoot
$stepperPath = Join-Path $bspDir 'applications\rtpa_stepper.c'
$stepper = Get-Content -Raw -LiteralPath $stepperPath

function Get-Slice([string]$Text, [string]$Start, [string]$End, [string]$Name) {
    $startIndex = $Text.LastIndexOf($Start)
    if ($startIndex -lt 0) { throw "$Name start marker is missing." }
    $endIndex = $Text.IndexOf($End, $startIndex + $Start.Length)
    if ($endIndex -lt 0) { throw "$Name end marker is missing." }
    return $Text.Substring($startIndex, $endIndex - $startIndex)
}

function Require-Order([string]$Text, [string[]]$Markers, [string]$Message) {
    $offset = 0
    foreach ($marker in $Markers) {
        $index = $Text.IndexOf($marker, $offset)
        if ($index -lt 0) { throw "$Message Missing marker: $marker" }
        $offset = $index + $marker.Length
    }
}

function Require-MshWriteGuard(
    [string]$Command,
    [string]$PhysicalWrite,
    [string]$Name
) {
    $lock = $Command.IndexOf('rtpa_stepper_lock')
    $guard = $Command.IndexOf('if (g_motors[1].home_limit_configured_this_boot', $lock)
    $latch = $Command.IndexOf('home_limit_write_attempted_this_boot = RT_TRUE', $guard)
    $write = $Command.IndexOf($PhysicalWrite, $latch)
    $unlock = $Command.IndexOf('rtpa_stepper_unlock', $write)
    if (($lock -lt 0) -or ($guard -le $lock) -or ($latch -le $guard) -or
        ($write -le $latch) -or ($unlock -le $write)) {
        throw "$Name must enforce the shared per-boot 94H write guard under the stepper lock."
    }
    $guardBlock = $Command.Substring($guard, $latch - $guard)
    if (($guardBlock -notmatch 'home_limit_configured_this_boot\s*\|\|[\s\S]*home_limit_write_attempted_this_boot') -or
        ($guardBlock -notmatch 'rtpa_stepper_unlock\s*\(\s*\)[\s\S]*return')) {
        throw "$Name must reject a second 94H write before latching another attempt."
    }
}

$homeFunction = Get-Slice $stepper `
    'static rt_uint32_t rtpa_stepper_home_locked' `
    'static rt_uint32_t rtpa_stepper_set_zero_locked' `
    'production HOME'

foreach ($definition in @(
    @('RTPA_MKS_HOME_PARAM_APPLY_DELAY_MS', '3000U'),
    @('RTPA_MKS_HOME_LIMIT_APPLY_DELAY_MS', '3000U')
)) {
    if ($stepper -notmatch "#define\s+$($definition[0])\s+$($definition[1])") {
        throw "$($definition[0]) must remain $($definition[1])."
    }
}

Require-Order $homeFunction @(
    'motor->home_active_report_enabled = RT_TRUE',
    '"home-active-report"',
    'rtpa_mks_servo_can_set_home_params',
    'rt_thread_mdelay(RTPA_MKS_HOME_PARAM_APPLY_DELAY_MS)',
    'if (!motor->home_limit_configured_this_boot)',
    'rtpa_mks_servo_can_read_home_limit_once',
    'if (motor->home_limit_write_attempted_this_boot)',
    'motor->home_limit_write_attempted_this_boot = RT_TRUE',
    'rtpa_mks_servo_can_set_home_limit_once',
    'home_limit_status != 1U',
    'motor->home_limit_configured_this_boot = RT_TRUE',
    'rtpa_mks_servo_can_read_home_status',
    'rtpa_mks_servo_can_home_once'
) 'HOME must use ACKed active 8CH -> 90H -> settle -> persisted 94H readback -> optional guarded write -> 3BH -> 91H.'

if ($homeFunction -notmatch 'rtpa_stepper_set_reply_mode_locked\(motor_id,\s*RT_TRUE,\s*RT_TRUE,\s*RT_FALSE,\s*RT_FALSE,\s*"home-active-report"') {
    throw 'HOME must force active reporting and reject cached/provisional success before 90H.'
}
if ($homeFunction -match '"home-config-read"') {
    throw 'HOME must not return to mode00 before 90H/94H/3BH.'
}
if ($homeFunction -notmatch 'rtpa_mks_servo_can_read_home_limit_once[\s\S]{0,700}if\s*\(ret\s*!=\s*RT_EOK\)[\s\S]{0,500}goto\s+linear_home_failed[\s\S]{0,700}(?:\(\s*rt_int64_t\s*\)\s*)?persisted_home_offset\s*==\s*RTPA_MKS_LINEAR_HOME_RETRACE_COUNTS[\s\S]{0,500}persisted_home_current_ma\s*==\s*RTPA_MKS_LINEAR_HOME_CURRENT_MA[\s\S]{0,700}home_limit_configured_this_boot\s*=\s*RT_TRUE') {
    throw 'A checksum-valid persisted 512/800 readback must skip the 94H write and mark this boot configured.'
}
if ([regex]::Matches($homeFunction, 'rtpa_mks_servo_can_read_home_limit_once\s*\(').Count -ne 1 -or
    [regex]::Matches($homeFunction, 'rtpa_mks_servo_can_set_home_limit_once\s*\(').Count -ne 1) {
    throw 'HOME must contain one persisted 94H read and at most one physical 94H write call site.'
}
if ($homeFunction -match 'home_limit_(?:write_attempted|configured)_this_boot\s*=\s*RT_FALSE') {
    throw 'HOME must never re-arm either per-boot 94H state bit.'
}
if ($stepper -notmatch 'int\s+rtpa_stepper_init\s*\([\s\S]*home_limit_write_attempted_this_boot\s*=\s*RT_FALSE[\s\S]*home_limit_configured_this_boot\s*=\s*RT_FALSE') {
    throw 'Both per-motor 94H state bits must reset only with RT stepper startup state.'
}

$mshWrite = Get-Slice $stepper 'static int mks_home_limit1' 'static int mks_home_read1' 'mks_home_limit1'
$mshWriteOnce = Get-Slice $stepper 'static int mks_home_limit_once1' 'static int mks_reboot_axis' 'mks_home_limit_once1'
Require-MshWriteGuard $mshWrite 'rtpa_mks_servo_can_set_home_limit' 'mks_home_limit1'
Require-MshWriteGuard $mshWriteOnce 'rtpa_mks_servo_can_set_home_limit_once' 'mks_home_limit_once1'

Write-Host 'HOME active-report, persisted-94H readback, and guarded-write ordering static tests passed.'
