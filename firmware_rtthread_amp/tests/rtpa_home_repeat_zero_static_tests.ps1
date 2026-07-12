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

$homeCommand = Get-FunctionSlice `
    $stepper `
    'static rt_uint32_t rtpa_stepper_home_locked' `
    'static rt_uint32_t rtpa_stepper_set_zero_locked' `
    'home command'

$homeComplete = Get-FunctionSlice `
    $stepper `
    'static rt_bool_t rtpa_stepper_complete_linear_home_locked' `
    'static rt_bool_t rtpa_stepper_recover_driver_locked' `
    'linear home completion'

if ($stepper -notmatch 'rt_int64_t\s+home_start_position_counts\s*;') {
    throw 'The motor state must retain the position sampled before HOME dispatch.'
}
if ($stepper -notmatch 'rt_bool_t\s+home_start_zero_valid\s*;') {
    throw 'The motor state must retain whether HOME started from a trusted zero.'
}

$capturePosition = $homeCommand.IndexOf('motor->home_start_position_counts = motor->actual_position_counts;')
$captureZero = $homeCommand.IndexOf('motor->home_start_zero_valid = motor->zero_valid')
$clearZero = $homeCommand.IndexOf('motor->zero_valid = RT_FALSE;', $captureZero)
if (($capturePosition -lt 0) -or ($captureZero -lt 0) -or ($clearZero -lt 0) -or
    ($capturePosition -gt $clearZero) -or ($captureZero -gt $clearZero)) {
    throw 'HOME must snapshot position and zero validity before clearing zero_valid.'
}

if ($homeComplete -match 'home_start_position_counts\s*=\s*motor->actual_position_counts') {
    throw 'HOME completion must not sample the start position after motion has finished.'
}
if ($homeComplete -notmatch 'motor->home_start_position_counts') {
    throw 'HOME completion must use the position captured before dispatch.'
}
if ($homeComplete -match 'start position lacks travel evidence') {
    throw 'A low-end HOME after reboot must reach hardware validation instead of failing before F1/31H checks.'
}
if ($homeComplete -notmatch '!motor->home_start_zero_valid[\s\S]{0,900}rtpa_stepper_linear_driver_stopped_locked') {
    throw 'An untrusted low-end HOME must require an explicit F1 stopped result.'
}
if ($homeComplete -notmatch 'repeat at trusted zero') {
    throw 'The trusted-zero repeat HOME path must be explicit in diagnostics.'
}
if ($homeComplete -notmatch 'limit_status\s*==\s*2U[\s\S]{0,700}zero_valid\s*=\s*RT_FALSE') {
    throw 'An explicit driver HOME failure must still invalidate zero state.'
}
if ($homeComplete -notmatch 'rtpa_stepper_confirm_linear_home_position_lossy_locked') {
    throw 'Trusted-zero repeat HOME must still require bounded stable endpoint feedback.'
}

Write-Host 'Repeat-at-trusted-zero HOME static tests passed.'
