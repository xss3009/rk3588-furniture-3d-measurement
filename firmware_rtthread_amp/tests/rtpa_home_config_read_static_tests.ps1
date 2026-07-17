$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$stepperPath = Join-Path $root 'applications/rtpa_stepper.c'
$stepper = Get-Content -Raw -LiteralPath $stepperPath

$start = $stepper.LastIndexOf('static int mks_home_read1(')
$end = $stepper.IndexOf('static int mks_home_limit_once1(', $start)
if (($start -lt 0) -or ($end -lt 0)) {
    throw 'mks_home_read1 function markers are missing.'
}
$read = $stepper.Substring($start, $end - $start)

function Require-Text([string]$text, [string]$pattern, [string]$message) {
    if ($text -notmatch $pattern) {
        throw $message
    }
}

Require-Text $read `
    'argc\s*!=\s*2[\s\S]*usage:\s*mks_home_read1\s+90\|94' `
    'mks_home_read1 must require one explicit 90H or 94H selector.'
Require-Text $read `
    'home_trig[\s\S]*home_dir[\s\S]*home_speed_rpm[\s\S]*end_limit[\s\S]*home_mode' `
    'mks_home_read1 must decode every 90H HOME parameter.'
Require-Text $read `
    'function_code\s*=\s*0x90U[\s\S]*function_code\s*=\s*0x94U' `
    'mks_home_read1 must support explicit 90H and 94H selectors.'
Require-Text $read `
    'return_counts[\s\S]*current_ma' `
    'mks_home_read1 must decode the 94H return distance and HOME current.'

if ([regex]::Matches($read, 'rtpa_mks_servo_can_read_config\s*\(').Count -ne 1) {
    throw 'Each mks_home_read1 execution must issue exactly one configuration read.'
}

foreach ($forbidden in @(
    'rtpa_mks_servo_can_enable',
    'rtpa_mks_servo_can_set_home_params',
    'rtpa_mks_servo_can_set_home_limit',
    'rtpa_mks_servo_can_move',
    'rtpa_mks_servo_can_home',
    'rtpa_stepper_home_locked'
)) {
    if ($read.Contains($forbidden)) {
        throw "mks_home_read1 must remain read-only and must not call $forbidden."
    }
}

Write-Host 'Mechanical HOME 90H/94H read-only evidence static tests passed.'
