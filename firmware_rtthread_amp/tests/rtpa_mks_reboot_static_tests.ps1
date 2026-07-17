$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$stepperPath = Join-Path $root 'applications/rtpa_stepper.c'
$abiPath = Join-Path $root 'applications/rtpa_abi.h'
$mksHeaderPath = Join-Path $root 'applications/rtpa_mks_servo_can.h'
$stepper = Get-Content -Raw -LiteralPath $stepperPath
$abi = Get-Content -Raw -LiteralPath $abiPath
$mksHeader = Get-Content -Raw -LiteralPath $mksHeaderPath

function Get-FunctionSlice(
    [string]$Text,
    [string]$StartMarker,
    [string]$EndMarker,
    [string]$Description
) {
    $start = $Text.IndexOf($StartMarker)
    if ($start -lt 0) {
        throw "$Description start marker is missing."
    }

    $end = $Text.IndexOf($EndMarker, $start + $StartMarker.Length)
    if ($end -lt 0) {
        throw "$Description end marker is missing."
    }

    return $Text.Substring($start, $end - $start)
}

function Require-Text([string]$Text, [string]$Pattern, [string]$Message) {
    if ($Text -notmatch $Pattern) {
        throw $Message
    }
}

function Reject-Text([string]$Text, [string]$Pattern, [string]$Message) {
    if ($Text -match $Pattern) {
        throw $Message
    }
}

Require-Text $mksHeader `
    '#define\s+RTPA_MKS_TURNTABLE_NODE_ID\s+1U' `
    'Turntable axis 0 must remain mapped to MKS node 1.'
Require-Text $mksHeader `
    '#define\s+RTPA_MKS_LINEAR_NODE_ID\s+2U' `
    'Linear axis 1 must remain mapped to MKS node 2.'
Require-Text $abi `
    '#define\s+RTPA_STEPPER_MOTOR_TURNTABLE\s+\(0U\)' `
    'The turntable motor selector used by mks_reboot0 must remain axis 0.'
Require-Text $abi `
    '#define\s+RTPA_STEPPER_MOTOR_LINEAR\s+\(1U\)' `
    'The linear motor selector used by mks_reboot1 must remain axis 1.'

$helper = Get-FunctionSlice `
    $stepper `
    'static int mks_reboot_axis' `
    'static int mks_reboot0' `
    'MKS reboot axis helper'
$reboot0 = Get-FunctionSlice `
    $stepper `
    'static int mks_reboot0' `
    'MSH_CMD_EXPORT(mks_reboot0' `
    'mks_reboot0 command'
$reboot1 = Get-FunctionSlice `
    $stepper `
    'static int mks_reboot1' `
    'MSH_CMD_EXPORT(mks_reboot1' `
    'mks_reboot1 command'
$rebootPath = $helper + $reboot0 + $reboot1

Require-Text $helper `
    'if\s*\(!rtpa_motion_external_motion_allowed\(\)\)\s*\{\s*return\s+-RT_EBUSY;\s*\}' `
    'MKS reboot maintenance commands must reject while external motion ownership is held.'
Require-Text $helper `
    'cfg\s*=\s*axis->cfg[\s\S]*rtpa_mks_servo_can_reboot\(&cfg\)' `
    'The common reboot helper must snapshot and reboot exactly the selected axis configuration.'
if ([regex]::Matches($helper, 'rtpa_mks_servo_can_reboot\(').Count -ne 1) {
    throw 'The common reboot helper must send exactly one MKS reboot command.'
}
Require-Text $reboot0 `
    'return\s+mks_reboot_axis\(RTPA_STEPPER_MOTOR_TURNTABLE\);' `
    'mks_reboot0 must select turntable axis 0 / MKS node 1.'
Require-Text $reboot1 `
    'return\s+mks_reboot_axis\(RTPA_STEPPER_MOTOR_LINEAR\);' `
    'mks_reboot1 must select linear axis 1 / MKS node 2.'
Reject-Text ($reboot0 + $reboot1) `
    'rtpa_mks_servo_can_reboot|g_motors\[' `
    'mks_reboot0/1 must delegate node selection and reboot dispatch to the common helper.'

Require-Text $stepper `
    'MSH_CMD_EXPORT\(mks_reboot0,\s*soft reboot MKS node1 without changing Linux or AMP\);' `
    'mks_reboot0 must be exported as the node1 maintenance command.'
Require-Text $stepper `
    'MSH_CMD_EXPORT\(mks_reboot1,\s*soft reboot MKS node2 without changing Linux or AMP\);' `
    'mks_reboot1 must remain exported as the node2 maintenance command.'

Reject-Text $rebootPath `
    'rtpa_mks_servo_can_(?:move|move_start|home|set_zero|enable|stop)|rtpa_stepper_(?:move|home|set_zero|enable|stop)' `
    'MKS reboot maintenance commands must not send a motion, home, zero, enable or stop command.'
Require-Text $helper `
    'rtpa_mks_servo_can_read_run_status[\s\S]*rtpa_mks_servo_can_read_position' `
    'MKS reboot must verify run state and position before reporting recovery.'
Require-Text $helper `
    'axis->zero_valid\s*=\s*RT_FALSE[\s\S]*axis->target_position_counts\s*=\s*0' `
    'MKS reboot must invalidate zero and stale targets before another motion.'
Require-Text $helper `
    'rtpa_stepper_status_write\(motor\)' `
    'MKS reboot must publish the invalidated coordinate state.'

Write-Host 'MKS reboot maintenance command static tests passed.'
