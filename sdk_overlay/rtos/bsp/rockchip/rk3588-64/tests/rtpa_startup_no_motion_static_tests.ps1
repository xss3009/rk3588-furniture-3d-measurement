$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$gimbalPath = Join-Path $root 'applications/rtpa_gimbal.c'
$motionPath = Join-Path $root 'applications/rtpa_motion.c'
$gimbal = Get-Content -Raw -LiteralPath $gimbalPath
$motion = Get-Content -Raw -LiteralPath $motionPath

function Require-Text([string]$text, [string]$pattern, [string]$message) {
    if ($text -notmatch $pattern) {
        throw $message
    }
}

Require-Text $gimbal 'rt_bool_t\s+target_valid;' `
    'The runtime axis must distinguish an explicit target from zero-filled startup state.'
Require-Text $gimbal 'rt_bool_t\s+hold_authorized;' `
    'Feedback initialization and permission to drive the servo must be separate states.'
Require-Text $gimbal 'if\s*\(\s*!axis->target_valid\s*&&[\s\S]{0,240}axis->target_mdeg\s*=\s*angle_mdeg;[\s\S]{0,120}axis->target_valid\s*=\s*RT_TRUE;' `
    'The first successful angle query must adopt the physical pose without commanding movement.'
Require-Text $gimbal 'axis->target_mdeg\s*=\s*(?:\(rt_int32_t\)\s*)?target_mdeg;[\s\S]{0,100}axis->target_valid\s*=\s*RT_TRUE;' `
    'An explicit motion command must mark its target valid before the forced feedback query.'
Require-Text $gimbal 'axis->target_valid\s*=\s*RT_TRUE;[\s\S]{0,100}axis->hold_authorized\s*=\s*RT_TRUE;' `
    'Only an explicit motion command may authorize idle hold.'
Require-Text $gimbal 'else if \(g_axes\[i\]\.target_valid\s*&&\s*g_axes\[i\]\.hold_authorized\s*&&\s*g_axes\[i\]\.online' `
    'Idle hold must remain disabled until an explicit command authorizes it.'

Require-Text $motion 'rtpa_motion_low_height_safety_correct\(const struct rtpa_motion_pose \*pose,\s*rt_bool_t allow_correction\)' `
    'Low-height supervision must receive an explicit permission to issue correction commands.'
Require-Text $motion 'allow_correction\s*=\s*rtpa_motion_task_correction_active\(\);' `
    'The motion poll must derive correction permission from an active linkage task.'
Require-Text $motion 'rtpa_motion_low_height_safety_correct\(&pose,\s*allow_correction\)' `
    'The motion poll must pass task-scoped correction permission to the safety supervisor.'
Require-Text $motion 'if\s*\(allow_correction\s*&&[\s\S]{0,180}rtpa_motion_set_gimbal_target\(RTPA_GIMBAL_AXIS_TILT' `
    'Tilt correction must not be issued while the linkage task is idle.'
Require-Text $motion 'if\s*\(allow_correction\s*&&[\s\S]{0,180}rtpa_motion_set_gimbal_target\(RTPA_GIMBAL_AXIS_PAN' `
    'Pan correction must not be issued while the linkage task is idle.'

Write-Output 'RTPA startup no-motion static tests passed.'
