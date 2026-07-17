$ErrorActionPreference = 'Stop'

. (Join-Path $PSScriptRoot 'rtpa_test_paths.ps1')
$bspDir = Resolve-RtpaBspRoot -StartPath $PSScriptRoot
$gimbalPath = Join-Path $bspDir 'applications\rtpa_gimbal.c'
$gimbal = Get-Content $gimbalPath -Raw

function Assert-Contains {
    param([string]$Text, [string]$Pattern, [string]$Message)
    if ($Text -notmatch $Pattern) {
        throw $Message
    }
}

function Get-FunctionSlice {
    param(
        [string]$Text,
        [string]$StartPattern,
        [string]$EndPattern,
        [string]$Description
    )

    $start = [regex]::Match($Text, $StartPattern)
    if (-not $start.Success) {
        throw "$Description start marker is missing."
    }
    $tail = $Text.Substring($start.Index + $start.Length)
    $end = [regex]::Match($tail, $EndPattern)
    if (-not $end.Success) {
        throw "$Description end marker is missing."
    }
    return $Text.Substring($start.Index, $start.Length + $end.Index)
}

function Test-HighTiltTarget {
    param(
        [ValidateSet('Pan', 'Tilt')][string]$Axis,
        [int64]$TargetMdeg,
        [int64]$PanActualMdeg,
        [int64]$PanProjectedMdeg,
        [int64]$TiltActualMdeg,
        [int64]$TiltProjectedMdeg
    )

    $highTilt = ($TiltActualMdeg -ge 65000) -or ($TiltProjectedMdeg -ge 65000)
    if (($Axis -eq 'Pan') -and $highTilt -and ([math]::Abs($TargetMdeg) -gt 1000)) {
        return 'BAD_PARAM'
    }
    if (($Axis -eq 'Tilt') -and ($TargetMdeg -ge 65000) -and
        (([math]::Abs($PanActualMdeg) -gt 1000) -or
         ([math]::Abs($PanProjectedMdeg) -gt 1000))) {
        return 'BAD_PARAM'
    }
    return 'OK'
}

function Test-LowHeightTarget {
    param(
        [ValidateSet('Pan', 'Tilt')][string]$Axis,
        [int64]$TargetMdeg,
        [int64]$PanActualMdeg,
        [int64]$PanProjectedMdeg,
        [int64]$TiltActualMdeg,
        [int64]$TiltProjectedMdeg
    )

    $tiltRecovery = ($Axis -eq 'Tilt') -and ($TiltActualMdeg -lt 0) -and ($TargetMdeg -ge 0)
    $tiltNearZero = ($TiltActualMdeg -le 5000) -or ($TiltProjectedMdeg -le 5000)
    if (($Axis -eq 'Pan') -and $tiltNearZero -and ([math]::Abs($TargetMdeg) -gt 30000)) {
        return 'BAD_PARAM'
    }
    if (($Axis -eq 'Tilt') -and ($TargetMdeg -lt 0)) {
        return 'BAD_PARAM'
    }
    if (($Axis -eq 'Tilt') -and ($TargetMdeg -le 5000) -and -not $tiltRecovery -and
        (([math]::Abs($PanActualMdeg) -gt 30000) -or
         ([math]::Abs($PanProjectedMdeg) -gt 30000))) {
        return 'BAD_PARAM'
    }
    return 'OK'
}

$vectors = @(
    # A pre-existing unsafe pose must be allowed to move toward the measured safe center.
    @{ Name = 'pan recovery from positive side'; Axis = 'Pan'; Target = 0; PanActual = 12000; PanProjected = 12000; TiltActual = 70000; TiltProjected = 70000; Result = 'OK' },
    @{ Name = 'pan recovery from negative side'; Axis = 'Pan'; Target = 0; PanActual = -12000; PanProjected = -12000; TiltActual = 70000; TiltProjected = 70000; Result = 'OK' },
    # Neither stale actual feedback nor an unsafe pending peer target may be hidden by projection.
    @{ Name = 'pan blocked until high tilt actual falls'; Axis = 'Pan'; Target = 5000; PanActual = 0; PanProjected = 0; TiltActual = 70000; TiltProjected = 60000; Result = 'BAD_PARAM' },
    @{ Name = 'pan blocked before pending tilt rises'; Axis = 'Pan'; Target = 5000; PanActual = 0; PanProjected = 0; TiltActual = 60000; TiltProjected = 70000; Result = 'BAD_PARAM' },
    @{ Name = 'tilt blocked until pan actual centers'; Axis = 'Tilt'; Target = 70000; PanActual = 5000; PanProjected = 0; TiltActual = 60000; TiltProjected = 60000; Result = 'BAD_PARAM' },
    @{ Name = 'tilt blocked when pan plans to leave center'; Axis = 'Tilt'; Target = 70000; PanActual = 0; PanProjected = 5000; TiltActual = 60000; TiltProjected = 60000; Result = 'BAD_PARAM' },
    @{ Name = 'centered high tilt accepted'; Axis = 'Tilt'; Target = 70000; PanActual = 1000; PanProjected = -1000; TiltActual = 60000; TiltProjected = 60000; Result = 'OK' }
)

foreach ($vector in $vectors) {
    $result = Test-HighTiltTarget `
        -Axis $vector.Axis `
        -TargetMdeg $vector.Target `
        -PanActualMdeg $vector.PanActual `
        -PanProjectedMdeg $vector.PanProjected `
        -TiltActualMdeg $vector.TiltActual `
        -TiltProjectedMdeg $vector.TiltProjected
    if ($result -ne $vector.Result) {
        throw ("High-Tilt vector '{0}' expected {1}, got {2}." -f $vector.Name, $vector.Result, $result)
    }
}

$lowHeightVectors = @(
    @{ Name = 'pan waits for tilt actual to leave zero'; Axis = 'Pan'; Target = 60000; PanActual = 0; PanProjected = 0; TiltActual = 0; TiltProjected = 10000; Result = 'BAD_PARAM' },
    @{ Name = 'pan anticipates pending tilt return to zero'; Axis = 'Pan'; Target = 60000; PanActual = 0; PanProjected = 0; TiltActual = 10000; TiltProjected = 0; Result = 'BAD_PARAM' },
    @{ Name = 'pan recovery toward low-height center'; Axis = 'Pan'; Target = 0; PanActual = 60000; PanProjected = 60000; TiltActual = 0; TiltProjected = 0; Result = 'OK' },
    @{ Name = 'tilt waits for pan actual to center'; Axis = 'Tilt'; Target = 0; PanActual = 60000; PanProjected = 0; TiltActual = 10000; TiltProjected = 10000; Result = 'BAD_PARAM' },
    @{ Name = 'tilt anticipates pending pan leaving center'; Axis = 'Tilt'; Target = 0; PanActual = 0; PanProjected = 60000; TiltActual = 10000; TiltProjected = 10000; Result = 'BAD_PARAM' },
    @{ Name = 'negative tilt recovery remains allowed'; Axis = 'Tilt'; Target = 0; PanActual = 60000; PanProjected = 60000; TiltActual = -10000; TiltProjected = -10000; Result = 'OK' },
    @{ Name = 'low-height boundary remains inclusive'; Axis = 'Tilt'; Target = 5000; PanActual = 30000; PanProjected = -30000; TiltActual = 10000; TiltProjected = 10000; Result = 'OK' }
)

foreach ($vector in $lowHeightVectors) {
    $result = Test-LowHeightTarget `
        -Axis $vector.Axis `
        -TargetMdeg $vector.Target `
        -PanActualMdeg $vector.PanActual `
        -PanProjectedMdeg $vector.PanProjected `
        -TiltActualMdeg $vector.TiltActual `
        -TiltProjectedMdeg $vector.TiltProjected
    if ($result -ne $vector.Result) {
        throw ("Low-height vector '{0}' expected {1}, got {2}." -f $vector.Name, $vector.Result, $result)
    }
}

$lowHeightTiltNearZero = Get-FunctionSlice `
    $gimbal `
    'static\s+rt_bool_t\s+rtpa_gimbal_low_height_tilt_near_zero_locked' `
    'static\s+rt_bool_t\s+rtpa_gimbal_pan_centered_for_low_tilt_locked' `
    'Low-height Tilt transition helper'
$lowHeightPanCentered = Get-FunctionSlice `
    $gimbal `
    'static\s+rt_bool_t\s+rtpa_gimbal_pan_centered_for_low_tilt_locked' `
    'static\s+rt_bool_t\s+rtpa_gimbal_high_tilt_active_locked' `
    'Low-height Pan transition helper'

$highTiltActive = Get-FunctionSlice `
    $gimbal `
    'static\s+rt_bool_t\s+rtpa_gimbal_high_tilt_active_locked' `
    'static\s+rt_bool_t\s+rtpa_gimbal_pan_centered_for_high_tilt_locked' `
    'High-Tilt activity helper'
$panCentered = Get-FunctionSlice `
    $gimbal `
    'static\s+rt_bool_t\s+rtpa_gimbal_pan_centered_for_high_tilt_locked' `
    'static\s+rt_int32_t\s+rtpa_gimbal_project_high_tilt_hardware_target_locked' `
    'High-Tilt Pan center helper'
$hardwareProjection = Get-FunctionSlice `
    $gimbal `
    'static\s+rt_int32_t\s+rtpa_gimbal_project_high_tilt_hardware_target_locked' `
    'static\s+rt_uint32_t\s+rtpa_gimbal_guard_target_locked' `
    'High-Tilt correction projection helper'
$targetGuard = Get-FunctionSlice `
    $gimbal `
    'static\s+rt_uint32_t\s+rtpa_gimbal_guard_target_locked' `
    'static\s+rt_uint32_t\s+rtpa_gimbal_guard_wheel_locked' `
    'Gimbal target guard'
$issueTarget = Get-FunctionSlice `
    $gimbal `
    'static\s+rt_uint32_t\s+rtpa_gimbal_issue_target_locked' `
    'static\s+rt_uint32_t\s+rtpa_gimbal_start_locked' `
    'Gimbal final target issue path'
$execCmd = Get-FunctionSlice `
    $gimbal `
    'static\s+rt_uint32_t\s+rtpa_gimbal_exec_cmd_locked' `
    'rt_uint32_t\s+rtpa_gimbal_exec_cmd' `
    'Gimbal ABI command path'
$publicTarget = Get-FunctionSlice `
    $gimbal `
    'int\s+rtpa_gimbal_set_target' `
    'int\s+rtpa_gimbal_get_axis_status' `
    'Gimbal C target path'
$poll = Get-FunctionSlice `
    $gimbal `
    'void\s+rtpa_gimbal_poll\(void\)' `
    'static\s+void\s+rtpa_gimbal_print_mdeg' `
    'Gimbal automatic correction path'
$mshAbs = Get-FunctionSlice `
    $gimbal `
    'static\s+int\s+gimbal_abs' `
    'MSH_CMD_EXPORT\(gimbal_abs' `
    'Gimbal MSH absolute path'
$mshRel = Get-FunctionSlice `
    $gimbal `
    'static\s+int\s+gimbal_rel' `
    'MSH_CMD_EXPORT\(gimbal_rel' `
    'Gimbal MSH relative path'

Assert-Contains $highTiltActive `
    'g_axes\[RTPA_GIMBAL_AXIS_TILT\]\.actual_mdeg[\s\S]*rtpa_gimbal_projected_peer_mdeg_locked\(RTPA_GIMBAL_AXIS_TILT\)[\s\S]*RTPA_GIMBAL_HIGH_TILT_MDEG' `
    'High-Tilt activity must consider both current Tilt feedback and a pending Tilt target.'
Assert-Contains $lowHeightTiltNearZero `
    'g_axes\[RTPA_GIMBAL_AXIS_TILT\]\.actual_mdeg[\s\S]*rtpa_gimbal_projected_peer_mdeg_locked\(RTPA_GIMBAL_AXIS_TILT\)[\s\S]*RTPA_GIMBAL_SAFE_TILT_EPS_MDEG' `
    'Low-height Pan safety must consider both current Tilt feedback and a pending Tilt target.'
Assert-Contains $lowHeightPanCentered `
    'g_axes\[RTPA_GIMBAL_AXIS_PAN\]\.actual_mdeg[\s\S]*rtpa_gimbal_projected_peer_mdeg_locked\(RTPA_GIMBAL_AXIS_PAN\)[\s\S]*RTPA_GIMBAL_SAFE_PAN_LIMIT_MDEG' `
    'Low-height Tilt safety must require both current and pending Pan positions inside +/-30 degrees.'
Assert-Contains $panCentered `
    'g_axes\[RTPA_GIMBAL_AXIS_PAN\]\.actual_mdeg[\s\S]*rtpa_gimbal_projected_peer_mdeg_locked\(RTPA_GIMBAL_AXIS_PAN\)[\s\S]*RTPA_GIMBAL_HIGH_TILT_PAN_LIMIT_MDEG' `
    'Entering high Tilt must require both current and pending Pan positions to be centered.'
Assert-Contains $targetGuard `
    'axis_id\s*==\s*RTPA_GIMBAL_AXIS_PAN[\s\S]*rtpa_gimbal_high_tilt_active_locked\(\)[\s\S]*rtpa_gimbal_abs32\(target_mdeg\)\s*>\s*RTPA_GIMBAL_HIGH_TILT_PAN_LIMIT_MDEG' `
    'At high Tilt, Pan must reject only targets outside the center band so recovery toward zero remains possible.'
Assert-Contains $targetGuard `
    'target_mdeg\s*>=\s*RTPA_GIMBAL_HIGH_TILT_MDEG[\s\S]*rtpa_gimbal_pan_centered_for_high_tilt_locked\(\)' `
    'Tilt must not enter the high collision band until Pan actual and projected positions are centered.'
Assert-Contains $targetGuard `
    'axis_id\s*==\s*RTPA_GIMBAL_AXIS_PAN[\s\S]*rtpa_gimbal_low_height_tilt_near_zero_locked\(\)[\s\S]*rtpa_gimbal_abs32\(target_mdeg\)\s*>\s*RTPA_GIMBAL_SAFE_PAN_LIMIT_MDEG' `
    'At low height, Pan must remain inside +/-30 degrees until actual and pending Tilt have both left the zero band.'
Assert-Contains $targetGuard `
    'target_mdeg\s*<=\s*RTPA_GIMBAL_SAFE_TILT_EPS_MDEG[\s\S]*!rtpa_gimbal_pan_centered_for_low_tilt_locked\(\)[\s\S]*!tilt_negative_recovery' `
    'At low height, Tilt must not enter the zero band until Pan actual and pending positions are both centered.'
Assert-Contains $hardwareProjection `
    'axis_id\s*!=\s*RTPA_GIMBAL_AXIS_PAN[\s\S]*rtpa_gimbal_high_tilt_active_locked\(\)[\s\S]*rtpa_gimbal_clamp32' `
    'Automatic Pan correction at high Tilt must stay inside the measured center band.'
Assert-Contains $issueTarget `
    'rtpa_gimbal_project_high_tilt_hardware_target_locked\(axis_id,\s*hardware_target_mdeg\)[\s\S]*rtpa_gimbal_guard_target_locked\(axis_id,\s*hardware_target_mdeg\)[\s\S]*rtpa_fsus_servo_move_abs' `
    'Every compensated FSUS target must be projected and then guarded at the final dispatch layer.'
Assert-Contains $execCmd `
    'RTPA_GIMBAL_CMD_MOVE_ABS:[\s\S]*rtpa_gimbal_start_locked[\s\S]*RTPA_GIMBAL_CMD_MOVE_REL:[\s\S]*rtpa_gimbal_start_locked' `
    'ABI absolute and relative moves must share the guarded start path.'
Assert-Contains $publicTarget `
    'if\s*\(relative\)[\s\S]*resolved_target_mdeg[\s\S]*rtpa_gimbal_start_locked' `
    'Linkage/C absolute and relative moves must share the guarded start path.'
Assert-Contains $mshAbs `
    'rtpa_gimbal_set_target\(axis,\s*target_mdeg,\s*RT_FALSE\)' `
    'MSH absolute movement must use the guarded public target API.'
Assert-Contains $mshRel `
    'rtpa_gimbal_set_target\(axis,\s*delta_mdeg,\s*RT_TRUE\)' `
    'MSH relative movement must use the guarded public target API.'
Assert-Contains $poll `
    'rtpa_gimbal_issue_target_locked\(i,\s*RT_TRUE\)[\s\S]*rtpa_gimbal_issue_target_locked\(i,\s*RT_FALSE\)' `
    'Automatic settle correction and idle hold must return through the final guarded dispatch path.'

Write-Host 'RK3588 RTPA gimbal safety-envelope static tests passed.'
