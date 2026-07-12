$ErrorActionPreference = 'Stop'

$bspRoot = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)
$toolsDir = Join-Path $bspRoot 'tools'
$modulePath = Join-Path $toolsDir 'rtpa_motor.py'
$cPath = Join-Path $toolsDir 'rtpa_motor.c'
$headerPath = Join-Path $toolsDir 'rtpa_motor.h'
$examplePath = Join-Path $toolsDir 'rtpa_motor_python_example.py'
$mkPath = Join-Path $toolsDir 'Makefile'
$docPath = Join-Path $bspRoot 'docs/rtpa_mks_can_motor_api.md'
$linuxDocPath = Join-Path $bspRoot 'docs/rtpa_mks_can_linux_interface_zh.md'

function Read-Required {
    param(
        [string]$Path,
        [string]$Description
    )

    if (-not (Test-Path $Path)) {
        throw "Missing $Description`: $Path"
    }

    return Get-Content $Path -Raw
}

function Assert-Contains {
    param(
        [string]$Text,
        [string]$Pattern,
        [string]$Message
    )

    if ($Text -notmatch $Pattern) {
        throw $Message
    }
}

$module = Read-Required $modulePath 'Python RTPA motor wrapper'
$cApi = Read-Required $cPath 'C RTPA motor API'
$header = Read-Required $headerPath 'C RTPA motor API header'
$example = Read-Required $examplePath 'Python RTPA motor example'
$mk = Read-Required $mkPath 'Linux RTPA motor tools Makefile'
$doc = Read-Required $docPath 'RTPA MKS CAN API documentation'
$linuxDoc = Read-Required $linuxDocPath 'RTPA MKS CAN Linux interface documentation'

Assert-Contains $module 'class RtpaMotor' 'Python wrapper must expose a RtpaMotor class.'
Assert-Contains $module 'ctypes\.CDLL' 'Python wrapper must load librtpa_motor.so through ctypes.'
Assert-Contains $module 'def status' 'Python wrapper must provide status().'
Assert-Contains $module 'def gimbal_status' 'Python wrapper must provide gimbal_status().'
Assert-Contains $module 'def set_can_bitrate' 'Python wrapper must provide set_can_bitrate().'
Assert-Contains $module 'def set_calibration' 'Python wrapper must provide set_calibration() for measured precision correction.'
Assert-Contains $module 'def load_calibration_json' 'Python wrapper must load calibration_report.py JSON output.'
Assert-Contains $module 'turntable_scale_ppm' 'Python wrapper must expose the turntable ppm calibration field.'
Assert-Contains $module 'linear_scale_ppm' 'Python wrapper must expose the linear ppm calibration field.'
Assert-Contains $module 'rtpa_motor_set_calibration' 'Python wrapper must bind the C calibration API.'
Assert-Contains $module 'def move_rel_turntable_mdeg' 'Python wrapper must provide turntable relative angle moves.'
Assert-Contains $module 'def move_abs_turntable_mdeg' 'Python wrapper must provide turntable absolute angle moves.'
Assert-Contains $module 'def move_rel_linear_um' 'Python wrapper must provide linear relative micrometer moves.'
Assert-Contains $module 'def move_abs_linear_um' 'Python wrapper must provide linear absolute micrometer moves.'
Assert-Contains $module 'def move_rel_counts' 'Python wrapper must keep raw count moves.'
Assert-Contains $module 'def gimbal_move_abs_mdeg' 'Python wrapper must provide gimbal absolute moves.'
Assert-Contains $module 'def gimbal_move_rel_mdeg' 'Python wrapper must provide gimbal relative moves.'
Assert-Contains $header 'rtpa_motor_move_rel_angle_mdeg_async' 'C API must retain accepted-only stepper motion under an explicit async name.'
Assert-Contains $header 'rtpa_gimbal_move_abs_mdeg_async' 'C API must retain accepted-only gimbal motion under an explicit async name.'
Assert-Contains $cApi 'wait_stepper_motion_complete' 'Existing C stepper move APIs must wait for verified completion.'
Assert-Contains $cApi 'wait_gimbal_motion_complete' 'Existing C gimbal move APIs must wait for verified completion.'
Assert-Contains $cApi 'target=[^\n]*actual=[^\n]*error=' 'C motion failures must report target, actual, and position error.'
Assert-Contains $module 'def move_abs_turntable_mdeg_async' 'Python wrapper must expose explicit asynchronous stepper motion.'
Assert-Contains $module 'def gimbal_move_abs_mdeg_async' 'Python wrapper must expose explicit asynchronous gimbal motion.'
Assert-Contains $module 'target[^\n]*actual[^\n]*error' 'Python motion exceptions must carry target, actual, and position error detail.'
Assert-Contains $module 'def gimbal_read_angle' 'Python wrapper must provide gimbal angle reads.'
Assert-Contains $module 'def gimbal_clear_error' 'Python wrapper must provide per-axis gimbal clear-error.'
Assert-Contains $module 'def gimbal_read_param' 'Python wrapper must provide FSUS parameter reads.'
Assert-Contains $module 'def gimbal_write_param' 'Python wrapper must provide FSUS parameter writes.'
Assert-Contains $module 'def home' 'Python wrapper must provide homing.'
Assert-Contains $module 'def set_zero' 'Python wrapper must provide set-zero.'
Assert-Contains $module 'def read_pos' 'Python wrapper must provide read-position.'
Assert-Contains $module 'def stop' 'Python wrapper must provide stop.'
Assert-Contains $module 'def clear_error' 'Python wrapper must provide clear-error.'
Assert-Contains $module 'def clear_error_axis' 'Python wrapper must provide per-axis clear-error.'
Assert-Contains $module 'def close' 'Python wrapper must release the C context.'
Assert-Contains $module 'TURN_TABLE|TURNTABLE' 'Python wrapper must expose a readable turntable constant.'
Assert-Contains $module 'LINEAR' 'Python wrapper must expose a readable linear constant.'
Assert-Contains $module '500000' 'Python wrapper must default to 500 kbit/s.'
Assert-Contains $module '1000000' 'Python wrapper must allow 1 Mbit/s.'
Assert-Contains $module 'can_error_count' 'Python status conversion must expose CAN error count.'
Assert-Contains $module 'actual_mdeg' 'Python status conversion must expose turntable angle.'
Assert-Contains $module 'actual_linear_um' 'Python status conversion must expose linear position.'
Assert-Contains $module 'RTPA_GIMBAL_AXIS_COUNT' 'Python wrapper must expose gimbal axis count.'
Assert-Contains $module 'actual_mdeg' 'Python gimbal status conversion must expose axis angle.'
Assert-Contains $module 'recover_count' 'Python gimbal status conversion must expose recovery count.'
Assert-Contains $module 'RuntimeError' 'Python wrapper must raise errors for failed C API calls.'

Assert-Contains $example 'RtpaMotor' 'Python example must use the wrapper class.'
Assert-Contains $example 'status' 'Python example must show status reading.'
Assert-Contains $example 'gimbal_status' 'Python example must show gimbal status reading.'
Assert-Contains $example 'move_rel_turntable_mdeg' 'Python example must show turntable motion.'
Assert-Contains $example 'move_rel_linear_um' 'Python example must show linear motion.'
Assert-Contains $example 'gimbal_move_abs_mdeg' 'Python example must show gimbal motion.'
Assert-Contains $example 'stop' 'Python example must show stop usage.'

Assert-Contains $mk 'rtpa_motor\.py' 'Makefile must keep Python wrapper executable/packaged.'
Assert-Contains $mk 'rtpa_motor_python_example\.py' 'Makefile must keep Python example executable/packaged.'
Assert-Contains $doc 'rtpa_motor\.py' 'Documentation must describe the Python wrapper.'
Assert-Contains $doc 'rtpa_gimbal_get_status' 'Documentation must describe the C gimbal status API.'
Assert-Contains $doc 'load_calibration_json' 'Documentation must show how Python loads calibration JSON.'
Assert-Contains $linuxDoc 'rtpa_gimbal_get_status' 'Linux interface doc must mention the gimbal.'
Assert-Contains $linuxDoc 'gimbal_status' 'Linux interface doc must document Python gimbal status.'
Assert-Contains $linuxDoc 'calibration_report\.json' 'Linux interface doc must document a calibration JSON handoff.'
Assert-Contains $linuxDoc 'scale_ppm' 'Linux interface doc must document integer ppm scale correction.'

Write-Host 'RK3588 RTPA Python motor wrapper static tests passed.'
