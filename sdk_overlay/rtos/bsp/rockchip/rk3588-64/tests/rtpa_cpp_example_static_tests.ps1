$ErrorActionPreference = 'Stop'

$bspRoot = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)
$toolsDir = Join-Path $bspRoot 'tools'
$docDir = Join-Path $bspRoot 'docs'
if (-not (Test-Path $toolsDir)) {
    $toolsDir = Join-Path $bspRoot 'linux_tools'
}
if (-not (Test-Path $docDir)) {
    $docDir = Join-Path $bspRoot 'docs'
}
$examplePath = Join-Path $toolsDir 'rtpa_motor_cpp_example.cpp'
$docPath = Join-Path $docDir 'rtpa_mks_can_linux_interface_zh.md'
$makefilePath = Join-Path $toolsDir 'Makefile'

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

function Assert-NotContains {
    param(
        [string]$Text,
        [string]$Pattern,
        [string]$Message
    )

    if ($Text -match $Pattern) {
        throw $Message
    }
}

$example = Read-Required $examplePath 'C++/Qt style RTPA motor example'
$doc = Read-Required $docPath 'Chinese Linux interface documentation'
$makefile = Read-Required $makefilePath 'Linux RTPA tools Makefile'

Assert-Contains $example '#include\s+"rtpa_motor\.h"' 'C++ example must include the C API header.'
Assert-Contains $example 'class\s+RtpaMotorClient' 'C++ example must wrap the C API in a small client class.'
Assert-Contains $example 'rtpa_motor_open' 'C++ example must open the RTPA shared-memory interface.'
Assert-Contains $example 'rtpa_motor_close' 'C++ example must close the RTPA shared-memory interface.'
Assert-Contains $example 'rtpa_motor_set_can_bitrate' 'C++ example must set the CAN bitrate explicitly.'
Assert-Contains $example 'rtpa_motor_load_calibration_json' 'C++ example must show loading calibration JSON before precision moves.'
Assert-Contains $example '500000' 'C++ example must default to 500 kbit/s.'
Assert-Contains $example 'rtpa_motor_get_status' 'C++ example must expose status polling.'
Assert-Contains $example 'can_error_count' 'C++ example must inspect CAN error counters.'
Assert-Contains $example 'rtpa_motor_move_rel_angle_mdeg' 'C++ example must demonstrate turntable movement in millidegrees.'
Assert-Contains $example 'rtpa_motor_move_rel_linear_um' 'C++ example must demonstrate linear movement in micrometers.'
Assert-Contains $example 'rtpa_motor_stop' 'C++ example must demonstrate emergency stop.'
Assert-Contains $example 'Qt' 'C++ example must explain Qt integration boundaries in comments.'
Assert-Contains $example 'std::runtime_error' 'C++ example must translate C API errors into normal C++ errors.'
Assert-NotContains $example 'rk_can1' 'C++/Qt caller must not directly operate the RT-owned CAN device.'
Assert-NotContains $example '/dev/mem' 'C++/Qt example must not teach UI code to map /dev/mem directly.'

Assert-Contains $makefile 'rtpa_motor_cpp_example' 'Makefile must build the C++ example.'
Assert-Contains $makefile 'CXX \?=' 'Makefile must allow overriding the C++ compiler.'
Assert-Contains $doc 'rtpa_motor_cpp_example\.cpp' 'Chinese interface doc must mention the C++/Qt style example.'
Assert-Contains $doc 'Qt/C\+\+' 'Chinese interface doc must include a Qt/C++ section.'
Assert-Contains $doc 'rtpa_motor_load_calibration_json' 'Chinese interface doc must document the C/C++ calibration API.'

Write-Host 'RK3588 RTPA C++/Qt example static tests passed.'
