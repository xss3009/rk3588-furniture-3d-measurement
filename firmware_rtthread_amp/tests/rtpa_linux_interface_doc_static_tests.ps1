$ErrorActionPreference = 'Stop'

$bspRoot = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)
$docPath = Join-Path $bspRoot 'docs/rtpa_mks_can_linux_interface_zh.md'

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

$doc = Read-Required $docPath 'Chinese Linux motor interface documentation'

Assert-Contains $doc 'rtpa_stepper_cli' 'Chinese interface doc must document the Linux CLI.'
Assert-Contains $doc 'rtpa_motor\.h' 'Chinese interface doc must document the C API header.'
Assert-Contains $doc 'librtpa_motor\.so' 'Chinese interface doc must document the shared library.'
Assert-Contains $doc 'rtpa_motor\.py' 'Chinese interface doc must document the Python wrapper.'
Assert-Contains $doc 'Qt' 'Chinese interface doc must explain how Qt should call the Linux wrapper layer.'
Assert-Contains $doc 'RTPA shared memory' 'Chinese interface doc must name the RTPA shared-memory boundary.'
Assert-Contains $doc 'SERVO42D' 'Chinese interface doc must name the turntable MKS SERVO42D motor.'
Assert-Contains $doc 'SERVO57D' 'Chinese interface doc must name the linear MKS SERVO57D motor.'
Assert-Contains $doc '500000' 'Chinese interface doc must state the default CAN bitrate.'
Assert-Contains $doc '1000000' 'Chinese interface doc must state the optional 1 Mbit/s bitrate.'
Assert-Contains $doc '1M CAN bitrate does not improve positioning precision' 'Chinese interface doc must explicitly say 1 Mbit/s does not improve precision.'
Assert-Contains $doc '0\.000244' 'Chinese interface doc must include the turntable theoretical command quantum.'
Assert-Contains $doc '0\.000610' 'Chinese interface doc must include the linear theoretical command quantum.'
Assert-Contains $doc 'calibration' 'Chinese interface doc must require calibration before precision sign-off.'
Assert-Contains $doc 'rtpa_calibration_report\.py' 'Chinese interface doc must document the calibration report tool.'
Assert-Contains $doc 'rtpa_mks_can_collect_evidence\.sh' 'Chinese interface doc must document the team evidence collector.'
Assert-Contains $doc 'rtpa_board_preflight\.sh' 'Chinese interface doc must document the no-motion board preflight.'
Assert-Contains $doc 'can_error_count' 'Chinese interface doc must tell operators to inspect CAN error counters.'
Assert-Contains $doc 'uart3' 'Chinese interface doc must state the debug UART is not reused.'
Assert-Contains $doc 'rk_can1' 'Chinese interface doc must state CAN1 is owned by RT-Thread.'
Assert-Contains $doc 'in_position requires last_result=OK and position error within tolerance' 'Chinese interface doc must define the in_position safety meaning.'
Assert-Contains $doc 'CLEAR_ERROR clears software diagnostics only' 'Chinese interface doc must say CLEAR_ERROR does not stop or disable an axis.'
Assert-Contains $doc 'Three consecutive MKS READ_POS feedback failures' 'Chinese interface doc must document the feedback watchdog.'
Assert-Contains $doc 'EMERGENCY_STOP 0xF7' 'Chinese interface doc must document emergency-stop frame evidence.'
Assert-Contains $doc 'home_current_ma is limited to 3000 mA' 'Chinese interface doc must document the homing current limit.'
Assert-Contains $doc 'do not raise bitrate to hide the issue' 'Chinese interface doc must warn against hiding CAN errors with 1 Mbit/s.'
Assert-Contains $doc 'stop all result is aggregated as a valid enum' 'Chinese interface doc must document stop-all result aggregation.'
Assert-Contains $doc 'rtpa_mks_can_hardware_acceptance_record_zh\.md' 'Chinese interface doc must link the hardware acceptance record template.'
Assert-NotContains $doc 'FF FF FF|rtpa_f103|/dev/rtpa-rs485|RS485|蓝牙|Bluetooth|F103' 'Chinese interface doc must not include the unrelated RS485/Bluetooth/F103 project requirement.'

Write-Host 'RK3588 RTPA Chinese Linux interface documentation static tests passed.'
