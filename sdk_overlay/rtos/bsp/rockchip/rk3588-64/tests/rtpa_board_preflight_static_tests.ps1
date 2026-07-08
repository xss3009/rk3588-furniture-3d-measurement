$ErrorActionPreference = 'Stop'

$bspRoot = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)
$toolsDir = Join-Path $bspRoot 'tools'
$docsDir = Join-Path $bspRoot 'docs'
$scriptPath = Join-Path $toolsDir 'rtpa_board_preflight.sh'
$mkPath = Join-Path $toolsDir 'Makefile'
$apiDocPath = Join-Path $docsDir 'rtpa_mks_can_motor_api.md'
$checklistPath = Join-Path $docsDir 'rtpa_mks_can_bringup_checklist.md'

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

$script = Read-Required $scriptPath 'board preflight script'
$mk = Read-Required $mkPath 'Linux RTPA motor tools Makefile'
$apiDoc = Read-Required $apiDocPath 'RTPA MKS CAN API documentation'
$checklist = Read-Required $checklistPath 'RTPA MKS CAN bring-up checklist'

Assert-Contains $script 'rtpa_board_preflight' 'Preflight script must identify itself in output.'
Assert-Contains $script '--json' 'Preflight script must collect JSON status snapshots.'
Assert-Contains $script 'rtpa_stepper_cli' 'Preflight script must use the existing RTPA CLI.'
Assert-Contains $script 'heartbeat' 'Preflight script must verify RT heartbeat.'
Assert-Contains $script 'node_id' 'Preflight script must verify MKS node IDs.'
Assert-Contains $script 'transport' 'Preflight script must verify CAN transport.'
Assert-Contains $script 'can_error_count' 'Preflight script must reject CAN error counters.'
Assert-Contains $script 'last_result' 'Preflight script must reject failed RTPA command results.'
Assert-Contains $script 'last_error' 'Preflight script must reject RT-reported errors.'
Assert-Contains $script '/run/rtpa-motor\.sock' 'Preflight script must check the local motor daemon socket by default.'
Assert-Contains $script 'rtpa-motor-daemon\.service' 'Preflight script must check the local motor daemon service.'
Assert-Contains $script 'rtpa_motor_daemon_client\.py' 'Preflight script must check daemon status through the daemon client.'
Assert-Contains $script 'systemctl is-active' 'Preflight script must query systemd service state.'
Assert-Contains $script '--skip-daemon' 'Preflight script must allow skipping daemon checks before daemon installation.'
Assert-Contains $script '--check-can-monitor' 'Preflight script must make external CAN monitor checks explicit.'
Assert-Contains $script 'candump' 'Preflight script must know how to verify can-utils/candump availability.'
Assert-Contains $script 'ip link show' 'Preflight script must check the optional CAN monitor interface.'
Assert-Contains $script 'python3' 'Preflight script must parse JSON status robustly.'
Assert-Contains $script 'result=PASS' 'Preflight script must surface a PASS result.'
Assert-Contains $script 'result=FAIL' 'Preflight script must surface a FAIL result.'
Assert-Contains $script 'No motion' 'Preflight script must remain a no-motion gate.'
Assert-NotContains $script 'move-rel' 'Preflight script must not move motors.'
Assert-NotContains $script 'move-abs' 'Preflight script must not move motors.'
Assert-NotContains $script '/dev/rtpa-rs485' 'Preflight script must not include the unrelated RS485 project requirement.'
Assert-NotContains $script 'rtpa-f103-serial-bridge.service' 'Preflight script must not include the unrelated F103 bridge service.'
Assert-NotContains $script '--skip-rs485' 'Preflight script must not expose RS485 skip flags.'
Assert-NotContains $script '--skip-service' 'Preflight script must not expose the removed bridge service skip flag.'

Assert-Contains $mk 'rtpa_board_preflight\.sh' 'Makefile must make board preflight executable.'
Assert-NotContains $mk 'rtpa_f103_serial_bridge' 'Makefile must not build the unrelated F103 serial bridge.'
Assert-NotContains $mk 'rtpa_f103_ack_loopback_test' 'Makefile must not package unrelated F103 ACK tests.'

Assert-Contains $apiDoc 'rtpa_board_preflight\.sh' 'API documentation must describe board preflight.'
Assert-Contains $apiDoc '--skip-daemon' 'API documentation must document preflight skip-daemon mode.'
Assert-Contains $apiDoc '--check-can-monitor' 'API documentation must document optional CAN monitor preflight.'
Assert-Contains $checklist 'rtpa_board_preflight\.sh' 'Bring-up checklist must include board preflight.'
Assert-NotContains $apiDoc 'FF FF FF|rtpa_f103|/dev/rtpa-rs485|RS485|Bluetooth' 'API documentation must not include the unrelated RS485/Bluetooth bridge.'
Assert-NotContains $checklist 'FF FF FF|rtpa_f103|/dev/rtpa-rs485|RS485|Bluetooth' 'Bring-up checklist must not include the unrelated RS485/Bluetooth bridge.'

Write-Host 'RK3588 RTPA board preflight static tests passed.'
