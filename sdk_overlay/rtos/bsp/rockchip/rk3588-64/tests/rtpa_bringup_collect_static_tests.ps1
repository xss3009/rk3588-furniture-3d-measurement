$ErrorActionPreference = 'Stop'

$bspRoot = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)
if (Test-Path (Join-Path $bspRoot 'linux_tools')) {
    $toolsDir = Join-Path $bspRoot 'linux_tools'
} else {
    $toolsDir = Join-Path $bspRoot 'tools'
}
$scriptPath = Join-Path $toolsDir 'rtpa_mks_can_collect_evidence.sh'
$mkPath = Join-Path $toolsDir 'Makefile'
$apiDocPath = Join-Path $bspRoot 'docs/rtpa_mks_can_motor_api.md'
$checklistPath = Join-Path $bspRoot 'docs/rtpa_mks_can_bringup_checklist.md'
$vaultProjectDir = -join ([char]0x9879, [char]0x76ee, [char]0x76ee, [char]0x5f55)
$ampSuffix = -join ([char]0x79fb, [char]0x690d)
$checklistSuffix = -join ([char]0x4e0a, [char]0x677f, [char]0x9a8c, [char]0x6536, [char]0x6e05, [char]0x5355)
$obsidianChecklistPath = Join-Path "H:\BiJi\$vaultProjectDir\RK3588_AMP$ampSuffix" "RK3588_MKS_CAN$checklistSuffix.md"
$deliveryReadmePath = 'H:\Linux\RK3588\rk3588_lubancat5_mks_can_amp_tools_20260616_034410\README.md'
$deliveryVerifyPath = 'H:\Linux\RK3588\rk3588_lubancat5_mks_can_amp_tools_20260616_034410\verify_package.ps1'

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

$script = Read-Required $scriptPath 'RTPA MKS CAN evidence collection script'
$mk = Read-Required $mkPath 'Linux RTPA motor tools Makefile'
$apiDoc = Read-Required $apiDocPath 'RTPA MKS CAN API documentation'
$checklist = Read-Required $checklistPath 'RTPA MKS CAN bring-up checklist'
$obsidianChecklist = Read-Required $obsidianChecklistPath 'Obsidian RTPA MKS CAN checklist'
$deliveryReadme = Read-Required $deliveryReadmePath 'Windows delivery package README'
$deliveryVerify = Read-Required $deliveryVerifyPath 'Windows delivery package verifier'

Assert-Contains $script '--dry-run' 'Evidence collector must support dry-run for offline verification.'
Assert-Contains $script '--preflight' 'Evidence collector must support collecting board preflight evidence.'
Assert-Contains $script 'rtpa_board_preflight\.sh' 'Evidence collector must run the board preflight script when requested.'
Assert-Contains $script 'preflight_report\.txt' 'Evidence collector must store a preflight report in the evidence directory.'
Assert-Contains $script 'preflight_report=' 'Evidence manifest must record the preflight report path.'
Assert-Contains $script 'daemon_report\.txt' 'Evidence collector must store daemon preflight evidence in the evidence directory.'
Assert-Contains $script 'daemon_report=' 'Evidence manifest must record the daemon report path.'
Assert-Contains $script 'rtpa_motor_daemon_client\.py status' 'Evidence collector dry-run or real preflight must exercise daemon status.'
Assert-Contains $script '--skip-daemon' 'Evidence collector must allow skipping daemon checks before daemon installation.'
Assert-Contains $script 'SMOKE_LOG=""' 'Evidence collector must initialize SMOKE_LOG before preflight can fail early.'
Assert-Contains $script '--move-test' 'Evidence collector must keep motion behind an explicit flag.'
Assert-Contains $script '--out-dir' 'Evidence collector must allow selecting an output directory.'
Assert-Contains $script '--bitrate' 'Evidence collector must pass through CAN bitrate.'
Assert-Contains $script '--calibration-csv' 'Evidence collector must allow measured calibration CSV to be included.'
Assert-Contains $script '--calibration-json' 'Evidence collector must allow loading a calibration JSON for the post-calibration retest.'
Assert-Contains $script 'calibration_json=' 'Evidence manifest must record the calibration JSON path used by the smoke test.'
Assert-Contains $script 'calibration_json_loaded=' 'Evidence manifest must record whether calibration JSON was loaded by the motion command path.'
Assert-Contains $script 'rtpa_calibration_report\.py' 'Evidence collector must generate calibration reports when a CSV is supplied.'
Assert-Contains $script '--require-calibration' 'Evidence collector must require calibration evidence when a CSV is supplied.'
Assert-Contains $script '--hardware-record' 'Evidence collector must allow a filled hardware acceptance record to be included.'
Assert-Contains $script 'hardware_acceptance_record\.md' 'Evidence collector must copy the hardware acceptance record into the evidence directory.'
Assert-Contains $script 'hardware_record=' 'Evidence manifest must record the hardware acceptance record path.'
Assert-Contains $script '--require-hardware-record' 'Evidence collector must require hardware sign-off when a record is supplied.'
Assert-Contains $script 'CAN_MONITOR_IFACE' 'Evidence collector must name candump as an external monitor interface.'
Assert-Contains $script 'CAN_MONITOR_IFACE=can0' 'Evidence collector must default to the usual external USB-CAN monitor interface can0.'
Assert-Contains $script 'can_monitor_iface' 'Evidence manifest must record the external CAN monitor interface.'
Assert-Contains $script 'not the RT-owned rk_can1 device' 'Evidence collector usage must warn that candump is not the RT-owned CAN1 controller.'
Assert-Contains $script 'candump' 'Evidence collector must capture CAN frames.'
Assert-Contains $script 'rtpa_mks_can_smoke_test\.sh' 'Evidence collector must run the smoke test.'
Assert-Contains $script 'rtpa_mks_can_analyze_log\.py' 'Evidence collector must analyze smoke logs.'
Assert-Contains $script 'rtpa_mks_can_smoke_motion_good\.txt' 'Evidence collector dry-run must use a motion fixture when --move-test is enabled.'
Assert-Contains $script 'SMOKE_REPORT_ARGS' 'Evidence collector must pass motion requirements into the smoke analyzer.'
Assert-Contains $script 'rtpa_can_capture_report\.py' 'Evidence collector must analyze CAN captures.'
Assert-Contains $script '--require-motion' 'Evidence collector must require motion frames when --move-test is enabled.'
Assert-Contains $script 'manifest' 'Evidence collector must write a manifest.'
Assert-Contains $script 'trap' 'Evidence collector must clean up background candump.'
Assert-Contains $script 'result=PASS' 'Evidence collector must surface PASS/FAIL expectations.'

Assert-Contains $mk 'rtpa_mks_can_collect_evidence\.sh' 'Makefile must make evidence collector executable.'
Assert-Contains $apiDoc 'rtpa_mks_can_collect_evidence\.sh' 'API documentation must describe evidence collection.'
Assert-Contains $apiDoc '--preflight' 'API documentation must describe collector preflight mode.'
Assert-Contains $checklist 'rtpa_mks_can_collect_evidence\.sh' 'Bring-up checklist must include evidence collection.'
Assert-Contains $checklist '--preflight' 'Bring-up checklist must include preflight evidence collection.'
Assert-Contains $apiDoc '--calibration-csv' 'API documentation must describe calibration CSV evidence collection.'
Assert-Contains $apiDoc '--calibration-json' 'API documentation must describe loading calibration JSON during evidence collection.'
Assert-Contains $apiDoc 'calibration_json_loaded=1' 'API documentation must document manifest proof that calibration JSON was loaded.'
Assert-Contains $apiDoc '--hardware-record' 'API documentation must describe hardware record evidence collection.'
Assert-Contains $apiDoc '--require-hardware-record' 'API documentation must describe strict hardware-record acceptance.'
Assert-Contains $checklist '--calibration-csv' 'Bring-up checklist must include calibration CSV evidence collection.'
Assert-Contains $checklist '--calibration-json' 'Bring-up checklist must include calibration JSON retest evidence collection.'
Assert-Contains $checklist 'calibration_json_loaded=1' 'Bring-up checklist must require manifest proof that calibration JSON was loaded.'
Assert-Contains $checklist '--hardware-record' 'Bring-up checklist must include hardware record evidence collection.'
Assert-Contains $checklist '--require-hardware-record' 'Bring-up checklist must include strict hardware-record acceptance.'
Assert-Contains $apiDoc 'external CAN monitor|external USB-CAN' 'API documentation must explain candump uses an external CAN monitor.'
Assert-Contains $checklist 'external CAN monitor|external USB-CAN' 'Bring-up checklist must explain candump uses an external CAN monitor.'
Assert-Contains $apiDoc 'does not improve angle or linear positioning precision' 'API documentation must say 1 Mbit/s does not improve precision.'
Assert-Contains $checklist '1M does not improve positioning precision' 'Bring-up checklist must say 1 Mbit/s does not improve precision.'
Assert-Contains $apiDoc 'in_position requires last_result=OK and position error within tolerance' 'API documentation must define the in_position safety meaning.'
Assert-Contains $apiDoc 'CLEAR_ERROR clears software diagnostics only' 'API documentation must say CLEAR_ERROR does not stop or disable an axis.'
Assert-Contains $apiDoc 'Three consecutive MKS READ_POS feedback failures' 'API documentation must document the feedback watchdog.'
Assert-Contains $apiDoc 'EMERGENCY_STOP 0xF7' 'API documentation must document emergency-stop frame evidence.'
Assert-Contains $apiDoc 'home_current_ma is limited to 3000 mA' 'API documentation must document the homing current limit.'
Assert-Contains $apiDoc 'do not raise bitrate to hide the issue' 'API documentation must warn against hiding CAN errors with 1 Mbit/s.'
Assert-Contains $apiDoc 'stop all result is aggregated as a valid enum' 'API documentation must document stop-all result aggregation.'
Assert-Contains $checklist 'in_position requires last_result=OK and position error within tolerance' 'Bring-up checklist must define the in_position safety meaning.'
Assert-Contains $checklist 'CLEAR_ERROR clears software diagnostics only' 'Bring-up checklist must say CLEAR_ERROR does not stop or disable an axis.'
Assert-Contains $checklist 'Three consecutive MKS READ_POS feedback failures' 'Bring-up checklist must document the feedback watchdog.'
Assert-Contains $checklist 'EMERGENCY_STOP 0xF7' 'Bring-up checklist must require emergency-stop frame evidence.'
Assert-Contains $checklist 'home_current_ma is limited to 3000 mA' 'Bring-up checklist must document the homing current limit.'
Assert-Contains $checklist 'do not raise bitrate to hide the issue' 'Bring-up checklist must warn against hiding CAN errors with 1 Mbit/s.'
Assert-Contains $checklist 'stop all result is aggregated as a valid enum' 'Bring-up checklist must document stop-all result aggregation.'
Assert-Contains $obsidianChecklist 'rtpa_mks_can_collect_evidence\.sh' 'Obsidian checklist must include evidence collection.'
Assert-Contains $obsidianChecklist 'in_position requires last_result=OK and position error within tolerance' 'Obsidian checklist must include the in_position safety meaning.'
Assert-Contains $obsidianChecklist 'CLEAR_ERROR clears software diagnostics only' 'Obsidian checklist must include the CLEAR_ERROR safety meaning.'
Assert-Contains $deliveryReadme 'rtpa_mks_can_collect_evidence\.sh' 'Delivery package README must include evidence collection.'
Assert-Contains $deliveryReadme '--preflight' 'Delivery package README must include preflight evidence collection.'
Assert-Contains $deliveryReadme 'rtpa_motor_daemon' 'Delivery package README must include the local motor daemon.'
Assert-Contains $deliveryReadme '/run/rtpa-motor\.sock' 'Delivery package README must document the local daemon socket.'
Assert-Contains $deliveryReadme 'daemon_report\.txt' 'Delivery package README must document daemon evidence output.'
Assert-Contains $deliveryReadme 'verify_package\.ps1' 'Delivery package README must document package-only verification.'
Assert-Contains $deliveryReadme 'Full SDK tests must still be run from the SDK tree' 'Delivery package README must separate package verification from full SDK tests.'
Assert-Contains $deliveryReadme 'calibration_report\.json' 'Delivery package README must document calibration JSON handoff.'
Assert-Contains $deliveryReadme '--calibration-json' 'Delivery package README must document calibrated CLI/daemon/C++ usage.'
Assert-Contains $deliveryReadme 'load_calibration_json' 'Delivery package README must document calibrated Python usage.'
Assert-Contains $deliveryVerify 'calibration_report\\?\.json' 'Delivery package verifier must check calibration JSON documentation.'
Assert-Contains $deliveryVerify 'turntable_scale_ppm' 'Delivery package verifier must check turntable ppm calibration support.'
Assert-Contains $deliveryVerify 'linear_scale_ppm' 'Delivery package verifier must check linear ppm calibration support.'
Assert-Contains $deliveryVerify '--calibration-json' 'Delivery package verifier must check calibrated CLI/daemon/C++ usage.'
Assert-Contains $deliveryVerify 'load_calibration_json' 'Delivery package verifier must check calibrated Python usage.'
Assert-Contains $deliveryVerify 'rtpa_motor_load_calibration_json' 'Delivery package verifier must check the calibrated C API.'

Write-Host 'RK3588 RTPA MKS CAN evidence collection static tests passed.'
