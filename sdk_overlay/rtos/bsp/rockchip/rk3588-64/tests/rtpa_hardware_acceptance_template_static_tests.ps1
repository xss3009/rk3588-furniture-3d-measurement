$ErrorActionPreference = 'Stop'

$bspRoot = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)
$docDir = Join-Path $bspRoot 'docs'
if (-not (Test-Path $docDir)) {
    $docDir = Join-Path $bspRoot 'docs'
}
$templatePath = Join-Path $docDir 'rtpa_mks_can_hardware_acceptance_record_zh.md'
$apiDocPath = Join-Path $docDir 'rtpa_mks_can_linux_interface_zh.md'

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

$template = Read-Required $templatePath 'Chinese hardware acceptance record template'
$apiDoc = Read-Required $apiDocPath 'Chinese Linux interface documentation'

Assert-Contains $template 'LubanCat 5' 'Hardware record must identify LubanCat 5.'
Assert-Contains $template 'Ubuntu 22\.04' 'Hardware record must identify the Ubuntu 22.04 image.'
Assert-Contains $template 'CPU3|CPU_l3' 'Hardware record must capture the RT-Thread CPU core.'
Assert-Contains $template '500000' 'Hardware record must start at 500 kbit/s.'
Assert-Contains $template '1000000' 'Hardware record must explicitly mark 1 Mbit/s as optional.'
Assert-Contains $template 'SERVO42D' 'Hardware record must include the turntable MKS motor.'
Assert-Contains $template 'SERVO57D' 'Hardware record must include the linear MKS motor.'
Assert-Contains $template 'pin 38' 'Hardware record must include CAN1 RX pin 38.'
Assert-Contains $template 'pin 40' 'Hardware record must include CAN1 TX pin 40.'
Assert-Contains $template 'rtpa_board_preflight\.sh' 'Hardware record must include no-motion preflight.'
Assert-Contains $template 'rtpa_mks_can_collect_evidence\.sh' 'Hardware record must include evidence collector command.'
Assert-Contains $template 'candump' 'Hardware record must include CAN bus capture.'
Assert-Contains $template 'can_error_count' 'Hardware record must require CAN error counter review.'
Assert-Contains $template 'stop all' 'Hardware record must require emergency stop evidence.'
Assert-Contains $template 'calibration_samples\.csv' 'Hardware record must require calibration sample attachment.'
Assert-Contains $template 'rtpa_calibration_report\.py' 'Hardware record must include calibration report generation.'
Assert-Contains $template 'Adversarial reviewer' 'Hardware record must include adversarial reviewer sign-off.'
Assert-Contains $template 'MUST_FIX' 'Hardware record must include must-fix issue tracking.'
Assert-Contains $template 'Final delivery decision' 'Hardware record must include final delivery decision.'
Assert-Contains $template '1M CAN bitrate does not improve positioning precision' 'Hardware record must lock the bitrate precision policy.'
Assert-Contains $template 'in_position requires last_result=OK and position error within tolerance' 'Hardware record must lock the in_position safety meaning.'
Assert-Contains $template 'CLEAR_ERROR clears software diagnostics only' 'Hardware record must say CLEAR_ERROR is not a stop or disable command.'
Assert-Contains $template 'Three consecutive MKS READ_POS feedback failures' 'Hardware record must require feedback watchdog evidence.'
Assert-Contains $template 'EMERGENCY_STOP 0xF7' 'Hardware record must require emergency-stop CAN frame evidence.'
Assert-Contains $template 'home_current_ma is limited to 3000 mA' 'Hardware record must document the homing current limit.'
Assert-Contains $template 'do not raise bitrate to hide the issue' 'Hardware record must warn against hiding CAN errors with 1 Mbit/s.'
Assert-Contains $template 'stop all result is aggregated as a valid enum' 'Hardware record must document stop-all result aggregation.'
Assert-Contains $template 'MACHINE_READABLE_SIGNOFF_BEGIN' 'Hardware record must include a machine-readable sign-off block.'
Assert-Contains $template 'MUST_FIX_CLEARED=NO' 'Hardware record sign-off block must default to not signed off.'
Assert-Contains $template 'ADVERSARIAL_REVIEWER_SIGNED=NO' 'Hardware record sign-off block must require adversarial reviewer sign-off.'
Assert-Contains $template 'FINAL_DELIVERY_DECISION=FAIL' 'Hardware record sign-off block must default to FAIL.'
Assert-Contains $template 'STOP_ALL_EVIDENCE=FAIL' 'Hardware record sign-off block must require stop-all evidence.'
Assert-Contains $template 'CALIBRATION_EVIDENCE=FAIL' 'Hardware record sign-off block must require calibration evidence.'
Assert-Contains $template 'CALIBRATION_JSON_LOADED=FAIL' 'Hardware record sign-off block must require proof that calibration JSON was loaded by Linux control.'
Assert-Contains $template 'CALIBRATION_RETEST_AFTER_JSON=FAIL' 'Hardware record sign-off block must require a fresh measurement run after loading calibration JSON.'
Assert-Contains $template 'CAN_ERROR_FRAMES=-1' 'Hardware record sign-off block must require CAN error frame evidence.'
Assert-Contains $template 'CAN_ERROR_COUNT=-1' 'Hardware record sign-off block must require CAN error counter evidence.'
Assert-Contains $template '--require-hardware-record' 'Hardware record must document the strict hardware-record acceptance flag.'
Assert-Contains $apiDoc 'rtpa_mks_can_hardware_acceptance_record_zh\.md' 'Chinese interface doc must link the hardware acceptance record template.'
Assert-Contains $apiDoc 'CALIBRATION_JSON_LOADED' 'Chinese interface doc must document calibration JSON loaded sign-off.'
Assert-Contains $apiDoc 'CALIBRATION_RETEST_AFTER_JSON' 'Chinese interface doc must document post-calibration retest sign-off.'

Write-Host 'RK3588 RTPA hardware acceptance record template static tests passed.'
