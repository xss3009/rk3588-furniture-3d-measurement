$ErrorActionPreference = 'Stop'

$bspRoot = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)
$toolsDir = Join-Path $bspRoot 'tools'
$toolPath = Join-Path $toolsDir 'rtpa_calibration_report.py'
$fixturePath = Join-Path $toolsDir 'testdata/rtpa_calibration_sample.csv'
$headerPath = Join-Path $toolsDir 'rtpa_motor.h'
$cApiPath = Join-Path $toolsDir 'rtpa_motor.c'
$mkPath = Join-Path $toolsDir 'Makefile'
$apiDocPath = Join-Path $bspRoot 'docs/rtpa_mks_can_motor_api.md'
$checklistPath = Join-Path $bspRoot 'docs/rtpa_mks_can_bringup_checklist.md'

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

$tool = Read-Required $toolPath 'RTPA calibration report tool'
$fixture = Read-Required $fixturePath 'RTPA calibration sample CSV'
$header = Read-Required $headerPath 'RTPA motor C API header'
$cApi = Read-Required $cApiPath 'RTPA motor C API implementation'
$mk = Read-Required $mkPath 'Linux RTPA motor tools Makefile'
$apiDoc = Read-Required $apiDocPath 'RTPA MKS CAN API documentation'
$checklist = Read-Required $checklistPath 'RTPA MKS CAN bring-up checklist'

Assert-Contains $tool 'csv' 'Calibration tool must parse CSV measurement records.'
Assert-Contains $tool 'axis' 'Calibration tool must group records by axis.'
Assert-Contains $tool 'expected' 'Calibration tool must use expected position columns.'
Assert-Contains $tool 'measured' 'Calibration tool must use measured position columns.'
Assert-Contains $tool 'max_abs_error' 'Calibration tool must report max absolute error.'
Assert-Contains $tool 'mean_abs_error' 'Calibration tool must report mean absolute error.'
Assert-Contains $tool 'repeatability' 'Calibration tool must report repeatability range.'
Assert-Contains $tool 'scale_factor' 'Calibration tool must recommend a scale factor.'
Assert-Contains $tool 'scale_ppm' 'Calibration JSON must export integer ppm factors for production APIs.'
Assert-Contains $tool 'json' 'Calibration tool must provide JSON output for automated records.'
Assert-Contains $tool 'markdown' 'Calibration tool must provide Markdown output for team sign-off.'
Assert-Contains $tool 'argparse' 'Calibration tool must provide a normal CLI.'

Assert-Contains $fixture 'axis,command,expected,measured' 'Calibration fixture must document required CSV columns.'
Assert-Contains $fixture 'turntable' 'Calibration fixture must include turntable samples.'
Assert-Contains $fixture 'linear' 'Calibration fixture must include linear samples.'

Assert-Contains $header 'struct rtpa_motor_calibration' 'C API must expose a calibration config struct.'
Assert-Contains $header 'turntable_scale_ppm' 'C API calibration must include turntable scale ppm.'
Assert-Contains $header 'linear_scale_ppm' 'C API calibration must include linear scale ppm.'
Assert-Contains $header 'rtpa_motor_set_calibration' 'C API must expose rtpa_motor_set_calibration().'
Assert-Contains $header 'rtpa_motor_load_calibration_json' 'C API must expose rtpa_motor_load_calibration_json().'
Assert-Contains $cApi 'apply_calibration' 'C API must apply calibration before sending physical-unit commands.'
Assert-Contains $cApi 'RTPA_MOTOR_SCALE_PPM_DEFAULT' 'C API must use 1000000 ppm as the no-correction default.'
Assert-Contains $cApi 'int64_t' 'C API calibration math must use int64_t intermediate values.'

Assert-Contains $mk 'rtpa_calibration_report\.py' 'Makefile must make the calibration report tool executable.'
Assert-Contains $apiDoc 'rtpa_calibration_report\.py' 'API documentation must describe the calibration report tool.'
Assert-Contains $apiDoc 'rtpa_motor_load_calibration_json' 'API documentation must describe loading calibration JSON into the control API.'
Assert-Contains $checklist 'rtpa_calibration_report\.py' 'Bring-up checklist must include the calibration report tool.'
Assert-Contains $checklist 'calibration_report\.json' 'Bring-up checklist must require preserving the calibration JSON used by Linux control.'

Write-Host 'RK3588 RTPA calibration report static tests passed.'
