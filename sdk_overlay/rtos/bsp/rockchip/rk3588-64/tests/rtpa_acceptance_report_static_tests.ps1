$ErrorActionPreference = 'Stop'

$bspRoot = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)
if (Test-Path (Join-Path $bspRoot 'linux_tools')) {
    $toolsDir = Join-Path $bspRoot 'linux_tools'
} else {
    $toolsDir = Join-Path $bspRoot 'tools'
}
$toolPath = Join-Path $toolsDir 'rtpa_mks_can_acceptance_report.py'
$mkPath = Join-Path $toolsDir 'Makefile'
$collectorPath = Join-Path $toolsDir 'rtpa_mks_can_collect_evidence.sh'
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

function Write-Text {
    param(
        [string]$Path,
        [string]$Text
    )

    Set-Content -LiteralPath $Path -Value $Text -Encoding UTF8
}

function New-EvidenceDir {
    param(
        [string]$Name,
        [string]$ManifestResult = 'PASS',
        [string]$SmokeResult = 'PASS',
        [string]$CanResult = 'PASS',
        [bool]$MoveTest = $true,
        [bool]$Preflight = $true,
        [string]$CanJson = '',
        [bool]$WithCalibration = $false,
        [bool]$WithCalibrationJsonLoaded = $false,
        [bool]$WithHardwareRecord = $false,
        [bool]$BadHardwareRecord = $false
    )

    $dir = Join-Path $script:tmpRoot $Name
    New-Item -ItemType Directory -Force -Path $dir | Out-Null

    $moveValue = if ($MoveTest) { '1' } else { '0' }
    $preflightValue = if ($Preflight) { '1' } else { '0' }
    $calibrationLoadedValue = if ($WithCalibrationJsonLoaded) { '1' } else { '0' }
    $calibrationJsonPath = if ($WithCalibrationJsonLoaded) { "$dir/calibration_loaded.json" } else { "" }
    $daemonManifestLine = if ($Preflight) { "daemon_report=$dir/daemon_report.txt" } else { "" }
    Write-Text (Join-Path $dir 'manifest.txt') @"
result=$ManifestResult
time=2026-06-16T00:00:00+08:00
run_dir=$dir
bitrate=500000
can_monitor_iface=can0
move_test=$moveValue
preflight=$preflightValue
dry_run=1
preflight_report=$dir/preflight_report.txt
$daemonManifestLine
smoke_report=$dir/smoke_report.txt
can_report=$dir/can_report.txt
can_report_json=$dir/can_report.json
acceptance_report=$dir/acceptance_report.txt
acceptance_report_json=$dir/acceptance_report.json
calibration_report=$dir/calibration_report.txt
calibration_report_json=$dir/calibration_report.json
calibration_json=$calibrationJsonPath
calibration_json_loaded=$calibrationLoadedValue
hardware_record=$dir/hardware_acceptance_record.md
"@

    Write-Text (Join-Path $dir 'preflight_report.txt') @"
rtpa_board_preflight
No motion will be performed.
PASS: heartbeat/node_id/transport/can_error_count/last_result/last_error checks
result=PASS
"@

    Write-Text (Join-Path $dir 'daemon_report.txt') @"
PASS: motor daemon service is active: rtpa-motor-daemon.service
PASS: motor daemon socket exists: /run/rtpa-motor.sock
PASS: rtpa_motor_daemon_client.py status
result=PASS
"@
    if (-not $Preflight) {
        Remove-Item -LiteralPath (Join-Path $dir 'daemon_report.txt') -Force
    }

    Write-Text (Join-Path $dir 'smoke_report.txt') @"
RTPA MKS CAN smoke log analysis
snapshots=3
heartbeat=100..103
motor0 move_count=0->1
motor1 move_count=0->1
result=$SmokeResult
"@

    Write-Text (Join-Path $dir 'can_report.txt') @"
# RTPA MKS CAN Capture Report

- Frames: 8
- Error frames: 0
- Nodes: 1, 2
result=$CanResult
"@

    if ($CanJson -eq '') {
        $CanJson = '{"commands":{"EMERGENCY_STOP":1,"ENABLE":2,"MOVE_ABS":2,"MOVE_REL":2,"READ_POS":2},"error_frame_count":0,"errors":[],"nodes":[1,2],"read_positions":[{"node_id":1,"position_counts":4096},{"node_id":2,"position_counts":8192}],"result":"PASS","warnings":[]}'
    }
    Write-Text (Join-Path $dir 'can_report.json') $CanJson

    if ($WithCalibration) {
        Write-Text (Join-Path $dir 'calibration_report.txt') @"
# RTPA MKS CAN Calibration Report

| Axis | Samples | Max abs error | Mean abs error | Mean error | Repeatability | Scale factor |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| linear | 5 | 0.003000 mm | 0.001400 mm | -0.000600 mm | 0.001000 mm | 0.999666778 |
| turntable | 5 | 0.004000 degree | 0.002000 degree | -0.002000 degree | 0.001000 degree | 1.001001001 |
"@
        Write-Text (Join-Path $dir 'calibration_report.json') '{"axes":[{"axis":"linear","max_abs_error":0.003,"mean_abs_error":0.0014,"repeatability":0.001,"samples":5,"unit":"mm"},{"axis":"turntable","max_abs_error":0.004,"mean_abs_error":0.002,"repeatability":0.001,"samples":5,"unit":"degree"}],"input":"calibration_samples.csv"}'
    }
    if ($WithCalibrationJsonLoaded) {
        Write-Text (Join-Path $dir 'calibration_loaded.json') '{"calibration":{"linear_scale_ppm":1000667,"turntable_scale_ppm":1001335}}'
    }
    if ($WithHardwareRecord) {
        $finalDecision = if ($BadHardwareRecord) { 'FAIL' } else { 'PASS' }
        $mustFix = if ($BadHardwareRecord) { 'NO' } else { 'YES' }
        Write-Text (Join-Path $dir 'hardware_acceptance_record.md') @"
# RK3588 MKS CAN Hardware Acceptance Record

MACHINE_READABLE_SIGNOFF_BEGIN
MUST_FIX_CLEARED=$mustFix
ADVERSARIAL_REVIEWER_SIGNED=YES
FINAL_DELIVERY_DECISION=$finalDecision
STOP_ALL_EVIDENCE=PASS
CALIBRATION_EVIDENCE=PASS
CALIBRATION_JSON_LOADED=PASS
CALIBRATION_RETEST_AFTER_JSON=PASS
CAN_ERROR_FRAMES=0
CAN_ERROR_COUNT=0
MACHINE_READABLE_SIGNOFF_END
"@
    }
    return $dir
}

function Invoke-Acceptance {
    param(
        [string[]]$ToolArgs
    )

    $output = & python $toolPath @ToolArgs 2>&1
    return @{
        Code = $LASTEXITCODE
        Text = ($output -join "`n")
    }
}

$tool = Read-Required $toolPath 'RTPA MKS CAN acceptance report tool'
$mk = Read-Required $mkPath 'Linux RTPA motor tools Makefile'
$collector = Read-Required $collectorPath 'RTPA MKS CAN evidence collector'
$apiDoc = Read-Required $apiDocPath 'RTPA MKS CAN API documentation'
$checklist = Read-Required $checklistPath 'RTPA MKS CAN bring-up checklist'

Assert-Contains $tool 'manifest\.txt' 'Acceptance tool must use manifest.txt as its evidence entry point.'
Assert-Contains $tool 'preflight_report\.txt' 'Acceptance tool must inspect preflight_report.txt when present.'
Assert-Contains $tool 'preflight report PASS' 'Acceptance tool must report preflight PASS/FAIL status.'
Assert-Contains $tool 'daemon_report\.txt' 'Acceptance tool must inspect daemon_report.txt when present.'
Assert-Contains $tool 'daemon report PASS' 'Acceptance tool must report daemon PASS/FAIL status.'
Assert-Contains $tool 'preflight_requested.*daemon_report' 'Acceptance tool must require daemon report when preflight evidence is requested.'
Assert-Contains $tool 'smoke_report\.txt' 'Acceptance tool must inspect smoke_report.txt.'
Assert-Contains $tool 'can_report\.txt' 'Acceptance tool must inspect can_report.txt.'
Assert-Contains $tool 'can_report\.json' 'Acceptance tool must inspect can_report.json.'
Assert-Contains $tool 'move_test' 'Acceptance tool must honor manifest move_test mode.'
Assert-Contains $tool 'EMERGENCY_STOP' 'Acceptance tool must require emergency stop evidence in motion mode.'
Assert-Contains $tool 'MOVE_REL' 'Acceptance tool must require relative motion command evidence in motion mode.'
Assert-Contains $tool 'MOVE_ABS' 'Acceptance tool must require absolute motion command evidence in motion mode.'
Assert-Contains $tool 'read_positions' 'Acceptance tool must require decoded read-position evidence.'
Assert-Contains $tool 'calibration_report\.json' 'Acceptance tool must know how to inspect calibration_report.json.'
Assert-Contains $tool '--require-calibration' 'Acceptance tool must allow calibration evidence to be mandatory.'
Assert-Contains $tool 'calibration_json_loaded' 'Acceptance tool must inspect whether calibration JSON was loaded into the command path.'
Assert-Contains $tool 'calibration_loaded\.json' 'Acceptance tool must require the archived loaded calibration JSON.'
Assert-Contains $tool 'hardware_record' 'Acceptance tool must inspect the hardware acceptance record when requested.'
Assert-Contains $tool '--require-hardware-record' 'Acceptance tool must allow hardware record evidence to be mandatory.'
Assert-Contains $tool 'MUST_FIX_CLEARED' 'Acceptance tool must require must-fix issue closure in the hardware record.'
Assert-Contains $tool 'FINAL_DELIVERY_DECISION' 'Acceptance tool must require a final delivery decision in the hardware record.'
Assert-Contains $tool 'ADVERSARIAL_REVIEWER_SIGNED' 'Acceptance tool must require adversarial reviewer sign-off in the hardware record.'
Assert-Contains $tool 'CALIBRATION_JSON_LOADED' 'Acceptance tool must require calibration JSON loaded evidence in the hardware record.'
Assert-Contains $tool 'CALIBRATION_RETEST_AFTER_JSON' 'Acceptance tool must require fresh measurement evidence after calibration JSON loading.'
Assert-Contains $tool '--json' 'Acceptance tool must support machine-readable JSON output.'

Assert-Contains $mk 'rtpa_mks_can_acceptance_report\.py' 'Makefile must make acceptance report tool executable.'
Assert-Contains $collector 'rtpa_mks_can_acceptance_report\.py' 'Evidence collector must run the acceptance report tool.'
Assert-Contains $collector 'preflight_report\.txt' 'Evidence collector must include preflight report in acceptance inputs.'
Assert-Contains $collector 'daemon_report\.txt' 'Evidence collector must include daemon report in acceptance inputs.'
Assert-Contains $apiDoc 'rtpa_mks_can_acceptance_report\.py' 'API documentation must mention the acceptance report tool.'
Assert-Contains $checklist 'rtpa_mks_can_acceptance_report\.py' 'Bring-up checklist must mention the acceptance report tool.'

$tmpRoot = Join-Path ([System.IO.Path]::GetTempPath()) ('rtpa_acceptance_static_' + [System.Guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Force -Path $tmpRoot | Out-Null

try {
    $goodDir = New-EvidenceDir 'good'
    $good = Invoke-Acceptance -ToolArgs @($goodDir)
    if ($good.Code -ne 0) {
        throw "Good evidence should pass acceptance. Output: $($good.Text)"
    }
    Assert-Contains $good.Text 'result=PASS' 'Good evidence must print result=PASS.'
    Assert-Contains $good.Text 'preflight report PASS' 'Good evidence must include preflight report PASS check.'
    Assert-Contains $good.Text 'daemon report PASS' 'Good evidence must include daemon report PASS check.'
    Assert-Contains $good.Text 'Team Acceptance Summary' 'Acceptance report must print a team summary heading.'

    $goodJson = Invoke-Acceptance -ToolArgs @('--json', $goodDir)
    if ($goodJson.Code -ne 0) {
        throw "Good evidence JSON mode should pass. Output: $($goodJson.Text)"
    }
    $json = $goodJson.Text | ConvertFrom-Json
    if ($json.result -ne 'PASS') {
        throw "Good evidence JSON result should be PASS, got $($json.result)."
    }
    if ($json.checks.Count -lt 6) {
        throw "Acceptance JSON should contain detailed checks."
    }

    $noPreflightDir = New-EvidenceDir 'no_preflight' -Preflight $false
    $noPreflight = Invoke-Acceptance -ToolArgs @($noPreflightDir)
    if ($noPreflight.Code -ne 0) {
        throw "No-preflight evidence should not require daemon_report.txt. Output: $($noPreflight.Text)"
    }

    $missingCalibration = Invoke-Acceptance -ToolArgs @('--require-calibration', $goodDir)
    if ($missingCalibration.Code -eq 0) {
        throw 'Acceptance must fail with --require-calibration when calibration evidence is missing.'
    }
    Assert-Contains $missingCalibration.Text 'calibration' 'Acceptance report must explain missing calibration evidence.'

    $calibrationDir = New-EvidenceDir 'with_calibration' -WithCalibration $true
    $calibrationResult = Invoke-Acceptance -ToolArgs @('--require-calibration', $calibrationDir)
    if ($calibrationResult.Code -eq 0) {
        throw 'Evidence with calibration report but no loaded JSON proof must fail --require-calibration.'
    }
    Assert-Contains $calibrationResult.Text 'calibration_json_loaded|calibration_loaded\.json' 'Acceptance report must explain missing calibration JSON load evidence.'

    $calibratedRetestDir = New-EvidenceDir 'with_calibrated_retest' -WithCalibration $true -WithCalibrationJsonLoaded $true
    $calibratedRetestResult = Invoke-Acceptance -ToolArgs @('--require-calibration', $calibratedRetestDir)
    if ($calibratedRetestResult.Code -ne 0) {
        throw "Evidence with calibration report and loaded JSON proof should pass --require-calibration. Output: $($calibratedRetestResult.Text)"
    }
    Assert-Contains $calibratedRetestResult.Text 'calibration JSON loaded by command path' 'Acceptance report must show calibration JSON load proof.'
    Assert-Contains $calibratedRetestResult.Text 'calibration axes present' 'Acceptance report must show calibration axis coverage.'

    $missingHardwareRecord = Invoke-Acceptance -ToolArgs @('--require-hardware-record', $goodDir)
    if ($missingHardwareRecord.Code -eq 0) {
        throw 'Acceptance must fail with --require-hardware-record when the hardware record is missing.'
    }
    Assert-Contains $missingHardwareRecord.Text 'hardware acceptance record is missing' 'Acceptance report must explain missing hardware acceptance record evidence.'

    $hardwareRecordDir = New-EvidenceDir 'with_hardware_record' -WithCalibration $true -WithCalibrationJsonLoaded $true -WithHardwareRecord $true
    $hardwareRecordResult = Invoke-Acceptance -ToolArgs @('--require-calibration', '--require-hardware-record', $hardwareRecordDir)
    if ($hardwareRecordResult.Code -ne 0) {
        throw "Evidence with hardware record should pass --require-hardware-record. Output: $($hardwareRecordResult.Text)"
    }
    Assert-Contains $hardwareRecordResult.Text 'hardware MUST_FIX cleared' 'Acceptance report must show must-fix closure.'
    Assert-Contains $hardwareRecordResult.Text 'hardware final decision PASS' 'Acceptance report must show final delivery decision.'
    Assert-Contains $hardwareRecordResult.Text 'hardware adversarial reviewer signed' 'Acceptance report must show adversarial reviewer sign-off.'
    Assert-Contains $hardwareRecordResult.Text 'hardware CALIBRATION_JSON_LOADED' 'Acceptance report must show calibration JSON loaded evidence.'
    Assert-Contains $hardwareRecordResult.Text 'hardware CALIBRATION_RETEST_AFTER_JSON' 'Acceptance report must show post-calibration retest evidence.'

    $badHardwareRecordDir = New-EvidenceDir 'bad_hardware_record' -WithCalibration $true -WithCalibrationJsonLoaded $true -WithHardwareRecord $true -BadHardwareRecord $true
    $badHardwareRecordResult = Invoke-Acceptance -ToolArgs @('--require-calibration', '--require-hardware-record', $badHardwareRecordDir)
    if ($badHardwareRecordResult.Code -eq 0) {
        throw 'Acceptance must fail when the hardware record has uncleared must-fix items or FAIL decision.'
    }
    Assert-Contains $badHardwareRecordResult.Text 'MUST_FIX_CLEARED|FINAL_DELIVERY_DECISION' 'Acceptance report must explain failed hardware record sign-off.'

    $badManifest = New-EvidenceDir 'bad_manifest' -ManifestResult 'FAIL'
    $badManifestResult = Invoke-Acceptance -ToolArgs @($badManifest)
    if ($badManifestResult.Code -eq 0) {
        throw 'Manifest FAIL evidence must fail acceptance.'
    }
    Assert-Contains $badManifestResult.Text 'manifest result is FAIL' 'Acceptance report must explain manifest failure.'

    $badPreflight = New-EvidenceDir 'bad_preflight'
    Write-Text (Join-Path $badPreflight 'preflight_report.txt') @"
rtpa_board_preflight
FAIL: motor daemon service is not active: rtpa-motor-daemon.service
result=FAIL
"@
    $badPreflightResult = Invoke-Acceptance -ToolArgs @($badPreflight)
    if ($badPreflightResult.Code -eq 0) {
        throw 'Evidence with failing preflight must fail acceptance.'
    }
    Assert-Contains $badPreflightResult.Text 'preflight report is not PASS' 'Acceptance report must explain failing preflight evidence.'

    $badDaemon = New-EvidenceDir 'bad_daemon'
    Write-Text (Join-Path $badDaemon 'daemon_report.txt') @"
FAIL: motor daemon service is not active: rtpa-motor-daemon.service
result=FAIL
"@
    $badDaemonResult = Invoke-Acceptance -ToolArgs @($badDaemon)
    if ($badDaemonResult.Code -eq 0) {
        throw 'Evidence with failing daemon report must fail acceptance.'
    }
    Assert-Contains $badDaemonResult.Text 'daemon report is not PASS' 'Acceptance report must explain failing daemon evidence.'

    $missingDaemon = New-EvidenceDir 'missing_daemon'
    Remove-Item -LiteralPath (Join-Path $missingDaemon 'daemon_report.txt') -Force
    $missingDaemonResult = Invoke-Acceptance -ToolArgs @($missingDaemon)
    if ($missingDaemonResult.Code -eq 0) {
        throw 'Preflight evidence missing daemon_report.txt must fail acceptance.'
    }
    Assert-Contains $missingDaemonResult.Text 'daemon_report\.txt is missing' 'Acceptance report must explain missing daemon report evidence.'

    $badCanJson = '{"commands":{"ENABLE":2,"READ_POS":2},"error_frame_count":0,"errors":[],"nodes":[1,2],"read_positions":[{"node_id":1,"position_counts":4096}],"result":"PASS","warnings":[]}'
    $badMotion = New-EvidenceDir 'bad_motion' -CanJson $badCanJson
    $badMotionResult = Invoke-Acceptance -ToolArgs @($badMotion)
    if ($badMotionResult.Code -eq 0) {
        throw 'Motion evidence without move/stop/read-pos coverage must fail acceptance.'
    }
    Assert-Contains $badMotionResult.Text 'expected MOVE_REL|expected MOVE_ABS|emergency stop evidence missing|missing read position evidence' 'Acceptance report must explain missing motion evidence.'

    $badNodeJson = '{"commands":{"EMERGENCY_STOP":1,"ENABLE":2,"MOVE_ABS":2,"MOVE_REL":2,"READ_POS":2},"error_frame_count":0,"errors":[],"nodes":[1],"read_positions":[{"node_id":1,"position_counts":4096}],"result":"PASS","warnings":[]}'
    $badNode = New-EvidenceDir 'bad_node' -CanJson $badNodeJson
    $badNodeResult = Invoke-Acceptance -ToolArgs @($badNode)
    if ($badNodeResult.Code -eq 0) {
        throw 'Evidence missing node 2 must fail acceptance.'
    }
    Assert-Contains $badNodeResult.Text 'missing expected node' 'Acceptance report must explain missing node coverage.'
}
finally {
    Remove-Item -LiteralPath $tmpRoot -Recurse -Force -ErrorAction SilentlyContinue
}

Write-Host 'RK3588 RTPA MKS CAN acceptance report static tests passed.'
