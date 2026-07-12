$ErrorActionPreference = 'Stop'

$bspRoot = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)
$toolsDir = Join-Path $bspRoot 'tools'
$toolPath = Join-Path $toolsDir 'rtpa_can_capture_report.py'
$fixturePath = Join-Path $toolsDir 'testdata/rtpa_can_capture_good.txt'
$badFixturePath = Join-Path $toolsDir 'testdata/rtpa_can_capture_bad_error.txt'
$noMotionFixturePath = Join-Path $toolsDir 'testdata/rtpa_can_capture_no_motion.txt'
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

$tool = Read-Required $toolPath 'RTPA CAN capture report tool'
$fixture = Read-Required $fixturePath 'RTPA good CAN capture fixture'
$badFixture = Read-Required $badFixturePath 'RTPA bad CAN capture fixture'
$noMotionFixture = Read-Required $noMotionFixturePath 'RTPA no-motion CAN capture fixture'
$mk = Read-Required $mkPath 'Linux RTPA motor tools Makefile'
$apiDoc = Read-Required $apiDocPath 'RTPA MKS CAN API documentation'
$checklist = Read-Required $checklistPath 'RTPA MKS CAN bring-up checklist'

Assert-Contains $tool 'candump' 'CAN capture tool must parse candump-style logs.'
Assert-Contains $tool 'node_id' 'CAN capture tool must summarize node IDs.'
Assert-Contains $tool '0x31' 'CAN capture tool must recognize MKS read-position command.'
Assert-Contains $tool '0xF3' 'CAN capture tool must recognize MKS enable command.'
Assert-Contains $tool '0xF4' 'CAN capture tool must recognize MKS relative move command.'
Assert-Contains $tool '0xF5' 'CAN capture tool must recognize MKS absolute move command.'
Assert-Contains $tool '0xF7' 'CAN capture tool must recognize MKS emergency stop command.'
Assert-Contains $tool '0x91' 'CAN capture tool must recognize MKS home command.'
Assert-Contains $tool '0x92' 'CAN capture tool must recognize MKS set-zero command.'
Assert-Contains $tool 'checksum' 'CAN capture tool must verify MKS checksum.'
Assert-Contains $tool 'get_i48' 'CAN capture tool must decode signed 48-bit READ_POS positions.'
Assert-Contains $tool 'read_positions' 'CAN capture report must include decoded READ_POS positions.'
Assert-Contains $tool 'error_frame' 'CAN capture tool must reject CAN error frames.'
Assert-Contains $tool 'json' 'CAN capture tool must provide JSON output.'
Assert-Contains $tool 'markdown' 'CAN capture tool must provide Markdown output.'
Assert-Contains $tool '--require-motion' 'CAN capture tool must provide a motion-acceptance mode.'
Assert-Contains $tool 'require_motion' 'CAN capture reports must record whether motion frames were required.'

Assert-Contains $fixture 'can1\s+001' 'Good fixture must include node 1 frames.'
Assert-Contains $fixture 'can1\s+002' 'Good fixture must include node 2 frames.'
Assert-Contains $fixture 'F4' 'Good fixture must include a relative move frame.'
Assert-Contains $fixture 'F5' 'Good fixture must include an absolute move frame.'
Assert-Contains $fixture 'F7' 'Good fixture must include an emergency stop frame.'
Assert-Contains $badFixture 'ERRORFRAME' 'Bad fixture must include a CAN error frame.'
Assert-Contains $noMotionFixture 'F3' 'No-motion fixture must include enable frames.'
Assert-Contains $noMotionFixture '31' 'No-motion fixture must include read-position frames.'

$noMotionPass = & python $toolPath $noMotionFixturePath 2>&1
if ($LASTEXITCODE -ne 0) {
    throw "No-motion fixture should pass without --require-motion. Output: $noMotionPass"
}

$noMotionFail = & python $toolPath --require-motion $noMotionFixturePath 2>&1
if ($LASTEXITCODE -eq 0) {
    throw "No-motion fixture must fail with --require-motion."
}
Assert-Contains ($noMotionFail -join "`n") 'MOVE_REL|MOVE_ABS|EMERGENCY_STOP' 'Motion-required analysis must fail when motion/stop frames are missing.'

$jsonReport = & python $toolPath --json $fixturePath | ConvertFrom-Json
if ($jsonReport.result -ne 'PASS') {
    throw "CAN capture JSON report must include result=PASS, got $($jsonReport.result)."
}
if ($jsonReport.read_positions.Count -lt 2) {
    throw 'CAN capture JSON report must include decoded READ_POS positions.'
}
if ($jsonReport.read_positions[0].position_counts -ne 4096) {
    throw "First decoded READ_POS position should be 4096 counts, got $($jsonReport.read_positions[0].position_counts)."
}
$readPositionNodes = @($jsonReport.read_positions | ForEach-Object { [int]$_.node_id })
if (-not ($readPositionNodes -contains 1) -or -not ($readPositionNodes -contains 2)) {
    throw 'CAN capture JSON report must include READ_POS decode coverage for node 1 and node 2.'
}

Assert-Contains $mk 'rtpa_can_capture_report\.py' 'Makefile must make CAN capture report tool executable.'
Assert-Contains $apiDoc 'rtpa_can_capture_report\.py' 'API documentation must describe CAN capture report tool.'
Assert-Contains $checklist 'rtpa_can_capture_report\.py' 'Bring-up checklist must include CAN capture report tool.'

Write-Host 'RK3588 RTPA CAN capture report static tests passed.'
