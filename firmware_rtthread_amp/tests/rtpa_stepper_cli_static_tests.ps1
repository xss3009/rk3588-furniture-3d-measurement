$ErrorActionPreference = 'Stop'

$bspRoot = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)
if (Test-Path (Join-Path $bspRoot 'linux_tools')) {
    $toolsDir = Join-Path $bspRoot 'linux_tools'
} else {
    $toolsDir = Join-Path $bspRoot 'tools'
}
$cliPath = Join-Path $toolsDir 'rtpa_stepper_cli.c'
$apiPath = Join-Path $toolsDir 'rtpa_motor.c'
$apiHeaderPath = Join-Path $toolsDir 'rtpa_motor.h'
$smokePath = Join-Path $toolsDir 'rtpa_mks_can_smoke_test.sh'
$analyzerPath = Join-Path $toolsDir 'rtpa_mks_can_analyze_log.py'
$fixturePath = Join-Path $toolsDir 'testdata/rtpa_mks_can_smoke_good.txt'
$badFixturePath = Join-Path $toolsDir 'testdata/rtpa_mks_can_smoke_bad_can_error.txt'
$badTransportFixturePath = Join-Path $toolsDir 'testdata/rtpa_mks_can_smoke_bad_transport.txt'
$motionFixturePath = Join-Path $toolsDir 'testdata/rtpa_mks_can_smoke_motion_good.txt'
$badNoMotionFixturePath = Join-Path $toolsDir 'testdata/rtpa_mks_can_smoke_bad_no_motion.txt'
$mkPath = Join-Path $toolsDir 'Makefile'
if (Test-Path (Join-Path $bspRoot 'rtthread/rtpa_abi.h')) {
    $abiPath = Join-Path $bspRoot 'rtthread/rtpa_abi.h'
} else {
    $abiPath = Join-Path $bspRoot 'applications/rtpa_abi.h'
}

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

$cli = Read-Required $cliPath 'Linux RTPA MKS CAN motor CLI'
$api = Read-Required $apiPath 'Linux RTPA motor C API implementation'
$apiHeader = Read-Required $apiHeaderPath 'Linux RTPA motor C API header'
$smoke = Read-Required $smokePath 'Linux RTPA MKS CAN smoke test script'
$analyzer = Read-Required $analyzerPath 'Linux RTPA MKS CAN smoke log analyzer'
$fixture = Read-Required $fixturePath 'Linux RTPA MKS CAN smoke test fixture log'
$badFixture = Read-Required $badFixturePath 'Linux RTPA MKS CAN bad smoke test fixture log'
$badTransportFixture = Read-Required $badTransportFixturePath 'Linux RTPA MKS CAN bad transport fixture log'
$motionFixture = Read-Required $motionFixturePath 'Linux RTPA MKS CAN motion smoke test fixture log'
$badNoMotionFixture = Read-Required $badNoMotionFixturePath 'Linux RTPA MKS CAN no-motion bad fixture log'
$mk = Read-Required $mkPath 'Linux RTPA motor tools Makefile'
$abi = Read-Required $abiPath 'RTPA shared-memory ABI'

Assert-Contains $apiHeader '#include "\.\./applications/rtpa_abi\.h"' 'C API must share the RT-side fixed-width ABI header.'
Assert-Contains $api '"/dev/mem"' 'C API must map physical shared memory through /dev/mem.'
Assert-Contains $api 'mmap\(' 'C API must use mmap for the RTPA shared-memory window.'
Assert-Contains $api 'RTPA_SHM_DEFAULT_BASE' 'C API must default to the planned shared-memory base.'
Assert-Contains $api 'RTPA_STEPPER_OFFSET' 'C API must access the stepper block at the planned ABI offset.'
Assert-Contains $api '__sync_synchronize\(\)' 'C API must use a compiler/hardware barrier around shared-memory command writes.'
Assert-Contains $api 'wait_ack' 'C API must wait for seq/ack completion.'
Assert-Contains $api 'block->cmd.seq = seq' 'C API must publish seq after writing command payload.'
Assert-Contains $api 'block->cmd.ack' 'C API must read ack from RT-Thread.'
Assert-Contains $api 'RTPA_STEPPER_CMD_FLAG_USE_COUNTS' 'C API must set an explicit raw-count flag so count target 0 is valid.'
Assert-Contains $api 'rtpa_motor_set_can_bitrate' 'C API must expose CAN bitrate selection.'
Assert-Contains $api '500000U' 'C API must default to 500 kbit/s.'
Assert-Contains $api '1000000U' 'C API must allow 1 Mbit/s as an optional low-latency mode.'

Assert-Contains $apiHeader 'rtpa_motor_move_rel_angle_mdeg' 'C API must provide relative turntable angle moves in millidegrees.'
Assert-Contains $apiHeader 'rtpa_motor_move_abs_angle_mdeg' 'C API must provide absolute turntable angle moves in millidegrees.'
Assert-Contains $apiHeader 'rtpa_motor_move_rel_linear_um' 'C API must provide relative linear moves in micrometers.'
Assert-Contains $apiHeader 'rtpa_motor_move_abs_linear_um' 'C API must provide absolute linear moves in micrometers.'
Assert-Contains $apiHeader 'rtpa_motor_move_rel_counts' 'C API must keep a raw-count escape hatch.'
Assert-Contains $apiHeader 'rtpa_motor_home' 'C API must provide homing.'
Assert-Contains $api 'int\s+rtpa_motor_home\([\s\S]{0,900}send_cmd\(ctx,\s*&req\)[\s\S]{0,300}wait_stepper_motion_complete\(ctx,\s*motor,\s*req\.timeout_ms\)' 'Synchronous HOME must wait for physical completion after the command ACK.'
Assert-Contains $apiHeader 'rtpa_motor_set_zero' 'C API must provide set-zero.'
Assert-Contains $apiHeader 'rtpa_motor_read_pos' 'C API must provide read-position.'
Assert-Contains $apiHeader 'rtpa_motor_clear_error_axis' 'C API must provide per-axis clear-error.'
Assert-Contains $api 'rtpa_motor_clear_error_axis' 'C API implementation must expose per-axis clear-error.'
Assert-Contains $api 'RTPA_STEPPER_MOTOR_ALL' 'C API clear-error without an axis must explicitly request all motors.'

Assert-Contains $cli '--bitrate <500000\|1000000>' 'CLI must expose --bitrate as a per-command option.'
Assert-NotContains $cli 'strcmp\(cmd, "bitrate"\)' 'CLI must not keep a one-shot bitrate command that loses state after process exit.'
Assert-Contains $cli 'move-rel turntable --mdeg' 'CLI must support turntable relative angle moves.'
Assert-Contains $cli 'move-abs turntable --mdeg' 'CLI must support turntable absolute angle moves.'
Assert-Contains $cli 'move-rel linear --um' 'CLI must support linear relative micrometer moves.'
Assert-Contains $cli 'move-abs linear --um' 'CLI must support linear absolute micrometer moves.'
Assert-Contains $cli '--counts <value>' 'CLI must support raw encoder-count moves.'
Assert-Contains $cli 'home <motor>' 'CLI must support homing.'
Assert-Contains $cli 'set-zero <motor>' 'CLI must support set-zero.'
Assert-Contains $cli 'read-pos <motor>' 'CLI must support read-position.'
Assert-Contains $cli 'status \[--json\]' 'CLI must support text and JSON status output.'
Assert-Contains $cli 'can_bitrate' 'CLI status must expose the active CAN bitrate reported by RT-Thread.'
Assert-Contains $cli 'actual_mdeg' 'CLI status must expose turntable actual angle in millidegrees.'
Assert-Contains $cli 'actual_linear_um' 'CLI status must expose linear actual position in micrometers.'
Assert-Contains $cli 'can_error_count' 'CLI status must expose CAN/protocol error count.'
Assert-NotContains $cli 'pulse_per_degree' 'CLI output must not present old PWM pulse/degree as the primary control model.'
Assert-NotContains $cli 'frequency_hz' 'CLI output must not present old PWM frequency as the primary control model.'

Assert-Contains $mk 'librtpa_motor\.a' 'Makefile must build the static C API library.'
Assert-Contains $mk 'librtpa_motor\.so' 'Makefile must build the shared C API library for Python ctypes and other languages.'
Assert-Contains $mk 'rtpa_stepper_cli' 'Makefile must build rtpa_stepper_cli.'
Assert-Contains $mk 'chmod \+x \$\(SMOKE_TEST\)' 'Makefile must make the board smoke test executable.'
Assert-Contains $mk 'chmod \+x \$\(LOG_ANALYZER\)' 'Makefile must make the smoke log analyzer executable.'
Assert-Contains $mk 'CC \?=' 'Makefile must allow target cross compiler override.'

Assert-Contains $smoke 'Default mode is no-motion' 'Smoke test must default to a no-motion first-power-on mode.'
Assert-Contains $smoke '--move-test' 'Smoke test must require an explicit flag for motion.'
Assert-Contains $smoke '--calibration-json <path>' 'Smoke test must expose calibration JSON loading for post-calibration retest.'
Assert-Contains $smoke 'calibration_json_loaded=1' 'Smoke test must log when calibration JSON was loaded.'
Assert-Contains $smoke '--calibration-json "\$CALIBRATION_JSON"' 'Smoke test must pass calibration JSON to rtpa_stepper_cli.'
Assert-Contains $smoke 'id -u' 'Smoke test must check root because /dev/mem is used.'
Assert-Contains $smoke 'status --json' 'Smoke test must collect JSON status.'
Assert-Contains $smoke 'clear-error' 'Smoke test must clear errors before checks.'
Assert-Contains $smoke 'read-pos turntable' 'Smoke test must read turntable position.'
Assert-Contains $smoke 'read-pos linear' 'Smoke test must read linear position.'
Assert-Contains $smoke 'move-rel turntable --mdeg' 'Smoke test must include a tiny turntable move only in motion mode.'
Assert-Contains $smoke 'move-rel linear --um' 'Smoke test must include a tiny linear move only in motion mode.'
Assert-Contains $smoke '500000' 'Smoke test must default to 500 kbit/s.'
Assert-Contains $smoke '1000000' 'Smoke test must allow 1 Mbit/s only as an explicit option.'
Assert-Contains $smoke 'rtpa_mks_can_analyze_log\.py' 'Smoke test must tell the operator how to analyze the saved log.'

Assert-Contains $analyzer 'heartbeat' 'Log analyzer must inspect RT heartbeat.'
Assert-Contains $analyzer 'can_error_count' 'Log analyzer must inspect CAN error counters.'
Assert-Contains $analyzer 'last_result' 'Log analyzer must inspect command result fields.'
Assert-Contains $analyzer 'node_id' 'Log analyzer must verify expected MKS node IDs.'
Assert-Contains $analyzer 'EXPECTED_TRANSPORT' 'Log analyzer must verify the CAN transport value.'
Assert-Contains $analyzer 'move_count' 'Log analyzer must summarize motion command counters.'
Assert-Contains $analyzer '--require-motion' 'Log analyzer must provide a motion-acceptance mode.'
Assert-Contains $analyzer 'first_move_counts' 'Log analyzer must compare initial and final move counters.'
Assert-Contains $analyzer 'did not increase for motion acceptance' 'Log analyzer must fail motion acceptance if move_count does not increase.'
Assert-Contains $analyzer 'argparse' 'Log analyzer must provide a normal CLI.'
Assert-Contains $fixture '"heartbeat":' 'Fixture must include JSON status snapshots.'
Assert-Contains $fixture '"node_id":1' 'Fixture must include turntable MKS node ID 1.'
Assert-Contains $fixture '"node_id":2' 'Fixture must include linear MKS node ID 2.'
Assert-Contains $fixture '"transport":1' 'Fixture must include CAN transport value 1.'
Assert-Contains $badFixture '"can_error_count":3' 'Bad fixture must prove analyzer catches CAN error increments.'
Assert-Contains $badFixture '"heartbeat":200' 'Bad fixture must prove analyzer catches a stuck heartbeat.'
Assert-Contains $badFixture '"transport":1' 'Bad fixture must also use CAN transport value 1.'
Assert-Contains $badTransportFixture '"transport":2' 'Bad transport fixture must prove analyzer catches non-CAN transport.'
Assert-Contains $motionFixture 'move_test=1' 'Motion fixture must represent a move-test smoke run.'
Assert-Contains $motionFixture '"move_count":2' 'Motion fixture must include relative and absolute move counters.'
Assert-Contains $motionFixture 'move-abs turntable --mdeg 0' 'Motion fixture must include a turntable absolute move.'
Assert-Contains $motionFixture 'move-abs linear --um 0' 'Motion fixture must include a linear absolute move.'
Assert-Contains $badNoMotionFixture 'move_test=1' 'Bad no-motion fixture must represent a move-test smoke run.'
Assert-Contains $badNoMotionFixture '"move_count":0' 'Bad no-motion fixture must keep move counters unchanged.'

$motionPass = & python $analyzerPath --require-motion $motionFixturePath 2>&1
if ($LASTEXITCODE -ne 0) {
    throw "Motion fixture should pass --require-motion. Output: $motionPass"
}

$noMotionFail = & python $analyzerPath --require-motion $badNoMotionFixturePath 2>&1
if ($LASTEXITCODE -eq 0) {
    throw "No-motion smoke fixture must fail --require-motion."
}
Assert-Contains ($noMotionFail -join "`n") 'move_count did not increase' 'Motion-required smoke analysis must fail when move counters do not increase.'

Assert-Contains $abi '#define RTPA_STEPPER_OFFSET\s+\(0x0500U\)' 'ABI must keep RK3588 stepper block at offset 0x0500.'
Assert-Contains $abi 'RTPA_STEPPER_TRANSPORT_CAN' 'ABI must expose CAN as the closed-loop motor transport.'
Assert-Contains $abi 'RTPA_STEPPER_CMD_MOVE_ABS' 'ABI must support absolute moves.'
Assert-Contains $abi 'RTPA_STEPPER_CMD_HOME' 'ABI must support homing.'
Assert-Contains $abi 'RTPA_STEPPER_CMD_SET_ZERO' 'ABI must support set-zero.'
Assert-Contains $abi 'RTPA_STEPPER_CMD_READ_POS' 'ABI must support read-position.'
Assert-Contains $abi 'volatile\s+uint32_t\s+can_bitrate' 'ABI must include selectable CAN bitrate.'
Assert-Contains $abi 'volatile\s+int32_t\s+actual_mdeg' 'ABI must report turntable angle in millidegrees.'
Assert-Contains $abi 'volatile\s+int32_t\s+actual_linear_um' 'ABI must report linear position in micrometers.'

Write-Host 'RK3588 RTPA Linux MKS CAN motor CLI/API static tests passed.'
