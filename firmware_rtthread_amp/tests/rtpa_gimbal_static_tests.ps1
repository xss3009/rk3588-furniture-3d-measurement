$ErrorActionPreference = 'Stop'

. (Join-Path $PSScriptRoot 'rtpa_test_paths.ps1')
$bspDir = Resolve-RtpaBspRoot -StartPath $PSScriptRoot
$appDir = Join-Path $bspDir 'applications'
$boardCommonDir = Join-Path $bspDir 'board\common'
$testsDir = Join-Path $bspDir 'tests'

$abiPath = Join-Path $appDir 'rtpa_abi.h'
$shmPath = Join-Path $appDir 'rtpa_shm.c'
$appPath = Join-Path $appDir 'rtpa_app.c'
$mainPath = Join-Path $appDir 'main.c'
$sconPath = Join-Path $appDir 'SConscript'
$gimbalPath = Join-Path $appDir 'rtpa_gimbal.c'
$gimbalHeaderPath = Join-Path $appDir 'rtpa_gimbal.h'
$motionPath = Join-Path $appDir 'rtpa_motion.c'
$fsusPath = Join-Path $appDir 'rtpa_fsus_servo.c'
$fsusHeaderPath = Join-Path $appDir 'rtpa_fsus_servo.h'
$boardBasePath = Join-Path $boardCommonDir 'board_base.c'
$iomuxBasePath = Join-Path $boardCommonDir 'iomux_base.c'
$iomuxHeaderPath = Join-Path $boardCommonDir 'iomux_base.h'
$configPath = Join-Path $bspDir 'rtconfig.h'
$defconfigPath = Join-Path $bspDir 'board\rk3588_evb1\defconfig'

function Read-Required {
    param([string]$Path, [string]$Description)
    if (-not (Test-Path $Path)) {
        throw "Missing $Description`: $Path"
    }
    return Get-Content $Path -Raw
}

function Assert-Contains {
    param([string]$Text, [string]$Pattern, [string]$Message)
    if ($Text -notmatch $Pattern) {
        throw $Message
    }
}

function Assert-NotContains {
    param([string]$Text, [string]$Pattern, [string]$Message)
    if ($Text -match $Pattern) {
        throw $Message
    }
}

function Get-TextBetween {
    param([string]$Text, [string]$StartPattern, [string]$EndPattern, [string]$Name)
    $startMatch = [regex]::Match($Text, $StartPattern)
    if (-not $startMatch.Success) {
        throw "$Name start marker is missing."
    }

    $endMatch = [regex]::Match($Text.Substring($startMatch.Index + $startMatch.Length), $EndPattern)
    if (-not $endMatch.Success) {
        throw "$Name end marker is missing."
    }

    $length = $startMatch.Length + $endMatch.Index
    return $Text.Substring($startMatch.Index, $length)
}

function Get-GimbalWorkGuardOutcome {
    param(
        [ValidateSet('Pan', 'Tilt')][string]$Axis,
        [int64]$TargetMdeg,
        [int64]$PeerMdeg = 0,
        [int64]$PanActualMdeg = 0
    )

    if (($Axis -eq 'Pan') -and (($TargetMdeg -lt -78000) -or ($TargetMdeg -gt 78000))) {
        return [pscustomobject]@{ Result = 'BAD_PARAM'; TargetMdeg = $null }
    }
    if (($Axis -eq 'Tilt') -and (($TargetMdeg -lt -53000) -or ($TargetMdeg -gt 83000))) {
        return [pscustomobject]@{ Result = 'BAD_PARAM'; TargetMdeg = $null }
    }
    if (($Axis -eq 'Pan') -and ($PeerMdeg -ge 65000) -and
        ([math]::Abs($TargetMdeg) -gt 1000)) {
        return [pscustomobject]@{ Result = 'BAD_PARAM'; TargetMdeg = $null }
    }
    if (($Axis -eq 'Tilt') -and ($TargetMdeg -ge 65000) -and
        (([math]::Abs($PanActualMdeg) -gt 1000) -or ([math]::Abs($PeerMdeg) -gt 1000))) {
        return [pscustomobject]@{ Result = 'BAD_PARAM'; TargetMdeg = $null }
    }

    return [pscustomobject]@{ Result = 'OK'; TargetMdeg = $TargetMdeg }
}

$workBoundaryVectors = @(
    @{ Axis = 'Pan'; Target = -78000; Peer = 64000 },
    @{ Axis = 'Pan'; Target = 78000; Peer = 64000 },
    @{ Axis = 'Tilt'; Target = -53000; Peer = 0 },
    @{ Axis = 'Tilt'; Target = 83000; Peer = 0 },
    @{ Axis = 'Pan'; Target = -1000; Peer = 65000 },
    @{ Axis = 'Pan'; Target = 1000; Peer = 65000 },
    @{ Axis = 'Tilt'; Target = 65000; Peer = -1000 },
    @{ Axis = 'Tilt'; Target = 83000; Peer = 1000 }
)
foreach ($vector in $workBoundaryVectors) {
    $outcome = Get-GimbalWorkGuardOutcome -Axis $vector.Axis -TargetMdeg $vector.Target -PeerMdeg $vector.Peer
    if (($outcome.Result -ne 'OK') -or ($outcome.TargetMdeg -ne $vector.Target)) {
        throw ("In-range {0} target {1} must pass unchanged." -f $vector.Axis, $vector.Target)
    }
}

$workRejectVectors = @(
    @{ Axis = 'Pan'; Target = -78001; Peer = 0 },
    @{ Axis = 'Pan'; Target = 78001; Peer = 0 },
    @{ Axis = 'Tilt'; Target = -53001; Peer = 0 },
    @{ Axis = 'Tilt'; Target = 83001; Peer = 0 },
    @{ Axis = 'Pan'; Target = -1001; Peer = 65000 },
    @{ Axis = 'Pan'; Target = 1001; Peer = 65000 },
    @{ Axis = 'Tilt'; Target = 65000; Peer = -1001 },
    @{ Axis = 'Tilt'; Target = 65000; Peer = 1001 }
)
foreach ($vector in $workRejectVectors) {
    $outcome = Get-GimbalWorkGuardOutcome -Axis $vector.Axis -TargetMdeg $vector.Target -PeerMdeg $vector.Peer
    if (($outcome.Result -ne 'BAD_PARAM') -or ($null -ne $outcome.TargetMdeg)) {
        throw ("Unsafe {0} target {1} must be rejected, not clamped." -f $vector.Axis, $vector.Target)
    }
}

$relativeCrossingVectors = @(
    @{ Axis = 'Pan'; Actual = 77000; Delta = 1001; Peer = 0 },
    @{ Axis = 'Pan'; Actual = -77000; Delta = -1001; Peer = 0 },
    @{ Axis = 'Tilt'; Actual = 82000; Delta = 1001; Peer = 0 },
    @{ Axis = 'Tilt'; Actual = -52000; Delta = -1001; Peer = 0 }
)
foreach ($vector in $relativeCrossingVectors) {
    $resolvedTarget = [int64]$vector.Actual + [int64]$vector.Delta
    $outcome = Get-GimbalWorkGuardOutcome -Axis $vector.Axis -TargetMdeg $resolvedTarget -PeerMdeg $vector.Peer
    if ($outcome.Result -ne 'BAD_PARAM') {
        throw ("Relative {0} target {1} + {2} must be rejected after crossing the work limit." -f $vector.Axis, $vector.Actual, $vector.Delta)
    }
}

$abi = Read-Required $abiPath 'RTPA ABI'
$shm = Read-Required $shmPath 'RTPA shared memory'
$app = Read-Required $appPath 'RTPA app'
$main = Read-Required $mainPath 'RK3588 main'
$scon = Read-Required $sconPath 'applications SConscript'
$gimbal = Read-Required $gimbalPath 'RTPA gimbal module'
$gimbalHeader = Read-Required $gimbalHeaderPath 'RTPA gimbal header'
$motion = Read-Required $motionPath 'RTPA linkage motion module'
$fsus = Read-Required $fsusPath 'RTPA FSUS servo module'
$fsusHeader = Read-Required $fsusHeaderPath 'RTPA FSUS servo header'
$boardBase = Read-Required $boardBasePath 'board base'
$iomuxBase = Read-Required $iomuxBasePath 'board iomux'
$iomuxHeader = Read-Required $iomuxHeaderPath 'board iomux header'
$config = Read-Required $configPath 'rtconfig'
$defconfig = Read-Required $defconfigPath 'defconfig'
$fsusWaitIdle = Get-TextBetween $fsus 'static\s+int\s+fsus_wait_uart_idle_locked' 'static\s+int\s+fsus_send_frame_locked' 'FSUS UART idle wait'
$fsusRecvFrame = Get-TextBetween $fsus 'static\s+int\s+fsus_recv_frame_locked' 'static\s+int\s+fsus_exchange_locked' 'FSUS frame receive wait'
$gimbalQueryEntry = Get-TextBetween $gimbal 'static\s+int\s+rtpa_gimbal_query_axis_locked' 'static\s+rt_uint32_t\s+rtpa_gimbal_issue_target_locked' 'Gimbal angle query path'
$gimbalIssueTargetEntry = Get-TextBetween $gimbal 'static\s+rt_uint32_t\s+rtpa_gimbal_issue_target_locked' 'static\s+rt_uint32_t\s+rtpa_gimbal_start_locked' 'Gimbal target issue path'
$gimbalGuardEntry = Get-TextBetween $gimbal 'static\s+rt_uint32_t\s+rtpa_gimbal_guard_target_locked' 'static\s+rt_uint32_t\s+rtpa_gimbal_guard_wheel_locked' 'Gimbal target safety guard'
$gimbalStartEntry = Get-TextBetween $gimbal 'static\s+rt_uint32_t\s+rtpa_gimbal_start_locked' 'static\s+rt_uint32_t\s+rtpa_gimbal_stop_locked' 'Gimbal movement start path'
$gimbalExecCmdEntry = Get-TextBetween $gimbal 'static\s+rt_uint32_t\s+rtpa_gimbal_exec_cmd_locked' 'rt_uint32_t\s+rtpa_gimbal_exec_cmd' 'Gimbal shared-memory command path'
$gimbalWheelCase = Get-TextBetween $gimbal 'case\s+RTPA_GIMBAL_CMD_WHEEL:' 'case\s+RTPA_GIMBAL_CMD_READ_ANGLE:' 'Gimbal shared-memory wheel command path'
$gimbalWheelMsh = Get-TextBetween $gimbal 'static\s+int\s+gimbal_wheel' 'MSH_CMD_EXPORT\(gimbal_wheel' 'Gimbal MSH wheel command path'
$gimbalClearErrorCase = Get-TextBetween $gimbal 'case\s+RTPA_GIMBAL_CMD_CLEAR_ERROR:' 'case\s+RTPA_GIMBAL_CMD_READ_PARAM:' 'Gimbal clear-error command path'
$gimbalAxisToBlockEntry = Get-TextBetween $gimbal 'static\s+void\s+rtpa_gimbal_axis_to_block_locked' 'static\s+void\s+rtpa_gimbal_to_block_locked' 'Gimbal axis status publish path'
$gimbalPollEntry = Get-TextBetween $gimbal 'void\s+rtpa_gimbal_poll\(void\)' 'static\s+void\s+rtpa_gimbal_print_mdeg' 'Gimbal poll path'
$gimbalDumpEntry = Get-TextBetween $gimbal 'void\s+rtpa_gimbal_dump\(void\)' '#ifdef\s+RT_USING_FINSH' 'Gimbal dump path'
$motionLowHeightSafety = Get-TextBetween $motion 'static\s+rt_uint32_t\s+rtpa_motion_low_height_safety_correct' 'static\s+void\s+rtpa_motion_fault' 'Linkage low-height safety path'

Assert-Contains $abi 'RTPA_GIMBAL_OFFSET' 'ABI must define a gimbal block offset.'
Assert-Contains $abi 'RTPA_GIMBAL_SIZE' 'ABI must define a gimbal block size.'
Assert-Contains $abi 'struct\s+rtpa_gimbal_block' 'ABI must define the gimbal block.'
Assert-Contains $abi 'struct\s+rtpa_gimbal_cmd' 'ABI must define the gimbal command block.'
Assert-Contains $abi 'struct\s+rtpa_gimbal_axis_status' 'ABI must define per-axis gimbal status.'
Assert-Contains $abi 'RTPA_GIMBAL_AXIS_PAN' 'ABI must name the pan axis.'
Assert-Contains $abi 'RTPA_GIMBAL_AXIS_TILT' 'ABI must name the tilt axis.'
Assert-Contains $abi 'volatile\s+uint32_t\s+seq' 'Gimbal ABI must carry a sequence number.'
Assert-Contains $abi 'volatile\s+uint32_t\s+ack' 'Gimbal ABI must carry an acknowledgement number.'
Assert-Contains $abi 'volatile\s+int32_t\s+target_mdeg' 'Gimbal ABI must expose target angle in millidegrees.'
Assert-Contains $abi 'volatile\s+int32_t\s+actual_mdeg' 'Gimbal ABI must expose actual angle in millidegrees.'
Assert-Contains $abi 'volatile\s+uint32_t\s+last_error' 'Gimbal ABI must expose the last error code.'
Assert-Contains $abi 'volatile\s+uint32_t\s+moving' 'Gimbal ABI must expose moving state.'
Assert-Contains $abi 'RTPA_MSH_CONSOLE_OFFSET' 'MSH ABI must reserve a console log ring offset.'
Assert-Contains $abi 'RTPA_MSH_CONSOLE_SIZE' 'MSH ABI must reserve a console log ring size.'
Assert-Contains $abi 'volatile\s+uint32_t\s+console_write' 'MSH ABI must expose console log write sequence.'

Assert-Contains $shm 'rtpa_gimbal_block' 'Shared memory must expose a gimbal block pointer.'
Assert-Contains $shm 'RTPA_GIMBAL_OFFSET' 'Shared memory reset must place the gimbal block at its ABI offset.'
Assert-Contains $shm 'RTPA_GIMBAL_SIZE' 'Shared memory must lock the gimbal block size.'
Assert-Contains $shm 'RTPA_MSH_CONSOLE_OFFSET' 'Shared memory reset must publish MSH console ring offset.'
Assert-Contains $shm 'rtpa_shm_barrier' 'Shared memory code must use a barrier after updates.'

Assert-Contains $gimbalHeader 'rtpa_gimbal_init' 'Gimbal header must export init.'
Assert-Contains $gimbalHeader 'rtpa_gimbal_poll' 'Gimbal header must export poll.'
Assert-Contains $gimbalHeader 'rtpa_gimbal_dump' 'Gimbal header must export dump.'
Assert-Contains $gimbalHeader 'rtpa_gimbal_exec_cmd' 'Gimbal header must export exec-cmd.'
Assert-Contains $gimbalHeader 'rtpa_gimbal_set_target' 'Gimbal header must export target setter.'
Assert-Contains $gimbalHeader 'rtpa_gimbal_get_axis_status' 'Gimbal header must export axis status reader.'

Assert-Contains $fsusHeader 'FSUS_PACK_REQUEST_HEADER' 'FSUS header must define request header.'
Assert-Contains $fsusHeader 'FSUS_PACK_RESPONSE_HEADER' 'FSUS header must define response header.'
Assert-Contains $fsusHeader '0x4c12' 'FSUS header must use the FSUS request header literal.'
Assert-Contains $fsusHeader '0x1c05' 'FSUS header must use the FSUS response header literal.'
Assert-Contains $fsusHeader 'FSUS_CMD_PING' 'FSUS header must define ping.'
Assert-Contains $fsusHeader 'FSUS_CMD_QUERY_ANGLE_MTURN' 'FSUS header must define query-angle-mturn.'
Assert-Contains $fsusHeader 'FSUS_CMD_SET_ANGLE_MTURN' 'FSUS header must define set-angle-mturn.'
Assert-Contains $fsusHeader 'FSUS_CMD_DAMPING' 'FSUS header must define damping.'
Assert-Contains $fsusHeader 'FSUS_CMD_READ_DATA' 'FSUS header must define read-data.'
Assert-Contains $fsusHeader 'FSUS_CMD_WRITE_DATA' 'FSUS header must define write-data.'
Assert-Contains $fsusHeader 'FSUS_PARAM_SERVO_ID' 'FSUS header must define servo id parameter.'
Assert-Contains $fsusHeader 'FSUS_PARAM_BAUDRATE' 'FSUS header must define baudrate parameter.'
Assert-Contains $fsusHeader 'FSUS_PARAM_ACCEL_SWITCH' 'FSUS header must define accel switch parameter.'
Assert-Contains $fsusHeader 'FSUS_PARAM_POWER_ON_LOCK_SWITCH' 'FSUS header must define power-on-lock parameter.'
Assert-Contains $fsusHeader 'FSUS_PARAM_WHEEL_MODE_BRAKE_SWITCH' 'FSUS header must define wheel brake parameter.'
Assert-Contains $fsusHeader 'FSUS_PARAM_ANGLE_LIMIT_SWITCH' 'FSUS header must define angle-limit switch parameter.'
Assert-Contains $fsusHeader 'FSUS_PARAM_ANGLE_LIMIT_HIGH' 'FSUS header must define angle high limit.'
Assert-Contains $fsusHeader 'FSUS_PARAM_ANGLE_LIMIT_LOW' 'FSUS header must define angle low limit.'

Assert-Contains $fsus 'UART1' 'FSUS transport must use UART1 hardware directly.'
Assert-Contains $fsus 'UART_LSR_TEMT' 'FSUS transport must wait for transmit empty.'
Assert-Contains $fsus 'GPIO1_D6' 'FSUS transport must toggle GPIO1_D6 direction control.'
Assert-Contains $fsus 'GPIO1_D7' 'FSUS transport must read GPIO1_D7 estop input.'
Assert-Contains $fsus 'FSUS_PACK_REQUEST_HEADER' 'FSUS transport must use the FSUS request header macro.'
Assert-Contains $fsus 'FSUS_PACK_RESPONSE_HEADER' 'FSUS transport must use the FSUS response header macro.'
Assert-Contains $fsus 'fsus_checksum' 'FSUS transport must implement the FSUS checksum.'
Assert-Contains $fsus 'fsus_ping' 'FSUS transport must implement ping.'
Assert-Contains $fsus 'fsus_query_angle_mturn' 'FSUS transport must implement query-angle-mturn.'
Assert-Contains $fsus 'RTPA_FSUS_ANGLE_TIMEOUT_MS\s+200U' 'FSUS angle readback must use a short timeout so offline feedback cannot stall control for too long.'
Assert-Contains $fsus 'fsus_exchange_locked_ex' 'FSUS transport must provide a narrow exchange helper for angle-read checksum tolerance.'
Assert-Contains $fsus 'tolerate_bad_checksum' 'FSUS transport must tolerate bad checksums only where explicitly requested.'
Assert-Contains $fsus 'fsus_move_angle' 'FSUS transport must implement absolute angle movement.'
Assert-Contains $fsus 'rtpa_fsus_servo_move_abs' 'FSUS transport must expose absolute servo movement.'
Assert-Contains $fsus 'fsus_damping' 'FSUS transport must implement damping mode.'
Assert-Contains $fsus 'fsus_read_param' 'FSUS transport must implement parameter read.'
Assert-Contains $fsus 'fsus_write_param' 'FSUS transport must implement parameter write.'
Assert-Contains $fsus 'fsus_set_servo_id' 'FSUS transport must implement servo-id setting.'
Assert-Contains $fsus 'fsus_set_baudrate' 'FSUS transport must implement baudrate setting.'
Assert-Contains $fsus 'fsus_clear_error' 'FSUS transport must implement error clearing.'
Assert-Contains $fsus 'payload_index' 'FSUS receive parser must track payload bytes explicitly.'
Assert-Contains $fsus 'RTPA_FSUS_FLUSH_TIMEOUT_MS' 'FSUS RX flush must have a timeout so UART noise cannot stall RT startup.'
Assert-Contains $fsus 'RTPA_FSUS_FLUSH_MAX_BYTES' 'FSUS RX flush must have a byte limit so a stuck RX line cannot stall RT startup.'
Assert-NotContains $fsus '(?s)frame->payload\[idx\] = byte;\s*state\+\+;\s*if \(\(state - 4U\) >= frame->len\)\s*\{\s*state = 5U;\s*\}' 'FSUS receive parser must not jump to checksum before all payload bytes are read.'
Assert-NotContains $fsus '(?s)while\s*\(\s*HAL_UART_SerialIn\(g_uart1Dev\.pReg,\s*&byte,\s*1U\)\s*==\s*1\s*\)\s*\{\s*\}' 'FSUS RX flush must not be an unbounded drain loop.'

Assert-Contains $boardBase 'g_uart1_board' 'Board base must define UART1 board metadata.'
Assert-Contains $boardBase 'RT_USING_UART1' 'Board base must guard UART1 board metadata with RT_USING_UART1.'
Assert-Contains $boardBase 'UART_BR_115200' 'UART1 board default baud must be 115200.'
Assert-Contains $boardBase 'g_uart3_board' 'Board base must keep console UART3 metadata.'

Assert-Contains $iomuxBase 'uart1_m1_iomux_config' 'Common IOMUX must expose UART1 M1 config.'
Assert-Contains $iomuxBase 'GPIO_PIN_B6' 'UART1 TX must use GPIO1_B6.'
Assert-Contains $iomuxBase 'GPIO_PIN_B7' 'UART1 RX must use GPIO1_B7.'
Assert-Contains $iomuxBase 'GPIO_PIN_D6' 'UART1 direction pin must use GPIO1_D6.'
Assert-Contains $iomuxBase 'GPIO_PIN_D7' 'UART1 estop pin must use GPIO1_D7.'
Assert-Contains $iomuxBase 'RT_USING_UART1' 'UART1 IOMUX must be guarded by RT_USING_UART1.'
Assert-Contains $iomuxBase 'RTPA_FSUS_ESTOP_PIN_PULL' 'UART1 estop pin pull must be compile-time selectable.'
Assert-Contains $iomuxBase 'PIN_CONFIG_PUL_UP' 'UART1 estop pin must keep pull-up as the default production build.'

Assert-Contains $app 'rtpa_gimbal_init\(\)' 'RTPA app must initialize gimbal module.'
Assert-Contains $app 'rtpa_gimbal_poll\(\)' 'RTPA app must poll gimbal module.'
Assert-Contains $app 'rtpa_gimbal' 'RTPA app must include the gimbal header.'
Assert-Contains $app '#define\s+RTPA_ENABLE_GIMBAL_HW\s+RT_TRUE' 'RTPA app must enable gimbal hardware on RT-Thread.'
Assert-Contains $app '#define\s+RTPA_ENABLE_GIMBAL_THREAD\s+RT_TRUE' 'RTPA app must start the RT-Thread gimbal polling thread.'
Assert-Contains $main 'rtpa_app_init\(\)' 'Main must still bootstrap RTPA app.'
Assert-Contains $scon 'rtpa_gimbal\.c' 'Applications SConscript must include gimbal source automatically.'
Assert-Contains $scon 'rtpa_fsus_servo\.c' 'Applications SConscript must include FSUS source automatically.'

Assert-Contains $config 'RT_USING_UART\b' 'Generated rtconfig.h must enable UART support used by this build.'
Assert-Contains $config 'RT_USING_UART1\b' 'Generated rtconfig.h must enable UART1 used by the gimbal build.'
Assert-Contains $config 'RT_USING_UART3\b' 'Generated rtconfig.h must keep the UART3 console used by this build.'
Assert-Contains $config 'RT_USING_PIN\b' 'Generated rtconfig.h must keep pin support.'
Assert-Contains $defconfig 'CONFIG_RT_USING_UART1=y' 'Board defconfig must enable UART1.'
Assert-Contains $defconfig 'CONFIG_RT_USING_UART3=y' 'Board defconfig must keep UART3 console.'

Assert-NotContains $gimbal '\bCAN\b' 'Gimbal module must not depend on CAN stepper transport.'
Assert-NotContains $fsus 'rtpa_mks_servo_can' 'FSUS module must not reuse the CAN stepper backend.'

Assert-Contains $gimbal 'gimbal_angle' 'Gimbal module must export a read-angle MSH command.'
Assert-Contains $gimbal 'gimbal_damp' 'Gimbal module must export a damping MSH command.'
Assert-Contains $gimbal 'gimbal_wheel' 'Gimbal module must export a wheel MSH command.'
Assert-Contains $gimbal 'gimbal_read' 'Gimbal module must export a read-param MSH command.'
Assert-Contains $gimbal 'gimbal_write' 'Gimbal module must export a write-param MSH command.'
Assert-Contains $gimbal 'gimbal_pingid' 'Gimbal module must export a raw servo-id ping MSH command for direct 0..255 bus diagnostics.'
Assert-Contains $gimbal 'gimbal_setid' 'Gimbal module must export a set-id MSH command.'
Assert-Contains $gimbal 'gimbal_setid_raw' 'Gimbal module must export a raw old-id to new-id MSH command.'
Assert-Contains $gimbal 'gimbal_baud' 'Gimbal module must export a set-baud MSH command.'
Assert-Contains $gimbal 'gimbal_clear' 'Gimbal module must export a clear-error MSH command.'
Assert-Contains $gimbal 'gimbal_estop_diag' 'Gimbal module must export an estop diagnostic MSH command.'
Assert-Contains $gimbal 'MSH_CMD_EXPORT\(gimbal_pingid' 'Raw servo-id ping command must be exported to MSH.'
Assert-Contains $gimbal 'gimbal_pingid: id=%u ret=%d online=%u estop=%u' 'Raw servo-id ping must print id, ret, online, and estop state.'
Assert-Contains $gimbal 'gimbal_setid_raw: id %u -> %u ret=%d new_online=%u old_online=%u estop=%u' 'Raw set-id command must clearly print old-id to new-id conversion and verification.'
Assert-Contains $gimbal 'gimbal_setid: axis=%u id %u -> %u ret=%d online=%u estop=%u' 'Axis set-id command must clearly print old-id to new-id conversion and verification.'
Assert-Contains $gimbal 'RTPA_GIMBAL_TOL_MDEG\s+500' 'Gimbal settle tolerance must be +/-0.5 degrees for final positioning.'
Assert-Contains $gimbal 'RTPA_GIMBAL_QUERY_FAIL_LIMIT\s+3U' 'Gimbal angle readback must require repeated FSUS query failures before marking an axis offline/faulted.'
Assert-Contains $gimbal 'query_fail_count' 'Gimbal runtime state must track consecutive query failures separately from cumulative error_count.'
Assert-Contains $gimbalQueryEntry 'axis->query_fail_count\+\+' 'Gimbal query failures must increment a consecutive-failure counter.'
Assert-Contains $gimbalQueryEntry 'axis->query_fail_count\s*<\s*RTPA_GIMBAL_QUERY_FAIL_LIMIT[\s\S]{0,360}return ret;' 'A single FSUS angle query failure must not immediately set the axis offline/faulted.'
Assert-Contains $gimbalQueryEntry 'axis->query_fail_count\s*=\s*0U' 'Successful gimbal angle readback must clear the consecutive-failure counter.'
Assert-Contains $gimbalClearErrorCase 'axis->query_fail_count\s*=\s*0U' 'CLEAR_ERROR success must clear stale consecutive query-failure state.'
Assert-Contains $gimbalClearErrorCase 'axis->last_result\s*=\s*RTPA_GIMBAL_RESULT_OK' 'CLEAR_ERROR success must clear stale per-axis result=5.'
Assert-Contains $gimbalClearErrorCase 'axis->last_error\s*=\s*RTPA_GIMBAL_RESULT_OK' 'CLEAR_ERROR success must clear stale per-axis error=5.'
Assert-Contains $gimbal 'rtpa_gimbal_axis_status_result_locked' 'Gimbal status publishing must expose accepted in-flight movement as BUSY until actual angle settles.'
Assert-Contains $gimbalAxisToBlockEntry 'axis->last_result\s*=\s*rtpa_gimbal_axis_status_result_locked\(src\)' 'Gimbal axis shared-memory status must publish BUSY while an accepted movement is still settling.'
Assert-Contains $gimbalAxisToBlockEntry 'axis->last_error\s*=\s*rtpa_gimbal_axis_status_error_locked\(src\)' 'Gimbal axis shared-memory status must not publish BUSY as an error while movement is merely settling.'
Assert-Contains $gimbal 'RTPA_GIMBAL_AXIS_FLAG_SETTLE_FAILED' 'Gimbal module must latch terminal settle failures separately from transient query failures.'
Assert-Contains $gimbalQueryEntry 'RTPA_GIMBAL_AXIS_FLAG_SETTLE_FAILED\)\s*==\s*0U[\s\S]*axis->last_result\s*=\s*RTPA_GIMBAL_RESULT_OK[\s\S]*axis->last_error\s*=\s*RTPA_GIMBAL_RESULT_OK[\s\S]*rtpa_gimbal_clear_fault_locked\(axis\)' 'Successful angle query must not erase a latched terminal settle failure.'
Assert-Contains $gimbalPollEntry 'settle_retry_count\s*>=\s*RTPA_GIMBAL_SETTLE_RETRY_LIMIT[\s\S]*rtpa_gimbal_set_fault_locked\(&g_axes\[i\],[\s\S]*RTPA_GIMBAL_RESULT_HW_ERROR,[\s\S]*RTPA_GIMBAL_RESULT_HW_ERROR,[\s\S]*RT_FALSE,[\s\S]*RT_FALSE\)' 'Terminal gimbal settle failure must clear TARGET_PENDING and stop retrying the same unreachable target.'
Assert-Contains $gimbalPollEntry 'RTPA_GIMBAL_AXIS_FLAG_SETTLE_FAILED,\s*RT_TRUE\)' 'Terminal gimbal settle failure must latch until CLEAR_ERROR or a new target is issued.'
Assert-Contains $gimbalDumpEntry 'rtpa_gimbal_to_block_locked\(RTPA_GIMBAL_RESULT_OK\)' 'gimbal_status must publish current internal state back to the shared-memory ABI before printing.'
Assert-Contains $motionLowHeightSafety 'fault_flags\s*&\s*\(RTPA_LINKAGE_MOVING_PAN\s*\|[\s\S]*RTPA_LINKAGE_MOVING_TILT\)[\s\S]*return\s+RTPA_LINKAGE_SAFETY_AXIS_FAULT' 'Low-height safety correction must not keep reissuing pan/tilt correction after the gimbal axis has faulted.'
Assert-Contains $gimbal 'RTPA_GIMBAL_OFFLINE_QUERY_MS\s+5000U' 'Offline gimbal polling must back off so a missing tilt servo cannot stall normal control every second.'
Assert-Contains $gimbal 'RTPA_GIMBAL_SAFE_HEIGHT_MM\s+20' 'Gimbal module must define the low-height collision safety threshold at 20mm.'
Assert-Contains $gimbal 'RTPA_GIMBAL_SAFE_TILT_MIN_MDEG\s+0' 'Gimbal module must forbid negative tilt in the safety envelope.'
Assert-Contains $gimbal 'RTPA_GIMBAL_SAFE_TILT_EPS_MDEG\s+5000' 'Gimbal low-height pan guard must use the full 0..5 degree Tilt safety window.'
Assert-Contains $gimbal 'RTPA_GIMBAL_SAFE_PAN_LIMIT_MDEG\s+30000' 'Gimbal module must restrict pan to +/-30 degrees in the low-height safety envelope.'
Assert-Contains $gimbal 'RTPA_GIMBAL_SAFE_TILT_HOLD_MDEG\s+300' 'Low-height zero commands must use the measured +0.3 degree hardware hold bias to avoid settling below the physical safety boundary.'
Assert-Contains $gimbal 'RTPA_GIMBAL_PAN_WORK_MIN_MDEG\s+\(?-78000\)?' 'Pan work minimum must be -78 degrees.'
Assert-Contains $gimbal 'RTPA_GIMBAL_PAN_WORK_MAX_MDEG\s+78000' 'Pan work maximum must be +78 degrees.'
Assert-Contains $gimbal 'RTPA_GIMBAL_TILT_WORK_MIN_MDEG\s+\(?-53000\)?' 'Tilt work minimum must be -53 degrees.'
Assert-Contains $gimbal 'RTPA_GIMBAL_TILT_WORK_MAX_MDEG\s+83000' 'Tilt work maximum must be +83 degrees.'
Assert-Contains $gimbalGuardEntry 'axis_id\s*==\s*RTPA_GIMBAL_AXIS_PAN[\s\S]{0,300}target_mdeg\s*<\s*RTPA_GIMBAL_PAN_WORK_MIN_MDEG[\s\S]{0,200}target_mdeg\s*>\s*RTPA_GIMBAL_PAN_WORK_MAX_MDEG[\s\S]{0,300}RTPA_GIMBAL_RESULT_BAD_PARAM' 'The lowest-level target guard must reject Pan work-limit violations.'
Assert-Contains $gimbalGuardEntry 'axis_id\s*==\s*RTPA_GIMBAL_AXIS_TILT[\s\S]{0,300}target_mdeg\s*<\s*RTPA_GIMBAL_TILT_WORK_MIN_MDEG[\s\S]{0,200}target_mdeg\s*>\s*RTPA_GIMBAL_TILT_WORK_MAX_MDEG[\s\S]{0,300}RTPA_GIMBAL_RESULT_BAD_PARAM' 'The lowest-level target guard must reject Tilt work-limit violations.'
Assert-NotContains $gimbalGuardEntry 'rtpa_gimbal_clamp32' 'Out-of-range gimbal targets must be rejected, never clamped into fake success.'
Assert-Contains $gimbalStartEntry 'rtpa_gimbal_guard_target_locked\(axis_id,\s*target_mdeg\)[\s\S]{0,500}axis->target_mdeg\s*=\s*\(rt_int32_t\)target_mdeg' 'An accepted work-limit target must be stored unchanged only after the guard passes.'
Assert-Contains $gimbalExecCmdEntry 'RTPA_GIMBAL_CMD_MOVE_REL:[\s\S]{0,200}\(rt_int64_t\)axis->actual_mdeg\s*\+\s*\(rt_int64_t\)target_mdeg' 'Shared-memory relative targets must use a wide sum before the lowest-level guard.'
Assert-Contains $gimbal 'if\s*\(relative\)[\s\S]{0,200}\(rt_int64_t\)g_axes\[axis\]\.actual_mdeg\s*\+\s*\(rt_int64_t\)target_mdeg' 'C/MSH relative targets must use a wide sum before the lowest-level guard.'
Assert-Contains $gimbal 'RTPA_GIMBAL_HIGH_TILT_MDEG\s+65000' 'Gimbal module must enter the measured high-Tilt collision envelope at 65 degrees.'
Assert-Contains $gimbal 'RTPA_GIMBAL_HIGH_TILT_PAN_LIMIT_MDEG\s+1000' 'At high Tilt, Pan must remain within the conservative +/-1 degree center band.'
Assert-Contains $gimbal 'rtpa_gimbal_high_tilt_active_locked\(\)[\s\S]{0,300}rtpa_gimbal_abs32\(target_mdeg\)\s*>\s*RTPA_GIMBAL_HIGH_TILT_PAN_LIMIT_MDEG' 'Pan targets outside the center band must be rejected while current or pending Tilt is high.'
Assert-Contains $gimbal 'target_mdeg\s*>=\s*RTPA_GIMBAL_HIGH_TILT_MDEG[\s\S]{0,700}rtpa_gimbal_pan_centered_for_high_tilt_locked\(\)' 'Tilt targets entering the high collision band must wait for both actual and pending Pan positions to be centered.'
Assert-Contains $gimbal 'rtpa_stepper_block\(\)' 'Gimbal safety guard must inspect the shared-memory stepper block for current height.'
Assert-Contains $gimbal 'RTPA_STEPPER_AXIS_LINEAR' 'Gimbal safety guard must read the linear height axis status.'
Assert-Contains $gimbal 'rtpa_gimbal_guard_target_locked' 'Gimbal module must centralize the collision guard in a dedicated helper.'
Assert-Contains $gimbalIssueTargetEntry 'rtpa_gimbal_guard_target_locked\(axis_id,\s*hardware_target_mdeg\)' 'Gimbal safety guard must validate the compensated hardware target immediately before every FSUS target issue.'
Assert-Contains $gimbal 'RTPA_GIMBAL_CORRECTION_MIN_MDEG\s+1100' 'Gimbal correction must cross the measured 1-degree servo command deadband.'
Assert-Contains $gimbalIssueTargetEntry 'correction_mdeg\s*>\s*0[\s\S]*correction_mdeg\s*<\s*RTPA_GIMBAL_CORRECTION_MIN_MDEG[\s\S]*correction_mdeg\s*=\s*RTPA_GIMBAL_CORRECTION_MIN_MDEG' 'Positive gimbal correction must apply the minimum deadband-crossing magnitude.'
Assert-Contains $gimbalIssueTargetEntry 'correction_mdeg\s*<\s*0[\s\S]*correction_mdeg\s*>\s*-RTPA_GIMBAL_CORRECTION_MIN_MDEG[\s\S]*correction_mdeg\s*=\s*-RTPA_GIMBAL_CORRECTION_MIN_MDEG' 'Negative gimbal correction must apply the minimum deadband-crossing magnitude.'
Assert-Contains $gimbalIssueTargetEntry 'axis_id\s*==\s*RTPA_GIMBAL_AXIS_TILT[\s\S]*rtpa_gimbal_low_height_envelope_locked\(RT_NULL\)[\s\S]*hardware_target_mdeg\s*<\s*RTPA_GIMBAL_SAFE_TILT_MIN_MDEG[\s\S]*hardware_target_mdeg\s*=\s*RTPA_GIMBAL_SAFE_TILT_MIN_MDEG' 'Low-height Tilt correction must project only the internal compensated hardware target to the non-negative safety boundary.'
Assert-Contains $gimbalIssueTargetEntry 'axis_id\s*==\s*RTPA_GIMBAL_AXIS_TILT[\s\S]{0,500}axis->target_mdeg\s*<=\s*RTPA_GIMBAL_TOL_MDEG[\s\S]{0,500}hardware_target_mdeg\s*<\s*RTPA_GIMBAL_SAFE_TILT_HOLD_MDEG[\s\S]{0,300}hardware_target_mdeg\s*=\s*RTPA_GIMBAL_SAFE_TILT_HOLD_MDEG' 'The final FSUS target at low-height zero must be biased to the safe positive side before dispatch.'
Assert-Contains $gimbal 'axis->target_mdeg\s*<=\s*\(RTPA_GIMBAL_SAFE_TILT_MIN_MDEG\s*\+\s*RTPA_GIMBAL_TOL_MDEG\)' 'Low-height Tilt boundary acceptance must apply only to targets at the non-negative zero boundary.'
Assert-Contains $gimbal 'axis->actual_mdeg\s*>=\s*RTPA_GIMBAL_SAFE_TILT_MIN_MDEG' 'Low-height Tilt boundary acceptance must never accept negative actual feedback.'
Assert-Contains $gimbal 'axis->actual_mdeg\s*<=\s*\(RTPA_GIMBAL_SAFE_TILT_MIN_MDEG\s*\+\s*RTPA_GIMBAL_SAFE_TILT_FEEDBACK_MDEG\)' 'Low-height Tilt boundary acceptance must remain inside the narrow safe feedback band.'
Assert-Contains $gimbalPollEntry 'RTPA_GIMBAL_TOL_MDEG\)\s*\|\|\s*rtpa_gimbal_low_height_tilt_near_safe_locked\(&g_axes\[i\]\)' 'Low-height Tilt feedback inside the safe zero boundary must complete instead of entering an endless correction loop.'
Assert-NotContains $gimbalPollEntry 'gimbal settle near-safe:[\s\S]*keep correcting' 'Low-height Tilt boundary feedback must not retry forever.'
Assert-Contains $gimbal 'rtpa_gimbal_axis_trusted_locked' 'Gimbal module must have a trust helper for low-height safety decisions.'
Assert-Contains $gimbal 'rtpa_gimbal_axis_trusted_locked\(RTPA_GIMBAL_AXIS_TILT\)' 'Low-height pan movement must be rejected when the Tilt axis is offline, faulted, or otherwise untrusted.'
Assert-Contains $gimbal 'rtpa_gimbal_axis_trusted_locked\(RTPA_GIMBAL_AXIS_PAN\)' 'Low-height Tilt movement must be rejected when the Pan axis is offline, faulted, or otherwise untrusted.'
Assert-Contains $gimbal 'rtpa_gimbal_projected_peer_mdeg_locked' 'Gimbal low-height guard must evaluate pending peer targets, not only stale actual angles.'
Assert-Contains $gimbal 'RTPA_GIMBAL_RESULT_BAD_PARAM' 'Unsafe gimbal targets must be rejected as bad parameters.'
Assert-Contains $gimbal 'target_mdeg < RTPA_GIMBAL_SAFE_TILT_MIN_MDEG' 'Tilt guard must reject targets below 0 degrees.'
Assert-Contains $gimbal 'rtpa_gimbal_abs32\(target_mdeg\)\s*>\s*RTPA_GIMBAL_SAFE_PAN_LIMIT_MDEG' 'Pan guard must reject angles beyond +/-30 degrees inside the safety envelope.'
Assert-Contains $gimbal 'actual_linear_um <= \(RTPA_GIMBAL_SAFE_HEIGHT_MM \* 1000\)' 'Safety envelope must engage when the height axis is at or below 20mm.'
Assert-Contains $gimbal 'rtpa_gimbal_guard_wheel_locked' 'Gimbal wheel mode must have an RT-side low-height safety guard.'
Assert-Contains $gimbalWheelCase 'rtpa_gimbal_guard_wheel_locked\(axis_id,[\s\S]*cmd->velocity_dps' 'Shared-memory WHEEL commands must reject non-zero wheel speed when low-height safety cannot be proven safe.'
Assert-Contains $gimbalWheelMsh 'rtpa_gimbal_guard_wheel_locked\(axis,[\s\S]*speed_dps' 'MSH gimbal_wheel must reject non-zero wheel speed when low-height safety cannot be proven safe.'
Assert-Contains $gimbal 'g_axes\[i\]\.next_query_tick = now;' 'Gimbal init must defer servo communication to the gimbal poll thread.'
Assert-NotContains $gimbal 'if \(rtpa_fsus_servo_ping\(g_axes\[i\]\.servo_id, &online\) == RT_EOK\)' 'Gimbal init must not ping servos before the RTPA heartbeat thread starts.'
Assert-Contains $gimbal 'rtpa_gimbal_try_fallback_servo_id_locked' 'Gimbal module must keep a fallback hook point for future raw-servo-id recovery.'
Assert-Contains $gimbal 'static\s+rt_bool_t\s+rtpa_gimbal_try_fallback_servo_id_locked[\s\S]*RT_UNUSED\(axis_id\);[\s\S]*return\s+RT_FALSE;' 'Automatic Tilt fallback to raw ID 0 must stay disabled; use gimbal_scanid/gimbal_setid_raw for explicit ID recovery.'
Assert-NotContains $gimbal 'axis->servo_id\s*=\s*0U' 'Gimbal logic must not silently remap an axis to raw servo ID 0.'
Assert-Contains $gimbal '\(void\)rtpa_gimbal_query_axis_locked\(i,\s*RT_FALSE\);' 'Gimbal poll must keep status detection active.'
Assert-Contains $gimbal 'axis->next_query_tick\s*=\s*now\s*\+\s*rt_tick_from_millisecond\(RTPA_GIMBAL_OFFLINE_QUERY_MS\);' 'Offline gimbal polling must use a backoff interval so a missing tilt servo cannot keep stalling normal control.'
Assert-Contains $gimbal 'MSH_CMD_EXPORT\(gimbal_angle' 'Gimbal angle command must be exported.'
Assert-Contains $gimbal 'MSH_CMD_EXPORT\(gimbal_damp' 'Gimbal damping command must be exported.'
Assert-Contains $gimbal 'MSH_CMD_EXPORT\(gimbal_wheel' 'Gimbal wheel command must be exported.'
Assert-Contains $gimbal 'MSH_CMD_EXPORT\(gimbal_read' 'Gimbal read-param command must be exported.'
Assert-Contains $gimbal 'MSH_CMD_EXPORT\(gimbal_write' 'Gimbal write-param command must be exported.'
Assert-Contains $gimbal 'MSH_CMD_EXPORT\(gimbal_setid' 'Gimbal set-id command must be exported.'
Assert-Contains $gimbal 'MSH_CMD_EXPORT\(gimbal_baud' 'Gimbal baud command must be exported.'
Assert-Contains $gimbal 'MSH_CMD_EXPORT\(gimbal_clear' 'Gimbal clear-error command must be exported.'
Assert-Contains $gimbal 'MSH_CMD_EXPORT\(gimbal_estop_diag' 'Gimbal estop diagnostic command must be exported.'
Assert-Contains $fsus 'rtpa_fsus_servo_estop_diag' 'FSUS transport must implement estop sampling diagnostics.'
Assert-Contains $fsusHeader 'rtpa_fsus_servo_estop_hold' 'FSUS must expose a dedicated emergency hold command for the gimbal.'
Assert-Contains $fsus 'rtpa_fsus_servo_estop_hold[\s\S]{0,700}fsus_move_angle_ex\([\s\S]{0,200}RT_TRUE' 'Only the dedicated emergency hold path may bypass the normal estop transmit gate.'
Assert-Contains $fsus 'static\s+int\s+fsus_move_angle\([\s\S]{0,500}fsus_move_angle_ex\([\s\S]{0,200}RT_FALSE' 'Normal gimbal movement must keep the estop transmit gate enabled.'
Assert-Contains $gimbal 'rtpa_gimbal_stop_locked[\s\S]{0,700}rtpa_fsus_servo_estop_active\(\)[\s\S]{0,500}rtpa_fsus_servo_estop_hold' 'Gimbal STOP must still transmit an immediate hold frame while the GPIO estop input is active.'
Assert-Contains $gimbal 'rtpa_fsus_servo_estop_hold[\s\S]{0,700}axis->moving\s*=\s*RT_FALSE[\s\S]{0,400}RTPA_GIMBAL_AXIS_FLAG_TARGET_PENDING,\s*RT_FALSE' 'An emergency hold must clear moving and pending state so the old target cannot resume after release.'
Assert-Contains $fsus 'HAL_GPIO_GetBankLevel\(GPIO1\)\s*&\s*GPIO1_D7' 'FSUS estop must read GPIO1_D7 via bank-level mask so RK3588 high GPIO bits match Linux/physical pin level.'
Assert-NotContains $fsus 'HAL_GPIO_GetPinLevel\(GPIO1,\s*GPIO1_D7\)' 'FSUS estop must not use HAL_GPIO_GetPinLevel for GPIO1_D7; this path read high while Linux gpiochip1 line31 and the physical pin were low.'
Assert-Contains $fsusWaitIdle 'rt_thread_mdelay\(1\);' 'FSUS UART idle wait must yield while waiting so a noisy or disconnected servo bus cannot starve same-priority device workers.'
Assert-Contains $fsusWaitIdle 'rt_tick_get\(\)' 'FSUS UART idle timeout must use RT-Thread tick, not HAL_GetTick, so it cannot hang if the HAL tick source is not advancing.'
Assert-NotContains $fsusWaitIdle 'HAL_GetTick' 'FSUS UART idle timeout must not use HAL_GetTick.'
Assert-Contains $fsusRecvFrame 'rt_tick_get\(\)' 'FSUS receive timeout must use RT-Thread tick, not HAL_GetTick, so missing servo replies release the bus lock.'
Assert-NotContains $fsusRecvFrame 'HAL_GetTick' 'FSUS receive timeout must not use HAL_GetTick.'
Assert-Contains $fsus 'static\s+int\s+fsus_serial_out_locked' 'FSUS transport must use a bounded UART TX helper instead of Rockchip HAL_UART_SerialOut, which can spin forever when USR reports TX not-ready.'
Assert-Contains $fsus 'UART_USR_TX_FIFO_NOT_FULL' 'FSUS bounded UART TX helper must test TX FIFO availability directly.'
Assert-Contains $fsus 'fsus_serial_out_locked[\s\S]*fsus_timeout_elapsed' 'FSUS bounded UART TX helper must time out through the RT-Thread tick.'
Assert-NotContains $fsus 'HAL_UART_SerialOut\(' 'FSUS transport must not call blocking HAL_UART_SerialOut.'

Write-Host 'RK3588 RTPA gimbal/FSUS static tests passed.'
