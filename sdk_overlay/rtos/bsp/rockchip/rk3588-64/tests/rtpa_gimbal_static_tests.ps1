$ErrorActionPreference = 'Stop'

$root = Resolve-Path (Join-Path $PSScriptRoot '..\..\..\..')
$bspDir = Join-Path $root 'bsp\rockchip\rk3588-64'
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

$abi = Read-Required $abiPath 'RTPA ABI'
$shm = Read-Required $shmPath 'RTPA shared memory'
$app = Read-Required $appPath 'RTPA app'
$main = Read-Required $mainPath 'RK3588 main'
$scon = Read-Required $sconPath 'applications SConscript'
$gimbal = Read-Required $gimbalPath 'RTPA gimbal module'
$gimbalHeader = Read-Required $gimbalHeaderPath 'RTPA gimbal header'
$fsus = Read-Required $fsusPath 'RTPA FSUS servo module'
$fsusHeader = Read-Required $fsusHeaderPath 'RTPA FSUS servo header'
$boardBase = Read-Required $boardBasePath 'board base'
$iomuxBase = Read-Required $iomuxBasePath 'board iomux'
$iomuxHeader = Read-Required $iomuxHeaderPath 'board iomux header'
$config = Read-Required $configPath 'rtconfig'
$defconfig = Read-Required $defconfigPath 'defconfig'
$fsusWaitIdle = Get-TextBetween $fsus 'static\s+int\s+fsus_wait_uart_idle_locked' 'static\s+int\s+fsus_send_frame_locked' 'FSUS UART idle wait'
$fsusRecvFrame = Get-TextBetween $fsus 'static\s+int\s+fsus_recv_frame_locked' 'static\s+int\s+fsus_exchange_locked' 'FSUS frame receive wait'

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

Assert-Contains $config 'CONFIG_RT_USING_UART=y' 'RT-Thread config must keep UART enabled.'
Assert-Contains $config 'CONFIG_RT_USING_UART1=y' 'RT-Thread config must enable UART1.'
Assert-Contains $config 'CONFIG_RT_USING_UART3=y' 'RT-Thread config must keep UART3 console.'
Assert-Contains $config 'CONFIG_RT_USING_PIN=y' 'RT-Thread config must keep pin support.'
Assert-Contains $defconfig 'CONFIG_RT_USING_UART1=y' 'Board defconfig must enable UART1.'
Assert-Contains $defconfig 'CONFIG_RT_USING_UART3=y' 'Board defconfig must keep UART3 console.'

Assert-NotContains $gimbal '\bCAN\b' 'Gimbal module must not depend on CAN stepper transport.'
Assert-NotContains $fsus 'rtpa_mks_servo_can' 'FSUS module must not reuse the CAN stepper backend.'

Assert-Contains $gimbal 'gimbal_angle' 'Gimbal module must export a read-angle MSH command.'
Assert-Contains $gimbal 'gimbal_damp' 'Gimbal module must export a damping MSH command.'
Assert-Contains $gimbal 'gimbal_wheel' 'Gimbal module must export a wheel MSH command.'
Assert-Contains $gimbal 'gimbal_read' 'Gimbal module must export a read-param MSH command.'
Assert-Contains $gimbal 'gimbal_write' 'Gimbal module must export a write-param MSH command.'
Assert-Contains $gimbal 'gimbal_setid' 'Gimbal module must export a set-id MSH command.'
Assert-Contains $gimbal 'gimbal_baud' 'Gimbal module must export a set-baud MSH command.'
Assert-Contains $gimbal 'gimbal_clear' 'Gimbal module must export a clear-error MSH command.'
Assert-Contains $gimbal 'gimbal_estop_diag' 'Gimbal module must export an estop diagnostic MSH command.'
Assert-Contains $gimbal 'RTPA_GIMBAL_TOL_MDEG\s+2000' 'Gimbal settle tolerance must allow about 2 degrees so a servo that lands near target is not held in fault forever.'
Assert-Contains $gimbal 'RTPA_GIMBAL_SAFE_HEIGHT_MM\s+20' 'Gimbal module must define the low-height collision safety threshold at 20mm.'
Assert-Contains $gimbal 'RTPA_GIMBAL_SAFE_TILT_MIN_MDEG\s+0' 'Gimbal module must forbid negative tilt in the safety envelope.'
Assert-Contains $gimbal 'RTPA_GIMBAL_SAFE_PAN_LIMIT_MDEG\s+30000' 'Gimbal module must restrict pan to +/-30 degrees in the low-height safety envelope.'
Assert-Contains $gimbal 'rtpa_stepper_block\(\)' 'Gimbal safety guard must inspect the shared-memory stepper block for current height.'
Assert-Contains $gimbal 'RTPA_STEPPER_AXIS_LINEAR' 'Gimbal safety guard must read the linear height axis status.'
Assert-Contains $gimbal 'rtpa_gimbal_guard_target_locked' 'Gimbal module must centralize the collision guard in a dedicated helper.'
Assert-Contains $gimbal 'RTPA_GIMBAL_RESULT_BAD_PARAM' 'Unsafe gimbal targets must be rejected as bad parameters.'
Assert-Contains $gimbal 'target_mdeg < RTPA_GIMBAL_SAFE_TILT_MIN_MDEG' 'Tilt guard must reject targets below 0 degrees.'
Assert-Contains $gimbal 'rtpa_gimbal_abs32\(target_mdeg\)\s*>\s*RTPA_GIMBAL_SAFE_PAN_LIMIT_MDEG' 'Pan guard must reject angles beyond +/-30 degrees inside the safety envelope.'
Assert-Contains $gimbal 'actual_linear_um <= \(RTPA_GIMBAL_SAFE_HEIGHT_MM \* 1000\)' 'Safety envelope must engage when the height axis is at or below 20mm.'
Assert-Contains $gimbal 'g_axes\[i\]\.next_query_tick = now;' 'Gimbal init must defer servo communication to the gimbal poll thread.'
Assert-NotContains $gimbal 'if \(rtpa_fsus_servo_ping\(g_axes\[i\]\.servo_id, &online\) == RT_EOK\)' 'Gimbal init must not ping servos before the RTPA heartbeat thread starts.'
Assert-Contains $gimbal 'rtpa_gimbal_try_fallback_servo_id_locked' 'Gimbal module must provide a fallback raw-servo-id helper for a mislabeled tilt servo.'
Assert-Contains $gimbal 'RTPA_GIMBAL_AXIS_TILT[\s\S]*RTPA_GIMBAL_DEFAULT_TILT_ID[\s\S]*rtpa_fsus_servo_ping\(0U,\s*&online\)' 'Tilt fallback must probe raw servo ID 0 when the configured tilt ID does not reply.'
Assert-Contains $gimbal 'rtpa_gimbal_query_axis_locked[\s\S]*ret != RT_EOK[\s\S]*rtpa_gimbal_try_fallback_servo_id_locked\(axis_id\)[\s\S]*rtpa_fsus_servo_query_angle' 'Gimbal query must retry after a fallback servo-id remap.'
Assert-Contains $gimbal 'if\s*\(\s*g_axes\[i\]\.moving\s*\|\|[\s\S]*RTPA_GIMBAL_AXIS_FLAG_TARGET_PENDING[\s\S]*\)\s*\{\s*\(void\)rtpa_gimbal_query_axis_locked\(i,\s*RT_FALSE\);' 'Gimbal poll must not query idle serial servos automatically; a missing servo reply must not hold the gimbal lock forever at boot.'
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
