$ErrorActionPreference = 'Stop'

. (Join-Path $PSScriptRoot 'rtpa_test_paths.ps1')
$bspDir = Resolve-RtpaBspRoot -StartPath $PSScriptRoot
$stepperPath = Join-Path $bspDir 'applications\rtpa_stepper.c'
$mksPath = Join-Path $bspDir 'applications\rtpa_mks_servo_can.c'
$mksHeaderPath = Join-Path $bspDir 'applications\rtpa_mks_servo_can.h'
$stepper = Get-Content $stepperPath -Raw
$mks = Get-Content $mksPath -Raw
$mksHeader = Get-Content $mksHeaderPath -Raw

if ($stepper -notmatch '#define\s+RTPA_MKS_LINEAR_NO_PROGRESS_MIN_DELTA_COUNTS\s+64LL') {
    throw 'Linear no-progress detection must ignore sub-tolerance 0/1-count feedback jitter.'
}

$progressStart = $stepper.IndexOf('static void rtpa_stepper_update_progress_locked')
if ($progressStart -lt 0) {
    throw 'Stepper progress function is missing.'
}

$progressEnd = $stepper.IndexOf('static rt_uint32_t rtpa_stepper_stop_locked', $progressStart)
if ($progressEnd -lt 0) {
    throw 'Stepper progress function end marker is missing.'
}

$progress = $stepper.Substring($progressStart, $progressEnd - $progressStart)
$linearStart = $progress.IndexOf('if ((motor_id == RTPA_STEPPER_MOTOR_LINEAR) && motor->linear_blind_move)')
if ($linearStart -lt 0) {
    throw 'Linear blind completion block is missing.'
}

$linear = $progress.Substring($linearStart)
if ($linear -notmatch 'progress_delta\s*<\s*RTPA_MKS_LINEAR_NO_PROGRESS_MIN_DELTA_COUNTS') {
    throw 'Linear no-progress check must use the dedicated 64-count jitter threshold.'
}

if ($linear -notmatch 'else\s*\{\s*motor->linear_no_progress_check_tick\s*=\s*now\s*\+\s*rt_tick_from_millisecond') {
    throw 'A failed no-progress feedback read must re-arm the diagnostic check instead of disabling it.'
}

$forceStart = $stepper.IndexOf('static int mks_force_clear_axis')
if ($forceStart -lt 0) {
    throw 'Force-clear diagnostic helper is missing.'
}

$forceEnd = $stepper.IndexOf('static int mks_stall0', $forceStart)
if ($forceEnd -lt 0) {
    throw 'Force-clear diagnostic helper end marker is missing.'
}

$forceBlock = $stepper.Substring($forceStart, $forceEnd - $forceStart)
if ($forceBlock -notmatch 'rtpa_mks_servo_can_clear_stall') {
    throw 'Force-clear diagnostic must send the MKS clear-stall command directly.'
}

if ($forceBlock -match 'rtpa_mks_servo_can_read_stall_status') {
    throw 'Force-clear diagnostic must remain usable when the protected node cannot answer a 0x3E status query.'
}

if ($forceBlock -notmatch 'if\s*\(\s*\(clear_ret\s*==\s*RT_EOK\)\s*&&\s*\(enable_ret\s*==\s*RT_EOK\)') {
    throw 'Force-clear success must include clear_ret; a failed 3DH clear cannot be reported as recovered.'
}

if ($stepper -notmatch 'MSH_CMD_EXPORT\(mks_force_clear1,\s*force clear MKS node2 driver stall/error\)') {
    throw 'MSH must export the node2 force-clear diagnostic command.'
}

if ($stepper -notmatch 'RTPA_MKS_LINEAR_SAFE_RECOVER_ERROR_LIMIT[\s\S]{0,220}RTPA_MKS_LINEAR_TARGET_TOLERANCE_UM[\s\S]{0,220}RTPA_MKS_POSITION_ERROR_COUNTS_PER_REV[\s\S]{0,220}RTPA_MKS_LINEAR_UM_PER_REV') {
    throw 'Safe node2 recovery must derive its 39H gate from the 0.1 mm tolerance.'
}
$safeErrorCounts = [math]::Floor(100L * 51200L / 10000L)
if ($safeErrorCounts -ne 512) {
    throw "Safe node2 recovery tolerance must equal 512 39H counts, got $safeErrorCounts."
}

$safeStart = $stepper.IndexOf('static int mks_safe_recover1')
if ($safeStart -lt 0) {
    throw 'Fail-closed mks_safe_recover1 helper is missing.'
}

$safeEnd = $stepper.IndexOf('MSH_CMD_EXPORT(mks_safe_recover1', $safeStart)
if ($safeEnd -lt 0) {
    throw 'Fail-closed mks_safe_recover1 export is missing.'
}

$safeBlock = $stepper.Substring($safeStart, $safeEnd - $safeStart)
if ($mksHeader -notmatch 'rtpa_mks_servo_can_transaction_begin' -or
    $mksHeader -notmatch 'rtpa_mks_servo_can_transaction_end' -or
    $mks -notmatch 'int\s+rtpa_mks_servo_can_transaction_begin' -or
    $mks -notmatch 'void\s+rtpa_mks_servo_can_transaction_end') {
    throw 'MKS CAN driver must expose a recursive transaction guard for multi-command recovery.'
}
foreach ($required in @(
    'rtpa_mks_servo_can_read_run_status',
    'rtpa_mks_servo_can_read_position_error',
    'rtpa_mks_servo_can_read_stall_status',
    'rtpa_mks_servo_can_clear_stall',
    'rtpa_mks_servo_can_enable',
    'RTPA_MKS_LINEAR_SAFE_RECOVER_ERROR_LIMIT'
)) {
    if ($safeBlock -notmatch [regex]::Escape($required)) {
        throw "Safe node2 recovery is missing required gate/action: $required"
    }
}

if ($safeBlock -match 'rtpa_stepper_reboot_driver_locked') {
    throw 'Safe node2 recovery must never fall back to a driver soft reboot.'
}

$zeroInvalidate = $safeBlock.IndexOf('axis->zero_valid = RT_FALSE;')
$firstCanRead = $safeBlock.IndexOf('rtpa_mks_servo_can_read_run_status')
$firstUnlock = $safeBlock.IndexOf('rtpa_stepper_unlock();')
$transactionBegin = $safeBlock.IndexOf('rtpa_mks_servo_can_transaction_begin')
$transactionEnd = $safeBlock.LastIndexOf('rtpa_mks_servo_can_transaction_end')
$stateCommitLock = $safeBlock.LastIndexOf('rtpa_stepper_lock();')
if (($zeroInvalidate -lt 0) -or ($firstCanRead -lt 0) -or ($zeroInvalidate -gt $firstCanRead)) {
    throw 'Safe recovery must invalidate the old height zero before the first CAN query.'
}
if (($firstUnlock -lt 0) -or ($firstUnlock -gt $firstCanRead)) {
    throw 'Safe recovery must release the global stepper lock before blocking CAN queries.'
}
if (($transactionBegin -lt 0) -or ($transactionBegin -lt $firstUnlock) -or
    ($transactionBegin -gt $firstCanRead)) {
    throw 'Safe recovery must acquire the MKS transaction guard after releasing state lock and before CAN I/O.'
}
if (($transactionEnd -lt 0) -or ($stateCommitLock -lt 0) -or
    ($transactionEnd -gt $stateCommitLock)) {
    throw 'Safe recovery must release the MKS transaction guard before reacquiring the stepper state lock.'
}
if ($safeBlock -match 'rtpa_stepper_hw_init_locked') {
    throw 'Safe recovery must not initialize CAN while holding the global stepper state lock.'
}
if ($safeBlock -notmatch 'rtpa_mks_servo_can_init') {
    throw 'Safe recovery must initialize CAN inside the lock-free MKS transaction.'
}

if ($safeBlock -notmatch 'axis->recovering\s*=\s*RT_TRUE') {
    throw 'Safe recovery must mark the axis recovering while the global lock is released.'
}
if ($safeBlock -notmatch 'axis->recovering\s*=\s*RT_FALSE') {
    throw 'Safe recovery must clear the recovering state on completion.'
}
if ($safeBlock -notmatch 'return\s+success\s*\?\s*RT_EOK\s*:\s*-RT_ERROR') {
    throw 'Safe recovery MSH return code must report failure as nonzero.'
}
if ($safeBlock -notmatch 'enable_status_ret\s*==\s*RT_EOK' -or
    $safeBlock -notmatch 'error_after_ret\s*==\s*RT_EOK' -or
    $safeBlock -notmatch 'error_after_magnitude\s*<=') {
    throw 'Safe recovery success must verify enable readback and post-enable following error.'
}
if ($safeBlock -notmatch 'axis->recover_fail_count\+\+' -or
    $safeBlock -notmatch 'axis->recover_count\+\+') {
    throw 'Safe recovery must record both failed and successful recovery attempts.'
}

if ($safeBlock -notmatch 'if\s*\(\s*!success\s*\)\s*\{[\s\S]*rtpa_mks_servo_can_enable\(&cfg,\s*RT_FALSE\)') {
    throw 'Every failed safe-recovery transaction must make one best-effort disable attempt.'
}

if ($stepper -notmatch 'rt_uint32_t\s+recovery_generation;') {
    throw 'Each stepper axis must track a recovery generation token.'
}
if ($safeBlock -notmatch 'recovery_generation\s*=\s*\+\+axis->recovery_generation') {
    throw 'Safe recovery must capture a new generation token before releasing the state lock.'
}
if ($safeBlock -notmatch 'axis->recovery_generation\s*!=\s*recovery_generation') {
    throw 'Safe recovery must reject a stale commit after a concurrent stop.'
}
if ($safeBlock -notmatch 'if\s*\(cancelled\)[\s\S]*else\s+if\s*\(success\)') {
    throw 'A cancelled recovery must use a dedicated state branch before the success branch.'
}

$stopStart = $stepper.IndexOf('static rt_uint32_t rtpa_stepper_stop_locked')
$stopEnd = $stepper.IndexOf('static rt_uint32_t rtpa_stepper_enable_locked', $stopStart)
if (($stopStart -lt 0) -or ($stopEnd -lt 0)) {
    throw 'Public stepper stop function is missing.'
}
$stopBlock = $stepper.Substring($stopStart, $stopEnd - $stopStart)
if ($stepper -notmatch 'static void rtpa_stepper_cancel_recovery_locked[\s\S]*recovery_generation\+\+') {
    throw 'Stepper stop must have a locked helper that invalidates an active recovery token.'
}
$cancelIndex = $stopBlock.IndexOf('rtpa_stepper_cancel_recovery_locked(motor_id)')
$initIndex = $stopBlock.IndexOf('rtpa_stepper_hw_init_locked')
$dispatchIndex = $stopBlock.IndexOf('rtpa_mks_servo_can_stop')
if (($cancelIndex -lt 0) -or ($initIndex -lt 0) -or ($dispatchIndex -lt 0) -or
    ($cancelIndex -gt $initIndex) -or ($initIndex -gt $dispatchIndex)) {
    throw 'Every stop path must cancel recovery, initialize CAN without prepare, then dispatch CAN stop.'
}

if ($stepper -notmatch 'static rt_bool_t rtpa_stepper_recovery_busy_locked') {
    throw 'Stepper state-changing operations need one shared recovery-busy guard.'
}

$guardedFunctions = @(
    @('static rt_uint32_t rtpa_stepper_clear_driver_error_locked', 'static rt_bool_t rtpa_stepper_probe_axis_online_locked'),
    @('static rt_uint32_t rtpa_stepper_enable_locked', 'static rt_uint32_t rtpa_stepper_move_counts_locked'),
    @('static rt_uint32_t rtpa_stepper_move_counts_locked', 'static rt_uint32_t rtpa_stepper_home_locked'),
    @('static rt_uint32_t rtpa_stepper_home_locked', 'static rt_uint32_t rtpa_stepper_set_zero_locked'),
    @('static rt_uint32_t rtpa_stepper_set_zero_locked', 'static rt_uint32_t rtpa_stepper_read_pos_locked'),
    @('static rt_uint32_t rtpa_stepper_read_pos_locked', 'int rtpa_stepper_move')
)

foreach ($markers in $guardedFunctions) {
    $start = $stepper.LastIndexOf($markers[0])
    $end = $stepper.IndexOf($markers[1], $start + 1)
    if (($start -lt 0) -or ($end -lt 0)) {
        throw "Recovery-busy guarded function markers are missing: $($markers[0])"
    }
    $block = $stepper.Substring($start, $end - $start)
    if ($block -notmatch 'rtpa_stepper_recovery_busy_locked') {
        throw "State-changing function must reject while recovery is active: $($markers[0])"
    }
}

if ($mksHeader -notmatch 'rtpa_mks_servo_can_read_stall_diagnostic') {
    throw 'MKS header must expose the read-only raw 3EH diagnostic.'
}
$stallDiagStart = $mks.IndexOf('int rtpa_mks_servo_can_read_stall_diagnostic')
$stallDiagEnd = $mks.IndexOf('int rtpa_mks_servo_can_clear_stall', $stallDiagStart)
if (($stallDiagStart -lt 0) -or ($stallDiagEnd -lt 0)) {
    throw 'Raw 3EH diagnostic implementation is missing.'
}
$stallDiagBlock = $mks.Substring($stallDiagStart, $stallDiagEnd - $stallDiagStart)
foreach ($required in @('RTPA_MKS_CMD_READ_STALL', 'rtpa_mks_send_checked', 'stall-rx-any')) {
    if ($stallDiagBlock -notmatch [regex]::Escape($required)) {
        throw "Raw 3EH diagnostic is missing: $required"
    }
}
if ($stallDiagBlock -match 'RTPA_MKS_CMD_CLEAR_STALL|rtpa_mks_servo_can_enable|rtpa_mks_servo_can_move') {
    throw 'Raw 3EH diagnostic must not clear, enable, or move the motor.'
}
if ($stepper -notmatch 'MSH_CMD_EXPORT\(mks_stallraw1,\s*diagnose MKS node2 raw 3EH response\)') {
    throw 'MSH must export the read-only mks_stallraw1 diagnostic.'
}

if ($mksHeader -notmatch 'rtpa_mks_servo_can_clear_stall_once') {
    throw 'MKS header must expose the single-attempt 3DH clear operation.'
}
$clearOnceStart = $mks.IndexOf('int rtpa_mks_servo_can_clear_stall_once')
$clearOnceEnd = $mks.IndexOf('int rtpa_mks_servo_can_clear_stall(', $clearOnceStart)
if (($clearOnceStart -lt 0) -or ($clearOnceEnd -lt 0)) {
    throw 'Single-attempt 3DH clear implementation is missing.'
}
$clearOnceBlock = $mks.Substring($clearOnceStart, $clearOnceEnd - $clearOnceStart)
foreach ($required in @(
    'RTPA_MKS_CMD_CLEAR_STALL',
    'rtpa_mks_send_checked_once_locked',
    'rtpa_mks_read_frame',
    'rtpa_mks_checksum',
    'cfg->node_id != 2U',
    'rxmsg.len != 3U',
    'rxmsg.data[0] != RTPA_MKS_CMD_CLEAR_STALL',
    'rxmsg.data[1] != 1U',
    'rxmsg.data[2] != 0x40U',
    'clear-stall-once-ack'
)) {
    if ($clearOnceBlock -notmatch [regex]::Escape($required)) {
        throw "Single-attempt 3DH clear is missing: $required"
    }
}
if (([regex]::Matches($clearOnceBlock, 'payload\[0\]\s*=\s*RTPA_MKS_CMD_CLEAR_STALL')).Count -ne 1 -or
    ([regex]::Matches($clearOnceBlock, 'rtpa_mks_send_checked_once_locked\s*\(')).Count -ne 1) {
    throw 'Single-attempt 3DH clear must prepare exactly one clear-stall command.'
}
if ($clearOnceBlock -match 'rtpa_mks_send_checked\s*\(|rtpa_mks_send_checked_with_status|rtpa_mks_recover_can_locked|rtpa_mks_servo_can_(enable|move|home|reboot)\s*\(') {
    throw 'Single-attempt 3DH clear must not retry, recover CAN, enable, move, home, or reboot.'
}

$clearRawStart = $stepper.IndexOf('static int mks_clear_stall_once1')
$clearRawEnd = $stepper.IndexOf('static int mks_clear0', $clearRawStart)
if (($clearRawStart -lt 0) -or ($clearRawEnd -lt 0)) {
    throw 'Fail-closed mks_clear_stall_once1 MSH helper is missing.'
}
$clearRawBlock = $stepper.Substring($clearRawStart, $clearRawEnd - $clearRawStart)
if ($stepper -notmatch '#define\s+RTPA_MKS_CLEAR_STALL_PREFLIGHT_SETTLE_MS\s+10U') {
    throw 'Single-attempt 3DH preflight must give consecutive F1H/3AH reads a bounded settle interval.'
}
foreach ($required in @(
    'rtpa_motion_external_motion_allowed',
    'rtpa_stepper_lock',
    'axis->moving',
    'axis->homing',
    'axis->recovering',
    'rtpa_mks_servo_can_read_run_status',
    'run_status != RTPA_MKS_RUN_STATUS_STOPPED',
    'rt_uint8_t enabled_status = 1U',
    'rtpa_mks_servo_can_read_enable_status',
    'enabled_status != 0U',
    'rtpa_mks_servo_can_clear_stall_once'
)) {
    if ($clearRawBlock -notmatch [regex]::Escape($required)) {
        throw "mks_clear_stall_once1 is missing its fail-closed gate/action: $required"
    }
}
$runReadIndex = $clearRawBlock.IndexOf('rtpa_mks_servo_can_read_run_status')
$settleIndex = $clearRawBlock.IndexOf('rt_thread_mdelay(RTPA_MKS_CLEAR_STALL_PREFLIGHT_SETTLE_MS)')
$enableReadIndex = $clearRawBlock.IndexOf('rtpa_mks_servo_can_read_enable_status')
if (($runReadIndex -lt 0) -or ($settleIndex -lt 0) -or ($enableReadIndex -lt 0) -or
    ($runReadIndex -gt $settleIndex) -or ($settleIndex -gt $enableReadIndex)) {
    throw 'mks_clear_stall_once1 must settle between the F1H stopped and 3AH disabled reads.'
}
if (([regex]::Matches($clearRawBlock, 'rtpa_mks_servo_can_clear_stall_once')).Count -ne 1) {
    throw 'mks_clear_stall_once1 must dispatch the single-attempt 3DH clear exactly once.'
}
if ($clearRawBlock -match 'rtpa_mks_servo_can_clear_stall\s*\(|rtpa_mks_servo_can_(enable|move|home|reboot)\s*\(|mks_force_clear|RTPA_MKS_CMD_(MOVE|HOME|REBOOT)') {
    throw 'mks_clear_stall_once1 must not enter recovery, enable, move, home, or reboot paths.'
}
if ($stepper -notmatch 'MSH_CMD_EXPORT\(mks_clear_stall_once1,\s*clear MKS node2 stall once while stopped and disabled\)') {
    throw 'MSH must export the confirmed single-attempt node2 3DH clear command.'
}

$delayIndex = $safeBlock.IndexOf('rt_thread_mdelay')
$finalLockIndex = $safeBlock.LastIndexOf('rtpa_stepper_lock();')
if (($delayIndex -ge 0) -and ($finalLockIndex -ge 0) -and ($delayIndex -gt $finalLockIndex)) {
    throw 'Safe recovery delay must execute outside the global stepper lock.'
}

Write-Host 'Linear force-clear and no-progress static tests passed.'
