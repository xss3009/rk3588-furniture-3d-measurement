$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$stepperPath = Join-Path $root 'applications/rtpa_stepper.c'
$mksPath = Join-Path $root 'applications/rtpa_mks_servo_can.c'
$headerPath = Join-Path $root 'applications/rtpa_mks_servo_can.h'
$stepper = Get-Content -Raw -LiteralPath $stepperPath
$mks = Get-Content -Raw -LiteralPath $mksPath
$header = Get-Content -Raw -LiteralPath $headerPath

function Get-Slice(
    [string]$Text,
    [string]$Start,
    [string]$End,
    [string]$Description
) {
    $startIndex = $Text.LastIndexOf($Start)
    if ($startIndex -lt 0) { throw "$Description start marker is missing." }
    $endIndex = $Text.IndexOf($End, $startIndex + $Start.Length)
    if ($endIndex -lt 0) { throw "$Description end marker is missing." }
    return $Text.Substring($startIndex, $endIndex - $startIndex)
}

$replyMode = Get-Slice $mks `
    'int rtpa_mks_servo_can_set_reply_mode_confirmed' `
    'int rtpa_mks_servo_can_set_reply_mode(' `
    '8CH reply-mode setter'
if ($replyMode -match 'ret\s*==\s*-RT_ETIMEOUT[\s\S]{0,300}return\s+RT_EOK') {
    throw '8CH timeout must not be accepted as a confirmed reply-mode transition.'
}
if ($replyMode -notmatch 'status\s*!=\s*1U[\s\S]{0,180}return\s+-RT_ERROR') {
    throw '8CH mode changes must require the driver success ACK status=1.'
}

if ($header -notmatch 'rtpa_mks_servo_can_discard_home_events') {
    throw 'The CAN API must expose a non-commanding delayed-91H discard operation.'
}
$discard = Get-Slice $mks `
    'int rtpa_mks_servo_can_discard_home_events' `
    'int rtpa_mks_servo_can_take_home_event' `
    'delayed 91H discard helper'
if ($discard -notmatch 'rtpa_mks_drain_rx_locked[\s\S]*g_home_event_mask\s*=\s*0U') {
    throw 'Delayed 91H discard must drain hardware/FIFO frames before clearing every queued event bit.'
}

if ($stepper -notmatch '\bhome_active_report_enabled\b') {
    throw 'Stepper state must track whether this HOME owns temporary active reporting.'
}
$restore = Get-Slice $stepper `
    'static rt_bool_t rtpa_stepper_restore_normal_reply_mode_locked' `
    'static void rtpa_stepper_fail_motion_locked' `
    'HOME reply-mode restore helper'
$preDrain = $restore.IndexOf('rtpa_mks_servo_can_discard_home_events')
$mode00 = $restore.IndexOf('rtpa_mks_servo_can_restore_home_reply_mode_once')
$postDrain = $restore.IndexOf('rtpa_mks_servo_can_discard_home_events', $preDrain + 1)
$clearOwned = [regex]::Matches(
    $restore,
    'motor->home_active_report_enabled\s*=\s*RT_FALSE').Count
if (($preDrain -lt 0) -or ($mode00 -le $preDrain) -or
    ($postDrain -le $mode00) -or ($clearOwned -lt 1)) {
    throw 'HOME restore must drain old 91H, make one dedicated 8CH 01/00 attempt, and clear temporary ownership.'
}
if ($restore -match 'rtpa_stepper_set_reply_mode_locked|rtpa_mks_servo_can_set_reply_mode_confirmed') {
    throw 'HOME restore must not enter the generic retrying/confirmed reply-mode path.'
}
if ($restore -notmatch 'ret\s*==\s*-RT_ETIMEOUT[\s\S]{0,500}rtpa_stepper_invalidate_reply_mode_locked[\s\S]{0,300}home_active_report_enabled\s*=\s*RT_FALSE[\s\S]{0,500}return\s+RT_TRUE') {
    throw 'A missing HOME mode00 ACK must leave cache/ownership unknown and must not block established HOME evidence.'
}

$homeCommand = Get-Slice $stepper `
    'static rt_uint32_t rtpa_stepper_home_locked' `
    'static rt_uint32_t rtpa_stepper_set_zero_locked' `
    'HOME command'
$workMode = $homeCommand.IndexOf('rtpa_mks_servo_can_set_work_mode')
if ($workMode -lt 0) {
    throw 'Linear HOME is missing the 82H work-mode setup.'
}
$owned = $homeCommand.IndexOf('motor->home_active_report_enabled = RT_TRUE', $workMode)
if ($owned -le $workMode) { throw 'Linear HOME must claim active-report cleanup ownership after 82H.' }
$active = $homeCommand.IndexOf('"home-active-report"', $owned)
if ($active -le $owned) { throw 'Linear HOME must send active 8CH after claiming cleanup ownership.' }
$homeParams = $homeCommand.IndexOf('rtpa_mks_servo_can_set_home_params', $active)
if ($homeParams -le $active) { throw 'Linear HOME is missing 90H after ACKed active reporting.' }
$persistDelay = $homeCommand.IndexOf('rt_thread_mdelay(RTPA_MKS_HOME_PARAM_APPLY_DELAY_MS)', $homeParams)
if ($persistDelay -le $homeParams) { throw 'Linear HOME is missing the persistence delay after 90H.' }
$configuredGuard = $homeCommand.IndexOf('if (!motor->home_limit_configured_this_boot)', $persistDelay)
if ($configuredGuard -le $persistDelay) { throw 'Linear HOME is missing the per-boot configured guard.' }
$homeLimitRead = $homeCommand.IndexOf('rtpa_mks_servo_can_read_home_limit_once', $configuredGuard)
if ($homeLimitRead -le $configuredGuard) { throw 'Linear HOME must read persisted 94H inside the unconfigured branch.' }
$attemptedGuard = $homeCommand.IndexOf('if (motor->home_limit_write_attempted_this_boot)', $homeLimitRead)
$attemptedLatch = $homeCommand.IndexOf('motor->home_limit_write_attempted_this_boot = RT_TRUE', $attemptedGuard)
$homeLimitWrite = $homeCommand.IndexOf('rtpa_mks_servo_can_set_home_limit_once', $attemptedLatch)
$ackGate = $homeCommand.IndexOf('home_limit_status != 1U', $homeLimitWrite)
$configuredLatch = $homeCommand.IndexOf('motor->home_limit_configured_this_boot = RT_TRUE', $ackGate)
if (($configuredGuard -le $persistDelay) -or ($attemptedGuard -le $configuredGuard) -or
    ($attemptedLatch -le $attemptedGuard) -or ($homeLimitWrite -le $attemptedLatch) -or
    ($ackGate -le $homeLimitWrite) -or ($configuredLatch -le $ackGate)) {
    throw 'Linear HOME must read first, reject a prior uncertain attempt, latch attempted before one 94H write, then latch configured only after status=1.'
}
$homeStatusRead = $homeCommand.IndexOf('rtpa_mks_servo_can_read_home_status', $configuredLatch)
if ($homeStatusRead -le $configuredLatch) { throw 'Linear HOME is missing the post-94H pre-command 3BH snapshot.' }
$writeGate = $homeCommand.Substring($configuredGuard, $homeStatusRead - $configuredGuard)
if ($writeGate -notmatch 'if\s*\(motor->home_limit_write_attempted_this_boot\)[\s\S]*goto\s+linear_home_failed' -or
    $writeGate -notmatch 'if\s*\(\(ret\s*!=\s*RT_EOK\)\s*\|\|\s*\(home_limit_status\s*!=\s*1U\)\)[\s\S]*goto\s+linear_home_failed') {
    throw 'A prior uncertain 94H attempt or a missing status=1 ACK must fail before 3BH, active 8CH, and 91H.'
}
if ([regex]::Matches($homeCommand, 'rtpa_mks_servo_can_read_home_limit_once\s*\(').Count -ne 1 -or
    [regex]::Matches($homeCommand, 'rtpa_mks_servo_can_set_home_limit_once\s*\(').Count -ne 1) {
    throw 'Linear HOME must use one persisted 94H read and one guarded physical write call site.'
}
if ($homeCommand -notmatch 'rtpa_mks_servo_can_read_home_limit_once[\s\S]{0,700}if\s*\(ret\s*!=\s*RT_EOK\)[\s\S]{0,500}goto\s+linear_home_failed[\s\S]{0,700}(?:\(\s*rt_int64_t\s*\)\s*)?persisted_home_offset\s*==\s*RTPA_MKS_LINEAR_HOME_RETRACE_COUNTS[\s\S]{0,500}persisted_home_current_ma\s*==\s*RTPA_MKS_LINEAR_HOME_CURRENT_MA[\s\S]{0,700}home_limit_configured_this_boot\s*=\s*RT_TRUE') {
    throw 'A matching persisted 512/800 readback must skip the 94H write and mark this boot configured.'
}
$homeDispatch = $homeCommand.IndexOf('rtpa_mks_servo_can_home_once', $active)
if ($homeDispatch -le $active) { throw 'Linear HOME is missing the single 91H after active-report setup.' }
$activeCall = $homeCommand.LastIndexOf('ret = rtpa_stepper_set_reply_mode_locked', $active)
if (($activeCall -le $owned) -or ($activeCall -ge $active)) { throw 'Linear HOME active 8CH call is missing.' }
$activeReplyGate = $homeCommand.Substring($activeCall, $homeParams - $activeCall)
if ($activeReplyGate -notmatch 'ret\s*=\s*rtpa_stepper_set_reply_mode_locked\s*\(\s*motor_id\s*,\s*RT_TRUE\s*,\s*RT_TRUE\s*,\s*RT_FALSE\s*,\s*RT_FALSE\s*,\s*"home-active-report"\s*\)\s*;\s*if\s*\(\s*ret\s*!=\s*RT_EOK\s*\)\s*\{[\s\S]*?goto\s+linear_home_failed\s*;') {
    throw 'Linear HOME must route an active 8CH failure to linear_home_failed before 90H/94H/3BH/91H.'
}
if ($homeCommand -match '"home-config-read"') {
    throw 'Linear HOME must not switch back to mode00 before 90H/94H/3BH.'
}
$homeStatusGate = $homeCommand.Substring($homeStatusRead, $homeDispatch - $homeStatusRead)
if ($homeStatusGate -notmatch 'if\s*\(precommand_home_status_valid\)[\s\S]*else[\s\S]*goto\s+linear_home_failed') {
    throw 'Linear HOME must fail closed before 91H when the pre-command 3BH snapshot is unavailable.'
}
if ($homeCommand -notmatch 'rtpa_stepper_set_reply_mode_locked\(motor_id,\s*RT_TRUE,\s*RT_TRUE,\s*RT_FALSE,\s*RT_FALSE,\s*"home-active-report"') {
    throw 'Linear HOME must force a physical reply=1 active=1 transaction.'
}
$failedLabel = $homeCommand.IndexOf('linear_home_failed:')
if ($failedLabel -lt 0) { throw 'Linear HOME synchronous failure label is missing.' }
$failedRestore = $homeCommand.IndexOf('rtpa_stepper_restore_normal_reply_mode_locked', $failedLabel)
if ($failedRestore -le $failedLabel) { throw 'Linear HOME failure path is missing mode00 restoration.' }
$failedClear = $homeCommand.IndexOf('motor->homing = RT_FALSE', $failedLabel)
if ($failedClear -le $failedRestore) {
    throw 'Every synchronous HOME setup/91H failure must restore mode00 before clearing homing/busy.'
}

$completion = Get-Slice $stepper `
    'static rt_bool_t rtpa_stepper_complete_linear_home_locked' `
    'static rt_bool_t rtpa_stepper_recover_driver_locked' `
    'successful linear HOME completion'
if ($completion -notmatch 'rtpa_stepper_restore_normal_reply_mode_locked[\s\S]{0,900}return\s+RT_TRUE') {
    throw 'Successful HOME must attempt one mode00 cleanup after correlated evidence and before completion.'
}
$rearm = Get-Slice $stepper `
    'static rt_bool_t rtpa_stepper_rearm_home_endpoint_locked' `
    'static rt_bool_t rtpa_stepper_complete_linear_home_locked' `
    'linear HOME endpoint rearm'
if ($rearm -notmatch 'rtpa_stepper_restore_normal_reply_mode_locked') {
    throw 'HOME endpoint rearm must use the single drain/restore owner transition.'
}
if ($rearm -match 'rtpa_stepper_set_reply_mode_locked') {
    throw 'HOME endpoint rearm must not send a separate mode00 before the success restore path.'
}
if ($restore -notmatch 'if\s*\(\s*!motor->home_active_report_enabled\s*\)[\s\S]{0,120}return\s+RT_TRUE' -or
    $restore -notmatch 'motor->home_active_report_enabled\s*=\s*RT_FALSE') {
    throw 'The single HOME mode00 owner must guard and clear active-report ownership.'
}
if ($restore -match 'provisional 8CH|accepted provisionally') {
    throw 'HOME restore must never describe a generation-zero provisional mode00 result as restored.'
}
$completionRestore = $completion.IndexOf('rtpa_stepper_restore_normal_reply_mode_locked')
$completionRestoreFailure = $completion.IndexOf('return RT_FALSE', $completionRestore)
$completionSuccess = $completion.LastIndexOf('return RT_TRUE')
if (($completionRestore -lt 0) -or ($completionRestoreFailure -le $completionRestore) -or
    ($completionSuccess -le $completionRestoreFailure)) {
    throw 'HOME success must still reject a hard mode00 cleanup error before its success return.'
}
if ($completion -match 'home_active_report_enabled\s*=\s*RT_FALSE') {
    throw 'HOME completion must leave active-report ownership to the ACK-confirming restore helper.'
}
$runStatus = Get-Slice $stepper `
    'static rt_bool_t rtpa_stepper_linear_home_run_status_update_locked' `
    'static void rtpa_stepper_update_progress_locked' `
    'linear HOME run-status completion gate'
if ($runStatus -notmatch 'if\s*\(rtpa_stepper_complete_linear_home_locked\(motor_id\)\)\s*\{[\s\S]{0,180}rtpa_stepper_finish_home_locked\(motor_id\)') {
    throw 'HOME may clear busy and publish zero_valid/OK only after strict evidence and the one-shot mode00 cleanup attempt.'
}
$fail = Get-Slice $stepper `
    'static void rtpa_stepper_fail_motion_locked' `
    'static void rtpa_stepper_abort_motion_locked' `
    'HOME protocol failure/timeout exit'
$failStop = $fail.IndexOf('rtpa_mks_servo_can_stop')
$failRestore = $fail.IndexOf('rtpa_stepper_restore_normal_reply_mode_locked')
$failClear = $fail.IndexOf('motor->homing = RT_FALSE')
if (($failStop -lt 0) -or ($failRestore -le $failStop) -or ($failClear -le $failRestore)) {
    throw 'HOME protocol failure/timeout must STOP, restore mode00, then clear homing/busy.'
}
$failRestoreGate = $fail.Substring($failRestore, $failClear - $failRestore)
if ($failRestoreGate -match 'motor->(?:moving|homing)\s*=\s*RT_TRUE' -or
    $fail -notmatch '!reply_mode_restored[\s\S]{0,700}last_result\s*=\s*RTPA_STEPPER_RESULT_HW_ERROR[\s\S]{0,400}latch fault-idle[\s\S]{0,400}motor->moving\s*=\s*RT_FALSE[\s\S]{0,160}motor->homing\s*=\s*RT_FALSE') {
    throw 'Protocol failure must publish a stable HOME fault/idle state after a hard cleanup failure.'
}
if ($fail -match 'home_active_report_enabled\s*=\s*RT_FALSE') {
    throw 'Protocol failure must not clear active-report ownership outside the strict restore helper.'
}

$abort = Get-Slice $stepper `
    'static void rtpa_stepper_abort_motion_locked' `
    'static void rtpa_stepper_clear_home_fallback_locked' `
    'HOME abort exit'
if ($abort -notmatch 'was_homing[\s\S]{0,300}rtpa_stepper_fail_motion_locked[\s\S]{0,120}return') {
    throw 'A HOME abort must route through the failure path that restores mode00.'
}

$stop = Get-Slice $stepper `
    'static rt_uint32_t rtpa_stepper_stop_locked' `
    'static rt_uint32_t rtpa_stepper_enable_locked' `
    'explicit STOP exit'
$stopDispatch = $stop.IndexOf('rtpa_mks_servo_can_stop')
$stopRestore = $stop.IndexOf('rtpa_stepper_restore_normal_reply_mode_locked')
$stopClear = $stop.IndexOf('motor->homing = RT_FALSE')
if (($stopDispatch -lt 0) -or ($stopRestore -le $stopDispatch) -or ($stopClear -le $stopRestore)) {
    throw 'Explicit STOP during HOME must restore mode00 before clearing homing/busy.'
}
$stopRestoreGate = $stop.Substring($stopRestore, $stopClear - $stopRestore)
if ($stopRestoreGate -match 'motor->(?:moving|homing)\s*=\s*RT_TRUE' -or
    $stop -notmatch '!reply_mode_restored[\s\S]{0,700}last_result\s*=\s*RTPA_STEPPER_RESULT_HW_ERROR[\s\S]{0,400}latch HOME fault-idle[\s\S]{0,400}motor->moving\s*=\s*RT_FALSE[\s\S]{0,160}motor->homing\s*=\s*RT_FALSE') {
    throw 'Explicit STOP must publish a stable HOME fault/idle state after a hard cleanup failure.'
}
if ($stop -match 'home_active_report_enabled\s*=\s*RT_FALSE') {
    throw 'Explicit STOP must not clear active-report ownership outside the strict restore helper.'
}

$physicalMode00Pattern = 'rtpa_mks_servo_can_restore_home_reply_mode_once\s*\('
$homeLifecycle = @(
    $restore,
    $homeCommand,
    $rearm,
    $completion,
    $fail,
    $abort,
    $stop
) -join "`n"
$physicalMode00CallSites = [regex]::Matches(
    $homeLifecycle,
    $physicalMode00Pattern).Count
if ($physicalMode00CallSites -ne 1) {
    throw "HOME lifecycle must contain exactly one dedicated one-shot mode00 call site; found $physicalMode00CallSites."
}

$prepare = Get-Slice $stepper `
    'static rt_uint32_t rtpa_stepper_prepare_motor_locked_ex' `
    'static rt_uint32_t rtpa_stepper_prepare_motor_locked' `
    'normal motion prepare'
$prepareMode = $prepare.IndexOf('rtpa_stepper_set_reply_mode_locked')
$prepareFastReturn = $prepare.IndexOf('if (motor->initialized')
if (($prepareMode -lt 0) -or ($prepareMode -gt $prepareFastReturn)) {
    throw 'Normal mode00 ACK must be confirmed even on the initialized fast path before any F5.'
}
if ($prepare -notmatch 'rtpa_stepper_set_reply_mode_locked\(motor_id,\s*RT_TRUE,\s*RT_FALSE,\s*RT_TRUE') {
    throw 'Normal prepare may reuse only a generation-matched reply=1 active=0 cache.'
}
if ($prepare -notmatch 'if\s*\(ret\s*!=\s*RT_EOK\)[\s\S]{0,900}return\s+RTPA_STEPPER_RESULT_HW_ERROR') {
    throw 'Normal prepare must fail closed before F5 when mode00 restoration is unconfirmed.'
}

$move = Get-Slice $stepper `
    'static rt_uint32_t rtpa_stepper_move_counts_locked' `
    'static rt_uint32_t rtpa_stepper_home_locked' `
    'normal move dispatch'
$prepareCall = $move.IndexOf('rtpa_stepper_prepare_motor_locked')
$f5 = $move.IndexOf('rtpa_mks_servo_can_move_start')
if (($prepareCall -lt 0) -or ($f5 -le $prepareCall)) {
    throw 'F5 must remain ordered after the mode00-confirming prepare path.'
}

Write-Host 'HOME temporary active-report lifecycle static tests passed.'
