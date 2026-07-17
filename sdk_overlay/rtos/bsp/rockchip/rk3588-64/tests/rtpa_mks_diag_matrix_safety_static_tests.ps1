$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$driver = Get-Content -Raw -LiteralPath (Join-Path $root 'applications/rtpa_mks_servo_can.c')
$stepper = Get-Content -Raw -LiteralPath (Join-Path $root 'applications/rtpa_stepper.c')
$failures = @()

function Section([string]$text, [string]$startSignature, [string]$endSignature) {
    $start = $text.IndexOf($startSignature)
    if ($start -lt 0) { return '' }
    $end = $text.IndexOf($endSignature, $start + $startSignature.Length)
    if ($end -lt 0) { return '' }
    return $text.Substring($start, $end - $start)
}

function Check-Match([string]$text, [string]$pattern, [string]$message) {
    if ($text -notmatch $pattern) { $script:failures += $message }
}

$busyGate = Section $stepper `
    'static rt_bool_t mks_diag_matrix_busy' `
    'static int mks_diag_matrix('
if ([string]::IsNullOrEmpty($busyGate)) {
    $failures += 'Missing mks_diag_matrix_busy idle gate.'
} else {
    Check-Match $busyGate 'rtpa_stepper_lock\(\)' `
        'The diagnostic idle gate must inspect stepper state under the stepper lock.'
    Check-Match $busyGate 'rtpa_stepper_unlock\(\)' `
        'The diagnostic idle gate must release the stepper lock.'
    Check-Match $busyGate 'motor_id\s*<\s*RTPA_STEPPER_MOTOR_COUNT' `
        'The diagnostic idle gate must inspect every stepper.'
    Check-Match $busyGate 'g_motors\[motor_id\]\.moving' `
        'The diagnostic idle gate must reject any moving stepper.'
    Check-Match $busyGate 'g_motors\[motor_id\]\.homing' `
        'The diagnostic idle gate must reject any homing stepper.'
    Check-Match $busyGate 'g_mks_dual_running' `
        'The diagnostic idle gate must reject active linkage/dual-axis work.'
    Check-Match $busyGate 'rtpa_linkage_block\(\)' `
        'The diagnostic idle gate must inspect the shared scan4 linkage block.'
    Check-Match $busyGate 'linkage->status\.task_state' `
        'The diagnostic idle gate must read the published scan4 task state.'
    foreach ($terminalState in @(
        'RTPA_LINKAGE_STATE_IDLE',
        'RTPA_LINKAGE_STATE_DONE',
        'RTPA_LINKAGE_STATE_ABORTED',
        'RTPA_LINKAGE_STATE_FAULT'
    )) {
        Check-Match $busyGate ('linkage_state\s*!=\s*' + $terminalState) `
            "The scan4 gate must whitelist terminal state $terminalState."
    }
}

$matrix = Section $stepper `
    'static int mks_diag_matrix(' `
    'MSH_CMD_EXPORT(mks_diag_matrix'
Check-Match $matrix 'if\s*\(mks_diag_matrix_busy\(\)\)[\s\S]*refus' `
    'mks_diag_matrix must refuse execution when the idle gate reports busy.'
$gateIndex = $matrix.IndexOf('mks_diag_matrix_busy()')
$probeIndex = $matrix.IndexOf('rtpa_mks_servo_can_diag_probe_range(')
if (($gateIndex -lt 0) -or ($probeIndex -lt 0) -or ($gateIndex -gt $probeIndex)) {
    $failures += 'The idle gate must run before the first diagnostic CAN probe.'
}

$parseArgs = Section $stepper `
    'static rt_bool_t mks_diag_matrix_parse_args' `
    'static rt_bool_t mks_diag_matrix_busy'
Check-Match $parseArgs '\*first_id\s*=\s*RTPA_MKS_LINEAR_NODE_ID' `
    'The safe default must remain node 2 only.'
if ($parseArgs -match '\*timeout_ms\s*=\s*([0-9]+)U') {
    if ([int]$Matches[1] -gt 120) {
        $failures += 'The default full matrix timeout must be no more than 120 ms per combination.'
    }
} else {
    $failures += 'The diagnostic matrix must define a bounded default timeout.'
}

$snapshot = Section $driver `
    'static void rtpa_mks_diag_snapshot_transport' `
    'static int rtpa_mks_diag_restore_transport'
if ([string]::IsNullOrEmpty($snapshot)) {
    $failures += 'Missing CAN bitrate/mode snapshot helper.'
} else {
    Check-Match $snapshot 'RTPA_MKS_DEFAULT_BITRATE' `
        'An uninitialized transport snapshot must default to 500 kbit/s.'
    Check-Match $snapshot 'RT_CAN_MODE_NORMAL' `
        'An uninitialized transport snapshot must default to normal mode.'
    Check-Match $snapshot 'g_can_bitrate' `
        'The snapshot must preserve the active CAN bitrate.'
    Check-Match $snapshot 'g_can_mode' `
        'The snapshot must preserve the active CAN mode.'
}

$restore = Section $driver `
    'static int rtpa_mks_diag_restore_transport' `
    'static rt_uint8_t rtpa_mks_diag_expected_reply_len'
if ([string]::IsNullOrEmpty($restore)) {
    $failures += 'Missing CAN bitrate/mode restore helper.'
} else {
    Check-Match $restore 'rtpa_mks_servo_can_init\(snapshot->bitrate\)' `
        'Diagnostic cleanup must restore the saved bitrate.'
    Check-Match $restore 'rtpa_mks_set_can_mode_locked\(snapshot->mode\)' `
        'Diagnostic cleanup must restore the saved CAN mode.'
    Check-Match $restore 'rtpa_mks_servo_can_init\(RTPA_MKS_DEFAULT_BITRATE\)' `
        'Failed saved-state restoration must fall back to 500 kbit/s.'
    Check-Match $restore 'rtpa_mks_set_can_mode_locked\(RT_CAN_MODE_NORMAL\)' `
        'Failed saved-state restoration must fall back to normal mode.'
}

$rangeProbe = Section $driver `
    'int rtpa_mks_servo_can_diag_probe_range' `
    'int rtpa_mks_servo_can_scan'
Check-Match $rangeProbe 'rtpa_mks_diag_snapshot_transport\(' `
    'Every diagnostic combination must snapshot the original CAN transport.'
Check-Match $rangeProbe 'diag_restore:' `
    'The range probe must have one cleanup label for all post-switch exits.'
Check-Match $rangeProbe 'rtpa_mks_diag_restore_transport\(' `
    'Every diagnostic combination must restore the original CAN transport.'
Check-Match $rangeProbe 'rtpa_mks_set_can_mode_locked[\s\S]*goto\s+diag_restore' `
    'CAN mode setup failure must still use transport cleanup.'

$snapshotCall = $rangeProbe.IndexOf('rtpa_mks_diag_snapshot_transport(')
$cleanupLabel = $rangeProbe.IndexOf('diag_restore:')
if (($snapshotCall -ge 0) -and ($cleanupLabel -gt $snapshotCall)) {
    $postSnapshotBody = $rangeProbe.Substring($snapshotCall, $cleanupLabel - $snapshotCall)
    if ($postSnapshotBody -match '\breturn\b') {
        $failures += 'No post-snapshot range-probe path may return before transport cleanup.'
    }
}

$safetyScope = $rangeProbe + $restore + $matrix
foreach ($forbidden in @(
    'rtpa_mks_recover_can_locked',
    'rtpa_mks_hard_reopen_locked',
    'rtpa_mks_servo_can_enable',
    'rtpa_mks_servo_can_clear_stall',
    'rtpa_mks_servo_can_home',
    'RTPA_MKS_CMD_ENABLE',
    'RTPA_MKS_CMD_CLEAR_STALL',
    'RTPA_MKS_CMD_HOME'
)) {
    if ($safetyScope -match [regex]::Escape($forbidden)) {
        $failures += "Diagnostic safety path must not reference $forbidden."
    }
}

if ($failures.Count -ne 0) {
    throw ("MKS diagnostic matrix safety failures:`n - " + ($failures -join "`n - "))
}

Write-Host 'MKS diagnostic matrix idle-gate and transport-restore static tests passed.'
