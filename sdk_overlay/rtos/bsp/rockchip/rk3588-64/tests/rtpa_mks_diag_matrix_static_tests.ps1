$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$sourcePath = Join-Path $root 'applications/rtpa_mks_servo_can.c'
$headerPath = Join-Path $root 'applications/rtpa_mks_servo_can.h'
$stepperPath = Join-Path $root 'applications/rtpa_stepper.c'
$source = Get-Content -Raw -LiteralPath $sourcePath
$header = Get-Content -Raw -LiteralPath $headerPath
$stepper = Get-Content -Raw -LiteralPath $stepperPath

function Function-Body([string]$text, [string]$signature, [string]$nextSignature) {
    $start = $text.IndexOf($signature)
    if ($start -lt 0) { throw "Missing function: $signature" }
    $end = $text.IndexOf($nextSignature, $start + $signature.Length)
    if ($end -lt 0) { throw "Missing next function after: $signature" }
    return $text.Substring($start, $end - $start)
}

function Require-Match([string]$text, [string]$pattern, [string]$message) {
    if ($text -notmatch $pattern) { throw $message }
}

$baudMap = Function-Body $source `
    'static int rtpa_mks_to_can_baud' `
    'rt_uint8_t rtpa_mks_checksum'
Require-Match $baudMap `
    'bitrate\s*==\s*RTPA_MKS_CAN_BITRATE_125K[\s\S]*\*baud\s*=\s*CAN125kBaud' `
    'The MKS CAN baud map must support the manual-defined 125 kbit/s rate.'

$replyLen = Function-Body $source `
    'static rt_uint8_t rtpa_mks_diag_expected_reply_len' `
    'static rt_bool_t rtpa_mks_diag_reply_valid'
Require-Match $replyLen `
    'RTPA_MKS_CMD_READ_POS[\s\S]*return\s+8U' `
    '31H diagnostic replies must require DLC 8.'
Require-Match $replyLen `
    'RTPA_MKS_CMD_READ_VERSION[\s\S]*return\s+7U' `
    '40H V1.0.9 diagnostic replies must require the captured DLC 7.'

$validator = Function-Body $source `
    'static rt_bool_t rtpa_mks_diag_reply_valid' `
    'static int rtpa_mks_diag_write_query_once_locked'
foreach ($check in @(
    @{ Pattern = 'msg->id\s*!=\s*node_id'; Message = 'Diagnostic replies must match the requested CAN ID.' },
    @{ Pattern = 'msg->ide\s*!=\s*RT_CAN_STDID'; Message = 'Diagnostic replies must be standard CAN frames.' },
    @{ Pattern = 'msg->rtr\s*!=\s*RT_CAN_DTR'; Message = 'Diagnostic replies must be data frames, not RTR frames.' },
    @{ Pattern = 'msg->len\s*!=\s*expected_len'; Message = 'Diagnostic replies must match the exact command DLC.' },
    @{ Pattern = 'msg->data\[0\]\s*!=\s*command'; Message = 'Diagnostic replies must match the requested function code.' },
    @{ Pattern = 'fixed_6b_crc[\s\S]*RTPA_MKS_FIXED_CRC_VALUE'; Message = 'Fixed-0x6B replies must validate their fixed checksum byte.' },
    @{ Pattern = 'rtpa_mks_checksum\(node_id,[\s\S]*msg->len\s*-\s*1U\)'; Message = 'SUM8 replies must validate ID plus payload.' }
)) {
    Require-Match $validator $check.Pattern $check.Message
}

$queryWriter = Function-Body $source `
    'static int rtpa_mks_diag_write_query_once_locked' `
    'static void rtpa_mks_diag_collect_replies_locked'
if (($queryWriter | Select-String -Pattern 'rt_device_write' -AllMatches).Matches.Count -ne 1) {
    throw 'Each matrix query must perform exactly one CAN write attempt.'
}
if ($queryWriter -match 'rtpa_mks_write_frame|recover_can|hard_reopen|for\s*\(|while\s*\(') {
    throw 'The matrix query writer must not retry or recover the CAN transport.'
}
Require-Match $queryWriter `
    'command\s*!=\s*RTPA_MKS_CMD_READ_POS[\s\S]*command\s*!=\s*RTPA_MKS_CMD_READ_VERSION' `
    'The query writer must reject every command except read-only 31H and 40H.'

$collector = Function-Body $source `
    'static void rtpa_mks_diag_collect_replies_locked' `
    'int rtpa_mks_servo_can_diag_probe_range'
Require-Match $collector 'rtpa_mks_diag_reply_valid\(' `
    'Received diagnostic frames must pass the strict validator before counting valid.'
Require-Match $collector '\(\*rx_count\)\+\+' `
    'Every received frame must be counted in rx.'
Require-Match $collector '\(\*valid_count\)\+\+' `
    'Only strict matches may be counted in valid.'
Require-Match $collector '\(\*mismatch_count\)\+\+' `
    'Non-matching and loopback frames must be counted as mismatches.'

$snapshot = Function-Body $source `
    'static void rtpa_mks_diag_snapshot_transport' `
    'static int rtpa_mks_diag_restore_transport'
Require-Match $snapshot 'g_can_bitrate' `
    'Each diagnostic combination must snapshot the original CAN bitrate.'
Require-Match $snapshot 'g_can_mode' `
    'Each diagnostic combination must snapshot the original CAN mode.'
Require-Match $snapshot 'RTPA_MKS_DEFAULT_BITRATE[\s\S]*RT_CAN_MODE_NORMAL' `
    'An unavailable original transport must default to 500K normal.'

$restore = Function-Body $source `
    'static int rtpa_mks_diag_restore_transport' `
    'static rt_uint8_t rtpa_mks_diag_expected_reply_len'
Require-Match $restore 'rtpa_mks_servo_can_init\(snapshot->bitrate\)' `
    'Diagnostic cleanup must restore the snapshotted CAN bitrate.'
Require-Match $restore 'rtpa_mks_set_can_mode_locked\(snapshot->mode\)' `
    'Diagnostic cleanup must restore the snapshotted CAN mode.'
Require-Match $restore 'rtpa_mks_servo_can_init\(RTPA_MKS_DEFAULT_BITRATE\)' `
    'Failed saved-state cleanup must retry at 500 kbit/s.'
Require-Match $restore 'rtpa_mks_set_can_mode_locked\(RT_CAN_MODE_NORMAL\)' `
    'Failed saved-state cleanup must retry in normal mode.'

Require-Match $header 'struct\s+rtpa_mks_diag_stats[\s\S]*tx[\s\S]*rx[\s\S]*valid[\s\S]*mismatch' `
    'The MKS header must expose diagnostic tx/rx/valid/mismatch counters.'
Require-Match $header 'rtpa_mks_servo_can_diag_probe_range\(' `
    'The MKS header must expose the new read-only diagnostic range API.'

$rangeProbe = Function-Body $source `
    'int rtpa_mks_servo_can_diag_probe_range' `
    'int rtpa_mks_servo_can_scan'
Require-Match $rangeProbe 'first_id\s*>\s*last_id[\s\S]*last_id\s*>\s*2047U' `
    'The diagnostic API must accept the full standard-ID range through 2047.'
Require-Match $rangeProbe 'if\s*\(id\s*==\s*0U\)[\s\S]*continue' `
    'The diagnostic API must never transmit to broadcast ID 0.'
Require-Match $rangeProbe 'rtpa_mks_diag_write_query_once_locked\(' `
    'The diagnostic API must use the one-shot read-only query writer.'
Require-Match $rangeProbe 'rtpa_mks_diag_collect_replies_locked\(' `
    'The diagnostic API must use strict reply collection.'
Require-Match $rangeProbe 'rtpa_mks_diag_snapshot_transport\(' `
    'The diagnostic API must snapshot transport state before changing bitrate.'
Require-Match $rangeProbe 'diag_restore:' `
    'All post-switch diagnostic exits must converge on one cleanup label.'
Require-Match $rangeProbe 'rtpa_mks_diag_restore_transport\(' `
    'The diagnostic cleanup label must restore transport state.'
$snapshotCall = $rangeProbe.IndexOf('rtpa_mks_diag_snapshot_transport(')
$cleanupLabel = $rangeProbe.IndexOf('diag_restore:')
if (($snapshotCall -lt 0) -or ($cleanupLabel -le $snapshotCall)) {
    throw 'Transport snapshot must occur before the diagnostic cleanup label.'
}
$postSnapshotBody = $rangeProbe.Substring($snapshotCall, $cleanupLabel - $snapshotCall)
if ($postSnapshotBody -match '\breturn\b') {
    throw 'No post-snapshot diagnostic path may return before transport cleanup.'
}

$probe = Function-Body $source `
    'int rtpa_mks_servo_can_probe_crc' `
    'int rtpa_mks_servo_can_probe('
Require-Match $probe 'rtpa_mks_servo_can_diag_probe_range\(' `
    'The legacy probe must use the strict read-only diagnostic API.'
Require-Match $probe 'stats\.valid' `
    'The legacy probe result must depend on strict valid replies, not arbitrary RX frames.'

$scan = Function-Body $source `
    'int rtpa_mks_servo_can_scan' `
    'int rtpa_mks_servo_can_sniff'
Require-Match $scan 'rtpa_mks_servo_can_diag_probe_range\(' `
    'The legacy scan must use the strict read-only diagnostic API.'
Require-Match $scan 'stats\.valid' `
    'The legacy scan hit count must include only strict valid replies.'

$parseArgs = Function-Body $stepper `
    'static rt_bool_t mks_diag_matrix_parse_args' `
    'static int mks_diag_matrix('
Require-Match $parseArgs '\*first_id\s*=\s*RTPA_MKS_LINEAR_NODE_ID' `
    'The diagnostic matrix must default to node 2.'
Require-Match $parseArgs '\*last_id\s*=\s*RTPA_MKS_LINEAR_NODE_ID' `
    'The default diagnostic range must contain node 2 only.'
Require-Match $parseArgs '2047U' `
    'Explicit diagnostic ranges must support all standard CAN IDs through 2047.'
Require-Match $parseArgs '\*first_id\s*==\s*0U' `
    'The parser must reject broadcast ID 0.'
Require-Match $parseArgs '\*command\s*=\s*RTPA_MKS_DIAG_CMD_READ_POS' `
    'The diagnostic matrix must default to the read-only 31H command.'
Require-Match $parseArgs 'RTPA_MKS_DIAG_CMD_READ_VERSION' `
    'The diagnostic matrix must allow the read-only 40H command explicitly.'
Require-Match $parseArgs '\*timeout_ms\s*<\s*10U[\s\S]*\*timeout_ms\s*>\s*500U' `
    'The per-ID diagnostic timeout must remain inside 10..500 ms.'

$busyGate = Function-Body $stepper `
    'static rt_bool_t mks_diag_matrix_busy' `
    'static int mks_diag_matrix('
foreach ($axisState in @('moving', 'homing', 'recovering')) {
    Require-Match $busyGate ("g_motors\[motor_id\]\.$axisState") `
        "The diagnostic idle gate must reject any stepper with $axisState state."
}
Require-Match $busyGate 'rtpa_linkage_block\(\)' `
    'The diagnostic idle gate must inspect the shared scan4 linkage block.'
Require-Match $busyGate 'linkage->status\.task_state' `
    'The diagnostic idle gate must read the published scan4 task state.'
foreach ($terminalState in @(
    'RTPA_LINKAGE_STATE_IDLE',
    'RTPA_LINKAGE_STATE_DONE',
    'RTPA_LINKAGE_STATE_ABORTED',
    'RTPA_LINKAGE_STATE_FAULT'
)) {
    Require-Match $busyGate ("linkage_state\s*!=\s*$terminalState") `
        "The scan4 gate must whitelist terminal state $terminalState and reject other states."
}

$matrix = Function-Body $stepper `
    'static int mks_diag_matrix(' `
    'MSH_CMD_EXPORT(mks_diag_matrix'
foreach ($bitrate in @(
    'RTPA_MKS_CAN_BITRATE_125K',
    'RTPA_MKS_LOW_BITRATE',
    'RTPA_MKS_DEFAULT_BITRATE',
    'RTPA_MKS_MAX_BITRATE'
)) {
    Require-Match $matrix ([regex]::Escape($bitrate)) `
        "The matrix is missing bitrate $bitrate."
}
Require-Match $matrix 'crc_modes\[\]\s*=\s*\{\s*RT_FALSE\s*,\s*RT_TRUE\s*\}' `
    'The matrix must probe both SUM8 and fixed-0x6B modes.'
Require-Match $matrix 'rtpa_mks_servo_can_diag_probe_range\(' `
    'The shell matrix must use the dedicated read-only diagnostic API.'
Require-Match $matrix 'if\s*\(mks_diag_matrix_busy\(\)\)[\s\S]*refus' `
    'The shell matrix must refuse execution when the idle gate reports busy.'
$gateIndex = $matrix.IndexOf('mks_diag_matrix_busy()')
$probeIndex = $matrix.IndexOf('rtpa_mks_servo_can_diag_probe_range(')
if (($gateIndex -lt 0) -or ($probeIndex -lt 0) -or ($gateIndex -gt $probeIndex)) {
    throw 'The idle gate must run before the first diagnostic CAN probe.'
}
Require-Match $matrix 'tx=%u\s+rx=%u\s+valid=%u\s+mismatch=%u' `
    'Every matrix combination must report tx/rx/valid/mismatch.'

foreach ($forbidden in @(
    'RTPA_MKS_CMD_WORK_MODE',
    'RTPA_MKS_CMD_REPLY_MODE',
    'RTPA_MKS_CMD_CLEAR_STALL',
    'RTPA_MKS_CMD_ENABLE',
    'RTPA_MKS_CMD_MOVE_REL',
    'RTPA_MKS_CMD_MOVE_ABS',
    'RTPA_MKS_CMD_HOME',
    'RTPA_MKS_CMD_SET_ZERO',
    'RTPA_MKS_CMD_REBOOT'
)) {
    if ($matrix -match [regex]::Escape($forbidden)) {
        throw "The read-only matrix must not reference mutating command $forbidden."
    }
}

Require-Match $stepper 'MSH_CMD_EXPORT\(mks_diag_matrix,' `
    'The RT-Thread shell must export the explicitly named mks_diag_matrix command.'
if (([regex]::Matches($stepper, 'mks_diag_matrix\s*\(')).Count -ne 1) {
    throw 'mks_diag_matrix must only exist as its shell entry point and must never be called automatically.'
}

Write-Host 'MKS read-only diagnostic matrix static tests passed.'
