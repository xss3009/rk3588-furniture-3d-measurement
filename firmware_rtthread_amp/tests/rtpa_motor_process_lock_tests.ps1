$ErrorActionPreference = 'Stop'

$toolsDir = Resolve-Path (Join-Path $PSScriptRoot '..\tools')
$sourcePath = Join-Path $toolsDir 'rtpa_motor.c'
$source = Get-Content -Raw -LiteralPath $sourcePath
$processTestPath = Join-Path $PSScriptRoot 'rtpa_motor_process_lock_test.c'
$processTest = Get-Content -Raw -LiteralPath $processTestPath
$ipcTestPath = Join-Path $PSScriptRoot 'rtpa_motor_ipc_lock_test.c'
$ipcTest = Get-Content -Raw -LiteralPath $ipcTestPath
$ownerTestPath = Join-Path $PSScriptRoot 'rtpa_motor_owner_protocol_test.c'
$ownerTest = Get-Content -Raw -LiteralPath $ownerTestPath

function Get-FunctionSlice([string]$text, [string]$startMarker, [string]$endMarker) {
    $start = $text.IndexOf($startMarker)
    if ($start -lt 0) { throw "Missing start marker: $startMarker" }
    $end = $text.IndexOf($endMarker, $start + $startMarker.Length)
    if ($end -lt 0) { throw "Missing end marker: $endMarker" }
    return $text.Substring($start, $end - $start)
}

function Assert-Ordered([string]$text, [string[]]$markers, [string]$message) {
    $cursor = -1
    foreach ($marker in $markers) {
        $next = $text.IndexOf($marker, $cursor + 1)
        if ($next -lt 0) { throw "$message Missing or out of order: $marker" }
        $cursor = $next
    }
}

function Convert-ToLinuxPath([string]$path) {
    $resolved = (Resolve-Path -LiteralPath $path).ProviderPath
    $uncPrefix = '\\wsl.localhost\Ubuntu-20.04'
    if ($resolved.StartsWith($uncPrefix, [System.StringComparison]::OrdinalIgnoreCase)) {
        return $resolved.Substring($uncPrefix.Length).Replace('\', '/')
    }
    if ($resolved -match '^([A-Za-z]):\\(.*)$') {
        $drive = $Matches[1].ToLowerInvariant()
        return "/mnt/$drive/$($Matches[2].Replace('\', '/'))"
    }
    $linuxPath = (& wsl.exe -d Ubuntu-20.04 --exec wslpath -u -- $resolved).Trim()
    if ($LASTEXITCODE -ne 0 -or -not $linuxPath) {
        throw "Could not resolve WSL path for $resolved"
    }
    return $linuxPath
}

$lockSet = Get-FunctionSlice $source `
    'static int rtpa_cmd_lock_set(' `
    'static int rtpa_cmd_lock_acquire('
$lockAcquire = Get-FunctionSlice $source `
    'static int rtpa_cmd_lock_acquire(' `
    'static void rtpa_cmd_lock_close('
$lockClose = Get-FunctionSlice $source `
    'static void rtpa_cmd_lock_close(' `
    'static int rtpa_cmd_state_read('
if ($lockSet -notmatch 'fcntl\s*\(\s*fd\s*,\s*F_OFD_SETLK\s*,\s*&fl\s*\)') {
    throw 'Command-slot locking must use fcntl(F_OFD_SETLK) for process and thread ownership.'
}
if ($lockAcquire -notmatch 'rtpa_cmd_lock_set\s*\(\s*fd\s*,\s*F_WRLCK\s*\)') {
    throw 'Command-slot acquisition must request a nonblocking OFD write lock.'
}
if ($lockClose -notmatch 'rtpa_cmd_lock_set\s*\(\s*lock->fd\s*,\s*F_UNLCK\s*\)') {
    throw 'Command-slot release must unlock the OFD lock before closing its file description.'
}
if ($source -match '\bflock\s*\(') {
    throw 'Command-slot locking must not diverge to a separate flock protocol.'
}
if ($processTest -notmatch 'run_concurrent_thread_test\(TEST_STEPPER\)' -or
    $processTest -notmatch 'run_concurrent_thread_test\(TEST_GIMBAL\)' -or
    $processTest -notmatch 'run_concurrent_thread_test\(TEST_LINKAGE\)') {
    throw 'Runtime coverage must exercise same-process threads for all three command slots.'
}
if ($processTest -notmatch 'thread_lock_attempt_mask' -or
    $processTest -notmatch 'thread_sync_failed') {
    throw 'Thread coverage must fail when the pre-lock rendezvous is incomplete.'
}
if ($ipcTest -notmatch 'WTERMSIG\s*\(\s*status\s*\)\s*!=\s*SIGKILL' -or
    $ipcTest -notmatch 'run_same_slot_wait_outside_lock_case') {
    throw 'Runtime coverage must prove real owner death and same-slot ACK waiting outside the OFD lock.'
}
if ($ownerTest -notmatch 'run_pid_reuse_checks' -or
    $ownerTest -notmatch 'run_relock_failure_after_ack') {
    throw 'Owner coverage must include PID reuse and post-ACK cleanup failure.'
}

$transactions = @(
    @('static int send_cmd(', 'static int send_gimbal_cmd(', 'RTPA_CMD_SLOT_STEPPER', 'next_seq(block)', 'wait_ack(block, seq', 'rtpa_cmd_slot_finish'),
    @('static int send_gimbal_cmd(', 'static int wait_stepper_motion_complete(', 'RTPA_CMD_SLOT_GIMBAL', 'next_gimbal_seq(block)', 'wait_gimbal_ack(block, seq', 'rtpa_cmd_slot_finish'),
    @('static int send_linkage_cmd(', 'int rtpa_motor_open(', 'RTPA_CMD_SLOT_LINKAGE', 'next_linkage_seq(block)', 'wait_linkage_ack(block, seq', 'rtpa_cmd_slot_finish')
)

foreach ($transaction in $transactions) {
    $slice = Get-FunctionSlice $source $transaction[0] $transaction[1]
    Assert-Ordered $slice @(
        'rtpa_cmd_slot_lock',
        $transaction[2],
        $transaction[3],
        'rtpa_cmd_slot_publish',
        'block->cmd.seq = seq',
        $transaction[4],
        $transaction[5]
    ) "Transaction ownership is incomplete in $($transaction[0])"
}

foreach ($statusFunction in @('rtpa_motor_get_status', 'rtpa_gimbal_get_status', 'rtpa_linkage_get_status')) {
    $start = $source.IndexOf("int $statusFunction(")
    if ($start -lt 0) { throw "Missing status function: $statusFunction" }
    $next = $source.IndexOf("`nint ", $start + 4)
    if ($next -lt 0) { $next = $source.Length }
    $slice = $source.Substring($start, $next - $start)
    if ($slice -match 'rtpa_cmd_slot_lock') {
        throw "Read-only $statusFunction must remain independent of command locks."
    }
}

$tests = @(
    'rtpa_motor_process_lock_test.c',
    'rtpa_motor_ipc_lock_test.c',
    'rtpa_motor_owner_protocol_test.c'
)
$binaries = @()

try {
    foreach ($test in $tests) {
        $testPath = Join-Path $PSScriptRoot $test
        $linuxTestPath = Convert-ToLinuxPath $testPath
        $binary = "/tmp/$([System.IO.Path]::GetFileNameWithoutExtension($test))_$PID"
        $binaries += $binary

        & wsl.exe -d Ubuntu-20.04 -- gcc -std=c11 -Wall -Wextra -Werror -pthread $linuxTestPath -o $binary
        if ($LASTEXITCODE -ne 0) { throw "Failed to compile $test" }
        & wsl.exe -d Ubuntu-20.04 -- $binary
        if ($LASTEXITCODE -ne 0) { throw "$test failed" }
    }
}
finally {
    foreach ($binary in $binaries) {
        & wsl.exe -d Ubuntu-20.04 -- rm -f -- $binary
    }
}

Write-Host 'RTPA motor process-lock static and runtime tests passed.'
