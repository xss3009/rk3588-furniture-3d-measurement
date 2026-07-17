$ErrorActionPreference = 'Stop'

. (Join-Path $PSScriptRoot 'rtpa_test_paths.ps1')
$bspDir = Resolve-RtpaBspRoot -StartPath $PSScriptRoot
$rtosRoot = Resolve-RtpaRtosRoot -StartPath $PSScriptRoot -RequiredPath 'components\drivers\can\can.c' -AllowMissing
if ($null -eq $rtosRoot) {
    Write-Host 'SKIP: F1 startup timer lifecycle test requires a complete RTOS SDK tree.'
    return
}
$stepperPath = Join-Path $bspDir 'applications\rtpa_stepper.c'
$appPath = Join-Path $bspDir 'applications\rtpa_app.c'
$mksPath = Join-Path $bspDir 'applications\rtpa_mks_servo_can.c'
$canDriverPath = Join-Path $rtosRoot 'components\drivers\can\can.c'
$stepper = Get-Content $stepperPath -Raw
$app = Get-Content $appPath -Raw
$mks = Get-Content $mksPath -Raw
$canDriver = Get-Content $canDriverPath -Raw

function Get-Slice([string]$text, [string]$startMarker, [string]$endMarker, [string]$name) {
    $start = $text.LastIndexOf($startMarker)
    if ($start -lt 0) { throw "$name start marker is missing." }
    $end = $text.IndexOf($endMarker, $start + $startMarker.Length)
    if ($end -lt 0) { throw "$name end marker is missing." }
    return $text.Substring($start, $end - $start)
}

function Require([string]$text, [string]$pattern, [string]$message) {
    if ($text -notmatch $pattern) { throw $message }
}

function Reject([string]$text, [string]$pattern, [string]$message) {
    if ($text -match $pattern) { throw $message }
}

function Require-Order([string]$text, [string[]]$markers, [string]$message) {
    $offset = 0
    foreach ($marker in $markers) {
        $index = $text.IndexOf($marker, $offset)
        if ($index -lt 0) { throw "$message Missing marker: $marker" }
        $offset = $index + $marker.Length
    }
}

$poll = Get-Slice `
    $stepper `
    'void rtpa_stepper_poll(void)' `
    'static void rtpa_stepper_startup_stop_monitor_locked' `
    'stepper worker poll'
$init = Get-Slice `
    $stepper `
    'int rtpa_stepper_init(void)' `
    'int rtpa_stepper_get_position_evidence' `
    'stepper initialization'
$startupSync = Get-Slice `
    $stepper `
    'static void rtpa_stepper_startup_sync_locked(void)' `
    'int rtpa_stepper_init(void)' `
    'stepper startup synchronization'
$stepperEntry = Get-Slice `
    $app `
    'static void rtpa_stepper_thread_entry(void *parameter)' `
    'static void rtpa_gimbal_thread_entry' `
    'stepper worker entry'
$readFrame = Get-Slice `
    $mks `
    'static int rtpa_mks_read_frame' `
    'static int rtpa_mks_send_checked' `
    'MKS receive timeout loop'
$pollWait = Get-Slice `
    $mks `
    'static int rtpa_mks_wait_next_tick(void)' `
    'static int rtpa_mks_read_frame' `
    'MKS receive safe wait helper'
$canOpen = Get-Slice `
    $canDriver `
    'static rt_err_t rt_can_open' `
    'static rt_err_t rt_can_close' `
    'CAN open'
$canClose = Get-Slice `
    $canDriver `
    'static rt_err_t rt_can_close' `
    'static rt_size_t rt_can_read' `
    'CAN close'
$canRegister = Get-Slice `
    $canDriver `
    'rt_err_t rt_hw_can_register' `
    '/* ISR for can interrupt */' `
    'CAN register'

Require $stepper 'static\s+rt_bool_t\s+g_startup_sync_pending\s*=\s*RT_FALSE\s*;' `
    'Startup synchronization needs an explicit one-shot worker handoff flag.'
Require-Order $poll @(
    'rt_mutex_take(&g_stepper_lock, 0)',
    'g_startup_sync_pending',
    'rtpa_stepper_startup_sync_locked()',
    'g_startup_sync_pending = RT_FALSE'
) 'The initialized stepper worker must consume startup F1/31H synchronization under its lock.'
Require $init 'g_startup_sync_pending\s*=\s*RT_TRUE\s*;' `
    'Initialization must hand startup synchronization to the stepper worker.'
Reject $init 'rtpa_stepper_startup_sync_axis_locked\s*\(' `
    'The 2 KiB main/init thread must not execute blocking CAN F1 startup synchronization.'
Require $startupSync 'for\s*\([^)]*RTPA_STEPPER_MOTOR_COUNT[^)]*\)[\s\S]*rtpa_stepper_startup_sync_axis_locked\s*\(\s*i\s*\)' `
    'A missing optional node must not prevent startup synchronization from continuing to the next node.'
Reject $startupSync '\b(?:break|return)\s*;' `
    'The outer startup synchronization loop must not stop after one optional node times out.'
Require $app '#define\s+RTPA_STEPPER_STACK_SIZE\s+16384U' `
    'The worker that owns startup CAN probing needs the validated 16 KiB stack floor.'
Require-Order $stepperEntry @(
    'rt_thread_self()',
    'self == &g_rtpa_stepper_thread',
    'rt_object_get_type((rt_object_t)&self->thread_timer)',
    'rtpa_thread_stack_used(self)'
) 'The stepper worker must verify its identity, timer object type, and stack high-water mark.'
Require $stepperEntry 'RT_ASSERT\s*\(\s*self_matches\s*\)\s*;' `
    'The stepper worker identity check must be enforced by a real RT_ASSERT.'
Require $stepperEntry 'RT_ASSERT\s*\(\s*timer_type\s*==\s*RT_Object_Class_Timer\s*\)\s*;' `
    'The stepper worker timer-object check must be enforced by a real RT_ASSERT.'

Require $pollWait 'rt_thread_t\s+self\s*=\s*rt_thread_self\s*\(\s*\)' `
    'Every CAN poll wait must validate a current thread.'
Require $pollWait 'rt_interrupt_get_nest\s*\(\s*\)\s*!=\s*0U' `
    'CAN poll waits must reject ISR/timer-callback context.'
Require $pollWait 'rt_object_get_type\s*\(\s*\(rt_object_t\)&self->thread_timer\s*\)\s*!=\s*RT_Object_Class_Timer' `
    'CAN poll waits must reject a detached or corrupted thread timer.'
Require $pollWait 'rt_thread_delay\s*\(\s*1\s*\)' `
    'A CAN poll miss must perform one bounded scheduler wait so lower-priority threads can run.'
Reject $pollWait '\b(?:do|while|for)\s*\(' `
    'The CAN wait helper must not contain any inner loop that can spin forever when ticks stop.'
Reject $pollWait 'rt_thread_yield\s*\(' `
    'The CAN wait helper must not busy-yield while waiting for a tick change.'
Require-Order $readFrame @(
    'wait_ret = rtpa_mks_wait_next_tick()',
    'if (wait_ret != RT_EOK)',
    'return wait_ret'
) 'read_frame must stop safely and preserve the error when a CAN wait is requested outside a valid thread context.'
Reject $mks '(?m)^\s*rtpa_mks_wait_next_tick\s*\(\s*\)\s*;' `
    'Every CAN wait call must check the context-validation result.'
Require $mks 'mks read timeout context:.*timer_type=.*stack_used=' `
    'A missing-node timeout must report the current thread timer type and stack high-water mark.'
Require $mks 'char\s+thread_name\s*\[\s*RT_NAME_MAX\s*\+\s*1\s*\]' `
    'Timeout diagnostics must copy RT-Thread names into a bounded NUL-terminated buffer.'
Require $mks 'thread_name\s*\[\s*RT_NAME_MAX\s*\]\s*=\s*''\\0''\s*;' `
    'Timeout diagnostic thread names must be explicitly NUL-terminated.'
Reject $mks 'thread_name\s*=\s*self->name\s*;' `
    'RT-Thread object names are fixed-width and must not be passed directly to percent-s.'

Reject $stepper 'rt_timer_(?:stop|detach)\s*\(' `
    'Stepper application code must not stop or detach an RT-Thread timer it does not own.'
Require-Order $canRegister @(
    'can->timerinitflag  = 0',
    'rt_timer_init(&can->timer',
    'rt_device_register'
) 'The CAN periodic timer must be initialized before the device can be opened.'
Require-Order $canOpen @(
    'if (!can->timerinitflag)',
    'can->timerinitflag = 1',
    'rt_timer_start(&can->timer)'
) 'CAN open must start only its registered timer object.'
Require-Order $canClose @(
    'if (can->timerinitflag)',
    'can->timerinitflag = 0',
    'rt_timer_stop(&can->timer)'
) 'CAN close must stop the timer only while the initialized/start flag is owned.'
Reject $canDriver 'rt_timer_detach\(&can->timer\)' `
    'The statically registered CAN timer must never be detached across reopen cycles.'

Write-Host 'F1 startup worker handoff and CAN timer lifecycle static tests passed.'
