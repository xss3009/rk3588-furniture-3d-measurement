/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <rthw.h>
#include <rtthread.h>
#include <rtdevice.h>
#include <stdlib.h>

#include "hal_base.h"
#include "iomux_base.h"
#include "rtpa_mks_servo_can.h"
#include "rtpa_shm.h"
#include "rtpa_stepper.h"

#define RTPA_MKS_MOVE_POLL_MS       200U
#define RTPA_MKS_MOVE_TIMEOUT_MS    30000U
#define RTPA_MKS_MOVE_RESEND_LIMIT  3U
#define RTPA_MKS_MOVE_PROGRESS_MIN_DELTA_COUNTS 1LL
#define RTPA_MKS_TURNTABLE_PULSE_RPM_MAX 300U
#define RTPA_MKS_TURNTABLE_PULSE_WAIT_MARGIN_MS 1000U
#define RTPA_MKS_TURNTABLE_PULSE_WAIT_MIN_MS 1000U
#define RTPA_MKS_DEMO_HOME_WAIT_MS  15000U
#define RTPA_MKS_FEEDBACK_FAIL_LIMIT 3U
#define RTPA_MKS_LINEAR_FEEDBACK_FAIL_LIMIT 20U
#define RTPA_MKS_HOME_CURRENT_MA    2000U
#define RTPA_MKS_LINEAR_HOME_DIR    1U
#define RTPA_MKS_LINEAR_HOME_SPEED_RPM 150U
#define RTPA_MKS_LINEAR_HOME_CURRENT_MA 800U
#define RTPA_MKS_LINEAR_HOME_RETRACE_COUNTS 512LL
#define RTPA_MKS_LINEAR_HOME_TIMEOUT_MS 60000U
#define RTPA_MKS_LINEAR_HOME_ASSUME_DONE_MS 30000U
#define RTPA_MKS_HOME_PARAM_APPLY_DELAY_MS 500U
#define RTPA_MKS_HOME_LIMIT_APPLY_DELAY_MS 200U
#define RTPA_MKS_HOME_FALLBACK_POLL_MS 50U
#define RTPA_MKS_HOME_FALLBACK_MIN_DELTA_COUNTS 4LL
#define RTPA_MKS_HOME_STATUS_POLL_MS 1000U
#define RTPA_MKS_HOME_POSITION_MIN_MS 1000U
#define RTPA_MKS_HOME_POSITION_TOLERANCE_COUNTS 64LL
#define RTPA_MKS_HOME_POSITION_STABLE_POLLS 3U
#define RTPA_MKS_TURNTABLE_DIR_SIGN 1
/* Positive logical height must move away from the 0 mm home/limit end. */
#define RTPA_MKS_LINEAR_DIR_SIGN    1
#define RTPA_MKS_LINEAR_LIMIT_MIN_UM 0LL
#define RTPA_MKS_LINEAR_LIMIT_MAX_UM 399000LL
#define RTPA_MKS_LINEAR_LIMIT_TOLERANCE_COUNTS 64LL
#define RTPA_MKS_AUTO_HOME_DELAY_MS 3000U
#define RTPA_MKS_AUTO_HOME_RETRY_COUNT 8U
#define RTPA_MKS_AUTO_HOME_RETRY_MS 1500U
#define RTPA_MKS_AUTO_HOME_ON_BOOT RT_TRUE
#define RTPA_MKS_AUTO_THREAD_STACK_SIZE 8192U
#define RTPA_MKS_AUTO_HOME_THREAD_PRIORITY 22U
#define RTPA_MKS_DUAL_THREAD_STACK_SIZE 8192U
#define RTPA_MKS_DUAL_THREAD_PRIORITY 25U
#define RTPA_MKS_DUAL_DEFAULT_LINEAR_MM_X100 20000
#define RTPA_MKS_DUAL_DEFAULT_TURN_DEG_X100 4500
#define RTPA_MKS_DUAL_DEFAULT_WAIT_MS 30000U
#define RTPA_MKS_DUAL_DEFAULT_CYCLES 1U
#define RTPA_MKS_DUAL_MAX_CYCLES 1000U
#define RTPA_MKS_DUAL_MIN_WAIT_MS 3000U
#define RTPA_MKS_DUAL_WAIT_MARGIN_MS 8000U
#define RTPA_MKS_DUAL_NOOP_COUNTS 16LL
#define RTPA_MKS_DUAL_LINEAR_TARGET_TOLERANCE_COUNTS 512LL
#define RTPA_MKS_DUAL_TURN_TARGET_TOLERANCE_COUNTS 512LL
#define RTPA_MKS_DUAL_RECOVER_MS 1500U
#define RTPA_MKS_DUAL_MAX_CONSECUTIVE_FAILS 5U
#define RTPA_MKS_DUAL_START_GAP_MS 50U
#define RTPA_MKS_DUAL_AXIS_PAUSE_MS 50U
#define RTPA_MKS_DUAL_LOOP_POLL_MS 50U
#define RTPA_MKS_DUAL_MONITOR_MS 500U
#define RTPA_MKS_DUAL_RECOVER_SETTLE_MS 80U
#define RTPA_MKS_DUAL_FEEDBACK_FAIL_LIMIT 3U
#define RTPA_MKS_DUAL_PROGRESS_LOG_INTERVAL 10U
#define RTPA_MKS_DUAL_THREAD_ON_BOOT RT_FALSE
#define RTPA_MKS_STALL_WATCHDOG_MS 5000U
#define RTPA_MKS_STALL_WATCHDOG_FAIL_BACKOFF_MS 15000U
#define RTPA_MKS_STALL_RECOVER_SETTLE_MS 80U
#define RTPA_MKS_STALL_RECOVER_FAIL_LIMIT 5U
#define RTPA_MKS_DRIVER_REBOOT_WAIT_MS 800U
#define RTPA_MKS_PRE_HOME_REBOOT_WAIT_MS 5000U
#define RTPA_MKS_HOME_REARM_SETTLE_MS 50U
#define RTPA_MKS_LINEAR_MOVE_ASSUME_MIN_MS 800U
#define RTPA_MKS_LINEAR_MOVE_ASSUME_MARGIN_MS 800U

struct mks_dual_axis_loop
{
    rt_uint32_t motor_id;
    const char *name;
    rt_bool_t active;
    rt_bool_t recovering;
    rt_bool_t locked_out;
    rt_int32_t dir;
    rt_tick_t deadline_tick;
    rt_tick_t next_start_tick;
    rt_tick_t next_monitor_tick;
    rt_uint32_t fail_count;
    rt_uint32_t feedback_fail_count;
    rt_uint32_t cycle_count;
    rt_int64_t start_counts;
    rt_int64_t target_counts;
    rt_int64_t command_counts;
};

struct mks_dual_axis_feedback
{
    rt_bool_t position_ok;
    rt_bool_t stall_ok;
    rt_uint8_t stall_status;
    rt_uint32_t feedback_fail_count;
    rt_int64_t actual_counts;
    rt_int64_t delta_counts;
};

struct rtpa_stepper_motor
{
    struct rtpa_mks_motor_cfg cfg;
    rt_uint32_t transport;
    rt_bool_t initialized;
    rt_bool_t moving;
    rt_bool_t enabled;
    rt_bool_t zero_valid;
    rt_bool_t homing;
    rt_int32_t direction;
    rt_int64_t target_position_counts;
    rt_int64_t actual_position_counts;
    rt_tick_t start_tick;
    rt_tick_t timeout_tick;
    rt_tick_t next_feedback_tick;
    rt_uint32_t move_count;
    rt_bool_t move_dispatch_absolute;
    rt_bool_t move_dispatch_pulse_rel;
    rt_int64_t move_dispatch_counts;
    rt_uint32_t move_dispatch_speed_rpm;
    rt_int64_t move_last_feedback_counts;
    rt_uint32_t move_resend_count;
    rt_uint32_t last_result;
    rt_uint32_t last_error;
    rt_uint32_t mks_status;
    rt_uint32_t can_error_count;
    rt_uint32_t feedback_fail_count;
    rt_uint8_t stall_status;
    rt_uint32_t recover_count;
    rt_uint32_t recover_fail_count;
    rt_tick_t next_stall_watchdog_tick;
    rt_bool_t home_stop_on_reverse;
    rt_bool_t home_has_position;
    rt_bool_t home_has_motion_dir;
    rt_int32_t home_motion_dir;
    rt_int64_t home_last_position_counts;
    rt_uint32_t home_near_zero_count;
    rt_bool_t pulse_blind_move;
    rt_tick_t pulse_blind_done_tick;
    rt_uint32_t pulse_blind_wait_ms;
    rt_bool_t linear_blind_move;
    rt_tick_t linear_blind_done_tick;
    rt_uint32_t linear_blind_wait_ms;
};

static struct rtpa_stepper_motor g_motors[RTPA_STEPPER_MOTOR_COUNT] =
{
    {
        .cfg =
        {
            .node_id = RTPA_MKS_TURNTABLE_NODE_ID,
            .can_bitrate = RTPA_MKS_DEFAULT_BITRATE,
            .default_speed_rpm = RTPA_MKS_DEFAULT_SPEED_RPM,
        },
        .transport = RTPA_STEPPER_TRANSPORT_CAN,
    },
    {
        .cfg =
        {
            .node_id = RTPA_MKS_LINEAR_NODE_ID,
            .can_bitrate = RTPA_MKS_DEFAULT_BITRATE,
            .default_speed_rpm = RTPA_MKS_DEFAULT_SPEED_RPM,
        },
        .transport = RTPA_STEPPER_TRANSPORT_CAN,
    },
};

static struct rt_mutex g_stepper_lock;
static rt_bool_t g_stepper_lock_ready = RT_FALSE;
static rt_bool_t g_stepper_hw_ready = RT_FALSE;
static rt_uint32_t g_last_seq = 0U;
static rt_uint32_t g_mks_speed_rpm = RTPA_MKS_DEFAULT_SPEED_RPM;
static rt_uint32_t g_mks_linear_home_current_ma = RTPA_MKS_LINEAR_HOME_CURRENT_MA;
static rt_uint32_t g_mks_linear_home_assume_done_ms = RTPA_MKS_LINEAR_HOME_ASSUME_DONE_MS;
static rt_int64_t g_mks_linear_home_retrace_counts = RTPA_MKS_LINEAR_HOME_RETRACE_COUNTS;
static struct rt_thread g_mks_auto_home_thread;
ALIGN(RT_ALIGN_SIZE)
static rt_uint8_t g_mks_auto_home_stack[RTPA_MKS_AUTO_THREAD_STACK_SIZE];
static rt_bool_t g_mks_auto_home_thread_started = RT_FALSE;
static rt_bool_t g_mks_auto_home_done = RT_FALSE;
static volatile rt_bool_t g_mks_auto_home_on_boot = RTPA_MKS_AUTO_HOME_ON_BOOT;
static volatile rt_bool_t g_mks_auto_home_quiet = RT_FALSE;
static struct rt_thread g_mks_dual_thread;
ALIGN(RT_ALIGN_SIZE)
static rt_uint8_t g_mks_dual_stack[RTPA_MKS_DUAL_THREAD_STACK_SIZE];
static rt_bool_t g_mks_dual_thread_started = RT_FALSE;
static volatile rt_bool_t g_mks_dual_running = RT_FALSE;
static volatile rt_bool_t g_mks_dual_stop = RT_FALSE;
static volatile rt_bool_t g_mks_dual_blind_motion = RT_FALSE;
static rt_int32_t g_mks_dual_linear_um = 200000;
static rt_int32_t g_mks_dual_turn_mdeg = 45000;
static rt_uint32_t g_mks_dual_wait_ms = RTPA_MKS_DUAL_DEFAULT_WAIT_MS;
static rt_uint32_t g_mks_dual_cycle_limit = RTPA_MKS_DUAL_DEFAULT_CYCLES;

static rt_int64_t rtpa_stepper_abs_i64(rt_int64_t value);
static rt_bool_t rtpa_stepper_axis_is_turntable(rt_uint32_t motor_id);
static rt_int64_t rtpa_stepper_position_tolerance(rt_uint32_t motor_id);
static rt_bool_t rtpa_stepper_is_in_position(rt_uint32_t motor_id);
static rt_uint32_t rtpa_stepper_merge_result(rt_uint32_t current, rt_uint32_t next);
static rt_int64_t rtpa_stepper_motor_to_logical_counts(rt_uint32_t motor_id,
                                                       rt_int64_t counts);
static rt_uint32_t rtpa_stepper_hw_init_locked(rt_uint32_t bitrate);
static void rtpa_stepper_fail_motion_locked(rt_uint32_t motor_id, rt_uint32_t error);
static void rtpa_stepper_clear_home_fallback_locked(struct rtpa_stepper_motor *motor);
static void rtpa_stepper_clear_move_resend_locked(struct rtpa_stepper_motor *motor);
static void rtpa_stepper_resend_move_locked(rt_uint32_t motor_id, rt_tick_t now);
static void rtpa_stepper_finish_move_locked(rt_uint32_t motor_id);
static void rtpa_stepper_finish_home_locked(rt_uint32_t motor_id);
static rt_bool_t rtpa_stepper_position_probe_fallback_locked(rt_uint32_t motor_id,
                                                            const char *reason);
static rt_bool_t rtpa_stepper_reboot_driver_locked(rt_uint32_t motor_id, const char *reason);
static void rtpa_stepper_pre_home_reboot_locked(rt_uint32_t motor_id, const char *reason);
static rt_bool_t rtpa_stepper_complete_linear_home_locked(rt_uint32_t motor_id);
static rt_uint32_t rtpa_stepper_clear_driver_error_locked(rt_uint32_t motor_id);
static rt_bool_t rtpa_stepper_recover_driver_locked(rt_uint32_t motor_id, const char *reason);
static rt_uint32_t rtpa_stepper_home_locked(const struct rtpa_stepper_cmd *cmd);
static void rtpa_stepper_watchdog_axis_locked(rt_uint32_t motor_id, rt_tick_t now);
static void rtpa_stepper_clamp_linear_target_near_limit_locked(rt_int64_t *target);
static rt_uint32_t rtpa_stepper_turntable_pulse_wait_ms(rt_int64_t pulses, rt_uint32_t speed_rpm);
static rt_uint32_t rtpa_stepper_linear_blind_wait_ms(rt_int64_t delta_counts,
                                                     rt_uint32_t speed_rpm,
                                                     rt_uint32_t timeout_ms);
static void rtpa_stepper_status_write(rt_uint32_t motor_id);
static void rtpa_stepper_print_i64_hex(const char *name, rt_int64_t value);
static void rtpa_stepper_print_i32_line_value(const char *name, rt_int32_t value);
static rt_uint32_t rtpa_stepper_wait_motion_done(rt_uint32_t motor_id, rt_uint32_t timeout_ms);
static void mks_auto_home_thread_entry(void *parameter);
static rt_uint32_t mks_dual_estimate_wait_for_counts(rt_int64_t turn_counts,
                                                     rt_int64_t linear_counts);
static rt_bool_t mks_dual_prepare_bus(rt_bool_t reset_can);
static void mks_dual_thread_entry(void *parameter);
static rt_err_t mks_start_auto_threads(void);
static void mks_can_pins_cycle(rt_bool_t verbose);

static rt_tick_t rtpa_stepper_ms_to_tick(rt_uint32_t ms)
{
    if (ms == 0U)
    {
        ms = RTPA_MKS_MOVE_TIMEOUT_MS;
    }

    return rt_tick_from_millisecond((rt_int32_t)ms);
}

static rt_bool_t rtpa_tick_reached(rt_tick_t now, rt_tick_t target)
{
    return ((rt_int32_t)(now - target) >= 0);
}

static void rtpa_stepper_lock(void)
{
    if (g_stepper_lock_ready)
    {
        rt_mutex_take(&g_stepper_lock, RT_WAITING_FOREVER);
    }
}

static void rtpa_stepper_unlock(void)
{
    if (g_stepper_lock_ready)
    {
        rt_mutex_release(&g_stepper_lock);
    }
}

static rt_uint32_t rtpa_stepper_result_from_ret(int ret)
{
    if (ret == RT_EOK)
    {
        return RTPA_STEPPER_RESULT_OK;
    }
    if (ret == -RT_EINVAL)
    {
        return RTPA_STEPPER_RESULT_BAD_PARAM;
    }
    if (ret == -RT_ENOSYS)
    {
        return RTPA_STEPPER_RESULT_HW_ERROR;
    }

    return RTPA_STEPPER_RESULT_HW_ERROR;
}

static rt_int64_t rtpa_stepper_abs_i64(rt_int64_t value)
{
    return (value < 0) ? -value : value;
}

static rt_int64_t rtpa_stepper_position_tolerance(rt_uint32_t motor_id)
{
    return (motor_id == RTPA_STEPPER_MOTOR_TURNTABLE) ? 4 : 2;
}

static rt_bool_t rtpa_stepper_is_in_position(rt_uint32_t motor_id)
{
    struct rtpa_stepper_motor *motor = &g_motors[motor_id];
    rt_int64_t delta;

    if (motor->moving || (motor->last_result != RTPA_STEPPER_RESULT_OK))
    {
        return RT_FALSE;
    }

    delta = rtpa_stepper_abs_i64(motor->target_position_counts - motor->actual_position_counts);
    return (delta <= rtpa_stepper_position_tolerance(motor_id)) ? RT_TRUE : RT_FALSE;
}

static rt_uint32_t rtpa_stepper_merge_result(rt_uint32_t current, rt_uint32_t next)
{
    if (current != RTPA_STEPPER_RESULT_OK)
    {
        return current;
    }

    return next;
}

static void rtpa_stepper_fail_motion_locked(rt_uint32_t motor_id, rt_uint32_t error)
{
    struct rtpa_stepper_motor *motor = &g_motors[motor_id];
    rt_bool_t was_homing = motor->homing;
    int ret;

    if (motor->initialized)
    {
        ret = rtpa_mks_servo_can_stop(&motor->cfg);
        if (ret != RT_EOK)
        {
            motor->can_error_count++;
            motor->initialized = RT_FALSE;
            (void)rtpa_mks_servo_can_reset(motor->cfg.can_bitrate);
        }
    }
    motor->moving = RT_FALSE;
    motor->homing = RT_FALSE;
    motor->pulse_blind_move = RT_FALSE;
    motor->pulse_blind_wait_ms = 0U;
    motor->linear_blind_move = RT_FALSE;
    motor->linear_blind_wait_ms = 0U;
    rtpa_stepper_clear_home_fallback_locked(motor);
    rtpa_stepper_clear_move_resend_locked(motor);
    if (was_homing)
    {
        motor->zero_valid = RT_FALSE;
    }
    motor->last_result = RTPA_STEPPER_RESULT_HW_ERROR;
    motor->last_error = error;
}

static void rtpa_stepper_abort_motion_locked(rt_uint32_t motor_id,
                                             rt_uint32_t error,
                                             const char *reason)
{
    struct rtpa_stepper_motor *motor = &g_motors[motor_id];
    rt_bool_t was_homing = motor->homing;

    rt_kprintf("mks%u abort motion reason=%s error=%u can_err=%u\n",
               (unsigned)motor_id,
               (reason != RT_NULL) ? reason : "unknown",
               (unsigned)error,
               (unsigned)motor->can_error_count);
    motor->moving = RT_FALSE;
    motor->homing = RT_FALSE;
    motor->pulse_blind_move = RT_FALSE;
    motor->pulse_blind_wait_ms = 0U;
    motor->linear_blind_move = RT_FALSE;
    motor->linear_blind_wait_ms = 0U;
    rtpa_stepper_clear_home_fallback_locked(motor);
    rtpa_stepper_clear_move_resend_locked(motor);
    if (was_homing)
    {
        motor->zero_valid = RT_FALSE;
    }
    motor->initialized = RT_FALSE;
    motor->last_result = RTPA_STEPPER_RESULT_HW_ERROR;
    motor->last_error = error;
    (void)rtpa_mks_servo_can_reset(motor->cfg.can_bitrate);
}

static void rtpa_stepper_clear_home_fallback_locked(struct rtpa_stepper_motor *motor)
{
    motor->home_stop_on_reverse = RT_FALSE;
    motor->home_has_position = RT_FALSE;
    motor->home_has_motion_dir = RT_FALSE;
    motor->home_motion_dir = 0;
    motor->home_last_position_counts = 0;
    motor->home_near_zero_count = 0U;
}

static void rtpa_stepper_clear_move_resend_locked(struct rtpa_stepper_motor *motor)
{
    motor->move_dispatch_absolute = RT_FALSE;
    motor->move_dispatch_pulse_rel = RT_FALSE;
    motor->move_dispatch_counts = 0;
    motor->move_dispatch_speed_rpm = 0U;
    motor->move_last_feedback_counts = motor->actual_position_counts;
    motor->move_resend_count = 0U;
}

static void rtpa_stepper_resend_move_locked(rt_uint32_t motor_id, rt_tick_t now)
{
    struct rtpa_stepper_motor *motor = &g_motors[motor_id];
    rt_uint8_t mks_status = 0U;
    int ret;

    if (!motor->moving || motor->homing)
    {
        return;
    }

    if (motor->move_resend_count >= RTPA_MKS_MOVE_RESEND_LIMIT)
    {
        rt_kprintf("mks%u move no progress error: resend limit reached %u/%u",
                   (unsigned)motor_id,
                   (unsigned)motor->move_resend_count,
                   (unsigned)RTPA_MKS_MOVE_RESEND_LIMIT);
        rtpa_stepper_print_i64_hex("actual", motor->actual_position_counts);
        rtpa_stepper_print_i64_hex("target", motor->target_position_counts);
        rt_kprintf("\n");
        rtpa_stepper_fail_motion_locked(motor_id, RTPA_STEPPER_RESULT_HW_ERROR);
        rtpa_stepper_status_write(motor_id);
        return;
    }

    motor->move_resend_count++;
    rt_kprintf("mks%u move no progress warning: resend=%u/%u abs=%u pulse=%u",
               (unsigned)motor_id,
               (unsigned)motor->move_resend_count,
               (unsigned)RTPA_MKS_MOVE_RESEND_LIMIT,
               motor->move_dispatch_absolute ? 1U : 0U,
               motor->move_dispatch_pulse_rel ? 1U : 0U);
    rtpa_stepper_print_i64_hex("actual", motor->actual_position_counts);
    rtpa_stepper_print_i64_hex("target", motor->target_position_counts);
    rtpa_stepper_print_i64_hex("cmd", motor->move_dispatch_counts);
    rt_kprintf("\n");

    if (motor->move_dispatch_pulse_rel)
    {
        ret = rtpa_mks_servo_can_move_pulse_rel_start(&motor->cfg,
                                                      motor->move_dispatch_counts,
                                                      motor->move_dispatch_speed_rpm,
                                                      &mks_status);
    }
    else
    {
        ret = rtpa_mks_servo_can_move_start(&motor->cfg,
                                            motor->move_dispatch_absolute,
                                            motor->move_dispatch_counts,
                                            motor->move_dispatch_speed_rpm,
                                            &mks_status);
    }
    if (ret != RT_EOK)
    {
        motor->can_error_count++;
        motor->last_error = (rt_uint32_t)(-ret);
        rt_kprintf("mks%u move no progress warning: resend rejected ret=%d status=%u can_err=%u\n",
                   (unsigned)motor_id,
                   ret,
                   (unsigned)mks_status,
                   (unsigned)motor->can_error_count);
        if (motor->move_resend_count >= RTPA_MKS_MOVE_RESEND_LIMIT)
        {
            rtpa_stepper_fail_motion_locked(motor_id, RTPA_STEPPER_RESULT_HW_ERROR);
            rtpa_stepper_status_write(motor_id);
            return;
        }
    }
    else
    {
        motor->initialized = RT_TRUE;
        motor->mks_status = mks_status;
        motor->last_result = RTPA_STEPPER_RESULT_OK;
        motor->last_error = RTPA_STEPPER_RESULT_OK;
    }

    motor->next_feedback_tick =
        now + rt_tick_from_millisecond((rt_int32_t)RTPA_MKS_MOVE_POLL_MS);
    rtpa_stepper_status_write(motor_id);
}

static void rtpa_stepper_finish_move_locked(rt_uint32_t motor_id)
{
    struct rtpa_stepper_motor *motor = &g_motors[motor_id];

    motor->moving = RT_FALSE;
    motor->homing = RT_FALSE;
    motor->pulse_blind_move = RT_FALSE;
    motor->pulse_blind_wait_ms = 0U;
    motor->linear_blind_move = RT_FALSE;
    motor->linear_blind_wait_ms = 0U;
    rtpa_stepper_clear_home_fallback_locked(motor);
    rtpa_stepper_clear_move_resend_locked(motor);
    motor->enabled = RT_TRUE;
    motor->actual_position_counts = motor->target_position_counts;
    motor->last_result = RTPA_STEPPER_RESULT_OK;
    motor->last_error = RTPA_STEPPER_RESULT_OK;
    motor->feedback_fail_count = 0U;
}

static void rtpa_stepper_finish_home_locked(rt_uint32_t motor_id)
{
    struct rtpa_stepper_motor *motor = &g_motors[motor_id];

    motor->moving = RT_FALSE;
    motor->homing = RT_FALSE;
    motor->pulse_blind_move = RT_FALSE;
    motor->pulse_blind_wait_ms = 0U;
    motor->linear_blind_move = RT_FALSE;
    motor->linear_blind_wait_ms = 0U;
    rtpa_stepper_clear_home_fallback_locked(motor);
    rtpa_stepper_clear_move_resend_locked(motor);
    motor->enabled = RT_TRUE;
    motor->zero_valid = RT_TRUE;
    motor->target_position_counts = 0;
    motor->actual_position_counts = 0;
    motor->last_result = RTPA_STEPPER_RESULT_OK;
    motor->last_error = RTPA_STEPPER_RESULT_OK;
    motor->feedback_fail_count = 0U;
    motor->stall_status = 0U;
}

static void rtpa_stepper_mark_stall_fault_locked(rt_uint32_t motor_id, rt_uint8_t stall_status)
{
    struct rtpa_stepper_motor *motor = &g_motors[motor_id];

    motor->stall_status = stall_status;
    motor->mks_status = stall_status;
    if (motor->moving)
    {
        rtpa_stepper_fail_motion_locked(motor_id, RTPA_STEPPER_RESULT_HW_ERROR);
    }
    else
    {
        motor->last_result = RTPA_STEPPER_RESULT_HW_ERROR;
        motor->last_error = RTPA_STEPPER_RESULT_HW_ERROR;
    }
}

static rt_bool_t rtpa_stepper_position_probe_fallback_locked(rt_uint32_t motor_id,
                                                            const char *reason)
{
    struct rtpa_mks_motor_feedback feedback;
    struct rtpa_stepper_motor *motor;
    int ret;

    if (motor_id >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return RT_FALSE;
    }

    motor = &g_motors[motor_id];
    feedback.actual_position_counts = motor->actual_position_counts;
    feedback.mks_status = motor->mks_status;
    feedback.can_error_count = motor->can_error_count;

    ret = rtpa_mks_servo_can_read_position(&motor->cfg, &feedback);
    if (ret != RT_EOK)
    {
        motor->can_error_count++;
        rt_kprintf("mks%u position fallback failed reason=%s ret=%d can_err=%u\n",
                   (unsigned)motor_id,
                   (reason != RT_NULL) ? reason : "unknown",
                   ret,
                   (unsigned)motor->can_error_count);
        return RT_FALSE;
    }

    if (!rtpa_stepper_axis_is_turntable(motor_id))
    {
        motor->actual_position_counts =
            rtpa_stepper_motor_to_logical_counts(motor_id, feedback.actual_position_counts);
    }
    motor->mks_status = feedback.mks_status;
    motor->can_error_count = feedback.can_error_count;
    motor->stall_status = 0U;
    motor->last_result = RTPA_STEPPER_RESULT_OK;
    motor->last_error = RTPA_STEPPER_RESULT_OK;
    motor->feedback_fail_count = 0U;
    rt_kprintf("mks%u position fallback ok reason=%s",
               (unsigned)motor_id,
               (reason != RT_NULL) ? reason : "unknown");
    rtpa_stepper_print_i64_hex("actual", motor->actual_position_counts);
    if (rtpa_stepper_axis_is_turntable(motor_id))
    {
        rtpa_stepper_print_i64_hex("raw", feedback.actual_position_counts);
    }
    rt_kprintf("\n");
    return RT_TRUE;
}

static rt_bool_t rtpa_stepper_reboot_driver_locked(rt_uint32_t motor_id, const char *reason)
{
    struct rtpa_mks_motor_feedback feedback;
    struct rtpa_stepper_motor *motor;
    int ret;

    if (motor_id >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return RT_FALSE;
    }

    motor = &g_motors[motor_id];
    rt_kprintf("mks%u recover: soft reboot driver reason=%s\n",
               (unsigned)motor_id,
               (reason != RT_NULL) ? reason : "unknown");

    ret = rtpa_mks_servo_can_clear_stall(&motor->cfg);
    if (ret != RT_EOK)
    {
        motor->can_error_count++;
        rt_kprintf("mks%u recover pre-clear-stall failed reason=%s ret=%d can_err=%u, continue to soft reboot\n",
                   (unsigned)motor_id,
                   (reason != RT_NULL) ? reason : "unknown",
                   ret,
                   (unsigned)motor->can_error_count);
    }
    else
    {
        rt_kprintf("mks%u recover pre-clear-stall ok before soft reboot reason=%s\n",
                   (unsigned)motor_id,
                   (reason != RT_NULL) ? reason : "unknown");
        rt_thread_mdelay(RTPA_MKS_STALL_RECOVER_SETTLE_MS);
    }

    ret = rtpa_mks_servo_can_reboot(&motor->cfg);
    if (ret != RT_EOK)
    {
        motor->can_error_count++;
        rt_kprintf("mks%u recover reboot command failed reason=%s ret=%d can_err=%u\n",
                   (unsigned)motor_id,
                   (reason != RT_NULL) ? reason : "unknown",
                   ret,
                   (unsigned)motor->can_error_count);
        return RT_FALSE;
    }

    rt_thread_mdelay(RTPA_MKS_DRIVER_REBOOT_WAIT_MS);
    ret = rtpa_mks_servo_can_set_reply_mode(&motor->cfg, RT_TRUE, RT_FALSE);
    if (ret != RT_EOK)
    {
        motor->can_error_count++;
        rt_kprintf("mks%u recover reboot reply-mode failed reason=%s ret=%d can_err=%u\n",
                   (unsigned)motor_id,
                   (reason != RT_NULL) ? reason : "unknown",
                   ret,
                   (unsigned)motor->can_error_count);
        return RT_FALSE;
    }

    ret = rtpa_mks_servo_can_enable(&motor->cfg, RT_TRUE);
    if (ret == RT_EOK)
    {
        ret = rtpa_mks_servo_can_set_work_mode(&motor->cfg, RTPA_MKS_WORK_MODE_SR_VFOC);
    }
    if (ret == RT_EOK)
    {
        (void)rtpa_mks_servo_can_set_sync_enabled(&motor->cfg, RT_FALSE);
    }
    if (ret != RT_EOK)
    {
        motor->can_error_count++;
        rt_kprintf("mks%u recover reboot rearm failed reason=%s ret=%d can_err=%u\n",
                   (unsigned)motor_id,
                   (reason != RT_NULL) ? reason : "unknown",
                   ret,
                   (unsigned)motor->can_error_count);
        return RT_FALSE;
    }

    feedback.actual_position_counts = motor->actual_position_counts;
    feedback.mks_status = motor->mks_status;
    feedback.can_error_count = motor->can_error_count;
    ret = rtpa_mks_servo_can_read_position(&motor->cfg, &feedback);
    if (ret != RT_EOK)
    {
        motor->can_error_count++;
        rt_kprintf("mks%u recover reboot position verify failed reason=%s ret=%d can_err=%u\n",
                   (unsigned)motor_id,
                   (reason != RT_NULL) ? reason : "unknown",
                   ret,
                   (unsigned)motor->can_error_count);
        return RT_FALSE;
    }

    motor->actual_position_counts =
        rtpa_stepper_motor_to_logical_counts(motor_id, feedback.actual_position_counts);
    motor->mks_status = feedback.mks_status;
    motor->can_error_count = feedback.can_error_count;
    motor->initialized = RT_TRUE;
    motor->enabled = RT_TRUE;
    motor->stall_status = 0U;
    motor->last_result = RTPA_STEPPER_RESULT_OK;
    motor->last_error = RTPA_STEPPER_RESULT_OK;
    motor->feedback_fail_count = 0U;
    motor->recover_fail_count = 0U;
    motor->recover_count++;
    rtpa_stepper_status_write(motor_id);
    rt_kprintf("mks%u recover reboot ok reason=%s count=%u\n",
               (unsigned)motor_id,
               (reason != RT_NULL) ? reason : "unknown",
               (unsigned)motor->recover_count);
    return RT_TRUE;
}

static void rtpa_stepper_pre_home_reboot_locked(rt_uint32_t motor_id, const char *reason)
{
    struct rtpa_stepper_motor *motor;
    int ret;

    if (motor_id >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return;
    }

    motor = &g_motors[motor_id];
    rt_kprintf("mks%u home pre-reboot reason=%s wait=%u ms\n",
               (unsigned)motor_id,
               (reason != RT_NULL) ? reason : "home",
               (unsigned)RTPA_MKS_PRE_HOME_REBOOT_WAIT_MS);

    ret = rtpa_mks_servo_can_clear_stall(&motor->cfg);
    if (ret != RT_EOK)
    {
        motor->can_error_count++;
        rt_kprintf("mks%u home pre-clear-stall failed ret=%d can_err=%u, continue to reboot\n",
                   (unsigned)motor_id,
                   ret,
                   (unsigned)motor->can_error_count);
    }
    else
    {
        rt_kprintf("mks%u home pre-clear-stall ok before reboot\n",
                   (unsigned)motor_id);
        rt_thread_mdelay(RTPA_MKS_STALL_RECOVER_SETTLE_MS);
    }

    ret = rtpa_mks_servo_can_reboot(&motor->cfg);
    if (ret != RT_EOK)
    {
        motor->can_error_count++;
        rt_kprintf("mks%u home pre-reboot command failed ret=%d can_err=%u, continue to GoHome after wait\n",
                   (unsigned)motor_id,
                   ret,
                   (unsigned)motor->can_error_count);
    }
    else
    {
        rt_kprintf("mks%u home pre-reboot command sent, continue to GoHome after wait\n",
                   (unsigned)motor_id);
    }

    motor->initialized = RT_FALSE;
    motor->enabled = RT_FALSE;
    motor->stall_status = 0U;
    motor->mks_status = 0U;
    rtpa_stepper_clear_home_fallback_locked(motor);
    rtpa_stepper_status_write(motor_id);

    rt_thread_mdelay(RTPA_MKS_PRE_HOME_REBOOT_WAIT_MS);
    (void)rtpa_mks_servo_can_reset(motor->cfg.can_bitrate);
}

static rt_bool_t rtpa_stepper_complete_linear_home_locked(rt_uint32_t motor_id)
{
    struct rtpa_mks_motor_feedback feedback;
    struct rtpa_stepper_motor *motor;
    int ret;

    if (motor_id != RTPA_STEPPER_MOTOR_LINEAR)
    {
        return RT_FALSE;
    }

    motor = &g_motors[motor_id];
    ret = rtpa_mks_servo_can_stop(&motor->cfg);
    if (ret != RT_EOK)
    {
        motor->can_error_count++;
        rt_kprintf("mks%u home complete: stop failed ret=%d can_err=%u\n",
                   (unsigned)motor_id,
                   ret,
                   (unsigned)motor->can_error_count);
        return RT_FALSE;
    }

    rt_thread_mdelay(RTPA_MKS_HOME_REARM_SETTLE_MS);
    ret = rtpa_mks_servo_can_set_reply_mode(&motor->cfg, RT_TRUE, RT_FALSE);
    if (ret == RT_EOK)
    {
        ret = rtpa_mks_servo_can_set_work_mode(&motor->cfg, RTPA_MKS_WORK_MODE_SR_VFOC);
    }
    if (ret == RT_EOK)
    {
        (void)rtpa_mks_servo_can_set_sync_enabled(&motor->cfg, RT_FALSE);
        ret = rtpa_mks_servo_can_set_zero(&motor->cfg);
    }
    if (ret != RT_EOK)
    {
        motor->can_error_count++;
        motor->initialized = RT_FALSE;
        rt_kprintf("mks%u home complete: rearm failed ret=%d can_err=%u, accept software zero without driver reboot\n",
                   (unsigned)motor_id,
                   ret,
                   (unsigned)motor->can_error_count);
        return RT_TRUE;
    }

    feedback.actual_position_counts = 0;
    feedback.mks_status = motor->mks_status;
    feedback.can_error_count = motor->can_error_count;
    ret = rtpa_mks_servo_can_read_position(&motor->cfg, &feedback);
    if (ret != RT_EOK)
    {
        motor->can_error_count++;
        motor->initialized = RT_FALSE;
        rt_kprintf("mks%u home complete: position verify failed ret=%d can_err=%u, accept software zero without driver reboot\n",
                   (unsigned)motor_id,
                   ret,
                   (unsigned)motor->can_error_count);
        return RT_TRUE;
    }

    motor->initialized = RT_TRUE;
    motor->enabled = RT_TRUE;
    motor->mks_status = feedback.mks_status;
    motor->can_error_count = feedback.can_error_count;
    return RT_TRUE;
}

static rt_bool_t rtpa_stepper_recover_driver_locked(rt_uint32_t motor_id, const char *reason)
{
    struct rtpa_mks_motor_feedback feedback;
    struct rtpa_stepper_motor *motor;
    rt_uint8_t stall_status = 0U;
    int ret;

    if (motor_id >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return RT_FALSE;
    }

    motor = &g_motors[motor_id];
    ret = rtpa_mks_servo_can_set_reply_mode(&motor->cfg, RT_TRUE, RT_FALSE);
    if (ret != RT_EOK)
    {
        motor->can_error_count++;
        rt_kprintf("mks%u recover reply-mode failed reason=%s ret=%d can_err=%u, continue\n",
                   (unsigned)motor_id,
                   (reason != RT_NULL) ? reason : "unknown",
                   ret,
                   (unsigned)motor->can_error_count);
    }

    ret = rtpa_mks_servo_can_read_stall_status(&motor->cfg, &stall_status);
    if (ret != RT_EOK)
    {
        motor->can_error_count++;
        rt_kprintf("mks%u recover read-stall failed reason=%s ret=%d can_err=%u, try position fallback\n",
                   (unsigned)motor_id,
                   (reason != RT_NULL) ? reason : "unknown",
                   ret,
                   (unsigned)motor->can_error_count);
        if (!rtpa_stepper_position_probe_fallback_locked(motor_id, "recover-read-stall"))
        {
            if (rtpa_stepper_reboot_driver_locked(motor_id, reason))
            {
                return RT_TRUE;
            }
            motor->last_result = RTPA_STEPPER_RESULT_HW_ERROR;
            motor->last_error = (rt_uint32_t)(-ret);
            motor->recover_fail_count++;
            motor->initialized = RT_FALSE;
            rtpa_stepper_status_write(motor_id);
            rt_kprintf("mks%u recover read-stall fallback failed reason=%s fail=%u/%u\n",
                       (unsigned)motor_id,
                       (reason != RT_NULL) ? reason : "unknown",
                       (unsigned)motor->recover_fail_count,
                       (unsigned)RTPA_MKS_STALL_RECOVER_FAIL_LIMIT);
            return RT_FALSE;
        }
        stall_status = 0U;
    }

    motor->stall_status = stall_status;
    motor->mks_status = stall_status;
    if (stall_status != 0U)
    {
        ret = rtpa_mks_servo_can_clear_stall(&motor->cfg);
        if (ret != RT_EOK)
        {
            if (rtpa_stepper_reboot_driver_locked(motor_id, reason))
            {
                return RT_TRUE;
            }
            motor->last_result = RTPA_STEPPER_RESULT_HW_ERROR;
            motor->last_error = (rt_uint32_t)(-ret);
            motor->can_error_count++;
            motor->recover_fail_count++;
            motor->initialized = RT_FALSE;
            rtpa_stepper_status_write(motor_id);
            rt_kprintf("mks%u recover clear-stall failed reason=%s stall=%u ret=%d fail=%u/%u\n",
                       (unsigned)motor_id,
                       (reason != RT_NULL) ? reason : "unknown",
                       (unsigned)stall_status,
                       ret,
                       (unsigned)motor->recover_fail_count,
                       (unsigned)RTPA_MKS_STALL_RECOVER_FAIL_LIMIT);
            return RT_FALSE;
        }

        rt_thread_mdelay(RTPA_MKS_STALL_RECOVER_SETTLE_MS);
    }
    else
    {
        rt_kprintf("mks%u recover: no latched stall, skip clear reason=%s\n",
                   (unsigned)motor_id,
                   (reason != RT_NULL) ? reason : "unknown");
    }

    ret = rtpa_mks_servo_can_enable(&motor->cfg, RT_TRUE);
    if (ret == RT_EOK)
    {
        motor->enabled = RT_TRUE;
        ret = rtpa_mks_servo_can_set_work_mode(&motor->cfg, RTPA_MKS_WORK_MODE_SR_VFOC);
    }
    if (ret == RT_EOK)
    {
        (void)rtpa_mks_servo_can_set_sync_enabled(&motor->cfg, RT_FALSE);
        motor->initialized = RT_TRUE;
    }
    if (ret != RT_EOK)
    {
        motor->last_result = RTPA_STEPPER_RESULT_HW_ERROR;
        motor->last_error = (rt_uint32_t)(-ret);
        motor->can_error_count++;
        motor->recover_fail_count++;
        motor->initialized = RT_FALSE;
        rtpa_stepper_status_write(motor_id);
        rt_kprintf("mks%u recover re-enable failed reason=%s ret=%d fail=%u/%u\n",
                   (unsigned)motor_id,
                   (reason != RT_NULL) ? reason : "unknown",
                   ret,
                   (unsigned)motor->recover_fail_count,
                   (unsigned)RTPA_MKS_STALL_RECOVER_FAIL_LIMIT);
        return RT_FALSE;
    }

    feedback.actual_position_counts = motor->actual_position_counts;
    feedback.mks_status = motor->mks_status;
    feedback.can_error_count = motor->can_error_count;
    ret = rtpa_mks_servo_can_read_position(&motor->cfg, &feedback);
    if (ret == RT_EOK)
    {
        if (!rtpa_stepper_axis_is_turntable(motor_id))
        {
            motor->actual_position_counts =
                rtpa_stepper_motor_to_logical_counts(motor_id, feedback.actual_position_counts);
        }
        motor->mks_status = feedback.mks_status;
        motor->can_error_count = feedback.can_error_count;
    }
    else
    {
        motor->can_error_count++;
    }

    motor->stall_status = 0U;
    motor->last_result = RTPA_STEPPER_RESULT_OK;
    motor->last_error = RTPA_STEPPER_RESULT_OK;
    motor->feedback_fail_count = 0U;
    motor->recover_fail_count = 0U;
    motor->recover_count++;
    rtpa_stepper_status_write(motor_id);
    rt_kprintf("mks%u recover ok reason=%s count=%u\n",
               (unsigned)motor_id,
               (reason != RT_NULL) ? reason : "unknown",
               (unsigned)motor->recover_count);
    return RT_TRUE;
}

static rt_uint32_t rtpa_stepper_probe_driver_error_locked(rt_uint32_t motor_id, const char *reason)
{
    struct rtpa_stepper_motor *motor;
    rt_uint8_t stall_status = 0U;
    int ret;

    if (motor_id >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return RTPA_STEPPER_RESULT_BAD_MOTOR;
    }

    motor = &g_motors[motor_id];
    ret = rtpa_mks_servo_can_read_stall_status(&motor->cfg, &stall_status);
    if (ret != RT_EOK)
    {
        motor->can_error_count++;
        motor->next_stall_watchdog_tick =
            rt_tick_get() + rt_tick_from_millisecond((rt_int32_t)RTPA_MKS_STALL_WATCHDOG_FAIL_BACKOFF_MS);
        rt_kprintf("mks%u probe read-stall failed reason=%s ret=%d can_err=%u backoff=%u ms, try position fallback\n",
                   (unsigned)motor_id,
                   (reason != RT_NULL) ? reason : "unknown",
                   ret,
                   (unsigned)motor->can_error_count,
                   (unsigned)RTPA_MKS_STALL_WATCHDOG_FAIL_BACKOFF_MS);
        if (rtpa_stepper_position_probe_fallback_locked(motor_id, "probe-read-stall"))
        {
            rtpa_stepper_status_write(motor_id);
            return RTPA_STEPPER_RESULT_OK;
        }
        motor->last_result = RTPA_STEPPER_RESULT_HW_ERROR;
        motor->last_error = (rt_uint32_t)(-ret);
        rtpa_stepper_status_write(motor_id);
        rt_kprintf("mks%u probe read-stall fallback failed reason=%s ret=%d can_err=%u\n",
                   (unsigned)motor_id,
                   (reason != RT_NULL) ? reason : "unknown",
                   ret,
                   (unsigned)motor->can_error_count);
        return RTPA_STEPPER_RESULT_HW_ERROR;
    }

    motor->stall_status = stall_status;
    if (stall_status == 0U)
    {
        return RTPA_STEPPER_RESULT_OK;
    }

    rt_kprintf("mks%u stall/error status=%u reason=%s, clear and recover\n",
               (unsigned)motor_id,
               (unsigned)stall_status,
               (reason != RT_NULL) ? reason : "unknown");
    rtpa_stepper_mark_stall_fault_locked(motor_id, stall_status);
    return rtpa_stepper_recover_driver_locked(motor_id, reason) ?
           RTPA_STEPPER_RESULT_OK : RTPA_STEPPER_RESULT_HW_ERROR;
}

static rt_uint32_t rtpa_stepper_clear_driver_error_locked(rt_uint32_t motor_id)
{
    struct rtpa_stepper_motor *motor;
    rt_uint32_t result;
    int ret;

    if (motor_id >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return RTPA_STEPPER_RESULT_BAD_MOTOR;
    }

    motor = &g_motors[motor_id];
    result = rtpa_stepper_hw_init_locked(motor->cfg.can_bitrate);
    if (result != RTPA_STEPPER_RESULT_OK)
    {
        return result;
    }

    if (motor->moving)
    {
        ret = rtpa_mks_servo_can_stop(&motor->cfg);
        if (ret != RT_EOK)
        {
            motor->can_error_count++;
        }
        motor->moving = RT_FALSE;
        motor->homing = RT_FALSE;
        rtpa_stepper_clear_home_fallback_locked(motor);
    }

    motor->recover_fail_count = 0U;
    return rtpa_stepper_recover_driver_locked(motor_id, "clear-error") ?
           RTPA_STEPPER_RESULT_OK : RTPA_STEPPER_RESULT_HW_ERROR;
}

static void rtpa_stepper_watchdog_axis_locked(rt_uint32_t motor_id, rt_tick_t now)
{
    struct rtpa_stepper_motor *motor;

    if (motor_id >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return;
    }

    motor = &g_motors[motor_id];
    if (!motor->initialized && !motor->moving)
    {
        return;
    }
    if (motor->moving || motor->homing)
    {
        /* Motion feedback owns this node while a command is active; avoid
         * watchdog diagnostic frames competing with the move/home command. */
        motor->next_stall_watchdog_tick =
            now + rt_tick_from_millisecond((rt_int32_t)RTPA_MKS_STALL_WATCHDOG_MS);
        return;
    }
    if (!rtpa_tick_reached(now, motor->next_stall_watchdog_tick))
    {
        return;
    }

    motor->next_stall_watchdog_tick =
        now + rt_tick_from_millisecond((rt_int32_t)RTPA_MKS_STALL_WATCHDOG_MS);
    (void)rtpa_stepper_probe_driver_error_locked(motor_id, "watchdog");
}

static rt_bool_t rtpa_stepper_axis_is_turntable(rt_uint32_t motor_id)
{
    return (motor_id == RTPA_STEPPER_MOTOR_TURNTABLE) ? RT_TRUE : RT_FALSE;
}

static rt_uint32_t rtpa_stepper_feedback_fail_limit(rt_uint32_t motor_id)
{
    return (motor_id == RTPA_STEPPER_MOTOR_LINEAR) ?
           RTPA_MKS_LINEAR_FEEDBACK_FAIL_LIMIT : RTPA_MKS_FEEDBACK_FAIL_LIMIT;
}

static rt_int32_t rtpa_stepper_axis_dir_sign(rt_uint32_t motor_id)
{
    return rtpa_stepper_axis_is_turntable(motor_id) ?
           RTPA_MKS_TURNTABLE_DIR_SIGN : RTPA_MKS_LINEAR_DIR_SIGN;
}

static rt_int64_t rtpa_stepper_logical_to_motor_counts(rt_uint32_t motor_id,
                                                       rt_int64_t counts)
{
    return counts * (rt_int64_t)rtpa_stepper_axis_dir_sign(motor_id);
}

static rt_int64_t rtpa_stepper_motor_to_logical_counts(rt_uint32_t motor_id,
                                                       rt_int64_t counts)
{
    return counts * (rt_int64_t)rtpa_stepper_axis_dir_sign(motor_id);
}

static rt_int64_t rtpa_stepper_div_round_nearest_i64(rt_int64_t numerator,
                                                     rt_int64_t denominator)
{
    rt_int64_t magnitude;

    if (denominator <= 0)
    {
        return 0;
    }

    if (numerator < 0)
    {
        magnitude = -numerator;
        return -((magnitude + (denominator / 2)) / denominator);
    }

    return (numerator + (denominator / 2)) / denominator;
}

static rt_int64_t rtpa_stepper_turntable_counts_to_pulses(rt_int64_t counts)
{
    rt_int64_t scaled = counts * (rt_int64_t)RTPA_MKS_PULSES_PER_REV;

    return rtpa_stepper_div_round_nearest_i64(scaled,
                                              (rt_int64_t)RTPA_MKS_ENCODER_COUNTS_PER_REV);
}

static rt_uint32_t rtpa_stepper_turntable_pulse_speed(rt_uint32_t speed_rpm)
{
    rt_uint32_t rpm = (speed_rpm == 0U) ? RTPA_MKS_TURNTABLE_PULSE_RPM_MAX : speed_rpm;

    return (rpm > RTPA_MKS_TURNTABLE_PULSE_RPM_MAX) ?
           RTPA_MKS_TURNTABLE_PULSE_RPM_MAX : rpm;
}

static rt_uint32_t rtpa_stepper_turntable_pulse_wait_ms(rt_int64_t pulses, rt_uint32_t speed_rpm)
{
    rt_uint64_t pulse_count = (rt_uint64_t)rtpa_stepper_abs_i64(pulses);
    rt_uint64_t denom;
    rt_uint64_t motion_ms;
    rt_uint64_t wait_ms;
    rt_uint32_t rpm = rtpa_stepper_turntable_pulse_speed(speed_rpm);

    if (pulse_count == 0ULL)
    {
        return RTPA_MKS_TURNTABLE_PULSE_WAIT_MIN_MS;
    }

    denom = (rt_uint64_t)rpm * (rt_uint64_t)RTPA_MKS_PULSES_PER_REV;
    motion_ms = (pulse_count * 60000ULL + denom - 1ULL) / denom;
    wait_ms = motion_ms + RTPA_MKS_TURNTABLE_PULSE_WAIT_MARGIN_MS;

    if (wait_ms < RTPA_MKS_TURNTABLE_PULSE_WAIT_MIN_MS)
    {
        wait_ms = RTPA_MKS_TURNTABLE_PULSE_WAIT_MIN_MS;
    }
    if (wait_ms > RTPA_MKS_MOVE_TIMEOUT_MS)
    {
        wait_ms = RTPA_MKS_MOVE_TIMEOUT_MS;
    }

    return (rt_uint32_t)wait_ms;
}

static rt_uint32_t rtpa_stepper_linear_blind_wait_ms(rt_int64_t delta_counts,
                                                     rt_uint32_t speed_rpm,
                                                     rt_uint32_t timeout_ms)
{
    rt_uint64_t count_delta = (rt_uint64_t)rtpa_stepper_abs_i64(delta_counts);
    rt_uint64_t denom;
    rt_uint64_t motion_ms;
    rt_uint64_t wait_ms;
    rt_uint32_t rpm = (speed_rpm == 0U) ? RTPA_MKS_DEFAULT_SPEED_RPM : speed_rpm;
    rt_uint32_t cap_ms = (timeout_ms == 0U) ? RTPA_MKS_MOVE_TIMEOUT_MS : timeout_ms;

    if (count_delta == 0ULL)
    {
        return RTPA_MKS_LINEAR_MOVE_ASSUME_MIN_MS;
    }

    denom = (rt_uint64_t)rpm * (rt_uint64_t)RTPA_MKS_ENCODER_COUNTS_PER_REV;
    motion_ms = (count_delta * 60000ULL + denom - 1ULL) / denom;
    wait_ms = motion_ms + RTPA_MKS_LINEAR_MOVE_ASSUME_MARGIN_MS;

    if (wait_ms < RTPA_MKS_LINEAR_MOVE_ASSUME_MIN_MS)
    {
        wait_ms = RTPA_MKS_LINEAR_MOVE_ASSUME_MIN_MS;
    }
    if (wait_ms > cap_ms)
    {
        wait_ms = cap_ms;
    }

    return (rt_uint32_t)wait_ms;
}

static rt_int64_t rtpa_stepper_command_to_counts(rt_uint32_t motor_id,
                                                 const struct rtpa_stepper_cmd *cmd)
{
    if ((cmd->flags & RTPA_STEPPER_CMD_FLAG_USE_COUNTS) != 0U)
    {
        return cmd->position_counts;
    }

    if (rtpa_stepper_axis_is_turntable(motor_id))
    {
        return rtpa_mks_turntable_mdeg_to_counts(cmd->degrees_mdeg);
    }

    return rtpa_mks_linear_um_to_counts(cmd->linear_um);
}

static void rtpa_stepper_clamp_linear_target_near_limit_locked(rt_int64_t *target)
{
    const rt_int64_t min_counts =
        rtpa_mks_linear_um_to_counts((rt_int32_t)RTPA_MKS_LINEAR_LIMIT_MIN_UM);
    const rt_int64_t max_counts =
        rtpa_mks_linear_um_to_counts((rt_int32_t)RTPA_MKS_LINEAR_LIMIT_MAX_UM);

    if (target == RT_NULL)
    {
        return;
    }

    if ((*target < min_counts) &&
        (*target >= (min_counts - RTPA_MKS_LINEAR_LIMIT_TOLERANCE_COUNTS)))
    {
        rt_kprintf("mks1 linear soft-limit near zero clamp");
        rtpa_stepper_print_i64_hex("target", *target);
        rt_kprintf("\n");
        *target = min_counts;
    }
    else if ((*target > max_counts) &&
             (*target <= (max_counts + RTPA_MKS_LINEAR_LIMIT_TOLERANCE_COUNTS)))
    {
        rt_kprintf("mks1 linear soft-limit near max clamp");
        rtpa_stepper_print_i64_hex("target", *target);
        rt_kprintf("\n");
        *target = max_counts;
    }
}

static rt_uint32_t rtpa_stepper_apply_linear_limit_locked(rt_uint32_t motor_id,
                                                         rt_int64_t target,
                                                         rt_uint32_t can_bitrate,
                                                         rt_bool_t *handled)
{
    struct rtpa_stepper_motor *motor;
    struct rtpa_stepper_cmd home_cmd;

    if (handled != RT_NULL)
    {
        *handled = RT_FALSE;
    }
    if (motor_id != RTPA_STEPPER_MOTOR_LINEAR)
    {
        return RTPA_STEPPER_RESULT_OK;
    }

    motor = &g_motors[motor_id];
    if (!motor->zero_valid)
    {
        return RTPA_STEPPER_RESULT_OK;
    }

    if (target < rtpa_mks_linear_um_to_counts((rt_int32_t)RTPA_MKS_LINEAR_LIMIT_MIN_UM))
    {
        rt_kprintf("mks%u linear soft-limit below zero, run home instead",
                   (unsigned)motor_id);
        rtpa_stepper_print_i64_hex("target", target);
        rt_kprintf("\n");
        if (handled != RT_NULL)
        {
            *handled = RT_TRUE;
        }
        rt_memset(&home_cmd, 0, sizeof(home_cmd));
        home_cmd.motor = motor_id;
        home_cmd.can_bitrate = can_bitrate;
        home_cmd.accel = RTPA_STEPPER_HOME_DIR_DEFAULT;
        home_cmd.home_current_ma = g_mks_linear_home_current_ma;
        home_cmd.home_offset_counts = g_mks_linear_home_retrace_counts;
        home_cmd.timeout_ms = RTPA_MKS_LINEAR_HOME_TIMEOUT_MS;
        return rtpa_stepper_home_locked(&home_cmd);
    }

    if (target > rtpa_mks_linear_um_to_counts((rt_int32_t)RTPA_MKS_LINEAR_LIMIT_MAX_UM))
    {
        rt_kprintf("mks%u linear soft-limit reject >399mm",
                   (unsigned)motor_id);
        rtpa_stepper_print_i64_hex("target", target);
        rt_kprintf("\n");
        motor->last_result = RTPA_STEPPER_RESULT_BAD_PARAM;
        motor->last_error = RTPA_STEPPER_RESULT_BAD_PARAM;
        rtpa_stepper_status_write(motor_id);
        if (handled != RT_NULL)
        {
            *handled = RT_TRUE;
        }
        return RTPA_STEPPER_RESULT_BAD_PARAM;
    }

    return RTPA_STEPPER_RESULT_OK;
}

static void rtpa_stepper_status_write(rt_uint32_t motor_id)
{
    struct rtpa_stepper_block *block = rtpa_stepper_block();
    struct rtpa_stepper_motor *motor;
    struct rtpa_stepper_motor_status *status;

    if ((block == RT_NULL) || (motor_id >= RTPA_STEPPER_MOTOR_COUNT))
    {
        return;
    }

    motor = &g_motors[motor_id];
    status = &block->motors[motor_id];

    status->magic = RTPA_STEPPER_MAGIC;
    status->version = RTPA_STEPPER_VERSION;
    status->size = RTPA_STEPPER_STATUS_SIZE;
    status->motor = motor_id;
    status->is_moving = motor->moving ? 1U : 0U;
    status->in_position = rtpa_stepper_is_in_position(motor_id) ? 1U : 0U;
    status->enabled = motor->enabled ? 1U : 0U;
    status->direction = motor->direction;
    status->target_pulses = (rt_uint32_t)((motor->target_position_counts >= 0) ?
                                          motor->target_position_counts :
                                          -motor->target_position_counts);
    status->done_pulses = (rt_uint32_t)((motor->actual_position_counts >= 0) ?
                                        motor->actual_position_counts :
                                        -motor->actual_position_counts);
    status->last_result = motor->last_result;
    status->last_error = motor->last_error;
    status->move_count = motor->move_count;
    status->pulse_per_degree = rtpa_stepper_axis_is_turntable(motor_id) ?
                               RTPA_MKS_TURNTABLE_COUNTS_PER_DEGREE : 0U;
    status->frequency_hz = 0U;
    status->transport = motor->transport;
    status->node_id = motor->cfg.node_id;
    status->can_bitrate = motor->cfg.can_bitrate;
    status->mks_status = motor->mks_status;
    status->zero_valid = motor->zero_valid ? 1U : 0U;
    status->homing = motor->homing ? 1U : 0U;
    status->can_error_count = motor->can_error_count;
    status->actual_position_counts = motor->actual_position_counts;
    status->target_position_counts = motor->target_position_counts;
    status->actual_mdeg = rtpa_stepper_axis_is_turntable(motor_id) ?
                          rtpa_mks_turntable_counts_to_mdeg(motor->actual_position_counts) : 0;
    status->actual_linear_um = rtpa_stepper_axis_is_turntable(motor_id) ?
                               0 : rtpa_mks_linear_counts_to_um(motor->actual_position_counts);
}

static void rtpa_stepper_status_write_all(void)
{
    rt_uint32_t i;

    for (i = 0; i < RTPA_STEPPER_MOTOR_COUNT; i++)
    {
        rtpa_stepper_status_write(i);
    }

    rtpa_shm_barrier();
}

static rt_uint32_t rtpa_stepper_hw_init_locked(rt_uint32_t bitrate)
{
    int ret;
    rt_uint32_t i;
    rt_uint32_t use_bitrate = (bitrate == 0U) ? RTPA_MKS_DEFAULT_BITRATE : bitrate;

    if (g_stepper_hw_ready && (g_motors[0].cfg.can_bitrate == use_bitrate))
    {
        return RTPA_STEPPER_RESULT_OK;
    }

    ret = rtpa_mks_servo_can_init(use_bitrate);
    if (ret != RT_EOK)
    {
        for (i = 0; i < RTPA_STEPPER_MOTOR_COUNT; i++)
        {
            g_motors[i].last_result = RTPA_STEPPER_RESULT_HW_ERROR;
            g_motors[i].last_error = (rt_uint32_t)(-ret);
            rtpa_stepper_status_write(i);
        }
        rtpa_shm_barrier();
        return RTPA_STEPPER_RESULT_HW_ERROR;
    }

    for (i = 0; i < RTPA_STEPPER_MOTOR_COUNT; i++)
    {
        g_motors[i].cfg.can_bitrate = use_bitrate;
        g_motors[i].initialized = RT_FALSE;
        rtpa_stepper_status_write(i);
    }

    g_stepper_hw_ready = RT_TRUE;
    rtpa_shm_barrier();
    return RTPA_STEPPER_RESULT_OK;
}

static rt_uint32_t rtpa_stepper_prepare_motor_locked_ex(rt_uint32_t motor_id,
                                                        rt_uint32_t can_bitrate,
                                                        const char *reason,
                                                        rt_bool_t ignore_probe_failure)
{
    struct rtpa_stepper_motor *motor;
    rt_uint32_t result;
    int ret;

    if (motor_id >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return RTPA_STEPPER_RESULT_BAD_MOTOR;
    }

    result = rtpa_stepper_hw_init_locked(can_bitrate);
    if (result != RTPA_STEPPER_RESULT_OK)
    {
        return result;
    }

    motor = &g_motors[motor_id];
    if (motor->initialized &&
        motor->enabled &&
        !motor->moving &&
        !motor->homing &&
        (motor->stall_status == 0U) &&
        (motor->last_result == RTPA_STEPPER_RESULT_OK))
    {
        return RTPA_STEPPER_RESULT_OK;
    }

    ret = rtpa_mks_servo_can_set_reply_mode(&motor->cfg, RT_TRUE, RT_FALSE);
    if (ret != RT_EOK)
    {
        motor->can_error_count++;
        rt_kprintf("mks%u prepare reply-mode failed reason=%s ret=%d can_err=%u, continue\n",
                   (unsigned)motor_id,
                   (reason != RT_NULL) ? reason : "unknown",
                   ret,
                   (unsigned)motor->can_error_count);
    }

    result = rtpa_stepper_probe_driver_error_locked(motor_id, reason);
    if (result != RTPA_STEPPER_RESULT_OK)
    {
        if (!ignore_probe_failure)
        {
            return result;
        }

        rt_kprintf("mks%u prepare probe failed reason=%s result=%u last_error=%u can_err=%u, continue\n",
                   (unsigned)motor_id,
                   (reason != RT_NULL) ? reason : "unknown",
                   (unsigned)result,
                   (unsigned)motor->last_error,
                   (unsigned)motor->can_error_count);
        motor->initialized = RT_FALSE;
    }

    if (!motor->initialized)
    {
        ret = rtpa_mks_servo_can_set_work_mode(&motor->cfg, RTPA_MKS_WORK_MODE_SR_VFOC);
        if (ret == RT_EOK)
        {
            (void)rtpa_mks_servo_can_set_sync_enabled(&motor->cfg, RT_FALSE);
            motor->initialized = RT_TRUE;
            motor->last_result = RTPA_STEPPER_RESULT_OK;
            motor->last_error = RTPA_STEPPER_RESULT_OK;
        }
        else
        {
            motor->can_error_count++;
            rt_kprintf("mks%u prepare set-work-mode failed reason=%s ret=%d can_err=%u, try position fallback\n",
                       (unsigned)motor_id,
                       (reason != RT_NULL) ? reason : "unknown",
                       ret,
                       (unsigned)motor->can_error_count);
            if (rtpa_stepper_position_probe_fallback_locked(motor_id, "prepare-work-mode"))
            {
                (void)rtpa_mks_servo_can_set_sync_enabled(&motor->cfg, RT_FALSE);
                motor->initialized = RT_TRUE;
                motor->last_result = RTPA_STEPPER_RESULT_OK;
                motor->last_error = RTPA_STEPPER_RESULT_OK;
                rt_kprintf("mks%u prepare: use existing work mode after position fallback\n",
                           (unsigned)motor_id);
            }
            else
            {
                motor->last_result = RTPA_STEPPER_RESULT_HW_ERROR;
                motor->last_error = (rt_uint32_t)(-ret);
            }
        }
    }

    if (motor->initialized && !motor->enabled)
    {
        ret = rtpa_mks_servo_can_enable(&motor->cfg, RT_TRUE);
        if (ret == RT_EOK)
        {
            motor->enabled = RT_TRUE;
            (void)rtpa_mks_servo_can_set_sync_enabled(&motor->cfg, RT_FALSE);
            motor->last_result = RTPA_STEPPER_RESULT_OK;
            motor->last_error = RTPA_STEPPER_RESULT_OK;
        }
        else
        {
            motor->can_error_count++;
            motor->initialized = RT_FALSE;
            motor->last_result = RTPA_STEPPER_RESULT_HW_ERROR;
            motor->last_error = (rt_uint32_t)(-ret);
            rt_kprintf("mks%u prepare enable failed reason=%s ret=%d can_err=%u\n",
                       (unsigned)motor_id,
                       (reason != RT_NULL) ? reason : "unknown",
                       ret,
                       (unsigned)motor->can_error_count);
        }
    }

    rtpa_stepper_status_write(motor_id);
    rtpa_shm_barrier();

    return motor->last_result;
}

static rt_uint32_t rtpa_stepper_prepare_motor_locked(rt_uint32_t motor_id, rt_uint32_t can_bitrate)
{
    return rtpa_stepper_prepare_motor_locked_ex(motor_id,
                                                can_bitrate,
                                                "prepare",
                                                RT_FALSE);
}

static rt_bool_t rtpa_stepper_feedback_update_locked(rt_uint32_t motor_id, rt_tick_t now)
{
    struct rtpa_mks_motor_feedback feedback;
    struct rtpa_stepper_motor *motor = &g_motors[motor_id];
    rt_uint32_t poll_ms;
    int ret;

    if (!rtpa_tick_reached(now, motor->next_feedback_tick))
    {
        return RT_FALSE;
    }

    poll_ms = motor->home_stop_on_reverse ?
              RTPA_MKS_HOME_FALLBACK_POLL_MS : RTPA_MKS_MOVE_POLL_MS;
    motor->next_feedback_tick = now + rt_tick_from_millisecond((rt_int32_t)poll_ms);
    feedback.actual_position_counts = motor->actual_position_counts;
    feedback.mks_status = motor->mks_status;
    feedback.can_error_count = motor->can_error_count;

    ret = rtpa_mks_servo_can_read_position(&motor->cfg, &feedback);
    if (ret == RT_EOK)
    {
        motor->actual_position_counts =
            rtpa_stepper_motor_to_logical_counts(motor_id, feedback.actual_position_counts);
        motor->mks_status = feedback.mks_status;
        motor->can_error_count = feedback.can_error_count;
        motor->feedback_fail_count = 0U;
        return RT_TRUE;
    }
    else
    {
        motor->can_error_count++;
        motor->feedback_fail_count++;
        motor->last_error = (rt_uint32_t)(-ret);
        return RT_FALSE;
    }
}

static void rtpa_stepper_home_fallback_update_locked(rt_uint32_t motor_id)
{
    struct rtpa_stepper_motor *motor = &g_motors[motor_id];
    rt_int64_t pos = motor->actual_position_counts;
    rt_int64_t delta;
    rt_int32_t dir;
    int ret;

    if (!motor->home_has_position)
    {
        motor->home_last_position_counts = pos;
        motor->home_has_position = RT_TRUE;
        return;
    }

    delta = pos - motor->home_last_position_counts;
    if (rtpa_stepper_abs_i64(delta) < RTPA_MKS_HOME_FALLBACK_MIN_DELTA_COUNTS)
    {
        return;
    }

    dir = (delta > 0) ? 1 : -1;
    if (!motor->home_has_motion_dir)
    {
        motor->home_motion_dir = dir;
        motor->home_has_motion_dir = RT_TRUE;
        motor->home_last_position_counts = pos;
        rt_kprintf("mks%u home fallback: motion dir=%d",
                   (unsigned)motor_id,
                   (int)dir);
        rtpa_stepper_print_i64_hex("pos", pos);
        rt_kprintf("\n");
        return;
    }

    if (dir != motor->home_motion_dir)
    {
        rt_kprintf("mks%u home fallback: reverse detected",
                   (unsigned)motor_id);
        rtpa_stepper_print_i64_hex("prev", motor->home_last_position_counts);
        rtpa_stepper_print_i64_hex("pos", pos);
        rt_kprintf(", stop and zero\n");
        ret = rtpa_mks_servo_can_stop(&motor->cfg);
        if (ret == RT_EOK)
        {
            rt_thread_mdelay(10);
            ret = rtpa_mks_servo_can_set_zero(&motor->cfg);
        }

        if (ret == RT_EOK)
        {
            rtpa_stepper_finish_home_locked(motor_id);
        }
        else
        {
            rt_kprintf("mks%u home fallback: stop/zero failed ret=%d\n",
                       (unsigned)motor_id,
                       ret);
            rtpa_stepper_fail_motion_locked(motor_id, RTPA_STEPPER_RESULT_HW_ERROR);
        }
        rtpa_stepper_status_write(motor_id);
        return;
    }

    motor->home_last_position_counts = pos;
}

static rt_bool_t rtpa_stepper_home_status_update_locked(rt_uint32_t motor_id, rt_tick_t now)
{
    struct rtpa_stepper_motor *motor = &g_motors[motor_id];
    rt_uint8_t single_status = 0U;
    rt_uint8_t limit_status = 0U;
    int ret;

    if (!rtpa_tick_reached(now, motor->next_feedback_tick))
    {
        return RT_FALSE;
    }

    motor->next_feedback_tick = now + rt_tick_from_millisecond(RTPA_MKS_HOME_STATUS_POLL_MS);
    ret = rtpa_mks_servo_can_read_home_status(&motor->cfg, &single_status, &limit_status);
    if (ret != RT_EOK)
    {
        motor->can_error_count++;
        motor->feedback_fail_count++;
        motor->last_error = (rt_uint32_t)(-ret);
        return RT_TRUE;
    }

    motor->mks_status = limit_status;
    motor->feedback_fail_count = 0U;

    if (limit_status == 1U)
    {
        rt_kprintf("mks%u home: limit status success single=%u limit=%u\n",
                   (unsigned)motor_id,
                   (unsigned)single_status,
                   (unsigned)limit_status);
        rtpa_stepper_finish_home_locked(motor_id);
        rtpa_stepper_status_write(motor_id);
    }
    else if (limit_status == 2U)
    {
        rt_kprintf("mks%u home: limit status failed single=%u limit=%u\n",
                   (unsigned)motor_id,
                   (unsigned)single_status,
                   (unsigned)limit_status);
        rtpa_stepper_fail_motion_locked(motor_id, RTPA_STEPPER_RESULT_HW_ERROR);
        rtpa_stepper_status_write(motor_id);
    }

    return RT_TRUE;
}

static void rtpa_stepper_home_position_fallback_locked(rt_uint32_t motor_id, rt_tick_t now)
{
    struct rtpa_mks_motor_feedback feedback;
    struct rtpa_stepper_motor *motor = &g_motors[motor_id];
    rt_int64_t delta;
    int ret;

    if (!rtpa_tick_reached(now, motor->start_tick + rtpa_stepper_ms_to_tick(RTPA_MKS_HOME_POSITION_MIN_MS)))
    {
        return;
    }

    feedback.actual_position_counts = motor->actual_position_counts;
    feedback.mks_status = motor->mks_status;
    feedback.can_error_count = motor->can_error_count;
    ret = rtpa_mks_servo_can_read_position(&motor->cfg, &feedback);
    if (ret != RT_EOK)
    {
        motor->can_error_count++;
        motor->feedback_fail_count++;
        motor->last_error = (rt_uint32_t)(-ret);
        motor->home_near_zero_count = 0U;
        return;
    }

    motor->actual_position_counts =
        rtpa_stepper_motor_to_logical_counts(motor_id, feedback.actual_position_counts);
    motor->can_error_count = feedback.can_error_count;
    motor->feedback_fail_count = 0U;

    delta = rtpa_stepper_abs_i64(motor->actual_position_counts - motor->target_position_counts);
    if (delta <= RTPA_MKS_HOME_POSITION_TOLERANCE_COUNTS)
    {
        motor->home_near_zero_count++;
    }
    else
    {
        motor->home_near_zero_count = 0U;
    }

    if (motor->home_near_zero_count >= RTPA_MKS_HOME_POSITION_STABLE_POLLS)
    {
        rt_kprintf("mks%u home: near-zero fallback success count=%u\n",
                   (unsigned)motor_id,
                   (unsigned)motor->home_near_zero_count);
        rtpa_stepper_finish_home_locked(motor_id);
        rtpa_stepper_status_write(motor_id);
    }
}

static void rtpa_stepper_update_progress_locked(rt_uint32_t motor_id, rt_tick_t now)
{
    struct rtpa_stepper_motor *motor = &g_motors[motor_id];
    rt_int64_t delta;
    rt_int64_t tolerance;
    rt_bool_t timed_out;
    rt_bool_t feedback_updated;

    if (!motor->moving)
    {
        return;
    }

    if (g_mks_dual_blind_motion && !motor->homing)
    {
        return;
    }

    timed_out = rtpa_tick_reached(now, motor->timeout_tick);

    if (motor->homing && motor->home_stop_on_reverse)
    {
        feedback_updated = rtpa_stepper_feedback_update_locked(motor_id, now);
        if (feedback_updated)
        {
            rtpa_stepper_home_fallback_update_locked(motor_id);
        }

        if (motor->moving &&
            (timed_out || (motor->feedback_fail_count >= RTPA_MKS_FEEDBACK_FAIL_LIMIT)))
        {
            rt_kprintf("mks%u home fallback: timeout/fb_fail timeout=%u fb_fail=%u\n",
                       (unsigned)motor_id,
                       timed_out ? 1U : 0U,
                       (unsigned)motor->feedback_fail_count);
            rtpa_stepper_abort_motion_locked(motor_id,
                                             RTPA_STEPPER_RESULT_HW_ERROR,
                                             timed_out ? "home-fallback-timeout" : "home-fallback-feedback");
            rtpa_stepper_status_write(motor_id);
        }
        return;
    }

    if (motor->homing)
    {
        if (motor_id == RTPA_STEPPER_MOTOR_LINEAR)
        {
            if (!rtpa_tick_reached(now, motor->start_tick + rtpa_stepper_ms_to_tick(g_mks_linear_home_assume_done_ms)))
            {
                return;
            }

            if (!g_mks_auto_home_quiet)
            {
                rt_kprintf("mks%u home: blind wait done, verify driver before success wait=%u ms\n",
                           (unsigned)motor_id,
                           (unsigned)g_mks_linear_home_assume_done_ms);
            }
            if (rtpa_stepper_complete_linear_home_locked(motor_id))
            {
                rtpa_stepper_finish_home_locked(motor_id);
            }
            else
            {
                rt_kprintf("mks%u home: driver did not recover after blind wait\n",
                           (unsigned)motor_id);
                rtpa_stepper_fail_motion_locked(motor_id, RTPA_STEPPER_RESULT_HW_ERROR);
            }
            rtpa_stepper_status_write(motor_id);
            return;
        }

        if (rtpa_stepper_home_status_update_locked(motor_id, now) && motor->moving)
        {
            rtpa_stepper_home_position_fallback_locked(motor_id, now);
        }
        if (motor->moving &&
            (timed_out || (motor->feedback_fail_count >= RTPA_MKS_FEEDBACK_FAIL_LIMIT)))
        {
            rt_kprintf("mks%u home: status wait failed timeout=%u fb_fail=%u\n",
                       (unsigned)motor_id,
                       timed_out ? 1U : 0U,
                       (unsigned)motor->feedback_fail_count);
            rtpa_stepper_abort_motion_locked(motor_id,
                                             RTPA_STEPPER_RESULT_HW_ERROR,
                                             timed_out ? "home-status-timeout" : "home-status-feedback");
            rtpa_stepper_status_write(motor_id);
        }
        return;
    }

    if (motor->pulse_blind_move)
    {
        if (!rtpa_tick_reached(now, motor->pulse_blind_done_tick))
        {
            /* FD pulse-relative turntable moves do not have a reliable absolute
             * encoder target in this coordinate mode; avoid feedback probes and
             * resend logic that can duplicate the motion command. */
            return;
        }
        rt_kprintf("mks%u pulse blind move done wait=%u ms",
                   (unsigned)motor_id,
                   (unsigned)motor->pulse_blind_wait_ms);
        rtpa_stepper_print_i64_hex("target", motor->target_position_counts);
        rt_kprintf("\n");
        rtpa_stepper_finish_move_locked(motor_id);
        rtpa_stepper_status_write(motor_id);
        return;
    }

    if ((motor_id == RTPA_STEPPER_MOTOR_LINEAR) && motor->linear_blind_move)
    {
        if (!rtpa_tick_reached(now, motor->linear_blind_done_tick))
        {
            /* linear blind move waiting: avoid status/position probes that can disturb MKS command execution. */
            return;
        }
        rt_kprintf("mks%u linear blind move done wait=%u ms fb_fail=%u",
                   (unsigned)motor_id,
                   (unsigned)motor->linear_blind_wait_ms,
                   (unsigned)motor->feedback_fail_count);
        rtpa_stepper_print_i64_hex("target", motor->target_position_counts);
        rt_kprintf("\n");
        rtpa_stepper_finish_move_locked(motor_id);
        rtpa_stepper_status_write(motor_id);
        return;
    }

    feedback_updated = rtpa_stepper_feedback_update_locked(motor_id, now);
    if (!feedback_updated &&
        !motor->linear_blind_move &&
        (motor->feedback_fail_count >= rtpa_stepper_feedback_fail_limit(motor_id)))
    {
        rt_kprintf("mks%u move: feedback failed %u times, abort before command path stalls\n",
                   (unsigned)motor_id,
                   (unsigned)motor->feedback_fail_count);
        rtpa_stepper_abort_motion_locked(motor_id,
                                         RTPA_STEPPER_RESULT_HW_ERROR,
                                         "move-feedback");
        rtpa_stepper_status_write(motor_id);
        return;
    }

    delta = motor->target_position_counts - motor->actual_position_counts;
    if (delta < 0)
    {
        delta = -delta;
    }
    tolerance = rtpa_stepper_position_tolerance(motor_id);

    if (delta <= tolerance)
    {
        rtpa_stepper_finish_move_locked(motor_id);
        rtpa_stepper_status_write(motor_id);
        return;
    }

    if (timed_out)
    {
        rtpa_stepper_fail_motion_locked(motor_id, RTPA_STEPPER_RESULT_HW_ERROR);
        rtpa_stepper_status_write(motor_id);
        return;
    }

    if (feedback_updated)
    {
        rt_int64_t progress_delta =
            motor->actual_position_counts - motor->move_last_feedback_counts;
        if (progress_delta < 0)
        {
            progress_delta = -progress_delta;
        }

        if (progress_delta >= RTPA_MKS_MOVE_PROGRESS_MIN_DELTA_COUNTS)
        {
            motor->move_last_feedback_counts = motor->actual_position_counts;
        }
        else
        {
            rtpa_stepper_resend_move_locked(motor_id, now);
        }
    }
}

static rt_uint32_t rtpa_stepper_stop_locked(rt_uint32_t motor_id, rt_uint32_t can_bitrate)
{
    struct rtpa_stepper_motor *motor;
    int ret;

    if (motor_id >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return RTPA_STEPPER_RESULT_BAD_MOTOR;
    }

    if (rtpa_stepper_prepare_motor_locked(motor_id, can_bitrate) != RTPA_STEPPER_RESULT_OK)
    {
        return RTPA_STEPPER_RESULT_HW_ERROR;
    }

    motor = &g_motors[motor_id];
    ret = rtpa_mks_servo_can_stop(&motor->cfg);
    motor->moving = RT_FALSE;
    motor->homing = RT_FALSE;
    motor->pulse_blind_move = RT_FALSE;
    motor->pulse_blind_wait_ms = 0U;
    motor->linear_blind_move = RT_FALSE;
    motor->linear_blind_wait_ms = 0U;
    rtpa_stepper_clear_home_fallback_locked(motor);
    rtpa_stepper_clear_move_resend_locked(motor);
    motor->enabled = RT_FALSE;
    motor->last_result = rtpa_stepper_result_from_ret(ret);
    motor->last_error = (ret == RT_EOK) ? 0U : (rt_uint32_t)(-ret);
    rtpa_stepper_status_write(motor_id);

    return motor->last_result;
}

static rt_uint32_t rtpa_stepper_enable_locked(rt_uint32_t motor_id, rt_bool_t enable,
                                              rt_uint32_t can_bitrate)
{
    struct rtpa_stepper_motor *motor;
    int ret;

    if (motor_id >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return RTPA_STEPPER_RESULT_BAD_MOTOR;
    }

    if (rtpa_stepper_prepare_motor_locked(motor_id, can_bitrate) != RTPA_STEPPER_RESULT_OK)
    {
        return RTPA_STEPPER_RESULT_HW_ERROR;
    }

    motor = &g_motors[motor_id];
    ret = rtpa_mks_servo_can_enable(&motor->cfg, enable);
    motor->enabled = (ret == RT_EOK) ? enable : motor->enabled;
    motor->last_result = rtpa_stepper_result_from_ret(ret);
    motor->last_error = (ret == RT_EOK) ? 0U : (rt_uint32_t)(-ret);
    rtpa_stepper_status_write(motor_id);

    return motor->last_result;
}

static rt_uint32_t rtpa_stepper_move_counts_locked(rt_uint32_t motor_id,
                                                  rt_bool_t absolute,
                                                  rt_int64_t counts,
                                                  rt_uint32_t speed_rpm,
                                                  rt_uint32_t can_bitrate,
                                                  rt_uint32_t timeout_ms)
{
    struct rtpa_stepper_motor *motor;
    rt_int64_t target;
    rt_int64_t motor_counts;
    rt_bool_t dispatch_absolute;
    rt_bool_t dispatch_pulse_rel;
    rt_int64_t dispatch_counts;
    rt_uint32_t dispatch_speed_rpm;
    rt_bool_t limit_handled = RT_FALSE;
    rt_uint32_t limit_result;
    rt_uint8_t mks_status = 0U;
    int ret;

    if (motor_id >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return RTPA_STEPPER_RESULT_BAD_MOTOR;
    }

    if (rtpa_stepper_prepare_motor_locked(motor_id, can_bitrate) != RTPA_STEPPER_RESULT_OK)
    {
        return RTPA_STEPPER_RESULT_HW_ERROR;
    }

    motor = &g_motors[motor_id];
    if (motor->moving)
    {
        motor->last_result = RTPA_STEPPER_RESULT_BUSY;
        motor->last_error = RTPA_STEPPER_RESULT_BUSY;
        rtpa_stepper_status_write(motor_id);
        return RTPA_STEPPER_RESULT_BUSY;
    }

    if (absolute && !motor->zero_valid)
    {
        motor->last_result = RTPA_STEPPER_RESULT_BAD_PARAM;
        motor->last_error = RTPA_STEPPER_RESULT_BAD_PARAM;
        rtpa_stepper_status_write(motor_id);
        return RTPA_STEPPER_RESULT_BAD_PARAM;
    }

    target = absolute ? counts : (motor->actual_position_counts + counts);
    if ((motor_id == RTPA_STEPPER_MOTOR_LINEAR) && motor->zero_valid)
    {
        rtpa_stepper_clamp_linear_target_near_limit_locked(&target);
    }
    limit_result = rtpa_stepper_apply_linear_limit_locked(motor_id,
                                                          target,
                                                          can_bitrate,
                                                          &limit_handled);
    if (limit_handled || (limit_result != RTPA_STEPPER_RESULT_OK))
    {
        return limit_result;
    }
    motor_counts = rtpa_stepper_logical_to_motor_counts(motor_id, counts);
    dispatch_absolute = absolute;
    dispatch_pulse_rel = RT_FALSE;
    dispatch_counts = motor_counts;
    dispatch_speed_rpm = speed_rpm;
    if ((motor_id == RTPA_STEPPER_MOTOR_TURNTABLE) && !absolute)
    {
        dispatch_pulse_rel = RT_TRUE;
        dispatch_counts = -rtpa_stepper_turntable_counts_to_pulses(motor_counts);
        if ((dispatch_counts == 0) && (motor_counts != 0))
        {
            dispatch_counts = (motor_counts > 0) ? -1 : 1;
        }
        dispatch_speed_rpm = rtpa_stepper_turntable_pulse_speed(speed_rpm);
    }
    if (motor_id == RTPA_STEPPER_MOTOR_LINEAR)
    {
        if (!absolute)
        {
            dispatch_absolute = RT_TRUE;
            dispatch_counts = rtpa_stepper_logical_to_motor_counts(motor_id, target);
        }

        ret = rtpa_mks_servo_can_enable(&motor->cfg, RT_TRUE);
        if (ret == RT_EOK)
        {
            motor->enabled = RT_TRUE;
            ret = rtpa_mks_servo_can_set_work_mode(&motor->cfg, RTPA_MKS_WORK_MODE_SR_VFOC);
        }
        if (ret != RT_EOK)
        {
            motor->can_error_count++;
            rt_kprintf("mks%u linear move rearm warning ret=%d can_err=%u, send move anyway\n",
                       (unsigned)motor_id,
                       ret,
                       (unsigned)motor->can_error_count);
        }
        else
        {
            motor->initialized = RT_TRUE;
        }
        (void)rtpa_mks_servo_can_set_sync_enabled(&motor->cfg, RT_FALSE);
    }
    if (dispatch_pulse_rel)
    {
        ret = rtpa_mks_servo_can_move_pulse_rel_start(&motor->cfg,
                                                      dispatch_counts,
                                                      dispatch_speed_rpm,
                                                      &mks_status);
    }
    else
    {
        ret = rtpa_mks_servo_can_move_start(&motor->cfg,
                                            dispatch_absolute,
                                            dispatch_counts,
                                            dispatch_speed_rpm,
                                            &mks_status);
    }
    rtpa_stepper_clear_home_fallback_locked(motor);
    rtpa_stepper_clear_move_resend_locked(motor);
    motor->last_result = rtpa_stepper_result_from_ret(ret);
    motor->last_error = (ret == RT_EOK) ? 0U : (rt_uint32_t)(-ret);

    if (ret == RT_EOK)
    {
        motor->enabled = RT_TRUE;
        motor->moving = RT_TRUE;
        motor->homing = RT_FALSE;
        motor->mks_status = mks_status;
        motor->direction = (counts < 0) ? -1 : 1;
        motor->target_position_counts = target;
        motor->start_tick = rt_tick_get();
        motor->timeout_tick = motor->start_tick + rtpa_stepper_ms_to_tick(timeout_ms);
        motor->next_feedback_tick =
            motor->start_tick + rt_tick_from_millisecond((rt_int32_t)RTPA_MKS_MOVE_POLL_MS);
        motor->feedback_fail_count = 0U;
        motor->pulse_blind_move = RT_FALSE;
        motor->pulse_blind_wait_ms = 0U;
        motor->linear_blind_move = RT_FALSE;
        motor->linear_blind_wait_ms = 0U;
        if (dispatch_pulse_rel)
        {
            motor->pulse_blind_wait_ms =
                rtpa_stepper_turntable_pulse_wait_ms(dispatch_counts, dispatch_speed_rpm);
            motor->pulse_blind_done_tick =
                motor->start_tick + rt_tick_from_millisecond((rt_int32_t)motor->pulse_blind_wait_ms);
            motor->pulse_blind_move = RT_TRUE;
        }
        if (motor_id == RTPA_STEPPER_MOTOR_LINEAR)
        {
            motor->linear_blind_wait_ms =
                rtpa_stepper_linear_blind_wait_ms(target - motor->actual_position_counts,
                                                  dispatch_speed_rpm,
                                                  timeout_ms);
            motor->linear_blind_done_tick =
                motor->start_tick + rt_tick_from_millisecond((rt_int32_t)motor->linear_blind_wait_ms);
            motor->linear_blind_move = RT_TRUE;
        }
        motor->move_dispatch_absolute = dispatch_absolute;
        motor->move_dispatch_pulse_rel = dispatch_pulse_rel;
        motor->move_dispatch_counts = dispatch_counts;
        motor->move_dispatch_speed_rpm = dispatch_speed_rpm;
        motor->move_last_feedback_counts = motor->actual_position_counts;
        motor->move_resend_count = 0U;
        motor->move_count++;
    }

    rtpa_stepper_status_write(motor_id);
    return motor->last_result;
}

static rt_uint32_t rtpa_stepper_home_locked(const struct rtpa_stepper_cmd *cmd)
{
    struct rtpa_stepper_motor *motor;
    rt_uint32_t current_ma;
    rt_int64_t offset;
    rt_int64_t motor_offset;
    rt_bool_t home_stop_on_reverse = RT_FALSE;
    int ret;

    if (cmd->motor >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return RTPA_STEPPER_RESULT_BAD_MOTOR;
    }

    motor = &g_motors[cmd->motor];
    if (cmd->motor == RTPA_STEPPER_MOTOR_TURNTABLE)
    {
        ret = RT_EOK;
        if (motor->moving && motor->initialized)
        {
            ret = rtpa_mks_servo_can_stop(&motor->cfg);
            rt_thread_mdelay(10);
        }

        if (ret == RT_EOK && motor->initialized)
        {
            (void)rtpa_mks_servo_can_set_zero(&motor->cfg);
        }

        motor->moving = RT_FALSE;
        motor->homing = RT_FALSE;
        rtpa_stepper_clear_home_fallback_locked(motor);
        motor->last_result = rtpa_stepper_result_from_ret(ret);
        motor->last_error = (ret == RT_EOK) ? 0U : (rt_uint32_t)(-ret);
        if (ret == RT_EOK)
        {
            motor->zero_valid = RT_TRUE;
            motor->actual_position_counts = 0;
            motor->target_position_counts = 0;
        }
        rtpa_stepper_status_write(cmd->motor);
        return motor->last_result;
    }

    if (cmd->motor == RTPA_STEPPER_MOTOR_LINEAR)
    {
        rtpa_stepper_pre_home_reboot_locked(cmd->motor, "home-before-gohome");
    }

    if (rtpa_stepper_prepare_motor_locked_ex(cmd->motor,
                                             cmd->can_bitrate,
                                             "home-prepare",
                                             RT_TRUE) != RTPA_STEPPER_RESULT_OK)
    {
        rt_kprintf("mks%u home: prepare failed, abort\n", (unsigned)cmd->motor);
        return RTPA_STEPPER_RESULT_HW_ERROR;
    }

    motor = &g_motors[cmd->motor];
    if (motor->moving)
    {
        motor->last_result = RTPA_STEPPER_RESULT_BUSY;
        motor->last_error = RTPA_STEPPER_RESULT_BUSY;
        rtpa_stepper_status_write(cmd->motor);
        return RTPA_STEPPER_RESULT_BUSY;
    }

    if (cmd->home_current_ma != 0U)
    {
        current_ma = cmd->home_current_ma;
    }
    else if (cmd->motor == RTPA_STEPPER_MOTOR_LINEAR)
    {
        current_ma = g_mks_linear_home_current_ma;
    }
    else
    {
        current_ma = RTPA_MKS_HOME_CURRENT_MA;
    }
    offset = cmd->home_offset_counts;
    motor_offset = rtpa_stepper_logical_to_motor_counts(cmd->motor, offset);
    if (cmd->motor == RTPA_STEPPER_MOTOR_LINEAR)
    {
        rt_uint32_t home_dir = (cmd->accel <= 1U) ? cmd->accel : RTPA_MKS_LINEAR_HOME_DIR;
        int setup_ret;

        setup_ret = rtpa_mks_servo_can_enable(&motor->cfg, RT_TRUE);
        if (setup_ret != RT_EOK)
        {
            rt_kprintf("mks home: linear enable failed, abort result=%d\n",
                       setup_ret);
            ret = setup_ret;
        }
        else
        {
            setup_ret = rtpa_mks_servo_can_set_home_params(&motor->cfg,
                                                           0U,
                                                           home_dir,
                                                           RTPA_MKS_LINEAR_HOME_SPEED_RPM,
                                                           0U,
                                                           1U);
            if (setup_ret != RT_EOK)
            {
                rt_kprintf("mks home: linear home params failed, abort result=%d\n",
                           setup_ret);
                ret = setup_ret;
            }
            else
            {
                rt_thread_mdelay(RTPA_MKS_HOME_PARAM_APPLY_DELAY_MS);
                setup_ret = rtpa_mks_servo_can_set_home_limit(&motor->cfg,
                                                              offset,
                                                              current_ma);
                if (setup_ret != RT_EOK)
                {
                    rt_kprintf("mks home: linear home limit failed result=%d, abort before GoHome to avoid default backoff\n",
                               setup_ret);
                    ret = setup_ret;
                }
                else
                {
                    rt_thread_mdelay(RTPA_MKS_HOME_LIMIT_APPLY_DELAY_MS);
                    ret = RT_EOK;
                }
            }
        }
    }
    else
    {
        ret = RT_EOK;
    }
    if (ret == RT_EOK)
    {
        ret = rtpa_mks_servo_can_home(&motor->cfg, current_ma, motor_offset);
    }
    motor->last_result = rtpa_stepper_result_from_ret(ret);
    motor->last_error = (ret == RT_EOK) ? 0U : (rt_uint32_t)(-ret);
    if (ret == RT_EOK)
    {
        motor->enabled = RT_TRUE;
        motor->moving = RT_TRUE;
        motor->homing = RT_TRUE;
        rtpa_stepper_clear_home_fallback_locked(motor);
        motor->home_stop_on_reverse = home_stop_on_reverse;
        motor->target_position_counts = 0;
        motor->start_tick = rt_tick_get();
        motor->timeout_tick = motor->start_tick + rtpa_stepper_ms_to_tick(cmd->timeout_ms);
        motor->next_feedback_tick = motor->start_tick + rt_tick_from_millisecond(RTPA_MKS_HOME_STATUS_POLL_MS);
        motor->feedback_fail_count = 0U;
    }
    rtpa_stepper_status_write(cmd->motor);

    return motor->last_result;
}

static rt_uint32_t rtpa_stepper_set_zero_locked(rt_uint32_t motor_id, rt_uint32_t can_bitrate)
{
    struct rtpa_stepper_motor *motor;
    int ret;

    if (motor_id >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return RTPA_STEPPER_RESULT_BAD_MOTOR;
    }

    if (rtpa_stepper_prepare_motor_locked(motor_id, can_bitrate) != RTPA_STEPPER_RESULT_OK)
    {
        return RTPA_STEPPER_RESULT_HW_ERROR;
    }

    motor = &g_motors[motor_id];
    ret = rtpa_mks_servo_can_set_zero(&motor->cfg);
    rtpa_stepper_clear_home_fallback_locked(motor);
    motor->last_result = rtpa_stepper_result_from_ret(ret);
    motor->last_error = (ret == RT_EOK) ? 0U : (rt_uint32_t)(-ret);
    if (ret == RT_EOK)
    {
        motor->zero_valid = RT_TRUE;
        motor->actual_position_counts = 0;
        motor->target_position_counts = 0;
    }
    rtpa_stepper_status_write(motor_id);

    return motor->last_result;
}

static rt_uint32_t rtpa_stepper_read_pos_locked(rt_uint32_t motor_id, rt_uint32_t can_bitrate)
{
    struct rtpa_mks_motor_feedback feedback;
    struct rtpa_stepper_motor *motor;
    int ret;

    if (motor_id >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return RTPA_STEPPER_RESULT_BAD_MOTOR;
    }

    if (rtpa_stepper_prepare_motor_locked(motor_id, can_bitrate) != RTPA_STEPPER_RESULT_OK)
    {
        return RTPA_STEPPER_RESULT_HW_ERROR;
    }

    motor = &g_motors[motor_id];
    feedback.actual_position_counts = motor->actual_position_counts;
    feedback.mks_status = motor->mks_status;
    feedback.can_error_count = motor->can_error_count;
    ret = rtpa_mks_servo_can_read_position(&motor->cfg, &feedback);
    motor->last_result = rtpa_stepper_result_from_ret(ret);
    motor->last_error = (ret == RT_EOK) ? 0U : (rt_uint32_t)(-ret);
    if (ret == RT_EOK)
    {
        motor->actual_position_counts =
            rtpa_stepper_motor_to_logical_counts(motor_id, feedback.actual_position_counts);
        motor->mks_status = feedback.mks_status;
        motor->can_error_count = feedback.can_error_count;
    }
    else
    {
        motor->can_error_count++;
    }
    rtpa_stepper_status_write(motor_id);

    return motor->last_result;
}

int rtpa_stepper_move(rt_uint32_t motor, rt_int32_t degrees_mdeg)
{
    rt_uint32_t result;

    rtpa_stepper_lock();
    result = rtpa_stepper_move_counts_locked(motor,
                                             RT_FALSE,
                                             rtpa_mks_turntable_mdeg_to_counts(degrees_mdeg),
                                             RTPA_MKS_DEFAULT_SPEED_RPM,
                                             0U,
                                             0U);
    rtpa_stepper_unlock();

    return (result == RTPA_STEPPER_RESULT_OK) ? RT_EOK : -RT_ERROR;
}

int rtpa_stepper_stop(rt_uint32_t motor)
{
    rt_uint32_t result;
    rt_uint32_t i;

    rtpa_stepper_lock();
    if (motor >= RTPA_STEPPER_MOTOR_COUNT)
    {
        result = RTPA_STEPPER_RESULT_OK;
        for (i = 0; i < RTPA_STEPPER_MOTOR_COUNT; i++)
        {
            result = rtpa_stepper_merge_result(result, rtpa_stepper_stop_locked(i, 0U));
        }
    }
    else
    {
        result = rtpa_stepper_stop_locked(motor, 0U);
    }
    rtpa_stepper_unlock();

    return (result == RTPA_STEPPER_RESULT_OK) ? RT_EOK : -RT_ERROR;
}

static rt_uint32_t rtpa_stepper_process_cmd_locked(const struct rtpa_stepper_cmd *cmd)
{
    rt_uint32_t result = RTPA_STEPPER_RESULT_OK;
    rt_uint32_t i;
    rt_int64_t counts;

    switch (cmd->cmd)
    {
    case RTPA_STEPPER_CMD_MOVE_REL:
    case RTPA_STEPPER_CMD_MOVE_ABS:
        counts = rtpa_stepper_command_to_counts(cmd->motor, cmd);
        result = rtpa_stepper_move_counts_locked(cmd->motor,
                                                 (cmd->cmd == RTPA_STEPPER_CMD_MOVE_ABS) ? RT_TRUE : RT_FALSE,
                                                 counts,
                                                 cmd->speed_rpm,
                                                 cmd->can_bitrate,
                                                 cmd->timeout_ms);
        break;
    case RTPA_STEPPER_CMD_STOP:
        if (cmd->motor >= RTPA_STEPPER_MOTOR_COUNT)
        {
            for (i = 0; i < RTPA_STEPPER_MOTOR_COUNT; i++)
            {
                result = rtpa_stepper_merge_result(result, rtpa_stepper_stop_locked(i, cmd->can_bitrate));
            }
        }
        else
        {
            result = rtpa_stepper_stop_locked(cmd->motor, cmd->can_bitrate);
        }
        break;
    case RTPA_STEPPER_CMD_ENABLE:
        result = rtpa_stepper_enable_locked(cmd->motor, RT_TRUE, cmd->can_bitrate);
        break;
    case RTPA_STEPPER_CMD_DISABLE:
        result = rtpa_stepper_enable_locked(cmd->motor, RT_FALSE, cmd->can_bitrate);
        break;
    case RTPA_STEPPER_CMD_CLEAR_ERROR:
        if (cmd->motor == RTPA_STEPPER_MOTOR_ALL)
        {
            for (i = 0; i < RTPA_STEPPER_MOTOR_COUNT; i++)
            {
                result = rtpa_stepper_merge_result(result,
                                                   rtpa_stepper_clear_driver_error_locked(i));
            }
        }
        else if (cmd->motor < RTPA_STEPPER_MOTOR_COUNT)
        {
            result = rtpa_stepper_clear_driver_error_locked(cmd->motor);
        }
        else
        {
            result = RTPA_STEPPER_RESULT_BAD_MOTOR;
        }
        break;
    case RTPA_STEPPER_CMD_HOME:
        result = rtpa_stepper_home_locked(cmd);
        break;
    case RTPA_STEPPER_CMD_SET_ZERO:
        result = rtpa_stepper_set_zero_locked(cmd->motor, cmd->can_bitrate);
        break;
    case RTPA_STEPPER_CMD_READ_POS:
        result = rtpa_stepper_read_pos_locked(cmd->motor, cmd->can_bitrate);
        break;
    default:
        result = RTPA_STEPPER_RESULT_BAD_CMD;
        break;
    }

    return result;
}

static rt_uint32_t rtpa_stepper_wait_motion_done(rt_uint32_t motor_id, rt_uint32_t timeout_ms)
{
    rt_tick_t deadline;
    rt_bool_t moving;
    rt_uint32_t last_result;

    if (motor_id >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return RTPA_STEPPER_RESULT_BAD_MOTOR;
    }

    if (timeout_ms == 0U)
    {
        timeout_ms = RTPA_MKS_MOVE_TIMEOUT_MS;
    }

    deadline = rt_tick_get() + rtpa_stepper_ms_to_tick(timeout_ms);

    while (1)
    {
        rtpa_stepper_lock();
        moving = g_motors[motor_id].moving;
        last_result = g_motors[motor_id].last_result;
        rtpa_stepper_unlock();

        if (!moving)
        {
            return last_result;
        }

        if (rtpa_tick_reached(rt_tick_get(), deadline))
        {
            rt_kprintf("mks%u wait timeout after %u ms\n",
                       (unsigned)motor_id,
                       (unsigned)timeout_ms);
            return RTPA_STEPPER_RESULT_HW_ERROR;
        }

        rt_thread_mdelay(RTPA_MKS_MOVE_POLL_MS);
    }
}

void rtpa_stepper_poll(void)
{
    struct rtpa_stepper_block *block = rtpa_stepper_block();
    rt_tick_t now = rt_tick_get();
    rt_uint32_t i;
    rt_uint32_t seq;
    rt_uint32_t result;

    if ((block == RT_NULL) || (block->magic != RTPA_STEPPER_MAGIC))
    {
        return;
    }

    if (g_stepper_lock_ready &&
        (rt_mutex_take(&g_stepper_lock, 0) != RT_EOK))
    {
        return;
    }

    block->heartbeat++;
    rtpa_shm_barrier();

    for (i = 0; i < RTPA_STEPPER_MOTOR_COUNT; i++)
    {
        rtpa_stepper_update_progress_locked(i, now);
        rtpa_stepper_watchdog_axis_locked(i, now);
    }

    seq = block->cmd.seq;
    if ((seq != 0U) && (seq != g_last_seq) && (seq != block->cmd.ack))
    {
        result = rtpa_stepper_process_cmd_locked(&block->cmd);
        g_last_seq = seq;
        block->cmd.result = result;
        block->cmd.ack = seq;
        block->last_seq = seq;
        block->last_ack = seq;
        block->last_result = result;
        block->last_error = (result == RTPA_STEPPER_RESULT_OK) ? 0U : result;
    }

    rtpa_stepper_status_write_all();
    if (g_stepper_lock_ready)
    {
        rt_mutex_release(&g_stepper_lock);
    }
}

int rtpa_stepper_init(void)
{
    rt_uint32_t i;

    if (!g_stepper_lock_ready)
    {
        rt_mutex_init(&g_stepper_lock, "stp_ctl", RT_IPC_FLAG_FIFO);
        g_stepper_lock_ready = RT_TRUE;
    }

    for (i = 0; i < RTPA_STEPPER_MOTOR_COUNT; i++)
    {
        g_motors[i].initialized = RT_FALSE;
        g_motors[i].moving = RT_FALSE;
        g_motors[i].enabled = RT_FALSE;
        g_motors[i].zero_valid = RT_FALSE;
        g_motors[i].homing = RT_FALSE;
        g_motors[i].direction = 1;
        g_motors[i].target_position_counts = 0;
        g_motors[i].actual_position_counts = 0;
        g_motors[i].move_count = 0U;
        g_motors[i].last_result = RTPA_STEPPER_RESULT_OK;
        g_motors[i].last_error = RTPA_STEPPER_RESULT_OK;
        g_motors[i].mks_status = 0U;
        g_motors[i].can_error_count = 0U;
        g_motors[i].feedback_fail_count = 0U;
        g_motors[i].stall_status = 0U;
        g_motors[i].recover_count = 0U;
        g_motors[i].recover_fail_count = 0U;
        g_motors[i].next_stall_watchdog_tick = rt_tick_get() +
            rt_tick_from_millisecond((rt_int32_t)RTPA_MKS_STALL_WATCHDOG_MS);
        g_motors[i].home_near_zero_count = 0U;
        g_motors[i].pulse_blind_move = RT_FALSE;
        g_motors[i].pulse_blind_wait_ms = 0U;
        g_motors[i].linear_blind_move = RT_FALSE;
        g_motors[i].linear_blind_wait_ms = 0U;
    }

    rtpa_stepper_status_write_all();
    (void)mks_start_auto_threads();
    return RT_EOK;
}

void rtpa_stepper_dump(void)
{
    rt_uint32_t i;

    rtpa_stepper_lock();
    for (i = 0; i < RTPA_STEPPER_MOTOR_COUNT; i++)
    {
        rt_kprintf("mks%u: can=%u node=%u init=%u moving=%u en=%u zero=%u",
                   i,
                   g_motors[i].cfg.can_bitrate,
                   g_motors[i].cfg.node_id,
                   g_motors[i].initialized ? 1U : 0U,
                   g_motors[i].moving ? 1U : 0U,
                   g_motors[i].enabled ? 1U : 0U,
                   g_motors[i].zero_valid ? 1U : 0U);
        rtpa_stepper_print_i64_hex("target", g_motors[i].target_position_counts);
        rtpa_stepper_print_i64_hex("actual", g_motors[i].actual_position_counts);
        rt_kprintf(" result=%u error=%u canerr=%u mks=%u stall=%u fb_fail=%u recover=%u/%u\n",
                   g_motors[i].last_result,
                   g_motors[i].last_error,
                   g_motors[i].can_error_count,
                   g_motors[i].mks_status,
                   g_motors[i].stall_status,
                   g_motors[i].feedback_fail_count,
                   g_motors[i].recover_count,
                   g_motors[i].recover_fail_count);
    }
    rtpa_stepper_unlock();
}

static void mks_auto_home_thread_entry(void *parameter)
{
    struct rtpa_stepper_cmd cmd;
    rt_uint32_t result;
    rt_uint32_t attempt;
    rt_bool_t home_zero_valid;
    int ret;

    RT_UNUSED(parameter);

    rt_thread_mdelay(RTPA_MKS_AUTO_HOME_DELAY_MS);
    g_mks_auto_home_quiet = RT_FALSE;
    rtpa_mks_servo_can_set_log_enabled(RT_FALSE);

    for (attempt = 1U; attempt <= RTPA_MKS_AUTO_HOME_RETRY_COUNT; attempt++)
    {
        if (!g_mks_auto_home_quiet)
        {
            rt_kprintf("mks auto-home: attempt %u/%u\n",
                       (unsigned)attempt,
                       (unsigned)RTPA_MKS_AUTO_HOME_RETRY_COUNT);
        }

        ret = rtpa_mks_servo_can_reset(RTPA_MKS_DEFAULT_BITRATE);
        if (ret != RT_EOK)
        {
            if (!g_mks_auto_home_quiet)
            {
                rt_kprintf("mks auto-home: can reset-before-pins failed ret=%d\n", ret);
            }
            rt_thread_mdelay(RTPA_MKS_AUTO_HOME_RETRY_MS);
            continue;
        }

        rt_thread_mdelay(100);
        mks_can_pins_cycle(RT_FALSE);

        rt_thread_mdelay(100);
        ret = rtpa_mks_servo_can_reset(RTPA_MKS_DEFAULT_BITRATE);
        if (ret != RT_EOK)
        {
            if (!g_mks_auto_home_quiet)
            {
                rt_kprintf("mks auto-home: can reset-after-pins failed ret=%d\n", ret);
            }
            rt_thread_mdelay(RTPA_MKS_AUTO_HOME_RETRY_MS);
            continue;
        }

        rt_thread_mdelay(100);
        ret = rtpa_mks_servo_can_probe(&g_motors[RTPA_STEPPER_MOTOR_LINEAR].cfg, 300U);
        if (ret != RT_EOK)
        {
            if (!g_mks_auto_home_quiet)
            {
                rt_kprintf("mks auto-home: probe linear failed ret=%d\n", ret);
            }
            rt_thread_mdelay(RTPA_MKS_AUTO_HOME_RETRY_MS);
            continue;
        }

        rtpa_stepper_lock();
        result = rtpa_stepper_enable_locked(RTPA_STEPPER_MOTOR_LINEAR, RT_TRUE, 0U);
        rtpa_stepper_unlock();
        if (result != RTPA_STEPPER_RESULT_OK)
        {
            if (!g_mks_auto_home_quiet)
            {
                rt_kprintf("mks auto-home: enable linear failed result=%u\n", (unsigned)result);
            }
            rt_thread_mdelay(RTPA_MKS_AUTO_HOME_RETRY_MS);
            continue;
        }

        if (!g_mks_auto_home_quiet)
        {
            rt_kprintf("mks auto-home: home cfg");
            rtpa_stepper_print_i64_hex("retrace", g_mks_linear_home_retrace_counts);
            rt_kprintf(" approx_um=%d current=%u mA wait=%u ms\n",
                       (int)rtpa_mks_linear_counts_to_um(g_mks_linear_home_retrace_counts),
                       (unsigned)g_mks_linear_home_current_ma,
                       (unsigned)g_mks_linear_home_assume_done_ms);
        }

        rt_memset(&cmd, 0, sizeof(cmd));
        cmd.motor = RTPA_STEPPER_MOTOR_LINEAR;
        cmd.accel = RTPA_MKS_LINEAR_HOME_DIR;
        cmd.home_current_ma = g_mks_linear_home_current_ma;
        cmd.home_offset_counts = g_mks_linear_home_retrace_counts;
        cmd.timeout_ms = RTPA_MKS_LINEAR_HOME_TIMEOUT_MS;

        rtpa_stepper_lock();
        result = rtpa_stepper_home_locked(&cmd);
        rtpa_stepper_unlock();
        if (result != RTPA_STEPPER_RESULT_OK)
        {
            if (!g_mks_auto_home_quiet)
            {
                rt_kprintf("mks auto-home: home start failed result=%u\n", (unsigned)result);
            }
            rt_thread_mdelay(RTPA_MKS_AUTO_HOME_RETRY_MS);
            continue;
        }

        result = rtpa_stepper_wait_motion_done(RTPA_STEPPER_MOTOR_LINEAR,
                                               RTPA_MKS_LINEAR_HOME_TIMEOUT_MS);
        rtpa_stepper_lock();
        home_zero_valid = g_motors[RTPA_STEPPER_MOTOR_LINEAR].zero_valid;
        rtpa_stepper_unlock();
        if ((result == RTPA_STEPPER_RESULT_OK) && home_zero_valid)
        {
            g_mks_auto_home_done = RT_TRUE;
            if (!g_mks_auto_home_quiet)
            {
                rt_kprintf("mks auto-home: done\n");
            }
            g_mks_auto_home_quiet = RT_FALSE;
            rtpa_mks_servo_can_set_log_enabled(RT_TRUE);
            return;
        }
        if ((result == RTPA_STEPPER_RESULT_OK) && !home_zero_valid)
        {
            result = RTPA_STEPPER_RESULT_HW_ERROR;
        }

        if (!g_mks_auto_home_quiet)
        {
            rt_kprintf("mks auto-home: wait failed result=%u\n", (unsigned)result);
        }
        rt_thread_mdelay(RTPA_MKS_AUTO_HOME_RETRY_MS);
    }

    if (!g_mks_auto_home_quiet)
    {
        rt_kprintf("mks auto-home: failed after retries\n");
    }
    g_mks_auto_home_quiet = RT_FALSE;
    rtpa_mks_servo_can_set_log_enabled(RT_TRUE);
}

static rt_uint32_t mks_dual_estimate_wait_for_counts_ex(rt_int64_t turn_counts,
                                                        rt_int64_t linear_counts,
                                                        rt_bool_t use_user_wait)
{
    rt_uint64_t max_counts;
    rt_uint64_t denom;
    rt_uint64_t motion_ms;
    rt_uint64_t wait_ms;
    rt_uint32_t rpm = g_mks_speed_rpm;

    if (rpm == 0U)
    {
        rpm = RTPA_MKS_DEFAULT_SPEED_RPM;
    }

    turn_counts = rtpa_stepper_abs_i64(turn_counts);
    linear_counts = rtpa_stepper_abs_i64(linear_counts);
    max_counts = (turn_counts > linear_counts) ? (rt_uint64_t)turn_counts : (rt_uint64_t)linear_counts;

    if (max_counts <= (rt_uint64_t)RTPA_MKS_DUAL_NOOP_COUNTS)
    {
        return RTPA_MKS_DUAL_MIN_WAIT_MS;
    }

    denom = (rt_uint64_t)rpm * (rt_uint64_t)RTPA_MKS_ENCODER_COUNTS_PER_REV;
    motion_ms = (max_counts * 60000ULL + denom - 1ULL) / denom;
    wait_ms = motion_ms + RTPA_MKS_DUAL_WAIT_MARGIN_MS;

    if (wait_ms < RTPA_MKS_DUAL_MIN_WAIT_MS)
    {
        wait_ms = RTPA_MKS_DUAL_MIN_WAIT_MS;
    }
    if (use_user_wait && (g_mks_dual_wait_ms != 0U) && (wait_ms < g_mks_dual_wait_ms))
    {
        wait_ms = g_mks_dual_wait_ms;
    }
    if (wait_ms > RTPA_MKS_MOVE_TIMEOUT_MS)
    {
        wait_ms = RTPA_MKS_MOVE_TIMEOUT_MS;
    }

    return (rt_uint32_t)wait_ms;
}

static rt_uint32_t mks_dual_estimate_wait_for_counts(rt_int64_t turn_counts,
                                                     rt_int64_t linear_counts)
{
    return mks_dual_estimate_wait_for_counts_ex(turn_counts, linear_counts, RT_TRUE);
}

static rt_uint32_t mks_dual_move_counts_checked_locked(rt_uint32_t motor_id,
                                                       rt_int64_t counts,
                                                       rt_uint32_t speed_rpm,
                                                       rt_uint32_t timeout_ms)
{
    struct rtpa_stepper_motor *motor;
    rt_int64_t motor_counts;
    rt_uint8_t mks_status = 0U;
    int ret;

    if (motor_id >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return RTPA_STEPPER_RESULT_BAD_MOTOR;
    }

    if (rtpa_stepper_prepare_motor_locked(motor_id, RTPA_MKS_DEFAULT_BITRATE) != RTPA_STEPPER_RESULT_OK)
    {
        return RTPA_STEPPER_RESULT_HW_ERROR;
    }

    motor = &g_motors[motor_id];
    if (motor->moving)
    {
        motor->last_result = RTPA_STEPPER_RESULT_BUSY;
        motor->last_error = RTPA_STEPPER_RESULT_BUSY;
        rtpa_stepper_status_write(motor_id);
        return RTPA_STEPPER_RESULT_BUSY;
    }

    motor_counts = rtpa_stepper_logical_to_motor_counts(motor_id, counts);
    ret = rtpa_mks_servo_can_move_start(&motor->cfg, RT_FALSE, motor_counts, speed_rpm, &mks_status);
    if ((ret == RT_EOK) && (mks_status == 5U))
    {
        rt_kprintf("mks dual: motor%u queued by sync mode, send 4B run\n",
                   (unsigned)motor_id);
        ret = rtpa_mks_servo_can_sync_run(RTPA_MKS_DEFAULT_BITRATE, 3U);
    }
    rtpa_stepper_clear_home_fallback_locked(motor);
    motor->last_result = rtpa_stepper_result_from_ret(ret);
    motor->last_error = (ret == RT_EOK) ? 0U : (rt_uint32_t)(-ret);
    motor->mks_status = mks_status;

    if (ret == RT_EOK)
    {
        motor->enabled = RT_TRUE;
        motor->moving = RT_TRUE;
        motor->homing = RT_FALSE;
        motor->direction = (counts < 0) ? -1 : 1;
        motor->target_position_counts = motor->actual_position_counts + counts;
        motor->start_tick = rt_tick_get();
        motor->timeout_tick = motor->start_tick + rtpa_stepper_ms_to_tick(timeout_ms);
        motor->next_feedback_tick = motor->start_tick;
        motor->feedback_fail_count = 0U;
        motor->move_count++;
        rt_kprintf("mks dual: motor%u accepted", (unsigned)motor_id);
        rtpa_stepper_print_i64_hex("logical", counts);
        rtpa_stepper_print_i64_hex("motor", motor_counts);
        rt_kprintf(" status=%u\n", (unsigned)mks_status);
    }
    else
    {
        motor->can_error_count++;
    }

    rtpa_stepper_status_write(motor_id);
    return motor->last_result;
}

static rt_uint32_t mks_dual_estimate_axis_wait_ms(rt_uint32_t motor_id,
                                                  rt_int64_t counts)
{
    return (motor_id == RTPA_STEPPER_MOTOR_TURNTABLE) ?
           mks_dual_estimate_wait_for_counts(counts, 0) :
           mks_dual_estimate_wait_for_counts(0, counts);
}

static rt_uint32_t mks_dual_estimate_axis_recover_wait_ms(rt_uint32_t motor_id,
                                                          rt_int64_t counts)
{
    return (motor_id == RTPA_STEPPER_MOTOR_TURNTABLE) ?
           mks_dual_estimate_wait_for_counts_ex(counts, 0, RT_FALSE) :
           mks_dual_estimate_wait_for_counts_ex(0, counts, RT_FALSE);
}

static rt_int64_t mks_dual_axis_target_tolerance(rt_uint32_t motor_id)
{
    return (motor_id == RTPA_STEPPER_MOTOR_LINEAR) ?
           RTPA_MKS_DUAL_LINEAR_TARGET_TOLERANCE_COUNTS :
           RTPA_MKS_DUAL_TURN_TARGET_TOLERANCE_COUNTS;
}

static rt_bool_t mks_dual_axis_read_feedback_locked(struct mks_dual_axis_loop *axis,
                                                    struct mks_dual_axis_feedback *state)
{
    struct rtpa_mks_motor_feedback feedback;
    struct rtpa_stepper_motor *motor;
    int ret;

    if ((axis == RT_NULL) || (state == RT_NULL) ||
        (axis->motor_id >= RTPA_STEPPER_MOTOR_COUNT))
    {
        return RT_FALSE;
    }

    motor = &g_motors[axis->motor_id];
    rt_memset(state, 0, sizeof(*state));
    feedback.actual_position_counts = motor->actual_position_counts;
    feedback.mks_status = motor->mks_status;
    feedback.can_error_count = motor->can_error_count;

    ret = rtpa_mks_servo_can_read_position(&motor->cfg, &feedback);
    if (ret == RT_EOK)
    {
        motor->actual_position_counts =
            rtpa_stepper_motor_to_logical_counts(axis->motor_id,
                                                 feedback.actual_position_counts);
        motor->mks_status = feedback.mks_status;
        motor->can_error_count = feedback.can_error_count;
        motor->feedback_fail_count = 0U;
        axis->feedback_fail_count = 0U;
        state->position_ok = RT_TRUE;
        state->actual_counts = motor->actual_position_counts;
        state->delta_counts = axis->target_counts - motor->actual_position_counts;
    }
    else
    {
        motor->can_error_count++;
        motor->feedback_fail_count++;
        axis->feedback_fail_count++;
        motor->last_error = (rt_uint32_t)(-ret);
    }

    ret = rtpa_mks_servo_can_read_stall_status(&motor->cfg, &state->stall_status);
    if (ret == RT_EOK)
    {
        state->stall_ok = RT_TRUE;
    }
    else
    {
        motor->can_error_count++;
        motor->last_error = (rt_uint32_t)(-ret);
    }

    state->feedback_fail_count = axis->feedback_fail_count;
    rtpa_stepper_status_write(axis->motor_id);
    return (state->position_ok || state->stall_ok) ? RT_TRUE : RT_FALSE;
}

static rt_bool_t mks_dual_axis_read_position_locked(struct mks_dual_axis_loop *axis,
                                                    struct mks_dual_axis_feedback *state)
{
    struct rtpa_mks_motor_feedback feedback;
    struct rtpa_stepper_motor *motor;
    int ret;

    if ((axis == RT_NULL) || (state == RT_NULL) ||
        (axis->motor_id >= RTPA_STEPPER_MOTOR_COUNT))
    {
        return RT_FALSE;
    }

    motor = &g_motors[axis->motor_id];
    rt_memset(state, 0, sizeof(*state));
    feedback.actual_position_counts = motor->actual_position_counts;
    feedback.mks_status = motor->mks_status;
    feedback.can_error_count = motor->can_error_count;

    ret = rtpa_mks_servo_can_read_position(&motor->cfg, &feedback);
    if (ret == RT_EOK)
    {
        motor->actual_position_counts =
            rtpa_stepper_motor_to_logical_counts(axis->motor_id,
                                                 feedback.actual_position_counts);
        motor->mks_status = feedback.mks_status;
        motor->can_error_count = feedback.can_error_count;
        motor->feedback_fail_count = 0U;
        axis->feedback_fail_count = 0U;
        state->position_ok = RT_TRUE;
        state->actual_counts = motor->actual_position_counts;
        state->delta_counts = axis->target_counts - motor->actual_position_counts;
    }
    else
    {
        motor->can_error_count++;
        motor->feedback_fail_count++;
        axis->feedback_fail_count++;
        motor->last_error = (rt_uint32_t)(-ret);
    }

    state->feedback_fail_count = axis->feedback_fail_count;
    rtpa_stepper_status_write(axis->motor_id);
    return state->position_ok;
}

static void mks_dual_axis_mark_finished_locked(struct mks_dual_axis_loop *axis,
                                               rt_bool_t snap_to_target)
{
    struct rtpa_stepper_motor *motor;

    if ((axis == RT_NULL) || (axis->motor_id >= RTPA_STEPPER_MOTOR_COUNT))
    {
        return;
    }

    motor = &g_motors[axis->motor_id];
    motor->moving = RT_FALSE;
    motor->homing = RT_FALSE;
    if (snap_to_target)
    {
        motor->actual_position_counts = axis->target_counts;
    }
    motor->target_position_counts = axis->target_counts;
    motor->last_result = RTPA_STEPPER_RESULT_OK;
    motor->last_error = RTPA_STEPPER_RESULT_OK;
    motor->feedback_fail_count = 0U;
    rtpa_stepper_status_write(axis->motor_id);
}

static void mks_dual_axis_complete_segment(struct mks_dual_axis_loop *axis)
{
    rt_tick_t now;

    if (axis == RT_NULL)
    {
        return;
    }

    axis->active = RT_FALSE;
    axis->recovering = RT_FALSE;
    axis->fail_count = 0U;
    axis->feedback_fail_count = 0U;
    axis->cycle_count++;
    axis->dir = -axis->dir;
    now = rt_tick_get();
    axis->next_start_tick = now + rtpa_stepper_ms_to_tick(RTPA_MKS_DUAL_AXIS_PAUSE_MS);

    if ((axis->cycle_count % RTPA_MKS_DUAL_PROGRESS_LOG_INTERVAL) == 0U)
    {
        rt_kprintf("mks dual: %s segment=%u ok\n",
                   axis->name,
                   (unsigned)axis->cycle_count);
    }
}

static void mks_dual_axis_finish(struct mks_dual_axis_loop *axis)
{
    struct mks_dual_axis_feedback state;
    struct rtpa_stepper_motor *motor = RT_NULL;
    int ret = RT_EOK;
    rt_tick_t now;

    if ((axis == RT_NULL) || !axis->active)
    {
        return;
    }

    rt_memset(&state, 0, sizeof(state));
    now = rt_tick_get();
    rt_kprintf("mks dual: %s finish tick now=%u deadline=%u left=%d\n",
               axis->name,
               (unsigned)now,
               (unsigned)axis->deadline_tick,
               (int)((rt_int32_t)(axis->deadline_tick - now)));

    rtpa_stepper_lock();
    if (axis->motor_id < RTPA_STEPPER_MOTOR_COUNT)
    {
        motor = &g_motors[axis->motor_id];
        ret = rtpa_mks_servo_can_stop(&motor->cfg);
        if (ret != RT_EOK)
        {
            rt_thread_mdelay(20);
            ret = rtpa_mks_servo_can_stop(&motor->cfg);
        }
        motor->moving = RT_FALSE;
        motor->homing = RT_FALSE;
        rtpa_stepper_clear_home_fallback_locked(motor);
        motor->enabled = RT_TRUE;
        motor->target_position_counts = axis->target_counts;
        motor->last_result = rtpa_stepper_result_from_ret(ret);
        motor->last_error = (ret == RT_EOK) ? 0U : (rt_uint32_t)(-ret);
        motor->feedback_fail_count = 0U;
        (void)mks_dual_axis_read_position_locked(axis, &state);
        rtpa_stepper_status_write(axis->motor_id);
    }
    rtpa_stepper_unlock();

    if (state.position_ok &&
        (rtpa_stepper_abs_i64(axis->target_counts - state.actual_counts) <=
         mks_dual_axis_target_tolerance(axis->motor_id)))
    {
        rtpa_stepper_lock();
        mks_dual_axis_mark_finished_locked(axis, RT_TRUE);
        rtpa_stepper_unlock();
        mks_dual_axis_complete_segment(axis);
        return;
    }

    axis->active = RT_FALSE;
    axis->recovering = RT_TRUE;
    axis->next_start_tick = rt_tick_get() + rtpa_stepper_ms_to_tick(RTPA_MKS_DUAL_RECOVER_MS);
    rt_kprintf("mks dual: %s not at target after wait",
               axis->name);
    if (state.position_ok)
    {
        rtpa_stepper_print_i64_hex("actual", state.actual_counts);
    }
    rtpa_stepper_print_i64_hex("target", axis->target_counts);
    rt_kprintf(", resume same target\n");
}

static void mks_dual_axis_prepare_command_locked(struct mks_dual_axis_loop *axis)
{
    rt_int64_t current;

    current = g_motors[axis->motor_id].actual_position_counts;
    axis->start_counts = current;

    axis->command_counts = (axis->motor_id == RTPA_STEPPER_MOTOR_TURNTABLE) ?
                           rtpa_mks_turntable_mdeg_to_counts(g_mks_dual_turn_mdeg * axis->dir) :
                           rtpa_mks_linear_um_to_counts(g_mks_dual_linear_um * axis->dir);
    axis->target_counts = current + axis->command_counts;
}

static void mks_dual_axis_lock_out(struct mks_dual_axis_loop *axis, const char *reason)
{
    if (axis == RT_NULL)
    {
        return;
    }

    axis->active = RT_FALSE;
    axis->recovering = RT_FALSE;
    axis->locked_out = RT_TRUE;
    axis->next_start_tick = rt_tick_get() + rtpa_stepper_ms_to_tick(RTPA_MKS_DUAL_RECOVER_MS);
    rt_kprintf("mks dual: %s manual-wait reason=%s, saved target",
               axis->name,
               reason);
    rtpa_stepper_print_i64_hex("target", axis->target_counts);
    rt_kprintf("\n");
}

static rt_bool_t mks_dual_axis_note_recover_failure(struct mks_dual_axis_loop *axis,
                                                    const char *reason)
{
    if (axis == RT_NULL)
    {
        return RT_FALSE;
    }

    axis->fail_count++;
    axis->next_start_tick = rt_tick_get() + rtpa_stepper_ms_to_tick(RTPA_MKS_DUAL_RECOVER_MS);
    rt_kprintf("mks dual: %s recover failed reason=%s fail=%u/%u\n",
               axis->name,
               reason,
               (unsigned)axis->fail_count,
               (unsigned)RTPA_MKS_DUAL_MAX_CONSECUTIVE_FAILS);
    if (axis->fail_count >= RTPA_MKS_DUAL_MAX_CONSECUTIVE_FAILS)
    {
        mks_dual_axis_lock_out(axis, reason);
        return RT_TRUE;
    }

    return RT_FALSE;
}

static void mks_dual_axis_fault(struct mks_dual_axis_loop *axis, const char *reason)
{
    struct rtpa_stepper_motor *motor;
    int ret;

    if ((axis == RT_NULL) || (axis->motor_id >= RTPA_STEPPER_MOTOR_COUNT))
    {
        return;
    }

    rtpa_stepper_lock();
    motor = &g_motors[axis->motor_id];
    ret = rtpa_mks_servo_can_stop(&motor->cfg);
    motor->moving = RT_FALSE;
    motor->homing = RT_FALSE;
    motor->enabled = (ret == RT_EOK) ? RT_TRUE : motor->enabled;
    motor->target_position_counts = axis->target_counts;
    motor->last_result = RTPA_STEPPER_RESULT_HW_ERROR;
    motor->last_error = (ret == RT_EOK) ? RTPA_STEPPER_RESULT_HW_ERROR : (rt_uint32_t)(-ret);
    motor->feedback_fail_count = axis->feedback_fail_count;
    rtpa_stepper_status_write(axis->motor_id);
    rtpa_stepper_unlock();

    axis->active = RT_FALSE;
    axis->recovering = RT_TRUE;
    axis->fail_count++;
    axis->next_start_tick = rt_tick_get() + rtpa_stepper_ms_to_tick(RTPA_MKS_DUAL_RECOVER_MS);

    rt_kprintf("mks dual: %s fault reason=%s recover=%u/%u, keep other axis running",
               axis->name,
               reason,
               (unsigned)axis->fail_count,
               (unsigned)RTPA_MKS_DUAL_MAX_CONSECUTIVE_FAILS);
    rtpa_stepper_print_i64_hex("target", axis->target_counts);
    rt_kprintf("\n");

    if (axis->fail_count >= RTPA_MKS_DUAL_MAX_CONSECUTIVE_FAILS)
    {
        mks_dual_axis_lock_out(axis, reason);
    }
}

static rt_bool_t mks_dual_axis_start_remaining(struct mks_dual_axis_loop *axis,
                                               rt_int64_t remaining_counts)
{
    rt_uint32_t result;
    rt_uint32_t wait_ms;
    rt_tick_t now;

    if ((axis == RT_NULL) || (axis->motor_id >= RTPA_STEPPER_MOTOR_COUNT))
    {
        return RT_FALSE;
    }

    axis->command_counts = remaining_counts;
    wait_ms = mks_dual_estimate_axis_recover_wait_ms(axis->motor_id, remaining_counts);

    rtpa_stepper_lock();
    result = mks_dual_move_counts_checked_locked(axis->motor_id,
                                                 remaining_counts,
                                                 g_mks_speed_rpm,
                                                 RTPA_MKS_MOVE_TIMEOUT_MS);
    if (result == RTPA_STEPPER_RESULT_OK)
    {
        g_motors[axis->motor_id].target_position_counts = axis->target_counts;
    }
    rtpa_stepper_unlock();

    if (result != RTPA_STEPPER_RESULT_OK)
    {
        axis->active = RT_FALSE;
        axis->recovering = RT_TRUE;
        axis->next_start_tick =
            rt_tick_get() + rtpa_stepper_ms_to_tick(RTPA_MKS_DUAL_RECOVER_MS);
        rt_kprintf("mks dual: %s resume failed result=%u recover=%u/%u\n",
                   axis->name,
                   (unsigned)result,
                   (unsigned)(axis->fail_count + 1U),
                   (unsigned)RTPA_MKS_DUAL_MAX_CONSECUTIVE_FAILS);
        axis->fail_count++;
        if (axis->fail_count >= RTPA_MKS_DUAL_MAX_CONSECUTIVE_FAILS)
        {
            mks_dual_axis_lock_out(axis, "resume");
        }
        return RT_FALSE;
    }

    axis->active = RT_TRUE;
    axis->recovering = RT_FALSE;
    axis->locked_out = RT_FALSE;
    axis->fail_count = 0U;
    axis->feedback_fail_count = 0U;
    now = rt_tick_get();
    axis->deadline_tick = now + rtpa_stepper_ms_to_tick(wait_ms);
    axis->next_monitor_tick = now + rtpa_stepper_ms_to_tick(RTPA_MKS_DUAL_MONITOR_MS);
    rt_kprintf("mks dual: %s resume remaining", axis->name);
    rtpa_stepper_print_i64_hex("counts", remaining_counts);
    rt_kprintf(" wait=%u\n", (unsigned)wait_ms);
    return RT_TRUE;
}

static void mks_dual_axis_recover(struct mks_dual_axis_loop *axis)
{
    struct mks_dual_axis_feedback state;
    struct rtpa_stepper_motor *motor;
    rt_int64_t remaining;
    int ret = RT_EOK;

    if ((axis == RT_NULL) || !axis->recovering || axis->locked_out)
    {
        return;
    }

    if (!rtpa_tick_reached(rt_tick_get(), axis->next_start_tick))
    {
        return;
    }

    rtpa_stepper_lock();
    motor = &g_motors[axis->motor_id];
    (void)rtpa_mks_servo_can_clear_stall(&motor->cfg);
    rtpa_stepper_unlock();

    rt_thread_mdelay(RTPA_MKS_DUAL_RECOVER_SETTLE_MS);

    rtpa_stepper_lock();
    motor = &g_motors[axis->motor_id];
    ret = rtpa_mks_servo_can_enable(&motor->cfg, RT_TRUE);
    if (ret == RT_EOK)
    {
        motor->enabled = RT_TRUE;
        ret = rtpa_mks_servo_can_set_work_mode(&motor->cfg, RTPA_MKS_WORK_MODE_SR_VFOC);
    }
    if (ret == RT_EOK)
    {
        (void)rtpa_mks_servo_can_set_sync_enabled(&motor->cfg, RT_FALSE);
    }
    (void)mks_dual_axis_read_position_locked(axis, &state);
    rtpa_stepper_unlock();

    if ((ret != RT_EOK) || !state.position_ok)
    {
        (void)mks_dual_axis_note_recover_failure(axis, "status");
        return;
    }

    remaining = axis->target_counts - state.actual_counts;
    if (rtpa_stepper_abs_i64(remaining) <= mks_dual_axis_target_tolerance(axis->motor_id))
    {
        rtpa_stepper_lock();
        mks_dual_axis_mark_finished_locked(axis, RT_TRUE);
        rtpa_stepper_unlock();
        mks_dual_axis_complete_segment(axis);
        rt_kprintf("mks dual: %s recovered at target\n", axis->name);
        return;
    }

    (void)mks_dual_axis_start_remaining(axis, remaining);
}

static void mks_dual_axis_check_manual_resume(struct mks_dual_axis_loop *axis)
{
    struct mks_dual_axis_feedback state;
    struct rtpa_stepper_motor *motor;
    rt_int64_t remaining;
    int ret = RT_EOK;

    if ((axis == RT_NULL) || !axis->locked_out)
    {
        return;
    }

    if (!rtpa_tick_reached(rt_tick_get(), axis->next_start_tick))
    {
        return;
    }

    axis->next_start_tick = rt_tick_get() + rtpa_stepper_ms_to_tick(RTPA_MKS_DUAL_RECOVER_MS);

    rtpa_stepper_lock();
    motor = &g_motors[axis->motor_id];
    (void)rtpa_mks_servo_can_clear_stall(&motor->cfg);
    rtpa_stepper_unlock();

    rt_thread_mdelay(RTPA_MKS_DUAL_RECOVER_SETTLE_MS);

    rtpa_stepper_lock();
    motor = &g_motors[axis->motor_id];
    ret = rtpa_mks_servo_can_enable(&motor->cfg, RT_TRUE);
    if (ret == RT_EOK)
    {
        motor->enabled = RT_TRUE;
        ret = rtpa_mks_servo_can_set_work_mode(&motor->cfg, RTPA_MKS_WORK_MODE_SR_VFOC);
    }
    if (ret == RT_EOK)
    {
        (void)rtpa_mks_servo_can_set_sync_enabled(&motor->cfg, RT_FALSE);
    }
    (void)mks_dual_axis_read_position_locked(axis, &state);
    rtpa_stepper_unlock();

    if (!state.position_ok || (ret != RT_EOK))
    {
        return;
    }

    remaining = axis->target_counts - state.actual_counts;
    if (rtpa_stepper_abs_i64(remaining) <= mks_dual_axis_target_tolerance(axis->motor_id))
    {
        rtpa_stepper_lock();
        mks_dual_axis_mark_finished_locked(axis, RT_TRUE);
        rtpa_stepper_unlock();
        axis->locked_out = RT_FALSE;
        axis->fail_count = 0U;
        mks_dual_axis_complete_segment(axis);
        rt_kprintf("mks dual: %s manual resume already at target\n", axis->name);
        return;
    }

    axis->locked_out = RT_FALSE;
    axis->recovering = RT_TRUE;
    axis->fail_count = 0U;
    rt_kprintf("mks dual: %s manual state normal, resume saved target\n", axis->name);
    (void)mks_dual_axis_start_remaining(axis, remaining);
}

static rt_bool_t mks_dual_axis_start(struct mks_dual_axis_loop *axis)
{
    rt_uint32_t result;
    rt_uint32_t wait_ms;
    rt_int64_t abs_counts;
    rt_int64_t min_counts;
    rt_tick_t now;

    if ((axis == RT_NULL) || axis->active || axis->recovering || axis->locked_out)
    {
        return RT_TRUE;
    }

    now = rt_tick_get();
    if (!rtpa_tick_reached(now, axis->next_start_tick))
    {
        return RT_TRUE;
    }

    rtpa_stepper_lock();
    mks_dual_axis_prepare_command_locked(axis);
    abs_counts = rtpa_stepper_abs_i64(axis->command_counts);
    min_counts = mks_dual_axis_target_tolerance(axis->motor_id);

    if (abs_counts <= min_counts)
    {
        mks_dual_axis_mark_finished_locked(axis, RT_TRUE);
        rtpa_stepper_unlock();
        mks_dual_axis_complete_segment(axis);
        return RT_TRUE;
    }

    wait_ms = mks_dual_estimate_axis_wait_ms(axis->motor_id, axis->command_counts);
    result = mks_dual_move_counts_checked_locked(axis->motor_id,
                                                 axis->command_counts,
                                                 g_mks_speed_rpm,
                                                 RTPA_MKS_MOVE_TIMEOUT_MS);
    rtpa_stepper_unlock();

    if (result != RTPA_STEPPER_RESULT_OK)
    {
        axis->active = RT_FALSE;
        axis->recovering = RT_TRUE;
        axis->fail_count++;
        axis->next_start_tick =
            rt_tick_get() + rtpa_stepper_ms_to_tick(RTPA_MKS_DUAL_RECOVER_MS);
        rt_kprintf("mks dual: %s start failed fail=%u/%u result=%u\n",
                   axis->name,
                   (unsigned)axis->fail_count,
                   (unsigned)RTPA_MKS_DUAL_MAX_CONSECUTIVE_FAILS,
                   (unsigned)result);
        if (axis->fail_count >= RTPA_MKS_DUAL_MAX_CONSECUTIVE_FAILS)
        {
            mks_dual_axis_lock_out(axis, "start");
        }
        return RT_FALSE;
    }

    axis->active = RT_TRUE;
    axis->recovering = RT_FALSE;
    axis->fail_count = 0U;
    axis->feedback_fail_count = 0U;
    now = rt_tick_get();
    axis->deadline_tick = now + rtpa_stepper_ms_to_tick(wait_ms);
    axis->next_monitor_tick = now + rtpa_stepper_ms_to_tick(RTPA_MKS_DUAL_MONITOR_MS);
    rt_kprintf("mks dual: %s timing now=%u deadline=%u wait=%u left=%d\n",
               axis->name,
               (unsigned)now,
               (unsigned)axis->deadline_tick,
               (unsigned)wait_ms,
               (int)((rt_int32_t)(axis->deadline_tick - now)));

    rt_kprintf("mks dual: %s start dir=%s",
               axis->name,
               (axis->dir < 0) ? "-1" : "1");
    if (axis->motor_id == RTPA_STEPPER_MOTOR_TURNTABLE)
    {
        rtpa_stepper_print_i32_line_value("mdeg",
                                          rtpa_mks_turntable_counts_to_mdeg(axis->command_counts));
    }
    else
    {
        rtpa_stepper_print_i32_line_value("um",
                                          rtpa_mks_linear_counts_to_um(axis->command_counts));
    }
    rt_kprintf(" wait=%u\n", (unsigned)wait_ms);
    return RT_TRUE;
}

static void mks_dual_axis_tick(struct mks_dual_axis_loop *axis,
                               rt_uint32_t segment_limit)
{
    struct mks_dual_axis_feedback state;
    rt_bool_t should_monitor;

    if (axis == RT_NULL)
    {
        return;
    }

    if (axis->recovering)
    {
        mks_dual_axis_recover(axis);
        return;
    }

    if (axis->locked_out)
    {
        mks_dual_axis_check_manual_resume(axis);
        return;
    }

    if (axis->active)
    {
        should_monitor = rtpa_tick_reached(rt_tick_get(), axis->next_monitor_tick);
        if (should_monitor)
        {
            axis->next_monitor_tick =
                rt_tick_get() + rtpa_stepper_ms_to_tick(RTPA_MKS_DUAL_MONITOR_MS);
            rtpa_stepper_lock();
            (void)mks_dual_axis_read_feedback_locked(axis, &state);
            rtpa_stepper_unlock();
            if (state.stall_ok && (state.stall_status != 0U))
            {
                mks_dual_axis_fault(axis, "stall");
                return;
            }
            if (state.feedback_fail_count >= RTPA_MKS_DUAL_FEEDBACK_FAIL_LIMIT)
            {
                mks_dual_axis_fault(axis, "feedback");
                return;
            }
        }

        if (rtpa_tick_reached(rt_tick_get(), axis->deadline_tick))
        {
            mks_dual_axis_finish(axis);
        }
        return;
    }

    if ((segment_limit != 0U) && (axis->cycle_count >= segment_limit))
    {
        return;
    }

    (void)mks_dual_axis_start(axis);
}

static rt_bool_t mks_dual_prepare_bus(rt_bool_t reset_can)
{
    rt_uint32_t result0;
    rt_uint32_t result1;
    int ret0;
    int ret1;
    rt_bool_t ready0;
    rt_bool_t ready1;

    if (reset_can)
    {
        ret0 = rtpa_mks_servo_can_reset(RTPA_MKS_DEFAULT_BITRATE);
        if (ret0 != RT_EOK)
        {
            rt_kprintf("mks dual: CAN reset failed ret=%d\n", ret0);
            return RT_FALSE;
        }
        rt_thread_mdelay(RTPA_MKS_DUAL_RECOVER_MS);
    }

    rtpa_stepper_lock();
    result0 = rtpa_stepper_enable_locked(RTPA_STEPPER_MOTOR_TURNTABLE, RT_TRUE, 0U);
    result1 = rtpa_stepper_enable_locked(RTPA_STEPPER_MOTOR_LINEAR, RT_TRUE, 0U);
    ready0 = g_motors[RTPA_STEPPER_MOTOR_TURNTABLE].initialized &&
             g_motors[RTPA_STEPPER_MOTOR_TURNTABLE].enabled;
    ready1 = g_motors[RTPA_STEPPER_MOTOR_LINEAR].initialized &&
             g_motors[RTPA_STEPPER_MOTOR_LINEAR].enabled;
    rtpa_stepper_unlock();
    if ((result0 != RTPA_STEPPER_RESULT_OK) || (result1 != RTPA_STEPPER_RESULT_OK))
    {
        rt_kprintf("mks dual: enable prepare result0=%u ready0=%u result1=%u ready1=%u, continue\n",
                   (unsigned)result0,
                   ready0 ? 1U : 0U,
                   (unsigned)result1,
                   ready1 ? 1U : 0U);
        if (!ready0 && !ready1)
        {
            rt_kprintf("mks dual: both axes not ready before move, let per-axis start handle it\n");
        }
    }

    ret0 = rtpa_mks_servo_can_set_work_mode(&g_motors[RTPA_STEPPER_MOTOR_TURNTABLE].cfg,
                                            RTPA_MKS_WORK_MODE_SR_VFOC);
    ret1 = rtpa_mks_servo_can_set_work_mode(&g_motors[RTPA_STEPPER_MOTOR_LINEAR].cfg,
                                            RTPA_MKS_WORK_MODE_SR_VFOC);
    if ((ret0 != RT_EOK) || (ret1 != RT_EOK))
    {
        rt_kprintf("mks dual: mode prepare ret0=%d ret1=%d, continue\n", ret0, ret1);
    }

    ret0 = rtpa_mks_servo_can_set_sync_enabled(&g_motors[RTPA_STEPPER_MOTOR_TURNTABLE].cfg, RT_FALSE);
    ret1 = rtpa_mks_servo_can_set_sync_enabled(&g_motors[RTPA_STEPPER_MOTOR_LINEAR].cfg, RT_FALSE);
    if ((ret0 != RT_EOK) || (ret1 != RT_EOK))
    {
        rt_kprintf("mks dual: sync prepare ret0=%d ret1=%d, continue\n", ret0, ret1);
    }

    return RT_TRUE;
}

static void mks_dual_thread_entry(void *parameter)
{
    struct mks_dual_axis_loop axes[2];
    rt_bool_t linear_was_active;
    rt_uint32_t segment_limit;

    RT_UNUSED(parameter);

    while (1)
    {
        if (!g_mks_dual_running)
        {
            rt_thread_mdelay(50);
            continue;
        }

        g_mks_dual_stop = RT_FALSE;
        rt_memset(axes, 0, sizeof(axes));
        axes[0].motor_id = RTPA_STEPPER_MOTOR_LINEAR;
        axes[0].name = "linear";
        axes[0].dir = 1;
        axes[1].motor_id = RTPA_STEPPER_MOTOR_TURNTABLE;
        axes[1].name = "turn";
        axes[1].dir = 1;
        segment_limit = (g_mks_dual_cycle_limit == 0U) ?
                        0U : (g_mks_dual_cycle_limit * 2U);

        rt_kprintf("mks dual: start linear_um=%d turn_mdeg=%d wait=%u cycles=%u speed=%u accel=%u\n",
                   (int)g_mks_dual_linear_um,
                   (int)g_mks_dual_turn_mdeg,
                   (unsigned)g_mks_dual_wait_ms,
                   (unsigned)g_mks_dual_cycle_limit,
                   (unsigned)g_mks_speed_rpm,
                   (unsigned)rtpa_mks_servo_can_get_move_accel());
        rtpa_mks_servo_can_set_log_enabled(RT_TRUE);

        if (!mks_dual_prepare_bus(RT_FALSE))
        {
            (void)rtpa_mks_servo_can_set_sync_enabled(&g_motors[RTPA_STEPPER_MOTOR_TURNTABLE].cfg, RT_FALSE);
            (void)rtpa_mks_servo_can_set_sync_enabled(&g_motors[RTPA_STEPPER_MOTOR_LINEAR].cfg, RT_FALSE);
            g_mks_dual_running = RT_FALSE;
            rtpa_mks_servo_can_set_log_enabled(RT_TRUE);
            continue;
        }

        rtpa_stepper_lock();
        g_mks_dual_blind_motion = RT_TRUE;
        rtpa_stepper_unlock();

        while (!g_mks_dual_stop)
        {
            linear_was_active = axes[0].active;
            mks_dual_axis_tick(&axes[0], segment_limit);
            if (!linear_was_active && axes[0].active)
            {
                rt_thread_mdelay(RTPA_MKS_DUAL_START_GAP_MS);
            }

            mks_dual_axis_tick(&axes[1], segment_limit);

            if ((segment_limit != 0U) &&
                !axes[0].active && !axes[1].active &&
                !axes[0].recovering && !axes[1].recovering &&
                (((axes[0].cycle_count >= segment_limit) || axes[0].locked_out) &&
                 ((axes[1].cycle_count >= segment_limit) || axes[1].locked_out)))
            {
                rt_kprintf("mks dual: completed cycles=%u\n",
                           (unsigned)g_mks_dual_cycle_limit);
                g_mks_dual_stop = RT_TRUE;
            }

            if (axes[0].locked_out && axes[1].locked_out)
            {
                rt_kprintf("mks dual: both axes locked out, stop loop\n");
                g_mks_dual_stop = RT_TRUE;
            }

            rt_thread_mdelay(RTPA_MKS_DUAL_LOOP_POLL_MS);
        }

        rtpa_stepper_lock();
        g_mks_dual_blind_motion = RT_FALSE;
        rtpa_stepper_unlock();
        rtpa_stepper_stop(RTPA_STEPPER_MOTOR_COUNT);
        (void)rtpa_mks_servo_can_set_sync_enabled(&g_motors[RTPA_STEPPER_MOTOR_TURNTABLE].cfg, RT_FALSE);
        (void)rtpa_mks_servo_can_set_sync_enabled(&g_motors[RTPA_STEPPER_MOTOR_LINEAR].cfg, RT_FALSE);
        rtpa_mks_servo_can_set_log_enabled(RT_TRUE);
        g_mks_dual_running = RT_FALSE;
        g_mks_dual_stop = RT_FALSE;
        rt_kprintf("mks dual: loop stopped\n");
    }
}

static rt_err_t mks_start_auto_threads(void)
{
    rt_err_t ret;

    if (g_mks_auto_home_on_boot && !g_mks_auto_home_thread_started)
    {
        ret = rt_thread_init(&g_mks_auto_home_thread,
                             "mks_home",
                             mks_auto_home_thread_entry,
                             RT_NULL,
                             g_mks_auto_home_stack,
                             sizeof(g_mks_auto_home_stack),
                             RTPA_MKS_AUTO_HOME_THREAD_PRIORITY,
                             10);
        if (ret != RT_EOK)
        {
            rt_kprintf("mks auto-home: thread init failed %d\n", ret);
            return ret;
        }
        ret = rt_thread_startup(&g_mks_auto_home_thread);
        if (ret != RT_EOK)
        {
            rt_kprintf("mks auto-home: thread startup failed %d\n", ret);
            return ret;
        }
        g_mks_auto_home_thread_started = RT_TRUE;
    }

    if (RTPA_MKS_DUAL_THREAD_ON_BOOT && !g_mks_dual_thread_started)
    {
        ret = rt_thread_init(&g_mks_dual_thread,
                             "mks_dual",
                             mks_dual_thread_entry,
                             RT_NULL,
                             g_mks_dual_stack,
                             sizeof(g_mks_dual_stack),
                             RTPA_MKS_DUAL_THREAD_PRIORITY,
                             10);
        if (ret != RT_EOK)
        {
            rt_kprintf("mks dual: thread init failed %d\n", ret);
            return ret;
        }
        ret = rt_thread_startup(&g_mks_dual_thread);
        if (ret != RT_EOK)
        {
            rt_kprintf("mks dual: thread startup failed %d\n", ret);
            return ret;
        }
        g_mks_dual_thread_started = RT_TRUE;
    }

    return RT_EOK;
}

static void rtpa_stepper_print_i64_hex(const char *name, rt_int64_t value)
{
    rt_uint64_t magnitude;

    if (value < 0)
    {
        magnitude = (rt_uint64_t)(-(value + 1)) + 1U;
        rt_kprintf(" %s=-0x%08x%08x",
                   name,
                   (rt_uint32_t)(magnitude >> 32),
                   (rt_uint32_t)magnitude);
    }
    else
    {
        magnitude = (rt_uint64_t)value;
        rt_kprintf(" %s=0x%08x%08x",
                   name,
                   (rt_uint32_t)(magnitude >> 32),
                   (rt_uint32_t)magnitude);
    }
}

static void rtpa_stepper_print_i32_line_value(const char *name, rt_int32_t value)
{
    rt_uint32_t magnitude;

    if (value < 0)
    {
        magnitude = (rt_uint32_t)(-(value + 1)) + 1U;
        rt_kprintf(" %s=-%u", name, (unsigned)magnitude);
    }
    else
    {
        rt_kprintf(" %s=%u", name, (unsigned)value);
    }
}

#ifdef RT_USING_FINSH
#include <finsh.h>

static void rtpa_stepper_usage(void)
{
    rt_kprintf("usage:\n");
    rt_kprintf("  rtpa_stepper status\n");
    rt_kprintf("  rtpa_stepper move <motor> <mdeg_or_um>\n");
    rt_kprintf("  rtpa_stepper abs <motor> <mdeg_or_um>\n");
    rt_kprintf("  rtpa_stepper home <motor>\n");
    rt_kprintf("  rtpa_stepper zero <motor>\n");
    rt_kprintf("  rtpa_stepper stop [motor]\n");
}

static rt_uint32_t rtpa_parse_u32(const char *text, rt_uint32_t fallback)
{
    if (text == RT_NULL)
    {
        return fallback;
    }

    return (rt_uint32_t)strtoul(text, RT_NULL, 0);
}

static rt_int32_t rtpa_parse_i32(const char *text, rt_int32_t fallback)
{
    if (text == RT_NULL)
    {
        return fallback;
    }

    return (rt_int32_t)strtol(text, RT_NULL, 0);
}

static rt_bool_t rtpa_parse_fixed2(const char *text, rt_int64_t *scaled100)
{
    const char *p = text;
    rt_bool_t negative = RT_FALSE;
    rt_bool_t saw_digit = RT_FALSE;
    rt_int64_t whole = 0;
    rt_int64_t frac = 0;
    rt_int32_t frac_digits = 0;

    if ((text == RT_NULL) || (scaled100 == RT_NULL) || (*p == '\0'))
    {
        return RT_FALSE;
    }

    if (*p == '+')
    {
        p++;
    }
    else if (*p == '-')
    {
        negative = RT_TRUE;
        p++;
    }

    while ((*p >= '0') && (*p <= '9'))
    {
        saw_digit = RT_TRUE;
        whole = (whole * 10) + (rt_int64_t)(*p - '0');
        p++;
    }

    if (*p == '.')
    {
        p++;
        while ((*p >= '0') && (*p <= '9'))
        {
            if (frac_digits >= 2)
            {
                return RT_FALSE;
            }
            saw_digit = RT_TRUE;
            frac = (frac * 10) + (rt_int64_t)(*p - '0');
            frac_digits++;
            p++;
        }
    }

    if ((*p != '\0') || !saw_digit)
    {
        return RT_FALSE;
    }

    if (frac_digits == 0)
    {
        frac *= 100;
    }
    else if (frac_digits == 1)
    {
        frac *= 10;
    }

    *scaled100 = (whole * 100) + frac;
    if (negative)
    {
        *scaled100 = -*scaled100;
    }

    return RT_TRUE;
}

static int rtpa_stepper(int argc, char **argv)
{
    rt_uint32_t motor;
    rt_int32_t value;
    rt_int64_t counts;

    if (argc < 2)
    {
        rtpa_stepper_usage();
        return 0;
    }

    if (rt_strcmp(argv[1], "status") == 0)
    {
        rtpa_stepper_dump();
        return 0;
    }

    if (((rt_strcmp(argv[1], "move") == 0) || (rt_strcmp(argv[1], "abs") == 0)) && (argc >= 4))
    {
        motor = rtpa_parse_u32(argv[2], 0U);
        value = rtpa_parse_i32(argv[3], 0);
        counts = rtpa_stepper_axis_is_turntable(motor) ?
                 rtpa_mks_turntable_mdeg_to_counts(value) :
                 rtpa_mks_linear_um_to_counts(value);
        rtpa_stepper_lock();
        rtpa_stepper_move_counts_locked(motor,
                                        (rt_strcmp(argv[1], "abs") == 0) ? RT_TRUE : RT_FALSE,
                                        counts,
                                        g_mks_speed_rpm,
                                        0U,
                                        0U);
        rtpa_stepper_unlock();
        return 0;
    }

    if ((rt_strcmp(argv[1], "home") == 0) && (argc >= 3))
    {
        struct rtpa_stepper_cmd cmd;

        rt_memset(&cmd, 0, sizeof(cmd));
        cmd.motor = rtpa_parse_u32(argv[2], 0U);
        cmd.accel = RTPA_STEPPER_HOME_DIR_DEFAULT;
        rtpa_stepper_lock();
        rtpa_stepper_home_locked(&cmd);
        rtpa_stepper_unlock();
        return 0;
    }

    if ((rt_strcmp(argv[1], "zero") == 0) && (argc >= 3))
    {
        rtpa_stepper_lock();
        rtpa_stepper_set_zero_locked(rtpa_parse_u32(argv[2], 0U), 0U);
        rtpa_stepper_unlock();
        return 0;
    }

    if (rt_strcmp(argv[1], "stop") == 0)
    {
        motor = RTPA_STEPPER_MOTOR_COUNT;
        if (argc >= 3)
        {
            motor = rtpa_parse_u32(argv[2], RTPA_STEPPER_MOTOR_COUNT);
        }
        rtpa_stepper_stop(motor);
        return 0;
    }

    rtpa_stepper_usage();
    return 0;
}
MSH_CMD_EXPORT(rtpa_stepper, rtpa mks can stepper debug command);


static int mks_status(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    rtpa_stepper_dump();
    return 0;
}
MSH_CMD_EXPORT(mks_status, show MKS CAN stepper status);

static int mks_stall_axis(rt_uint32_t motor)
{
    rt_uint8_t status = 0U;
    int ret;

    if (motor >= RTPA_STEPPER_MOTOR_COUNT)
    {
        rt_kprintf("usage: mks_stall<0|1>\n");
        return 0;
    }

    ret = rtpa_mks_servo_can_read_stall_status(&g_motors[motor].cfg, &status);
    rt_kprintf("mks_stall%u ret=%d status=%u\n",
               (unsigned)motor,
               ret,
               (unsigned)status);
    return 0;
}

static int mks_clear_axis(rt_uint32_t motor)
{
    rt_uint32_t result;

    if (motor >= RTPA_STEPPER_MOTOR_COUNT)
    {
        rt_kprintf("usage: mks_clear<0|1>\n");
        return 0;
    }

    rtpa_stepper_lock();
    result = rtpa_stepper_clear_driver_error_locked(motor);
    rtpa_stepper_unlock();
    rt_kprintf("mks_clear%u result=%u\n", (unsigned)motor, (unsigned)result);
    return 0;
}

static int mks_stall0(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return mks_stall_axis(0U);
}
MSH_CMD_EXPORT(mks_stall0, read MKS node1 stall/error status);

static int mks_stall1(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return mks_stall_axis(1U);
}
MSH_CMD_EXPORT(mks_stall1, read MKS node2 stall/error status);

static int mks_clear0(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return mks_clear_axis(0U);
}
MSH_CMD_EXPORT(mks_clear0, clear MKS node1 driver stall/error);

static int mks_clear1(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return mks_clear_axis(1U);
}
MSH_CMD_EXPORT(mks_clear1, clear MKS node2 driver stall/error);


static void mks_print_axis_result(rt_uint32_t motor)
{
    if (motor >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return;
    }

    rt_kprintf("mks%u done: result=%u error=%u canerr=%u init=%u en=%u moving=%u\n",
               motor,
               g_motors[motor].last_result,
               g_motors[motor].last_error,
               g_motors[motor].can_error_count,
               g_motors[motor].initialized ? 1U : 0U,
               g_motors[motor].enabled ? 1U : 0U,
               g_motors[motor].moving ? 1U : 0U);
}

static void mks_wait_axis_result(rt_uint32_t motor, rt_uint32_t timeout_ms)
{
    rt_uint32_t result;

    result = rtpa_stepper_wait_motion_done(motor, timeout_ms);
    if (result != RTPA_STEPPER_RESULT_OK)
    {
        rt_kprintf("mks%u wait: result=%u\n", (unsigned)motor, (unsigned)result);
    }
    mks_print_axis_result(motor);
}

static int mks_move_axis(rt_uint32_t motor, rt_int32_t value, rt_bool_t absolute)
{
    rt_int64_t counts;

    counts = rtpa_stepper_axis_is_turntable(motor) ?
             rtpa_mks_turntable_mdeg_to_counts(value) :
             rtpa_mks_linear_um_to_counts(value);

    rt_kprintf("mks%u move: input=%d %s",
               (unsigned)motor,
               (int)value,
               rtpa_stepper_axis_is_turntable(motor) ? "mdeg" : "um");
    rtpa_stepper_print_i64_hex("counts", counts);
    rt_kprintf("\n");

    rtpa_stepper_lock();
    rtpa_stepper_move_counts_locked(motor,
                                    absolute,
                                    counts,
                                    g_mks_speed_rpm,
                                    0U,
                                    0U);
    rtpa_stepper_unlock();
    mks_wait_axis_result(motor, RTPA_MKS_MOVE_TIMEOUT_MS);

    return 0;
}

static int mks_move0(int argc, char **argv)
{
    if (argc < 2)
    {
        rt_kprintf("usage: mks_move0 VALUE_MDEG\n");
        return 0;
    }

    return mks_move_axis(0U, rtpa_parse_i32(argv[1], 0), RT_FALSE);
}
MSH_CMD_EXPORT(mks_move0, move MKS node1 turntable relative in mdeg);

static int mks_move1(int argc, char **argv)
{
    if (argc < 2)
    {
        rt_kprintf("usage: mks_move1 VALUE_UM\n");
        return 0;
    }

    return mks_move_axis(1U, rtpa_parse_i32(argv[1], 0), RT_FALSE);
}
MSH_CMD_EXPORT(mks_move1, move MKS node2 linear relative in um);

static int mks_speed(int argc, char **argv)
{
    rt_uint32_t rpm;

    if (argc < 2)
    {
        rt_kprintf("mks speed: %u rpm\n", (unsigned)g_mks_speed_rpm);
        rt_kprintf("usage: mks_speed RPM\n");
        return 0;
    }

    rpm = rtpa_parse_u32(argv[1], RTPA_MKS_DEFAULT_SPEED_RPM);
    if ((rpm == 0U) || (rpm > 3000U))
    {
        rt_kprintf("usage: mks_speed RPM, 1..3000\n");
        return 0;
    }

    g_mks_speed_rpm = rpm;
    g_motors[0].cfg.default_speed_rpm = rpm;
    g_motors[1].cfg.default_speed_rpm = rpm;
    rt_kprintf("mks speed: %u rpm\n", (unsigned)g_mks_speed_rpm);
    return 0;
}
MSH_CMD_EXPORT(mks_speed, set MKS move speed rpm);

static int mks_accel(int argc, char **argv)
{
    rt_uint32_t accel;

    if (argc < 2)
    {
        rt_kprintf("mks accel: %u\n", (unsigned)rtpa_mks_servo_can_get_move_accel());
        rt_kprintf("usage: mks_accel ACCEL, 0..255\n");
        return 0;
    }

    accel = rtpa_parse_u32(argv[1], rtpa_mks_servo_can_get_move_accel());
    if (accel > 255U)
    {
        rt_kprintf("usage: mks_accel ACCEL, 0..255\n");
        return 0;
    }

    rtpa_mks_servo_can_set_move_accel(accel);
    rt_kprintf("mks accel: %u\n", (unsigned)rtpa_mks_servo_can_get_move_accel());
    return 0;
}
MSH_CMD_EXPORT(mks_accel, set MKS move acceleration);

static int mks_dual_loop(int argc, char **argv)
{
    rt_int64_t linear_mm_x100 = RTPA_MKS_DUAL_DEFAULT_LINEAR_MM_X100;
    rt_int64_t turn_deg_x100 = RTPA_MKS_DUAL_DEFAULT_TURN_DEG_X100;
    rt_uint32_t wait_ms = RTPA_MKS_DUAL_DEFAULT_WAIT_MS;
    rt_uint32_t cycles = RTPA_MKS_DUAL_DEFAULT_CYCLES;

    if (g_mks_dual_running)
    {
        rt_kprintf("mks dual: already running\n");
        return 0;
    }

    if (argc >= 2)
    {
        if (!rtpa_parse_fixed2(argv[1], &linear_mm_x100))
        {
            rt_kprintf("usage: mks_dual_loop [LINEAR_MM] [TURN_DEG] [WAIT_MS] [CYCLES]\n");
            return 0;
        }
    }

    if (argc >= 3)
    {
        if (!rtpa_parse_fixed2(argv[2], &turn_deg_x100))
        {
            rt_kprintf("usage: mks_dual_loop [LINEAR_MM] [TURN_DEG] [WAIT_MS] [CYCLES]\n");
            return 0;
        }
    }

    if (argc >= 5)
    {
        cycles = rtpa_parse_u32(argv[4], RTPA_MKS_DUAL_DEFAULT_CYCLES);
        if (cycles > RTPA_MKS_DUAL_MAX_CYCLES)
        {
            rt_kprintf("usage: CYCLES 0..%u, 0 means endless\n",
                       (unsigned)RTPA_MKS_DUAL_MAX_CYCLES);
            return 0;
        }
    }

    if (argc >= 4)
    {
        wait_ms = rtpa_parse_u32(argv[3], RTPA_MKS_DUAL_DEFAULT_WAIT_MS);
        if ((wait_ms < 1000U) || (wait_ms > RTPA_MKS_MOVE_TIMEOUT_MS))
        {
            rt_kprintf("usage: WAIT_MS 1000..%u\n", (unsigned)RTPA_MKS_MOVE_TIMEOUT_MS);
            return 0;
        }
    }

    if (linear_mm_x100 < 0)
    {
        linear_mm_x100 = -linear_mm_x100;
    }
    if (turn_deg_x100 < 0)
    {
        turn_deg_x100 = -turn_deg_x100;
    }
    if ((linear_mm_x100 == 0) || (turn_deg_x100 == 0))
    {
        rt_kprintf("usage: LINEAR_MM and TURN_DEG must be non-zero\n");
        return 0;
    }

    g_mks_dual_linear_um = (rt_int32_t)(linear_mm_x100 * 10);
    g_mks_dual_turn_mdeg = (rt_int32_t)(turn_deg_x100 * 10);
    g_mks_dual_wait_ms = wait_ms;
    g_mks_dual_cycle_limit = cycles;
    g_mks_dual_stop = RT_FALSE;
    g_mks_dual_running = RT_TRUE;
    rt_kprintf("mks dual: requested linear=%d um turn=%d mdeg wait=%u ms cycles=%u\n",
               (int)g_mks_dual_linear_um,
               (int)g_mks_dual_turn_mdeg,
               (unsigned)g_mks_dual_wait_ms,
               (unsigned)g_mks_dual_cycle_limit);
    return 0;
}
MSH_CMD_EXPORT(mks_dual_loop, start dual-axis back-and-forth loop);

static int mks_dual_stop(int argc, char **argv)
{
    (void)argc;
    (void)argv;

    g_mks_dual_stop = RT_TRUE;
    rtpa_stepper_stop(RTPA_STEPPER_MOTOR_COUNT);
    rt_kprintf("mks dual: stop requested\n");
    return 0;
}
MSH_CMD_EXPORT(mks_dual_stop, stop dual-axis loop);

static int mks_dual_status(int argc, char **argv)
{
    (void)argc;
    (void)argv;

    rt_kprintf("mks dual: running=%u stop=%u linear_um=%d turn_mdeg=%d wait=%u cycles=%u recover_limit=%u auto_home=%u\n",
               g_mks_dual_running ? 1U : 0U,
               g_mks_dual_stop ? 1U : 0U,
               (int)g_mks_dual_linear_um,
               (int)g_mks_dual_turn_mdeg,
               (unsigned)g_mks_dual_wait_ms,
               (unsigned)g_mks_dual_cycle_limit,
               (unsigned)RTPA_MKS_DUAL_MAX_CONSECUTIVE_FAILS,
               g_mks_auto_home_done ? 1U : 0U);
    return 0;
}
MSH_CMD_EXPORT(mks_dual_status, show dual-axis loop status);

static int mks_move0c(int argc, char **argv)
{
    rt_int64_t counts;

    if (argc < 2)
    {
        rt_kprintf("usage: mks_move0c COUNTS\n");
        return 0;
    }

    counts = (rt_int64_t)strtoll(argv[1], RT_NULL, 0);
    rt_kprintf("mks0 move raw:");
    rtpa_stepper_print_i64_hex("counts", counts);
    rt_kprintf("\n");
    rtpa_stepper_lock();
    rtpa_stepper_move_counts_locked(0U, RT_FALSE, counts, g_mks_speed_rpm, 0U, 0U);
    rtpa_stepper_unlock();
    mks_wait_axis_result(0U, RTPA_MKS_MOVE_TIMEOUT_MS);
    return 0;
}
MSH_CMD_EXPORT(mks_move0c, move MKS node1 turntable relative in raw counts);

static int mks_pulse0(int argc, char **argv)
{
    struct rtpa_stepper_motor *motor;
    rt_int64_t pulses;
    rt_uint8_t mks_status = 0U;
    rt_uint32_t result;
    int ret;

    if (argc < 2)
    {
        rt_kprintf("usage: mks_pulse0 PULSES\n");
        return 0;
    }

    pulses = (rt_int64_t)strtoll(argv[1], RT_NULL, 0);
    rt_kprintf("mks0 pulse-rel:");
    rtpa_stepper_print_i64_hex("pulses", pulses);
    rt_kprintf(" rpm=%u\n", (unsigned)g_mks_speed_rpm);

    rtpa_stepper_lock();
    result = rtpa_stepper_prepare_motor_locked(0U, 0U);
    motor = &g_motors[0];
    if (result == RTPA_STEPPER_RESULT_OK)
    {
        ret = rtpa_mks_servo_can_move_pulse_rel_start(&motor->cfg,
                                                      pulses,
                                                      g_mks_speed_rpm,
                                                      &mks_status);
        motor->last_result = rtpa_stepper_result_from_ret(ret);
        motor->last_error = (ret == RT_EOK) ? 0U : (rt_uint32_t)(-ret);
        if (ret == RT_EOK)
        {
            motor->enabled = RT_TRUE;
            motor->mks_status = mks_status;
        }
        else
        {
            motor->can_error_count++;
        }
        rtpa_stepper_status_write(0U);
        rt_kprintf("mks0 pulse-rel ret=%d status=%u\n", ret, (unsigned)mks_status);
    }
    else
    {
        rt_kprintf("mks0 pulse-rel prepare failed result=%u\n", (unsigned)result);
    }
    rtpa_stepper_unlock();

    if (result == RTPA_STEPPER_RESULT_OK)
    {
        rt_thread_mdelay(800);
        rtpa_stepper_lock();
        (void)rtpa_stepper_read_pos_locked(0U, 0U);
        rtpa_stepper_unlock();
    }

    mks_print_axis_result(0U);
    return 0;
}
MSH_CMD_EXPORT(mks_pulse0, pulse-relative MKS node1 turntable diagnostic);

static int mks_move1c(int argc, char **argv)
{
    rt_int64_t counts;

    if (argc < 2)
    {
        rt_kprintf("usage: mks_move1c COUNTS\n");
        return 0;
    }

    counts = (rt_int64_t)strtoll(argv[1], RT_NULL, 0);
    rt_kprintf("mks1 move raw:");
    rtpa_stepper_print_i64_hex("counts", counts);
    rt_kprintf("\n");
    rtpa_stepper_lock();
    rtpa_stepper_move_counts_locked(1U, RT_FALSE, counts, g_mks_speed_rpm, 0U, 0U);
    rtpa_stepper_unlock();
    mks_wait_axis_result(1U, RTPA_MKS_MOVE_TIMEOUT_MS);
    return 0;
}
MSH_CMD_EXPORT(mks_move1c, move MKS node2 linear relative in raw counts);

static int mks_deg0(int argc, char **argv)
{
    rt_int64_t deg_x100;
    rt_int64_t mdeg;

    if (argc < 2)
    {
        rt_kprintf("usage: mks_deg0 DEGREE\n");
        return 0;
    }

    if (!rtpa_parse_fixed2(argv[1], &deg_x100))
    {
        rt_kprintf("usage: mks_deg0 DEGREE\n");
        return 0;
    }

    mdeg = deg_x100 * 10;
    rt_kprintf("mks0 move: input=%s deg", argv[1]);
    rtpa_stepper_print_i64_hex("counts", rtpa_mks_turntable_mdeg_to_counts((rt_int32_t)mdeg));
    rt_kprintf("\n");
    rtpa_stepper_lock();
    rtpa_stepper_move_counts_locked(0U,
                                    RT_FALSE,
                                    rtpa_mks_turntable_mdeg_to_counts((rt_int32_t)mdeg),
                                    g_mks_speed_rpm,
                                    0U,
                                    0U);
    rtpa_stepper_unlock();
    mks_wait_axis_result(0U, RTPA_MKS_MOVE_TIMEOUT_MS);
    return 0;
}
MSH_CMD_EXPORT(mks_deg0, move MKS node1 turntable relative in degree with 2 decimals);

static int mks_mm1(int argc, char **argv)
{
    rt_int64_t mm_x100;
    rt_int64_t um;

    if (argc < 2)
    {
        rt_kprintf("usage: mks_mm1 MM\n");
        return 0;
    }

    if (!rtpa_parse_fixed2(argv[1], &mm_x100))
    {
        rt_kprintf("usage: mks_mm1 MM\n");
        return 0;
    }

    um = mm_x100 * 10;
    rt_kprintf("mks1 move: input=%s mm", argv[1]);
    rtpa_stepper_print_i64_hex("counts", rtpa_mks_linear_um_to_counts((rt_int32_t)um));
    rt_kprintf("\n");
    rtpa_stepper_lock();
    rtpa_stepper_move_counts_locked(1U,
                                    RT_FALSE,
                                    rtpa_mks_linear_um_to_counts((rt_int32_t)um),
                                    g_mks_speed_rpm,
                                    0U,
                                    0U);
    rtpa_stepper_unlock();
    mks_wait_axis_result(1U, RTPA_MKS_MOVE_TIMEOUT_MS);
    return 0;
}
MSH_CMD_EXPORT(mks_mm1, move MKS node2 linear relative in mm with 2 decimals);

static int mks_abs0(int argc, char **argv)
{
    if (argc < 2)
    {
        rt_kprintf("usage: mks_abs0 VALUE_MDEG\n");
        return 0;
    }

    return mks_move_axis(0U, rtpa_parse_i32(argv[1], 0), RT_TRUE);
}
MSH_CMD_EXPORT(mks_abs0, move MKS node1 turntable absolute in mdeg);

static int mks_abs1(int argc, char **argv)
{
    if (argc < 2)
    {
        rt_kprintf("usage: mks_abs1 VALUE_UM\n");
        return 0;
    }

    return mks_move_axis(1U, rtpa_parse_i32(argv[1], 0), RT_TRUE);
}
MSH_CMD_EXPORT(mks_abs1, move MKS node2 linear absolute in um);

static int mks_enable_axis(rt_uint32_t motor, rt_bool_t enable)
{
    rtpa_stepper_lock();
    rtpa_stepper_enable_locked(motor, enable, 0U);
    rtpa_stepper_unlock();
    mks_print_axis_result(motor);
    return 0;
}

static int mks_ena0(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return mks_enable_axis(0U, RT_TRUE);
}
MSH_CMD_EXPORT(mks_ena0, enable MKS node1 turntable);

static int mks_ena1(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return mks_enable_axis(1U, RT_TRUE);
}
MSH_CMD_EXPORT(mks_ena1, enable MKS node2 linear);

static int mks_dis0(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return mks_enable_axis(0U, RT_FALSE);
}
MSH_CMD_EXPORT(mks_dis0, disable MKS node1 turntable);

static int mks_dis1(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return mks_enable_axis(1U, RT_FALSE);
}
MSH_CMD_EXPORT(mks_dis1, disable MKS node2 linear);

static int mks_stop(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    rtpa_stepper_stop(RTPA_STEPPER_MOTOR_COUNT);
    return 0;
}
MSH_CMD_EXPORT(mks_stop, stop all MKS steppers);

static int mks_stop0(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    rtpa_stepper_stop(0U);
    return 0;
}
MSH_CMD_EXPORT(mks_stop0, stop MKS node1 turntable);

static int mks_stop1(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    rtpa_stepper_stop(1U);
    return 0;
}
MSH_CMD_EXPORT(mks_stop1, stop MKS node2 linear);

static int mks_zero0(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    rtpa_stepper_lock();
    rtpa_stepper_set_zero_locked(0U, 0U);
    rtpa_stepper_unlock();
    return 0;
}
MSH_CMD_EXPORT(mks_zero0, set MKS node1 current position as zero);

static int mks_zero1(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    rtpa_stepper_lock();
    rtpa_stepper_set_zero_locked(1U, 0U);
    rtpa_stepper_unlock();
    return 0;
}
MSH_CMD_EXPORT(mks_zero1, set MKS node2 current position as zero);

static int mks_home0(int argc, char **argv)
{
    struct rtpa_stepper_cmd cmd;

    (void)argc;
    (void)argv;
    rt_memset(&cmd, 0, sizeof(cmd));
    cmd.motor = 0U;
    rtpa_stepper_lock();
    rtpa_stepper_home_locked(&cmd);
    rtpa_stepper_unlock();
    mks_wait_axis_result(0U, RTPA_MKS_DEMO_HOME_WAIT_MS);
    return 0;
}
MSH_CMD_EXPORT(mks_home0, start MKS node1 home);

static int mks_home1(int argc, char **argv)
{
    struct rtpa_stepper_cmd cmd;

    (void)argc;
    (void)argv;
    rt_memset(&cmd, 0, sizeof(cmd));
    cmd.motor = 1U;
    cmd.accel = RTPA_STEPPER_HOME_DIR_DEFAULT;
    cmd.home_current_ma = g_mks_linear_home_current_ma;
    cmd.home_offset_counts = g_mks_linear_home_retrace_counts;
    cmd.timeout_ms = RTPA_MKS_LINEAR_HOME_TIMEOUT_MS;
    rtpa_stepper_lock();
    rtpa_stepper_home_locked(&cmd);
    rtpa_stepper_unlock();
    mks_wait_axis_result(1U, RTPA_MKS_LINEAR_HOME_TIMEOUT_MS);
    return 0;
}
MSH_CMD_EXPORT(mks_home1, start MKS node2 home);

static int mks_home1dir(int argc, char **argv)
{
    struct rtpa_stepper_cmd cmd;
    rt_uint32_t dir;

    if (argc < 2)
    {
        rt_kprintf("usage: mks_home1dir DIR, DIR=0 or 1\n");
        return 0;
    }

    dir = rtpa_parse_u32(argv[1], RTPA_MKS_LINEAR_HOME_DIR);
    if (dir > 1U)
    {
        rt_kprintf("usage: mks_home1dir DIR, DIR=0 or 1\n");
        return 0;
    }

    rt_memset(&cmd, 0, sizeof(cmd));
    cmd.motor = 1U;
    cmd.accel = dir;
    cmd.home_current_ma = g_mks_linear_home_current_ma;
    cmd.home_offset_counts = g_mks_linear_home_retrace_counts;
    cmd.timeout_ms = RTPA_MKS_LINEAR_HOME_TIMEOUT_MS;

    rtpa_stepper_lock();
    rtpa_stepper_home_locked(&cmd);
    rtpa_stepper_unlock();

    mks_wait_axis_result(1U, RTPA_MKS_LINEAR_HOME_TIMEOUT_MS);
    return 0;
}
MSH_CMD_EXPORT(mks_home1dir, start MKS node2 home with direction 0 or 1);

static int mks_homestat1(int argc, char **argv)
{
    rt_uint8_t single_status = 0U;
    rt_uint8_t limit_status = 0U;
    int ret;

    (void)argc;
    (void)argv;

    ret = rtpa_mks_servo_can_read_home_status(&g_motors[1].cfg,
                                              &single_status,
                                              &limit_status);
    rt_kprintf("mks_homestat1 ret=%d single=%u limit=%u\n",
               ret,
               (unsigned)single_status,
               (unsigned)limit_status);
    return 0;
}
MSH_CMD_EXPORT(mks_homestat1, read MKS node2 home status by 3BH);

static int mks_homecfg1(int argc, char **argv)
{
    rt_int64_t retrace_counts;
    rt_uint32_t current_ma;
    rt_uint32_t wait_ms;

    if (argc >= 2)
    {
        retrace_counts = (rt_int64_t)strtoll(argv[1], RT_NULL, 0);
        if ((retrace_counts > 0x7FFFFFFFLL) || (retrace_counts < -0x80000000LL))
        {
            rt_kprintf("usage: RETURN_COUNTS must fit signed 32-bit\n");
            return 0;
        }
        g_mks_linear_home_retrace_counts = retrace_counts;
    }

    if (argc >= 3)
    {
        current_ma = rtpa_parse_u32(argv[2], g_mks_linear_home_current_ma);
        if (current_ma > RTPA_MKS_MAX_HOME_CURRENT_MA)
        {
            rt_kprintf("usage: CURRENT_MA <= %u\n", (unsigned)RTPA_MKS_MAX_HOME_CURRENT_MA);
            return 0;
        }
        g_mks_linear_home_current_ma = current_ma;
    }

    if (argc >= 4)
    {
        wait_ms = rtpa_parse_u32(argv[3], g_mks_linear_home_assume_done_ms);
        if ((wait_ms < 1000U) || (wait_ms > RTPA_MKS_LINEAR_HOME_TIMEOUT_MS))
        {
            rt_kprintf("usage: WAIT_MS 1000..%u\n", (unsigned)RTPA_MKS_LINEAR_HOME_TIMEOUT_MS);
            return 0;
        }
        g_mks_linear_home_assume_done_ms = wait_ms;
    }

    rt_kprintf("mks1 home cfg:");
    rtpa_stepper_print_i64_hex("retrace", g_mks_linear_home_retrace_counts);
    rt_kprintf(" approx_um=%d current=%u mA wait=%u ms\n",
               (int)rtpa_mks_linear_counts_to_um(g_mks_linear_home_retrace_counts),
               (unsigned)g_mks_linear_home_current_ma,
               (unsigned)g_mks_linear_home_assume_done_ms);
    rt_kprintf("usage: mks_homecfg1 [RETURN_COUNTS] [CURRENT_MA] [WAIT_MS]\n");
    return 0;
}
MSH_CMD_EXPORT(mks_homecfg1, set/show MKS node2 home return counts and current);

static int mks_home_limit1(int argc, char **argv)
{
    rt_int64_t return_counts;
    rt_uint32_t current_ma;
    int ret;

    if (argc < 2)
    {
        rt_kprintf("usage: mks_home_limit1 RETURN_COUNTS [CURRENT_MA]\n");
        rt_kprintf("example: mks_home_limit1 512 800\n");
        return 0;
    }

    return_counts = (rt_int64_t)strtoll(argv[1], RT_NULL, 0);
    current_ma = (argc >= 3) ?
                 rtpa_parse_u32(argv[2], g_mks_linear_home_current_ma) :
                 g_mks_linear_home_current_ma;
    if (current_ma > RTPA_MKS_MAX_HOME_CURRENT_MA)
    {
        rt_kprintf("usage: CURRENT_MA <= %u\n", (unsigned)RTPA_MKS_MAX_HOME_CURRENT_MA);
        return 0;
    }

    rt_kprintf("mks1 home limit:");
    rtpa_stepper_print_i64_hex("return", return_counts);
    rt_kprintf(" current=%u mA\n", (unsigned)current_ma);
    ret = rtpa_mks_servo_can_set_home_limit(&g_motors[1].cfg,
                                            return_counts,
                                            current_ma);
    if (ret == RT_EOK)
    {
        g_mks_linear_home_retrace_counts = return_counts;
        g_mks_linear_home_current_ma = current_ma;
    }
    rt_kprintf("mks_home_limit1 ret=%d\n", ret);
    return 0;
}
MSH_CMD_EXPORT(mks_home_limit1, set MKS node2 mechanical home return counts and current);

static int mks_demo_edge10cm10deg(int argc, char **argv)
{
    struct rtpa_stepper_cmd cmd;
    rt_uint32_t result;

    (void)argc;
    (void)argv;

    rt_kprintf("mks demo: home linear with GoHome, then move 10cm and turntable 10deg\n");

    rtpa_stepper_lock();
    result = rtpa_stepper_enable_locked(1U, RT_TRUE, 0U);
    rtpa_stepper_unlock();
    if (result != RTPA_STEPPER_RESULT_OK)
    {
        rt_kprintf("mks demo: enable linear failed result=%u\n", (unsigned)result);
        return 0;
    }

    rt_memset(&cmd, 0, sizeof(cmd));
    cmd.motor = 1U;
    cmd.accel = RTPA_STEPPER_HOME_DIR_DEFAULT;
    cmd.home_current_ma = g_mks_linear_home_current_ma;
    cmd.timeout_ms = RTPA_MKS_DEMO_HOME_WAIT_MS;
    cmd.home_offset_counts = g_mks_linear_home_retrace_counts;
    rtpa_stepper_lock();
    result = rtpa_stepper_home_locked(&cmd);
    rtpa_stepper_unlock();
    if (result != RTPA_STEPPER_RESULT_OK)
    {
        rt_kprintf("mks demo: home linear failed result=%u\n", (unsigned)result);
        return 0;
    }

    mks_wait_axis_result(1U, RTPA_MKS_DEMO_HOME_WAIT_MS);

    rtpa_stepper_lock();
    result = rtpa_stepper_set_zero_locked(1U, 0U);
    rtpa_stepper_unlock();
    if (result != RTPA_STEPPER_RESULT_OK)
    {
        rt_kprintf("mks demo: set zero linear failed result=%u\n", (unsigned)result);
        return 0;
    }

    rtpa_stepper_lock();
    result = rtpa_stepper_move_counts_locked(1U,
                                             RT_FALSE,
                                             rtpa_mks_linear_um_to_counts(100000),
                                             g_mks_speed_rpm,
                                             0U,
                                             0U);
    rtpa_stepper_unlock();
    if (result != RTPA_STEPPER_RESULT_OK)
    {
        rt_kprintf("mks demo: linear 10cm move failed result=%u\n", (unsigned)result);
        return 0;
    }

    mks_wait_axis_result(1U, RTPA_MKS_MOVE_TIMEOUT_MS);

    rtpa_stepper_lock();
    result = rtpa_stepper_enable_locked(0U, RT_TRUE, 0U);
    rtpa_stepper_unlock();
    if (result != RTPA_STEPPER_RESULT_OK)
    {
        rt_kprintf("mks demo: enable turntable failed result=%u\n", (unsigned)result);
        return 0;
    }

    rtpa_stepper_lock();
    result = rtpa_stepper_move_counts_locked(0U,
                                             RT_FALSE,
                                             rtpa_mks_turntable_mdeg_to_counts(10000),
                                             g_mks_speed_rpm,
                                             0U,
                                             0U);
    rtpa_stepper_unlock();
    if (result != RTPA_STEPPER_RESULT_OK)
    {
        rt_kprintf("mks demo: turntable 10deg move failed result=%u\n", (unsigned)result);
        return 0;
    }

    mks_wait_axis_result(0U, RTPA_MKS_MOVE_TIMEOUT_MS);

    rtpa_stepper_dump();
    return 0;
}
MSH_CMD_EXPORT(mks_demo_edge10cm10deg, home linear then move 10cm and turntable 10deg);


static int mks_cantest(int argc, char **argv)
{
    int ret;

    (void)argc;
    (void)argv;

    ret = rtpa_mks_servo_can_loopback_test();
    rt_kprintf("mks_cantest ret=%d\n", ret);
    return 0;
}
MSH_CMD_EXPORT(mks_cantest, loopback self-test for rk_can1);

static int mks_can_reset(int argc, char **argv)
{
    int ret;

    (void)argc;
    (void)argv;

    ret = rtpa_mks_servo_can_reset(RTPA_MKS_DEFAULT_BITRATE);
    rt_kprintf("mks_can_reset ret=%d\n", ret);
    return 0;
}
MSH_CMD_EXPORT(mks_can_reset, reset rk_can1 to 500 kbit/s normal mode);


static int mks_probe_axis(rt_uint32_t motor)
{
    int ret;

    if (motor >= RTPA_STEPPER_MOTOR_COUNT)
    {
        rt_kprintf("usage: mks_probe<0|1>\n");
        return 0;
    }

    ret = rtpa_mks_servo_can_probe(&g_motors[motor].cfg, 300U);
    rt_kprintf("mks_probe%u ret=%d\n", (unsigned)motor, ret);
    return 0;
}

static int mks_probe_axis_bitrate(rt_uint32_t motor, rt_uint32_t bitrate)
{
    struct rtpa_mks_motor_cfg cfg;
    int ret;

    if (motor >= RTPA_STEPPER_MOTOR_COUNT)
    {
        rt_kprintf("usage: mks_probe<0|1>_<250k|500k|1m>\n");
        return 0;
    }

    cfg = g_motors[motor].cfg;
    cfg.can_bitrate = bitrate;
    ret = rtpa_mks_servo_can_probe(&cfg, 300U);
    rt_kprintf("mks_probe%u_%uk ret=%d\n",
               (unsigned)motor,
               (unsigned)(bitrate / 1000U),
               ret);
    return 0;
}

static int mks_probe0(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return mks_probe_axis(0U);
}
MSH_CMD_EXPORT(mks_probe0, probe external MKS node1 raw CAN response);

static int mks_probe1(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return mks_probe_axis(1U);
}
MSH_CMD_EXPORT(mks_probe1, probe external MKS node2 raw CAN response);

static int mks_probe0_250k(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return mks_probe_axis_bitrate(0U, RTPA_MKS_LOW_BITRATE);
}
MSH_CMD_EXPORT(mks_probe0_250k, probe MKS node1 at 250 kbit/s);

static int mks_probe0_500k(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return mks_probe_axis_bitrate(0U, RTPA_MKS_DEFAULT_BITRATE);
}
MSH_CMD_EXPORT(mks_probe0_500k, probe MKS node1 at 500 kbit/s);

static int mks_probe0_1m(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return mks_probe_axis_bitrate(0U, RTPA_MKS_MAX_BITRATE);
}
MSH_CMD_EXPORT(mks_probe0_1m, probe MKS node1 at 1 Mbit/s);

static int mks_probe1_250k(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return mks_probe_axis_bitrate(1U, RTPA_MKS_LOW_BITRATE);
}
MSH_CMD_EXPORT(mks_probe1_250k, probe MKS node2 at 250 kbit/s);

static int mks_probe1_500k(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return mks_probe_axis_bitrate(1U, RTPA_MKS_DEFAULT_BITRATE);
}
MSH_CMD_EXPORT(mks_probe1_500k, probe MKS node2 at 500 kbit/s);

static int mks_p0_6b(int argc, char **argv)
{
    struct rtpa_mks_motor_cfg cfg = g_motors[0].cfg;
    int ret;

    (void)argc;
    (void)argv;
    cfg.can_bitrate = RTPA_MKS_DEFAULT_BITRATE;
    ret = rtpa_mks_servo_can_probe_crc(&cfg, RT_TRUE, 300U);
    rt_kprintf("mks_p0_6b ret=%d\n", ret);
    return 0;
}
MSH_CMD_EXPORT(mks_p0_6b, probe MKS node1 at 500 kbit/s with fixed 0x6B CRC);

static int mks_p1_6b(int argc, char **argv)
{
    struct rtpa_mks_motor_cfg cfg = g_motors[1].cfg;
    int ret;

    (void)argc;
    (void)argv;
    cfg.can_bitrate = RTPA_MKS_DEFAULT_BITRATE;
    ret = rtpa_mks_servo_can_probe_crc(&cfg, RT_TRUE, 300U);
    rt_kprintf("mks_p1_6b ret=%d\n", ret);
    return 0;
}
MSH_CMD_EXPORT(mks_p1_6b, probe MKS node2 at 500 kbit/s with fixed 0x6B CRC);

static int mks_scan500(int argc, char **argv)
{
    int ret;

    (void)argc;
    (void)argv;
    ret = rtpa_mks_servo_can_scan(RTPA_MKS_DEFAULT_BITRATE, 1U, 16U, RT_FALSE, 120U);
    rt_kprintf("mks_scan500 ret=%d\n", ret);
    return 0;
}
MSH_CMD_EXPORT(mks_scan500, scan MKS IDs 1..16 at 500 kbit/s with SUM-8 CRC);

static int mks_scan500_6b(int argc, char **argv)
{
    int ret;

    (void)argc;
    (void)argv;
    ret = rtpa_mks_servo_can_scan(RTPA_MKS_DEFAULT_BITRATE, 1U, 16U, RT_TRUE, 120U);
    rt_kprintf("mks_scan500_6b ret=%d\n", ret);
    return 0;
}
MSH_CMD_EXPORT(mks_scan500_6b, scan MKS IDs 1..16 at 500 kbit/s with fixed 0x6B CRC);

static int mks_probe1_1m(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return mks_probe_axis_bitrate(1U, RTPA_MKS_MAX_BITRATE);
}
MSH_CMD_EXPORT(mks_probe1_1m, probe MKS node2 at 1 Mbit/s);

static void mks_can_pins_cycle(rt_bool_t verbose)
{
    eGPIO_pinLevel rx_high;
    eGPIO_pinLevel tx_high;
    eGPIO_pinLevel rx_low_50us;
    eGPIO_pinLevel tx_low_50us;
    eGPIO_pinLevel rx_low_350us;
    eGPIO_pinLevel tx_low_350us;
    eGPIO_pinLevel rx_low_1350us;
    eGPIO_pinLevel tx_low_1350us;
    eGPIO_pinLevel rx_restore;
    eGPIO_pinLevel tx_restore;

    if (verbose)
    {
        rt_kprintf("mks_can_pins: temporarily switch pin38/40 to GPIO, then restore CAN1_M1\n");
    }
    HAL_PINCTRL_SetIOMUX(GPIO_BANK4,
                         GPIO_PIN_B2 | GPIO_PIN_B3,
                         PIN_CONFIG_MUX_FUNC0);
    HAL_GPIO_SetPinDirection(GPIO4, GPIO_PIN_B2, GPIO_IN);
    HAL_GPIO_SetPinDirection(GPIO4, GPIO_PIN_B3, GPIO_OUT);

    HAL_GPIO_SetPinLevel(GPIO4, GPIO_PIN_B3, GPIO_HIGH);
    rt_thread_mdelay(2);
    rx_high = HAL_GPIO_GetPinLevel(GPIO4, GPIO_PIN_B2);
    tx_high = HAL_GPIO_GetPinLevel(GPIO4, GPIO_PIN_B3);

    HAL_GPIO_SetPinLevel(GPIO4, GPIO_PIN_B3, GPIO_LOW);
    HAL_DelayUs(50);
    rx_low_50us = HAL_GPIO_GetPinLevel(GPIO4, GPIO_PIN_B2);
    tx_low_50us = HAL_GPIO_GetPinLevel(GPIO4, GPIO_PIN_B3);
    HAL_DelayUs(300);
    rx_low_350us = HAL_GPIO_GetPinLevel(GPIO4, GPIO_PIN_B2);
    tx_low_350us = HAL_GPIO_GetPinLevel(GPIO4, GPIO_PIN_B3);
    HAL_DelayUs(1000);
    rx_low_1350us = HAL_GPIO_GetPinLevel(GPIO4, GPIO_PIN_B2);
    tx_low_1350us = HAL_GPIO_GetPinLevel(GPIO4, GPIO_PIN_B3);

    HAL_GPIO_SetPinLevel(GPIO4, GPIO_PIN_B3, GPIO_HIGH);
    rt_thread_mdelay(2);
    rx_restore = HAL_GPIO_GetPinLevel(GPIO4, GPIO_PIN_B2);
    tx_restore = HAL_GPIO_GetPinLevel(GPIO4, GPIO_PIN_B3);

    if (verbose)
    {
        rt_kprintf("mks can pins tx-high: pin38 RX GPIO4_B2=%u pin40 TX GPIO4_B3=%u\n",
                   (unsigned)rx_high,
                   (unsigned)tx_high);
        rt_kprintf("mks can pins tx-low-50us: pin38 RX GPIO4_B2=%u pin40 TX GPIO4_B3=%u\n",
                   (unsigned)rx_low_50us,
                   (unsigned)tx_low_50us);
        rt_kprintf("mks can pins tx-low-350us: pin38 RX GPIO4_B2=%u pin40 TX GPIO4_B3=%u\n",
                   (unsigned)rx_low_350us,
                   (unsigned)tx_low_350us);
        rt_kprintf("mks can pins tx-low-1350us: pin38 RX GPIO4_B2=%u pin40 TX GPIO4_B3=%u\n",
                   (unsigned)rx_low_1350us,
                   (unsigned)tx_low_1350us);
        rt_kprintf("mks can pins tx-high-restore: pin38 RX GPIO4_B2=%u pin40 TX GPIO4_B3=%u\n",
                   (unsigned)rx_restore,
                   (unsigned)tx_restore);
    }

    can1_m1_iomux_config();
    rtpa_mks_servo_can_init(RTPA_MKS_DEFAULT_BITRATE);
    if (verbose)
    {
        rt_kprintf("mks_can_pins: restored CAN1_M1 on pin38 RX / pin40 TX\n");
    }
}

static int mks_can_pins(int argc, char **argv)
{
    (void)argc;
    (void)argv;

    mks_can_pins_cycle(RT_TRUE);
    return 0;
}
MSH_CMD_EXPORT(mks_can_pins, GPIO sanity test for CAN1 pin38 RX and pin40 TX);

static int mks_sniff500(int argc, char **argv)
{
    int ret;

    (void)argc;
    (void)argv;
    ret = rtpa_mks_servo_can_sniff(RTPA_MKS_DEFAULT_BITRATE, 1000U, 64U);
    rt_kprintf("mks_sniff500 ret=%d\n", ret);
    return 0;
}
MSH_CMD_EXPORT(mks_sniff500, sniff raw CAN frames at 500 kbit/s);

static int mks_read0(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    rtpa_stepper_lock();
    rtpa_stepper_read_pos_locked(0U, 0U);
    rtpa_stepper_unlock();
    rtpa_stepper_dump();
    return 0;
}
MSH_CMD_EXPORT(mks_read0, read MKS node1 position);

static int mks_read1(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    rtpa_stepper_lock();
    rtpa_stepper_read_pos_locked(1U, 0U);
    rtpa_stepper_unlock();
    rtpa_stepper_dump();
    return 0;
}
MSH_CMD_EXPORT(mks_read1, read MKS node2 position);
#endif
