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
#include "rtpa_motion.h"
#include "rtpa_shm.h"
#include "rtpa_stepper.h"

#define RTPA_MKS_MOVE_POLL_MS       200U
#define RTPA_MKS_MOVE_TIMEOUT_MS    30000U
#define RTPA_MKS_MOVE_RESEND_LIMIT  3U
#define RTPA_MKS_MOVE_PROGRESS_MIN_DELTA_COUNTS 1LL
#define RTPA_MKS_LINEAR_NO_PROGRESS_MIN_DELTA_COUNTS 64LL
#define RTPA_MKS_TURNTABLE_PULSE_RPM_MAX 300U
#define RTPA_MKS_TURNTABLE_PULSE_WAIT_MARGIN_MS 1000U
#define RTPA_MKS_TURNTABLE_PULSE_WAIT_MIN_MS 1000U
#define RTPA_MKS_TURNTABLE_MOVE_ASSUME_MIN_MS 1000U
#define RTPA_MKS_TURNTABLE_MOVE_ASSUME_MARGIN_MS 1000U
#define RTPA_MKS_DEMO_HOME_WAIT_MS  15000U
#define RTPA_MKS_FEEDBACK_FAIL_LIMIT 3U
#define RTPA_MKS_LINEAR_FEEDBACK_FAIL_LIMIT 20U
#define RTPA_MKS_LINEAR_PREFLIGHT_RETRY_LIMIT 3U
#define RTPA_MKS_LINEAR_PREFLIGHT_RETRY_MS 50U
#define RTPA_MKS_HOME_CURRENT_MA    2000U
#define RTPA_MKS_LINEAR_HOME_DIR    1U
#define RTPA_MKS_LINEAR_HOME_SPEED_RPM 150U
#define RTPA_MKS_LINEAR_HOME_CURRENT_MA 800U
#define RTPA_MKS_LINEAR_HOME_RETRACE_COUNTS 512LL
#define RTPA_MKS_LINEAR_HOME_TIMEOUT_MS 60000U
#define RTPA_MKS_LINEAR_HOME_ASSUME_DONE_MS 30000U
#define RTPA_MKS_LINEAR_HOME_WAIT_MIN_MS 1000U
#define RTPA_MKS_LINEAR_HOME_WAIT_MARGIN_MS 1000U
#define RTPA_MKS_LINEAR_HOME_PRELIFT_UM 10000
#define RTPA_MKS_LINEAR_HOME_PRELIFT_ZERO_SETTLE_MS 500U
#define RTPA_MKS_LINEAR_HOME_PRELIFT_RETRY_MS 2000U
#define RTPA_MKS_LINEAR_HOME_PRELIFT_TIMEOUT_MS 5000U
#define RTPA_MKS_LINEAR_HOME_PRELIFT_POLL_MS 100U
#define RTPA_MKS_HOME_PARAM_APPLY_DELAY_MS 3000U
#define RTPA_MKS_HOME_LIMIT_APPLY_DELAY_MS 3000U
#define RTPA_MKS_HOME_FALLBACK_POLL_MS 50U
#define RTPA_MKS_HOME_FALLBACK_MIN_DELTA_COUNTS 4LL
#define RTPA_MKS_HOME_STATUS_POLL_MS 1000U
#define RTPA_MKS_HOME_POSITION_MIN_MS 1000U
#define RTPA_MKS_HOME_STATUS_CONFIRM_ATTEMPTS 5U
#define RTPA_MKS_HOME_STATUS_CONFIRM_RETRY_MS 400U
#define RTPA_MKS_HOME_POSITION_TOLERANCE_COUNTS 64LL
#define RTPA_MKS_HOME_POSITION_STABLE_POLLS 3U
#define RTPA_MKS_HOME_POSITION_CONFIRM_MAX_ATTEMPTS 20U
#define RTPA_MKS_HOME_POSITION_CONFIRM_POLL_MS 100U
#define RTPA_MKS_LINEAR_HOME_ENDPOINT_MAX_UM 5000LL
#define RTPA_MKS_TURNTABLE_COMMAND_DIR_SIGN  1
#define RTPA_MKS_TURNTABLE_FEEDBACK_DIR_SIGN 1
/* Positive F4/F5 and 31H coordinates raise the installed rail. */
#define RTPA_MKS_LINEAR_COMMAND_DIR_SIGN  1
#define RTPA_MKS_LINEAR_FEEDBACK_DIR_SIGN 1
#define RTPA_MKS_LINEAR_LIMIT_MIN_UM 0LL
#define RTPA_MKS_LINEAR_LIMIT_MAX_UM 399000LL
#define RTPA_MKS_LINEAR_LIMIT_TOLERANCE_COUNTS 64LL
#define RTPA_MKS_LINEAR_ZERO_SNAP_COUNTS RTPA_MKS_LINEAR_LIMIT_TOLERANCE_COUNTS
#define RTPA_MKS_AUTO_HOME_DELAY_MS 3000U
#define RTPA_MKS_AUTO_HOME_RETRY_COUNT 8U
#define RTPA_MKS_AUTO_HOME_RETRY_MS 1500U
#define RTPA_MKS_AUTO_HOME_ON_BOOT RT_FALSE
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
#define RTPA_MKS_TURNTABLE_TARGET_TOLERANCE_MDEG 300
#define RTPA_MKS_LINEAR_TARGET_TOLERANCE_UM 100
#define RTPA_MKS_TURNTABLE_TARGET_TOLERANCE_COUNTS \
    (((rt_int64_t)RTPA_MKS_TURNTABLE_TARGET_TOLERANCE_MDEG * \
      (rt_int64_t)RTPA_MKS_TURNTABLE_COUNTS_PER_DEGREE) / 1000LL)
#define RTPA_MKS_LINEAR_TARGET_TOLERANCE_COUNTS \
    (((rt_int64_t)RTPA_MKS_LINEAR_TARGET_TOLERANCE_UM * \
      (rt_int64_t)RTPA_MKS_ENCODER_COUNTS_PER_REV) / \
     (rt_int64_t)RTPA_MKS_LINEAR_UM_PER_REV)
#define RTPA_MKS_DUAL_LINEAR_TARGET_TOLERANCE_COUNTS RTPA_MKS_LINEAR_TARGET_TOLERANCE_COUNTS
#define RTPA_MKS_DUAL_TURN_TARGET_TOLERANCE_COUNTS RTPA_MKS_TURNTABLE_TARGET_TOLERANCE_COUNTS
#define RTPA_MKS_TURNTABLE_FULL_TURN_COUNTS \
    (360LL * (rt_int64_t)RTPA_MKS_TURNTABLE_COUNTS_PER_DEGREE)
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
#define RTPA_MKS_HOME_REARM_SETTLE_MS 50U
#define RTPA_MKS_LINEAR_MOVE_ASSUME_MIN_MS 800U
#define RTPA_MKS_LINEAR_MOVE_ASSUME_MARGIN_MS 1500U
#define RTPA_MKS_LINEAR_FEEDBACK_RETRY_MS 1000U
#define RTPA_MKS_LINEAR_NO_PROGRESS_FAIL_MS 2000U
#define RTPA_MKS_LINEAR_SAFE_RECOVER_ERROR_LIMIT \
    (((rt_int64_t)RTPA_MKS_LINEAR_TARGET_TOLERANCE_UM * \
      (rt_int64_t)RTPA_MKS_POSITION_ERROR_COUNTS_PER_REV) / \
     (rt_int64_t)RTPA_MKS_LINEAR_UM_PER_REV)
#define RTPA_MKS_RUN_STATUS_STOPPED 1U
#define RTPA_MKS_RUN_STATUS_HOMING  5U
#define RTPA_MKS_LINEAR_DIAG_MAX_UM 5000
#define RTPA_MKS_LINEAR_DIAG_SETTLE_MS 1200U
#define RTPA_MKS_LINEAR_F5_FORBIDDEN_CHECKSUM_1 0x88U
#define RTPA_MKS_LINEAR_F5_FORBIDDEN_CHECKSUM_2 0xCFU
#define RTPA_MKS_LINEAR_F5_FORBIDDEN_CHECKSUM_3 0xA0U
#define RTPA_MKS_LINEAR_F5_FORBIDDEN_CHECKSUM_4 0xF3U
#define RTPA_MKS_MOVE_ABS_CMD       0xF5U
#define RTPA_MKS_SAFE_HEIGHT_UM      20000
#define RTPA_MKS_SAFE_TILT_MIN_MDEG  0
#define RTPA_MKS_SAFE_TILT_EPS_MDEG  5000
#define RTPA_MKS_SAFE_PAN_LIMIT_MDEG 30000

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
    rt_bool_t recovering;
    rt_uint32_t recovery_generation;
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
    rt_int64_t home_start_position_counts;
    rt_bool_t home_start_zero_valid;
    rt_bool_t home_has_position;
    rt_bool_t home_has_motion_dir;
    rt_int32_t home_motion_dir;
    rt_int64_t home_last_position_counts;
    rt_uint32_t home_near_zero_count;
    rt_bool_t pulse_blind_move;
    rt_tick_t pulse_blind_done_tick;
    rt_uint32_t pulse_blind_wait_ms;
    rt_bool_t turntable_blind_move;
    rt_tick_t turntable_blind_done_tick;
    rt_uint32_t turntable_blind_wait_ms;
    rt_bool_t linear_blind_move;
    rt_tick_t linear_blind_done_tick;
    rt_uint32_t linear_blind_wait_ms;
    rt_tick_t linear_no_progress_check_tick;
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
static rt_bool_t rtpa_stepper_target_mismatch_locked(rt_uint32_t motor_id,
                                                     rt_int64_t *delta_out);
static void rtpa_stepper_mark_target_mismatch_locked(rt_uint32_t motor_id,
                                                     const char *reason,
                                                     rt_int64_t delta);
static rt_uint32_t rtpa_stepper_merge_result(rt_uint32_t current, rt_uint32_t next);
static rt_int64_t rtpa_stepper_motor_to_logical_counts(rt_uint32_t motor_id,
                                                       rt_int64_t counts);
static rt_int64_t rtpa_stepper_logical_to_motor_counts(rt_uint32_t motor_id,
                                                       rt_int64_t counts);
static rt_bool_t rtpa_stepper_sanitize_linear_f5_target_locked(
    rt_uint32_t motor_id,
    rt_bool_t dispatch_absolute,
    rt_uint32_t speed_rpm,
    rt_int64_t *logical_target,
    rt_int64_t *dispatch_counts);
static rt_uint32_t rtpa_stepper_hw_init_locked(rt_uint32_t bitrate);
static void rtpa_stepper_fail_motion_locked(rt_uint32_t motor_id, rt_uint32_t error);
static void rtpa_stepper_cancel_recovery_locked(rt_uint32_t motor_id);
static rt_bool_t rtpa_stepper_recovery_busy_locked(rt_uint32_t motor_id);
static void rtpa_stepper_clear_home_fallback_locked(struct rtpa_stepper_motor *motor);
static void rtpa_stepper_clear_move_resend_locked(struct rtpa_stepper_motor *motor);
static rt_bool_t rtpa_stepper_retry_absolute_move_locked(rt_uint32_t motor_id,
                                                        rt_tick_t now);
static void rtpa_stepper_finish_move_locked(rt_uint32_t motor_id);
static void rtpa_stepper_finish_home_locked(rt_uint32_t motor_id);
static rt_bool_t rtpa_stepper_position_probe_fallback_locked(rt_uint32_t motor_id,
                                                            const char *reason);
static rt_bool_t rtpa_stepper_reboot_driver_locked(rt_uint32_t motor_id, const char *reason);
static rt_bool_t rtpa_stepper_probe_axis_online_locked(rt_uint32_t motor_id,
                                                       const char *reason);
static rt_bool_t rtpa_stepper_confirm_linear_home_position_locked(rt_uint32_t motor_id);
static rt_bool_t rtpa_stepper_complete_linear_home_locked(rt_uint32_t motor_id);
static rt_uint32_t rtpa_stepper_clear_driver_error_locked(rt_uint32_t motor_id);
static rt_bool_t rtpa_stepper_recover_driver_locked(rt_uint32_t motor_id, const char *reason);
static rt_uint32_t rtpa_stepper_home_locked(const struct rtpa_stepper_cmd *cmd);
static rt_uint32_t rtpa_stepper_process_cmd_locked(const struct rtpa_stepper_cmd *cmd);
static void rtpa_stepper_watchdog_axis_locked(rt_uint32_t motor_id, rt_tick_t now);
static void rtpa_stepper_clamp_linear_target_near_limit_locked(rt_int64_t *target);
static rt_uint32_t rtpa_stepper_low_height_gimbal_guard_locked(rt_uint32_t motor_id,
                                                              rt_int64_t target_counts,
                                                              const char *reason);
static rt_bool_t rtpa_stepper_linear_driver_stopped_locked(rt_uint32_t motor_id,
                                                           const char *reason);
static rt_uint32_t rtpa_stepper_linear_blind_wait_ms(rt_int64_t delta_counts,
                                                     rt_uint32_t speed_rpm,
                                                     rt_uint32_t timeout_ms);
static rt_uint32_t rtpa_stepper_linear_home_wait_ms(rt_int64_t home_start_position_counts,
                                                    rt_bool_t home_start_zero_valid);
static rt_bool_t rtpa_stepper_linear_home_prelift_locked(rt_uint32_t motor_id);
static rt_uint32_t rtpa_stepper_turntable_blind_wait_ms(rt_int64_t delta_counts,
                                                        rt_uint32_t speed_rpm,
                                                        rt_uint32_t timeout_ms);
static void rtpa_stepper_status_write(rt_uint32_t motor_id);
static void rtpa_stepper_print_i64_hex(const char *name, rt_int64_t value);
static void rtpa_stepper_print_i32_line_value(const char *name, rt_int32_t value);
rt_int32_t rtpa_mks_linear_counts_to_um(rt_int64_t counts);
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

static void rtpa_stepper_cancel_recovery_locked(rt_uint32_t motor_id)
{
    struct rtpa_stepper_motor *motor;

    if (motor_id >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return;
    }

    motor = &g_motors[motor_id];
    if (motor->recovering)
    {
        motor->recovery_generation++;
        motor->zero_valid = RT_FALSE;
        motor->initialized = RT_FALSE;
    }
}

static rt_bool_t rtpa_stepper_recovery_busy_locked(rt_uint32_t motor_id)
{
    if (motor_id >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return RT_TRUE;
    }

    return g_motors[motor_id].recovering;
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
    return (motor_id == RTPA_STEPPER_MOTOR_TURNTABLE) ?
           RTPA_MKS_TURNTABLE_TARGET_TOLERANCE_COUNTS :
           RTPA_MKS_LINEAR_TARGET_TOLERANCE_COUNTS;
}

static rt_bool_t rtpa_stepper_linear_feedback_in_range(rt_int64_t logical_counts)
{
    rt_int64_t min_counts =
        rtpa_mks_linear_um_to_counts((rt_int32_t)RTPA_MKS_LINEAR_LIMIT_MIN_UM) -
        RTPA_MKS_LINEAR_LIMIT_TOLERANCE_COUNTS;
    rt_int64_t max_counts =
        rtpa_mks_linear_um_to_counts((rt_int32_t)RTPA_MKS_LINEAR_LIMIT_MAX_UM) +
        RTPA_MKS_LINEAR_LIMIT_TOLERANCE_COUNTS;

    return ((logical_counts >= min_counts) && (logical_counts <= max_counts)) ?
           RT_TRUE : RT_FALSE;
}

static rt_bool_t rtpa_stepper_linear_feedback_guard_locked(rt_uint32_t motor_id,
                                                          rt_int64_t logical_counts,
                                                          const char *reason)
{
    struct rtpa_stepper_motor *motor;

    if (motor_id != RTPA_STEPPER_MOTOR_LINEAR)
    {
        return RT_TRUE;
    }

    if (rtpa_stepper_linear_feedback_in_range(logical_counts))
    {
        return RT_TRUE;
    }

    motor = &g_motors[motor_id];
    rt_kprintf("mks%u reject out-of-range linear feedback reason=%s",
               (unsigned)motor_id,
               (reason != RT_NULL) ? reason : "unknown");
    rtpa_stepper_print_i64_hex("feedback", logical_counts);
    rtpa_stepper_print_i64_hex("actual", motor->actual_position_counts);
    rtpa_stepper_print_i64_hex("target", motor->target_position_counts);
    rt_kprintf(", keep software position\n");
    return RT_FALSE;
}

static rt_bool_t rtpa_stepper_is_in_position(rt_uint32_t motor_id)
{
    struct rtpa_stepper_motor *motor = &g_motors[motor_id];
    rt_int64_t delta;

    if (!motor->zero_valid || motor->homing || motor->moving ||
        (motor->last_result != RTPA_STEPPER_RESULT_OK))
    {
        return RT_FALSE;
    }

    delta = rtpa_stepper_abs_i64(motor->target_position_counts - motor->actual_position_counts);
    return (delta <= rtpa_stepper_position_tolerance(motor_id)) ? RT_TRUE : RT_FALSE;
}

static rt_int32_t rtpa_stepper_linear_error_counts_to_um(rt_int32_t error_counts)
{
    return (rt_int32_t)(((rt_int64_t)error_counts *
                         (rt_int64_t)RTPA_MKS_LINEAR_UM_PER_REV) /
                        (rt_int64_t)RTPA_MKS_POSITION_ERROR_COUNTS_PER_REV);
}

static rt_bool_t rtpa_stepper_target_mismatch_locked(rt_uint32_t motor_id,
                                                     rt_int64_t *delta_out)
{
    struct rtpa_stepper_motor *motor;
    rt_int64_t delta;

    if (delta_out != RT_NULL)
    {
        *delta_out = 0;
    }
    if (motor_id >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return RT_FALSE;
    }

    motor = &g_motors[motor_id];
    if (!motor->zero_valid || motor->moving || motor->homing)
    {
        return RT_FALSE;
    }

    delta = rtpa_stepper_abs_i64(motor->target_position_counts -
                                 motor->actual_position_counts);
    if (delta_out != RT_NULL)
    {
        *delta_out = delta;
    }

    return (delta > rtpa_stepper_position_tolerance(motor_id)) ? RT_TRUE : RT_FALSE;
}

static void rtpa_stepper_mark_target_mismatch_locked(rt_uint32_t motor_id,
                                                     const char *reason,
                                                     rt_int64_t delta)
{
    struct rtpa_stepper_motor *motor;

    if (motor_id >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return;
    }

    motor = &g_motors[motor_id];
    if ((motor->last_result == RTPA_STEPPER_RESULT_HW_ERROR) &&
        (motor->last_error == RTPA_STEPPER_RESULT_HW_ERROR))
    {
        return;
    }

    motor->last_result = RTPA_STEPPER_RESULT_HW_ERROR;
    motor->last_error = RTPA_STEPPER_RESULT_HW_ERROR;
    rt_kprintf("mks%u preserve target mismatch reason=%s",
               (unsigned)motor_id,
               (reason != RT_NULL) ? reason : "unknown");
    rtpa_stepper_print_i64_hex("delta", delta);
    rtpa_stepper_print_i64_hex("actual", motor->actual_position_counts);
    rtpa_stepper_print_i64_hex("target", motor->target_position_counts);
    rt_kprintf("\n");
}

static rt_uint32_t rtpa_stepper_status_result_locked(const struct rtpa_stepper_motor *motor)
{
    if ((motor != RT_NULL) &&
        motor->moving &&
        (motor->last_result == RTPA_STEPPER_RESULT_OK))
    {
        return RTPA_STEPPER_RESULT_BUSY;
    }

    return (motor != RT_NULL) ? motor->last_result : RTPA_STEPPER_RESULT_HW_ERROR;
}

static rt_uint32_t rtpa_stepper_status_error_locked(const struct rtpa_stepper_motor *motor)
{
    if ((motor != RT_NULL) &&
        motor->moving &&
        (motor->last_result == RTPA_STEPPER_RESULT_OK))
    {
        return 0U;
    }

    return (motor != RT_NULL) ? motor->last_error : RTPA_STEPPER_RESULT_HW_ERROR;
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

    ret = rtpa_mks_servo_can_stop(&motor->cfg);
    if (ret != RT_EOK)
    {
        motor->can_error_count++;
        motor->initialized = RT_FALSE;
        (void)rtpa_mks_servo_can_reset(motor->cfg.can_bitrate);
    }
    motor->moving = RT_FALSE;
    motor->homing = RT_FALSE;
    motor->pulse_blind_move = RT_FALSE;
    motor->pulse_blind_wait_ms = 0U;
    motor->turntable_blind_move = RT_FALSE;
    motor->turntable_blind_wait_ms = 0U;
    motor->linear_blind_move = RT_FALSE;
    motor->linear_blind_wait_ms = 0U;
    motor->linear_no_progress_check_tick = 0U;
    rtpa_stepper_clear_home_fallback_locked(motor);
    rtpa_stepper_clear_move_resend_locked(motor);
    if (was_homing)
    {
        motor->initialized = RT_FALSE;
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
    motor->turntable_blind_move = RT_FALSE;
    motor->turntable_blind_wait_ms = 0U;
    motor->linear_blind_move = RT_FALSE;
    motor->linear_blind_wait_ms = 0U;
    motor->linear_no_progress_check_tick = 0U;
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

static rt_uint32_t rtpa_stepper_linear_motion_preflight_locked(
    rt_uint32_t motor_id,
    const char *reason)
{
    struct rtpa_stepper_motor *motor;
    rt_uint8_t run_status = 0U;
    rt_int32_t error_counts = 0;
    rt_int64_t error_magnitude = 0;
    rt_uint32_t attempt;
    int run_ret = -RT_ERROR;
    int error_ret = -RT_ERROR;

    if (motor_id != RTPA_STEPPER_MOTOR_LINEAR)
    {
        return RTPA_STEPPER_RESULT_OK;
    }

    motor = &g_motors[motor_id];
    for (attempt = 0U;
         attempt < RTPA_MKS_LINEAR_PREFLIGHT_RETRY_LIMIT;
         attempt++)
    {
        run_status = 0U;
        error_counts = 0;
        run_ret = rtpa_mks_servo_can_read_run_status(&motor->cfg, &run_status);
        error_ret = rtpa_mks_servo_can_read_position_error(&motor->cfg, &error_counts);
        error_magnitude = (error_counts < 0) ? -(rt_int64_t)error_counts :
                                              (rt_int64_t)error_counts;

        if ((run_ret == RT_EOK) &&
            (run_status != RTPA_MKS_RUN_STATUS_STOPPED))
        {
            break;
        }
        if ((error_ret == RT_EOK) &&
            (error_magnitude >
             (rt_int64_t)RTPA_MKS_LINEAR_SAFE_RECOVER_ERROR_LIMIT))
        {
            break;
        }
        if ((run_ret == RT_EOK) && (error_ret == RT_EOK))
        {
            return RTPA_STEPPER_RESULT_OK;
        }

        if ((attempt + 1U) < RTPA_MKS_LINEAR_PREFLIGHT_RETRY_LIMIT)
        {
            rt_kprintf("mks1 motion preflight transient read failure reason=%s attempt=%u/%u run_ret=%d error_ret=%d; reopen CAN and retry\n",
                       (reason != RT_NULL) ? reason : "unknown",
                       (unsigned)(attempt + 1U),
                       (unsigned)RTPA_MKS_LINEAR_PREFLIGHT_RETRY_LIMIT,
                       run_ret,
                       error_ret);
            (void)rtpa_mks_servo_can_reset(motor->cfg.can_bitrate);
            rt_thread_mdelay(RTPA_MKS_LINEAR_PREFLIGHT_RETRY_MS);
        }
    }

    if ((run_ret != RT_EOK) ||
        (run_status != RTPA_MKS_RUN_STATUS_STOPPED) ||
        (error_ret != RT_EOK) ||
        (error_magnitude >
         (rt_int64_t)RTPA_MKS_LINEAR_SAFE_RECOVER_ERROR_LIMIT))
    {
        rt_kprintf("mks1 motion preflight rejected reason=%s run_ret=%d run=%u error_ret=%d",
                   (reason != RT_NULL) ? reason : "unknown",
                   run_ret,
                   (unsigned)run_status,
                   error_ret);
        rtpa_stepper_print_i32_line_value("error_raw", error_counts);
        rt_kprintf(" limit=%u\n",
                   (unsigned)RTPA_MKS_LINEAR_SAFE_RECOVER_ERROR_LIMIT);

        if ((run_ret != RT_EOK) || (error_ret != RT_EOK))
        {
            motor->can_error_count++;
        }
        if (run_ret == RT_EOK)
        {
            motor->moving = (run_status != RTPA_MKS_RUN_STATUS_STOPPED);
            motor->homing = (run_status == RTPA_MKS_RUN_STATUS_HOMING);
            motor->enabled = motor->moving;
        }
        motor->initialized = RT_FALSE;
        motor->zero_valid = RT_FALSE;
        motor->last_result = RTPA_STEPPER_RESULT_HW_ERROR;
        motor->last_error = RTPA_STEPPER_RESULT_HW_ERROR;
        rtpa_stepper_status_write(motor_id);
        return RTPA_STEPPER_RESULT_HW_ERROR;
    }

    return RTPA_STEPPER_RESULT_OK;
}

static int rtpa_stepper_enable_checked_locked(rt_uint32_t motor_id,
                                              const char *reason)
{
    struct rtpa_stepper_motor *motor;

    if (motor_id >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return -RT_EINVAL;
    }
    if (rtpa_stepper_linear_motion_preflight_locked(motor_id, reason) !=
        RTPA_STEPPER_RESULT_OK)
    {
        return -RT_ERROR;
    }

    motor = &g_motors[motor_id];
    return rtpa_mks_servo_can_enable(&motor->cfg, RT_TRUE);
}

static rt_bool_t rtpa_stepper_retry_absolute_move_locked(rt_uint32_t motor_id,
                                                        rt_tick_t now)
{
    struct rtpa_stepper_motor *motor;
    rt_uint32_t wait_ms;
    rt_uint32_t safety_result;
    rt_uint8_t mks_status = 0U;
    rt_int64_t retry_counts;
    rt_int64_t min_retry_counts;
    rt_int64_t max_retry_counts;
    int ret;

    if (motor_id >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return RT_FALSE;
    }

    motor = &g_motors[motor_id];
    if (!motor->moving || motor->homing ||
        !motor->move_dispatch_absolute ||
        motor->move_dispatch_pulse_rel ||
        (motor->move_resend_count >= RTPA_MKS_MOVE_RESEND_LIMIT))
    {
        return RT_FALSE;
    }

    if (motor_id == RTPA_STEPPER_MOTOR_LINEAR)
    {
        if (rtpa_stepper_linear_motion_preflight_locked(
                motor_id,
                "absolute-retry") != RTPA_STEPPER_RESULT_OK)
        {
            rtpa_stepper_fail_motion_locked(motor_id,
                                            RTPA_STEPPER_RESULT_HW_ERROR);
            rtpa_stepper_status_write(motor_id);
            return RT_TRUE;
        }
        safety_result = rtpa_stepper_low_height_gimbal_guard_locked(
            motor_id,
            motor->target_position_counts,
            "absolute-retry");
        if (safety_result != RTPA_STEPPER_RESULT_OK)
        {
            rt_kprintf("mks%u absolute retry blocked by current safety envelope result=%u\n",
                       (unsigned)motor_id,
                       (unsigned)safety_result);
            rtpa_stepper_fail_motion_locked(motor_id, safety_result);
            rtpa_stepper_status_write(motor_id);
            return RT_TRUE;
        }
    }

    motor->move_resend_count++;
    retry_counts = motor->move_dispatch_counts;
    if (motor_id == RTPA_STEPPER_MOTOR_TURNTABLE)
    {
        if (motor->move_resend_count == 1U)
        {
            retry_counts += 1LL;
        }
        else if (motor->move_resend_count == 2U)
        {
            retry_counts -= 1LL;
        }
        else
        {
            retry_counts += 2LL;
        }

        if (retry_counts > 0x7FFFFFLL)
        {
            retry_counts = motor->move_dispatch_counts - 1LL;
        }
        else if (retry_counts < -0x800000LL)
        {
            retry_counts = motor->move_dispatch_counts + 1LL;
        }
    }
    else if (motor_id == RTPA_STEPPER_MOTOR_LINEAR)
    {
        if (motor->move_resend_count == 1U)
        {
            retry_counts += 1LL;
        }
        else if (motor->move_resend_count == 2U)
        {
            retry_counts -= 1LL;
        }
        else
        {
            retry_counts += 2LL;
        }

        min_retry_counts = rtpa_stepper_logical_to_motor_counts(
            motor_id,
            rtpa_mks_linear_um_to_counts((rt_int32_t)RTPA_MKS_LINEAR_LIMIT_MIN_UM));
        max_retry_counts = rtpa_stepper_logical_to_motor_counts(
            motor_id,
            rtpa_mks_linear_um_to_counts((rt_int32_t)RTPA_MKS_LINEAR_LIMIT_MAX_UM));
        if (min_retry_counts > max_retry_counts)
        {
            rt_int64_t swap = min_retry_counts;

            min_retry_counts = max_retry_counts;
            max_retry_counts = swap;
        }
        if (retry_counts > max_retry_counts)
        {
            retry_counts = motor->move_dispatch_counts - 1LL;
        }
        else if (retry_counts < min_retry_counts)
        {
            retry_counts = motor->move_dispatch_counts + 1LL;
        }
    }
    ret = RT_EOK;
    if (motor_id == RTPA_STEPPER_MOTOR_LINEAR)
    {
        ret = rtpa_stepper_enable_checked_locked(motor_id, "absolute-retry-enable");
        if (ret == RT_EOK)
        {
            motor->enabled = RT_TRUE;
            ret = rtpa_mks_servo_can_set_work_mode(&motor->cfg,
                                                   RTPA_MKS_WORK_MODE_SR_VFOC);
        }
        if (ret == RT_EOK)
        {
            (void)rtpa_mks_servo_can_set_sync_enabled(&motor->cfg, RT_FALSE);
        }
    }
    if (ret == RT_EOK)
    {
        ret = rtpa_mks_servo_can_move_start(&motor->cfg,
                                            RT_TRUE,
                                            retry_counts,
                                            motor->move_dispatch_speed_rpm,
                                            &mks_status);
    }

    if (ret != RT_EOK)
    {
        motor->can_error_count++;
        motor->last_result = RTPA_STEPPER_RESULT_HW_ERROR;
        motor->last_error = (rt_uint32_t)(-ret);
        rt_kprintf("mks%u absolute resend failed ret=%d retry=%u can_err=%u\n",
                   (unsigned)motor_id,
                   ret,
                   (unsigned)motor->move_resend_count,
                   (unsigned)motor->can_error_count);
        rtpa_stepper_status_write(motor_id);
        return RT_FALSE;
    }

    motor->initialized = RT_TRUE;
    motor->enabled = RT_TRUE;
    motor->mks_status = mks_status;
    motor->last_result = RTPA_STEPPER_RESULT_OK;
    motor->last_error = RTPA_STEPPER_RESULT_OK;
    motor->feedback_fail_count = 0U;
    motor->move_last_feedback_counts = motor->actual_position_counts;

    if (motor_id == RTPA_STEPPER_MOTOR_TURNTABLE)
    {
        wait_ms = rtpa_stepper_turntable_blind_wait_ms(
            motor->target_position_counts - motor->actual_position_counts,
            motor->move_dispatch_speed_rpm,
            RTPA_MKS_MOVE_TIMEOUT_MS);
        motor->turntable_blind_wait_ms = wait_ms;
        motor->turntable_blind_done_tick =
            now + rt_tick_from_millisecond((rt_int32_t)wait_ms);
        motor->turntable_blind_move = RT_TRUE;
        motor->next_feedback_tick = motor->turntable_blind_done_tick;
    }
    else
    {
        wait_ms = rtpa_stepper_linear_blind_wait_ms(
            motor->target_position_counts - motor->actual_position_counts,
            motor->move_dispatch_speed_rpm,
            RTPA_MKS_MOVE_TIMEOUT_MS);
        motor->linear_blind_wait_ms = wait_ms;
        motor->linear_blind_done_tick =
            now + rt_tick_from_millisecond((rt_int32_t)wait_ms);
        motor->linear_blind_move = RT_TRUE;
        motor->next_feedback_tick = motor->linear_blind_done_tick;
        motor->linear_no_progress_check_tick =
            now + rt_tick_from_millisecond(
                (rt_int32_t)RTPA_MKS_LINEAR_NO_PROGRESS_FAIL_MS);
    }

    rt_kprintf("mks%u feedback unchanged; resend absolute move retry=%u",
               (unsigned)motor_id,
               (unsigned)motor->move_resend_count);
    rtpa_stepper_print_i64_hex("actual", motor->actual_position_counts);
    rtpa_stepper_print_i64_hex("target", motor->target_position_counts);
    rtpa_stepper_print_i64_hex("wire_target", retry_counts);
    rt_kprintf("\n");
    rtpa_stepper_status_write(motor_id);
    return RT_TRUE;
}

static void rtpa_stepper_finish_move_locked(rt_uint32_t motor_id)
{
    struct rtpa_stepper_motor *motor = &g_motors[motor_id];

    motor->moving = RT_FALSE;
    motor->homing = RT_FALSE;
    motor->pulse_blind_move = RT_FALSE;
    motor->pulse_blind_wait_ms = 0U;
    motor->turntable_blind_move = RT_FALSE;
    motor->turntable_blind_wait_ms = 0U;
    motor->linear_blind_move = RT_FALSE;
    motor->linear_blind_wait_ms = 0U;
    motor->linear_no_progress_check_tick = 0U;
    rtpa_stepper_clear_home_fallback_locked(motor);
    rtpa_stepper_clear_move_resend_locked(motor);
    motor->enabled = RT_TRUE;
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
    motor->turntable_blind_move = RT_FALSE;
    motor->turntable_blind_wait_ms = 0U;
    motor->linear_blind_move = RT_FALSE;
    motor->linear_blind_wait_ms = 0U;
    motor->linear_no_progress_check_tick = 0U;
    rtpa_stepper_clear_home_fallback_locked(motor);
    rtpa_stepper_clear_move_resend_locked(motor);
    motor->initialized = RT_TRUE;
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
    rt_int64_t mismatch_delta = 0;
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
        rt_int64_t logical_counts =
            rtpa_stepper_motor_to_logical_counts(motor_id, feedback.actual_position_counts);
        if (!rtpa_stepper_linear_feedback_guard_locked(motor_id,
                                                       logical_counts,
                                                       reason))
        {
            motor->mks_status = feedback.mks_status;
            motor->can_error_count = feedback.can_error_count;
            motor->stall_status = 0U;
            if (rtpa_stepper_target_mismatch_locked(motor_id, &mismatch_delta))
            {
                rtpa_stepper_mark_target_mismatch_locked(motor_id,
                                                         "position-fallback-guard",
                                                         mismatch_delta);
            }
            else
            {
                motor->last_result = RTPA_STEPPER_RESULT_OK;
                motor->last_error = RTPA_STEPPER_RESULT_OK;
            }
            motor->feedback_fail_count = 0U;
            rtpa_stepper_status_write(motor_id);
            rt_kprintf("mks%u position fallback keep software position reason=%s\n",
                       (unsigned)motor_id,
                       (reason != RT_NULL) ? reason : "unknown");
            return RT_TRUE;
        }
        motor->actual_position_counts = logical_counts;
    }
    motor->mks_status = feedback.mks_status;
    motor->can_error_count = feedback.can_error_count;
    motor->stall_status = 0U;
    if (rtpa_stepper_target_mismatch_locked(motor_id, &mismatch_delta))
    {
        rtpa_stepper_mark_target_mismatch_locked(motor_id,
                                                 "position-fallback",
                                                 mismatch_delta);
    }
    else
    {
        motor->last_result = RTPA_STEPPER_RESULT_OK;
        motor->last_error = RTPA_STEPPER_RESULT_OK;
    }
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
    rt_bool_t reboot_preserve_result = RT_FALSE;
    rt_uint32_t reboot_last_result = RTPA_STEPPER_RESULT_OK;
    rt_uint32_t reboot_last_error = RTPA_STEPPER_RESULT_OK;
    rt_int64_t reboot_delta = 0;
    int ret;

    if (motor_id >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return RT_FALSE;
    }

    motor = &g_motors[motor_id];
    reboot_last_result = motor->last_result;
    reboot_last_error = motor->last_error;
    if ((reboot_last_result == RTPA_STEPPER_RESULT_OK) &&
        (reboot_last_error != RTPA_STEPPER_RESULT_OK))
    {
        reboot_last_result = RTPA_STEPPER_RESULT_HW_ERROR;
    }
    if ((reboot_last_error == RTPA_STEPPER_RESULT_OK) &&
        (reboot_last_result != RTPA_STEPPER_RESULT_OK))
    {
        reboot_last_error = reboot_last_result;
    }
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

    ret = rtpa_stepper_enable_checked_locked(motor_id, "reboot-rearm");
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

    {
        rt_int64_t logical_counts =
            rtpa_stepper_motor_to_logical_counts(motor_id, feedback.actual_position_counts);
        if (!rtpa_stepper_linear_feedback_guard_locked(motor_id,
                                                       logical_counts,
                                                       reason))
        {
            rt_kprintf("mks%u recover reboot keep software position reason=%s\n",
                       (unsigned)motor_id,
                       (reason != RT_NULL) ? reason : "unknown");
        }
        else
        {
            motor->actual_position_counts = logical_counts;
        }
    }
    motor->mks_status = feedback.mks_status;
    motor->can_error_count = feedback.can_error_count;
    motor->initialized = RT_TRUE;
    motor->enabled = RT_TRUE;
    motor->stall_status = 0U;
    if (motor->zero_valid)
    {
        reboot_delta = rtpa_stepper_abs_i64(motor->target_position_counts -
                                            motor->actual_position_counts);
        if (reboot_delta > rtpa_stepper_position_tolerance(motor_id))
        {
            reboot_preserve_result = RT_TRUE;
            if (reboot_last_result == RTPA_STEPPER_RESULT_OK)
            {
                reboot_last_result = RTPA_STEPPER_RESULT_HW_ERROR;
            }
            if (reboot_last_error == RTPA_STEPPER_RESULT_OK)
            {
                reboot_last_error = reboot_last_result;
            }
        }
    }
    if (reboot_preserve_result)
    {
        motor->last_result = reboot_last_result;
        motor->last_error = reboot_last_error;
        rt_kprintf("mks%u recover reboot ok but preserve motion error reason=%s result=%u error=%u",
                   (unsigned)motor_id,
                   (reason != RT_NULL) ? reason : "unknown",
                   (unsigned)motor->last_result,
                   (unsigned)motor->last_error);
        rtpa_stepper_print_i64_hex("delta", reboot_delta);
        rtpa_stepper_print_i64_hex("actual", motor->actual_position_counts);
        rtpa_stepper_print_i64_hex("target", motor->target_position_counts);
        rt_kprintf("\n");
    }
    else
    {
        motor->last_result = RTPA_STEPPER_RESULT_OK;
        motor->last_error = RTPA_STEPPER_RESULT_OK;
    }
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

static rt_bool_t rtpa_stepper_confirm_linear_zero_locked(rt_uint32_t motor_id,
                                                         const char *reason)
{
    struct rtpa_mks_motor_feedback feedback;
    struct rtpa_stepper_motor *motor;
    rt_int64_t logical_counts;
    rt_uint8_t status = 0U;
    int ret;

    if (motor_id != RTPA_STEPPER_MOTOR_LINEAR)
    {
        return RT_FALSE;
    }

    motor = &g_motors[motor_id];
    motor->zero_valid = RT_FALSE;

    ret = rtpa_mks_servo_can_set_zero_status(&motor->cfg, &status);
    motor->mks_status = status;
    if ((ret != RT_EOK) || (status != 1U))
    {
        motor->can_error_count++;
        motor->initialized = RT_FALSE;
        motor->last_error = (ret == RT_EOK) ?
                            RTPA_STEPPER_RESULT_HW_ERROR :
                            (rt_uint32_t)(-ret);
        rt_kprintf("mks%u %s: set-zero not confirmed ret=%d status=%u can_err=%u\n",
                   (unsigned)motor_id,
                   reason,
                   ret,
                   (unsigned)status,
                   (unsigned)motor->can_error_count);
        return RT_FALSE;
    }

    rt_thread_mdelay(100U);
    feedback.actual_position_counts = motor->actual_position_counts;
    feedback.mks_status = status;
    feedback.can_error_count = motor->can_error_count;
    ret = rtpa_mks_servo_can_read_position(&motor->cfg, &feedback);
    if (ret != RT_EOK)
    {
        motor->can_error_count++;
        motor->initialized = RT_FALSE;
        motor->last_error = (rt_uint32_t)(-ret);
        rt_kprintf("mks%u %s: zero readback failed ret=%d can_err=%u\n",
                   (unsigned)motor_id,
                   reason,
                   ret,
                   (unsigned)motor->can_error_count);
        return RT_FALSE;
    }

    logical_counts =
        rtpa_stepper_motor_to_logical_counts(motor_id, feedback.actual_position_counts);
    motor->mks_status = feedback.mks_status;
    motor->can_error_count = feedback.can_error_count;
    motor->actual_position_counts = logical_counts;
    if (rtpa_stepper_abs_i64(logical_counts) > RTPA_MKS_LINEAR_ZERO_SNAP_COUNTS)
    {
        motor->initialized = RT_FALSE;
        motor->last_error = RTPA_STEPPER_RESULT_HW_ERROR;
        rt_kprintf("mks%u %s: zero readback outside tolerance",
                   (unsigned)motor_id,
                   reason);
        rtpa_stepper_print_i64_hex("actual", logical_counts);
        rt_kprintf(" tolerance=%u\n",
                   (unsigned)RTPA_MKS_LINEAR_ZERO_SNAP_COUNTS);
        return RT_FALSE;
    }

    motor->initialized = RT_TRUE;
    motor->enabled = RT_TRUE;
    motor->feedback_fail_count = 0U;
    return RT_TRUE;
}

static rt_bool_t rtpa_stepper_confirm_linear_home_position_locked(rt_uint32_t motor_id)
{
    struct rtpa_stepper_motor *motor;
    rt_int64_t previous_counts = 0;
    rt_bool_t have_previous = RT_FALSE;
    rt_uint32_t poll;

    if (motor_id != RTPA_STEPPER_MOTOR_LINEAR)
    {
        return RT_FALSE;
    }

    motor = &g_motors[motor_id];
    if (!motor->homing ||
        !rtpa_tick_reached(rt_tick_get(),
                           motor->start_tick +
                           rtpa_stepper_ms_to_tick(RTPA_MKS_HOME_POSITION_MIN_MS)))
    {
        return RT_FALSE;
    }

    for (poll = 0U; poll < RTPA_MKS_HOME_POSITION_STABLE_POLLS; poll++)
    {
        struct rtpa_mks_motor_feedback feedback;
        rt_int64_t logical_counts;
        int ret;

        feedback.actual_position_counts = 0;
        feedback.mks_status = 0U;
        feedback.can_error_count = motor->can_error_count;
        ret = rtpa_mks_servo_can_read_position(&motor->cfg, &feedback);
        if (ret != RT_EOK)
        {
            motor->can_error_count++;
            rt_kprintf("mks%u home position confirm read failed sample=%u/%u ret=%d can_err=%u\n",
                       (unsigned)motor_id,
                       (unsigned)(poll + 1U),
                       (unsigned)RTPA_MKS_HOME_POSITION_STABLE_POLLS,
                       ret,
                       (unsigned)motor->can_error_count);
            return RT_FALSE;
        }

        logical_counts =
            rtpa_stepper_motor_to_logical_counts(motor_id,
                                                 feedback.actual_position_counts);
        rt_kprintf("mks%u home position confirm sample=%u/%u",
                   (unsigned)motor_id,
                   (unsigned)(poll + 1U),
                   (unsigned)RTPA_MKS_HOME_POSITION_STABLE_POLLS);
        rtpa_stepper_print_i64_hex("raw_motor", feedback.actual_position_counts);
        rtpa_stepper_print_i64_hex("logical", logical_counts);
        rt_kprintf(" um=%d\n", (int)rtpa_mks_linear_counts_to_um(logical_counts));

        if (!rtpa_stepper_linear_feedback_in_range(logical_counts))
        {
            rt_kprintf("mks%u home position confirm outside linear range\n",
                       (unsigned)motor_id);
            return RT_FALSE;
        }
        if (logical_counts >
            rtpa_mks_linear_um_to_counts(
                (rt_int32_t)RTPA_MKS_LINEAR_HOME_ENDPOINT_MAX_UM))
        {
            rt_kprintf("mks%u home position confirm outside endpoint region",
                       (unsigned)motor_id);
            rtpa_stepper_print_i64_hex("logical", logical_counts);
            rt_kprintf(" max_um=%u\n",
                       (unsigned)RTPA_MKS_LINEAR_HOME_ENDPOINT_MAX_UM);
            return RT_FALSE;
        }

        if (have_previous &&
            (rtpa_stepper_abs_i64(logical_counts - previous_counts) >
             RTPA_MKS_HOME_POSITION_TOLERANCE_COUNTS))
        {
            rt_kprintf("mks%u home position confirm unstable",
                       (unsigned)motor_id);
            rtpa_stepper_print_i64_hex("previous", previous_counts);
            rtpa_stepper_print_i64_hex("current", logical_counts);
            rt_kprintf(" tolerance=%u\n",
                       (unsigned)RTPA_MKS_HOME_POSITION_TOLERANCE_COUNTS);
            return RT_FALSE;
        }

        previous_counts = logical_counts;
        have_previous = RT_TRUE;

        if ((poll + 1U) < RTPA_MKS_HOME_POSITION_STABLE_POLLS)
        {
            rt_thread_mdelay(RTPA_MKS_HOME_POSITION_CONFIRM_POLL_MS);
        }
    }

    rt_kprintf("mks%u home endpoint stable samples=%u tolerance=%u\n",
               (unsigned)motor_id,
               (unsigned)RTPA_MKS_HOME_POSITION_STABLE_POLLS,
               (unsigned)RTPA_MKS_HOME_POSITION_TOLERANCE_COUNTS);
    return RT_TRUE;
}

static rt_bool_t rtpa_stepper_confirm_linear_home_position_lossy_locked(rt_uint32_t motor_id)
{
    struct rtpa_stepper_motor *motor;
    rt_int64_t previous_counts = 0;
    rt_bool_t have_previous = RT_FALSE;
    rt_uint32_t attempt;
    rt_uint32_t stable_samples = 0U;

    if (motor_id != RTPA_STEPPER_MOTOR_LINEAR)
    {
        return RT_FALSE;
    }

    motor = &g_motors[motor_id];
    for (attempt = 0U; attempt < RTPA_MKS_HOME_POSITION_CONFIRM_MAX_ATTEMPTS; attempt++)
    {
        struct rtpa_mks_motor_feedback feedback;
        rt_int64_t logical_counts;
        int ret;

        feedback.actual_position_counts = motor->actual_position_counts;
        feedback.mks_status = motor->mks_status;
        feedback.can_error_count = motor->can_error_count;
        ret = rtpa_mks_servo_can_read_position(&motor->cfg, &feedback);
        if (ret != RT_EOK)
        {
            motor->can_error_count++;
            rt_thread_mdelay(RTPA_MKS_HOME_POSITION_CONFIRM_POLL_MS);
            continue;
        }

        logical_counts =
            rtpa_stepper_motor_to_logical_counts(motor_id,
                                                 feedback.actual_position_counts);
        if (!rtpa_stepper_linear_feedback_in_range(logical_counts) ||
            (logical_counts >
             rtpa_mks_linear_um_to_counts(
                 (rt_int32_t)RTPA_MKS_LINEAR_HOME_ENDPOINT_MAX_UM)))
        {
            rt_kprintf("mks%u home lossy confirm outside endpoint",
                       (unsigned)motor_id);
            rtpa_stepper_print_i64_hex("logical", logical_counts);
            rt_kprintf("\n");
            return RT_FALSE;
        }

        motor->actual_position_counts = logical_counts;
        motor->mks_status = feedback.mks_status;
        if (have_previous &&
            (rtpa_stepper_abs_i64(logical_counts - previous_counts) >
             RTPA_MKS_HOME_POSITION_TOLERANCE_COUNTS))
        {
            stable_samples = 0U;
        }
        else
        {
            stable_samples++;
        }
        previous_counts = logical_counts;
        have_previous = RT_TRUE;

        rt_kprintf("mks%u home lossy confirm attempt=%u stable=%u",
                   (unsigned)motor_id,
                   (unsigned)(attempt + 1U),
                   (unsigned)stable_samples);
        rtpa_stepper_print_i64_hex("actual", logical_counts);
        rt_kprintf("\n");
        if (stable_samples >= RTPA_MKS_HOME_POSITION_STABLE_POLLS)
        {
            return RT_TRUE;
        }
        rt_thread_mdelay(RTPA_MKS_HOME_POSITION_CONFIRM_POLL_MS);
    }

    return RT_FALSE;
}

static rt_bool_t rtpa_stepper_complete_linear_home_locked(rt_uint32_t motor_id)
{
    struct rtpa_stepper_motor *motor;
    rt_uint8_t single_status = 0U;
    rt_uint8_t limit_status = 0U;
    rt_bool_t home_confirmed = RT_FALSE;
    rt_bool_t home_status_valid = RT_FALSE;
    rt_uint32_t status_attempt;
    int ret;

    if (motor_id != RTPA_STEPPER_MOTOR_LINEAR)
    {
        return RT_FALSE;
    }

    motor = &g_motors[motor_id];
    ret = -RT_ETIMEOUT;
    for (status_attempt = 0U;
         status_attempt < RTPA_MKS_HOME_STATUS_CONFIRM_ATTEMPTS;
         status_attempt++)
    {
        ret = rtpa_mks_servo_can_read_home_status(&motor->cfg,
                                                  &single_status,
                                                  &limit_status);
        if (ret == RT_EOK)
        {
            home_status_valid = RT_TRUE;
            motor->mks_status = limit_status;
            break;
        }
        motor->can_error_count++;
        motor->last_error = (rt_uint32_t)(-ret);
        if ((status_attempt + 1U) < RTPA_MKS_HOME_STATUS_CONFIRM_ATTEMPTS)
        {
            rt_thread_mdelay(RTPA_MKS_HOME_STATUS_CONFIRM_RETRY_MS);
        }
    }

    if (!home_status_valid)
    {
        rt_kprintf("mks%u home complete: 3BH unavailable after %u attempts, require start-to-end position evidence\n",
                   (unsigned)motor_id,
                   (unsigned)RTPA_MKS_HOME_STATUS_CONFIRM_ATTEMPTS);
        if (!motor->home_start_zero_valid &&
            (motor->home_start_position_counts <=
             rtpa_mks_linear_um_to_counts(
                 (rt_int32_t)RTPA_MKS_LINEAR_HOME_ENDPOINT_MAX_UM)))
        {
            if (!rtpa_stepper_linear_driver_stopped_locked(
                    motor_id,
                    "home-untrusted-low-end"))
            {
                motor->initialized = RT_FALSE;
                motor->zero_valid = RT_FALSE;
                rt_kprintf("mks%u home complete: untrusted low-end start is not stopped, zero not trusted\n",
                           (unsigned)motor_id);
                return RT_FALSE;
            }
            rt_kprintf("mks%u home complete: untrusted low-end start stopped; require stable endpoint evidence\n",
                       (unsigned)motor_id);
        }
        if (motor->home_start_zero_valid)
        {
            rt_kprintf("mks%u home complete: repeat at trusted zero; require stable endpoint evidence\n",
                       (unsigned)motor_id);
        }
    }

    if (home_status_valid && (limit_status == 2U))
    {
        motor->initialized = RT_FALSE;
        motor->zero_valid = RT_FALSE;
        motor->last_error = RTPA_STEPPER_RESULT_HW_ERROR;
        rt_kprintf("mks%u home complete: driver reported HOME failure single=%u limit=%u, zero not trusted\n",
                   (unsigned)motor_id,
                   (unsigned)single_status,
                   (unsigned)limit_status);
        return RT_FALSE;
    }

    if (home_status_valid && (limit_status == 0U))
    {
        rt_kprintf("mks%u home complete: driver still reports in-progress single=%u limit=%u\n",
                   (unsigned)motor_id,
                   (unsigned)single_status,
                   (unsigned)limit_status);
        return RT_FALSE;
    }

    if (home_status_valid && (limit_status != 1U))
    {
        motor->initialized = RT_FALSE;
        motor->zero_valid = RT_FALSE;
        motor->last_error = RTPA_STEPPER_RESULT_HW_ERROR;
        rt_kprintf("mks%u home complete: unsupported driver status ret=%d single=%u limit=%u\n",
                   (unsigned)motor_id,
                   ret,
                   (unsigned)single_status,
                   (unsigned)limit_status);
        return RT_FALSE;
    }

    home_confirmed = home_status_valid ?
        rtpa_stepper_confirm_linear_home_position_locked(motor_id) :
        rtpa_stepper_confirm_linear_home_position_lossy_locked(motor_id);
    if (home_confirmed)
    {
        if (home_status_valid)
        {
            rt_kprintf("mks%u home complete: driver and endpoint confirmed single=%u limit=%u\n",
                       (unsigned)motor_id,
                       (unsigned)single_status,
                       (unsigned)limit_status);
        }
        else
        {
            rt_kprintf("mks%u home complete: start-to-end endpoint evidence confirmed without 3BH\n",
                       (unsigned)motor_id);
        }
    }

    if (!home_confirmed)
    {
        motor->initialized = RT_FALSE;
        motor->zero_valid = RT_FALSE;
        rt_kprintf("mks%u home complete: mechanical endpoint evidence rejected can_err=%u\n",
                   (unsigned)motor_id,
                   (unsigned)motor->can_error_count);
        return RT_FALSE;
    }

    ret = rtpa_mks_servo_can_stop(&motor->cfg);
    if (ret != RT_EOK)
    {
        motor->can_error_count++;
        motor->initialized = RT_FALSE;
        rt_kprintf("mks%u home complete: stop failed ret=%d can_err=%u\n",
                   (unsigned)motor_id,
                   ret,
                   (unsigned)motor->can_error_count);
        return RT_FALSE;
    }

    rt_thread_mdelay(RTPA_MKS_HOME_REARM_SETTLE_MS);
    if (!(home_status_valid ?
          rtpa_stepper_confirm_linear_home_position_locked(motor_id) :
          rtpa_stepper_confirm_linear_home_position_lossy_locked(motor_id)))
    {
        motor->initialized = RT_FALSE;
        motor->zero_valid = RT_FALSE;
        rt_kprintf("mks%u home complete: position not stable after stop, zero not trusted\n",
                   (unsigned)motor_id);
        return RT_FALSE;
    }

    ret = rtpa_mks_servo_can_set_reply_mode(&motor->cfg, RT_TRUE, RT_FALSE);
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
        motor->initialized = RT_FALSE;
        rt_kprintf("mks%u home complete: rearm failed ret=%d can_err=%u, zero not trusted\n",
                   (unsigned)motor_id,
                   ret,
                   (unsigned)motor->can_error_count);
        return RT_FALSE;
    }

    if (!rtpa_stepper_confirm_linear_zero_locked(motor_id, "home-complete"))
    {
        return RT_FALSE;
    }

    return RT_TRUE;
}

static rt_bool_t rtpa_stepper_recover_driver_locked(rt_uint32_t motor_id, const char *reason)
{
    struct rtpa_mks_motor_feedback feedback;
    struct rtpa_stepper_motor *motor;
    rt_uint8_t stall_status = 0U;
    rt_bool_t recover_preserve_result = RT_FALSE;
    rt_uint32_t recover_last_result = RTPA_STEPPER_RESULT_OK;
    rt_uint32_t recover_last_error = RTPA_STEPPER_RESULT_OK;
    rt_int64_t recover_delta = 0;
    int ret;

    if (motor_id >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return RT_FALSE;
    }

    motor = &g_motors[motor_id];
    recover_last_result = motor->last_result;
    recover_last_error = motor->last_error;
    if ((recover_last_result == RTPA_STEPPER_RESULT_OK) &&
        (recover_last_error != RTPA_STEPPER_RESULT_OK))
    {
        recover_last_result = RTPA_STEPPER_RESULT_HW_ERROR;
    }
    if ((recover_last_error == RTPA_STEPPER_RESULT_OK) &&
        (recover_last_result != RTPA_STEPPER_RESULT_OK))
    {
        recover_last_error = recover_last_result;
    }
    if (motor->zero_valid)
    {
        recover_delta = rtpa_stepper_abs_i64(motor->target_position_counts -
                                             motor->actual_position_counts);
        if (recover_delta > rtpa_stepper_position_tolerance(motor_id))
        {
            recover_preserve_result = RT_TRUE;
            if (recover_last_result == RTPA_STEPPER_RESULT_OK)
            {
                recover_last_result = RTPA_STEPPER_RESULT_HW_ERROR;
            }
            if (recover_last_error == RTPA_STEPPER_RESULT_OK)
            {
                recover_last_error = recover_last_result;
            }
        }
    }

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

    ret = rtpa_stepper_enable_checked_locked(motor_id, "recover-rearm");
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
            rt_int64_t logical_counts =
                rtpa_stepper_motor_to_logical_counts(motor_id, feedback.actual_position_counts);
            if (!rtpa_stepper_linear_feedback_guard_locked(motor_id,
                                                           logical_counts,
                                                           reason))
            {
                rt_kprintf("mks%u recover keep software position reason=%s\n",
                           (unsigned)motor_id,
                           (reason != RT_NULL) ? reason : "unknown");
            }
            else
            {
                motor->actual_position_counts = logical_counts;
            }
        }
        motor->mks_status = feedback.mks_status;
        motor->can_error_count = feedback.can_error_count;
    }
    else
    {
        motor->can_error_count++;
    }

    motor->stall_status = 0U;
    if (recover_preserve_result)
    {
        motor->last_result = recover_last_result;
        motor->last_error = recover_last_error;
        rt_kprintf("mks%u recover ok but preserve motion error reason=%s result=%u error=%u",
                   (unsigned)motor_id,
                   (reason != RT_NULL) ? reason : "unknown",
                   (unsigned)motor->last_result,
                   (unsigned)motor->last_error);
        rtpa_stepper_print_i64_hex("delta", recover_delta);
        rtpa_stepper_print_i64_hex("actual", motor->actual_position_counts);
        rtpa_stepper_print_i64_hex("target", motor->target_position_counts);
        rt_kprintf("\n");
    }
    else
    {
        motor->last_result = RTPA_STEPPER_RESULT_OK;
        motor->last_error = RTPA_STEPPER_RESULT_OK;
    }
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
    rt_bool_t fallback_ok = RT_FALSE;
    int ret;

    if (motor_id >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return RTPA_STEPPER_RESULT_BAD_MOTOR;
    }

    if (rtpa_stepper_recovery_busy_locked(motor_id))
    {
        return RTPA_STEPPER_RESULT_BUSY;
    }

    motor = &g_motors[motor_id];
    ret = rtpa_mks_servo_can_read_stall_status(&motor->cfg, &stall_status);
    if (ret != RT_EOK)
    {
        motor->next_stall_watchdog_tick =
            rt_tick_get() + rt_tick_from_millisecond((rt_int32_t)RTPA_MKS_STALL_WATCHDOG_FAIL_BACKOFF_MS);
        rt_kprintf("mks%u probe read-stall failed reason=%s ret=%d backoff=%u ms, verify position fallback\n",
                   (unsigned)motor_id,
                   (reason != RT_NULL) ? reason : "unknown",
                   ret,
                   (unsigned)RTPA_MKS_STALL_WATCHDOG_FAIL_BACKOFF_MS);
        if ((motor_id == RTPA_STEPPER_MOTOR_LINEAR) &&
            motor->zero_valid &&
            motor->initialized &&
            !motor->moving &&
            !motor->homing)
        {
            rt_int64_t mismatch_delta = 0;

            if (rtpa_stepper_target_mismatch_locked(motor_id, &mismatch_delta))
            {
                rtpa_stepper_mark_target_mismatch_locked(motor_id,
                                                         "probe-read-stall",
                                                         mismatch_delta);
            }
            else
            {
                motor->last_result = RTPA_STEPPER_RESULT_OK;
                motor->last_error = RTPA_STEPPER_RESULT_OK;
                fallback_ok = RT_TRUE;
                rt_kprintf("mks%u probe read-stall keep software position reason=%s",
                           (unsigned)motor_id,
                           (reason != RT_NULL) ? reason : "unknown");
                rtpa_stepper_print_i64_hex("actual", motor->actual_position_counts);
                rtpa_stepper_print_i64_hex("target", motor->target_position_counts);
                rt_kprintf("\n");
            }
        }
        else
        {
            fallback_ok =
                rtpa_stepper_position_probe_fallback_locked(motor_id,
                                                            "probe-read-stall");
        }

        if (fallback_ok)
        {
            if (ret != -RT_ETIMEOUT)
            {
                motor->can_error_count++;
                rt_kprintf("mks%u probe read-stall protocol error recovered reason=%s ret=%d can_err=%u\n",
                           (unsigned)motor_id,
                           (reason != RT_NULL) ? reason : "unknown",
                           ret,
                           (unsigned)motor->can_error_count);
            }
            else
            {
                rt_kprintf("mks%u probe read-stall unsupported timeout recovered reason=%s; CAN error count unchanged\n",
                           (unsigned)motor_id,
                           (reason != RT_NULL) ? reason : "unknown");
            }
            rtpa_stepper_status_write(motor_id);
            return RTPA_STEPPER_RESULT_OK;
        }

        motor->can_error_count++;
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

    if (motor_id >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return RTPA_STEPPER_RESULT_BAD_MOTOR;
    }

    if (rtpa_stepper_recovery_busy_locked(motor_id))
    {
        return RTPA_STEPPER_RESULT_BUSY;
    }

    motor = &g_motors[motor_id];
    result = rtpa_stepper_hw_init_locked(motor->cfg.can_bitrate);
    if (result != RTPA_STEPPER_RESULT_OK)
    {
        return result;
    }

    if (motor->moving)
    {
        motor->last_result = RTPA_STEPPER_RESULT_BUSY;
        motor->last_error = RTPA_STEPPER_RESULT_BUSY;
        rtpa_stepper_status_write(motor_id);
        rt_kprintf("mks%u clear-error busy: skip implicit stop during active motion\n",
                   (unsigned)motor_id);
        return RTPA_STEPPER_RESULT_BUSY;
    }

    motor->recover_fail_count = 0U;
    return rtpa_stepper_recover_driver_locked(motor_id, "clear-error") ?
           RTPA_STEPPER_RESULT_OK : RTPA_STEPPER_RESULT_HW_ERROR;
}

static rt_bool_t rtpa_stepper_probe_axis_online_locked(rt_uint32_t motor_id,
                                                       const char *reason)
{
    struct rtpa_stepper_motor *motor;
    rt_uint8_t run_status = 0U;
    int ret;

    if (motor_id >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return RT_FALSE;
    }

    motor = &g_motors[motor_id];
    ret = rtpa_mks_servo_can_read_run_status(&motor->cfg, &run_status);
    if (ret != RT_EOK)
    {
        motor->can_error_count++;
        rt_kprintf("mks%u online probe failed reason=%s ret=%d can_err=%u\n",
                   (unsigned)motor_id,
                   (reason != RT_NULL) ? reason : "unknown",
                   ret,
                   (unsigned)motor->can_error_count);
        return RT_FALSE;
    }

    if (run_status != RTPA_MKS_RUN_STATUS_STOPPED)
    {
        motor->moving = RT_TRUE;
        motor->homing = (run_status == RTPA_MKS_RUN_STATUS_HOMING);
        motor->last_result = RTPA_STEPPER_RESULT_BUSY;
        motor->last_error = RTPA_STEPPER_RESULT_OK;
        rtpa_stepper_status_write(motor_id);
    }

    rt_kprintf("mks%u online probe ok reason=%s run=%u\n",
               (unsigned)motor_id,
               (reason != RT_NULL) ? reason : "unknown",
               (unsigned)run_status);
    return RT_TRUE;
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

    /* Idle liveness uses F1 run status. Repeated 0x31 probes can make the
     * v1.0.9 node stop answering position reads; motion feedback owns 0x31. */
    if (!rtpa_stepper_probe_axis_online_locked(motor_id, "watchdog-run-status"))
    {
        motor->next_stall_watchdog_tick =
            now + rt_tick_from_millisecond(
                (rt_int32_t)RTPA_MKS_STALL_WATCHDOG_FAIL_BACKOFF_MS);
    }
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

static rt_int32_t rtpa_stepper_axis_command_dir_sign(rt_uint32_t motor_id)
{
    return rtpa_stepper_axis_is_turntable(motor_id) ?
           RTPA_MKS_TURNTABLE_COMMAND_DIR_SIGN :
           RTPA_MKS_LINEAR_COMMAND_DIR_SIGN;
}

static rt_int32_t rtpa_stepper_axis_feedback_dir_sign(rt_uint32_t motor_id)
{
    return rtpa_stepper_axis_is_turntable(motor_id) ?
           RTPA_MKS_TURNTABLE_FEEDBACK_DIR_SIGN :
           RTPA_MKS_LINEAR_FEEDBACK_DIR_SIGN;
}

static rt_int64_t rtpa_stepper_logical_to_motor_counts(rt_uint32_t motor_id,
                                                       rt_int64_t counts)
{
    return counts * (rt_int64_t)rtpa_stepper_axis_command_dir_sign(motor_id);
}

static rt_int64_t rtpa_stepper_motor_to_logical_counts(rt_uint32_t motor_id,
                                                       rt_int64_t counts)
{
    rt_int64_t signed_counts =
        counts * (rt_int64_t)rtpa_stepper_axis_feedback_dir_sign(motor_id);

    if (rtpa_stepper_axis_is_turntable(motor_id))
    {
        rt_int64_t numerator =
            signed_counts * (rt_int64_t)RTPA_MKS_TURNTABLE_COUNTS_PER_DEGREE;

        if (numerator >= 0)
        {
            return (numerator + ((rt_int64_t)RTPA_MKS_TURNTABLE_FEEDBACK_COUNTS_PER_DEGREE / 2LL)) /
                   (rt_int64_t)RTPA_MKS_TURNTABLE_FEEDBACK_COUNTS_PER_DEGREE;
        }

        return (numerator - ((rt_int64_t)RTPA_MKS_TURNTABLE_FEEDBACK_COUNTS_PER_DEGREE / 2LL)) /
               (rt_int64_t)RTPA_MKS_TURNTABLE_FEEDBACK_COUNTS_PER_DEGREE;
    }

    return signed_counts;
}

static rt_int64_t rtpa_stepper_unwrap_turntable_feedback_locked(
    const struct rtpa_stepper_motor *motor,
    rt_int64_t logical_counts)
{
    rt_int64_t reference;
    rt_int64_t delta;
    rt_int64_t turns;
    const rt_int64_t full_turn = RTPA_MKS_TURNTABLE_FULL_TURN_COUNTS;
    const rt_int64_t half_turn = full_turn / 2LL;

    reference = motor->moving ? motor->target_position_counts :
                                motor->actual_position_counts;
    delta = reference - logical_counts;
    turns = (delta >= 0) ? ((delta + half_turn) / full_turn) :
                           ((delta - half_turn) / full_turn);
    return logical_counts + turns * full_turn;
}

static rt_uint8_t rtpa_stepper_linear_f5_checksum(
    const struct rtpa_stepper_motor *motor,
    rt_int64_t dispatch_counts,
    rt_uint32_t speed_rpm)
{
    rt_uint8_t payload[7];
    rt_uint32_t rpm;
    rt_uint32_t raw;

    rpm = (speed_rpm == 0U) ? motor->cfg.default_speed_rpm : speed_rpm;
    raw = (rt_uint32_t)dispatch_counts & 0xFFFFFFU;
    payload[0] = RTPA_MKS_MOVE_ABS_CMD;
    payload[1] = (rt_uint8_t)((rpm >> 8) & 0xFFU);
    payload[2] = (rt_uint8_t)(rpm & 0xFFU);
    payload[3] = (rt_uint8_t)rtpa_mks_servo_can_get_move_accel();
    payload[4] = (rt_uint8_t)((raw >> 16) & 0xFFU);
    payload[5] = (rt_uint8_t)((raw >> 8) & 0xFFU);
    payload[6] = (rt_uint8_t)(raw & 0xFFU);
    return rtpa_mks_checksum(motor->cfg.node_id, payload, 7U);
}

static rt_bool_t rtpa_stepper_linear_f5_checksum_forbidden(rt_uint8_t checksum)
{
    return ((checksum == RTPA_MKS_LINEAR_F5_FORBIDDEN_CHECKSUM_1) ||
            (checksum == RTPA_MKS_LINEAR_F5_FORBIDDEN_CHECKSUM_2) ||
            (checksum == RTPA_MKS_LINEAR_F5_FORBIDDEN_CHECKSUM_3) ||
            (checksum == RTPA_MKS_LINEAR_F5_FORBIDDEN_CHECKSUM_4)) ? RT_TRUE : RT_FALSE;
}

static rt_bool_t rtpa_stepper_sanitize_linear_f5_target_locked(
    rt_uint32_t motor_id,
    rt_bool_t dispatch_absolute,
    rt_uint32_t speed_rpm,
    rt_int64_t *logical_target,
    rt_int64_t *dispatch_counts)
{
    struct rtpa_stepper_motor *motor;
    rt_int64_t min_dispatch;
    rt_int64_t max_dispatch;
    rt_int64_t candidate;
    rt_int64_t original_logical;

    if ((motor_id != RTPA_STEPPER_MOTOR_LINEAR) ||
        !dispatch_absolute ||
        (logical_target == RT_NULL) ||
        (dispatch_counts == RT_NULL))
    {
        return RT_FALSE;
    }

    motor = &g_motors[motor_id];
    if ((motor->cfg.node_id != RTPA_MKS_LINEAR_NODE_ID) ||
        !rtpa_stepper_linear_f5_checksum_forbidden(
            rtpa_stepper_linear_f5_checksum(motor, *dispatch_counts, speed_rpm)))
    {
        return RT_FALSE;
    }

    min_dispatch = rtpa_stepper_logical_to_motor_counts(
        motor_id,
        rtpa_mks_linear_um_to_counts((rt_int32_t)RTPA_MKS_LINEAR_LIMIT_MIN_UM));
    max_dispatch = rtpa_stepper_logical_to_motor_counts(
        motor_id,
        rtpa_mks_linear_um_to_counts((rt_int32_t)RTPA_MKS_LINEAR_LIMIT_MAX_UM));
    if (min_dispatch > max_dispatch)
    {
        rt_int64_t swap = min_dispatch;

        min_dispatch = max_dispatch;
        max_dispatch = swap;
    }

    candidate = *dispatch_counts;
    if (candidate < max_dispatch)
    {
        candidate++;
    }
    else if (candidate > min_dispatch)
    {
        candidate--;
    }
    else
    {
        return RT_FALSE;
    }

    if (rtpa_stepper_linear_f5_checksum_forbidden(
            rtpa_stepper_linear_f5_checksum(motor, candidate, speed_rpm)))
    {
        return RT_FALSE;
    }

    original_logical = *logical_target;
    *dispatch_counts = candidate;
    *logical_target = rtpa_stepper_motor_to_logical_counts(motor_id, candidate);
    rt_kprintf("mks%u F5 forbidden checksum avoided",
               (unsigned)motor_id);
    rtpa_stepper_print_i64_hex(" logical", original_logical);
    rtpa_stepper_print_i64_hex(" physical", candidate);
    rt_kprintf("\n");
    return RT_TRUE;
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

static rt_uint32_t rtpa_stepper_linear_home_wait_ms(rt_int64_t home_start_position_counts,
                                                    rt_bool_t home_start_zero_valid)
{
    if (!home_start_zero_valid)
    {
        return g_mks_linear_home_assume_done_ms;
    }

    rt_uint64_t count_delta =
        (rt_uint64_t)rtpa_stepper_abs_i64(home_start_position_counts);
    rt_uint64_t denom =
        (rt_uint64_t)RTPA_MKS_LINEAR_HOME_SPEED_RPM *
        (rt_uint64_t)RTPA_MKS_ENCODER_COUNTS_PER_REV;
    rt_uint64_t motion_ms =
        (count_delta * 60000ULL + denom - 1ULL) / denom;
    rt_uint64_t wait_ms = motion_ms + RTPA_MKS_LINEAR_HOME_WAIT_MARGIN_MS;

    if (wait_ms < RTPA_MKS_LINEAR_HOME_WAIT_MIN_MS)
    {
        wait_ms = RTPA_MKS_LINEAR_HOME_WAIT_MIN_MS;
    }
    if (wait_ms > g_mks_linear_home_assume_done_ms)
    {
        wait_ms = g_mks_linear_home_assume_done_ms;
    }

    return (rt_uint32_t)wait_ms;
}

static rt_bool_t rtpa_stepper_linear_home_prelift_locked(rt_uint32_t motor_id)
{
    struct rtpa_stepper_motor *motor;
    struct rtpa_mks_motor_feedback feedback;
    rt_int64_t logical_target;
    rt_int64_t dispatch_target;
    rt_int64_t zero_counts;
    rt_tick_t deadline;
    rt_tick_t retry_tick;
    rt_bool_t prelift_retried = RT_FALSE;
    rt_uint8_t status = 0U;
    int ret;

    if (motor_id != RTPA_STEPPER_MOTOR_LINEAR)
    {
        return RT_FALSE;
    }

    motor = &g_motors[motor_id];
    ret = rtpa_mks_servo_can_set_zero(&motor->cfg);
    if (ret != RT_EOK)
    {
        rt_kprintf("mks%u home prelift: temporary zero failed ret=%d\n",
                   (unsigned)motor_id,
                   ret);
        return RT_FALSE;
    }

    motor->actual_position_counts = 0;
    motor->target_position_counts = 0;
    rt_thread_mdelay(RTPA_MKS_LINEAR_HOME_PRELIFT_ZERO_SETTLE_MS);
    feedback.actual_position_counts = 0;
    feedback.mks_status = motor->mks_status;
    feedback.can_error_count = motor->can_error_count;
    ret = rtpa_mks_servo_can_read_position(&motor->cfg, &feedback);
    if (ret != RT_EOK)
    {
        rt_kprintf("mks%u home prelift: temporary zero readback failed ret=%d\n",
                   (unsigned)motor_id,
                   ret);
        return RT_FALSE;
    }
    zero_counts =
        rtpa_stepper_motor_to_logical_counts(motor_id,
                                             feedback.actual_position_counts);
    if (rtpa_stepper_abs_i64(zero_counts) >
        RTPA_MKS_LINEAR_TARGET_TOLERANCE_COUNTS)
    {
        rt_kprintf("mks%u home prelift: temporary zero readback mismatch",
                   (unsigned)motor_id);
        rtpa_stepper_print_i64_hex(" actual", zero_counts);
        rt_kprintf("\n");
        return RT_FALSE;
    }
    motor->actual_position_counts = zero_counts;

    ret = rtpa_stepper_enable_checked_locked(motor_id,
                                             "home-prelift-enable");
    if (ret == RT_EOK)
    {
        ret = rtpa_mks_servo_can_set_work_mode(&motor->cfg,
                                                RTPA_MKS_WORK_MODE_SR_VFOC);
    }
    if (ret == RT_EOK)
    {
        ret = rtpa_mks_servo_can_set_sync_enabled(&motor->cfg, RT_FALSE);
    }
    if (ret != RT_EOK)
    {
        rt_kprintf("mks%u home prelift: rearm failed ret=%d\n",
                   (unsigned)motor_id,
                   ret);
        return RT_FALSE;
    }
    rt_thread_mdelay(RTPA_MKS_HOME_REARM_SETTLE_MS);

    logical_target = rtpa_mks_linear_um_to_counts(RTPA_MKS_LINEAR_HOME_PRELIFT_UM);
    dispatch_target = rtpa_stepper_logical_to_motor_counts(motor_id, logical_target);
    (void)rtpa_stepper_sanitize_linear_f5_target_locked(motor_id,
                                                        RT_TRUE,
                                                        g_mks_speed_rpm,
                                                        &logical_target,
                                                        &dispatch_target);

    ret = rtpa_mks_servo_can_move_start(&motor->cfg,
                                        RT_TRUE,
                                        dispatch_target,
                                        g_mks_speed_rpm,
                                        &status);
    if (ret != RT_EOK)
    {
        rt_kprintf("mks%u home prelift: move dispatch failed ret=%d status=%u\n",
                   (unsigned)motor_id,
                   ret,
                   (unsigned)status);
        return RT_FALSE;
    }

    deadline = rt_tick_get() +
        rt_tick_from_millisecond((rt_int32_t)RTPA_MKS_LINEAR_HOME_PRELIFT_TIMEOUT_MS);
    retry_tick = rt_tick_get() +
        rt_tick_from_millisecond((rt_int32_t)RTPA_MKS_LINEAR_HOME_PRELIFT_RETRY_MS);
    while (!rtpa_tick_reached(rt_tick_get(), deadline))
    {
        rt_int64_t logical_counts;

        rt_thread_mdelay(RTPA_MKS_LINEAR_HOME_PRELIFT_POLL_MS);
        feedback.actual_position_counts = motor->actual_position_counts;
        feedback.mks_status = motor->mks_status;
        feedback.can_error_count = motor->can_error_count;
        ret = rtpa_mks_servo_can_read_position(&motor->cfg, &feedback);
        if (ret != RT_EOK)
        {
            logical_counts = motor->actual_position_counts;
        }
        else
        {
            logical_counts =
                rtpa_stepper_motor_to_logical_counts(motor_id,
                                                     feedback.actual_position_counts);
            if (!rtpa_stepper_linear_feedback_in_range(logical_counts))
            {
                break;
            }

            motor->actual_position_counts = logical_counts;
            motor->mks_status = feedback.mks_status;
            if ((rtpa_stepper_abs_i64(logical_counts - logical_target) <=
                 RTPA_MKS_LINEAR_TARGET_TOLERANCE_COUNTS) &&
                rtpa_stepper_linear_driver_stopped_locked(motor_id,
                                                           "home-prelift"))
            {
                motor->target_position_counts = logical_target;
                motor->zero_valid = RT_FALSE;
                motor->feedback_fail_count = 0U;
                rt_kprintf("mks%u home prelift complete",
                           (unsigned)motor_id);
                rtpa_stepper_print_i64_hex(" actual", logical_counts);
                rt_kprintf("\n");
                return RT_TRUE;
            }
        }

        if (!prelift_retried &&
            rtpa_tick_reached(rt_tick_get(), retry_tick) &&
            (rtpa_stepper_abs_i64(logical_counts) <=
             RTPA_MKS_LINEAR_NO_PROGRESS_MIN_DELTA_COUNTS))
        {
            status = 0U;
            ret = rtpa_mks_servo_can_move_start(&motor->cfg,
                                                RT_TRUE,
                                                dispatch_target + 1,
                                                g_mks_speed_rpm,
                                                &status);
            prelift_retried = RT_TRUE;
            rt_kprintf("mks%u home prelift retry ret=%d status=%u wire_target_plus_one\n",
                       (unsigned)motor_id,
                       ret,
                       (unsigned)status);
        }
    }

    (void)rtpa_mks_servo_can_stop(&motor->cfg);
    motor->zero_valid = RT_FALSE;
    rt_kprintf("mks%u home prelift failed",
               (unsigned)motor_id);
    rtpa_stepper_print_i64_hex(" actual", motor->actual_position_counts);
    rt_kprintf("\n");
    return RT_FALSE;
}

static rt_uint32_t rtpa_stepper_turntable_blind_wait_ms(rt_int64_t delta_counts,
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
        return RTPA_MKS_TURNTABLE_MOVE_ASSUME_MIN_MS;
    }

    denom = (rt_uint64_t)rpm * (rt_uint64_t)RTPA_MKS_ENCODER_COUNTS_PER_REV;
    motion_ms = (count_delta * 60000ULL + denom - 1ULL) / denom;
    wait_ms = motion_ms + RTPA_MKS_TURNTABLE_MOVE_ASSUME_MARGIN_MS;

    if (wait_ms < RTPA_MKS_TURNTABLE_MOVE_ASSUME_MIN_MS)
    {
        wait_ms = RTPA_MKS_TURNTABLE_MOVE_ASSUME_MIN_MS;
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

    if ((*target >= min_counts) &&
        (*target <= (min_counts + RTPA_MKS_LINEAR_ZERO_SNAP_COUNTS)))
    {
        if (*target != min_counts)
        {
            rt_kprintf("mks1 linear soft-limit near zero snap");
            rtpa_stepper_print_i64_hex("target", *target);
            rt_kprintf("\n");
        }
        *target = min_counts;
    }
    else if ((*target < min_counts) &&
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

static rt_int32_t rtpa_stepper_abs_i32(rt_int32_t value)
{
    return (value < 0) ? -value : value;
}

static rt_bool_t rtpa_stepper_gimbal_axis_trusted(const struct rtpa_gimbal_axis_status *axis)
{
    if (axis == RT_NULL)
    {
        return RT_FALSE;
    }
    if ((axis->online == 0U) || (axis->enabled == 0U))
    {
        return RT_FALSE;
    }
    if ((axis->last_error != RTPA_GIMBAL_RESULT_OK) ||
        (axis->last_result > RTPA_GIMBAL_RESULT_BUSY))
    {
        return RT_FALSE;
    }
    if ((axis->flags & (RTPA_GIMBAL_AXIS_FLAG_FAULT |
                        RTPA_GIMBAL_AXIS_FLAG_ESTOP)) != 0U)
    {
        return RT_FALSE;
    }
    return RT_TRUE;
}

static rt_bool_t rtpa_stepper_linear_driver_stopped_locked(rt_uint32_t motor_id,
                                                           const char *reason)
{
    struct rtpa_stepper_motor *motor;
    rt_uint8_t run_status = 0U;
    int ret;

    if (motor_id != RTPA_STEPPER_MOTOR_LINEAR)
    {
        return RT_TRUE;
    }

    motor = &g_motors[motor_id];
    ret = rtpa_mks_servo_can_read_run_status(&motor->cfg, &run_status);
    if (ret != RT_EOK)
    {
        rt_kprintf("mks%u linear completion pending: F1 unavailable reason=%s ret=%d\n",
                   (unsigned)motor_id,
                   (reason != RT_NULL) ? reason : "move",
                   ret);
        return RT_FALSE;
    }
    if (run_status != RTPA_MKS_RUN_STATUS_STOPPED)
    {
        rt_kprintf("mks%u linear completion pending: F1 run=%u reason=%s\n",
                   (unsigned)motor_id,
                   (unsigned)run_status,
                   (reason != RT_NULL) ? reason : "move");
        return RT_FALSE;
    }

    return RT_TRUE;
}

static rt_uint32_t rtpa_stepper_low_height_gimbal_guard_locked(rt_uint32_t motor_id,
                                                              rt_int64_t target_counts,
                                                              const char *reason)
{
    struct rtpa_gimbal_block *gimbal;
    const struct rtpa_gimbal_axis_status *pan;
    const struct rtpa_gimbal_axis_status *tilt;
    rt_int32_t target_um;

    if (motor_id != RTPA_STEPPER_MOTOR_LINEAR)
    {
        return RTPA_STEPPER_RESULT_OK;
    }

    if (target_counts > g_motors[motor_id].actual_position_counts)
    {
        return RTPA_STEPPER_RESULT_OK;
    }

    target_um = rtpa_mks_linear_counts_to_um(target_counts);
    if (target_um > RTPA_MKS_SAFE_HEIGHT_UM)
    {
        return RTPA_STEPPER_RESULT_OK;
    }

    gimbal = rtpa_gimbal_block();
    if ((gimbal == RT_NULL) || (gimbal->magic != RTPA_GIMBAL_MAGIC))
    {
        rt_kprintf("mks1 safety reject: low-height %s blocked because gimbal ABI is unavailable\n",
                   (reason != RT_NULL) ? reason : "move");
        return RTPA_STEPPER_RESULT_BAD_PARAM;
    }

    pan = &gimbal->axes[RTPA_GIMBAL_AXIS_PAN];
    tilt = &gimbal->axes[RTPA_GIMBAL_AXIS_TILT];
    if (!rtpa_stepper_gimbal_axis_trusted(tilt))
    {
        rt_kprintf("mks1 safety reject: low-height %s blocked because tilt axis is not trusted\n",
                   (reason != RT_NULL) ? reason : "move");
        return RTPA_STEPPER_RESULT_BAD_PARAM;
    }
    if (!rtpa_stepper_gimbal_axis_trusted(pan))
    {
        rt_kprintf("mks1 safety reject: low-height %s blocked because pan axis is not trusted\n",
                   (reason != RT_NULL) ? reason : "move");
        return RTPA_STEPPER_RESULT_BAD_PARAM;
    }

    if ((tilt->actual_mdeg < RTPA_MKS_SAFE_TILT_MIN_MDEG) ||
        (tilt->target_mdeg < RTPA_MKS_SAFE_TILT_MIN_MDEG))
    {
        rt_kprintf("mks1 safety reject: low-height %s blocked tilt actual=%d target=%d\n",
                   (reason != RT_NULL) ? reason : "move",
                   (int)tilt->actual_mdeg,
                   (int)tilt->target_mdeg);
        return RTPA_STEPPER_RESULT_BAD_PARAM;
    }

    if (((tilt->actual_mdeg <= RTPA_MKS_SAFE_TILT_EPS_MDEG) ||
         (tilt->target_mdeg <= RTPA_MKS_SAFE_TILT_EPS_MDEG)) &&
        ((rtpa_stepper_abs_i32(pan->actual_mdeg) > RTPA_MKS_SAFE_PAN_LIMIT_MDEG) ||
         (rtpa_stepper_abs_i32(pan->target_mdeg) > RTPA_MKS_SAFE_PAN_LIMIT_MDEG)))
    {
        rt_kprintf("mks1 safety reject: low-height %s blocked pan actual=%d target=%d tilt actual=%d target=%d\n",
                   (reason != RT_NULL) ? reason : "move",
                   (int)pan->actual_mdeg,
                   (int)pan->target_mdeg,
                   (int)tilt->actual_mdeg,
                   (int)tilt->target_mdeg);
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
    if (rtpa_stepper_target_mismatch_locked(motor_id, RT_NULL))
    {
        rt_int64_t mismatch_delta = 0;

        (void)rtpa_stepper_target_mismatch_locked(motor_id, &mismatch_delta);
        rtpa_stepper_mark_target_mismatch_locked(motor_id,
                                                 "status-publish",
                                                 mismatch_delta);
    }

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
    status->last_result = rtpa_stepper_status_result_locked(motor);
    status->last_error = rtpa_stepper_status_error_locked(motor);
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
    rt_bool_t fallback_ok = RT_FALSE;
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
        (motor->stall_status == 0U))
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
            rt_kprintf("mks%u prepare set-work-mode failed reason=%s ret=%d, try position fallback\n",
                       (unsigned)motor_id,
                       (reason != RT_NULL) ? reason : "unknown",
                       ret);
            fallback_ok =
                rtpa_stepper_position_probe_fallback_locked(motor_id,
                                                            "prepare-work-mode");
            if (fallback_ok)
            {
                if (ret != -RT_ETIMEOUT)
                {
                    motor->can_error_count++;
                    rt_kprintf("mks%u prepare set-work-mode protocol error recovered reason=%s ret=%d can_err=%u\n",
                               (unsigned)motor_id,
                               (reason != RT_NULL) ? reason : "unknown",
                               ret,
                               (unsigned)motor->can_error_count);
                }
                else
                {
                    rt_kprintf("mks%u prepare set-work-mode status timeout recovered reason=%s; CAN error count unchanged\n",
                               (unsigned)motor_id,
                               (reason != RT_NULL) ? reason : "unknown");
                }
                (void)rtpa_mks_servo_can_set_sync_enabled(&motor->cfg, RT_FALSE);
                motor->initialized = RT_TRUE;
                motor->last_result = RTPA_STEPPER_RESULT_OK;
                motor->last_error = RTPA_STEPPER_RESULT_OK;
                rt_kprintf("mks%u prepare: use existing work mode after position fallback\n",
                           (unsigned)motor_id);
            }
            else
            {
                motor->can_error_count++;
                motor->last_result = RTPA_STEPPER_RESULT_HW_ERROR;
                motor->last_error = (rt_uint32_t)(-ret);
            }
        }
    }

    if (motor->initialized && !motor->enabled)
    {
        ret = rtpa_stepper_enable_checked_locked(motor_id, "prepare-enable");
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

static rt_bool_t rtpa_stepper_feedback_update_locked(rt_uint32_t motor_id,
                                                     rt_tick_t now,
                                                     rt_bool_t force)
{
    struct rtpa_mks_motor_feedback feedback;
    struct rtpa_stepper_motor *motor = &g_motors[motor_id];
    rt_uint32_t poll_ms;
    int ret;

    if (!force && !rtpa_tick_reached(now, motor->next_feedback_tick))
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
        rt_int64_t logical_counts =
            rtpa_stepper_motor_to_logical_counts(motor_id, feedback.actual_position_counts);
        if (rtpa_stepper_axis_is_turntable(motor_id))
        {
            logical_counts = rtpa_stepper_unwrap_turntable_feedback_locked(motor,
                                                                           logical_counts);
        }
        if (!rtpa_stepper_linear_feedback_guard_locked(motor_id,
                                                       logical_counts,
                                                       "feedback-update"))
        {
            motor->feedback_fail_count++;
            motor->last_error = RTPA_STEPPER_RESULT_HW_ERROR;
            return RT_FALSE;
        }
        motor->actual_position_counts = logical_counts;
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
            ret = rtpa_stepper_confirm_linear_zero_locked(motor_id, "home-fallback") ?
                  RT_EOK : -RT_ERROR;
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

    {
        rt_int64_t logical_counts =
            rtpa_stepper_motor_to_logical_counts(motor_id, feedback.actual_position_counts);
        if (!rtpa_stepper_linear_feedback_guard_locked(motor_id,
                                                       logical_counts,
                                                       "home-position"))
        {
            motor->feedback_fail_count++;
            motor->last_error = RTPA_STEPPER_RESULT_HW_ERROR;
            motor->home_near_zero_count = 0U;
            return;
        }
        motor->actual_position_counts = logical_counts;
    }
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
        feedback_updated = rtpa_stepper_feedback_update_locked(motor_id, now, RT_FALSE);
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
            rt_uint32_t home_wait_ms =
                rtpa_stepper_linear_home_wait_ms(motor->home_start_position_counts,
                                                 motor->home_start_zero_valid);

            if (!rtpa_tick_reached(now,
                                   motor->start_tick +
                                   rtpa_stepper_ms_to_tick(home_wait_ms)))
            {
                return;
            }

            if (!g_mks_auto_home_quiet)
            {
                rt_kprintf("mks%u home: blind wait done, verify driver before success wait=%u ms\n",
                           (unsigned)motor_id,
                           (unsigned)home_wait_ms);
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

    if ((motor_id == RTPA_STEPPER_MOTOR_TURNTABLE) && motor->turntable_blind_move)
    {
        if (!rtpa_tick_reached(now, motor->turntable_blind_done_tick))
        {
            /* Let the MKS driver finish the accepted F4/F5 command before
             * probing. All CAN nodes share one RX FIFO, so an asynchronous
             * status read here can consume another node's response. */
            return;
        }

        feedback_updated = rtpa_stepper_feedback_update_locked(motor_id, now, RT_FALSE);
        if (feedback_updated)
        {
            delta = rtpa_stepper_abs_i64(motor->target_position_counts -
                                         motor->actual_position_counts);
            tolerance = rtpa_stepper_position_tolerance(motor_id);
            if (delta <= tolerance)
            {
                rt_kprintf("mks%u turntable verified move done wait=%u ms",
                           (unsigned)motor_id,
                           (unsigned)motor->turntable_blind_wait_ms);
                rtpa_stepper_print_i64_hex("actual", motor->actual_position_counts);
                rtpa_stepper_print_i64_hex("target", motor->target_position_counts);
                rt_kprintf("\n");
                rtpa_stepper_finish_move_locked(motor_id);
                rtpa_stepper_status_write(motor_id);
                return;
            }

            rt_kprintf("mks%u turntable feedback mismatch after blind wait",
                       (unsigned)motor_id);
            rtpa_stepper_print_i64_hex("actual", motor->actual_position_counts);
            rtpa_stepper_print_i64_hex("target", motor->target_position_counts);
            rt_kprintf(", continue waiting for verified feedback\n");
        }
        else
        {
            rt_kprintf("mks%u turntable blind move done wait=%u ms fb_fail=%u",
                       (unsigned)motor_id,
                       (unsigned)motor->turntable_blind_wait_ms,
                       (unsigned)motor->feedback_fail_count);
            rtpa_stepper_print_i64_hex("actual", motor->actual_position_counts);
            rtpa_stepper_print_i64_hex("target", motor->target_position_counts);
            rt_kprintf(", continue waiting for verified feedback\n");
        }

        motor->turntable_blind_move = RT_FALSE;
        motor->turntable_blind_wait_ms = 0U;
        motor->next_feedback_tick = now;
        rtpa_stepper_status_write(motor_id);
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
            if ((motor->linear_no_progress_check_tick != 0U) &&
                rtpa_tick_reached(now, motor->linear_no_progress_check_tick))
            {
                feedback_updated = rtpa_stepper_feedback_update_locked(motor_id, now, RT_TRUE);
                if (feedback_updated)
                {
                    rt_int64_t progress_delta =
                        motor->actual_position_counts - motor->move_last_feedback_counts;
                    delta = rtpa_stepper_abs_i64(motor->target_position_counts -
                                                 motor->actual_position_counts);
                    tolerance = rtpa_stepper_position_tolerance(motor_id);
                    if (progress_delta < 0)
                    {
                        progress_delta = -progress_delta;
                    }
                    if ((progress_delta < RTPA_MKS_LINEAR_NO_PROGRESS_MIN_DELTA_COUNTS) &&
                        (delta > tolerance))
                    {
                        rt_kprintf("mks%u linear no progress after %u ms",
                                   (unsigned)motor_id,
                                   (unsigned)RTPA_MKS_LINEAR_NO_PROGRESS_FAIL_MS);
                        rtpa_stepper_print_i64_hex("actual", motor->actual_position_counts);
                        rtpa_stepper_print_i64_hex("target", motor->target_position_counts);
                        rt_kprintf("\n");

                        if (rtpa_stepper_retry_absolute_move_locked(motor_id, now))
                        {
                            return;
                        }
                        if (motor->move_resend_count >= RTPA_MKS_MOVE_RESEND_LIMIT)
                        {
                            rt_kprintf("mks%u linear absolute resend limit reached=%u\n",
                                       (unsigned)motor_id,
                                       (unsigned)motor->move_resend_count);
                            rtpa_stepper_fail_motion_locked(motor_id,
                                                           RTPA_STEPPER_RESULT_HW_ERROR);
                            rtpa_stepper_status_write(motor_id);
                            return;
                        }

                        motor->linear_no_progress_check_tick =
                            now + rt_tick_from_millisecond(
                                (rt_int32_t)RTPA_MKS_LINEAR_FEEDBACK_RETRY_MS);
                        rt_kprintf("mks%u linear resend preparation unavailable, retry check in %u ms\n",
                                   (unsigned)motor_id,
                                   (unsigned)RTPA_MKS_LINEAR_FEEDBACK_RETRY_MS);
                        rtpa_stepper_status_write(motor_id);
                        return;
                    }
                    motor->linear_no_progress_check_tick = 0U;
                }
                else
                {
                    motor->linear_no_progress_check_tick =
                        now + rt_tick_from_millisecond((rt_int32_t)RTPA_MKS_LINEAR_FEEDBACK_RETRY_MS);
                    rt_kprintf("mks%u linear no-progress feedback unavailable, retry in %u ms\n",
                               (unsigned)motor_id,
                               (unsigned)RTPA_MKS_LINEAR_FEEDBACK_RETRY_MS);
                }
            }
            /* linear blind move waiting: avoid repeated probes that can disturb MKS command execution. */
            return;
        }

        feedback_updated = rtpa_stepper_feedback_update_locked(motor_id, now, RT_FALSE);
        if (feedback_updated)
        {
            delta = rtpa_stepper_abs_i64(motor->target_position_counts -
                                         motor->actual_position_counts);
            tolerance = rtpa_stepper_position_tolerance(motor_id);
            if (delta <= tolerance)
            {
                if (!rtpa_stepper_linear_driver_stopped_locked(motor_id,
                                                               "blind-position"))
                {
                    motor->linear_blind_done_tick =
                        now + rt_tick_from_millisecond((rt_int32_t)RTPA_MKS_MOVE_POLL_MS);
                    motor->next_feedback_tick = motor->linear_blind_done_tick;
                    rtpa_stepper_status_write(motor_id);
                    return;
                }
                rt_kprintf("mks%u linear verified move done wait=%u ms",
                           (unsigned)motor_id,
                           (unsigned)motor->linear_blind_wait_ms);
                rtpa_stepper_print_i64_hex("actual", motor->actual_position_counts);
                rtpa_stepper_print_i64_hex("target", motor->target_position_counts);
                rt_kprintf("\n");
                rtpa_stepper_finish_move_locked(motor_id);
                rtpa_stepper_status_write(motor_id);
                return;
            }

            rt_kprintf("mks%u linear feedback mismatch after blind wait",
                       (unsigned)motor_id);
            rtpa_stepper_print_i64_hex("actual", motor->actual_position_counts);
            rtpa_stepper_print_i64_hex("target", motor->target_position_counts);
            rt_kprintf(", continue waiting for verified feedback\n");

            if (rtpa_stepper_linear_driver_stopped_locked(motor_id,
                                                           "blind-mismatch"))
            {
                if (rtpa_stepper_retry_absolute_move_locked(motor_id, now))
                {
                    return;
                }
                if (motor->move_resend_count >= RTPA_MKS_MOVE_RESEND_LIMIT)
                {
                    rt_kprintf("mks%u linear stopped outside tolerance and resend limit reached=%u\n",
                               (unsigned)motor_id,
                               (unsigned)motor->move_resend_count);
                    rtpa_stepper_fail_motion_locked(motor_id,
                                                    RTPA_STEPPER_RESULT_HW_ERROR);
                    rtpa_stepper_status_write(motor_id);
                    return;
                }
            }
        }
        else
        {
            rt_kprintf("mks%u linear blind move done wait=%u ms fb_fail=%u",
                       (unsigned)motor_id,
                       (unsigned)motor->linear_blind_wait_ms,
                       (unsigned)motor->feedback_fail_count);
            rtpa_stepper_print_i64_hex("actual", motor->actual_position_counts);
            rtpa_stepper_print_i64_hex("target", motor->target_position_counts);
            rt_kprintf(", continue waiting for verified feedback\n");
        }

        now = rt_tick_get();
        timed_out = rtpa_tick_reached(now, motor->timeout_tick);
        if (timed_out)
        {
            rt_kprintf("mks%u linear verified feedback timeout fb_fail=%u\n",
                       (unsigned)motor_id,
                       (unsigned)motor->feedback_fail_count);
            rtpa_stepper_fail_motion_locked(motor_id, RTPA_STEPPER_RESULT_HW_ERROR);
            rtpa_stepper_status_write(motor_id);
            return;
        }

        /*
         * A position query can be unavailable briefly while the MKS driver
         * finishes deceleration. Keep the linear blind guard armed so normal
         * 200 ms polling and no-progress resend logic cannot disturb the
         * accepted move.
         */
        motor->linear_blind_done_tick =
            now + rt_tick_from_millisecond((rt_int32_t)RTPA_MKS_LINEAR_FEEDBACK_RETRY_MS);
        motor->next_feedback_tick = motor->linear_blind_done_tick;
        rtpa_stepper_status_write(motor_id);
        return;
    }

    feedback_updated = rtpa_stepper_feedback_update_locked(motor_id, now, RT_FALSE);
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
        if (!rtpa_stepper_linear_driver_stopped_locked(motor_id,
                                                       "position"))
        {
            motor->next_feedback_tick =
                now + rt_tick_from_millisecond((rt_int32_t)RTPA_MKS_MOVE_POLL_MS);
            rtpa_stepper_status_write(motor_id);
            return;
        }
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
        else if (motor->move_resend_count < RTPA_MKS_MOVE_RESEND_LIMIT)
        {
            if (!motor->move_dispatch_absolute || motor->move_dispatch_pulse_rel)
            {
                motor->move_resend_count = RTPA_MKS_MOVE_RESEND_LIMIT;
                rt_kprintf("mks%u move feedback unchanged; wait without command resend\n",
                           (unsigned)motor_id);
            }
            else if (rtpa_stepper_retry_absolute_move_locked(motor_id, now))
            {
                return;
            }
            else if (motor->move_resend_count >= RTPA_MKS_MOVE_RESEND_LIMIT)
            {
                rt_kprintf("mks%u absolute resend limit reached=%u\n",
                           (unsigned)motor_id,
                           (unsigned)motor->move_resend_count);
                rtpa_stepper_fail_motion_locked(motor_id,
                                               RTPA_STEPPER_RESULT_HW_ERROR);
                rtpa_stepper_status_write(motor_id);
                return;
            }
        }
    }
}

static rt_uint32_t rtpa_stepper_stop_locked(rt_uint32_t motor_id, rt_uint32_t can_bitrate)
{
    struct rtpa_stepper_motor *motor;
    rt_bool_t was_homing;
    int ret;

    if (motor_id >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return RTPA_STEPPER_RESULT_BAD_MOTOR;
    }

    rtpa_stepper_cancel_recovery_locked(motor_id);

    if (rtpa_stepper_hw_init_locked(can_bitrate) != RTPA_STEPPER_RESULT_OK)
    {
        return RTPA_STEPPER_RESULT_HW_ERROR;
    }

    motor = &g_motors[motor_id];
    was_homing = motor->homing;

    ret = rtpa_mks_servo_can_stop(&motor->cfg);
    motor->moving = RT_FALSE;
    motor->homing = RT_FALSE;
    motor->pulse_blind_move = RT_FALSE;
    motor->pulse_blind_wait_ms = 0U;
    motor->turntable_blind_move = RT_FALSE;
    motor->turntable_blind_wait_ms = 0U;
    motor->linear_blind_move = RT_FALSE;
    motor->linear_blind_wait_ms = 0U;
    motor->linear_no_progress_check_tick = 0U;
    rtpa_stepper_clear_home_fallback_locked(motor);
    rtpa_stepper_clear_move_resend_locked(motor);
    motor->enabled = RT_FALSE;
    if (was_homing)
    {
        motor->initialized = RT_FALSE;
        motor->zero_valid = RT_FALSE;
        motor->last_result = RTPA_STEPPER_RESULT_HW_ERROR;
        motor->last_error = (ret == RT_EOK) ?
                            RTPA_STEPPER_RESULT_HW_ERROR :
                            (rt_uint32_t)(-ret);
    }
    else
    {
        motor->last_result = rtpa_stepper_result_from_ret(ret);
        motor->last_error = (ret == RT_EOK) ? 0U : (rt_uint32_t)(-ret);
    }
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

    if (rtpa_stepper_recovery_busy_locked(motor_id))
    {
        return RTPA_STEPPER_RESULT_BUSY;
    }

    motor = &g_motors[motor_id];
    if (!enable)
    {
        if (rtpa_stepper_hw_init_locked(can_bitrate) != RTPA_STEPPER_RESULT_OK)
        {
            return RTPA_STEPPER_RESULT_HW_ERROR;
        }
        ret = rtpa_mks_servo_can_enable(&motor->cfg, RT_FALSE);
        if (ret == RT_EOK)
        {
            motor->enabled = RT_FALSE;
        }
        motor->last_result = rtpa_stepper_result_from_ret(ret);
        motor->last_error = (ret == RT_EOK) ? 0U : (rt_uint32_t)(-ret);
        rtpa_stepper_status_write(motor_id);
        return motor->last_result;
    }

    if (enable &&
        (rtpa_stepper_linear_motion_preflight_locked(motor_id, "enable") !=
         RTPA_STEPPER_RESULT_OK))
    {
        return RTPA_STEPPER_RESULT_HW_ERROR;
    }

    if (rtpa_stepper_prepare_motor_locked(motor_id, can_bitrate) != RTPA_STEPPER_RESULT_OK)
    {
        return RTPA_STEPPER_RESULT_HW_ERROR;
    }

    motor = &g_motors[motor_id];
    ret = rtpa_stepper_enable_checked_locked(motor_id, "enable-dispatch");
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

    if (!rtpa_motion_external_motion_allowed())
    {
        return RTPA_STEPPER_RESULT_BUSY;
    }

    if (motor_id >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return RTPA_STEPPER_RESULT_BAD_MOTOR;
    }

    if (rtpa_stepper_recovery_busy_locked(motor_id))
    {
        return RTPA_STEPPER_RESULT_BUSY;
    }

    motor = &g_motors[motor_id];
    if (motor->moving || motor->homing)
    {
        motor->last_result = RTPA_STEPPER_RESULT_BUSY;
        motor->last_error = RTPA_STEPPER_RESULT_BUSY;
        rtpa_stepper_status_write(motor_id);
        return RTPA_STEPPER_RESULT_BUSY;
    }

    if (rtpa_stepper_linear_motion_preflight_locked(motor_id, "move-preflight") !=
        RTPA_STEPPER_RESULT_OK)
    {
        return RTPA_STEPPER_RESULT_HW_ERROR;
    }

    if (rtpa_stepper_prepare_motor_locked(motor_id, can_bitrate) != RTPA_STEPPER_RESULT_OK)
    {
        return RTPA_STEPPER_RESULT_HW_ERROR;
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
    limit_result = rtpa_stepper_low_height_gimbal_guard_locked(motor_id, target, "move");
    if (limit_result != RTPA_STEPPER_RESULT_OK)
    {
        motor->last_result = limit_result;
        motor->last_error = limit_result;
        rtpa_stepper_status_write(motor_id);
        return limit_result;
    }
    motor_counts = rtpa_stepper_logical_to_motor_counts(motor_id, counts);
    dispatch_absolute = absolute;
    dispatch_pulse_rel = RT_FALSE;
    dispatch_counts = motor_counts;
    dispatch_speed_rpm = speed_rpm;
    if (!absolute)
    {
        dispatch_absolute = RT_TRUE;
        dispatch_counts = rtpa_stepper_logical_to_motor_counts(motor_id, target);
    }
    if ((motor_id == RTPA_STEPPER_MOTOR_LINEAR) && dispatch_absolute)
    {
        (void)rtpa_stepper_sanitize_linear_f5_target_locked(motor_id,
                                                            dispatch_absolute,
                                                            dispatch_speed_rpm,
                                                            &target,
                                                            &dispatch_counts);
    }
    if (motor_id == RTPA_STEPPER_MOTOR_LINEAR)
    {
        ret = rtpa_stepper_enable_checked_locked(motor_id, "move-rearm");
        if (ret == RT_EOK)
        {
            motor->enabled = RT_TRUE;
            ret = rtpa_mks_servo_can_set_work_mode(&motor->cfg, RTPA_MKS_WORK_MODE_SR_VFOC);
        }
        if (ret != RT_EOK)
        {
            motor->can_error_count++;
            motor->initialized = RT_FALSE;
            motor->moving = RT_FALSE;
            motor->homing = RT_FALSE;
            motor->last_result = RTPA_STEPPER_RESULT_HW_ERROR;
            motor->last_error = RTPA_STEPPER_RESULT_HW_ERROR;
            rt_kprintf("mks%u linear move rearm rejected ret=%d can_err=%u\n",
                       (unsigned)motor_id,
                       ret,
                       (unsigned)motor->can_error_count);
            rtpa_stepper_status_write(motor_id);
            return RTPA_STEPPER_RESULT_HW_ERROR;
        }
        else
        {
            motor->initialized = RT_TRUE;
        }
        (void)rtpa_mks_servo_can_set_sync_enabled(&motor->cfg, RT_FALSE);
    }
    if ((motor_id == RTPA_STEPPER_MOTOR_LINEAR) && !dispatch_pulse_rel)
    {
        ret = rtpa_mks_servo_can_move_start(&motor->cfg,
                                            dispatch_absolute,
                                            dispatch_counts,
                                            dispatch_speed_rpm,
                                            &mks_status);
    }
    else
    {
        ret = rtpa_mks_servo_can_move(&motor->cfg,
                                      dispatch_absolute,
                                      dispatch_counts,
                                      dispatch_speed_rpm);
        mks_status = 0U;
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
        motor->next_stall_watchdog_tick =
            motor->start_tick + rt_tick_from_millisecond((rt_int32_t)RTPA_MKS_STALL_WATCHDOG_MS);
        motor->next_feedback_tick =
            motor->start_tick + rt_tick_from_millisecond((rt_int32_t)RTPA_MKS_MOVE_POLL_MS);
        motor->feedback_fail_count = 0U;
        motor->pulse_blind_move = RT_FALSE;
        motor->pulse_blind_wait_ms = 0U;
        motor->turntable_blind_move = RT_FALSE;
        motor->turntable_blind_wait_ms = 0U;
        motor->linear_blind_move = RT_FALSE;
        motor->linear_blind_wait_ms = 0U;
        motor->linear_no_progress_check_tick = 0U;
        if (motor_id == RTPA_STEPPER_MOTOR_TURNTABLE)
        {
            motor->turntable_blind_wait_ms =
                rtpa_stepper_turntable_blind_wait_ms(target - motor->actual_position_counts,
                                                     dispatch_speed_rpm,
                                                     timeout_ms);
            motor->turntable_blind_done_tick =
                motor->start_tick + rt_tick_from_millisecond((rt_int32_t)motor->turntable_blind_wait_ms);
            motor->turntable_blind_move = RT_TRUE;
        }
        if (motor_id == RTPA_STEPPER_MOTOR_LINEAR)
        {
            motor->linear_blind_wait_ms =
                rtpa_stepper_linear_blind_wait_ms(target - motor->actual_position_counts,
                                                  dispatch_speed_rpm,
                                                  timeout_ms);
            motor->linear_blind_done_tick =
                motor->start_tick + rt_tick_from_millisecond((rt_int32_t)motor->linear_blind_wait_ms);
            motor->linear_no_progress_check_tick =
                motor->start_tick + rt_tick_from_millisecond((rt_int32_t)RTPA_MKS_LINEAR_NO_PROGRESS_FAIL_MS);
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

    if (!rtpa_motion_external_motion_allowed())
    {
        return RTPA_STEPPER_RESULT_BUSY;
    }

    if (cmd->motor >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return RTPA_STEPPER_RESULT_BAD_MOTOR;
    }

    if (rtpa_stepper_recovery_busy_locked(cmd->motor))
    {
        return RTPA_STEPPER_RESULT_BUSY;
    }

    motor = &g_motors[cmd->motor];
    if (motor->moving || motor->homing)
    {
        motor->last_result = RTPA_STEPPER_RESULT_BUSY;
        motor->last_error = RTPA_STEPPER_RESULT_BUSY;
        rtpa_stepper_status_write(cmd->motor);
        return RTPA_STEPPER_RESULT_BUSY;
    }

    if ((cmd->motor == RTPA_STEPPER_MOTOR_LINEAR) &&
        (rtpa_stepper_low_height_gimbal_guard_locked(cmd->motor, 0, "home") !=
         RTPA_STEPPER_RESULT_OK))
    {
        motor->last_result = RTPA_STEPPER_RESULT_BAD_PARAM;
        motor->last_error = RTPA_STEPPER_RESULT_BAD_PARAM;
        rtpa_stepper_status_write(cmd->motor);
        return RTPA_STEPPER_RESULT_BAD_PARAM;
    }

    if (cmd->motor == RTPA_STEPPER_MOTOR_TURNTABLE)
    {
        ret = RT_EOK;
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

    if (rtpa_stepper_linear_motion_preflight_locked(cmd->motor, "home-preflight") !=
        RTPA_STEPPER_RESULT_OK)
    {
        return RTPA_STEPPER_RESULT_HW_ERROR;
    }

    if (rtpa_stepper_prepare_motor_locked_ex(cmd->motor,
                                             cmd->can_bitrate,
                                             "home-prepare",
                                             RT_FALSE) != RTPA_STEPPER_RESULT_OK)
    {
        rt_kprintf("mks%u home: prepare failed, abort\n", (unsigned)cmd->motor);
        motor->initialized = RT_FALSE;
        motor->zero_valid = RT_FALSE;
        rtpa_stepper_status_write(cmd->motor);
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

    if (!motor->zero_valid &&
        (rtpa_stepper_abs_i64(motor->actual_position_counts) <=
         rtpa_mks_linear_um_to_counts(
             (rt_int32_t)RTPA_MKS_LINEAR_HOME_ENDPOINT_MAX_UM)) &&
        !rtpa_stepper_linear_home_prelift_locked(cmd->motor))
    {
        motor->initialized = RT_FALSE;
        motor->zero_valid = RT_FALSE;
        motor->last_result = RTPA_STEPPER_RESULT_HW_ERROR;
        motor->last_error = RTPA_STEPPER_RESULT_HW_ERROR;
        rtpa_stepper_status_write(cmd->motor);
        return RTPA_STEPPER_RESULT_HW_ERROR;
    }

    motor->home_start_position_counts = motor->actual_position_counts;
    motor->home_start_zero_valid = motor->zero_valid &&
        (rtpa_stepper_abs_i64(motor->actual_position_counts) <=
         RTPA_MKS_HOME_POSITION_TOLERANCE_COUNTS);

    motor->zero_valid = RT_FALSE;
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

        setup_ret = rtpa_stepper_enable_checked_locked(cmd->motor, "home-enable");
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
                    motor->can_error_count++;
                    rt_kprintf("mks home: linear home limit failed result=%d, abort before GoHome to avoid unknown driver limit config\n",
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
    else
    {
        motor->initialized = RT_FALSE;
        motor->zero_valid = RT_FALSE;
    }
    rtpa_stepper_status_write(cmd->motor);

    return motor->last_result;
}

static rt_uint32_t rtpa_stepper_set_zero_locked(rt_uint32_t motor_id, rt_uint32_t can_bitrate)
{
    struct rtpa_stepper_motor *motor;
    int ret;

    if (!rtpa_motion_external_motion_allowed())
    {
        return RTPA_STEPPER_RESULT_BUSY;
    }

    if (motor_id >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return RTPA_STEPPER_RESULT_BAD_MOTOR;
    }

    if (rtpa_stepper_recovery_busy_locked(motor_id))
    {
        return RTPA_STEPPER_RESULT_BUSY;
    }

    motor = &g_motors[motor_id];
    if (motor->moving || motor->homing)
    {
        motor->last_result = RTPA_STEPPER_RESULT_BUSY;
        motor->last_error = RTPA_STEPPER_RESULT_BUSY;
        rtpa_stepper_status_write(motor_id);
        rt_kprintf("mks%u set-zero busy: skip zero while motion is active\n",
                   (unsigned)motor_id);
        return RTPA_STEPPER_RESULT_BUSY;
    }

    if (motor_id == RTPA_STEPPER_MOTOR_TURNTABLE)
    {
        (void)rtpa_mks_servo_can_set_reply_mode(&motor->cfg, RT_TRUE, RT_TRUE);
        (void)rtpa_mks_servo_can_set_sync_enabled(&motor->cfg, RT_FALSE);
        ret = rtpa_mks_servo_can_set_zero(&motor->cfg);
        rtpa_stepper_clear_home_fallback_locked(motor);
        rtpa_stepper_clear_move_resend_locked(motor);
        motor->moving = RT_FALSE;
        motor->homing = RT_FALSE;
        motor->enabled = RT_TRUE;
        motor->initialized = (ret == RT_EOK) ? RT_TRUE : RT_FALSE;
        motor->last_result = rtpa_stepper_result_from_ret(ret);
        motor->last_error = (ret == RT_EOK) ? 0U : (rt_uint32_t)(-ret);
        if (ret == RT_EOK)
        {
            motor->zero_valid = RT_TRUE;
            motor->actual_position_counts = 0;
            motor->target_position_counts = 0;
            motor->feedback_fail_count = 0U;
        }
        else
        {
            motor->can_error_count++;
        }
        rtpa_stepper_status_write(motor_id);
        return motor->last_result;
    }

    if (rtpa_stepper_linear_motion_preflight_locked(motor_id, "set-zero-preflight") !=
        RTPA_STEPPER_RESULT_OK)
    {
        return RTPA_STEPPER_RESULT_HW_ERROR;
    }

    if (rtpa_stepper_target_mismatch_locked(motor_id, RT_NULL))
    {
        rt_kprintf("mks%u set-zero: discard stale target before zero",
                   (unsigned)motor_id);
        rtpa_stepper_print_i64_hex("actual", motor->actual_position_counts);
        rtpa_stepper_print_i64_hex("target", motor->target_position_counts);
        rt_kprintf("\n");
        motor->target_position_counts = motor->actual_position_counts;
        motor->last_result = RTPA_STEPPER_RESULT_OK;
        motor->last_error = RTPA_STEPPER_RESULT_OK;
        rtpa_stepper_status_write(motor_id);
    }

    if (rtpa_stepper_prepare_motor_locked(motor_id, can_bitrate) != RTPA_STEPPER_RESULT_OK)
    {
        return RTPA_STEPPER_RESULT_HW_ERROR;
    }

    ret = rtpa_stepper_confirm_linear_zero_locked(motor_id, "manual-set-zero") ?
          RT_EOK : -RT_ERROR;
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

    if (rtpa_stepper_recovery_busy_locked(motor_id))
    {
        return RTPA_STEPPER_RESULT_BUSY;
    }

    motor = &g_motors[motor_id];
    if (motor->moving)
    {
        motor->last_result = RTPA_STEPPER_RESULT_BUSY;
        motor->last_error = RTPA_STEPPER_RESULT_BUSY;
        rtpa_stepper_status_write(motor_id);
        rt_kprintf("mks%u read-pos busy: skip probe while motion is active\n",
                   (unsigned)motor_id);
        return RTPA_STEPPER_RESULT_BUSY;
    }

    if (rtpa_stepper_prepare_motor_locked(motor_id, can_bitrate) != RTPA_STEPPER_RESULT_OK)
    {
        return RTPA_STEPPER_RESULT_HW_ERROR;
    }

    feedback.actual_position_counts = motor->actual_position_counts;
    feedback.mks_status = motor->mks_status;
    feedback.can_error_count = motor->can_error_count;
    ret = rtpa_mks_servo_can_read_position(&motor->cfg, &feedback);
    motor->last_result = rtpa_stepper_result_from_ret(ret);
    motor->last_error = (ret == RT_EOK) ? 0U : (rt_uint32_t)(-ret);
    if (ret == RT_EOK)
    {
        rt_int64_t logical_counts =
            rtpa_stepper_motor_to_logical_counts(motor_id, feedback.actual_position_counts);
        if (!rtpa_stepper_linear_feedback_guard_locked(motor_id,
                                                       logical_counts,
                                                       "read-pos"))
        {
            motor->last_result = RTPA_STEPPER_RESULT_HW_ERROR;
            motor->last_error = RTPA_STEPPER_RESULT_HW_ERROR;
            rtpa_stepper_status_write(motor_id);
            return motor->last_result;
        }
        motor->actual_position_counts = logical_counts;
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

rt_uint32_t rtpa_stepper_exec_cmd(const struct rtpa_stepper_cmd *cmd)
{
    struct rtpa_stepper_block *block = rtpa_stepper_block();
    rt_uint32_t result;

    if (cmd == RT_NULL)
    {
        return RTPA_STEPPER_RESULT_BAD_PARAM;
    }

    rtpa_stepper_lock();
    result = rtpa_stepper_process_cmd_locked(cmd);
    if (block != RT_NULL)
    {
        block->last_result = result;
        block->last_error = (result == RTPA_STEPPER_RESULT_OK) ? 0U : result;
        rtpa_stepper_status_write_all();
    }
    rtpa_stepper_unlock();

    return result;
}

static rt_uint32_t rtpa_stepper_process_cmd_locked(const struct rtpa_stepper_cmd *cmd)
{
    rt_uint32_t result = RTPA_STEPPER_RESULT_OK;
    rt_uint32_t i;
    rt_int64_t counts;

    if ((cmd->motor < RTPA_STEPPER_MOTOR_COUNT) &&
        g_motors[cmd->motor].recovering)
    {
        return RTPA_STEPPER_RESULT_BUSY;
    }
    if (cmd->motor == RTPA_STEPPER_MOTOR_ALL)
    {
        for (i = 0; i < RTPA_STEPPER_MOTOR_COUNT; i++)
        {
            if (g_motors[i].recovering)
            {
                return RTPA_STEPPER_RESULT_BUSY;
            }
        }
    }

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
            rtpa_stepper_lock();
            if (g_motors[motor_id].moving)
            {
                rtpa_stepper_fail_motion_locked(motor_id,
                                                RTPA_STEPPER_RESULT_HW_ERROR);
                rtpa_stepper_status_write(motor_id);
            }
            last_result = g_motors[motor_id].last_result;
            rtpa_stepper_unlock();
            return (last_result == RTPA_STEPPER_RESULT_OK) ?
                   RTPA_STEPPER_RESULT_HW_ERROR :
                   last_result;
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
        if (g_motors[i].recovering)
        {
            continue;
        }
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
        g_motors[i].recovering = RT_FALSE;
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
        g_motors[i].turntable_blind_move = RT_FALSE;
        g_motors[i].turntable_blind_wait_ms = 0U;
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

    if (!rtpa_motion_external_motion_allowed())
    {
        return RTPA_STEPPER_RESULT_BUSY;
    }

    if (motor_id >= RTPA_STEPPER_MOTOR_COUNT)
    {
        return RTPA_STEPPER_RESULT_BAD_MOTOR;
    }

    motor = &g_motors[motor_id];
    if (motor->moving || motor->homing)
    {
        motor->last_result = RTPA_STEPPER_RESULT_BUSY;
        motor->last_error = RTPA_STEPPER_RESULT_BUSY;
        rtpa_stepper_status_write(motor_id);
        return RTPA_STEPPER_RESULT_BUSY;
    }

    if (rtpa_stepper_linear_motion_preflight_locked(motor_id, "dual-move-preflight") !=
        RTPA_STEPPER_RESULT_OK)
    {
        return RTPA_STEPPER_RESULT_HW_ERROR;
    }

    if (rtpa_stepper_prepare_motor_locked(motor_id, RTPA_MKS_DEFAULT_BITRATE) != RTPA_STEPPER_RESULT_OK)
    {
        return RTPA_STEPPER_RESULT_HW_ERROR;
    }

    ret = (int)rtpa_stepper_low_height_gimbal_guard_locked(motor_id,
                                                           motor->actual_position_counts + counts,
                                                           "dual-move");
    if (ret != (int)RTPA_STEPPER_RESULT_OK)
    {
        motor->last_result = (rt_uint32_t)ret;
        motor->last_error = (rt_uint32_t)ret;
        rtpa_stepper_status_write(motor_id);
        return (rt_uint32_t)ret;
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
        rt_int64_t logical_counts =
            rtpa_stepper_motor_to_logical_counts(axis->motor_id,
                                                 feedback.actual_position_counts);
        if (!rtpa_stepper_linear_feedback_guard_locked(axis->motor_id,
                                                       logical_counts,
                                                       "dual-feedback"))
        {
            motor->feedback_fail_count++;
            axis->feedback_fail_count++;
            motor->last_error = RTPA_STEPPER_RESULT_HW_ERROR;
        }
        else
        {
            motor->actual_position_counts = logical_counts;
            motor->feedback_fail_count = 0U;
            axis->feedback_fail_count = 0U;
            state->position_ok = RT_TRUE;
            state->actual_counts = motor->actual_position_counts;
            state->delta_counts = axis->target_counts - motor->actual_position_counts;
        }
        motor->mks_status = feedback.mks_status;
        motor->can_error_count = feedback.can_error_count;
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
        rt_int64_t logical_counts =
            rtpa_stepper_motor_to_logical_counts(axis->motor_id,
                                                 feedback.actual_position_counts);
        if (!rtpa_stepper_linear_feedback_guard_locked(axis->motor_id,
                                                       logical_counts,
                                                       "dual-position"))
        {
            motor->feedback_fail_count++;
            axis->feedback_fail_count++;
            motor->last_error = RTPA_STEPPER_RESULT_HW_ERROR;
        }
        else
        {
            motor->actual_position_counts = logical_counts;
            motor->feedback_fail_count = 0U;
            axis->feedback_fail_count = 0U;
            state->position_ok = RT_TRUE;
            state->actual_counts = motor->actual_position_counts;
            state->delta_counts = axis->target_counts - motor->actual_position_counts;
        }
        motor->mks_status = feedback.mks_status;
        motor->can_error_count = feedback.can_error_count;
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
    ret = rtpa_stepper_enable_checked_locked(axis->motor_id, "dual-recover-enable");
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
    ret = rtpa_stepper_enable_checked_locked(axis->motor_id, "dual-resume-enable");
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

static void mks_linear_diag_sync_position_locked(struct rtpa_stepper_motor *motor,
                                                 const struct rtpa_mks_motor_feedback *feedback)
{
    rt_int64_t logical_counts;

    if ((motor == RT_NULL) || (feedback == RT_NULL))
    {
        return;
    }

    logical_counts = rtpa_stepper_motor_to_logical_counts(RTPA_STEPPER_MOTOR_LINEAR,
                                                          feedback->actual_position_counts);
    if (!rtpa_stepper_linear_feedback_guard_locked(RTPA_STEPPER_MOTOR_LINEAR,
                                                   logical_counts,
                                                   "linear-diag"))
    {
        return;
    }

    motor->actual_position_counts = logical_counts;
    motor->target_position_counts = logical_counts;
    motor->mks_status = feedback->mks_status;
    motor->can_error_count = feedback->can_error_count;
    motor->feedback_fail_count = 0U;
    rtpa_stepper_status_write(RTPA_STEPPER_MOTOR_LINEAR);
}

static int mks_linear_diag_move(rt_bool_t absolute, rt_int32_t delta_um)
{
    struct rtpa_stepper_motor *motor = &g_motors[RTPA_STEPPER_MOTOR_LINEAR];
    struct rtpa_mks_motor_feedback before;
    struct rtpa_mks_motor_feedback after;
    rt_int64_t delta_counts;
    rt_int64_t command_counts;
    rt_uint8_t status = 0U;
    int ret;

    if (!rtpa_motion_external_motion_allowed())
    {
        rt_kprintf("mks linear diag: linkage busy\n");
        return -RT_EBUSY;
    }
    int after_ret;

    if ((delta_um > RTPA_MKS_LINEAR_DIAG_MAX_UM) ||
        (delta_um < -RTPA_MKS_LINEAR_DIAG_MAX_UM) ||
        (delta_um == 0))
    {
        rt_kprintf("usage: mks_f4diag1 [DELTA_UM] or mks_f5diag1 [DELTA_UM], range=-5000..5000 nonzero\n");
        return 0;
    }

    rtpa_stepper_lock();
    if (motor->moving || motor->homing)
    {
        rt_kprintf("mks linear diag busy: moving=%u homing=%u\n",
                   motor->moving ? 1U : 0U,
                   motor->homing ? 1U : 0U);
        rtpa_stepper_unlock();
        return 0;
    }

    if (rtpa_stepper_linear_motion_preflight_locked(RTPA_STEPPER_MOTOR_LINEAR,
                                                    "linear-diag-preflight") !=
        RTPA_STEPPER_RESULT_OK)
    {
        rt_kprintf("mks linear diag blocked by hardware preflight\n");
        rtpa_stepper_unlock();
        return 0;
    }

    ret = (int)rtpa_stepper_hw_init_locked(motor->cfg.can_bitrate);
    if (ret != (int)RTPA_STEPPER_RESULT_OK)
    {
        rt_kprintf("mks linear diag CAN init failed result=%d\n", ret);
        rtpa_stepper_unlock();
        return 0;
    }

    ret = rtpa_mks_servo_can_set_reply_mode(&motor->cfg, RT_TRUE, RT_FALSE);
    if (ret == RT_EOK)
    {
        ret = rtpa_stepper_enable_checked_locked(RTPA_STEPPER_MOTOR_LINEAR,
                                                 "linear-diag-enable");
    }
    if (ret == RT_EOK)
    {
        ret = rtpa_mks_servo_can_set_work_mode(&motor->cfg, RTPA_MKS_WORK_MODE_SR_VFOC);
    }
    if (ret == RT_EOK)
    {
        ret = rtpa_mks_servo_can_set_sync_enabled(&motor->cfg, RT_FALSE);
    }
    if (ret != RT_EOK)
    {
        rt_kprintf("mks linear diag prepare failed ret=%d\n", ret);
        rtpa_stepper_unlock();
        return 0;
    }

    rt_memset(&before, 0, sizeof(before));
    ret = rtpa_mks_servo_can_read_position(&motor->cfg, &before);
    if (ret != RT_EOK)
    {
        rt_kprintf("mks linear diag read-before failed ret=%d\n", ret);
        rtpa_stepper_unlock();
        return 0;
    }

    delta_counts = rtpa_mks_linear_um_to_counts(delta_um);
    command_counts = absolute ?
                     (before.actual_position_counts +
                      rtpa_stepper_logical_to_motor_counts(RTPA_STEPPER_MOTOR_LINEAR,
                                                           delta_counts)) :
                     rtpa_stepper_logical_to_motor_counts(RTPA_STEPPER_MOTOR_LINEAR,
                                                          delta_counts);

    ret = rtpa_mks_servo_can_move_start(&motor->cfg,
                                        absolute,
                                        command_counts,
                                        g_mks_speed_rpm,
                                        &status);
    rt_kprintf("mks linear %s diag: delta_um=%d",
               absolute ? "F5" : "F4",
               (int)delta_um);
    rtpa_stepper_print_i64_hex("before_raw", before.actual_position_counts);
    rtpa_stepper_print_i64_hex("command", command_counts);
    rt_kprintf(" ret=%d status=%u\n", ret, (unsigned)status);

    rt_thread_mdelay((ret == RT_EOK) ? RTPA_MKS_LINEAR_DIAG_SETTLE_MS : 100U);
    rt_memset(&after, 0, sizeof(after));
    after_ret = rtpa_mks_servo_can_read_position(&motor->cfg, &after);
    if (after_ret == RT_EOK)
    {
        rt_int64_t moved_counts = after.actual_position_counts - before.actual_position_counts;

        mks_linear_diag_sync_position_locked(motor, &after);
        rt_kprintf("mks linear %s diag feedback:",
                   absolute ? "F5" : "F4");
        rtpa_stepper_print_i64_hex("after_raw", after.actual_position_counts);
        rtpa_stepper_print_i64_hex("moved_raw", moved_counts);
        rt_kprintf(" moved_um=%d\n",
                   (int)rtpa_mks_linear_counts_to_um(
                       rtpa_stepper_motor_to_logical_counts(RTPA_STEPPER_MOTOR_LINEAR,
                                                            moved_counts)));
    }
    else
    {
        motor->can_error_count++;
        rt_kprintf("mks linear %s diag read-after failed ret=%d\n",
                   absolute ? "F5" : "F4",
                   after_ret);
    }

    rtpa_stepper_unlock();
    return 0;
}

static int mks_f4diag1(int argc, char **argv)
{
    rt_int32_t delta_um = 1000;

    if (argc >= 2)
    {
        delta_um = rtpa_parse_i32(argv[1], 1000);
    }
    return mks_linear_diag_move(RT_FALSE, delta_um);
}
MSH_CMD_EXPORT(mks_f4diag1, diagnose MKS node2 F4 relative move status);

static int mks_f5diag1(int argc, char **argv)
{
    rt_int32_t delta_um = 1000;

    if (argc >= 2)
    {
        delta_um = rtpa_parse_i32(argv[1], 1000);
    }
    return mks_linear_diag_move(RT_TRUE, delta_um);
}
MSH_CMD_EXPORT(mks_f5diag1, diagnose MKS node2 F5 absolute move status);

static int mks_zero_diag1(int argc, char **argv)
{
    struct rtpa_stepper_motor *motor = &g_motors[RTPA_STEPPER_MOTOR_LINEAR];
    struct rtpa_mks_motor_feedback before;
    struct rtpa_mks_motor_feedback after;
    rt_uint8_t status = 0U;
    int ret;
    int after_ret;

    (void)argc;
    (void)argv;

    rtpa_stepper_lock();
    if (motor->moving || motor->homing)
    {
        rt_kprintf("mks zero diag1 busy: moving=%u homing=%u\n",
                   motor->moving ? 1U : 0U,
                   motor->homing ? 1U : 0U);
        rtpa_stepper_unlock();
        return 0;
    }

    if (rtpa_stepper_linear_motion_preflight_locked(RTPA_STEPPER_MOTOR_LINEAR,
                                                    "zero-diag-preflight") !=
        RTPA_STEPPER_RESULT_OK)
    {
        rt_kprintf("mks zero diag1 blocked by hardware preflight\n");
        rtpa_stepper_unlock();
        return 0;
    }

    ret = (int)rtpa_stepper_hw_init_locked(motor->cfg.can_bitrate);
    if (ret != (int)RTPA_STEPPER_RESULT_OK)
    {
        rt_kprintf("mks zero diag1 CAN init failed result=%d\n", ret);
        rtpa_stepper_unlock();
        return 0;
    }

    ret = rtpa_mks_servo_can_set_reply_mode(&motor->cfg, RT_TRUE, RT_FALSE);
    if (ret == RT_EOK)
    {
        ret = rtpa_stepper_enable_checked_locked(RTPA_STEPPER_MOTOR_LINEAR,
                                                 "zero-diag-enable");
    }
    if (ret == RT_EOK)
    {
        ret = rtpa_mks_servo_can_set_work_mode(&motor->cfg, RTPA_MKS_WORK_MODE_SR_VFOC);
    }
    if (ret == RT_EOK)
    {
        ret = rtpa_mks_servo_can_set_sync_enabled(&motor->cfg, RT_FALSE);
    }
    if (ret != RT_EOK)
    {
        rt_kprintf("mks zero diag1 prepare failed ret=%d\n", ret);
        rtpa_stepper_unlock();
        return 0;
    }

    rt_memset(&before, 0, sizeof(before));
    ret = rtpa_mks_servo_can_read_position(&motor->cfg, &before);
    if (ret != RT_EOK)
    {
        rt_kprintf("mks zero diag1 read-before failed ret=%d\n", ret);
        rtpa_stepper_unlock();
        return 0;
    }

    ret = rtpa_mks_servo_can_set_zero_status(&motor->cfg, &status);
    rt_thread_mdelay(100U);
    rt_memset(&after, 0, sizeof(after));
    after_ret = rtpa_mks_servo_can_read_position(&motor->cfg, &after);

    rt_kprintf("mks zero diag1:");
    rtpa_stepper_print_i64_hex("before_raw", before.actual_position_counts);
    rt_kprintf(" ret=%d status=%u", ret, (unsigned)status);
    if (after_ret == RT_EOK)
    {
        rtpa_stepper_print_i64_hex("after_raw", after.actual_position_counts);
        rt_kprintf("\n");
        mks_linear_diag_sync_position_locked(motor, &after);
    }
    else
    {
        rt_kprintf(" read-after-ret=%d\n", after_ret);
        motor->can_error_count++;
    }

    if ((ret == RT_EOK) && (status == 1U) && (after_ret == RT_EOK))
    {
        motor->zero_valid = RT_TRUE;
        motor->last_result = RTPA_STEPPER_RESULT_OK;
        motor->last_error = 0U;
    }
    else
    {
        motor->last_result = RTPA_STEPPER_RESULT_HW_ERROR;
        motor->last_error = RTPA_STEPPER_RESULT_HW_ERROR;
    }
    rtpa_stepper_status_write(RTPA_STEPPER_MOTOR_LINEAR);
    rtpa_stepper_unlock();
    return 0;
}
MSH_CMD_EXPORT(mks_zero_diag1, diagnose MKS node2 92 set-zero status);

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

static int mks_force_clear_axis(rt_uint32_t motor)
{
    struct rtpa_stepper_motor *axis;
    rt_uint32_t prepare_result;
    int clear_ret;
    int enable_ret;
    int mode_ret = -RT_ERROR;
    int sync_ret = -RT_ERROR;

    if (motor >= RTPA_STEPPER_MOTOR_COUNT)
    {
        rt_kprintf("usage: mks_force_clear<0|1>\n");
        return 0;
    }

    rtpa_stepper_lock();
    axis = &g_motors[motor];
    if (axis->moving || axis->homing)
    {
        rt_kprintf("mks_force_clear%u busy: moving=%u homing=%u\n",
                   (unsigned)motor,
                   axis->moving ? 1U : 0U,
                   axis->homing ? 1U : 0U);
        rtpa_stepper_unlock();
        return 0;
    }

    prepare_result = rtpa_stepper_hw_init_locked(axis->cfg.can_bitrate);
    if (prepare_result != RTPA_STEPPER_RESULT_OK)
    {
        rt_kprintf("mks_force_clear%u prepare failed result=%u\n",
                   (unsigned)motor,
                   (unsigned)prepare_result);
        rtpa_stepper_unlock();
        return 0;
    }

    clear_ret = rtpa_mks_servo_can_clear_stall(&axis->cfg);
    rt_thread_mdelay(RTPA_MKS_STALL_RECOVER_SETTLE_MS);
    enable_ret = rtpa_stepper_enable_checked_locked(motor, "force-clear-enable");
    if (enable_ret == RT_EOK)
    {
        mode_ret = rtpa_mks_servo_can_set_work_mode(&axis->cfg, RTPA_MKS_WORK_MODE_SR_VFOC);
    }
    if (mode_ret == RT_EOK)
    {
        sync_ret = rtpa_mks_servo_can_set_sync_enabled(&axis->cfg, RT_FALSE);
    }

    if ((clear_ret == RT_EOK) &&
        (enable_ret == RT_EOK) &&
        (mode_ret == RT_EOK) &&
        (sync_ret == RT_EOK))
    {
        axis->enabled = RT_TRUE;
        axis->initialized = RT_TRUE;
        axis->stall_status = 0U;
        axis->mks_status = 0U;
        axis->feedback_fail_count = 0U;
        axis->recover_fail_count = 0U;
        axis->last_result = RTPA_STEPPER_RESULT_OK;
        axis->last_error = RTPA_STEPPER_RESULT_OK;
    }
    else
    {
        axis->can_error_count++;
        axis->initialized = RT_FALSE;
        axis->last_result = RTPA_STEPPER_RESULT_HW_ERROR;
        axis->last_error = RTPA_STEPPER_RESULT_HW_ERROR;
    }
    rtpa_stepper_status_write(motor);
    rtpa_stepper_unlock();

    rt_kprintf("mks_force_clear%u clear_ret=%d enable_ret=%d mode_ret=%d sync_ret=%d\n",
               (unsigned)motor,
               clear_ret,
               enable_ret,
               mode_ret,
               sync_ret);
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

static int mks_stallraw1(int argc, char **argv)
{
    rt_uint8_t status = 0U;
    int ret;

    (void)argc;
    (void)argv;
    ret = rtpa_mks_servo_can_read_stall_diagnostic(
        &g_motors[RTPA_STEPPER_MOTOR_LINEAR].cfg,
        &status);
    rt_kprintf("mks_stallraw1 ret=%d status=%u\n", ret, (unsigned)status);
    return 0;
}
MSH_CMD_EXPORT(mks_stallraw1, diagnose MKS node2 raw 3EH response);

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

static int mks_force_clear1(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return mks_force_clear_axis(1U);
}
MSH_CMD_EXPORT(mks_force_clear1, force clear MKS node2 driver stall/error);

static int mks_safe_recover1(int argc, char **argv)
{
    struct rtpa_stepper_motor *axis;
    struct rtpa_mks_motor_cfg cfg;
    rt_uint8_t run_status = 0U;
    rt_uint8_t stall_before = 0U;
    rt_uint8_t stall_after = 0U;
    rt_uint8_t enabled_status = 0U;
    rt_uint8_t post_disable_status = 0U;
    rt_int32_t error_counts = 0;
    rt_int32_t error_after_counts = 0;
    rt_int64_t error_magnitude = 0;
    rt_int64_t error_after_magnitude = 0;
    int run_ret = -RT_ERROR;
    int transaction_ret = -RT_ERROR;
    int init_ret = -RT_ERROR;
    int error_ret = -RT_ERROR;
    int stall_before_ret = -RT_ERROR;
    int clear_ret = RT_EOK;
    int stall_after_ret = -RT_ERROR;
    int enable_ret = -RT_ERROR;
    int mode_ret = -RT_ERROR;
    int sync_ret = -RT_ERROR;
    int enable_status_ret = -RT_ERROR;
    int error_after_ret = -RT_ERROR;
    int disable_ret = -RT_ERROR;
    int post_disable_status_ret = -RT_ERROR;
    const char *failure_stage = "preflight";
    rt_bool_t success = RT_FALSE;
    rt_bool_t cancelled = RT_FALSE;
    rt_bool_t transport_failure = RT_FALSE;
    rt_bool_t transaction_held = RT_FALSE;
    rt_uint32_t recovery_generation = 0U;

    (void)argc;
    (void)argv;

    rtpa_stepper_lock();
    axis = &g_motors[RTPA_STEPPER_MOTOR_LINEAR];
    if (axis->moving || axis->homing || axis->recovering)
    {
        rt_kprintf("mks_safe_recover1 result=%d stage=busy moving=%u homing=%u recovering=%u\n",
                   -RT_EBUSY,
                   axis->moving ? 1U : 0U,
                   axis->homing ? 1U : 0U,
                   axis->recovering ? 1U : 0U);
        rtpa_stepper_unlock();
        return -RT_EBUSY;
    }

    axis->recovering = RT_TRUE;
    recovery_generation = ++axis->recovery_generation;
    axis->zero_valid = RT_FALSE;
    axis->initialized = RT_FALSE;
    axis->last_result = RTPA_STEPPER_RESULT_BUSY;
    axis->last_error = RTPA_STEPPER_RESULT_BUSY;
    rtpa_stepper_status_write(RTPA_STEPPER_MOTOR_LINEAR);
    cfg = axis->cfg;
    rtpa_stepper_unlock();

    transaction_ret = rtpa_mks_servo_can_transaction_begin();
    if (transaction_ret != RT_EOK)
    {
        failure_stage = "transaction";
        transport_failure = RT_TRUE;
        goto finalize;
    }
    transaction_held = RT_TRUE;

    init_ret = rtpa_mks_servo_can_init(cfg.can_bitrate);
    if (init_ret != RT_EOK)
    {
        failure_stage = "prepare";
        transport_failure = RT_TRUE;
        goto finalize;
    }

    run_ret = rtpa_mks_servo_can_read_run_status(&cfg, &run_status);
    error_ret = rtpa_mks_servo_can_read_position_error(&cfg, &error_counts);
    error_magnitude = (error_counts < 0) ? -(rt_int64_t)error_counts :
                                          (rt_int64_t)error_counts;
    stall_before_ret = rtpa_mks_servo_can_read_stall_status(&cfg, &stall_before);
    if ((run_ret != RT_EOK) || (error_ret != RT_EOK) ||
        (stall_before_ret != RT_EOK))
    {
        transport_failure = RT_TRUE;
    }

    if ((run_ret != RT_EOK) || (run_status != RTPA_MKS_RUN_STATUS_STOPPED) ||
        (error_ret != RT_EOK) ||
        (error_magnitude > (rt_int64_t)RTPA_MKS_LINEAR_SAFE_RECOVER_ERROR_LIMIT) ||
        (stall_before_ret != RT_EOK))
    {
        failure_stage = "preflight";
        goto finalize;
    }

    if (stall_before != 0U)
    {
        failure_stage = "clear-stall";
        clear_ret = rtpa_mks_servo_can_clear_stall(&cfg);
        if (clear_ret != RT_EOK)
        {
            transport_failure = RT_TRUE;
        }
        if (clear_ret == RT_EOK)
        {
            rt_thread_mdelay(RTPA_MKS_STALL_RECOVER_SETTLE_MS);
        }
    }

    if (clear_ret == RT_EOK)
    {
        failure_stage = "verify-stall-clear";
        stall_after_ret = rtpa_mks_servo_can_read_stall_status(&cfg, &stall_after);
        if (stall_after_ret != RT_EOK)
        {
            transport_failure = RT_TRUE;
        }
    }
    if ((stall_after_ret == RT_EOK) && (stall_after == 0U))
    {
        failure_stage = "enable";
        enable_ret = rtpa_mks_servo_can_enable(&cfg, RT_TRUE);
        if (enable_ret != RT_EOK)
        {
            transport_failure = RT_TRUE;
        }
    }
    if (enable_ret == RT_EOK)
    {
        failure_stage = "work-mode";
        mode_ret = rtpa_mks_servo_can_set_work_mode(&cfg, RTPA_MKS_WORK_MODE_SR_VFOC);
        if (mode_ret != RT_EOK)
        {
            transport_failure = RT_TRUE;
        }
    }
    if (mode_ret == RT_EOK)
    {
        failure_stage = "sync-mode";
        sync_ret = rtpa_mks_servo_can_set_sync_enabled(&cfg, RT_FALSE);
        if (sync_ret != RT_EOK)
        {
            transport_failure = RT_TRUE;
        }
    }
    if (sync_ret == RT_EOK)
    {
        failure_stage = "verify-enable";
        enable_status_ret = rtpa_mks_servo_can_read_enable_status(&cfg, &enabled_status);
        if (enable_status_ret != RT_EOK)
        {
            transport_failure = RT_TRUE;
        }
    }
    if ((enable_status_ret == RT_EOK) && (enabled_status != 0U))
    {
        failure_stage = "verify-error";
        error_after_ret = rtpa_mks_servo_can_read_position_error(&cfg, &error_after_counts);
        if (error_after_ret != RT_EOK)
        {
            transport_failure = RT_TRUE;
        }
        error_after_magnitude = (error_after_counts < 0) ? -(rt_int64_t)error_after_counts :
                                                          (rt_int64_t)error_after_counts;
    }

    success = (clear_ret == RT_EOK) &&
              (stall_after_ret == RT_EOK) &&
              (stall_after == 0U) &&
              (enable_ret == RT_EOK) &&
              (mode_ret == RT_EOK) &&
              (sync_ret == RT_EOK) &&
              (enable_status_ret == RT_EOK) &&
              (enabled_status != 0U) &&
              (error_after_ret == RT_EOK) &&
              (error_after_magnitude <=
               (rt_int64_t)RTPA_MKS_LINEAR_SAFE_RECOVER_ERROR_LIMIT);

finalize:
    if (!success)
    {
        if (transaction_held)
        {
            disable_ret = rtpa_mks_servo_can_enable(&cfg, RT_FALSE);
            if (disable_ret != RT_EOK)
            {
                transport_failure = RT_TRUE;
                post_disable_status_ret =
                    rtpa_mks_servo_can_read_enable_status(&cfg, &post_disable_status);
                if (post_disable_status_ret != RT_EOK)
                {
                    transport_failure = RT_TRUE;
                }
            }
        }
    }

    if (transaction_held)
    {
        rtpa_mks_servo_can_transaction_end();
        transaction_held = RT_FALSE;
    }

    rtpa_stepper_lock();
    axis = &g_motors[RTPA_STEPPER_MOTOR_LINEAR];
    if (axis->recovery_generation != recovery_generation)
    {
        cancelled = RT_TRUE;
        success = RT_FALSE;
        failure_stage = "cancelled";
    }
    if (init_ret == RT_EOK)
    {
        g_stepper_hw_ready = RT_TRUE;
    }
    axis->recovering = RT_FALSE;
    axis->zero_valid = RT_FALSE;
    if (cancelled)
    {
        axis->recover_fail_count++;
    }
    else if (success)
    {
        axis->enabled = RT_TRUE;
        axis->initialized = RT_TRUE;
        axis->stall_status = 0U;
        axis->mks_status = 0U;
        axis->feedback_fail_count = 0U;
        axis->recover_fail_count = 0U;
        axis->recover_count++;
        axis->last_result = RTPA_STEPPER_RESULT_OK;
        axis->last_error = RTPA_STEPPER_RESULT_OK;
        failure_stage = "complete";
    }
    else
    {
        if (transport_failure)
        {
            axis->can_error_count++;
        }
        if (disable_ret == RT_EOK)
        {
            axis->enabled = RT_FALSE;
        }
        else if (post_disable_status_ret == RT_EOK)
        {
            axis->enabled = (post_disable_status != 0U) ? RT_TRUE : RT_FALSE;
        }
        else if (enable_status_ret == RT_EOK)
        {
            axis->enabled = (enabled_status != 0U) ? RT_TRUE : RT_FALSE;
        }
        axis->initialized = RT_FALSE;
        axis->stall_status = (stall_after_ret == RT_EOK) ? stall_after : stall_before;
        axis->mks_status = axis->stall_status;
        axis->recover_fail_count++;
        axis->last_result = RTPA_STEPPER_RESULT_HW_ERROR;
        axis->last_error = RTPA_STEPPER_RESULT_HW_ERROR;
    }
    rtpa_stepper_status_write(RTPA_STEPPER_MOTOR_LINEAR);
    rtpa_stepper_unlock();

    rt_kprintf("mks_safe_recover1 result=%d success=%u stage=%s tx_ret=%d init_ret=%d "
               "run_ret=%d run=%u error_ret=%d",
               success ? RT_EOK : -RT_ERROR,
               success ? 1U : 0U,
               failure_stage,
               transaction_ret,
               init_ret,
               run_ret,
               (unsigned)run_status,
               error_ret);
    rtpa_stepper_print_i32_line_value("error_raw", error_counts);
    rt_kprintf(" stall_before_ret=%d stall_before=%u clear_ret=%d "
               "stall_after_ret=%d stall_after=%u enable_ret=%d mode_ret=%d sync_ret=%d "
               "enable_status_ret=%d enabled=%u error_after_ret=%d",
               stall_before_ret,
               (unsigned)stall_before,
               clear_ret,
               stall_after_ret,
               (unsigned)stall_after,
               enable_ret,
               mode_ret,
               sync_ret,
               enable_status_ret,
               (unsigned)enabled_status,
               error_after_ret);
    rtpa_stepper_print_i32_line_value("error_after_raw", error_after_counts);
    rt_kprintf(" disable_ret=%d post_disable_status_ret=%d post_disable_status=%u "
               "zero_valid=0\n",
               disable_ret,
               post_disable_status_ret,
               (unsigned)post_disable_status);
    return success ? RT_EOK : -RT_ERROR;
}
MSH_CMD_EXPORT(mks_safe_recover1, safely recover MKS node2 only after strict readback gates);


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

static rt_uint32_t mks_wait_axis_result(rt_uint32_t motor, rt_uint32_t timeout_ms)
{
    rt_uint32_t result;

    result = rtpa_stepper_wait_motion_done(motor, timeout_ms);
    if (result != RTPA_STEPPER_RESULT_OK)
    {
        rt_kprintf("mks%u wait: result=%u\n", (unsigned)motor, (unsigned)result);
    }
    mks_print_axis_result(motor);
    return result;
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
    if (argc < 2)
    {
        rt_kprintf("usage: mks_pulse0 PULSES\n");
        return 0;
    }

    rt_kprintf("mks_pulse0 disabled: 0xFD pulse-relative command is not used in the stable build\n");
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
    rt_uint32_t result;

    (void)argc;
    (void)argv;
    rt_memset(&cmd, 0, sizeof(cmd));
    cmd.motor = 1U;
    cmd.accel = RTPA_STEPPER_HOME_DIR_DEFAULT;
    cmd.home_current_ma = g_mks_linear_home_current_ma;
    cmd.home_offset_counts = g_mks_linear_home_retrace_counts;
    cmd.timeout_ms = RTPA_MKS_LINEAR_HOME_TIMEOUT_MS;
    rtpa_stepper_lock();
    result = rtpa_stepper_home_locked(&cmd);
    rtpa_stepper_unlock();
    if (result != RTPA_STEPPER_RESULT_OK)
    {
        return (int)result;
    }
    return (int)mks_wait_axis_result(1U, RTPA_MKS_LINEAR_HOME_TIMEOUT_MS);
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

static int mks_home_read1(int argc, char **argv)
{
    rt_uint8_t param[6] = {0};
    rt_uint32_t param_len = 0U;
    rt_int32_t return_counts = 0;
    rt_uint32_t current_ma = 0U;
    int ret;

    (void)argc;
    (void)argv;

    rtpa_stepper_lock();
    ret = rtpa_mks_servo_can_read_config(&g_motors[1].cfg,
                                         0x94U,
                                         param,
                                         sizeof(param),
                                         &param_len);
    rtpa_stepper_unlock();

    rt_kprintf("mks_home_read1 ret=%d len=%u", ret, (unsigned)param_len);
    if ((ret == RT_EOK) && (param_len == 2U) &&
        (param[0] == 0xFFU) && (param[1] == 0xFFU))
    {
        rt_kprintf(" unsupported=1");
    }
    else if ((ret == RT_EOK) && (param_len == 6U))
    {
        return_counts = (rt_int32_t)(((rt_uint32_t)param[0] << 24) |
                                     ((rt_uint32_t)param[1] << 16) |
                                     ((rt_uint32_t)param[2] << 8) |
                                     (rt_uint32_t)param[3]);
        current_ma = ((rt_uint32_t)param[4] << 8) | (rt_uint32_t)param[5];
        rt_kprintf(" return_counts=%d current_ma=%u",
                   (int)return_counts,
                   (unsigned)current_ma);
    }
    else if (ret == RT_EOK)
    {
        rt_kprintf(" unexpected_length=1");
    }
    rt_kprintf("\n");
    return 0;
}
MSH_CMD_EXPORT(mks_home_read1, read MKS node2 94H return distance and home current);

static int mks_home_limit_once1(int argc, char **argv)
{
    rt_int64_t return_counts;
    rt_uint32_t current_ma;
    rt_uint32_t timeout_ms;
    rt_uint8_t status = 0xFFU;
    int ret;

    if (argc < 2)
    {
        rt_kprintf("usage: mks_home_limit_once1 RETURN_COUNTS [CURRENT_MA] [TIMEOUT_MS]\n");
        return 0;
    }

    return_counts = (rt_int64_t)strtoll(argv[1], RT_NULL, 0);
    current_ma = (argc >= 3) ?
                 rtpa_parse_u32(argv[2], g_mks_linear_home_current_ma) :
                 g_mks_linear_home_current_ma;
    timeout_ms = (argc >= 4) ? rtpa_parse_u32(argv[3], 5000U) : 5000U;
    if ((current_ma > RTPA_MKS_MAX_HOME_CURRENT_MA) ||
        (timeout_ms < 100U) || (timeout_ms > 30000U))
    {
        rt_kprintf("usage: CURRENT_MA <= %u, TIMEOUT_MS 100..30000\n",
                   (unsigned)RTPA_MKS_MAX_HOME_CURRENT_MA);
        return 0;
    }

    rtpa_stepper_lock();
    ret = rtpa_mks_servo_can_set_home_limit_once(&g_motors[1].cfg,
                                                 return_counts,
                                                 current_ma,
                                                 timeout_ms,
                                                 &status);
    rtpa_stepper_unlock();
    rt_kprintf("mks_home_limit_once1 ret=%d status=%u; run mks_home_read1 next\n",
               ret,
               (unsigned)status);
    return 0;
}
MSH_CMD_EXPORT(mks_home_limit_once1, write MKS node2 94H once without retry or CAN recovery);

static int mks_reboot_axis(rt_uint32_t motor)
{
    int ret;

    rtpa_stepper_lock();
    ret = rtpa_mks_servo_can_reboot(&g_motors[motor].cfg);
    rtpa_stepper_unlock();
    rt_kprintf("mks_reboot%u ret=%d; wait for driver startup before next command\n",
               (unsigned)motor,
               ret);
    return 0;
}

static int mks_reboot0(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return mks_reboot_axis(RTPA_STEPPER_MOTOR_TURNTABLE);
}
MSH_CMD_EXPORT(mks_reboot0, soft reboot MKS node1 without changing Linux or AMP);

static int mks_reboot1(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return mks_reboot_axis(RTPA_STEPPER_MOTOR_LINEAR);
}
MSH_CMD_EXPORT(mks_reboot1, soft reboot MKS node2 without changing Linux or AMP);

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

static int mks_can_reopen500(int argc, char **argv)
{
    int ret;

    (void)argc;
    (void)argv;

    ret = rtpa_mks_servo_can_reset(RTPA_MKS_DEFAULT_BITRATE);
    rt_kprintf("mks_can_reopen500 ret=%d\n", ret);
    return 0;
}
MSH_CMD_EXPORT(mks_can_reopen500, hard-reopen rk_can1 at 500 kbit/s normal mode);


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

static rt_bool_t mks_scan_parse_u32(const char *text,
                                    rt_uint32_t max_value,
                                    rt_uint32_t *value)
{
    char *end = RT_NULL;
    unsigned long parsed;

    if ((text == RT_NULL) || (value == RT_NULL) || (text[0] == '\0') ||
        (text[0] == '-'))
    {
        return RT_FALSE;
    }

    parsed = strtoul(text, &end, 0);
    if ((end == text) || (end == RT_NULL) || (*end != '\0') ||
        (parsed > (unsigned long)max_value))
    {
        return RT_FALSE;
    }

    *value = (rt_uint32_t)parsed;
    return RT_TRUE;
}

static rt_bool_t mks_scan_parse_args(int argc,
                                     char **argv,
                                     rt_uint32_t *start_id,
                                     rt_uint32_t *end_id,
                                     rt_uint32_t *timeout_ms)
{
    *start_id = 1U;
    *end_id = 16U;
    *timeout_ms = 120U;

    if (argc == 1)
    {
        return RT_TRUE;
    }
    if ((argc != 3) && (argc != 4))
    {
        return RT_FALSE;
    }
    if (!mks_scan_parse_u32(argv[1], 255U, start_id) ||
        !mks_scan_parse_u32(argv[2], 255U, end_id) ||
        (*start_id > *end_id))
    {
        return RT_FALSE;
    }
    if ((argc == 4) &&
        !mks_scan_parse_u32(argv[3], 500U, timeout_ms))
    {
        return RT_FALSE;
    }
    if ((*timeout_ms < 10U) || (*timeout_ms > 500U))
    {
        return RT_FALSE;
    }

    return RT_TRUE;
}

static int mks_scan500(int argc, char **argv)
{
    rt_uint32_t start_id;
    rt_uint32_t end_id;
    rt_uint32_t timeout_ms;
    int ret;

    if (!mks_scan_parse_args(argc, argv, &start_id, &end_id, &timeout_ms))
    {
        rt_kprintf("usage: mks_scan500 [START_ID END_ID [TIMEOUT_MS]]\n");
        rt_kprintf("       ID range=0..255, per-ID timeout=10..500 ms\n");
        return 0;
    }

    ret = rtpa_mks_servo_can_scan(RTPA_MKS_DEFAULT_BITRATE,
                                  start_id,
                                  end_id,
                                  RT_FALSE,
                                  timeout_ms);
    rt_kprintf("mks_scan500 ret=%d\n", ret);
    return 0;
}
MSH_CMD_EXPORT(mks_scan500, scan MKS IDs at 500 kbit/s with SUM-8 CRC);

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

static int mks_version1(int argc, char **argv)
{
    struct rtpa_stepper_motor *motor = &g_motors[RTPA_STEPPER_MOTOR_LINEAR];
    rt_uint8_t calibration_status = 0U;
    rt_uint8_t hardware_version = 0U;
    rt_uint32_t firmware_version = 0U;
    int ret;

    (void)argc;
    (void)argv;

    rtpa_stepper_lock();
    ret = rtpa_mks_servo_can_read_version(&motor->cfg,
                                          &calibration_status,
                                          &hardware_version,
                                          &firmware_version);
    rtpa_stepper_unlock();

    rt_kprintf("mks_version1 ret=%d cal=%u hw=%u firmware=%u.%u.%u raw=0x%06x\n",
               ret,
               (unsigned)calibration_status,
               (unsigned)hardware_version,
               (unsigned)((firmware_version >> 16) & 0xFFU),
               (unsigned)((firmware_version >> 8) & 0xFFU),
               (unsigned)(firmware_version & 0xFFU),
               (unsigned)firmware_version);
    return 0;
}
MSH_CMD_EXPORT(mks_version1, read MKS node2 hardware and firmware version);

static int mks_posraw1(int argc, char **argv)
{
    struct rtpa_mks_motor_feedback feedback;
    struct rtpa_stepper_motor *motor = &g_motors[1];
    rt_int64_t logical_counts = 0;
    int ret;

    (void)argc;
    (void)argv;

    rtpa_stepper_lock();
    feedback.actual_position_counts = 0;
    feedback.mks_status = 0U;
    feedback.can_error_count = motor->can_error_count;
    ret = rtpa_mks_servo_can_read_position(&motor->cfg, &feedback);
    if (ret == RT_EOK)
    {
        logical_counts =
            rtpa_stepper_motor_to_logical_counts(1U,
                                                 feedback.actual_position_counts);
    }
    rtpa_stepper_unlock();

    rt_kprintf("mks_posraw1 ret=%d", ret);
    if (ret == RT_EOK)
    {
        rtpa_stepper_print_i64_hex("raw_motor", feedback.actual_position_counts);
        rtpa_stepper_print_i64_hex("logical", logical_counts);
        rt_kprintf(" um=%d", (int)rtpa_mks_linear_counts_to_um(logical_counts));
    }
    rt_kprintf("\n");
    return 0;
}
MSH_CMD_EXPORT(mks_posraw1, read MKS node2 raw 31H position without changing software state);

static const char *mks_run_status_name(rt_uint8_t status)
{
    switch (status)
    {
    case 1U: return "stopped";
    case 2U: return "accelerating";
    case 3U: return "decelerating";
    case 4U: return "full-speed";
    case 5U: return "homing";
    case 6U: return "calibrating";
    default: return "query-failed-or-unknown";
    }
}

static int mks_diag1(int argc, char **argv)
{
    struct rtpa_stepper_motor *motor = &g_motors[RTPA_STEPPER_MOTOR_LINEAR];
    struct rtpa_mks_motor_feedback feedback;
    rt_uint8_t run_status = 0U;
    rt_uint8_t enable_status = 0U;
    rt_uint8_t io_status = 0U;
    rt_int32_t position_error = 0;
    rt_int32_t error_um = 0;
    rt_int64_t logical_counts = 0;
    int run_ret;
    int error_ret;
    int enable_ret;
    int io_ret;
    int position_ret;

    (void)argc;
    (void)argv;

    rtpa_stepper_lock();
    if (motor->moving || motor->homing)
    {
        rt_kprintf("mks_diag1 busy: moving=%u homing=%u\n",
                   motor->moving ? 1U : 0U,
                   motor->homing ? 1U : 0U);
        rtpa_stepper_unlock();
        return 0;
    }
    rtpa_stepper_unlock();

    run_ret = rtpa_mks_servo_can_read_run_status(&motor->cfg, &run_status);
    error_ret = rtpa_mks_servo_can_read_position_error(&motor->cfg, &position_error);
    enable_ret = rtpa_mks_servo_can_read_enable_status(&motor->cfg, &enable_status);
    io_ret = rtpa_mks_servo_can_read_io_status(&motor->cfg, &io_status);

    rt_memset(&feedback, 0, sizeof(feedback));
    position_ret = rtpa_mks_servo_can_read_position(&motor->cfg, &feedback);
    if (position_ret == RT_EOK)
    {
        logical_counts = rtpa_stepper_motor_to_logical_counts(
            RTPA_STEPPER_MOTOR_LINEAR,
            feedback.actual_position_counts);
    }
    if (error_ret == RT_EOK)
    {
        error_um = rtpa_stepper_linear_error_counts_to_um(position_error);
    }

    rt_kprintf("mks_diag1 run_ret=%d run=%u(%s) error_ret=%d",
               run_ret,
               (unsigned)run_status,
               mks_run_status_name(run_status),
               error_ret);
    rtpa_stepper_print_i32_line_value(" error_raw", position_error);
    rtpa_stepper_print_i32_line_value(" error_um", error_um);
    rt_kprintf(" enable_ret=%d enabled=%u io_ret=%d io=0x%02x in1=%u in2=%u out1=%u out2=%u position_ret=%d",
               enable_ret,
               (unsigned)enable_status,
               io_ret,
               (unsigned)io_status,
               (unsigned)(io_status & 0x01U),
               (unsigned)((io_status >> 1) & 0x01U),
               (unsigned)((io_status >> 2) & 0x01U),
               (unsigned)((io_status >> 3) & 0x01U),
               position_ret);
    if (position_ret == RT_EOK)
    {
        rtpa_stepper_print_i64_hex(" raw_motor", feedback.actual_position_counts);
        rtpa_stepper_print_i64_hex(" logical", logical_counts);
        rtpa_stepper_print_i32_line_value(" um",
                                          rtpa_mks_linear_counts_to_um(logical_counts));
    }
    rt_kprintf("\n");
    return 0;
}
MSH_CMD_EXPORT(mks_diag1, read MKS node2 run error enable IO and position status);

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
