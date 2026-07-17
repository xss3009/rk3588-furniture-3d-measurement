/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <rtthread.h>
#include <stdlib.h>

#include "rtpa_fsus_servo.h"
#include "rtpa_gimbal.h"
#include "rtpa_motion.h"
#include "rtpa_shm.h"

#ifdef RT_USING_FINSH
#include <finsh.h>
#endif

#define RTPA_GIMBAL_QUERY_MS            50U
#define RTPA_GIMBAL_IDLE_QUERY_MS       500U
#define RTPA_GIMBAL_OFFLINE_QUERY_MS    5000U
#define RTPA_GIMBAL_QUERY_FAIL_LIMIT    3U
#define RTPA_GIMBAL_INFO_MS             500U
#define RTPA_GIMBAL_TOL_MDEG            500
#define RTPA_GIMBAL_STABLE_SAMPLES     3U
#define RTPA_GIMBAL_SETTLE_RETRY_LIMIT 3U
#define RTPA_GIMBAL_SETTLE_MIN_MS      500U
#define RTPA_GIMBAL_SETTLE_PAD_MS      250U
#define RTPA_GIMBAL_SETTLE_MAX_MS      5000U
#define RTPA_GIMBAL_IDLE_HOLD_MS       600U
#define RTPA_GIMBAL_SAFE_HEIGHT_MM      20
#define RTPA_GIMBAL_SAFE_TILT_MIN_MDEG  0
#define RTPA_GIMBAL_SAFE_TILT_EPS_MDEG  5000
#define RTPA_GIMBAL_SAFE_TILT_FEEDBACK_MDEG 1000
#define RTPA_GIMBAL_SAFE_TILT_HOLD_MDEG 300
#define RTPA_GIMBAL_SAFE_PAN_LIMIT_MDEG 30000
#define RTPA_GIMBAL_PAN_WORK_MIN_MDEG  (-78000)
#define RTPA_GIMBAL_PAN_WORK_MAX_MDEG  78000
#define RTPA_GIMBAL_TILT_WORK_MIN_MDEG (-53000)
#define RTPA_GIMBAL_TILT_WORK_MAX_MDEG 83000
#define RTPA_GIMBAL_HIGH_TILT_MDEG 65000
#define RTPA_GIMBAL_HIGH_TILT_RELEASE_MDEG 60000
#define RTPA_GIMBAL_HIGH_TILT_PAN_LIMIT_MDEG 1000
#define RTPA_GIMBAL_MOVE_MIN_MS         1500U
#define RTPA_GIMBAL_MOVE_PAD_MS         2500U
#define RTPA_GIMBAL_MOVE_MAX_MS         30000U
#define RTPA_GIMBAL_RECOVER_LIMIT       3U
#define RTPA_GIMBAL_DEF_INTERVAL_MS     1000U
#define RTPA_GIMBAL_DEF_VEL_DPS         120U
#define RTPA_GIMBAL_DEF_DAMP_MW         300U
#define RTPA_GIMBAL_AXIS_FLAG_SETTLE_FAILED (1U << 8)
#define RTPA_GIMBAL_CORRECTION_MIN_MDEG 1100
#define RTPA_GIMBAL_CORRECTION_MAX_MDEG 2000
#define RTPA_GIMBAL_FULL_TURN_MDEG      360000
#define RTPA_GIMBAL_HALF_TURN_MDEG      180000

struct rtpa_gimbal_axis_rt
{
    rt_uint8_t axis;
    rt_uint8_t servo_id;
    rt_bool_t online;
    rt_bool_t enabled;
    rt_bool_t moving;
    rt_bool_t use_velocity;
    rt_bool_t target_valid;
    rt_bool_t hold_authorized;
    rt_int32_t target_mdeg;
    rt_int32_t actual_mdeg;
    rt_uint32_t speed_dps;
    rt_uint32_t last_result;
    rt_uint32_t last_error;
    rt_uint32_t error_count;
    rt_uint32_t query_fail_count;
    rt_uint32_t recover_count;
    rt_uint32_t settle_ok_count;
    rt_uint32_t settle_retry_count;
    rt_uint32_t voltage_mv;
    rt_uint32_t current_ma;
    rt_uint32_t flags;
    rt_uint32_t last_interval_ms;
    rt_uint16_t last_accel_ms;
    rt_uint16_t last_decel_ms;
    rt_uint16_t last_power_mw;
    rt_tick_t next_query_tick;
    rt_tick_t next_info_tick;
    rt_tick_t deadline_tick;
    rt_tick_t settle_check_tick;
};

static struct rt_mutex g_gimbal_lock;
static rt_bool_t g_gimbal_lock_ready = RT_FALSE;
static rt_uint32_t g_last_seq = 0U;
static struct rtpa_gimbal_axis_rt g_axes[RTPA_GIMBAL_AXIS_COUNT];

static void rtpa_gimbal_lock(void)
{
    if (g_gimbal_lock_ready)
    {
        rt_mutex_take(&g_gimbal_lock, RT_WAITING_FOREVER);
    }
}

static void rtpa_gimbal_unlock(void)
{
    if (g_gimbal_lock_ready)
    {
        rt_mutex_release(&g_gimbal_lock);
    }
}

static rt_bool_t rtpa_gimbal_axis_ok(rt_uint32_t axis)
{
    return (axis < RTPA_GIMBAL_AXIS_COUNT) ? RT_TRUE : RT_FALSE;
}

static rt_bool_t rtpa_gimbal_low_height_envelope_locked(rt_int32_t *height_um_out);

static rt_int32_t rtpa_gimbal_abs32(rt_int32_t value)
{
    return (value < 0) ? -value : value;
}

static rt_int32_t rtpa_gimbal_clamp32(rt_int32_t value, rt_int32_t min_value, rt_int32_t max_value)
{
    if (value < min_value)
    {
        return min_value;
    }
    if (value > max_value)
    {
        return max_value;
    }
    return value;
}

static rt_int32_t rtpa_gimbal_normalize_near(rt_int32_t angle_mdeg,
                                             rt_int32_t reference_mdeg)
{
    while ((angle_mdeg - reference_mdeg) > RTPA_GIMBAL_HALF_TURN_MDEG)
    {
        angle_mdeg -= RTPA_GIMBAL_FULL_TURN_MDEG;
    }
    while ((reference_mdeg - angle_mdeg) > RTPA_GIMBAL_HALF_TURN_MDEG)
    {
        angle_mdeg += RTPA_GIMBAL_FULL_TURN_MDEG;
    }
    return angle_mdeg;
}

static rt_bool_t rtpa_gimbal_low_height_tilt_near_safe_locked(const struct rtpa_gimbal_axis_rt *axis)
{
    rt_int32_t height_um = 0;

    if (axis == RT_NULL)
    {
        return RT_FALSE;
    }
    if (axis->axis != RTPA_GIMBAL_AXIS_TILT)
    {
        return RT_FALSE;
    }
    if (!rtpa_gimbal_low_height_envelope_locked(&height_um))
    {
        return RT_FALSE;
    }

    return ((axis->target_mdeg >= RTPA_GIMBAL_SAFE_TILT_MIN_MDEG) &&
            (axis->target_mdeg <= (RTPA_GIMBAL_SAFE_TILT_MIN_MDEG + RTPA_GIMBAL_TOL_MDEG)) &&
            (axis->actual_mdeg >= RTPA_GIMBAL_SAFE_TILT_MIN_MDEG) &&
            (axis->actual_mdeg <= (RTPA_GIMBAL_SAFE_TILT_MIN_MDEG +
                                   RTPA_GIMBAL_SAFE_TILT_FEEDBACK_MDEG))) ?
           RT_TRUE : RT_FALSE;
}

static rt_bool_t rtpa_gimbal_axis_trusted_locked(rt_uint32_t axis_id)
{
    const struct rtpa_gimbal_axis_rt *axis;

    if (!rtpa_gimbal_axis_ok(axis_id))
    {
        return RT_FALSE;
    }

    axis = &g_axes[axis_id];
    if (!axis->online)
    {
        return RT_FALSE;
    }
    if ((axis->last_error != RTPA_GIMBAL_RESULT_OK) ||
        (axis->last_result > RTPA_GIMBAL_RESULT_BUSY))
    {
        return RT_FALSE;
    }
    if ((axis->flags & (RTPA_GIMBAL_AXIS_FLAG_FAULT |
                        RTPA_GIMBAL_AXIS_FLAG_ESTOP |
                        RTPA_GIMBAL_AXIS_FLAG_SETTLE_FAILED)) != 0U)
    {
        return RT_FALSE;
    }

    return RT_TRUE;
}

static rt_bool_t rtpa_gimbal_height_axis_trusted(const struct rtpa_stepper_motor_status *height)
{
    if (height == RT_NULL)
    {
        return RT_FALSE;
    }
    if (height->magic != RTPA_STEPPER_MAGIC)
    {
        return RT_FALSE;
    }
    if ((height->zero_valid == 0U) || (height->last_error != RTPA_STEPPER_RESULT_OK))
    {
        return RT_FALSE;
    }
    if (height->last_result > RTPA_STEPPER_RESULT_BUSY)
    {
        return RT_FALSE;
    }
    if ((height->is_moving != 0U) || (height->homing != 0U))
    {
        return RT_FALSE;
    }
    return RT_TRUE;
}

static rt_bool_t rtpa_gimbal_low_height_envelope_locked(rt_int32_t *height_um_out)
{
    struct rtpa_stepper_block *stepper;
    const struct rtpa_stepper_motor_status *height;
    rt_int32_t actual_linear_um = 0;

    stepper = rtpa_stepper_block();
    if ((stepper == RT_NULL) || (stepper->magic != RTPA_STEPPER_MAGIC))
    {
        if (height_um_out != RT_NULL)
        {
            *height_um_out = 0;
        }
        return RT_TRUE;
    }

    height = &stepper->motors[RTPA_STEPPER_AXIS_LINEAR];
    actual_linear_um = height->actual_linear_um;
    if (height_um_out != RT_NULL)
    {
        *height_um_out = actual_linear_um;
    }

    if (!rtpa_gimbal_height_axis_trusted(height))
    {
        return RT_TRUE;
    }

    return (actual_linear_um <= (RTPA_GIMBAL_SAFE_HEIGHT_MM * 1000)) ? RT_TRUE : RT_FALSE;
}

static rt_int32_t rtpa_gimbal_projected_peer_mdeg_locked(rt_uint32_t axis_id)
{
    const struct rtpa_gimbal_axis_rt *axis;

    if (!rtpa_gimbal_axis_ok(axis_id))
    {
        return 0;
    }

    axis = &g_axes[axis_id];
    if ((axis->flags & RTPA_GIMBAL_AXIS_FLAG_TARGET_PENDING) != 0U)
    {
        return axis->target_mdeg;
    }

    return axis->actual_mdeg;
}

static rt_bool_t rtpa_gimbal_low_height_tilt_near_zero_locked(void)
{
    rt_int32_t actual_mdeg = g_axes[RTPA_GIMBAL_AXIS_TILT].actual_mdeg;
    rt_int32_t projected_mdeg =
        rtpa_gimbal_projected_peer_mdeg_locked(RTPA_GIMBAL_AXIS_TILT);

    return ((actual_mdeg <= RTPA_GIMBAL_SAFE_TILT_EPS_MDEG) ||
            (projected_mdeg <= RTPA_GIMBAL_SAFE_TILT_EPS_MDEG)) ? RT_TRUE : RT_FALSE;
}

static rt_bool_t rtpa_gimbal_pan_centered_for_low_tilt_locked(void)
{
    rt_int32_t actual_mdeg = g_axes[RTPA_GIMBAL_AXIS_PAN].actual_mdeg;
    rt_int32_t projected_mdeg =
        rtpa_gimbal_projected_peer_mdeg_locked(RTPA_GIMBAL_AXIS_PAN);

    return ((rtpa_gimbal_abs32(actual_mdeg) <= RTPA_GIMBAL_SAFE_PAN_LIMIT_MDEG) &&
            (rtpa_gimbal_abs32(projected_mdeg) <=
             RTPA_GIMBAL_SAFE_PAN_LIMIT_MDEG)) ? RT_TRUE : RT_FALSE;
}

static rt_bool_t rtpa_gimbal_high_tilt_active_locked(void)
{
    rt_int32_t actual_mdeg = g_axes[RTPA_GIMBAL_AXIS_TILT].actual_mdeg;
    rt_int32_t target_mdeg = g_axes[RTPA_GIMBAL_AXIS_TILT].target_mdeg;
    rt_int32_t projected_mdeg =
        rtpa_gimbal_projected_peer_mdeg_locked(RTPA_GIMBAL_AXIS_TILT);

    return ((actual_mdeg >= RTPA_GIMBAL_HIGH_TILT_RELEASE_MDEG) ||
            (target_mdeg >= RTPA_GIMBAL_HIGH_TILT_MDEG) ||
            (projected_mdeg >= RTPA_GIMBAL_HIGH_TILT_MDEG)) ? RT_TRUE : RT_FALSE;
}

static rt_bool_t rtpa_gimbal_pan_centered_for_high_tilt_locked(void)
{
    rt_int32_t actual_mdeg = g_axes[RTPA_GIMBAL_AXIS_PAN].actual_mdeg;
    rt_int32_t projected_mdeg =
        rtpa_gimbal_projected_peer_mdeg_locked(RTPA_GIMBAL_AXIS_PAN);

    return ((rtpa_gimbal_abs32(actual_mdeg) <=
             RTPA_GIMBAL_HIGH_TILT_PAN_LIMIT_MDEG) &&
            (rtpa_gimbal_abs32(projected_mdeg) <=
             RTPA_GIMBAL_HIGH_TILT_PAN_LIMIT_MDEG)) ? RT_TRUE : RT_FALSE;
}

static rt_int32_t rtpa_gimbal_project_high_tilt_hardware_target_locked(
    rt_uint32_t axis_id,
    rt_int32_t hardware_target_mdeg)
{
    if ((axis_id != RTPA_GIMBAL_AXIS_PAN) ||
        !rtpa_gimbal_high_tilt_active_locked())
    {
        return hardware_target_mdeg;
    }

    return rtpa_gimbal_clamp32(hardware_target_mdeg,
                               -RTPA_GIMBAL_HIGH_TILT_PAN_LIMIT_MDEG,
                               RTPA_GIMBAL_HIGH_TILT_PAN_LIMIT_MDEG);
}

static rt_uint32_t rtpa_gimbal_guard_target_locked(rt_uint32_t axis_id,
                                                   rt_int64_t target_mdeg)
{
    rt_int32_t actual_linear_um;
    rt_int32_t peer_mdeg;
    rt_bool_t tilt_negative_recovery = RT_FALSE;

    if ((axis_id == RTPA_GIMBAL_AXIS_PAN) &&
        ((target_mdeg < RTPA_GIMBAL_PAN_WORK_MIN_MDEG) ||
         (target_mdeg > RTPA_GIMBAL_PAN_WORK_MAX_MDEG)))
    {
        rt_kprintf("gimbal safety reject: pan target outside work limit\n");
        return RTPA_GIMBAL_RESULT_BAD_PARAM;
    }
    if ((axis_id == RTPA_GIMBAL_AXIS_TILT) &&
        ((target_mdeg < RTPA_GIMBAL_TILT_WORK_MIN_MDEG) ||
         (target_mdeg > RTPA_GIMBAL_TILT_WORK_MAX_MDEG)))
    {
        rt_kprintf("gimbal safety reject: tilt target outside work limit\n");
        return RTPA_GIMBAL_RESULT_BAD_PARAM;
    }

    if (rtpa_gimbal_low_height_envelope_locked(&actual_linear_um))
    {
        if ((axis_id == RTPA_GIMBAL_AXIS_TILT) &&
            (g_axes[RTPA_GIMBAL_AXIS_TILT].actual_mdeg < RTPA_GIMBAL_SAFE_TILT_MIN_MDEG) &&
            (target_mdeg >= RTPA_GIMBAL_SAFE_TILT_MIN_MDEG))
        {
            tilt_negative_recovery = RT_TRUE;
        }

        if (axis_id == RTPA_GIMBAL_AXIS_PAN)
        {
            if (!rtpa_gimbal_axis_trusted_locked(RTPA_GIMBAL_AXIS_TILT))
            {
                rt_kprintf("gimbal safety reject: low-height pan blocked because tilt axis is not trusted\n");
                return RTPA_GIMBAL_RESULT_BAD_PARAM;
            }
            peer_mdeg = rtpa_gimbal_projected_peer_mdeg_locked(RTPA_GIMBAL_AXIS_TILT);
            if (rtpa_gimbal_low_height_tilt_near_zero_locked() &&
                (rtpa_gimbal_abs32(target_mdeg) > RTPA_GIMBAL_SAFE_PAN_LIMIT_MDEG))
            {
                rt_kprintf("gimbal safety reject: low-height pan target=%d tilt_actual=%d tilt_target=%d height_um=%d\n",
                           (int)target_mdeg,
                           (int)g_axes[RTPA_GIMBAL_AXIS_TILT].actual_mdeg,
                           (int)peer_mdeg,
                           (int)actual_linear_um);
                return RTPA_GIMBAL_RESULT_BAD_PARAM;
            }
        }
        else if (axis_id == RTPA_GIMBAL_AXIS_TILT)
        {
            if (target_mdeg < RTPA_GIMBAL_SAFE_TILT_MIN_MDEG)
            {
                rt_kprintf("gimbal safety reject: low-height tilt target below 0deg target=%d height_um=%d\n",
                           (int)target_mdeg,
                           (int)actual_linear_um);
                return RTPA_GIMBAL_RESULT_BAD_PARAM;
            }
            if ((target_mdeg <= RTPA_GIMBAL_SAFE_TILT_EPS_MDEG) &&
                !rtpa_gimbal_axis_trusted_locked(RTPA_GIMBAL_AXIS_PAN) &&
                !tilt_negative_recovery)
            {
                rt_kprintf("gimbal safety reject: low-height tilt blocked because pan axis is not trusted\n");
                return RTPA_GIMBAL_RESULT_BAD_PARAM;
            }
            peer_mdeg = rtpa_gimbal_projected_peer_mdeg_locked(RTPA_GIMBAL_AXIS_PAN);
            if ((target_mdeg <= RTPA_GIMBAL_SAFE_TILT_EPS_MDEG) &&
                !rtpa_gimbal_pan_centered_for_low_tilt_locked() &&
                !tilt_negative_recovery)
            {
                rt_kprintf("gimbal safety reject: low-height tilt target=%d pan_actual=%d pan_target=%d height_um=%d\n",
                           (int)target_mdeg,
                           (int)g_axes[RTPA_GIMBAL_AXIS_PAN].actual_mdeg,
                           (int)peer_mdeg,
                           (int)actual_linear_um);
                return RTPA_GIMBAL_RESULT_BAD_PARAM;
            }
        }
    }

    if (axis_id == RTPA_GIMBAL_AXIS_PAN)
    {
        if (!rtpa_gimbal_axis_trusted_locked(RTPA_GIMBAL_AXIS_TILT))
        {
            rt_kprintf("gimbal safety reject: pan blocked because tilt axis is not trusted\n");
            return RTPA_GIMBAL_RESULT_BAD_PARAM;
        }
        peer_mdeg = rtpa_gimbal_projected_peer_mdeg_locked(RTPA_GIMBAL_AXIS_TILT);
        if (rtpa_gimbal_high_tilt_active_locked() &&
            (rtpa_gimbal_abs32(target_mdeg) >
             RTPA_GIMBAL_HIGH_TILT_PAN_LIMIT_MDEG))
        {
            rt_kprintf("gimbal safety reject: high-tilt pan target=%d actual=%d tilt=%d\n",
                       (int)target_mdeg,
                       (int)g_axes[RTPA_GIMBAL_AXIS_PAN].actual_mdeg,
                       (int)peer_mdeg);
            return RTPA_GIMBAL_RESULT_BAD_PARAM;
        }
    }
    else if ((axis_id == RTPA_GIMBAL_AXIS_TILT) &&
             (target_mdeg >= RTPA_GIMBAL_HIGH_TILT_MDEG))
    {
        if (!rtpa_gimbal_axis_trusted_locked(RTPA_GIMBAL_AXIS_PAN))
        {
            rt_kprintf("gimbal safety reject: high tilt blocked because pan axis is not trusted\n");
            return RTPA_GIMBAL_RESULT_BAD_PARAM;
        }
        peer_mdeg = rtpa_gimbal_projected_peer_mdeg_locked(RTPA_GIMBAL_AXIS_PAN);
        if (!rtpa_gimbal_pan_centered_for_high_tilt_locked())
        {
            rt_kprintf("gimbal safety reject: high tilt target=%d pan_actual=%d pan_target=%d\n",
                       (int)target_mdeg,
                       (int)g_axes[RTPA_GIMBAL_AXIS_PAN].actual_mdeg,
                       (int)peer_mdeg);
            return RTPA_GIMBAL_RESULT_BAD_PARAM;
        }
    }

    return RTPA_GIMBAL_RESULT_OK;
}

static rt_uint32_t rtpa_gimbal_guard_wheel_locked(rt_uint32_t axis_id,
                                                  rt_uint32_t velocity_dps)
{
    if (!rtpa_gimbal_axis_ok(axis_id))
    {
        return RTPA_GIMBAL_RESULT_BAD_AXIS;
    }
    if (velocity_dps != 0U)
    {
        rt_kprintf("gimbal safety reject: wheel mode with nonzero speed is disabled\n");
        return RTPA_GIMBAL_RESULT_BAD_PARAM;
    }

    return RTPA_GIMBAL_RESULT_OK;
}

static rt_bool_t rtpa_gimbal_tick_hit(rt_tick_t now, rt_tick_t target)
{
    return ((rt_int32_t)(now - target) >= 0) ? RT_TRUE : RT_FALSE;
}

static rt_bool_t rtpa_gimbal_try_fallback_servo_id_locked(rt_uint32_t axis_id)
{
    RT_UNUSED(axis_id);
    return RT_FALSE;
}

static void rtpa_gimbal_set_flag_locked(struct rtpa_gimbal_axis_rt *axis,
                                        rt_uint32_t flag,
                                        rt_bool_t enabled)
{
    if (enabled)
    {
        axis->flags |= flag;
    }
    else
    {
        axis->flags &= ~flag;
    }
}

static void rtpa_gimbal_clear_fault_locked(struct rtpa_gimbal_axis_rt *axis)
{
    rtpa_gimbal_set_flag_locked(axis, RTPA_GIMBAL_AXIS_FLAG_FAULT, RT_FALSE);
    rtpa_gimbal_set_flag_locked(axis, RTPA_GIMBAL_AXIS_FLAG_ESTOP, RT_FALSE);
}

static void rtpa_gimbal_set_fault_locked(struct rtpa_gimbal_axis_rt *axis,
                                         rt_uint32_t result,
                                         rt_uint32_t error,
                                         rt_bool_t keep_target,
                                         rt_bool_t keep_moving)
{
    axis->last_result = result;
    axis->last_error = error;
    axis->error_count++;
    rtpa_gimbal_set_flag_locked(axis, RTPA_GIMBAL_AXIS_FLAG_FAULT, RT_TRUE);
    if (!keep_target)
    {
        rtpa_gimbal_set_flag_locked(axis, RTPA_GIMBAL_AXIS_FLAG_TARGET_PENDING, RT_FALSE);
    }
    if (!keep_moving)
    {
        axis->moving = RT_FALSE;
    }
    axis->settle_ok_count = 0U;
    axis->deadline_tick = rt_tick_get() + rt_tick_from_millisecond(RTPA_GIMBAL_QUERY_MS);
    axis->settle_check_tick = axis->deadline_tick;
}

static rt_uint32_t rtpa_gimbal_axis_status_result_locked(const struct rtpa_gimbal_axis_rt *axis)
{
    if ((axis != RT_NULL) &&
        axis->moving &&
        (axis->last_result == RTPA_GIMBAL_RESULT_OK) &&
        ((axis->flags & RTPA_GIMBAL_AXIS_FLAG_FAULT) == 0U))
    {
        return RTPA_GIMBAL_RESULT_BUSY;
    }

    return (axis != RT_NULL) ? axis->last_result : RTPA_GIMBAL_RESULT_HW_ERROR;
}

static rt_uint32_t rtpa_gimbal_axis_status_error_locked(const struct rtpa_gimbal_axis_rt *axis)
{
    if ((axis != RT_NULL) &&
        axis->moving &&
        (axis->last_result == RTPA_GIMBAL_RESULT_OK) &&
        ((axis->flags & RTPA_GIMBAL_AXIS_FLAG_FAULT) == 0U))
    {
        return 0U;
    }

    return (axis != RT_NULL) ? axis->last_error : RTPA_GIMBAL_RESULT_HW_ERROR;
}

static void rtpa_gimbal_axis_to_block_locked(rt_uint32_t axis_id)
{
    struct rtpa_gimbal_block *block = rtpa_gimbal_block();
    struct rtpa_gimbal_axis_status *axis;
    const struct rtpa_gimbal_axis_rt *src;

    if ((block == RT_NULL) || !rtpa_gimbal_axis_ok(axis_id))
    {
        return;
    }

    axis = &block->axes[axis_id];
    src = &g_axes[axis_id];

    axis->magic = RTPA_GIMBAL_MAGIC;
    axis->version = RTPA_GIMBAL_VERSION;
    axis->size = RTPA_GIMBAL_STATUS_SIZE;
    axis->axis = src->axis;
    axis->servo_id = src->servo_id;
    axis->online = src->online ? 1U : 0U;
    axis->enabled = src->enabled ? 1U : 0U;
    axis->moving = src->moving ? 1U : 0U;
    axis->target_mdeg = src->target_mdeg;
    axis->actual_mdeg = src->actual_mdeg;
    axis->speed_dps = src->speed_dps;
    axis->last_result = rtpa_gimbal_axis_status_result_locked(src);
    axis->last_error = rtpa_gimbal_axis_status_error_locked(src);
    axis->error_count = src->error_count;
    axis->recover_count = src->recover_count;
    axis->voltage_mv = src->voltage_mv;
    axis->current_ma = src->current_ma;
    axis->flags = src->flags;
}

static void rtpa_gimbal_to_block_locked(rt_uint32_t result)
{
    struct rtpa_gimbal_block *block = rtpa_gimbal_block();
    rt_uint32_t i;

    if ((block == RT_NULL) || (block->magic != RTPA_GIMBAL_MAGIC))
    {
        return;
    }

    for (i = 0; i < RTPA_GIMBAL_AXIS_COUNT; i++)
    {
        rtpa_gimbal_axis_to_block_locked(i);
    }

    block->last_result = result;
    block->last_error = (result == RTPA_GIMBAL_RESULT_OK) ? 0U : result;
    rtpa_shm_barrier();
}

static rt_uint32_t rtpa_gimbal_move_timeout(rt_int32_t current_mdeg,
                                            rt_int32_t target_mdeg,
                                            rt_uint32_t interval_ms,
                                            rt_uint32_t velocity_dps)
{
    rt_uint32_t timeout_ms = interval_ms;

    if (timeout_ms == 0U)
    {
        rt_int32_t delta = rtpa_gimbal_abs32(target_mdeg - current_mdeg);

        if (velocity_dps == 0U)
        {
            velocity_dps = RTPA_GIMBAL_DEF_VEL_DPS;
        }

        timeout_ms = (rt_uint32_t)(delta / (rt_int32_t)velocity_dps);
        if (timeout_ms < RTPA_GIMBAL_MOVE_MIN_MS)
        {
            timeout_ms = RTPA_GIMBAL_MOVE_MIN_MS;
        }
    }

    timeout_ms += RTPA_GIMBAL_MOVE_PAD_MS;
    if (timeout_ms > RTPA_GIMBAL_MOVE_MAX_MS)
    {
        timeout_ms = RTPA_GIMBAL_MOVE_MAX_MS;
    }

    return timeout_ms;
}

static rt_uint32_t rtpa_gimbal_settle_check_ms(rt_int32_t current_mdeg,
                                               rt_int32_t target_mdeg,
                                               rt_uint32_t interval_ms,
                                               rt_uint32_t velocity_dps)
{
    rt_uint32_t settle_ms = interval_ms;

    if (settle_ms == 0U)
    {
        rt_int32_t delta = rtpa_gimbal_abs32(target_mdeg - current_mdeg);

        if (velocity_dps == 0U)
        {
            velocity_dps = RTPA_GIMBAL_DEF_VEL_DPS;
        }

        settle_ms = (rt_uint32_t)(delta / (rt_int32_t)velocity_dps);
    }

    if (settle_ms < RTPA_GIMBAL_SETTLE_MIN_MS)
    {
        settle_ms = RTPA_GIMBAL_SETTLE_MIN_MS;
    }

    settle_ms += RTPA_GIMBAL_SETTLE_PAD_MS;
    if (settle_ms > RTPA_GIMBAL_SETTLE_MAX_MS)
    {
        settle_ms = RTPA_GIMBAL_SETTLE_MAX_MS;
    }

    return settle_ms;
}

static int rtpa_gimbal_pull_info_locked(struct rtpa_gimbal_axis_rt *axis)
{
    rt_uint8_t data[4];
    rt_uint8_t len = 0U;
    int ret;

    ret = rtpa_fsus_servo_read_data(axis->servo_id,
                                    FSUS_PARAM_VOLTAGE,
                                    data,
                                    &len,
                                    50U);
    if ((ret == RT_EOK) && (len >= 2U))
    {
        axis->voltage_mv = (rt_uint32_t)data[0] | ((rt_uint32_t)data[1] << 8);
    }

    ret = rtpa_fsus_servo_read_data(axis->servo_id,
                                    FSUS_PARAM_CURRENT,
                                    data,
                                    &len,
                                    50U);
    if ((ret == RT_EOK) && (len >= 2U))
    {
        axis->current_ma = (rt_uint32_t)data[0] | ((rt_uint32_t)data[1] << 8);
    }

    return RT_EOK;
}

static int rtpa_gimbal_clear_error_with_fallback_locked(rt_uint32_t axis_id)
{
    struct rtpa_gimbal_axis_rt *axis;
    int ret;

    if (!rtpa_gimbal_axis_ok(axis_id))
    {
        return -RT_EINVAL;
    }

    axis = &g_axes[axis_id];
    ret = rtpa_fsus_servo_clear_error(axis->servo_id);
    if ((ret != RT_EOK) && rtpa_gimbal_try_fallback_servo_id_locked(axis_id))
    {
        ret = rtpa_fsus_servo_clear_error(axis->servo_id);
    }
    return ret;
}

static int rtpa_gimbal_query_axis_locked(rt_uint32_t axis_id, rt_bool_t force)
{
    struct rtpa_gimbal_axis_rt *axis;
    rt_tick_t now = rt_tick_get();
    rt_int32_t angle_mdeg = 0;
    rt_uint32_t query_ms;
    int ret;

    if (!rtpa_gimbal_axis_ok(axis_id))
    {
        return -RT_EINVAL;
    }

    axis = &g_axes[axis_id];
    if (!force && !rtpa_gimbal_tick_hit(now, axis->next_query_tick))
    {
        return RT_EOK;
    }

    ret = rtpa_fsus_servo_query_angle_mturn(axis->servo_id, &angle_mdeg);
    if (ret != RT_EOK)
    {
        ret = rtpa_fsus_servo_query_angle(axis->servo_id, &angle_mdeg);
        if (ret == RT_EOK)
        {
            angle_mdeg = rtpa_gimbal_normalize_near(angle_mdeg, axis->target_mdeg);
        }
    }
    if ((ret != RT_EOK) && rtpa_gimbal_try_fallback_servo_id_locked(axis_id))
    {
        ret = rtpa_fsus_servo_query_angle_mturn(axis->servo_id, &angle_mdeg);
        if (ret != RT_EOK)
        {
            ret = rtpa_fsus_servo_query_angle(axis->servo_id, &angle_mdeg);
            if (ret == RT_EOK)
            {
                angle_mdeg = rtpa_gimbal_normalize_near(angle_mdeg, axis->target_mdeg);
            }
        }
    }
    if (ret != RT_EOK)
    {
        rt_bool_t estop_active = rtpa_fsus_servo_estop_active();

        if (axis->query_fail_count < RTPA_GIMBAL_QUERY_FAIL_LIMIT)
        {
            axis->query_fail_count++;
        }
        if (!estop_active &&
            (axis->query_fail_count < RTPA_GIMBAL_QUERY_FAIL_LIMIT))
        {
            query_ms = (axis->moving ||
                        ((axis->flags & RTPA_GIMBAL_AXIS_FLAG_TARGET_PENDING) != 0U)) ?
                       RTPA_GIMBAL_QUERY_MS :
                       RTPA_GIMBAL_IDLE_QUERY_MS;
            axis->next_query_tick = now + rt_tick_from_millisecond(query_ms);
            return ret;
        }

        axis->online = RT_FALSE;
        if ((axis->recover_count < RTPA_GIMBAL_RECOVER_LIMIT) &&
            !estop_active)
        {
            if (rtpa_gimbal_clear_error_with_fallback_locked(axis_id) == RT_EOK)
            {
                axis->recover_count++;
            }
        }
        if (estop_active)
        {
            rtpa_gimbal_set_fault_locked(axis,
                                         RTPA_GIMBAL_RESULT_ESTOP,
                                         RTPA_GIMBAL_RESULT_ESTOP,
                                         RT_TRUE,
                                         RT_FALSE);
            rtpa_gimbal_set_flag_locked(axis, RTPA_GIMBAL_AXIS_FLAG_ESTOP, RT_TRUE);
        }
        else
        {
            rtpa_gimbal_set_fault_locked(axis,
                                         RTPA_GIMBAL_RESULT_HW_ERROR,
                                         RTPA_GIMBAL_RESULT_HW_ERROR,
                                         RT_TRUE,
                                         axis->moving);
            rtpa_gimbal_set_flag_locked(axis, RTPA_GIMBAL_AXIS_FLAG_ESTOP, RT_FALSE);
        }
        axis->next_query_tick =
            now + rt_tick_from_millisecond(RTPA_GIMBAL_OFFLINE_QUERY_MS);
        return ret;
    }

    axis->online = RT_TRUE;
    axis->enabled = RT_TRUE;
    axis->actual_mdeg = angle_mdeg;
    if (!axis->target_valid &&
        !axis->moving &&
        ((axis->flags & RTPA_GIMBAL_AXIS_FLAG_TARGET_PENDING) == 0U))
    {
        axis->target_mdeg = angle_mdeg;
        axis->target_valid = RT_TRUE;
    }
    axis->query_fail_count = 0U;
    if ((axis->flags & RTPA_GIMBAL_AXIS_FLAG_SETTLE_FAILED) == 0U)
    {
        axis->last_result = RTPA_GIMBAL_RESULT_OK;
        axis->last_error = RTPA_GIMBAL_RESULT_OK;
        rtpa_gimbal_clear_fault_locked(axis);
    }
    query_ms = (axis->moving ||
                ((axis->flags & RTPA_GIMBAL_AXIS_FLAG_TARGET_PENDING) != 0U)) ?
               RTPA_GIMBAL_QUERY_MS :
               RTPA_GIMBAL_IDLE_QUERY_MS;
    axis->next_query_tick = now + rt_tick_from_millisecond(query_ms);

    if (force || rtpa_gimbal_tick_hit(now, axis->next_info_tick))
    {
        (void)rtpa_gimbal_pull_info_locked(axis);
        axis->next_info_tick = now + rt_tick_from_millisecond(RTPA_GIMBAL_INFO_MS);
    }

    return RT_EOK;
}

static rt_uint32_t rtpa_gimbal_issue_target_locked(rt_uint32_t axis_id,
                                                  rt_bool_t correction)
{
    struct rtpa_gimbal_axis_rt *axis;
    rt_int32_t hardware_target_mdeg;
    rt_int32_t correction_mdeg = 0;
    rt_uint32_t timeout_ms;
    rt_uint32_t settle_ms;
    rt_tick_t now;
    int ret;

    if (!rtpa_gimbal_axis_ok(axis_id))
    {
        return RTPA_GIMBAL_RESULT_BAD_AXIS;
    }

    axis = &g_axes[axis_id];
    if (rtpa_fsus_servo_estop_active())
    {
        rtpa_gimbal_set_fault_locked(axis,
                                     RTPA_GIMBAL_RESULT_ESTOP,
                                     RTPA_GIMBAL_RESULT_ESTOP,
                                     RT_TRUE,
                                     RT_FALSE);
        rtpa_gimbal_set_flag_locked(axis, RTPA_GIMBAL_AXIS_FLAG_ESTOP, RT_TRUE);
        return RTPA_GIMBAL_RESULT_ESTOP;
    }

    hardware_target_mdeg = axis->target_mdeg;
    if (correction)
    {
        correction_mdeg = rtpa_gimbal_clamp32(axis->target_mdeg - axis->actual_mdeg,
                                              -RTPA_GIMBAL_CORRECTION_MAX_MDEG,
                                              RTPA_GIMBAL_CORRECTION_MAX_MDEG);
        if ((correction_mdeg > 0) &&
            (correction_mdeg < RTPA_GIMBAL_CORRECTION_MIN_MDEG))
        {
            correction_mdeg = RTPA_GIMBAL_CORRECTION_MIN_MDEG;
        }
        else if ((correction_mdeg < 0) &&
                 (correction_mdeg > -RTPA_GIMBAL_CORRECTION_MIN_MDEG))
        {
            correction_mdeg = -RTPA_GIMBAL_CORRECTION_MIN_MDEG;
        }
        hardware_target_mdeg = axis->target_mdeg + correction_mdeg;
        if ((axis_id == RTPA_GIMBAL_AXIS_TILT) &&
            rtpa_gimbal_low_height_envelope_locked(RT_NULL) &&
            (hardware_target_mdeg < RTPA_GIMBAL_SAFE_TILT_MIN_MDEG))
        {
            hardware_target_mdeg = RTPA_GIMBAL_SAFE_TILT_MIN_MDEG;
        }
    }

    if ((axis_id == RTPA_GIMBAL_AXIS_TILT) &&
        rtpa_gimbal_low_height_envelope_locked(RT_NULL) &&
        (axis->target_mdeg >= RTPA_GIMBAL_SAFE_TILT_MIN_MDEG) &&
        (axis->target_mdeg <= RTPA_GIMBAL_TOL_MDEG) &&
        (hardware_target_mdeg < RTPA_GIMBAL_SAFE_TILT_HOLD_MDEG))
    {
        hardware_target_mdeg = RTPA_GIMBAL_SAFE_TILT_HOLD_MDEG;
    }

    hardware_target_mdeg =
        rtpa_gimbal_project_high_tilt_hardware_target_locked(axis_id,
                                                              hardware_target_mdeg);

    ret = (int)rtpa_gimbal_guard_target_locked(axis_id, hardware_target_mdeg);
    if (ret != (int)RTPA_GIMBAL_RESULT_OK)
    {
        axis->last_result = (rt_uint32_t)ret;
        axis->last_error = (rt_uint32_t)ret;
        axis->moving = RT_FALSE;
        axis->settle_ok_count = 0U;
        axis->settle_retry_count = 0U;
        rtpa_gimbal_set_flag_locked(axis, RTPA_GIMBAL_AXIS_FLAG_TARGET_PENDING, RT_FALSE);
        return (rt_uint32_t)ret;
    }

    if (axis->use_velocity)
    {
        ret = rtpa_fsus_servo_move_abs_velocity(axis->servo_id,
                                                hardware_target_mdeg,
                                                axis->speed_dps,
                                                axis->last_accel_ms,
                                                axis->last_decel_ms,
                                                axis->last_power_mw);
    }
    else
    {
        ret = rtpa_fsus_servo_move_abs(axis->servo_id,
                                       hardware_target_mdeg,
                                       axis->last_interval_ms,
                                       axis->last_power_mw);
    }

    if (ret != RT_EOK)
    {
        rtpa_gimbal_set_fault_locked(axis,
                                     RTPA_GIMBAL_RESULT_HW_ERROR,
                                     RTPA_GIMBAL_RESULT_HW_ERROR,
                                     RT_TRUE,
                                     RT_FALSE);
        return RTPA_GIMBAL_RESULT_HW_ERROR;
    }

    timeout_ms = rtpa_gimbal_move_timeout(axis->actual_mdeg,
                                          axis->target_mdeg,
                                          axis->last_interval_ms,
                                          axis->use_velocity ? axis->speed_dps : 0U);
    settle_ms = rtpa_gimbal_settle_check_ms(axis->actual_mdeg,
                                            axis->target_mdeg,
                                            axis->last_interval_ms,
                                            axis->use_velocity ? axis->speed_dps : 0U);
    now = rt_tick_get();
    axis->moving = RT_TRUE;
    axis->settle_ok_count = 0U;
    rtpa_gimbal_set_flag_locked(axis, RTPA_GIMBAL_AXIS_FLAG_TARGET_PENDING, RT_TRUE);
    rtpa_gimbal_clear_fault_locked(axis);
    axis->last_result = RTPA_GIMBAL_RESULT_OK;
    axis->last_error = RTPA_GIMBAL_RESULT_OK;
    axis->deadline_tick = now + rt_tick_from_millisecond(timeout_ms);
    axis->settle_check_tick = now + rt_tick_from_millisecond(settle_ms);

    if (correction)
    {
        rt_int32_t err_mdeg = rtpa_gimbal_abs32(axis->target_mdeg - axis->actual_mdeg);

        rt_kprintf("gimbal settle retry: axis=%u retry=%u target=%d actual=%d err=%d tol=%d\n",
                   (unsigned)axis_id,
                   (unsigned)axis->settle_retry_count,
                   (int)axis->target_mdeg,
                   (int)axis->actual_mdeg,
                   (int)err_mdeg,
                   (int)RTPA_GIMBAL_TOL_MDEG);
        rt_kprintf("gimbal correction command: axis=%u hardware_target=%d correction=%d\n",
                   (unsigned)axis_id,
                   (int)hardware_target_mdeg,
                   (int)correction_mdeg);
    }

    return RTPA_GIMBAL_RESULT_OK;
}

static rt_uint32_t rtpa_gimbal_start_locked(rt_uint32_t axis_id,
                                            rt_int64_t target_mdeg,
                                            rt_uint32_t interval_ms,
                                            rt_uint32_t velocity_dps,
                                            rt_uint16_t power_mw)
{
    struct rtpa_gimbal_axis_rt *axis;
    int ret;

    if (!rtpa_motion_external_motion_allowed())
    {
        return RTPA_GIMBAL_RESULT_BUSY;
    }

    if (!rtpa_gimbal_axis_ok(axis_id))
    {
        return RTPA_GIMBAL_RESULT_BAD_AXIS;
    }

    axis = &g_axes[axis_id];
    if (axis->moving ||
        ((axis->flags & RTPA_GIMBAL_AXIS_FLAG_TARGET_PENDING) != 0U))
    {
        return RTPA_GIMBAL_RESULT_BUSY;
    }

    ret = (int)rtpa_gimbal_guard_target_locked(axis_id, target_mdeg);
    if (ret != (int)RTPA_GIMBAL_RESULT_OK)
    {
        axis->last_result = (rt_uint32_t)ret;
        axis->last_error = (rt_uint32_t)ret;
        axis->moving = RT_FALSE;
        axis->settle_ok_count = 0U;
        axis->settle_retry_count = 0U;
        rtpa_gimbal_set_flag_locked(axis, RTPA_GIMBAL_AXIS_FLAG_TARGET_PENDING, RT_FALSE);
        return (rt_uint32_t)ret;
    }
    axis->target_mdeg = (rt_int32_t)target_mdeg;
    axis->target_valid = RT_TRUE;
    axis->hold_authorized = RT_TRUE;
    axis->enabled = RT_TRUE;
    axis->moving = RT_FALSE;
    axis->use_velocity = (velocity_dps != 0U) ? RT_TRUE : RT_FALSE;
    axis->speed_dps = (velocity_dps != 0U) ? velocity_dps : RTPA_GIMBAL_DEF_VEL_DPS;
    axis->last_interval_ms = interval_ms;
    axis->last_accel_ms = 100U;
    axis->last_decel_ms = 100U;
    axis->last_power_mw = power_mw;
    axis->settle_ok_count = 0U;
    axis->settle_retry_count = 0U;
    rtpa_gimbal_set_flag_locked(axis, RTPA_GIMBAL_AXIS_FLAG_TARGET_PENDING, RT_TRUE);
    rtpa_gimbal_set_flag_locked(axis, RTPA_GIMBAL_AXIS_FLAG_SETTLE_FAILED, RT_FALSE);
    rtpa_gimbal_clear_fault_locked(axis);

    ret = rtpa_gimbal_query_axis_locked(axis_id, RT_TRUE);
    if (ret != RT_EOK)
    {
        return RTPA_GIMBAL_RESULT_HW_ERROR;
    }

    return rtpa_gimbal_issue_target_locked(axis_id, RT_FALSE);
}

static rt_uint32_t rtpa_gimbal_resume_locked(rt_uint32_t axis_id)
{
    struct rtpa_gimbal_axis_rt *axis;

    if (!rtpa_gimbal_axis_ok(axis_id))
    {
        return RTPA_GIMBAL_RESULT_BAD_AXIS;
    }

    axis = &g_axes[axis_id];
    return rtpa_gimbal_start_locked(axis_id,
                                    axis->target_mdeg,
                                    axis->last_interval_ms,
                                    axis->use_velocity ? axis->speed_dps : 0U,
                                    axis->last_power_mw);
}

static rt_uint32_t rtpa_gimbal_stop_locked(rt_uint32_t axis_id)
{
    struct rtpa_gimbal_axis_rt *axis;
    int ret;

    if (!rtpa_gimbal_axis_ok(axis_id))
    {
        return RTPA_GIMBAL_RESULT_BAD_AXIS;
    }

    axis = &g_axes[axis_id];
    if (rtpa_fsus_servo_estop_active())
    {
        ret = rtpa_fsus_servo_estop_hold(axis->servo_id, axis->actual_mdeg);
        axis->target_mdeg = axis->actual_mdeg;
        axis->target_valid = RT_TRUE;
        axis->hold_authorized = RT_FALSE;
        axis->moving = RT_FALSE;
        axis->settle_ok_count = 0U;
        axis->settle_retry_count = 0U;
        rtpa_gimbal_set_flag_locked(axis, RTPA_GIMBAL_AXIS_FLAG_TARGET_PENDING, RT_FALSE);
        rtpa_gimbal_set_fault_locked(axis,
                                     RTPA_GIMBAL_RESULT_ESTOP,
                                     RTPA_GIMBAL_RESULT_ESTOP,
                                     RT_TRUE,
                                     RT_FALSE);
        rtpa_gimbal_set_flag_locked(axis, RTPA_GIMBAL_AXIS_FLAG_ESTOP, RT_TRUE);
        return (ret == RT_EOK) ? RTPA_GIMBAL_RESULT_OK : RTPA_GIMBAL_RESULT_HW_ERROR;
    }

    ret = rtpa_gimbal_query_axis_locked(axis_id, RT_TRUE);
    if (ret != RT_EOK)
    {
        return RTPA_GIMBAL_RESULT_HW_ERROR;
    }

    ret = rtpa_fsus_servo_move_abs(axis->servo_id, axis->actual_mdeg, 0U, 0U);
    if (ret != RT_EOK)
    {
        rtpa_gimbal_set_fault_locked(axis,
                                     RTPA_GIMBAL_RESULT_HW_ERROR,
                                     RTPA_GIMBAL_RESULT_HW_ERROR,
                                     RT_TRUE,
                                     RT_FALSE);
        return RTPA_GIMBAL_RESULT_HW_ERROR;
    }

    axis->target_mdeg = axis->actual_mdeg;
    axis->target_valid = RT_TRUE;
    axis->hold_authorized = RT_TRUE;
    axis->moving = RT_FALSE;
    axis->settle_ok_count = 0U;
    axis->settle_retry_count = 0U;
    rtpa_gimbal_set_flag_locked(axis, RTPA_GIMBAL_AXIS_FLAG_TARGET_PENDING, RT_FALSE);
    rtpa_gimbal_set_flag_locked(axis, RTPA_GIMBAL_AXIS_FLAG_SETTLE_FAILED, RT_FALSE);
    rtpa_gimbal_clear_fault_locked(axis);
    axis->last_result = RTPA_GIMBAL_RESULT_OK;
    axis->last_error = RTPA_GIMBAL_RESULT_OK;
    return RTPA_GIMBAL_RESULT_OK;
}

static rt_uint32_t rtpa_gimbal_exec_cmd_locked(struct rtpa_gimbal_cmd *cmd)
{
    struct rtpa_gimbal_axis_rt *axis;
    rt_uint32_t axis_id;
    rt_int32_t target_mdeg;
    rt_uint8_t data[4];
    rt_uint8_t len = 0U;
    int ret;

    if (cmd == RT_NULL)
    {
        return RTPA_GIMBAL_RESULT_BAD_CMD;
    }

    axis_id = cmd->axis;
    if (!rtpa_gimbal_axis_ok(axis_id))
    {
        return RTPA_GIMBAL_RESULT_BAD_AXIS;
    }

    axis = &g_axes[axis_id];
    target_mdeg = cmd->target_mdeg;

    switch (cmd->cmd)
    {
    case RTPA_GIMBAL_CMD_IDLE:
        return RTPA_GIMBAL_RESULT_OK;
    case RTPA_GIMBAL_CMD_MOVE_ABS:
        return rtpa_gimbal_start_locked(axis_id,
                                        target_mdeg,
                                        cmd->interval_ms,
                                        cmd->velocity_dps,
                                        (rt_uint16_t)cmd->power_mw);
    case RTPA_GIMBAL_CMD_MOVE_REL:
        return rtpa_gimbal_start_locked(axis_id,
                                        (rt_int64_t)axis->actual_mdeg +
                                        (rt_int64_t)target_mdeg,
                                        cmd->interval_ms,
                                        cmd->velocity_dps,
                                        (rt_uint16_t)cmd->power_mw);
    case RTPA_GIMBAL_CMD_STOP:
        return rtpa_gimbal_stop_locked(axis_id);
    case RTPA_GIMBAL_CMD_DAMPING:
        if (!rtpa_motion_external_motion_allowed())
        {
            return RTPA_GIMBAL_RESULT_BUSY;
        }
        ret = rtpa_fsus_servo_damping(axis->servo_id, (rt_uint16_t)cmd->power_mw);
        return (ret == RT_EOK) ? RTPA_GIMBAL_RESULT_OK : RTPA_GIMBAL_RESULT_HW_ERROR;
    case RTPA_GIMBAL_CMD_WHEEL:
        if (!rtpa_motion_external_motion_allowed())
        {
            return RTPA_GIMBAL_RESULT_BUSY;
        }
        ret = (int)rtpa_gimbal_guard_wheel_locked(axis_id, cmd->velocity_dps);
        if (ret != (int)RTPA_GIMBAL_RESULT_OK)
        {
            return (rt_uint32_t)ret;
        }
        ret = rtpa_fsus_servo_wheel(axis->servo_id,
                                    (rt_uint8_t)(cmd->flags & 0xffU),
                                    (rt_uint16_t)cmd->velocity_dps,
                                    (rt_uint16_t)cmd->param_value);
        return (ret == RT_EOK) ? RTPA_GIMBAL_RESULT_OK : RTPA_GIMBAL_RESULT_HW_ERROR;
    case RTPA_GIMBAL_CMD_READ_ANGLE:
        ret = rtpa_gimbal_query_axis_locked(axis_id, RT_TRUE);
        return (ret == RT_EOK) ? RTPA_GIMBAL_RESULT_OK : RTPA_GIMBAL_RESULT_HW_ERROR;
    case RTPA_GIMBAL_CMD_CLEAR_ERROR:
        ret = rtpa_gimbal_clear_error_with_fallback_locked(axis_id);
        if (ret == RT_EOK)
        {
            axis->query_fail_count = 0U;
            axis->recover_count = 0U;
            axis->moving = RT_FALSE;
            axis->last_result = RTPA_GIMBAL_RESULT_OK;
            axis->last_error = RTPA_GIMBAL_RESULT_OK;
            rtpa_gimbal_set_flag_locked(axis, RTPA_GIMBAL_AXIS_FLAG_TARGET_PENDING, RT_FALSE);
            rtpa_gimbal_set_flag_locked(axis, RTPA_GIMBAL_AXIS_FLAG_SETTLE_FAILED, RT_FALSE);
            rtpa_gimbal_clear_fault_locked(axis);
            (void)rtpa_gimbal_query_axis_locked(axis_id, RT_TRUE);
        }
        return (ret == RT_EOK) ? RTPA_GIMBAL_RESULT_OK : RTPA_GIMBAL_RESULT_HW_ERROR;
    case RTPA_GIMBAL_CMD_READ_PARAM:
        ret = rtpa_fsus_servo_read_data(axis->servo_id,
                                        (rt_uint8_t)cmd->param_id,
                                        data,
                                        &len,
                                        cmd->timeout_ms ? cmd->timeout_ms : 100U);
        if (ret != RT_EOK)
        {
            return RTPA_GIMBAL_RESULT_HW_ERROR;
        }
        cmd->param_len = len;
        cmd->param_value = 0U;
        if (len >= 1U)
        {
            cmd->param_value |= (rt_uint32_t)data[0];
        }
        if (len >= 2U)
        {
            cmd->param_value |= (rt_uint32_t)data[1] << 8;
        }
        if (len >= 3U)
        {
            cmd->param_value |= (rt_uint32_t)data[2] << 16;
        }
        if (len >= 4U)
        {
            cmd->param_value |= (rt_uint32_t)data[3] << 24;
        }
        return RTPA_GIMBAL_RESULT_OK;
    case RTPA_GIMBAL_CMD_WRITE_PARAM:
        data[0] = (rt_uint8_t)(cmd->param_value & 0xffU);
        data[1] = (rt_uint8_t)((cmd->param_value >> 8) & 0xffU);
        data[2] = (rt_uint8_t)((cmd->param_value >> 16) & 0xffU);
        data[3] = (rt_uint8_t)((cmd->param_value >> 24) & 0xffU);
        if ((cmd->param_len == 0U) || (cmd->param_len > 4U))
        {
            return RTPA_GIMBAL_RESULT_BAD_PARAM;
        }
        ret = rtpa_fsus_servo_write_data(axis->servo_id,
                                         (rt_uint8_t)cmd->param_id,
                                         data,
                                         (rt_uint8_t)cmd->param_len,
                                         cmd->timeout_ms ? cmd->timeout_ms : 100U);
        return (ret == RT_EOK) ? RTPA_GIMBAL_RESULT_OK : RTPA_GIMBAL_RESULT_HW_ERROR;
    case RTPA_GIMBAL_CMD_SET_ID:
        ret = rtpa_fsus_servo_set_servo_id(axis->servo_id, (rt_uint8_t)cmd->param_value);
        if (ret == RT_EOK)
        {
            axis->servo_id = (rt_uint8_t)cmd->param_value;
        }
        return (ret == RT_EOK) ? RTPA_GIMBAL_RESULT_OK : RTPA_GIMBAL_RESULT_HW_ERROR;
    case RTPA_GIMBAL_CMD_SET_BAUD:
        ret = rtpa_fsus_servo_set_baudrate(axis->servo_id,
                                           (cmd->baudrate != 0U) ? cmd->baudrate : cmd->param_value);
        return (ret == RT_EOK) ? RTPA_GIMBAL_RESULT_OK : RTPA_GIMBAL_RESULT_HW_ERROR;
    default:
        return RTPA_GIMBAL_RESULT_BAD_CMD;
    }
}

rt_uint32_t rtpa_gimbal_exec_cmd(const struct rtpa_gimbal_cmd *cmd)
{
    rt_uint32_t result;

    rtpa_gimbal_lock();
    result = rtpa_gimbal_exec_cmd_locked((struct rtpa_gimbal_cmd *)cmd);
    rtpa_gimbal_to_block_locked(result);
    rtpa_gimbal_unlock();
    return result;
}

int rtpa_gimbal_set_target(rt_uint32_t axis, rt_int32_t target_mdeg, rt_bool_t relative)
{
    rt_uint32_t result;
    rt_int64_t resolved_target_mdeg = (rt_int64_t)target_mdeg;

    rtpa_gimbal_lock();
    if (!rtpa_gimbal_axis_ok(axis))
    {
        rtpa_gimbal_unlock();
        return -RT_EINVAL;
    }

    if (relative)
    {
        resolved_target_mdeg = (rt_int64_t)g_axes[axis].actual_mdeg +
                               (rt_int64_t)target_mdeg;
    }
    result = rtpa_gimbal_start_locked(axis,
                                      resolved_target_mdeg,
                                      RTPA_GIMBAL_DEF_INTERVAL_MS,
                                      0U,
                                      0U);
    rtpa_gimbal_to_block_locked(result);
    rtpa_gimbal_unlock();
    return (result == RTPA_GIMBAL_RESULT_OK) ? RT_EOK : -RT_ERROR;
}

int rtpa_gimbal_get_axis_status(rt_uint32_t axis, struct rtpa_gimbal_axis_status *status_out)
{
    struct rtpa_gimbal_block *block;

    if ((!rtpa_gimbal_axis_ok(axis)) || (status_out == RT_NULL))
    {
        return -RT_EINVAL;
    }

    rtpa_gimbal_lock();
    rtpa_gimbal_axis_to_block_locked(axis);
    block = rtpa_gimbal_block();
    if (block == RT_NULL)
    {
        rtpa_gimbal_unlock();
        return -RT_ERROR;
    }
    *status_out = block->axes[axis];
    rtpa_gimbal_unlock();
    return RT_EOK;
}

int rtpa_gimbal_init(void)
{
    struct rtpa_gimbal_block *block = rtpa_gimbal_block();
    rt_uint32_t i;
    rt_tick_t now = rt_tick_get();

    if (!g_gimbal_lock_ready)
    {
        rt_mutex_init(&g_gimbal_lock, "gimbal", RT_IPC_FLAG_FIFO);
        g_gimbal_lock_ready = RT_TRUE;
    }

    (void)rtpa_fsus_servo_init();

    rtpa_gimbal_lock();
    for (i = 0; i < RTPA_GIMBAL_AXIS_COUNT; i++)
    {
        rt_memset(&g_axes[i], 0, sizeof(g_axes[i]));
        g_axes[i].axis = (rt_uint8_t)i;
        g_axes[i].servo_id = (block != RT_NULL) ? (rt_uint8_t)block->axes[i].servo_id :
                                                (i == RTPA_GIMBAL_AXIS_PAN ?
                                                 RTPA_GIMBAL_DEFAULT_PAN_ID :
                                                 RTPA_GIMBAL_DEFAULT_TILT_ID);
        g_axes[i].speed_dps = RTPA_GIMBAL_DEF_VEL_DPS;
        g_axes[i].last_result = RTPA_GIMBAL_RESULT_OK;
        g_axes[i].last_error = RTPA_GIMBAL_RESULT_OK;
        g_axes[i].next_query_tick = now;
        g_axes[i].next_info_tick = now + rt_tick_from_millisecond(RTPA_GIMBAL_INFO_MS);
        g_axes[i].flags = 0U;
    }
    rtpa_gimbal_to_block_locked(RTPA_GIMBAL_RESULT_OK);
    rtpa_gimbal_unlock();
    return RT_EOK;
}

void rtpa_gimbal_poll(void)
{
    struct rtpa_gimbal_block *block = rtpa_gimbal_block();
    rt_tick_t now = rt_tick_get();
    rt_uint32_t i;
    rt_uint32_t seq;
    rt_uint32_t result = RTPA_GIMBAL_RESULT_OK;
    rt_int32_t err_mdeg;

    if ((block == RT_NULL) || (block->magic != RTPA_GIMBAL_MAGIC))
    {
        return;
    }

    rtpa_gimbal_lock();
    block->heartbeat++;

    for (i = 0; i < RTPA_GIMBAL_AXIS_COUNT; i++)
    {
        (void)rtpa_gimbal_query_axis_locked(i, RT_FALSE);

        if (g_axes[i].moving ||
            ((g_axes[i].flags & RTPA_GIMBAL_AXIS_FLAG_TARGET_PENDING) != 0U))
        {
            if (rtpa_fsus_servo_estop_active())
            {
                (void)rtpa_gimbal_stop_locked(i);
                rtpa_gimbal_set_fault_locked(&g_axes[i],
                                             RTPA_GIMBAL_RESULT_ESTOP,
                                             RTPA_GIMBAL_RESULT_ESTOP,
                                             RT_TRUE,
                                             RT_FALSE);
                rtpa_gimbal_set_flag_locked(&g_axes[i], RTPA_GIMBAL_AXIS_FLAG_ESTOP, RT_TRUE);
            }
            else if (((err_mdeg = rtpa_gimbal_abs32(g_axes[i].target_mdeg -
                                                    g_axes[i].actual_mdeg)) <=
                      RTPA_GIMBAL_TOL_MDEG) ||
                     rtpa_gimbal_low_height_tilt_near_safe_locked(&g_axes[i]))
            {
                if (g_axes[i].settle_ok_count < RTPA_GIMBAL_STABLE_SAMPLES)
                {
                    g_axes[i].settle_ok_count++;
                }
                if (g_axes[i].settle_ok_count >= RTPA_GIMBAL_STABLE_SAMPLES)
                {
                    g_axes[i].moving = RT_FALSE;
                    g_axes[i].recover_count = 0U;
                    g_axes[i].settle_retry_count = 0U;
                    rtpa_gimbal_set_flag_locked(&g_axes[i], RTPA_GIMBAL_AXIS_FLAG_TARGET_PENDING, RT_FALSE);
                    rtpa_gimbal_set_flag_locked(&g_axes[i], RTPA_GIMBAL_AXIS_FLAG_SETTLE_FAILED, RT_FALSE);
                    rtpa_gimbal_clear_fault_locked(&g_axes[i]);
                    g_axes[i].last_result = RTPA_GIMBAL_RESULT_OK;
                    g_axes[i].last_error = RTPA_GIMBAL_RESULT_OK;
                }
            }
            else if (rtpa_gimbal_tick_hit(now, g_axes[i].settle_check_tick) &&
                     (g_axes[i].settle_retry_count < RTPA_GIMBAL_SETTLE_RETRY_LIMIT))
            {
                g_axes[i].settle_ok_count = 0U;
                g_axes[i].settle_retry_count++;
                result = rtpa_gimbal_issue_target_locked(i, RT_TRUE);
            }
            else if (rtpa_gimbal_tick_hit(now, g_axes[i].settle_check_tick) &&
                     (g_axes[i].settle_retry_count >= RTPA_GIMBAL_SETTLE_RETRY_LIMIT))
            {
                rt_kprintf("gimbal settle failed: axis=%u target=%d actual=%d err=%d tol=%d\n",
                           (unsigned)i,
                           (int)g_axes[i].target_mdeg,
                           (int)g_axes[i].actual_mdeg,
                           (int)err_mdeg,
                           (int)RTPA_GIMBAL_TOL_MDEG);
                rtpa_gimbal_set_flag_locked(&g_axes[i], RTPA_GIMBAL_AXIS_FLAG_SETTLE_FAILED, RT_TRUE);
                rtpa_gimbal_set_fault_locked(&g_axes[i],
                                             RTPA_GIMBAL_RESULT_HW_ERROR,
                                             RTPA_GIMBAL_RESULT_HW_ERROR,
                                             RT_FALSE,
                                             RT_FALSE);
            }
            else if (!g_axes[i].moving)
            {
                if ((g_axes[i].recover_count < RTPA_GIMBAL_RECOVER_LIMIT) &&
                    (rtpa_gimbal_clear_error_with_fallback_locked(i) == RT_EOK))
                {
                    g_axes[i].recover_count++;
                    result = rtpa_gimbal_resume_locked(i);
                }
                else
                {
                    rtpa_gimbal_set_fault_locked(&g_axes[i],
                                                 RTPA_GIMBAL_RESULT_HW_ERROR,
                                                 RTPA_GIMBAL_RESULT_HW_ERROR,
                                                 RT_TRUE,
                                                 RT_FALSE);
                }
            }
            else if (rtpa_gimbal_tick_hit(now, g_axes[i].deadline_tick))
            {
                if ((g_axes[i].recover_count < RTPA_GIMBAL_RECOVER_LIMIT) &&
                    (rtpa_gimbal_clear_error_with_fallback_locked(i) == RT_EOK))
                {
                    g_axes[i].recover_count++;
                    result = rtpa_gimbal_resume_locked(i);
                }
                else
                {
                    rtpa_gimbal_set_fault_locked(&g_axes[i],
                                                 RTPA_GIMBAL_RESULT_HW_ERROR,
                                                 RTPA_GIMBAL_RESULT_HW_ERROR,
                                                 RT_TRUE,
                                                 RT_FALSE);
                }
            }
        }
        else if (g_axes[i].target_valid &&
                 g_axes[i].hold_authorized &&
                 g_axes[i].online &&
                 g_axes[i].enabled &&
                 ((g_axes[i].flags & (RTPA_GIMBAL_AXIS_FLAG_FAULT |
                                      RTPA_GIMBAL_AXIS_FLAG_ESTOP |
                                      RTPA_GIMBAL_AXIS_FLAG_SETTLE_FAILED)) == 0U))
        {
            err_mdeg = rtpa_gimbal_abs32(g_axes[i].target_mdeg -
                                         g_axes[i].actual_mdeg);
            if ((err_mdeg <= RTPA_GIMBAL_TOL_MDEG) ||
                rtpa_gimbal_low_height_tilt_near_safe_locked(&g_axes[i]))
            {
                g_axes[i].settle_retry_count = 0U;
            }
            else if (rtpa_gimbal_tick_hit(now, g_axes[i].settle_check_tick))
            {
                if (rtpa_gimbal_guard_target_locked(i, g_axes[i].target_mdeg) ==
                    RTPA_GIMBAL_RESULT_OK)
                {
                    g_axes[i].settle_ok_count = 0U;
                    if (g_axes[i].settle_retry_count < RTPA_GIMBAL_SETTLE_RETRY_LIMIT)
                    {
                        g_axes[i].settle_retry_count++;
                    }
                    rt_kprintf("gimbal idle hold retry: axis=%u retry=%u target=%d actual=%d err=%d tol=%d\n",
                               (unsigned)i,
                               (unsigned)g_axes[i].settle_retry_count,
                               (int)g_axes[i].target_mdeg,
                               (int)g_axes[i].actual_mdeg,
                               (int)err_mdeg,
                               (int)RTPA_GIMBAL_TOL_MDEG);
                    result = rtpa_gimbal_issue_target_locked(i, RT_FALSE);
                }
                else
                {
                    g_axes[i].settle_check_tick =
                        now + rt_tick_from_millisecond(RTPA_GIMBAL_IDLE_HOLD_MS);
                }
            }
        }
    }

    seq = block->cmd.seq;
    if ((seq != 0U) && (seq != g_last_seq) && (seq != block->cmd.ack))
    {
        result = rtpa_gimbal_exec_cmd_locked(&block->cmd);
        g_last_seq = seq;
        block->cmd.result = result;
        block->cmd.ack = seq;
        block->last_seq = seq;
        block->last_ack = seq;
    }

    rtpa_gimbal_to_block_locked(result);
    rtpa_gimbal_unlock();
}

static void rtpa_gimbal_print_mdeg(rt_int32_t value)
{
    if (value < 0)
    {
        rt_kprintf("-%u", (unsigned)(0 - value));
    }
    else
    {
        rt_kprintf("%u", (unsigned)value);
    }
}

void rtpa_gimbal_dump(void)
{
    rt_uint32_t i;

    rtpa_gimbal_lock();
    rtpa_gimbal_to_block_locked(RTPA_GIMBAL_RESULT_OK);
    for (i = 0; i < RTPA_GIMBAL_AXIS_COUNT; i++)
    {
        rt_kprintf("gimbal%u: id=%u online=%u en=%u moving=%u target=",
                   i,
                   (unsigned)g_axes[i].servo_id,
                   g_axes[i].online ? 1U : 0U,
                   g_axes[i].enabled ? 1U : 0U,
                   g_axes[i].moving ? 1U : 0U);
        rtpa_gimbal_print_mdeg(g_axes[i].target_mdeg);
        rt_kprintf(" actual=");
        rtpa_gimbal_print_mdeg(g_axes[i].actual_mdeg);
        rt_kprintf(" result=%u error=%u rec=%u\n",
                   (unsigned)g_axes[i].last_result,
                   (unsigned)g_axes[i].last_error,
                   (unsigned)g_axes[i].recover_count);
    }
    rtpa_gimbal_unlock();
}

#ifdef RT_USING_FINSH
static int gimbal_parse_axis(const char *text, rt_uint32_t *axis_out)
{
    char *end = RT_NULL;
    unsigned long value;
    rt_uint32_t axis;

    if ((text == RT_NULL) || (axis_out == RT_NULL))
    {
        return -RT_EINVAL;
    }

    if (rt_strcmp(text, "pan") == 0)
    {
        axis = RTPA_GIMBAL_AXIS_PAN;
    }
    else if (rt_strcmp(text, "tilt") == 0)
    {
        axis = RTPA_GIMBAL_AXIS_TILT;
    }
    else
    {
        value = strtoul(text, &end, 0);
        if ((end == text) || ((end != RT_NULL) && (*end != '\0')))
        {
            return -RT_EINVAL;
        }
        axis = (rt_uint32_t)value;
    }
    if (!rtpa_gimbal_axis_ok(axis))
    {
        return -RT_EINVAL;
    }

    *axis_out = axis;
    return RT_EOK;
}

static int gimbal_parse_raw_id(const char *text, rt_uint32_t *id_out)
{
    char *end = RT_NULL;
    unsigned long value;

    if ((text == RT_NULL) || (id_out == RT_NULL))
    {
        return -RT_EINVAL;
    }

    value = strtoul(text, &end, 0);
    if ((end == text) || ((end != RT_NULL) && (*end != '\0')) || (value > 255UL))
    {
        return -RT_EINVAL;
    }

    *id_out = (rt_uint32_t)value;
    return RT_EOK;
}

static int gimbal_status(int argc, char **argv)
{
    RT_UNUSED(argc);
    RT_UNUSED(argv);
    rtpa_gimbal_dump();
    return 0;
}
MSH_CMD_EXPORT(gimbal_status, show gimbal state);

static int gimbal_ping(int argc, char **argv)
{
    rt_bool_t online = RT_FALSE;
    rt_uint32_t axis = RTPA_GIMBAL_AXIS_PAN;
    rt_uint32_t raw_id;
    int ret;

    if (argc >= 2)
    {
        if (gimbal_parse_axis(argv[1], &axis) != RT_EOK)
        {
            if (gimbal_parse_raw_id(argv[1], &raw_id) == RT_EOK)
            {
                ret = rtpa_fsus_servo_ping((rt_uint8_t)raw_id, &online);
                rt_kprintf("gimbal_ping: raw id=%u ret=%d online=%u estop=%u\n",
                           (unsigned)raw_id,
                           ret,
                           online ? 1U : 0U,
                           rtpa_fsus_servo_estop_active() ? 1U : 0U);
                return 0;
            }
            rt_kprintf("usage: gimbal_ping [AXIS 0|1|pan|tilt or RAW_ID 0..255]\n");
            return 0;
        }
    }

    ret = rtpa_fsus_servo_ping(g_axes[axis].servo_id, &online);
    if (ret == RT_EOK)
    {
        rt_kprintf("gimbal%u ping: online=%u\n", (unsigned)axis, online ? 1U : 0U);
    }
    else
    {
        rt_kprintf("gimbal%u ping: fail ret=%d estop=%u\n",
                   (unsigned)axis,
                   ret,
                   rtpa_fsus_servo_estop_active() ? 1U : 0U);
    }
    return 0;
}
MSH_CMD_EXPORT(gimbal_ping, ping one gimbal axis);

static int gimbal_pingid(int argc, char **argv)
{
    rt_uint32_t raw_id;
    rt_bool_t online = RT_FALSE;
    int ret;

    if ((argc < 2) || (gimbal_parse_raw_id(argv[1], &raw_id) != RT_EOK))
    {
        rt_kprintf("usage: gimbal_pingid ID, ID=0..255\n");
        return 0;
    }

    ret = rtpa_fsus_servo_ping((rt_uint8_t)raw_id, &online);
    rt_kprintf("gimbal_pingid: id=%u ret=%d online=%u estop=%u\n",
               (unsigned)raw_id,
               ret,
               online ? 1U : 0U,
               rtpa_fsus_servo_estop_active() ? 1U : 0U);
    return 0;
}
MSH_CMD_EXPORT(gimbal_pingid, ping raw FSUS servo id);

static int gimbal_scanid(int argc, char **argv)
{
    rt_uint32_t start_id = 0U;
    rt_uint32_t end_id = 255U;
    rt_uint32_t id;
    rt_uint32_t hits = 0U;

    if (argc >= 2)
    {
        if (gimbal_parse_raw_id(argv[1], &start_id) != RT_EOK)
        {
            rt_kprintf("usage: gimbal_scanid [START_ID 0..255] [END_ID 0..255]\n");
            return 0;
        }
    }
    if (argc >= 3)
    {
        if (gimbal_parse_raw_id(argv[2], &end_id) != RT_EOK)
        {
            rt_kprintf("usage: gimbal_scanid [START_ID 0..255] [END_ID 0..255]\n");
            return 0;
        }
    }
    if ((start_id > 255U) || (end_id > 255U) || (start_id > end_id))
    {
        rt_kprintf("usage: gimbal_scanid [START_ID 0..255] [END_ID 0..255]\n");
        return 0;
    }

    rt_kprintf("gimbal_scanid: scanning ids %u..%u\n", (unsigned)start_id, (unsigned)end_id);
    for (id = start_id; id <= end_id; id++)
    {
        rt_bool_t online = RT_FALSE;
        int ret = rtpa_fsus_servo_ping((rt_uint8_t)id, &online);

        if ((ret == RT_EOK) && online)
        {
            rt_kprintf("gimbal_scanid: hit id=%u\n", (unsigned)id);
            hits++;
        }
        else if (((id - start_id) % 16U) == 15U)
        {
            rt_kprintf("gimbal_scanid: progress=%u/%u\n",
                       (unsigned)(id - start_id + 1U),
                       (unsigned)(end_id - start_id + 1U));
        }
    }
    rt_kprintf("gimbal_scanid: total=%u range=%u..%u\n",
               (unsigned)hits,
               (unsigned)start_id,
               (unsigned)end_id);
    return 0;
}
MSH_CMD_EXPORT(gimbal_scanid, scan raw FSUS servo ids in range);

static int gimbal_scan(int argc, char **argv)
{
    return gimbal_scanid(argc, argv);
}
MSH_CMD_EXPORT(gimbal_scan, scan raw FSUS servo ids in range);

static int gimbal_setid_raw(int argc, char **argv)
{
    rt_uint32_t current_id;
    rt_uint32_t new_id;
    rt_bool_t new_online = RT_FALSE;
    rt_bool_t old_online = RT_FALSE;
    int ret;

    if (argc < 3)
    {
        rt_kprintf("usage: gimbal_setid_raw OLD_ID NEW_ID\n");
        return 0;
    }

    if ((gimbal_parse_raw_id(argv[1], &current_id) != RT_EOK) ||
        (gimbal_parse_raw_id(argv[2], &new_id) != RT_EOK))
    {
        rt_kprintf("usage: gimbal_setid_raw OLD_ID NEW_ID; ids must be 0..255\n");
        return 0;
    }

    ret = rtpa_fsus_servo_set_servo_id((rt_uint8_t)current_id, (rt_uint8_t)new_id);
    if (ret == RT_EOK)
    {
        (void)rtpa_fsus_servo_ping((rt_uint8_t)new_id, &new_online);
        (void)rtpa_fsus_servo_ping((rt_uint8_t)current_id, &old_online);
    }
    rt_kprintf("gimbal_setid_raw: id %u -> %u ret=%d new_online=%u old_online=%u estop=%u\n",
               (unsigned)current_id,
               (unsigned)new_id,
               ret,
               new_online ? 1U : 0U,
               old_online ? 1U : 0U,
               rtpa_fsus_servo_estop_active() ? 1U : 0U);
    return 0;
}
MSH_CMD_EXPORT(gimbal_setid_raw, set raw FSUS servo id);

static int gimbal_set_id(int argc, char **argv)
{
    return gimbal_setid_raw(argc, argv);
}
MSH_CMD_EXPORT(gimbal_set_id, set raw FSUS servo id);

static int gimbal_pins(int argc, char **argv)
{
    RT_UNUSED(argc);
    RT_UNUSED(argv);
    rtpa_fsus_servo_debug_dump();
    return 0;
}
MSH_CMD_EXPORT(gimbal_pins, show gimbal UART bus pins);

static int gimbal_uart_diag(int argc, char **argv)
{
    RT_UNUSED(argc);
    RT_UNUSED(argv);
    rtpa_fsus_servo_uart_diag();
    return 0;
}
MSH_CMD_EXPORT(gimbal_uart_diag, show gimbal UART1 registers);

static int gimbal_estop_diag(int argc, char **argv)
{
    rt_uint32_t samples = 10U;
    rt_uint32_t interval_ms = 100U;

    if (argc >= 2)
    {
        samples = (rt_uint32_t)strtoul(argv[1], RT_NULL, 0);
    }
    if (argc >= 3)
    {
        interval_ms = (rt_uint32_t)strtoul(argv[2], RT_NULL, 0);
    }
    rtpa_fsus_servo_estop_diag(samples, interval_ms);
    return 0;
}
MSH_CMD_EXPORT(gimbal_estop_diag, sample GPIO1_D7 estop input);

static int gimbal_abs(int argc, char **argv)
{
    rt_uint32_t axis;
    rt_int32_t target_mdeg;

    if (argc < 3)
    {
        rt_kprintf("usage: gimbal_abs AXIS TARGET_MDEG\n");
        return 0;
    }

    if (gimbal_parse_axis(argv[1], &axis) != RT_EOK)
    {
        rt_kprintf("usage: gimbal_abs AXIS TARGET_MDEG\n");
        return 0;
    }
    target_mdeg = (rt_int32_t)strtol(argv[2], RT_NULL, 0);
    if (rtpa_gimbal_set_target(axis, target_mdeg, RT_FALSE) != RT_EOK)
    {
        rt_kprintf("gimbal_abs: fail\n");
    }
    return 0;
}
MSH_CMD_EXPORT(gimbal_abs, move one gimbal axis to target mdeg);

static int gimbal_rel(int argc, char **argv)
{
    rt_uint32_t axis;
    rt_int32_t delta_mdeg;

    if (argc < 3)
    {
        rt_kprintf("usage: gimbal_rel AXIS DELTA_MDEG\n");
        return 0;
    }

    if (gimbal_parse_axis(argv[1], &axis) != RT_EOK)
    {
        rt_kprintf("usage: gimbal_rel AXIS DELTA_MDEG\n");
        return 0;
    }
    delta_mdeg = (rt_int32_t)strtol(argv[2], RT_NULL, 0);
    if (rtpa_gimbal_set_target(axis, delta_mdeg, RT_TRUE) != RT_EOK)
    {
        rt_kprintf("gimbal_rel: fail\n");
    }
    return 0;
}
MSH_CMD_EXPORT(gimbal_rel, move one gimbal axis by delta mdeg);

static int gimbal_stop(int argc, char **argv)
{
    rt_uint32_t axis;
    rt_uint32_t result;

    if (argc < 2)
    {
        rt_kprintf("usage: gimbal_stop AXIS\n");
        return 0;
    }

    if (gimbal_parse_axis(argv[1], &axis) != RT_EOK)
    {
        rt_kprintf("usage: gimbal_stop AXIS\n");
        return 0;
    }
    rtpa_gimbal_lock();
    result = rtpa_gimbal_stop_locked(axis);
    rtpa_gimbal_to_block_locked(result);
    rtpa_gimbal_unlock();
    rt_kprintf("gimbal_stop: result=%u\n", (unsigned)result);
    return 0;
}
MSH_CMD_EXPORT(gimbal_stop, stop one gimbal axis);

static int gimbal_angle(int argc, char **argv)
{
    rt_uint32_t axis = RTPA_GIMBAL_AXIS_PAN;
    rt_int32_t angle_mdeg = 0;
    int ret_angle;
    int ret_mturn = RT_EOK;

    if (argc >= 2)
    {
        if (gimbal_parse_axis(argv[1], &axis) != RT_EOK)
        {
            rt_kprintf("usage: gimbal_angle [0|1]\n");
            return 0;
        }
    }

    ret_mturn = rtpa_fsus_servo_query_angle_mturn(g_axes[axis].servo_id, &angle_mdeg);
    ret_angle = -RT_ERROR;
    if (ret_mturn != RT_EOK)
    {
        ret_angle = rtpa_fsus_servo_query_angle(g_axes[axis].servo_id, &angle_mdeg);
        if (ret_angle == RT_EOK)
        {
            angle_mdeg = rtpa_gimbal_normalize_near(angle_mdeg, g_axes[axis].target_mdeg);
        }
    }

    if ((ret_angle == RT_EOK) || (ret_mturn == RT_EOK))
    {
        rtpa_gimbal_lock();
        g_axes[axis].online = RT_TRUE;
        g_axes[axis].enabled = RT_TRUE;
        g_axes[axis].actual_mdeg = angle_mdeg;
        g_axes[axis].last_result = RTPA_GIMBAL_RESULT_OK;
        g_axes[axis].last_error = RTPA_GIMBAL_RESULT_OK;
        rtpa_gimbal_clear_fault_locked(&g_axes[axis]);
        rtpa_gimbal_axis_to_block_locked(axis);
        rtpa_gimbal_unlock();
        rt_kprintf("gimbal%u angle: ", (unsigned)axis);
        rtpa_gimbal_print_mdeg(angle_mdeg);
        rt_kprintf(" mdeg\n");
    }
    else
    {
        rt_kprintf("gimbal%u angle: fail ret_angle=%d ret_mturn=%d estop=%u\n",
                   (unsigned)axis,
                   ret_angle,
                   ret_mturn,
                   rtpa_fsus_servo_estop_active() ? 1U : 0U);
    }
    return 0;
}
MSH_CMD_EXPORT(gimbal_angle, read one gimbal axis angle);

static int gimbal_damp(int argc, char **argv)
{
    rt_uint32_t axis;
    rt_uint16_t power_mw = RTPA_GIMBAL_DEF_DAMP_MW;
    int ret;

    if (argc < 2)
    {
        rt_kprintf("usage: gimbal_damp AXIS [POWER_MW]\n");
        return 0;
    }
    if (gimbal_parse_axis(argv[1], &axis) != RT_EOK)
    {
        rt_kprintf("usage: gimbal_damp AXIS [POWER_MW]\n");
        return 0;
    }
    if (argc >= 3)
    {
        power_mw = (rt_uint16_t)strtoul(argv[2], RT_NULL, 0);
    }

    if (!rtpa_motion_external_motion_allowed())
    {
        rt_kprintf("gimbal_damp: linkage busy\n");
        return -RT_EBUSY;
    }
    ret = rtpa_fsus_servo_damping(g_axes[axis].servo_id, power_mw);
    rt_kprintf("gimbal_damp: axis=%u power=%u ret=%d\n",
               (unsigned)axis, (unsigned)power_mw, ret);
    return 0;
}
MSH_CMD_EXPORT(gimbal_damp, damping mode for one gimbal axis);

static int gimbal_wheel(int argc, char **argv)
{
    rt_uint32_t axis;
    rt_uint8_t method;
    rt_uint16_t speed_dps;
    rt_uint16_t value = 0U;
    int ret;

    if (argc < 4)
    {
        rt_kprintf("usage: gimbal_wheel AXIS METHOD SPEED_DPS [VALUE]\n");
        return 0;
    }
    if (gimbal_parse_axis(argv[1], &axis) != RT_EOK)
    {
        rt_kprintf("usage: gimbal_wheel AXIS METHOD SPEED_DPS [VALUE]\n");
        return 0;
    }

    method = (rt_uint8_t)strtoul(argv[2], RT_NULL, 0);
    speed_dps = (rt_uint16_t)strtoul(argv[3], RT_NULL, 0);
    if (argc >= 5)
    {
        value = (rt_uint16_t)strtoul(argv[4], RT_NULL, 0);
    }

    if (!rtpa_motion_external_motion_allowed())
    {
        rt_kprintf("gimbal_wheel: linkage busy\n");
        return -RT_EBUSY;
    }

    rtpa_gimbal_lock();
    ret = (int)rtpa_gimbal_guard_wheel_locked(axis, speed_dps);
    rtpa_gimbal_unlock();
    if (ret != (int)RTPA_GIMBAL_RESULT_OK)
    {
        rt_kprintf("gimbal_wheel: blocked by safety result=%d\n", ret);
        return 0;
    }
    ret = rtpa_fsus_servo_wheel(g_axes[axis].servo_id, method, speed_dps, value);
    rt_kprintf("gimbal_wheel: axis=%u method=%u speed=%u value=%u ret=%d\n",
               (unsigned)axis, (unsigned)method, (unsigned)speed_dps, (unsigned)value, ret);
    return 0;
}
MSH_CMD_EXPORT(gimbal_wheel, wheel mode for one gimbal axis);

static int gimbal_read(int argc, char **argv)
{
    rt_uint32_t axis;
    rt_uint8_t param;
    rt_uint8_t data[8];
    rt_uint8_t len = 0U;
    int ret;
    rt_uint32_t i;

    if (argc < 3)
    {
        rt_kprintf("usage: gimbal_read AXIS PARAM\n");
        return 0;
    }
    if (gimbal_parse_axis(argv[1], &axis) != RT_EOK)
    {
        rt_kprintf("usage: gimbal_read AXIS PARAM\n");
        return 0;
    }
    param = (rt_uint8_t)strtoul(argv[2], RT_NULL, 0);
    ret = rtpa_fsus_servo_read_data(g_axes[axis].servo_id, param, data, &len, 100U);
    rt_kprintf("gimbal_read: axis=%u param=%u ret=%d len=%u data=",
               (unsigned)axis, (unsigned)param, ret, (unsigned)len);
    for (i = 0; i < len; i++)
    {
        rt_kprintf("%02x ", data[i]);
    }
    rt_kprintf("\n");
    return 0;
}
MSH_CMD_EXPORT(gimbal_read, read one gimbal parameter);

static int gimbal_write(int argc, char **argv)
{
    rt_uint32_t axis;
    rt_uint8_t param;
    rt_uint32_t value;
    rt_uint8_t len;
    rt_uint8_t data[4];
    int ret;

    if (argc < 4)
    {
        rt_kprintf("usage: gimbal_write AXIS PARAM VALUE [LEN]\n");
        return 0;
    }
    if (gimbal_parse_axis(argv[1], &axis) != RT_EOK)
    {
        rt_kprintf("usage: gimbal_write AXIS PARAM VALUE [LEN]\n");
        return 0;
    }

    param = (rt_uint8_t)strtoul(argv[2], RT_NULL, 0);
    value = (rt_uint32_t)strtoul(argv[3], RT_NULL, 0);
    len = (argc >= 5) ? (rt_uint8_t)strtoul(argv[4], RT_NULL, 0) : 1U;
    if ((len == 0U) || (len > sizeof(data)))
    {
        rt_kprintf("gimbal_write: len must be 1..4\n");
        return 0;
    }

    data[0] = (rt_uint8_t)(value & 0xffU);
    data[1] = (rt_uint8_t)((value >> 8) & 0xffU);
    data[2] = (rt_uint8_t)((value >> 16) & 0xffU);
    data[3] = (rt_uint8_t)((value >> 24) & 0xffU);
    ret = rtpa_fsus_servo_write_data(g_axes[axis].servo_id, param, data, len, 100U);
    rt_kprintf("gimbal_write: axis=%u param=%u value=0x%08x len=%u ret=%d\n",
               (unsigned)axis, (unsigned)param, (unsigned)value, (unsigned)len, ret);
    return 0;
}
MSH_CMD_EXPORT(gimbal_write, write one gimbal parameter);

static int gimbal_setid(int argc, char **argv)
{
    rt_uint32_t axis;
    rt_uint32_t new_id;
    rt_uint32_t old_id;
    rt_bool_t online = RT_FALSE;
    int ret;

    if (argc < 3)
    {
        rt_kprintf("usage: gimbal_setid AXIS NEW_ID\n");
        return 0;
    }
    if (gimbal_parse_axis(argv[1], &axis) != RT_EOK)
    {
        rt_kprintf("usage: gimbal_setid AXIS NEW_ID\n");
        return 0;
    }
    if (gimbal_parse_raw_id(argv[2], &new_id) != RT_EOK)
    {
        rt_kprintf("usage: gimbal_setid AXIS NEW_ID; NEW_ID must be 0..255\n");
        return 0;
    }

    old_id = g_axes[axis].servo_id;
    ret = rtpa_fsus_servo_set_servo_id((rt_uint8_t)old_id, (rt_uint8_t)new_id);
    if (ret == RT_EOK)
    {
        g_axes[axis].servo_id = (rt_uint8_t)new_id;
        (void)rtpa_fsus_servo_ping((rt_uint8_t)new_id, &online);
    }
    rt_kprintf("gimbal_setid: axis=%u id %u -> %u ret=%d online=%u estop=%u\n",
               (unsigned)axis,
               (unsigned)old_id,
               (unsigned)new_id,
               ret,
               online ? 1U : 0U,
               rtpa_fsus_servo_estop_active() ? 1U : 0U);
    return 0;
}
MSH_CMD_EXPORT(gimbal_setid, set one gimbal servo id);

static int gimbal_baud(int argc, char **argv)
{
    rt_uint32_t axis;
    rt_uint32_t baudrate;
    int ret;

    if (argc < 3)
    {
        rt_kprintf("usage: gimbal_baud AXIS BAUDRATE\n");
        return 0;
    }
    if (gimbal_parse_axis(argv[1], &axis) != RT_EOK)
    {
        rt_kprintf("usage: gimbal_baud AXIS BAUDRATE\n");
        return 0;
    }

    baudrate = (rt_uint32_t)strtoul(argv[2], RT_NULL, 0);
    ret = rtpa_fsus_servo_set_baudrate(g_axes[axis].servo_id, baudrate);
    rt_kprintf("gimbal_baud: axis=%u baud=%u ret=%d\n",
               (unsigned)axis, (unsigned)baudrate, ret);
    return 0;
}
MSH_CMD_EXPORT(gimbal_baud, set one gimbal servo baudrate);

static int gimbal_clear(int argc, char **argv)
{
    rt_uint32_t axis;
    int ret;

    if (argc < 2)
    {
        rt_kprintf("usage: gimbal_clear AXIS\n");
        return 0;
    }
    if (gimbal_parse_axis(argv[1], &axis) != RT_EOK)
    {
        rt_kprintf("usage: gimbal_clear AXIS\n");
        return 0;
    }

    rtpa_gimbal_lock();
    ret = rtpa_fsus_servo_clear_error(g_axes[axis].servo_id);
    if (ret == RT_EOK)
    {
        (void)rtpa_gimbal_query_axis_locked(axis, RT_TRUE);
    }
    rtpa_gimbal_unlock();
    rt_kprintf("gimbal_clear: axis=%u ret=%d\n", (unsigned)axis, ret);
    return 0;
}
MSH_CMD_EXPORT(gimbal_clear, clear one gimbal axis error);
#endif
