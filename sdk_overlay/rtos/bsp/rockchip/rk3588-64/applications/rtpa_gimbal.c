/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <rtthread.h>
#include <stdlib.h>

#include "rtpa_fsus_servo.h"
#include "rtpa_gimbal.h"
#include "rtpa_shm.h"

#ifdef RT_USING_FINSH
#include <finsh.h>
#endif

#define RTPA_GIMBAL_QUERY_MS            50U
#define RTPA_GIMBAL_OFFLINE_QUERY_MS    1000U
#define RTPA_GIMBAL_INFO_MS             500U
#define RTPA_GIMBAL_TOL_MDEG            2000
#define RTPA_GIMBAL_SAFE_HEIGHT_MM      20
#define RTPA_GIMBAL_SAFE_TILT_MIN_MDEG  0
#define RTPA_GIMBAL_SAFE_TILT_EPS_MDEG  500
#define RTPA_GIMBAL_SAFE_PAN_LIMIT_MDEG 30000
#define RTPA_GIMBAL_MOVE_MIN_MS         1500U
#define RTPA_GIMBAL_MOVE_PAD_MS         2500U
#define RTPA_GIMBAL_MOVE_MAX_MS         30000U
#define RTPA_GIMBAL_RECOVER_LIMIT       3U
#define RTPA_GIMBAL_DEF_INTERVAL_MS     1000U
#define RTPA_GIMBAL_DEF_VEL_DPS         120U
#define RTPA_GIMBAL_DEF_DAMP_MW         300U

struct rtpa_gimbal_axis_rt
{
    rt_uint8_t axis;
    rt_uint8_t servo_id;
    rt_bool_t online;
    rt_bool_t enabled;
    rt_bool_t moving;
    rt_bool_t use_velocity;
    rt_int32_t target_mdeg;
    rt_int32_t actual_mdeg;
    rt_uint32_t speed_dps;
    rt_uint32_t last_result;
    rt_uint32_t last_error;
    rt_uint32_t error_count;
    rt_uint32_t recover_count;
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

static rt_int32_t rtpa_gimbal_abs32(rt_int32_t value)
{
    return (value < 0) ? -value : value;
}

static rt_uint32_t rtpa_gimbal_guard_target_locked(rt_uint32_t axis_id,
                                                   rt_int32_t target_mdeg)
{
    struct rtpa_stepper_block *stepper;
    const struct rtpa_stepper_motor_status *height;
    rt_int32_t actual_linear_um;

    if (axis_id == RTPA_GIMBAL_AXIS_TILT)
    {
        if (target_mdeg < RTPA_GIMBAL_SAFE_TILT_MIN_MDEG)
        {
            return RTPA_GIMBAL_RESULT_BAD_PARAM;
        }
    }

    stepper = rtpa_stepper_block();
    if ((stepper == RT_NULL) || (stepper->magic != RTPA_STEPPER_MAGIC))
    {
        return RTPA_GIMBAL_RESULT_OK;
    }

    height = &stepper->motors[RTPA_STEPPER_AXIS_LINEAR];
    actual_linear_um = height->actual_linear_um;
    if (actual_linear_um <= (RTPA_GIMBAL_SAFE_HEIGHT_MM * 1000))
    {
        if (axis_id == RTPA_GIMBAL_AXIS_PAN)
        {
            if ((g_axes[RTPA_GIMBAL_AXIS_TILT].actual_mdeg <= RTPA_GIMBAL_SAFE_TILT_EPS_MDEG) &&
                (rtpa_gimbal_abs32(target_mdeg) > RTPA_GIMBAL_SAFE_PAN_LIMIT_MDEG))
            {
                return RTPA_GIMBAL_RESULT_BAD_PARAM;
            }
        }
        else if (axis_id == RTPA_GIMBAL_AXIS_TILT)
        {
            if ((target_mdeg <= RTPA_GIMBAL_SAFE_TILT_EPS_MDEG) &&
                (rtpa_gimbal_abs32(g_axes[RTPA_GIMBAL_AXIS_PAN].actual_mdeg) >
                 RTPA_GIMBAL_SAFE_PAN_LIMIT_MDEG))
            {
                return RTPA_GIMBAL_RESULT_BAD_PARAM;
            }
        }
    }
    else
    {
        return RTPA_GIMBAL_RESULT_OK;
    }

    return RTPA_GIMBAL_RESULT_OK;
}

static rt_bool_t rtpa_gimbal_tick_hit(rt_tick_t now, rt_tick_t target)
{
    return ((rt_int32_t)(now - target) >= 0) ? RT_TRUE : RT_FALSE;
}

static rt_bool_t rtpa_gimbal_try_fallback_servo_id_locked(rt_uint32_t axis_id)
{
    struct rtpa_gimbal_axis_rt *axis;
    rt_bool_t online = RT_FALSE;

    if (!rtpa_gimbal_axis_ok(axis_id))
    {
        return RT_FALSE;
    }

    axis = &g_axes[axis_id];
    if ((axis_id != RTPA_GIMBAL_AXIS_TILT) ||
        (axis->servo_id != RTPA_GIMBAL_DEFAULT_TILT_ID) ||
        (g_axes[RTPA_GIMBAL_AXIS_PAN].servo_id == 0U))
    {
        return RT_FALSE;
    }

    if ((rtpa_fsus_servo_ping(0U, &online) != RT_EOK) || !online)
    {
        return RT_FALSE;
    }

    axis->servo_id = 0U;
    axis->recover_count = 0U;
    rt_kprintf("gimbal%u fallback servo id: %u -> 0\n",
               (unsigned)axis_id,
               (unsigned)RTPA_GIMBAL_DEFAULT_TILT_ID);
    return RT_TRUE;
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
    axis->deadline_tick = rt_tick_get() + rt_tick_from_millisecond(RTPA_GIMBAL_QUERY_MS);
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
    axis->last_result = src->last_result;
    axis->last_error = src->last_error;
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

    ret = rtpa_fsus_servo_query_angle(axis->servo_id, &angle_mdeg);
    if (ret != RT_EOK)
    {
        ret = rtpa_fsus_servo_query_angle_mturn(axis->servo_id, &angle_mdeg);
    }
    if ((ret != RT_EOK) && rtpa_gimbal_try_fallback_servo_id_locked(axis_id))
    {
        ret = rtpa_fsus_servo_query_angle(axis->servo_id, &angle_mdeg);
        if (ret != RT_EOK)
        {
            ret = rtpa_fsus_servo_query_angle_mturn(axis->servo_id, &angle_mdeg);
        }
    }
    if (ret != RT_EOK)
    {
        rt_bool_t estop_active = rtpa_fsus_servo_estop_active();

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
    axis->last_result = RTPA_GIMBAL_RESULT_OK;
    axis->last_error = RTPA_GIMBAL_RESULT_OK;
    rtpa_gimbal_clear_fault_locked(axis);
    axis->next_query_tick = now + rt_tick_from_millisecond(RTPA_GIMBAL_QUERY_MS);

    if (force || rtpa_gimbal_tick_hit(now, axis->next_info_tick))
    {
        (void)rtpa_gimbal_pull_info_locked(axis);
        axis->next_info_tick = now + rt_tick_from_millisecond(RTPA_GIMBAL_INFO_MS);
    }

    return RT_EOK;
}

static rt_uint32_t rtpa_gimbal_start_locked(rt_uint32_t axis_id,
                                            rt_int32_t target_mdeg,
                                            rt_uint32_t interval_ms,
                                            rt_uint32_t velocity_dps,
                                            rt_uint16_t power_mw)
{
    struct rtpa_gimbal_axis_rt *axis;
    rt_uint32_t timeout_ms;
    int ret;

    if (!rtpa_gimbal_axis_ok(axis_id))
    {
        return RTPA_GIMBAL_RESULT_BAD_AXIS;
    }

    axis = &g_axes[axis_id];
    timeout_ms = rtpa_gimbal_guard_target_locked(axis_id, target_mdeg);
    if (timeout_ms != RTPA_GIMBAL_RESULT_OK)
    {
        axis->last_result = timeout_ms;
        axis->last_error = timeout_ms;
        axis->moving = RT_FALSE;
        rtpa_gimbal_set_flag_locked(axis, RTPA_GIMBAL_AXIS_FLAG_TARGET_PENDING, RT_FALSE);
        return timeout_ms;
    }
    axis->target_mdeg = target_mdeg;
    axis->enabled = RT_TRUE;
    axis->moving = RT_FALSE;
    axis->use_velocity = (velocity_dps != 0U) ? RT_TRUE : RT_FALSE;
    axis->speed_dps = (velocity_dps != 0U) ? velocity_dps : RTPA_GIMBAL_DEF_VEL_DPS;
    axis->last_interval_ms = interval_ms;
    axis->last_accel_ms = 100U;
    axis->last_decel_ms = 100U;
    axis->last_power_mw = power_mw;
    rtpa_gimbal_set_flag_locked(axis, RTPA_GIMBAL_AXIS_FLAG_TARGET_PENDING, RT_TRUE);
    rtpa_gimbal_clear_fault_locked(axis);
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

    ret = rtpa_gimbal_query_axis_locked(axis_id, RT_TRUE);
    if (ret != RT_EOK)
    {
        return RTPA_GIMBAL_RESULT_HW_ERROR;
    }

    if (velocity_dps != 0U)
    {
        ret = rtpa_fsus_servo_move_abs_velocity(axis->servo_id,
                                                target_mdeg,
                                                velocity_dps,
                                                100U,
                                                100U,
                                                power_mw);
    }
    else
    {
        ret = rtpa_fsus_servo_move_abs(axis->servo_id,
                                       target_mdeg,
                                       interval_ms,
                                       power_mw);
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
                                          target_mdeg,
                                          interval_ms,
                                          velocity_dps);
    axis->moving = RT_TRUE;
    axis->last_result = RTPA_GIMBAL_RESULT_OK;
    axis->last_error = RTPA_GIMBAL_RESULT_OK;
    axis->deadline_tick = rt_tick_get() + rt_tick_from_millisecond(timeout_ms);
    return RTPA_GIMBAL_RESULT_OK;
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
    axis->moving = RT_FALSE;
    rtpa_gimbal_set_flag_locked(axis, RTPA_GIMBAL_AXIS_FLAG_TARGET_PENDING, RT_FALSE);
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
                                        axis->actual_mdeg + target_mdeg,
                                        cmd->interval_ms,
                                        cmd->velocity_dps,
                                        (rt_uint16_t)cmd->power_mw);
    case RTPA_GIMBAL_CMD_STOP:
        return rtpa_gimbal_stop_locked(axis_id);
    case RTPA_GIMBAL_CMD_DAMPING:
        ret = rtpa_fsus_servo_damping(axis->servo_id, (rt_uint16_t)cmd->power_mw);
        return (ret == RT_EOK) ? RTPA_GIMBAL_RESULT_OK : RTPA_GIMBAL_RESULT_HW_ERROR;
    case RTPA_GIMBAL_CMD_WHEEL:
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

    rtpa_gimbal_lock();
    if (!rtpa_gimbal_axis_ok(axis))
    {
        rtpa_gimbal_unlock();
        return -RT_EINVAL;
    }

    if (relative)
    {
        target_mdeg += g_axes[axis].actual_mdeg;
    }
    result = rtpa_gimbal_start_locked(axis,
                                      target_mdeg,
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

    if ((block == RT_NULL) || (block->magic != RTPA_GIMBAL_MAGIC))
    {
        return;
    }

    rtpa_gimbal_lock();
    block->heartbeat++;

    for (i = 0; i < RTPA_GIMBAL_AXIS_COUNT; i++)
    {
        if (g_axes[i].moving ||
            ((g_axes[i].flags & RTPA_GIMBAL_AXIS_FLAG_TARGET_PENDING) != 0U))
        {
            (void)rtpa_gimbal_query_axis_locked(i, RT_FALSE);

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
            else if (rtpa_gimbal_abs32(g_axes[i].target_mdeg - g_axes[i].actual_mdeg) <=
                     RTPA_GIMBAL_TOL_MDEG)
            {
                g_axes[i].moving = RT_FALSE;
                g_axes[i].recover_count = 0U;
                rtpa_gimbal_set_flag_locked(&g_axes[i], RTPA_GIMBAL_AXIS_FLAG_TARGET_PENDING, RT_FALSE);
                rtpa_gimbal_clear_fault_locked(&g_axes[i]);
                g_axes[i].last_result = RTPA_GIMBAL_RESULT_OK;
                g_axes[i].last_error = RTPA_GIMBAL_RESULT_OK;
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

void rtpa_gimbal_dump(void)
{
    rt_uint32_t i;

    rtpa_gimbal_lock();
    for (i = 0; i < RTPA_GIMBAL_AXIS_COUNT; i++)
    {
        rt_kprintf("gimbal%u: id=%u online=%u en=%u moving=%u target=%d actual=%d result=%u error=%u rec=%u\n",
                   i,
                   (unsigned)g_axes[i].servo_id,
                   g_axes[i].online ? 1U : 0U,
                   g_axes[i].enabled ? 1U : 0U,
                   g_axes[i].moving ? 1U : 0U,
                   (int)g_axes[i].target_mdeg,
                   (int)g_axes[i].actual_mdeg,
                   (unsigned)g_axes[i].last_result,
                   (unsigned)g_axes[i].last_error,
                   (unsigned)g_axes[i].recover_count);
    }
    rtpa_gimbal_unlock();
}

#ifdef RT_USING_FINSH
static int gimbal_parse_axis(const char *text, rt_uint32_t *axis_out)
{
    rt_uint32_t axis;

    if ((text == RT_NULL) || (axis_out == RT_NULL))
    {
        return -RT_EINVAL;
    }

    axis = (rt_uint32_t)strtoul(text, RT_NULL, 0);
    if (!rtpa_gimbal_axis_ok(axis))
    {
        return -RT_EINVAL;
    }

    *axis_out = axis;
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
    int ret;

    if (argc >= 2)
    {
        if (gimbal_parse_axis(argv[1], &axis) != RT_EOK)
        {
            rt_kprintf("usage: gimbal_ping [0|1]\n");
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

static int gimbal_scanid(int argc, char **argv)
{
    rt_uint32_t start_id = 0U;
    rt_uint32_t end_id = 255U;
    rt_uint32_t id;
    rt_uint32_t hits = 0U;

    if (argc >= 2)
    {
        start_id = (rt_uint32_t)strtoul(argv[1], RT_NULL, 0);
    }
    if (argc >= 3)
    {
        end_id = (rt_uint32_t)strtoul(argv[2], RT_NULL, 0);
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

static int gimbal_setid_raw(int argc, char **argv)
{
    rt_uint32_t current_id;
    rt_uint32_t new_id;
    rt_bool_t online = RT_FALSE;
    int ret;

    if (argc < 3)
    {
        rt_kprintf("usage: gimbal_setid_raw OLD_ID NEW_ID\n");
        return 0;
    }

    current_id = (rt_uint32_t)strtoul(argv[1], RT_NULL, 0);
    new_id = (rt_uint32_t)strtoul(argv[2], RT_NULL, 0);
    if ((current_id > 255U) || (new_id > 255U))
    {
        rt_kprintf("usage: gimbal_setid_raw OLD_ID NEW_ID; ids must be 0..255\n");
        return 0;
    }

    ret = rtpa_fsus_servo_set_servo_id((rt_uint8_t)current_id, (rt_uint8_t)new_id);
    if (ret == RT_EOK)
    {
        (void)rtpa_fsus_servo_ping((rt_uint8_t)new_id, &online);
    }
    rt_kprintf("gimbal_setid_raw: old_id=%u new_id=%u ret=%d online=%u\n",
               (unsigned)current_id,
               (unsigned)new_id,
               ret,
               online ? 1U : 0U);
    return 0;
}
MSH_CMD_EXPORT(gimbal_setid_raw, set raw FSUS servo id);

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

    if (argc >= 2)
    {
        if (gimbal_parse_axis(argv[1], &axis) != RT_EOK)
        {
            rt_kprintf("usage: gimbal_angle [0|1]\n");
            return 0;
        }
    }

    if ((rtpa_fsus_servo_query_angle(g_axes[axis].servo_id, &angle_mdeg) == RT_EOK) ||
        (rtpa_fsus_servo_query_angle_mturn(g_axes[axis].servo_id, &angle_mdeg) == RT_EOK))
    {
        rt_kprintf("gimbal%u angle: %d mdeg\n", (unsigned)axis, (int)angle_mdeg);
    }
    else
    {
        rt_kprintf("gimbal%u angle: fail\n", (unsigned)axis);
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
    rt_uint8_t new_id;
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

    new_id = (rt_uint8_t)strtoul(argv[2], RT_NULL, 0);
    ret = rtpa_fsus_servo_set_servo_id(g_axes[axis].servo_id, new_id);
    if (ret == RT_EOK)
    {
        g_axes[axis].servo_id = new_id;
    }
    rt_kprintf("gimbal_setid: axis=%u new_id=%u ret=%d\n",
               (unsigned)axis, (unsigned)new_id, ret);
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
