/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <rthw.h>
#include <rtthread.h>

#include "rtpa_gimbal.h"
#include "rtpa_fsus_servo.h"
#include "rtpa_mks_servo_can.h"
#include "rtpa_motion.h"
#include "rtpa_shm.h"
#include "rtpa_stepper.h"

#ifdef RT_USING_FINSH
#include <finsh.h>
#endif

#define RTPA_MOTION_SAFE_HEIGHT_UM       20000
#define RTPA_MOTION_SAFE_TILT_MIN_MDEG   0
#define RTPA_MOTION_SAFE_TILT_EPS_MDEG   5000
#define RTPA_MOTION_SAFE_PAN_LIMIT_MDEG  30000
#define RTPA_MOTION_GIMBAL_TOL_MDEG      500
#define RTPA_MOTION_TURNTABLE_TOL_MDEG   300
#define RTPA_MOTION_HEIGHT_TOL_UM        100
#define RTPA_MOTION_TURNTABLE_RPM        500U
#define RTPA_MOTION_MOVE_TIMEOUT_MS      30000U
#define RTPA_MOTION_CAPTURE_TIMEOUT_DEFAULT_MS 120000U
#define RTPA_MOTION_STABLE_SETTLE_MS     700U

struct rtpa_motion_pose
{
    rt_int32_t turntable_mdeg;
    rt_int32_t height_um;
    rt_int32_t pan_mdeg;
    rt_int32_t tilt_mdeg;
    rt_int32_t target_turntable_mdeg;
    rt_int32_t target_height_um;
    rt_int32_t target_pan_mdeg;
    rt_int32_t target_tilt_mdeg;
    rt_uint32_t moving_flags;
    rt_uint32_t fault_flags;
    rt_bool_t height_homing;
    rt_bool_t turntable_position_valid;
    rt_uint32_t turntable_position_source;
    rt_tick_t turntable_position_sample_tick;
    rt_uint32_t turntable_position_generation;
};

static const rt_int32_t g_rtpa_motion_scan4_angles_mdeg[4] =
{
    0,
    90000,
    180000,
    270000,
};

static rt_uint32_t g_rtpa_motion_last_seq;
static rt_bool_t g_rtpa_motion_estop_latched = RT_FALSE;
static rt_uint32_t g_rtpa_motion_task_type = RTPA_LINKAGE_TASK_NONE;
static rt_uint32_t g_rtpa_motion_task_state = RTPA_LINKAGE_STATE_IDLE;
static rt_uint32_t g_rtpa_motion_capture_index;
static rt_uint32_t g_rtpa_motion_capture_ready_seq;
static rt_uint32_t g_rtpa_motion_capture_done_seq;
static rt_uint32_t g_rtpa_motion_capture_timeout_ms =
    RTPA_MOTION_CAPTURE_TIMEOUT_DEFAULT_MS;
static rt_uint32_t g_rtpa_motion_last_result;
static rt_uint32_t g_rtpa_motion_last_error;
static rt_uint32_t g_rtpa_motion_block_reason = RTPA_LINKAGE_SAFETY_OK;
static rt_bool_t g_rtpa_motion_abort_requested;
static rt_tick_t g_rtpa_motion_started_tick;
static rt_tick_t g_rtpa_motion_deadline_tick;
static rt_tick_t g_rtpa_motion_stable_since_tick;
static rt_tick_t g_rtpa_motion_turntable_command_tick;
static rt_uint32_t g_rtpa_motion_turntable_position_generation;
static rt_thread_t g_rtpa_motion_internal_thread;
static rt_uint32_t g_rtpa_motion_internal_depth;

static rt_bool_t rtpa_motion_tick_reached(rt_tick_t now, rt_tick_t target)
{
    return ((rt_int32_t)(now - target) >= 0) ? RT_TRUE : RT_FALSE;
}

static rt_int32_t rtpa_motion_abs32(rt_int32_t value)
{
    return (value < 0) ? -value : value;
}

static void rtpa_motion_arm_turntable_evidence(void)
{
    struct rtpa_stepper_position_evidence evidence;

    rt_memset(&evidence, 0, sizeof(evidence));
    if (rtpa_stepper_get_position_evidence(
            RTPA_STEPPER_MOTOR_TURNTABLE,
            &evidence) == RT_EOK)
    {
        g_rtpa_motion_turntable_position_generation = evidence.generation;
    }
    else
    {
        g_rtpa_motion_turntable_position_generation = 0U;
    }
    g_rtpa_motion_turntable_command_tick = rt_tick_get();
}

static rt_bool_t rtpa_motion_turntable_evidence_fresh(
    const struct rtpa_motion_pose *pose)
{
    if ((pose == RT_NULL) || !pose->turntable_position_valid ||
        (pose->turntable_position_source !=
         RTPA_STEPPER_POSITION_SOURCE_HARDWARE_0X31) ||
        (pose->turntable_position_generation ==
         g_rtpa_motion_turntable_position_generation))
    {
        return RT_FALSE;
    }

    return rtpa_motion_tick_reached(
        pose->turntable_position_sample_tick,
        g_rtpa_motion_turntable_command_tick);
}

static rt_tick_t rtpa_motion_ms_from_now(rt_uint32_t ms)
{
    return rt_tick_get() + rt_tick_from_millisecond((rt_int32_t)ms);
}

static rt_int32_t rtpa_motion_target_turntable_mdeg(const struct rtpa_motion_pose *pose)
{
    if ((g_rtpa_motion_task_type == RTPA_LINKAGE_TASK_SCAN4) &&
        (g_rtpa_motion_capture_index < 4U))
    {
        return g_rtpa_motion_scan4_angles_mdeg[g_rtpa_motion_capture_index];
    }

    return pose->target_turntable_mdeg;
}

static rt_bool_t rtpa_motion_state_busy(rt_uint32_t state)
{
    switch (state)
    {
    case RTPA_LINKAGE_STATE_PRECHECK:
    case RTPA_LINKAGE_STATE_SAFETY_CORRECT:
    case RTPA_LINKAGE_STATE_MOVE_TO_POSE:
    case RTPA_LINKAGE_STATE_WAIT_STABLE:
    case RTPA_LINKAGE_STATE_CAPTURE_READY:
    case RTPA_LINKAGE_STATE_WAIT_CAPTURE_DONE:
    case RTPA_LINKAGE_STATE_NEXT_STEP:
        return RT_TRUE;
    default:
        return RT_FALSE;
    }
}

static rt_bool_t rtpa_motion_task_correction_active(void)
{
    return ((g_rtpa_motion_task_type != RTPA_LINKAGE_TASK_NONE) &&
            rtpa_motion_state_busy(g_rtpa_motion_task_state)) ? RT_TRUE : RT_FALSE;
}

rt_bool_t rtpa_motion_external_motion_allowed(void)
{
    rt_base_t level;
    rt_bool_t allowed;

    level = rt_hw_interrupt_disable();
    allowed = !g_rtpa_motion_estop_latched &&
              (!rtpa_motion_state_busy(g_rtpa_motion_task_state) ||
               ((g_rtpa_motion_internal_depth != 0U) &&
                (g_rtpa_motion_internal_thread == rt_thread_self())));
    rt_hw_interrupt_enable(level);
    return allowed;
}

void rtpa_motion_internal_action_begin(void)
{
    rt_base_t level = rt_hw_interrupt_disable();
    rt_thread_t self = rt_thread_self();

    if ((g_rtpa_motion_internal_depth == 0U) ||
        (g_rtpa_motion_internal_thread == self))
    {
        g_rtpa_motion_internal_thread = self;
        g_rtpa_motion_internal_depth++;
    }
    rt_hw_interrupt_enable(level);
}

void rtpa_motion_internal_action_end(void)
{
    rt_base_t level = rt_hw_interrupt_disable();

    if ((g_rtpa_motion_internal_depth != 0U) &&
        (g_rtpa_motion_internal_thread == rt_thread_self()))
    {
        g_rtpa_motion_internal_depth--;
        if (g_rtpa_motion_internal_depth == 0U)
        {
            g_rtpa_motion_internal_thread = RT_NULL;
        }
    }
    rt_hw_interrupt_enable(level);
}

static rt_bool_t rtpa_motion_pose_within_target(const struct rtpa_motion_pose *pose,
                                                rt_int32_t turntable_target_mdeg)
{
    if (rtpa_motion_abs32(pose->turntable_mdeg - turntable_target_mdeg) >
        RTPA_MOTION_TURNTABLE_TOL_MDEG)
    {
        return RT_FALSE;
    }

    if (rtpa_motion_abs32(pose->height_um - pose->target_height_um) >
        RTPA_MOTION_HEIGHT_TOL_UM)
    {
        return RT_FALSE;
    }

    if (rtpa_motion_abs32(pose->pan_mdeg - pose->target_pan_mdeg) >
        RTPA_MOTION_GIMBAL_TOL_MDEG)
    {
        return RT_FALSE;
    }

    if (rtpa_motion_abs32(pose->tilt_mdeg - pose->target_tilt_mdeg) >
        RTPA_MOTION_GIMBAL_TOL_MDEG)
    {
        return RT_FALSE;
    }

    return RT_TRUE;
}

static void rtpa_motion_read_pose(struct rtpa_motion_pose *pose)
{
    struct rtpa_stepper_block *stepper = rtpa_stepper_block();
    struct rtpa_gimbal_block *gimbal = rtpa_gimbal_block();
    const struct rtpa_stepper_motor_status *turntable;
    const struct rtpa_stepper_motor_status *height;
    const struct rtpa_gimbal_axis_status *pan;
    const struct rtpa_gimbal_axis_status *tilt;
    struct rtpa_stepper_position_evidence turntable_evidence;

    rt_memset(pose, 0, sizeof(*pose));
    rt_memset(&turntable_evidence, 0, sizeof(turntable_evidence));
    if ((stepper != RT_NULL) && (stepper->magic == RTPA_STEPPER_MAGIC))
    {
        turntable = &stepper->motors[RTPA_STEPPER_MOTOR_TURNTABLE];
        height = &stepper->motors[RTPA_STEPPER_MOTOR_LINEAR];
        if (rtpa_stepper_get_position_evidence(
                RTPA_STEPPER_MOTOR_TURNTABLE,
                &turntable_evidence) == RT_EOK)
        {
            pose->turntable_position_valid = turntable_evidence.valid;
            pose->turntable_position_source = turntable_evidence.source;
            pose->turntable_position_sample_tick = turntable_evidence.sample_tick;
            pose->turntable_position_generation = turntable_evidence.generation;
            pose->turntable_mdeg = rtpa_mks_turntable_counts_to_mdeg(
                turntable_evidence.position_counts);
        }
        else
        {
            pose->turntable_mdeg = turntable->actual_mdeg;
        }
        pose->height_um = height->actual_linear_um;
        pose->target_turntable_mdeg =
            rtpa_mks_turntable_counts_to_mdeg(turntable->target_position_counts);
        pose->target_height_um =
            rtpa_mks_linear_counts_to_um(height->target_position_counts);
        pose->height_homing = height->homing ? RT_TRUE : RT_FALSE;
        if (turntable->is_moving)
        {
            pose->moving_flags |= RTPA_LINKAGE_MOVING_TURNTABLE;
        }
        if (height->is_moving)
        {
            pose->moving_flags |= RTPA_LINKAGE_MOVING_HEIGHT;
        }
        if (!turntable->is_moving &&
            ((turntable->last_error != 0U) || (turntable->last_result > RTPA_STEPPER_RESULT_BUSY)))
        {
            pose->fault_flags |= RTPA_LINKAGE_MOVING_TURNTABLE;
        }
        if (!height->is_moving &&
            ((height->last_error != 0U) || (height->last_result > RTPA_STEPPER_RESULT_BUSY)))
        {
            pose->fault_flags |= RTPA_LINKAGE_MOVING_HEIGHT;
        }
    }
    if ((gimbal != RT_NULL) && (gimbal->magic == RTPA_GIMBAL_MAGIC))
    {
        pan = &gimbal->axes[RTPA_GIMBAL_AXIS_PAN];
        tilt = &gimbal->axes[RTPA_GIMBAL_AXIS_TILT];
        pose->pan_mdeg = pan->actual_mdeg;
        pose->tilt_mdeg = tilt->actual_mdeg;
        pose->target_pan_mdeg = pan->target_mdeg;
        pose->target_tilt_mdeg = tilt->target_mdeg;
        if (pan->moving)
        {
            pose->moving_flags |= RTPA_LINKAGE_MOVING_PAN;
        }
        if (tilt->moving)
        {
            pose->moving_flags |= RTPA_LINKAGE_MOVING_TILT;
        }
        if (!pan->moving &&
            ((pan->last_error != 0U) || (pan->last_result > RTPA_GIMBAL_RESULT_BUSY)))
        {
            pose->fault_flags |= RTPA_LINKAGE_MOVING_PAN;
        }
        if (!tilt->moving &&
            ((tilt->last_error != 0U) || (tilt->last_result > RTPA_GIMBAL_RESULT_BUSY)))
        {
            pose->fault_flags |= RTPA_LINKAGE_MOVING_TILT;
        }
    }
}

static rt_uint32_t rtpa_motion_set_turntable_zero(void)
{
    struct rtpa_stepper_cmd cmd;
    rt_uint32_t result;

    rt_memset(&cmd, 0, sizeof(cmd));
    cmd.cmd = RTPA_STEPPER_CMD_SET_ZERO;
    cmd.motor = RTPA_STEPPER_MOTOR_TURNTABLE;
    cmd.timeout_ms = RTPA_MOTION_MOVE_TIMEOUT_MS;
    rtpa_motion_internal_action_begin();
    result = rtpa_stepper_exec_cmd(&cmd);
    rtpa_motion_internal_action_end();
    return result;
}

static rt_uint32_t rtpa_motion_move_turntable_abs(rt_int32_t target_mdeg)
{
    struct rtpa_stepper_cmd cmd;
    rt_uint32_t result;

    rt_memset(&cmd, 0, sizeof(cmd));
    cmd.cmd = RTPA_STEPPER_CMD_MOVE_ABS;
    cmd.motor = RTPA_STEPPER_MOTOR_TURNTABLE;
    cmd.degrees_mdeg = target_mdeg;
    cmd.speed_rpm = RTPA_MOTION_TURNTABLE_RPM;
    cmd.timeout_ms = RTPA_MOTION_MOVE_TIMEOUT_MS;
    rtpa_motion_internal_action_begin();
    result = rtpa_stepper_exec_cmd(&cmd);
    rtpa_motion_internal_action_end();
    return result;
}

static int rtpa_motion_set_gimbal_target(rt_uint32_t axis,
                                         rt_int32_t target_mdeg)
{
    int result;

    rtpa_motion_internal_action_begin();
    result = rtpa_gimbal_set_target(axis, target_mdeg, RT_FALSE);
    rtpa_motion_internal_action_end();
    return result;
}

static void rtpa_motion_stop_all(void)
{
    struct rtpa_gimbal_cmd cmd;

    (void)rtpa_stepper_stop(RTPA_STEPPER_MOTOR_ALL);
    rt_memset(&cmd, 0, sizeof(cmd));
    cmd.cmd = RTPA_GIMBAL_CMD_STOP;
    cmd.axis = RTPA_GIMBAL_AXIS_PAN;
    (void)rtpa_gimbal_exec_cmd(&cmd);
    cmd.axis = RTPA_GIMBAL_AXIS_TILT;
    (void)rtpa_gimbal_exec_cmd(&cmd);
}

static rt_uint32_t rtpa_motion_low_height_safety_correct(const struct rtpa_motion_pose *pose,
                                                         rt_bool_t allow_correction)
{
    rt_bool_t height_moving_up_out =
        (((pose->moving_flags & RTPA_LINKAGE_MOVING_HEIGHT) != 0U) &&
         (pose->target_height_um > pose->height_um));

    if (pose->height_um > RTPA_MOTION_SAFE_HEIGHT_UM)
    {
        return RTPA_LINKAGE_SAFETY_OK;
    }

    if ((pose->fault_flags & (RTPA_LINKAGE_MOVING_PAN |
                              RTPA_LINKAGE_MOVING_TILT)) != 0U)
    {
        return RTPA_LINKAGE_SAFETY_AXIS_FAULT;
    }

    if ((pose->tilt_mdeg < RTPA_MOTION_SAFE_TILT_MIN_MDEG) ||
        (pose->target_tilt_mdeg < RTPA_MOTION_SAFE_TILT_MIN_MDEG))
    {
        if (((pose->moving_flags & RTPA_LINKAGE_MOVING_HEIGHT) != 0U) &&
            !height_moving_up_out)
        {
            (void)rtpa_stepper_stop(RTPA_STEPPER_MOTOR_LINEAR);
        }
        if (allow_correction &&
            ((pose->moving_flags & RTPA_LINKAGE_MOVING_TILT) == 0U))
        {
            (void)rtpa_motion_set_gimbal_target(RTPA_GIMBAL_AXIS_TILT,
                                                RTPA_MOTION_SAFE_TILT_MIN_MDEG);
        }
        return RTPA_LINKAGE_SAFETY_LOW_HEIGHT_TILT_NEG;
    }

    if (((pose->tilt_mdeg <= RTPA_MOTION_SAFE_TILT_EPS_MDEG) ||
         (pose->target_tilt_mdeg <= RTPA_MOTION_SAFE_TILT_EPS_MDEG)) &&
        ((rtpa_motion_abs32(pose->pan_mdeg) > RTPA_MOTION_SAFE_PAN_LIMIT_MDEG) ||
         (rtpa_motion_abs32(pose->target_pan_mdeg) > RTPA_MOTION_SAFE_PAN_LIMIT_MDEG)))
    {
        rt_int32_t target = (pose->pan_mdeg < 0) ?
                            -RTPA_MOTION_SAFE_PAN_LIMIT_MDEG :
                            RTPA_MOTION_SAFE_PAN_LIMIT_MDEG;
        if (((pose->moving_flags & RTPA_LINKAGE_MOVING_HEIGHT) != 0U) &&
            !height_moving_up_out)
        {
            (void)rtpa_stepper_stop(RTPA_STEPPER_MOTOR_LINEAR);
        }
        if (allow_correction &&
            ((pose->moving_flags & RTPA_LINKAGE_MOVING_PAN) == 0U))
        {
            (void)rtpa_motion_set_gimbal_target(RTPA_GIMBAL_AXIS_PAN, target);
        }
        return RTPA_LINKAGE_SAFETY_LOW_HEIGHT_PAN_LIMIT;
    }

    return RTPA_LINKAGE_SAFETY_OK;
}

static void rtpa_motion_fault(rt_uint32_t error)
{
    rtpa_motion_stop_all();
    g_rtpa_motion_last_result = error;
    g_rtpa_motion_last_error = error;
    g_rtpa_motion_task_state = RTPA_LINKAGE_STATE_FAULT;
    g_rtpa_motion_task_type = RTPA_LINKAGE_TASK_NONE;
    g_rtpa_motion_deadline_tick = 0;
}

static void rtpa_motion_start_scan4(rt_uint32_t capture_timeout_ms)
{
    g_rtpa_motion_task_type = RTPA_LINKAGE_TASK_SCAN4;
    g_rtpa_motion_task_state = RTPA_LINKAGE_STATE_PRECHECK;
    g_rtpa_motion_capture_index = 0U;
    g_rtpa_motion_capture_ready_seq = 0U;
    g_rtpa_motion_capture_done_seq = 0U;
    g_rtpa_motion_capture_timeout_ms =
        (capture_timeout_ms != 0U) ? capture_timeout_ms :
        RTPA_MOTION_CAPTURE_TIMEOUT_DEFAULT_MS;
    g_rtpa_motion_last_result = RTPA_LINKAGE_RESULT_OK;
    g_rtpa_motion_last_error = 0U;
    g_rtpa_motion_block_reason = RTPA_LINKAGE_SAFETY_OK;
    g_rtpa_motion_abort_requested = RT_FALSE;
    g_rtpa_motion_started_tick = rt_tick_get();
    g_rtpa_motion_deadline_tick = 0;
    g_rtpa_motion_stable_since_tick = 0;
    g_rtpa_motion_turntable_command_tick = 0;
    g_rtpa_motion_turntable_position_generation = 0U;
    g_rtpa_motion_internal_thread = RT_NULL;
    g_rtpa_motion_internal_depth = 0U;
}

static rt_uint32_t rtpa_motion_process_cmd(struct rtpa_linkage_cmd *cmd)
{
    switch (cmd->cmd)
    {
    case RTPA_LINKAGE_CMD_START_SCAN4:
        if (rtpa_motion_state_busy(g_rtpa_motion_task_state))
        {
            return RTPA_LINKAGE_RESULT_BUSY;
        }
        rtpa_motion_start_scan4(cmd->timeout_ms);
        return RTPA_LINKAGE_RESULT_OK;
    case RTPA_LINKAGE_CMD_ABORT:
        g_rtpa_motion_abort_requested = RT_TRUE;
        rtpa_motion_stop_all();
        g_rtpa_motion_task_state = RTPA_LINKAGE_STATE_ABORTED;
        g_rtpa_motion_task_type = RTPA_LINKAGE_TASK_NONE;
        g_rtpa_motion_last_result = RTPA_LINKAGE_RESULT_ABORTED;
        g_rtpa_motion_last_error = RTPA_LINKAGE_RESULT_ABORTED;
        return RTPA_LINKAGE_RESULT_OK;
    case RTPA_LINKAGE_CMD_CAPTURE_DONE:
        if (g_rtpa_motion_task_state != RTPA_LINKAGE_STATE_WAIT_CAPTURE_DONE)
        {
            return RTPA_LINKAGE_RESULT_BAD_PARAM;
        }
        if (cmd->capture_done_seq == 0U)
        {
            return RTPA_LINKAGE_RESULT_BAD_PARAM;
        }
        if (cmd->capture_done_seq != g_rtpa_motion_capture_ready_seq)
        {
            return RTPA_LINKAGE_RESULT_BAD_PARAM;
        }
        g_rtpa_motion_capture_done_seq = cmd->capture_done_seq;
        return RTPA_LINKAGE_RESULT_OK;
    default:
        return RTPA_LINKAGE_RESULT_BAD_CMD;
    }
}

static void rtpa_motion_ack_cmd(struct rtpa_linkage_block *block,
                                rt_uint32_t seq,
                                rt_uint32_t result)
{
    block->cmd.result = result;
    block->cmd.ack = seq;
    block->last_seq = seq;
    block->last_ack = seq;
    block->last_result = result;
    block->last_error = (result == RTPA_LINKAGE_RESULT_OK) ? 0U : result;
    g_rtpa_motion_last_result = result;
    g_rtpa_motion_last_error = (result == RTPA_LINKAGE_RESULT_OK) ? 0U : result;
}

static void rtpa_motion_step_scan4(const struct rtpa_motion_pose *pose)
{
    rt_tick_t now = rt_tick_get();
    rt_uint32_t result;

    if (g_rtpa_motion_abort_requested)
    {
        g_rtpa_motion_task_state = RTPA_LINKAGE_STATE_ABORTED;
        g_rtpa_motion_task_type = RTPA_LINKAGE_TASK_NONE;
        return;
    }

    if (g_rtpa_motion_block_reason == RTPA_LINKAGE_SAFETY_AXIS_FAULT)
    {
        rtpa_motion_fault(RTPA_LINKAGE_RESULT_HW_ERROR);
        return;
    }
    if (g_rtpa_motion_block_reason != RTPA_LINKAGE_SAFETY_OK)
    {
        g_rtpa_motion_task_state = RTPA_LINKAGE_STATE_SAFETY_CORRECT;
        return;
    }

    switch (g_rtpa_motion_task_state)
    {
    case RTPA_LINKAGE_STATE_PRECHECK:
        rtpa_motion_arm_turntable_evidence();
        result = rtpa_motion_set_turntable_zero();
        if (result != RTPA_STEPPER_RESULT_OK)
        {
            rtpa_motion_fault(RTPA_LINKAGE_RESULT_HW_ERROR);
            return;
        }
        g_rtpa_motion_task_state = RTPA_LINKAGE_STATE_MOVE_TO_POSE;
        break;
    case RTPA_LINKAGE_STATE_SAFETY_CORRECT:
        g_rtpa_motion_task_state = RTPA_LINKAGE_STATE_MOVE_TO_POSE;
        break;
    case RTPA_LINKAGE_STATE_MOVE_TO_POSE:
        if ((g_rtpa_motion_capture_index == 0U) &&
            (rtpa_motion_abs32(pose->turntable_mdeg) <= 1000))
        {
            g_rtpa_motion_stable_since_tick = 0;
            g_rtpa_motion_deadline_tick = rtpa_motion_ms_from_now(RTPA_MOTION_MOVE_TIMEOUT_MS);
            g_rtpa_motion_task_state = RTPA_LINKAGE_STATE_WAIT_STABLE;
            break;
        }
        rtpa_motion_arm_turntable_evidence();
        result = rtpa_motion_move_turntable_abs(
            g_rtpa_motion_scan4_angles_mdeg[g_rtpa_motion_capture_index]);
        if (result != RTPA_STEPPER_RESULT_OK)
        {
            rtpa_motion_fault(RTPA_LINKAGE_RESULT_HW_ERROR);
            return;
        }
        g_rtpa_motion_stable_since_tick = 0;
        g_rtpa_motion_deadline_tick = rtpa_motion_ms_from_now(RTPA_MOTION_MOVE_TIMEOUT_MS);
        g_rtpa_motion_task_state = RTPA_LINKAGE_STATE_WAIT_STABLE;
        break;
    case RTPA_LINKAGE_STATE_WAIT_STABLE:
        if ((pose->fault_flags & (RTPA_LINKAGE_MOVING_TURNTABLE |
                                  RTPA_LINKAGE_MOVING_HEIGHT |
                                  RTPA_LINKAGE_MOVING_PAN |
                                  RTPA_LINKAGE_MOVING_TILT)) != 0U)
        {
            rtpa_motion_fault(RTPA_LINKAGE_RESULT_HW_ERROR);
            return;
        }
        if (((pose->moving_flags & (RTPA_LINKAGE_MOVING_TURNTABLE |
                                    RTPA_LINKAGE_MOVING_HEIGHT |
                                    RTPA_LINKAGE_MOVING_PAN |
                                    RTPA_LINKAGE_MOVING_TILT)) == 0U) &&
            rtpa_motion_turntable_evidence_fresh(pose) &&
            rtpa_motion_pose_within_target(
                pose, rtpa_motion_target_turntable_mdeg(pose)))
        {
            if (g_rtpa_motion_stable_since_tick == 0)
            {
                g_rtpa_motion_stable_since_tick = now;
            }
            if (rtpa_motion_tick_reached(now,
                    g_rtpa_motion_stable_since_tick +
                    rt_tick_from_millisecond((rt_int32_t)RTPA_MOTION_STABLE_SETTLE_MS)))
            {
                g_rtpa_motion_task_state = RTPA_LINKAGE_STATE_CAPTURE_READY;
                break;
            }
        }
        else
        {
            g_rtpa_motion_stable_since_tick = 0;
        }
        if ((g_rtpa_motion_deadline_tick != 0) &&
            rtpa_motion_tick_reached(now, g_rtpa_motion_deadline_tick))
        {
            rtpa_motion_fault(RTPA_LINKAGE_RESULT_TIMEOUT);
        }
        break;
    case RTPA_LINKAGE_STATE_CAPTURE_READY:
        if ((pose->moving_flags != 0U) ||
            (pose->fault_flags != 0U) ||
            !rtpa_motion_turntable_evidence_fresh(pose) ||
            !rtpa_motion_pose_within_target(
                pose, rtpa_motion_target_turntable_mdeg(pose)))
        {
            g_rtpa_motion_stable_since_tick = 0;
            g_rtpa_motion_task_state = RTPA_LINKAGE_STATE_WAIT_STABLE;
            break;
        }
        g_rtpa_motion_capture_ready_seq++;
        if (g_rtpa_motion_capture_ready_seq == 0U)
        {
            g_rtpa_motion_capture_ready_seq = 1U;
        }
        g_rtpa_motion_deadline_tick =
            rtpa_motion_ms_from_now(g_rtpa_motion_capture_timeout_ms);
        g_rtpa_motion_task_state = RTPA_LINKAGE_STATE_WAIT_CAPTURE_DONE;
        break;
    case RTPA_LINKAGE_STATE_WAIT_CAPTURE_DONE:
        if (pose->fault_flags != 0U)
        {
            rtpa_motion_fault(RTPA_LINKAGE_RESULT_HW_ERROR);
        }
        else if (g_rtpa_motion_capture_done_seq == g_rtpa_motion_capture_ready_seq)
        {
            g_rtpa_motion_task_state = RTPA_LINKAGE_STATE_NEXT_STEP;
        }
        else if ((g_rtpa_motion_deadline_tick != 0) &&
                 rtpa_motion_tick_reached(now, g_rtpa_motion_deadline_tick))
        {
            rtpa_motion_fault(RTPA_LINKAGE_RESULT_TIMEOUT);
        }
        break;
    case RTPA_LINKAGE_STATE_NEXT_STEP:
        g_rtpa_motion_capture_index++;
        if (g_rtpa_motion_capture_index >= 4U)
        {
            g_rtpa_motion_task_state = RTPA_LINKAGE_STATE_DONE;
            g_rtpa_motion_task_type = RTPA_LINKAGE_TASK_NONE;
        }
        else
        {
            g_rtpa_motion_task_state = RTPA_LINKAGE_STATE_MOVE_TO_POSE;
        }
        break;
    default:
        break;
    }
}

static void rtpa_motion_publish(struct rtpa_linkage_block *block,
                                const struct rtpa_motion_pose *pose)
{
    struct rtpa_linkage_status *status = &block->status;
    rt_int32_t target_turntable_mdeg = rtpa_motion_target_turntable_mdeg(pose);
    rt_uint32_t flags = 0U;
    rt_uint32_t update_seq = status->update_seq;

    if ((update_seq & 1U) != 0U)
    {
        update_seq++;
    }
    update_seq++;
    if (update_seq == 0U)
    {
        update_seq = 1U;
    }
    status->update_seq = update_seq;
    rtpa_shm_barrier();

    if (rtpa_motion_state_busy(g_rtpa_motion_task_state))
    {
        flags |= RTPA_LINKAGE_FLAG_BUSY;
    }
    if ((g_rtpa_motion_task_state == RTPA_LINKAGE_STATE_WAIT_CAPTURE_DONE) &&
        rtpa_motion_turntable_evidence_fresh(pose) &&
        (g_rtpa_motion_capture_ready_seq != g_rtpa_motion_capture_done_seq))
    {
        flags |= RTPA_LINKAGE_FLAG_CAPTURE_READY;
    }
    if (g_rtpa_motion_abort_requested)
    {
        flags |= RTPA_LINKAGE_FLAG_ABORT_REQUESTED;
    }

    block->flags = flags;
    status->magic = RTPA_LINKAGE_MAGIC;
    status->version = RTPA_LINKAGE_VERSION;
    status->size = RTPA_LINKAGE_STATUS_SIZE;
    status->heartbeat = block->heartbeat;
    status->last_seq = block->last_seq;
    status->last_ack = block->last_ack;
    status->last_result = g_rtpa_motion_last_result;
    status->last_error = g_rtpa_motion_last_error;
    status->rt_boot_count = block->rt_boot_count;
    status->flags = flags;
    status->task_type = g_rtpa_motion_task_type;
    status->task_state = g_rtpa_motion_task_state;
    status->current_step = g_rtpa_motion_capture_index;
    status->capture_index = g_rtpa_motion_capture_index;
    status->capture_ready_seq = g_rtpa_motion_capture_ready_seq;
    status->capture_done_seq = g_rtpa_motion_capture_done_seq;
    status->safety_state = (g_rtpa_motion_block_reason == RTPA_LINKAGE_SAFETY_OK) ? 0U : 1U;
    status->block_reason = g_rtpa_motion_block_reason;
    status->updated_tick = rt_tick_get();
    status->started_tick = g_rtpa_motion_started_tick;
    status->deadline_tick = g_rtpa_motion_deadline_tick;
    status->stable_since_tick = g_rtpa_motion_stable_since_tick;
    status->target_turntable_mdeg = target_turntable_mdeg;
    status->target_height_um = pose->target_height_um;
    status->target_pan_mdeg = pose->target_pan_mdeg;
    status->target_tilt_mdeg = pose->target_tilt_mdeg;
    status->actual_turntable_mdeg = pose->turntable_mdeg;
    status->actual_height_um = pose->height_um;
    status->actual_pan_mdeg = pose->pan_mdeg;
    status->actual_tilt_mdeg = pose->tilt_mdeg;
    status->moving_flags = pose->moving_flags;
    status->fault_flags = pose->fault_flags;
    status->stable_flags =
        ((pose->moving_flags == 0U) &&
         rtpa_motion_turntable_evidence_fresh(pose) &&
         rtpa_motion_pose_within_target(pose, target_turntable_mdeg)) ? 1U : 0U;
    status->abort_requested = g_rtpa_motion_abort_requested ? 1U : 0U;
    rtpa_shm_barrier();
    status->update_seq = update_seq + 1U;
    rtpa_shm_barrier();
}

int rtpa_motion_init(void)
{
    struct rtpa_linkage_block *block = rtpa_linkage_block();

    g_rtpa_motion_last_seq = 0U;
    g_rtpa_motion_estop_latched = RT_FALSE;
    g_rtpa_motion_task_type = RTPA_LINKAGE_TASK_NONE;
    g_rtpa_motion_task_state = RTPA_LINKAGE_STATE_IDLE;
    g_rtpa_motion_capture_index = 0U;
    g_rtpa_motion_capture_ready_seq = 0U;
    g_rtpa_motion_capture_done_seq = 0U;
    g_rtpa_motion_capture_timeout_ms = RTPA_MOTION_CAPTURE_TIMEOUT_DEFAULT_MS;
    g_rtpa_motion_last_result = RTPA_LINKAGE_RESULT_OK;
    g_rtpa_motion_last_error = 0U;
    g_rtpa_motion_block_reason = RTPA_LINKAGE_SAFETY_OK;
    g_rtpa_motion_abort_requested = RT_FALSE;
    g_rtpa_motion_started_tick = 0;
    g_rtpa_motion_deadline_tick = 0;
    g_rtpa_motion_stable_since_tick = 0;
    g_rtpa_motion_turntable_command_tick = 0;
    g_rtpa_motion_turntable_position_generation = 0U;

    if ((block != RT_NULL) && (block->magic == RTPA_LINKAGE_MAGIC))
    {
        block->status.task_state = RTPA_LINKAGE_STATE_IDLE;
        block->status.task_type = RTPA_LINKAGE_TASK_NONE;
        block->status.update_seq = 0U;
        block->last_result = RTPA_LINKAGE_RESULT_OK;
        block->last_error = 0U;
    }
    return RT_EOK;
}

void rtpa_motion_poll(void)
{
    struct rtpa_linkage_block *block = rtpa_linkage_block();
    struct rtpa_motion_pose pose;
    struct rtpa_linkage_cmd cmd_snapshot;
    rt_uint32_t seq;
    rt_uint32_t result;
    rt_bool_t allow_correction;

    if ((block == RT_NULL) || (block->magic != RTPA_LINKAGE_MAGIC))
    {
        return;
    }

    if (rtpa_fsus_servo_estop_active())
    {
        if (!g_rtpa_motion_estop_latched)
        {
            g_rtpa_motion_estop_latched = RT_TRUE;
            rtpa_motion_stop_all();
        }
        g_rtpa_motion_abort_requested = RT_TRUE;
        g_rtpa_motion_task_type = RTPA_LINKAGE_TASK_NONE;
        g_rtpa_motion_task_state = RTPA_LINKAGE_STATE_ABORTED;
        g_rtpa_motion_last_result = RTPA_LINKAGE_RESULT_ABORTED;
        g_rtpa_motion_last_error = RTPA_LINKAGE_RESULT_ABORTED;
        g_rtpa_motion_block_reason = RTPA_LINKAGE_SAFETY_AXIS_FAULT;
        rtpa_motion_read_pose(&pose);
        rtpa_motion_publish(block, &pose);
        return;
    }
    g_rtpa_motion_estop_latched = RT_FALSE;

    block->heartbeat++;
    seq = block->cmd.seq;
    if ((seq != 0U) && (seq != g_rtpa_motion_last_seq) && (seq != block->cmd.ack))
    {
        rtpa_shm_barrier();
        cmd_snapshot = block->cmd;
        rtpa_shm_barrier();
        g_rtpa_motion_last_seq = seq;
        result = rtpa_motion_process_cmd(&cmd_snapshot);
        rtpa_motion_ack_cmd(block, seq, result);
    }

    rtpa_motion_read_pose(&pose);
    allow_correction = rtpa_motion_task_correction_active();
    g_rtpa_motion_block_reason =
        rtpa_motion_low_height_safety_correct(&pose, allow_correction);

    if (g_rtpa_motion_task_type == RTPA_LINKAGE_TASK_SCAN4)
    {
        rtpa_motion_step_scan4(&pose);
    }

    rtpa_motion_publish(block, &pose);
}

void rtpa_motion_dump(void)
{
    struct rtpa_linkage_block *block = rtpa_linkage_block();

    if ((block == RT_NULL) || (block->magic != RTPA_LINKAGE_MAGIC))
    {
        rt_kprintf("rtpa_linkage: unavailable\n");
        return;
    }

    rt_kprintf("rtpa_linkage: state=%u task=%u step=%u ready=%u done=%u flags=0x%x reason=%u\n",
               block->status.task_state,
               block->status.task_type,
               block->status.current_step,
               block->status.capture_ready_seq,
               block->status.capture_done_seq,
               block->status.flags,
               block->status.block_reason);
    rt_kprintf("rtpa_linkage: actual turn=%d height=%d pan=%d tilt=%d moving=0x%x fault=0x%x\n",
               block->status.actual_turntable_mdeg,
               block->status.actual_height_um,
               block->status.actual_pan_mdeg,
               block->status.actual_tilt_mdeg,
               block->status.moving_flags,
               block->status.fault_flags);
}

#ifdef RT_USING_FINSH
static int rtpa_linkage_status_cmd(int argc, char **argv)
{
    RT_UNUSED(argc);
    RT_UNUSED(argv);
    rtpa_motion_dump();
    return 0;
}
MSH_CMD_EXPORT_ALIAS(rtpa_linkage_status_cmd, rtpa_linkage_status, show RTPA linkage status);

static int rtpa_linkage_scan4_cmd(int argc, char **argv)
{
    struct rtpa_linkage_block *block = rtpa_linkage_block();
    rt_uint32_t seq;

    RT_UNUSED(argc);
    RT_UNUSED(argv);
    if ((block == RT_NULL) || (block->magic != RTPA_LINKAGE_MAGIC))
    {
        rt_kprintf("rtpa_linkage: unavailable\n");
        return -RT_ERROR;
    }
    seq = block->cmd.seq + 1U;
    if (seq == 0U)
    {
        seq = 1U;
    }
    block->cmd.cmd = RTPA_LINKAGE_CMD_START_SCAN4;
    block->cmd.task_type = RTPA_LINKAGE_TASK_SCAN4;
    block->cmd.timeout_ms = RTPA_MOTION_CAPTURE_TIMEOUT_DEFAULT_MS;
    block->cmd.result = 0xFFFFFFFFU;
    rtpa_shm_barrier();
    block->cmd.seq = seq;
    rtpa_shm_barrier();
    rt_kprintf("rtpa_linkage: scan4 requested seq=%u\n", seq);
    return 0;
}
MSH_CMD_EXPORT_ALIAS(rtpa_linkage_scan4_cmd, rtpa_linkage_scan4, start RTPA four-angle linkage scan);

static int rtpa_linkage_abort_cmd(int argc, char **argv)
{
    struct rtpa_linkage_block *block = rtpa_linkage_block();
    rt_uint32_t seq;

    RT_UNUSED(argc);
    RT_UNUSED(argv);
    if ((block == RT_NULL) || (block->magic != RTPA_LINKAGE_MAGIC))
    {
        rt_kprintf("rtpa_linkage: unavailable\n");
        return -RT_ERROR;
    }
    seq = block->cmd.seq + 1U;
    if (seq == 0U)
    {
        seq = 1U;
    }
    block->cmd.cmd = RTPA_LINKAGE_CMD_ABORT;
    block->cmd.result = 0xFFFFFFFFU;
    rtpa_shm_barrier();
    block->cmd.seq = seq;
    rtpa_shm_barrier();
    rt_kprintf("rtpa_linkage: abort requested seq=%u\n", seq);
    return 0;
}
MSH_CMD_EXPORT_ALIAS(rtpa_linkage_abort_cmd, rtpa_linkage_abort, abort RTPA linkage task);
#endif
