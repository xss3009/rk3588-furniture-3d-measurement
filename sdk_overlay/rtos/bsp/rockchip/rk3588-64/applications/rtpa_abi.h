/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * RK3588 RT-Thread AMP stepper shared-memory ABI.
 */

#ifndef __RTPA_ABI_H__
#define __RTPA_ABI_H__

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RTPA_SHM_MAGIC              (0x41505452U) /* RTPA */
#define RTPA_ABI_VERSION            (1U)
#define RTPA_ABI_ENDIAN_MARK        (0x12345678U)

#define RTPA_SHM_DEFAULT_BASE       (0x07800000U)
#define RTPA_SHM_DEFAULT_SIZE       (0x00400000U)
#define RTPA_SHM_HEADER_SIZE        (0x00001000U)

/* Keep the RK3568 RTPA legacy header offsets stable. */
#define RTPA_CAN_CMD_OFFSET         (0x0194U)
#define RTPA_CAN_CMD_AREA_SIZE      (256U)
#define RTPA_SYSTEM_STATS_OFFSET    (0x0A00U)
#define RTPA_SYSTEM_STATS_SIZE      (256U)
#define RTPA_SYSTEM_STATS_MAGIC     (0x53595352U) /* RSYS */
#define RTPA_SYSTEM_STATS_VERSION   (1U)
#define RTPA_SYSTEM_STATS_UNSUPPORTED (0xFFFFFFFFU)
#define RTPA_CAN_STATE_OFFSET       (0x0394U)
#define RTPA_CAN_STATE_SIZE         (256U)

#define RTPA_STEPPER_OFFSET         (0x0500U)
#define RTPA_STEPPER_SIZE           (0x0300U)
#define RTPA_STEPPER_MAGIC          (0x53545052U) /* STPR */
#define RTPA_STEPPER_VERSION        (1U)
#define RTPA_STEPPER_MOTOR_COUNT    (2U)
#define RTPA_STEPPER_CMD_SIZE       (128U)
#define RTPA_STEPPER_STATUS_SIZE    (112U)

#define RTPA_STEPPER_TRANSPORT_CAN  (1U)

#define RTPA_STEPPER_CMD_FLAG_USE_COUNTS (1U << 0)
#define RTPA_STEPPER_HOME_DIR_DEFAULT    (0xFFFFFFFFU)

#define RTPA_STEPPER_MOTOR_TURNTABLE (0U)
#define RTPA_STEPPER_MOTOR_LINEAR    (1U)
#define RTPA_STEPPER_MOTOR_ALL       (0xFFFFFFFFU)
#define RTPA_STEPPER_AXIS_TURNTABLE  RTPA_STEPPER_MOTOR_TURNTABLE
#define RTPA_STEPPER_AXIS_LINEAR     RTPA_STEPPER_MOTOR_LINEAR

#define RTPA_GIMBAL_OFFSET           (0x0800U)
#define RTPA_GIMBAL_SIZE             (0x0200U)
#define RTPA_GIMBAL_MAGIC            (0x4C424D47U) /* GMBL */
#define RTPA_GIMBAL_VERSION          (1U)
#define RTPA_GIMBAL_AXIS_COUNT       (2U)
#define RTPA_GIMBAL_CMD_SIZE         (96U)
#define RTPA_GIMBAL_STATUS_SIZE      (80U)

#define RTPA_GIMBAL_AXIS_PAN         (0U)
#define RTPA_GIMBAL_AXIS_TILT        (1U)
#define RTPA_GIMBAL_DEFAULT_PAN_ID   (1U)
#define RTPA_GIMBAL_DEFAULT_TILT_ID  (2U)

#define RTPA_GIMBAL_AXIS_FLAG_TARGET_PENDING (1U << 0)
#define RTPA_GIMBAL_AXIS_FLAG_FAULT          (1U << 1)
#define RTPA_GIMBAL_AXIS_FLAG_ESTOP          (1U << 2)

#define RTPA_MSH_OFFSET              (0x0B00U)
#define RTPA_MSH_SIZE                (0x0100U)
#define RTPA_MSH_OUTPUT_OFFSET       (0x00001000U)
#define RTPA_MSH_OUTPUT_SIZE         (0x00008000U)
#define RTPA_MSH_EXEC_OUTPUT_SIZE    (0x00004000U)
#define RTPA_MSH_CONSOLE_OFFSET      (RTPA_MSH_OUTPUT_OFFSET + RTPA_MSH_EXEC_OUTPUT_SIZE)
#define RTPA_MSH_CONSOLE_SIZE        (RTPA_MSH_OUTPUT_SIZE - RTPA_MSH_EXEC_OUTPUT_SIZE)
#define RTPA_MSH_MAGIC               (0x48534D52U) /* RMSH */
#define RTPA_MSH_VERSION             (1U)
#define RTPA_MSH_CMD_MAX             (80U)
#define RTPA_MSH_OUTPUT_MAX          (RTPA_MSH_EXEC_OUTPUT_SIZE)

#define RTPA_MSH_FLAG_TRUNCATED      (1U << 0)
#define RTPA_MSH_FLAG_TIMEOUT        (1U << 1)

#define RTPA_LINKAGE_OFFSET          (0x0C00U)
#define RTPA_LINKAGE_SIZE            (0x0400U)
#define RTPA_LINKAGE_MAGIC           (0x4B4E4C52U) /* RLNK */
#define RTPA_LINKAGE_VERSION         (1U)
#define RTPA_LINKAGE_CMD_SIZE        (96U)
#define RTPA_LINKAGE_STATUS_SIZE     (192U)

#define RTPA_LINKAGE_FLAG_BUSY       (1U << 0)
#define RTPA_LINKAGE_FLAG_CAPTURE_READY (1U << 1)
#define RTPA_LINKAGE_FLAG_ABORT_REQUESTED (1U << 2)

#define RTPA_LINKAGE_MOVING_TURNTABLE (1U << 0)
#define RTPA_LINKAGE_MOVING_HEIGHT    (1U << 1)
#define RTPA_LINKAGE_MOVING_PAN       (1U << 2)
#define RTPA_LINKAGE_MOVING_TILT      (1U << 3)

enum rtpa_stepper_cmd_id
{
    RTPA_STEPPER_CMD_IDLE = 0,
    RTPA_STEPPER_CMD_MOVE_REL = 1,
    RTPA_STEPPER_CMD_STOP = 2,
    RTPA_STEPPER_CMD_ENABLE = 3,
    RTPA_STEPPER_CMD_DISABLE = 4,
    RTPA_STEPPER_CMD_CLEAR_ERROR = 5,
    RTPA_STEPPER_CMD_MOVE_ABS = 6,
    RTPA_STEPPER_CMD_HOME = 7,
    RTPA_STEPPER_CMD_SET_ZERO = 8,
    RTPA_STEPPER_CMD_READ_POS = 9,
};

enum rtpa_stepper_result
{
    RTPA_STEPPER_RESULT_OK = 0,
    RTPA_STEPPER_RESULT_BUSY = 1,
    RTPA_STEPPER_RESULT_BAD_MOTOR = 2,
    RTPA_STEPPER_RESULT_BAD_CMD = 3,
    RTPA_STEPPER_RESULT_BAD_PARAM = 4,
    RTPA_STEPPER_RESULT_HW_ERROR = 5,
    RTPA_STEPPER_RESULT_HOME_ALIGNMENT_ERROR = 6,
};

enum rtpa_gimbal_cmd_id
{
    RTPA_GIMBAL_CMD_IDLE = 0,
    RTPA_GIMBAL_CMD_MOVE_ABS = 1,
    RTPA_GIMBAL_CMD_MOVE_REL = 2,
    RTPA_GIMBAL_CMD_STOP = 3,
    RTPA_GIMBAL_CMD_DAMPING = 4,
    RTPA_GIMBAL_CMD_WHEEL = 5,
    RTPA_GIMBAL_CMD_READ_ANGLE = 6,
    RTPA_GIMBAL_CMD_CLEAR_ERROR = 7,
    RTPA_GIMBAL_CMD_READ_PARAM = 8,
    RTPA_GIMBAL_CMD_WRITE_PARAM = 9,
    RTPA_GIMBAL_CMD_SET_ID = 10,
    RTPA_GIMBAL_CMD_SET_BAUD = 11,
};

enum rtpa_gimbal_result
{
    RTPA_GIMBAL_RESULT_OK = 0,
    RTPA_GIMBAL_RESULT_BUSY = 1,
    RTPA_GIMBAL_RESULT_BAD_AXIS = 2,
    RTPA_GIMBAL_RESULT_BAD_CMD = 3,
    RTPA_GIMBAL_RESULT_BAD_PARAM = 4,
    RTPA_GIMBAL_RESULT_HW_ERROR = 5,
    RTPA_GIMBAL_RESULT_ESTOP = 6,
};

enum rtpa_msh_status
{
    RTPA_MSH_STATUS_IDLE = 0,
    RTPA_MSH_STATUS_PENDING = 1,
    RTPA_MSH_STATUS_BUSY = 2,
    RTPA_MSH_STATUS_DONE = 3,
    RTPA_MSH_STATUS_ERROR = 4,
};

enum rtpa_linkage_cmd_id
{
    RTPA_LINKAGE_CMD_IDLE = 0,
    RTPA_LINKAGE_CMD_START_SCAN4 = 1,
    RTPA_LINKAGE_CMD_ABORT = 2,
    RTPA_LINKAGE_CMD_CAPTURE_DONE = 3,
};

enum rtpa_linkage_result
{
    RTPA_LINKAGE_RESULT_OK = 0,
    RTPA_LINKAGE_RESULT_BUSY = 1,
    RTPA_LINKAGE_RESULT_BAD_CMD = 2,
    RTPA_LINKAGE_RESULT_BAD_PARAM = 3,
    RTPA_LINKAGE_RESULT_HW_ERROR = 4,
    RTPA_LINKAGE_RESULT_ABORTED = 5,
    RTPA_LINKAGE_RESULT_TIMEOUT = 6,
};

enum rtpa_linkage_task_type
{
    RTPA_LINKAGE_TASK_NONE = 0,
    RTPA_LINKAGE_TASK_SCAN4 = 1,
};

enum rtpa_linkage_task_state
{
    RTPA_LINKAGE_STATE_IDLE = 0,
    RTPA_LINKAGE_STATE_PRECHECK = 1,
    RTPA_LINKAGE_STATE_SAFETY_CORRECT = 2,
    RTPA_LINKAGE_STATE_MOVE_TO_POSE = 3,
    RTPA_LINKAGE_STATE_WAIT_STABLE = 4,
    RTPA_LINKAGE_STATE_CAPTURE_READY = 5,
    RTPA_LINKAGE_STATE_WAIT_CAPTURE_DONE = 6,
    RTPA_LINKAGE_STATE_NEXT_STEP = 7,
    RTPA_LINKAGE_STATE_DONE = 8,
    RTPA_LINKAGE_STATE_FAULT = 9,
    RTPA_LINKAGE_STATE_ABORTED = 10,
};

enum rtpa_linkage_safety_reason
{
    RTPA_LINKAGE_SAFETY_OK = 0,
    RTPA_LINKAGE_SAFETY_LOW_HEIGHT_TILT_NEG = 1,
    RTPA_LINKAGE_SAFETY_LOW_HEIGHT_PAN_LIMIT = 2,
    RTPA_LINKAGE_SAFETY_AXIS_FAULT = 3,
};

struct rtpa_shm_header
{
    uint32_t magic;
    uint16_t version;
    uint16_t header_size;
    uint32_t endian_mark;
    uint32_t shm_base;
    uint32_t shm_size;
    volatile uint32_t rt_state;
    volatile uint32_t rt_boot_count;
    volatile uint32_t rt_tick_hz;
    volatile uint32_t heartbeat;
    volatile uint32_t last_error;
    uint32_t reserved[21];
};

struct rtpa_system_stats
{
    uint32_t magic;
    uint32_t version;
    uint32_t size;
    volatile uint32_t update_seq;
    volatile uint32_t heartbeat;
    volatile uint32_t updated_tick;
    volatile uint32_t uptime_ms;
    volatile uint32_t tick_hz;
    volatile uint32_t boot_count;
    volatile uint32_t cpu_usage_permille;
    volatile uint32_t cpu_idle_permille;
    volatile uint32_t thread_count;
    volatile uint32_t active_thread_count;
    volatile uint32_t heap_total_bytes;
    volatile uint32_t heap_used_bytes;
    volatile uint32_t heap_free_bytes;
    volatile uint32_t heap_max_used_bytes;
    volatile uint32_t heap_usage_permille;
    volatile uint32_t worker_flags;
    volatile uint32_t last_error;
    volatile uint32_t reserved[44];
};

struct rtpa_stepper_cmd
{
    uint32_t magic;
    uint32_t version;
    uint32_t size;
    volatile uint32_t seq;
    volatile uint32_t ack;
    volatile uint32_t cmd;
    volatile uint32_t motor;
    volatile uint32_t flags;
    volatile int32_t degrees_mdeg;
    volatile uint32_t pulse_per_degree;
    volatile uint32_t frequency_hz;
    volatile uint32_t target_pulses;
    volatile uint32_t result;
    volatile int64_t position_counts;
    volatile int32_t linear_um;
    volatile uint32_t speed_rpm;
    volatile uint32_t accel;
    volatile uint32_t can_bitrate;
    volatile uint32_t home_current_ma;
    volatile int64_t home_offset_counts;
    volatile uint32_t timeout_ms;
    volatile uint32_t reserved[7];
};

struct rtpa_stepper_motor_status
{
    uint32_t magic;
    uint32_t version;
    uint32_t size;
    volatile uint32_t motor;
    volatile uint32_t is_moving;
    volatile uint32_t in_position;
    volatile uint32_t enabled;
    volatile int32_t direction;
    volatile uint32_t target_pulses;
    volatile uint32_t done_pulses;
    volatile uint32_t last_result;
    volatile uint32_t last_error;
    volatile uint32_t move_count;
    volatile uint32_t pulse_per_degree;
    volatile uint32_t frequency_hz;
    volatile uint32_t transport;
    volatile uint32_t node_id;
    volatile uint32_t can_bitrate;
    volatile uint32_t mks_status;
    volatile uint32_t zero_valid;
    volatile uint32_t homing;
    volatile uint32_t can_error_count;
    volatile int64_t actual_position_counts;
    volatile int64_t target_position_counts;
    volatile int32_t actual_mdeg;
    volatile int32_t actual_linear_um;
};

struct rtpa_stepper_block
{
    uint32_t magic;
    uint32_t version;
    uint32_t size;
    volatile uint32_t heartbeat;
    volatile uint32_t last_seq;
    volatile uint32_t last_ack;
    volatile uint32_t last_result;
    volatile uint32_t last_error;
    volatile uint32_t rt_boot_count;
    volatile uint32_t flags;
    volatile uint32_t reserved0[6];
    struct rtpa_stepper_cmd cmd;
    struct rtpa_stepper_motor_status motors[RTPA_STEPPER_MOTOR_COUNT];
    volatile uint32_t reserved1[88];
};

struct rtpa_gimbal_cmd
{
    uint32_t magic;
    uint32_t version;
    uint32_t size;
    volatile uint32_t seq;
    volatile uint32_t ack;
    volatile uint32_t cmd;
    volatile uint32_t axis;
    volatile uint32_t flags;
    volatile int32_t target_mdeg;
    volatile uint32_t interval_ms;
    volatile uint32_t velocity_dps;
    volatile uint32_t power_mw;
    volatile uint32_t param_id;
    volatile uint32_t param_len;
    volatile uint32_t param_value;
    volatile uint32_t baudrate;
    volatile uint32_t timeout_ms;
    volatile uint32_t result;
    volatile uint32_t reserved[6];
};

struct rtpa_gimbal_axis_status
{
    uint32_t magic;
    uint32_t version;
    uint32_t size;
    volatile uint32_t axis;
    volatile uint32_t servo_id;
    volatile uint32_t online;
    volatile uint32_t enabled;
    volatile uint32_t moving;
    volatile int32_t target_mdeg;
    volatile int32_t actual_mdeg;
    volatile uint32_t speed_dps;
    volatile uint32_t last_result;
    volatile uint32_t last_error;
    volatile uint32_t error_count;
    volatile uint32_t recover_count;
    volatile uint32_t voltage_mv;
    volatile uint32_t current_ma;
    volatile uint32_t flags;
    volatile uint32_t reserved[2];
};

struct rtpa_gimbal_block
{
    uint32_t magic;
    uint32_t version;
    uint32_t size;
    volatile uint32_t heartbeat;
    volatile uint32_t last_seq;
    volatile uint32_t last_ack;
    volatile uint32_t last_result;
    volatile uint32_t last_error;
    volatile uint32_t rt_boot_count;
    volatile uint32_t flags;
    volatile uint32_t reserved0[6];
    struct rtpa_gimbal_cmd cmd;
    struct rtpa_gimbal_axis_status axes[RTPA_GIMBAL_AXIS_COUNT];
    volatile uint32_t reserved1[48];
};

struct rtpa_msh_block
{
    uint32_t magic;
    uint32_t version;
    uint32_t size;
    uint32_t output_offset;
    uint32_t output_size;
    volatile uint32_t heartbeat;
    volatile uint32_t seq;
    volatile uint32_t ack;
    volatile uint32_t status;
    volatile int32_t result;
    volatile uint32_t flags;
    volatile uint32_t cmd_len;
    volatile uint32_t output_len;
    volatile uint32_t truncated;
    volatile uint32_t timeout_ms;
    volatile uint32_t started_tick;
    volatile uint32_t finished_tick;
    volatile uint32_t last_error;
    volatile uint8_t cmd[RTPA_MSH_CMD_MAX];
    volatile uint32_t console_offset;
    volatile uint32_t console_size;
    volatile uint32_t console_write;
    volatile uint32_t console_dropped;
    volatile uint32_t reserved[22];
};

struct rtpa_linkage_cmd
{
    uint32_t magic;
    uint32_t version;
    uint32_t size;
    volatile uint32_t seq;
    volatile uint32_t ack;
    volatile uint32_t cmd;
    volatile uint32_t task_type;
    volatile uint32_t flags;
    volatile uint32_t capture_done_seq;
    volatile uint32_t timeout_ms;
    volatile uint32_t result;
    volatile int32_t target_turntable_mdeg;
    volatile int32_t target_height_um;
    volatile int32_t target_pan_mdeg;
    volatile int32_t target_tilt_mdeg;
    volatile uint32_t reserved[9];
};

struct rtpa_linkage_status
{
    uint32_t magic;
    uint32_t version;
    uint32_t size;
    volatile uint32_t heartbeat;
    volatile uint32_t last_seq;
    volatile uint32_t last_ack;
    volatile uint32_t last_result;
    volatile uint32_t last_error;
    volatile uint32_t rt_boot_count;
    volatile uint32_t flags;
    volatile uint32_t task_type;
    volatile uint32_t task_state;
    volatile uint32_t current_step;
    volatile uint32_t capture_index;
    volatile uint32_t capture_ready_seq;
    volatile uint32_t capture_done_seq;
    volatile uint32_t safety_state;
    volatile uint32_t block_reason;
    volatile uint32_t updated_tick;
    volatile uint32_t started_tick;
    volatile uint32_t deadline_tick;
    volatile uint32_t stable_since_tick;
    volatile int32_t target_turntable_mdeg;
    volatile int32_t target_height_um;
    volatile int32_t target_pan_mdeg;
    volatile int32_t target_tilt_mdeg;
    volatile int32_t actual_turntable_mdeg;
    volatile int32_t actual_height_um;
    volatile int32_t actual_pan_mdeg;
    volatile int32_t actual_tilt_mdeg;
    volatile uint32_t moving_flags;
    volatile uint32_t fault_flags;
    volatile uint32_t stable_flags;
    volatile uint32_t abort_requested;
    volatile uint32_t update_seq;
    volatile uint32_t reserved[13];
};

struct rtpa_linkage_block
{
    uint32_t magic;
    uint32_t version;
    uint32_t size;
    volatile uint32_t heartbeat;
    volatile uint32_t last_seq;
    volatile uint32_t last_ack;
    volatile uint32_t last_result;
    volatile uint32_t last_error;
    volatile uint32_t rt_boot_count;
    volatile uint32_t flags;
    volatile uint32_t reserved0[6];
    struct rtpa_linkage_cmd cmd;
    struct rtpa_linkage_status status;
    volatile uint32_t reserved1[168];
};

#ifdef __cplusplus
}
#endif

#endif
