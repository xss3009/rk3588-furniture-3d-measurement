/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef __RTPA_MKS_SERVO_CAN_H__
#define __RTPA_MKS_SERVO_CAN_H__

#include <rtthread.h>
#include "rtpa_abi.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RTPA_MKS_CAN_DEVICE_NAME              "rk_can1"
#define RTPA_MKS_CAN_BITRATE_125K              125000U
#define RTPA_MKS_LOW_BITRATE                  250000U
#define RTPA_MKS_DEFAULT_BITRATE              500000U
#define RTPA_MKS_MAX_BITRATE                  1000000U
#define RTPA_MKS_DIAG_CMD_READ_POS            0x31U
#define RTPA_MKS_DIAG_CMD_READ_VERSION        0x40U
#define RTPA_MKS_DEFAULT_SPEED_RPM            500U
#define RTPA_MKS_MAX_HOME_CURRENT_MA          3000U
#define RTPA_MKS_ENCODER_COUNTS_PER_REV       16384U
#define RTPA_MKS_POSITION_ERROR_COUNTS_PER_REV 51200U
#define RTPA_MKS_PULSES_PER_REV               3200U
#define RTPA_MKS_TURNTABLE_PULSES_PER_MOTOR_REV 800U
#define RTPA_MKS_TURNTABLE_PULSES_PER_PLATFORM_DEGREE 200U
#define RTPA_MKS_TURNTABLE_COUNTS_PER_DEGREE  4096
#define RTPA_MKS_TURNTABLE_FEEDBACK_COUNTS_PER_DEGREE 4096
#define RTPA_MKS_LINEAR_PULSES_PER_MOTOR_REV  800U
#define RTPA_MKS_LINEAR_PULSES_PER_MM         80U
#define RTPA_MKS_LINEAR_UM_PER_REV            10000U
#define RTPA_MKS_TURNTABLE_NODE_ID            1U
#define RTPA_MKS_LINEAR_NODE_ID               2U
#define RTPA_MKS_WORK_MODE_SR_VFOC            5U
#define RTPA_MKS_HOME_EVENT_FAILED             (1U << 0)
#define RTPA_MKS_HOME_EVENT_STARTED            (1U << 1)
#define RTPA_MKS_HOME_EVENT_COMPLETED          (1U << 2)

#if ((RTPA_MKS_TURNTABLE_COUNTS_PER_DEGREE * RTPA_MKS_TURNTABLE_PULSES_PER_MOTOR_REV) != \
     (RTPA_MKS_ENCODER_COUNTS_PER_REV * RTPA_MKS_TURNTABLE_PULSES_PER_PLATFORM_DEGREE))
#error "Turntable encoder scale must preserve the installed 90:1 mechanical ratio"
#endif

#if ((RTPA_MKS_LINEAR_UM_PER_REV * RTPA_MKS_LINEAR_PULSES_PER_MM) != \
     (RTPA_MKS_LINEAR_PULSES_PER_MOTOR_REV * 1000U))
#error "Linear encoder scale must preserve 80 pulses/mm and 10 mm/rev"
#endif

struct rtpa_mks_motor_cfg
{
    rt_uint32_t node_id;
    rt_uint32_t can_bitrate;
    rt_uint32_t default_speed_rpm;
};

struct rtpa_mks_motor_feedback
{
    rt_int64_t actual_position_counts;
    rt_uint32_t mks_status;
    rt_uint32_t can_error_count;
};

struct rtpa_mks_diag_stats
{
    rt_uint32_t tx;
    rt_uint32_t rx;
    rt_uint32_t valid;
    rt_uint32_t mismatch;
};

struct rtpa_mks_home_evidence
{
    rt_uint8_t event_mask;
    rt_bool_t run_status_valid;
    rt_uint8_t run_status;
    rt_bool_t home_status_valid;
    rt_uint8_t single_status;
    rt_uint8_t limit_status;
};

int rtpa_mks_servo_can_init(rt_uint32_t bitrate);
rt_uint32_t rtpa_mks_servo_can_get_generation(void);
int rtpa_mks_servo_can_transaction_begin(void);
void rtpa_mks_servo_can_transaction_end(void);
int rtpa_mks_servo_can_reset(rt_uint32_t bitrate);
int rtpa_mks_servo_can_reboot(const struct rtpa_mks_motor_cfg *cfg);
void rtpa_mks_servo_can_set_log_enabled(rt_bool_t enabled);
int rtpa_mks_servo_can_set_work_mode(const struct rtpa_mks_motor_cfg *cfg, rt_uint32_t mode);
int rtpa_mks_servo_can_set_reply_mode(const struct rtpa_mks_motor_cfg *cfg,
                                      rt_bool_t reply_enabled,
                                      rt_bool_t active_report_enabled);
int rtpa_mks_servo_can_set_reply_mode_confirmed(
    const struct rtpa_mks_motor_cfg *cfg,
    rt_bool_t reply_enabled,
    rt_bool_t active_report_enabled,
    rt_uint32_t *ack_generation_out);
int rtpa_mks_servo_can_restore_home_reply_mode_once(
    const struct rtpa_mks_motor_cfg *cfg,
    rt_uint32_t *ack_generation_out);
int rtpa_mks_servo_can_disable_once(const struct rtpa_mks_motor_cfg *cfg);
int rtpa_mks_servo_can_enable_once(const struct rtpa_mks_motor_cfg *cfg);
int rtpa_mks_servo_can_enable(const struct rtpa_mks_motor_cfg *cfg, rt_bool_t enable);
int rtpa_mks_servo_can_stop_once(const struct rtpa_mks_motor_cfg *cfg);
int rtpa_mks_servo_can_stop(const struct rtpa_mks_motor_cfg *cfg);
int rtpa_mks_servo_can_read_stall_once(const struct rtpa_mks_motor_cfg *cfg,
                                        rt_uint8_t *status);
int rtpa_mks_servo_can_read_stall_status(const struct rtpa_mks_motor_cfg *cfg,
                                          rt_uint8_t *status);
int rtpa_mks_servo_can_read_stall_diagnostic(const struct rtpa_mks_motor_cfg *cfg,
                                              rt_uint8_t *status);
int rtpa_mks_servo_can_clear_stall_once(const struct rtpa_mks_motor_cfg *cfg);
int rtpa_mks_servo_can_clear_stall(const struct rtpa_mks_motor_cfg *cfg);
int rtpa_mks_servo_can_move(const struct rtpa_mks_motor_cfg *cfg,
                            rt_bool_t absolute,
                            rt_int64_t counts,
                            rt_uint32_t speed_rpm);
int rtpa_mks_servo_can_move_start(const struct rtpa_mks_motor_cfg *cfg,
                                  rt_bool_t absolute,
                                  rt_int64_t counts,
                                  rt_uint32_t speed_rpm,
                                  rt_uint8_t *status_out);
int rtpa_mks_servo_can_read_move_status(const struct rtpa_mks_motor_cfg *cfg,
                                        rt_bool_t absolute,
                                        rt_uint8_t *status_out,
                                        rt_uint32_t timeout_ms);
int rtpa_mks_servo_can_move_nowait(const struct rtpa_mks_motor_cfg *cfg,
                                   rt_bool_t absolute,
                                   rt_int64_t counts,
                                   rt_uint32_t speed_rpm);
int rtpa_mks_servo_can_move_pulse_rel_start(const struct rtpa_mks_motor_cfg *cfg,
                                            rt_int64_t pulses,
                                            rt_uint32_t speed_rpm,
                                            rt_uint8_t *status_out);
int rtpa_mks_servo_can_queue_sync_move(const struct rtpa_mks_motor_cfg *cfg,
                                       rt_bool_t absolute,
                                       rt_int64_t counts,
                                       rt_uint32_t speed_rpm);
int rtpa_mks_servo_can_set_sync_enabled(const struct rtpa_mks_motor_cfg *cfg,
                                        rt_bool_t enable);
int rtpa_mks_servo_can_sync_run(rt_uint32_t bitrate, rt_uint32_t repeat_count);
int rtpa_mks_servo_can_set_move_accel(rt_uint32_t accel);
rt_uint32_t rtpa_mks_servo_can_get_move_accel(void);
int rtpa_mks_servo_can_set_home_params(const struct rtpa_mks_motor_cfg *cfg,
                                       rt_uint32_t home_trig,
                                       rt_uint32_t home_dir,
                                       rt_uint32_t home_speed_rpm,
                                       rt_uint32_t end_limit,
                                       rt_uint32_t home_mode);
int rtpa_mks_servo_can_read_home_limit_once(const struct rtpa_mks_motor_cfg *cfg,
                                            rt_int32_t *return_counts,
                                            rt_uint32_t *current_ma,
                                            rt_uint32_t timeout_ms);
int rtpa_mks_servo_can_set_home_limit(const struct rtpa_mks_motor_cfg *cfg,
                                      rt_int64_t return_counts,
                                      rt_uint32_t current_ma);
int rtpa_mks_servo_can_set_home_limit_once(const struct rtpa_mks_motor_cfg *cfg,
                                           rt_int64_t return_counts,
                                           rt_uint32_t current_ma,
                                           rt_uint32_t timeout_ms,
                                           rt_uint8_t *status_out);
int rtpa_mks_servo_can_read_config(const struct rtpa_mks_motor_cfg *cfg,
                                   rt_uint8_t function_code,
                                   rt_uint8_t *param,
                                   rt_uint32_t param_capacity,
                                   rt_uint32_t *param_len);
int rtpa_mks_servo_can_discard_home_events(const struct rtpa_mks_motor_cfg *cfg);
int rtpa_mks_servo_can_take_home_event(const struct rtpa_mks_motor_cfg *cfg,
                                       rt_uint8_t *status_out);
int rtpa_mks_servo_can_probe_home_evidence_once(
    const struct rtpa_mks_motor_cfg *cfg,
    rt_uint32_t timeout_ms,
    struct rtpa_mks_home_evidence *evidence);
int rtpa_mks_servo_can_home_once(const struct rtpa_mks_motor_cfg *cfg,
                                 rt_uint8_t *status_out);
int rtpa_mks_servo_can_home(const struct rtpa_mks_motor_cfg *cfg,
                            rt_uint32_t current_ma,
                            rt_int64_t offset_counts);
int rtpa_mks_servo_can_set_zero(const struct rtpa_mks_motor_cfg *cfg);
int rtpa_mks_servo_can_set_zero_status(const struct rtpa_mks_motor_cfg *cfg,
                                       rt_uint8_t *status_out);
int rtpa_mks_servo_can_read_home_status(const struct rtpa_mks_motor_cfg *cfg,
                                        rt_uint8_t *single_status,
                                        rt_uint8_t *limit_status);
int rtpa_mks_servo_can_read_run_status(const struct rtpa_mks_motor_cfg *cfg,
                                       rt_uint8_t *status);
int rtpa_mks_servo_can_read_position_error(const struct rtpa_mks_motor_cfg *cfg,
                                           rt_int32_t *error_counts);
int rtpa_mks_servo_can_read_enable_status(const struct rtpa_mks_motor_cfg *cfg,
                                          rt_uint8_t *enabled);
int rtpa_mks_servo_can_read_io_status(const struct rtpa_mks_motor_cfg *cfg,
                                      rt_uint8_t *status);
int rtpa_mks_servo_can_read_position(const struct rtpa_mks_motor_cfg *cfg,
                                     struct rtpa_mks_motor_feedback *feedback);
int rtpa_mks_servo_can_read_version(const struct rtpa_mks_motor_cfg *cfg,
                                    rt_uint8_t *calibration_status,
                                    rt_uint8_t *hardware_version,
                                    rt_uint32_t *firmware_version);
int rtpa_mks_servo_can_diag_probe_range(rt_uint32_t bitrate,
                                        rt_uint32_t first_id,
                                        rt_uint32_t last_id,
                                        rt_uint8_t command,
                                        rt_bool_t fixed_6b_crc,
                                        rt_uint32_t timeout_ms,
                                        struct rtpa_mks_diag_stats *stats);
int rtpa_mks_servo_can_loopback_test(void);
int rtpa_mks_servo_can_probe(const struct rtpa_mks_motor_cfg *cfg, rt_uint32_t timeout_ms);
int rtpa_mks_servo_can_probe_crc(const struct rtpa_mks_motor_cfg *cfg,
                                 rt_bool_t fixed_6b_crc,
                                 rt_uint32_t timeout_ms);
int rtpa_mks_servo_can_sniff(rt_uint32_t bitrate, rt_uint32_t timeout_ms, rt_uint32_t max_frames);
int rtpa_mks_servo_can_scan(rt_uint32_t bitrate,
                            rt_uint32_t first_id,
                            rt_uint32_t last_id,
                            rt_bool_t fixed_6b_crc,
                            rt_uint32_t timeout_ms);

rt_int64_t rtpa_mks_turntable_mdeg_to_counts(rt_int32_t mdeg);
rt_int64_t rtpa_mks_linear_um_to_counts(rt_int32_t um);
rt_int32_t rtpa_mks_turntable_counts_to_mdeg(rt_int64_t counts);
rt_int32_t rtpa_mks_linear_counts_to_um(rt_int64_t counts);
rt_uint8_t rtpa_mks_checksum(rt_uint32_t can_id, const rt_uint8_t *payload, rt_uint32_t len);

#ifdef __cplusplus
}
#endif

#endif
