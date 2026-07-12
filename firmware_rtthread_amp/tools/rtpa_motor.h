/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef __RTPA_MOTOR_H__
#define __RTPA_MOTOR_H__

#include <stdint.h>
#include "../applications/rtpa_abi.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RTPA_LINKAGE_DEFAULT_CAPTURE_TIMEOUT_MS 120000U

struct rtpa_motor_context;

struct rtpa_motor_options
{
    uint32_t shm_base;
    uint32_t shm_size;
    uint32_t timeout_ms;
};

struct rtpa_motor_calibration
{
    uint32_t turntable_scale_ppm;
    uint32_t linear_scale_ppm;
};

struct rtpa_motor_status_snapshot
{
    uint32_t heartbeat;
    uint32_t last_seq;
    uint32_t last_ack;
    uint32_t last_result;
    uint32_t last_error;
    struct rtpa_stepper_motor_status motors[RTPA_STEPPER_MOTOR_COUNT];
};

struct rtpa_gimbal_status_snapshot
{
    uint32_t heartbeat;
    uint32_t last_seq;
    uint32_t last_ack;
    uint32_t last_result;
    uint32_t last_error;
    struct rtpa_gimbal_axis_status axes[RTPA_GIMBAL_AXIS_COUNT];
};

struct rtpa_msh_exec_result
{
    uint32_t status;
    int32_t result;
    uint32_t flags;
    uint32_t output_len;
    uint32_t truncated;
    uint32_t started_tick;
    uint32_t finished_tick;
    uint32_t timeout_ms;
};

int rtpa_motor_open(struct rtpa_motor_context **out, const struct rtpa_motor_options *options);
void rtpa_motor_close(struct rtpa_motor_context *ctx);
int rtpa_motor_get_status(struct rtpa_motor_context *ctx, struct rtpa_motor_status_snapshot *status);
int rtpa_motor_get_system_stats(struct rtpa_motor_context *ctx, struct rtpa_system_stats *stats);
int rtpa_motor_enable(struct rtpa_motor_context *ctx, uint32_t motor);
int rtpa_motor_disable(struct rtpa_motor_context *ctx, uint32_t motor);
int rtpa_motor_stop(struct rtpa_motor_context *ctx, uint32_t motor);
int rtpa_motor_clear_error(struct rtpa_motor_context *ctx);
int rtpa_motor_clear_error_axis(struct rtpa_motor_context *ctx, uint32_t motor);
int rtpa_motor_set_calibration(struct rtpa_motor_context *ctx,
                               const struct rtpa_motor_calibration *calibration);
int rtpa_motor_load_calibration_json(struct rtpa_motor_context *ctx, const char *path);
int rtpa_motor_set_zero(struct rtpa_motor_context *ctx, uint32_t motor);
int rtpa_motor_home(struct rtpa_motor_context *ctx, uint32_t motor,
                    uint32_t current_ma, int64_t offset_counts, uint32_t timeout_ms);
int rtpa_motor_read_pos(struct rtpa_motor_context *ctx, uint32_t motor);
int rtpa_motor_move_rel_angle_mdeg(struct rtpa_motor_context *ctx, uint32_t motor,
                                   int32_t mdeg, uint32_t speed_rpm, uint32_t timeout_ms);
int rtpa_motor_move_abs_angle_mdeg(struct rtpa_motor_context *ctx, uint32_t motor,
                                   int32_t mdeg, uint32_t speed_rpm, uint32_t timeout_ms);
int rtpa_motor_move_rel_linear_um(struct rtpa_motor_context *ctx, uint32_t motor,
                                  int32_t um, uint32_t speed_rpm, uint32_t timeout_ms);
int rtpa_motor_move_abs_linear_um(struct rtpa_motor_context *ctx, uint32_t motor,
                                  int32_t um, uint32_t speed_rpm, uint32_t timeout_ms);
int rtpa_motor_move_rel_counts(struct rtpa_motor_context *ctx, uint32_t motor,
                               int64_t counts, uint32_t speed_rpm, uint32_t timeout_ms);
int rtpa_motor_move_abs_counts(struct rtpa_motor_context *ctx, uint32_t motor,
                               int64_t counts, uint32_t speed_rpm, uint32_t timeout_ms);
int rtpa_motor_move_rel_angle_mdeg_async(struct rtpa_motor_context *ctx, uint32_t motor,
                                         int32_t mdeg, uint32_t speed_rpm, uint32_t timeout_ms);
int rtpa_motor_move_abs_angle_mdeg_async(struct rtpa_motor_context *ctx, uint32_t motor,
                                         int32_t mdeg, uint32_t speed_rpm, uint32_t timeout_ms);
int rtpa_motor_move_rel_linear_um_async(struct rtpa_motor_context *ctx, uint32_t motor,
                                        int32_t um, uint32_t speed_rpm, uint32_t timeout_ms);
int rtpa_motor_move_abs_linear_um_async(struct rtpa_motor_context *ctx, uint32_t motor,
                                        int32_t um, uint32_t speed_rpm, uint32_t timeout_ms);
int rtpa_motor_move_rel_counts_async(struct rtpa_motor_context *ctx, uint32_t motor,
                                     int64_t counts, uint32_t speed_rpm, uint32_t timeout_ms);
int rtpa_motor_move_abs_counts_async(struct rtpa_motor_context *ctx, uint32_t motor,
                                     int64_t counts, uint32_t speed_rpm, uint32_t timeout_ms);
int rtpa_motor_set_can_bitrate(struct rtpa_motor_context *ctx, uint32_t bitrate);

int rtpa_gimbal_get_status(struct rtpa_motor_context *ctx, struct rtpa_gimbal_status_snapshot *status);
int rtpa_gimbal_move_abs_mdeg(struct rtpa_motor_context *ctx, uint32_t axis,
                              int32_t target_mdeg, uint32_t interval_ms,
                              uint32_t velocity_dps, uint32_t power_mw,
                              uint32_t timeout_ms);
int rtpa_gimbal_move_rel_mdeg(struct rtpa_motor_context *ctx, uint32_t axis,
                              int32_t delta_mdeg, uint32_t interval_ms,
                              uint32_t velocity_dps, uint32_t power_mw,
                              uint32_t timeout_ms);
int rtpa_gimbal_move_abs_mdeg_async(struct rtpa_motor_context *ctx, uint32_t axis,
                                    int32_t target_mdeg, uint32_t interval_ms,
                                    uint32_t velocity_dps, uint32_t power_mw,
                                    uint32_t timeout_ms);
int rtpa_gimbal_move_rel_mdeg_async(struct rtpa_motor_context *ctx, uint32_t axis,
                                    int32_t delta_mdeg, uint32_t interval_ms,
                                    uint32_t velocity_dps, uint32_t power_mw,
                                    uint32_t timeout_ms);
int rtpa_gimbal_stop(struct rtpa_motor_context *ctx, uint32_t axis);
int rtpa_gimbal_damping(struct rtpa_motor_context *ctx, uint32_t axis, uint32_t power_mw);
int rtpa_gimbal_wheel(struct rtpa_motor_context *ctx, uint32_t axis,
                      uint32_t method, uint32_t velocity_dps, uint32_t value);
int rtpa_gimbal_read_angle(struct rtpa_motor_context *ctx, uint32_t axis);
int rtpa_gimbal_clear_error(struct rtpa_motor_context *ctx, uint32_t axis);
int rtpa_gimbal_read_param(struct rtpa_motor_context *ctx, uint32_t axis,
                           uint32_t param_id, uint32_t *value,
                           uint32_t *value_len, uint32_t timeout_ms);
int rtpa_gimbal_write_param(struct rtpa_motor_context *ctx, uint32_t axis,
                            uint32_t param_id, uint32_t value,
                            uint32_t value_len, uint32_t timeout_ms);
int rtpa_gimbal_set_id(struct rtpa_motor_context *ctx, uint32_t axis, uint32_t new_id);
int rtpa_gimbal_set_baud(struct rtpa_motor_context *ctx, uint32_t axis, uint32_t baudrate);

int rtpa_msh_exec(struct rtpa_motor_context *ctx, const char *command,
                  uint32_t timeout_ms, char *output, uint32_t output_size,
                  struct rtpa_msh_exec_result *result);
int rtpa_msh_read_console_log(struct rtpa_motor_context *ctx, char *output,
                              uint32_t output_size, uint32_t *write_seq,
                              uint32_t *dropped);

int rtpa_linkage_get_status(struct rtpa_motor_context *ctx, struct rtpa_linkage_status *status);
int rtpa_linkage_start_scan4(struct rtpa_motor_context *ctx, uint32_t capture_timeout_ms);
int rtpa_linkage_abort(struct rtpa_motor_context *ctx);
int rtpa_linkage_mark_capture_done(struct rtpa_motor_context *ctx, uint32_t capture_ready_seq);

#ifdef __cplusplus
}
#endif

#endif
