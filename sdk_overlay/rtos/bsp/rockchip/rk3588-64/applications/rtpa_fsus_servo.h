/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef __RTPA_FSUS_SERVO_H__
#define __RTPA_FSUS_SERVO_H__

#include <rtthread.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FSUS_PACK_REQUEST_HEADER              0x4c12U
#define FSUS_PACK_RESPONSE_HEADER             0x1c05U

#define FSUS_CMD_PING                         1U
#define FSUS_CMD_RESET_USER_DATA              2U
#define FSUS_CMD_READ_DATA                    3U
#define FSUS_CMD_WRITE_DATA                   4U
#define FSUS_CMD_WHEEL                        7U
#define FSUS_CMD_SET_ANGLE                    8U
#define FSUS_CMD_DAMPING                      9U
#define FSUS_CMD_QUERY_ANGLE                  10U
#define FSUS_CMD_SET_ANGLE_BY_INTERVAL        11U
#define FSUS_CMD_SET_ANGLE_BY_VELOCITY        12U
#define FSUS_CMD_SET_ANGLE_MTURN              13U
#define FSUS_CMD_SET_ANGLE_MTURN_BY_INTERVAL  14U
#define FSUS_CMD_SET_ANGLE_MTURN_BY_VELOCITY  15U
#define FSUS_CMD_QUERY_ANGLE_MTURN            16U

#define FSUS_PARAM_VOLTAGE                    1U
#define FSUS_PARAM_CURRENT                    2U
#define FSUS_PARAM_POWER                      3U
#define FSUS_PARAM_TEMPERATURE                4U
#define FSUS_PARAM_SERVO_ID                   34U
#define FSUS_PARAM_BAUDRATE                   36U
#define FSUS_PARAM_ACCEL_SWITCH               44U
#define FSUS_PARAM_POWER_ON_LOCK_SWITCH       46U
#define FSUS_PARAM_WHEEL_MODE_BRAKE_SWITCH    47U
#define FSUS_PARAM_ANGLE_LIMIT_SWITCH         48U
#define FSUS_PARAM_ANGLE_LIMIT_HIGH           51U
#define FSUS_PARAM_ANGLE_LIMIT_LOW            52U

#define FSUS_WHEEL_STOP                       0x00U
#define FSUS_WHEEL_KEEP                       0x01U
#define FSUS_WHEEL_TURN                       0x02U
#define FSUS_WHEEL_TIME                       0x03U
#define FSUS_WHEEL_CW                         0x80U

int rtpa_fsus_servo_init(void);
rt_bool_t rtpa_fsus_servo_estop_active(void);
void rtpa_fsus_servo_debug_dump(void);
void rtpa_fsus_servo_uart_diag(void);
void rtpa_fsus_servo_estop_diag(rt_uint32_t samples, rt_uint32_t interval_ms);
rt_uint8_t rtpa_fsus_checksum(rt_uint8_t cmd,
                              const rt_uint8_t *payload,
                              rt_uint8_t payload_len,
                              rt_bool_t response);
int rtpa_fsus_servo_ping(rt_uint8_t servo_id, rt_bool_t *online);
int rtpa_fsus_servo_query_angle(rt_uint8_t servo_id, rt_int32_t *angle_mdeg);
int rtpa_fsus_servo_query_angle_mturn(rt_uint8_t servo_id, rt_int32_t *angle_mdeg);
int rtpa_fsus_servo_move_abs(rt_uint8_t servo_id,
                             rt_int32_t target_mdeg,
                             rt_uint32_t interval_ms,
                             rt_uint16_t power_mw);
int rtpa_fsus_servo_estop_hold(rt_uint8_t servo_id, rt_int32_t actual_mdeg);
int rtpa_fsus_servo_move_abs_velocity(rt_uint8_t servo_id,
                                      rt_int32_t target_mdeg,
                                      rt_uint32_t velocity_dps,
                                      rt_uint16_t accel_ms,
                                      rt_uint16_t decel_ms,
                                      rt_uint16_t power_mw);
int rtpa_fsus_servo_damping(rt_uint8_t servo_id, rt_uint16_t power_mw);
int rtpa_fsus_servo_wheel(rt_uint8_t servo_id,
                          rt_uint8_t method,
                          rt_uint16_t speed_dps,
                          rt_uint16_t value);
int rtpa_fsus_servo_read_data(rt_uint8_t servo_id,
                              rt_uint8_t address,
                              rt_uint8_t *content,
                              rt_uint8_t *content_len,
                              rt_uint32_t timeout_ms);
int rtpa_fsus_servo_write_data(rt_uint8_t servo_id,
                               rt_uint8_t address,
                               const rt_uint8_t *content,
                               rt_uint8_t content_len,
                               rt_uint32_t timeout_ms);
int rtpa_fsus_servo_set_servo_id(rt_uint8_t servo_id, rt_uint8_t new_servo_id);
int rtpa_fsus_servo_set_baudrate(rt_uint8_t servo_id, rt_uint32_t baudrate);
int rtpa_fsus_servo_clear_error(rt_uint8_t servo_id);

#ifdef __cplusplus
}
#endif

#endif
