/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef __RTPA_GIMBAL_H__
#define __RTPA_GIMBAL_H__

#include <rtthread.h>
#include "rtpa_abi.h"

#ifdef __cplusplus
extern "C" {
#endif

int rtpa_gimbal_init(void);
void rtpa_gimbal_poll(void);
void rtpa_gimbal_dump(void);
rt_uint32_t rtpa_gimbal_exec_cmd(const struct rtpa_gimbal_cmd *cmd);
int rtpa_gimbal_set_target(rt_uint32_t axis, rt_int32_t target_mdeg, rt_bool_t relative);
int rtpa_gimbal_get_axis_status(rt_uint32_t axis, struct rtpa_gimbal_axis_status *status_out);

#ifdef __cplusplus
}
#endif

#endif
