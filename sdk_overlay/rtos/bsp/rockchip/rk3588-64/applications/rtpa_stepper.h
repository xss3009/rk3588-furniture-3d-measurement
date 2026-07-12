/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef __RTPA_STEPPER_H__
#define __RTPA_STEPPER_H__

#include <rtthread.h>
#include "rtpa_abi.h"

#ifdef __cplusplus
extern "C" {
#endif

int rtpa_stepper_init(void);
void rtpa_stepper_poll(void);
int rtpa_stepper_move(rt_uint32_t motor, rt_int32_t degrees_mdeg);
rt_uint32_t rtpa_stepper_exec_cmd(const struct rtpa_stepper_cmd *cmd);
int rtpa_stepper_stop(rt_uint32_t motor);
void rtpa_stepper_dump(void);

#ifdef __cplusplus
}
#endif

#endif
