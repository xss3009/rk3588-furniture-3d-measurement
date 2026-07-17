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

#define RTPA_STEPPER_POSITION_SOURCE_NONE          0U
#define RTPA_STEPPER_POSITION_SOURCE_HARDWARE_0X31 1U

struct rtpa_stepper_position_evidence
{
    rt_bool_t valid;
    rt_uint32_t source;
    rt_tick_t sample_tick;
    rt_uint32_t generation;
    rt_int64_t position_counts;
};

int rtpa_stepper_init(void);
void rtpa_stepper_poll(void);
int rtpa_stepper_move(rt_uint32_t motor, rt_int32_t degrees_mdeg);
rt_uint32_t rtpa_stepper_exec_cmd(const struct rtpa_stepper_cmd *cmd);
int rtpa_stepper_stop(rt_uint32_t motor);
int rtpa_stepper_get_position_evidence(
    rt_uint32_t motor,
    struct rtpa_stepper_position_evidence *evidence);
void rtpa_stepper_dump(void);

#ifdef __cplusplus
}
#endif

#endif
