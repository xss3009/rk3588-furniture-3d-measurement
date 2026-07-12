/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef __RTPA_MOTION_H__
#define __RTPA_MOTION_H__

#include <rtthread.h>
#include "rtpa_abi.h"

#ifdef __cplusplus
extern "C" {
#endif

int rtpa_motion_init(void);
void rtpa_motion_poll(void);
void rtpa_motion_dump(void);
rt_bool_t rtpa_motion_external_motion_allowed(void);
void rtpa_motion_internal_action_begin(void);
void rtpa_motion_internal_action_end(void);

#ifdef __cplusplus
}
#endif

#endif
