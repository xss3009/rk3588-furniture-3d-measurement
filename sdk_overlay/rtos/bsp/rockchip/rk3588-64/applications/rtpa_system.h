/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef __RTPA_SYSTEM_H__
#define __RTPA_SYSTEM_H__

#include <rtthread.h>

#ifdef __cplusplus
extern "C" {
#endif

void rtpa_system_stats_reset(void);
void rtpa_system_stats_start(void);
void rtpa_system_stats_update(void);

#ifdef __cplusplus
}
#endif

#endif
