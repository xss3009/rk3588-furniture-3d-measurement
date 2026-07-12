/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef __RTPA_SHM_H__
#define __RTPA_SHM_H__

#include <rtthread.h>
#include "rtpa_abi.h"

#ifdef __cplusplus
extern "C" {
#endif

int rtpa_shm_init(void);
void rtpa_shm_reset(void);
void rtpa_shm_barrier(void);
struct rtpa_shm_header *rtpa_shm_header(void);
struct rtpa_system_stats *rtpa_system_stats_block(void);
struct rtpa_stepper_block *rtpa_stepper_block(void);
struct rtpa_gimbal_block *rtpa_gimbal_block(void);
struct rtpa_msh_block *rtpa_msh_block(void);
struct rtpa_linkage_block *rtpa_linkage_block(void);
void rtpa_shm_dump(void);

#ifdef __cplusplus
}
#endif

#endif
