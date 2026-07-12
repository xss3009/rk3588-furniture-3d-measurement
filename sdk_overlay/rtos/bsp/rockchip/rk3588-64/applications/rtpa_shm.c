/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <rthw.h>
#include <rtthread.h>

#include "rtpa_shm.h"

#ifndef SHMEM_BASE
#define SHMEM_BASE RTPA_SHM_DEFAULT_BASE
#endif

#define RTPA_STATIC_ASSERT(_cond, _name) typedef char rtpa_static_assert_##_name[(_cond) ? 1 : -1]

static struct rtpa_shm_header *g_rtpa_shm = RT_NULL;
static struct rtpa_system_stats *g_rtpa_system_stats = RT_NULL;
static struct rtpa_stepper_block *g_rtpa_stepper_block = RT_NULL;
static struct rtpa_gimbal_block *g_rtpa_gimbal_block = RT_NULL;
static struct rtpa_msh_block *g_rtpa_msh_block = RT_NULL;
static struct rtpa_linkage_block *g_rtpa_linkage_block = RT_NULL;

RTPA_STATIC_ASSERT(sizeof(struct rtpa_system_stats) == RTPA_SYSTEM_STATS_SIZE, system_stats_size);
RTPA_STATIC_ASSERT(sizeof(struct rtpa_stepper_cmd) == RTPA_STEPPER_CMD_SIZE, stepper_cmd_size);
RTPA_STATIC_ASSERT(sizeof(struct rtpa_stepper_motor_status) == RTPA_STEPPER_STATUS_SIZE, stepper_status_size);
RTPA_STATIC_ASSERT(sizeof(struct rtpa_stepper_block) == RTPA_STEPPER_SIZE, stepper_block_size);
RTPA_STATIC_ASSERT(sizeof(struct rtpa_gimbal_cmd) == RTPA_GIMBAL_CMD_SIZE, gimbal_cmd_size);
RTPA_STATIC_ASSERT(sizeof(struct rtpa_gimbal_axis_status) == RTPA_GIMBAL_STATUS_SIZE, gimbal_status_size);
RTPA_STATIC_ASSERT(sizeof(struct rtpa_gimbal_block) == RTPA_GIMBAL_SIZE, gimbal_block_size);
RTPA_STATIC_ASSERT(sizeof(struct rtpa_msh_block) == RTPA_MSH_SIZE, msh_block_size);
RTPA_STATIC_ASSERT(sizeof(struct rtpa_linkage_cmd) == RTPA_LINKAGE_CMD_SIZE, linkage_cmd_size);
RTPA_STATIC_ASSERT(sizeof(struct rtpa_linkage_status) == RTPA_LINKAGE_STATUS_SIZE, linkage_status_size);
RTPA_STATIC_ASSERT(sizeof(struct rtpa_linkage_block) == RTPA_LINKAGE_SIZE, linkage_block_size);
RTPA_STATIC_ASSERT((RTPA_SYSTEM_STATS_OFFSET % 8U) == 0U, system_stats_aligned);
RTPA_STATIC_ASSERT(sizeof(struct rtpa_shm_header) <= RTPA_STEPPER_OFFSET, shm_header_before_stepper);
RTPA_STATIC_ASSERT(RTPA_STEPPER_OFFSET >= (RTPA_CAN_STATE_OFFSET + RTPA_CAN_STATE_SIZE), stepper_after_legacy_rtpa);
RTPA_STATIC_ASSERT((RTPA_STEPPER_OFFSET + RTPA_STEPPER_SIZE) <= RTPA_SHM_HEADER_SIZE, stepper_fits_header_page);
RTPA_STATIC_ASSERT(RTPA_GIMBAL_OFFSET >= (RTPA_STEPPER_OFFSET + RTPA_STEPPER_SIZE), gimbal_after_stepper);
RTPA_STATIC_ASSERT((RTPA_GIMBAL_OFFSET + RTPA_GIMBAL_SIZE) <= RTPA_SHM_HEADER_SIZE, gimbal_fits_header_page);
RTPA_STATIC_ASSERT(RTPA_SYSTEM_STATS_OFFSET >= (RTPA_GIMBAL_OFFSET + RTPA_GIMBAL_SIZE), system_stats_after_gimbal);
RTPA_STATIC_ASSERT((RTPA_SYSTEM_STATS_OFFSET + RTPA_SYSTEM_STATS_SIZE) <= RTPA_SHM_HEADER_SIZE, system_stats_fits_header_page);
RTPA_STATIC_ASSERT(RTPA_MSH_OFFSET >= (RTPA_SYSTEM_STATS_OFFSET + RTPA_SYSTEM_STATS_SIZE), msh_after_system_stats);
RTPA_STATIC_ASSERT((RTPA_MSH_OFFSET + RTPA_MSH_SIZE) <= RTPA_SHM_HEADER_SIZE, msh_fits_header_page);
RTPA_STATIC_ASSERT(RTPA_LINKAGE_OFFSET >= (RTPA_MSH_OFFSET + RTPA_MSH_SIZE), linkage_after_msh);
RTPA_STATIC_ASSERT((RTPA_LINKAGE_OFFSET + RTPA_LINKAGE_SIZE) <= RTPA_SHM_HEADER_SIZE, linkage_fits_header_page);
RTPA_STATIC_ASSERT(RTPA_MSH_OUTPUT_OFFSET >= RTPA_SHM_HEADER_SIZE, msh_output_after_header);
RTPA_STATIC_ASSERT((RTPA_MSH_OUTPUT_OFFSET + RTPA_MSH_OUTPUT_SIZE) <= RTPA_SHM_DEFAULT_SIZE, msh_output_fits_shm);

void rtpa_shm_barrier(void)
{
    __asm__ volatile("dmb sy" ::: "memory");
}

struct rtpa_shm_header *rtpa_shm_header(void)
{
    return g_rtpa_shm;
}

struct rtpa_system_stats *rtpa_system_stats_block(void)
{
    return g_rtpa_system_stats;
}

struct rtpa_stepper_block *rtpa_stepper_block(void)
{
    return g_rtpa_stepper_block;
}

struct rtpa_gimbal_block *rtpa_gimbal_block(void)
{
    return g_rtpa_gimbal_block;
}

struct rtpa_msh_block *rtpa_msh_block(void)
{
    return g_rtpa_msh_block;
}

struct rtpa_linkage_block *rtpa_linkage_block(void)
{
    return g_rtpa_linkage_block;
}

static void rtpa_stepper_block_reset(struct rtpa_stepper_block *stepper, rt_uint32_t boot_count)
{
    rt_uint32_t i;

    rt_memset(stepper, 0, sizeof(*stepper));
    stepper->magic = RTPA_STEPPER_MAGIC;
    stepper->version = RTPA_STEPPER_VERSION;
    stepper->size = RTPA_STEPPER_SIZE;
    stepper->rt_boot_count = boot_count;

    stepper->cmd.magic = RTPA_STEPPER_MAGIC;
    stepper->cmd.version = RTPA_STEPPER_VERSION;
    stepper->cmd.size = RTPA_STEPPER_CMD_SIZE;

    for (i = 0; i < RTPA_STEPPER_MOTOR_COUNT; i++)
    {
        stepper->motors[i].magic = RTPA_STEPPER_MAGIC;
        stepper->motors[i].version = RTPA_STEPPER_VERSION;
        stepper->motors[i].size = RTPA_STEPPER_STATUS_SIZE;
        stepper->motors[i].motor = i;
        stepper->motors[i].in_position = 1U;
    }
}

static void rtpa_system_stats_reset_block(struct rtpa_system_stats *stats, rt_uint32_t boot_count)
{
    rt_memset(stats, 0, sizeof(*stats));
    stats->magic = RTPA_SYSTEM_STATS_MAGIC;
    stats->version = RTPA_SYSTEM_STATS_VERSION;
    stats->size = RTPA_SYSTEM_STATS_SIZE;
    stats->tick_hz = RT_TICK_PER_SECOND;
    stats->boot_count = boot_count;
    stats->cpu_usage_permille = RTPA_SYSTEM_STATS_UNSUPPORTED;
    stats->cpu_idle_permille = RTPA_SYSTEM_STATS_UNSUPPORTED;
    stats->heap_usage_permille = RTPA_SYSTEM_STATS_UNSUPPORTED;
}

static void rtpa_gimbal_block_reset(struct rtpa_gimbal_block *gimbal, rt_uint32_t boot_count)
{
    rt_uint32_t i;

    rt_memset(gimbal, 0, sizeof(*gimbal));
    gimbal->magic = RTPA_GIMBAL_MAGIC;
    gimbal->version = RTPA_GIMBAL_VERSION;
    gimbal->size = RTPA_GIMBAL_SIZE;
    gimbal->rt_boot_count = boot_count;

    gimbal->cmd.magic = RTPA_GIMBAL_MAGIC;
    gimbal->cmd.version = RTPA_GIMBAL_VERSION;
    gimbal->cmd.size = RTPA_GIMBAL_CMD_SIZE;

    for (i = 0; i < RTPA_GIMBAL_AXIS_COUNT; i++)
    {
        gimbal->axes[i].magic = RTPA_GIMBAL_MAGIC;
        gimbal->axes[i].version = RTPA_GIMBAL_VERSION;
        gimbal->axes[i].size = RTPA_GIMBAL_STATUS_SIZE;
        gimbal->axes[i].axis = i;
        gimbal->axes[i].servo_id = (i == RTPA_GIMBAL_AXIS_PAN) ?
                                   RTPA_GIMBAL_DEFAULT_PAN_ID :
                                   RTPA_GIMBAL_DEFAULT_TILT_ID;
    }
}

static void rtpa_msh_block_reset(struct rtpa_msh_block *msh)
{
    rt_memset(msh, 0, sizeof(*msh));
    msh->magic = RTPA_MSH_MAGIC;
    msh->version = RTPA_MSH_VERSION;
    msh->size = RTPA_MSH_SIZE;
    msh->output_offset = RTPA_MSH_OUTPUT_OFFSET;
    msh->output_size = RTPA_MSH_EXEC_OUTPUT_SIZE;
    msh->console_offset = RTPA_MSH_CONSOLE_OFFSET;
    msh->console_size = RTPA_MSH_CONSOLE_SIZE;
    msh->console_write = 0U;
    msh->console_dropped = 0U;
    msh->status = RTPA_MSH_STATUS_IDLE;
}

static void rtpa_linkage_block_reset(struct rtpa_linkage_block *linkage, rt_uint32_t boot_count)
{
    rt_memset(linkage, 0, sizeof(*linkage));
    linkage->magic = RTPA_LINKAGE_MAGIC;
    linkage->version = RTPA_LINKAGE_VERSION;
    linkage->size = RTPA_LINKAGE_SIZE;
    linkage->rt_boot_count = boot_count;

    linkage->cmd.magic = RTPA_LINKAGE_MAGIC;
    linkage->cmd.version = RTPA_LINKAGE_VERSION;
    linkage->cmd.size = RTPA_LINKAGE_CMD_SIZE;

    linkage->status.magic = RTPA_LINKAGE_MAGIC;
    linkage->status.version = RTPA_LINKAGE_VERSION;
    linkage->status.size = RTPA_LINKAGE_STATUS_SIZE;
    linkage->status.rt_boot_count = boot_count;
    linkage->status.task_type = RTPA_LINKAGE_TASK_NONE;
    linkage->status.task_state = RTPA_LINKAGE_STATE_IDLE;
}

void rtpa_shm_reset(void)
{
    rt_uint32_t boot_count = 1U;

    g_rtpa_shm = (struct rtpa_shm_header *)SHMEM_BASE;
    g_rtpa_system_stats = (struct rtpa_system_stats *)((rt_uint8_t *)g_rtpa_shm + RTPA_SYSTEM_STATS_OFFSET);
    g_rtpa_stepper_block = (struct rtpa_stepper_block *)((rt_uint8_t *)g_rtpa_shm + RTPA_STEPPER_OFFSET);
    g_rtpa_gimbal_block = (struct rtpa_gimbal_block *)((rt_uint8_t *)g_rtpa_shm + RTPA_GIMBAL_OFFSET);
    g_rtpa_msh_block = (struct rtpa_msh_block *)((rt_uint8_t *)g_rtpa_shm + RTPA_MSH_OFFSET);
    g_rtpa_linkage_block = (struct rtpa_linkage_block *)((rt_uint8_t *)g_rtpa_shm + RTPA_LINKAGE_OFFSET);

    if (g_rtpa_shm->magic == RTPA_SHM_MAGIC)
    {
        boot_count = g_rtpa_shm->rt_boot_count + 1U;
        if (boot_count == 0U)
        {
            boot_count = 1U;
        }
    }

    rt_memset(g_rtpa_shm, 0, sizeof(*g_rtpa_shm));
    g_rtpa_shm->magic = RTPA_SHM_MAGIC;
    g_rtpa_shm->version = RTPA_ABI_VERSION;
    g_rtpa_shm->header_size = RTPA_SHM_HEADER_SIZE;
    g_rtpa_shm->endian_mark = RTPA_ABI_ENDIAN_MARK;
    g_rtpa_shm->shm_base = RTPA_SHM_DEFAULT_BASE;
    g_rtpa_shm->shm_size = RTPA_SHM_DEFAULT_SIZE;
    g_rtpa_shm->rt_state = 1U;
    g_rtpa_shm->rt_boot_count = boot_count;
    g_rtpa_shm->rt_tick_hz = RT_TICK_PER_SECOND;

    rtpa_system_stats_reset_block(g_rtpa_system_stats, boot_count);
    rtpa_stepper_block_reset(g_rtpa_stepper_block, boot_count);
    rtpa_gimbal_block_reset(g_rtpa_gimbal_block, boot_count);
    rtpa_msh_block_reset(g_rtpa_msh_block);
    rtpa_linkage_block_reset(g_rtpa_linkage_block, boot_count);
    rt_memset((rt_uint8_t *)g_rtpa_shm + RTPA_MSH_OUTPUT_OFFSET, 0, RTPA_MSH_OUTPUT_SIZE);
    rtpa_shm_barrier();
}

int rtpa_shm_init(void)
{
    rtpa_shm_reset();
    return RT_EOK;
}

void rtpa_shm_dump(void)
{
    struct rtpa_stepper_block *stepper = g_rtpa_stepper_block;
    struct rtpa_gimbal_block *gimbal = g_rtpa_gimbal_block;

    if ((g_rtpa_shm == RT_NULL) || (stepper == RT_NULL) || (gimbal == RT_NULL))
    {
        rt_kprintf("rtpa: shm not initialized\n");
        return;
    }

    rt_kprintf("rtpa: shm base=0x%08x size=0x%08x boot=%u hb=%u\n",
               g_rtpa_shm->shm_base,
               g_rtpa_shm->shm_size,
               g_rtpa_shm->rt_boot_count,
               g_rtpa_shm->heartbeat);
    rt_kprintf("rtpa: stepper seq=%u ack=%u result=%u error=%u\n",
               stepper->last_seq,
               stepper->last_ack,
               stepper->last_result,
               stepper->last_error);
    rt_kprintf("rtpa: gimbal seq=%u ack=%u result=%u error=%u\n",
               gimbal->last_seq,
               gimbal->last_ack,
               gimbal->last_result,
               gimbal->last_error);
    if (g_rtpa_msh_block != RT_NULL)
    {
        rt_kprintf("rtpa: msh seq=%u ack=%u status=%u result=%d flags=0x%x\n",
                   g_rtpa_msh_block->seq,
                   g_rtpa_msh_block->ack,
                   g_rtpa_msh_block->status,
                   g_rtpa_msh_block->result,
                   g_rtpa_msh_block->flags);
    }
    if (g_rtpa_linkage_block != RT_NULL)
    {
        rt_kprintf("rtpa: linkage seq=%u ack=%u state=%u cap=%u/%u reason=%u\n",
                   g_rtpa_linkage_block->last_seq,
                   g_rtpa_linkage_block->last_ack,
                   g_rtpa_linkage_block->status.task_state,
                   g_rtpa_linkage_block->status.capture_done_seq,
                   g_rtpa_linkage_block->status.capture_ready_seq,
                   g_rtpa_linkage_block->status.block_reason);
    }
}
