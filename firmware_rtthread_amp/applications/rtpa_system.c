/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <rthw.h>
#include <rtthread.h>

#include "rtpa_shm.h"
#include "rtpa_system.h"

#define RTPA_SYSTEM_WORKER_FLAG_STATS (1U << 0)

#ifdef RT_USING_HOOK
static rt_bool_t g_cpu_hook_installed = RT_FALSE;
static rt_tick_t g_cpu_last_tick = 0;
static rt_thread_t g_cpu_last_thread = RT_NULL;
static rt_uint64_t g_cpu_total_ticks = 0;
static rt_uint64_t g_cpu_idle_ticks = 0;
static rt_uint64_t g_cpu_prev_total_ticks = 0;
static rt_uint64_t g_cpu_prev_idle_ticks = 0;
#endif

static rt_uint32_t rtpa_u32_saturate(rt_uint64_t value)
{
    if (value > 0xFFFFFFFFULL)
    {
        return 0xFFFFFFFFU;
    }

    return (rt_uint32_t)value;
}

static rt_uint32_t rtpa_tick_to_ms_u32(rt_tick_t tick)
{
    rt_uint64_t ms = ((rt_uint64_t)tick * 1000ULL) / RT_TICK_PER_SECOND;

    return rtpa_u32_saturate(ms);
}

#ifdef RT_USING_HOOK
static rt_bool_t rtpa_cpu_is_idle_thread(rt_thread_t thread)
{
    if (thread == RT_NULL)
    {
        return RT_FALSE;
    }

    return (rt_strncmp(thread->name, "tidle", 5) == 0) ? RT_TRUE : RT_FALSE;
}

static void rtpa_cpu_account_delta(rt_thread_t thread, rt_tick_t now)
{
    rt_tick_t delta;

    if (g_cpu_last_tick == 0)
    {
        g_cpu_last_tick = now;
        return;
    }

    delta = now - g_cpu_last_tick;
    if (delta == 0)
    {
        return;
    }

    g_cpu_total_ticks += (rt_uint64_t)delta;
    if (rtpa_cpu_is_idle_thread(thread))
    {
        g_cpu_idle_ticks += (rt_uint64_t)delta;
    }
    g_cpu_last_tick = now;
}

static void rtpa_cpu_account_hook(rt_thread_t from, rt_thread_t to)
{
    rt_tick_t now = rt_tick_get();

    rtpa_cpu_account_delta(from, now);
    g_cpu_last_thread = to;
}

static void rtpa_cpu_account_start(void)
{
    rt_base_t level;

    if (g_cpu_hook_installed)
    {
        return;
    }

    level = rt_hw_interrupt_disable();
    g_cpu_last_tick = rt_tick_get();
    g_cpu_last_thread = rt_thread_self();
    g_cpu_total_ticks = 0;
    g_cpu_idle_ticks = 0;
    g_cpu_prev_total_ticks = 0;
    g_cpu_prev_idle_ticks = 0;
    g_cpu_hook_installed = RT_TRUE;
    rt_hw_interrupt_enable(level);

    rt_scheduler_sethook(rtpa_cpu_account_hook);
}

static void rtpa_cpu_account_snapshot(rt_uint32_t *usage_permille,
                                      rt_uint32_t *idle_permille)
{
    rt_base_t level;
    rt_tick_t now;
    rt_thread_t current;
    rt_uint64_t total_ticks;
    rt_uint64_t idle_ticks;
    rt_uint64_t total_delta;
    rt_uint64_t idle_delta;

    level = rt_hw_interrupt_disable();
    now = rt_tick_get();
    current = rt_thread_self();
    rtpa_cpu_account_delta((current != RT_NULL) ? current : g_cpu_last_thread, now);

    total_ticks = g_cpu_total_ticks;
    idle_ticks = g_cpu_idle_ticks;
    total_delta = total_ticks - g_cpu_prev_total_ticks;
    idle_delta = idle_ticks - g_cpu_prev_idle_ticks;
    g_cpu_prev_total_ticks = total_ticks;
    g_cpu_prev_idle_ticks = idle_ticks;
    rt_hw_interrupt_enable(level);

    if (total_delta == 0U)
    {
        *usage_permille = RTPA_SYSTEM_STATS_UNSUPPORTED;
        *idle_permille = RTPA_SYSTEM_STATS_UNSUPPORTED;
        return;
    }

    if (idle_delta > total_delta)
    {
        idle_delta = total_delta;
    }

    *idle_permille = (rt_uint32_t)((idle_delta * 1000ULL) / total_delta);
    *usage_permille = 1000U - *idle_permille;
}
#endif

void rtpa_system_stats_reset(void)
{
    struct rtpa_shm_header *hdr = rtpa_shm_header();
    struct rtpa_system_stats *stats = rtpa_system_stats_block();

    if ((hdr == RT_NULL) || (stats == RT_NULL))
    {
        return;
    }

    rt_memset(stats, 0, sizeof(*stats));
    stats->magic = RTPA_SYSTEM_STATS_MAGIC;
    stats->version = RTPA_SYSTEM_STATS_VERSION;
    stats->size = RTPA_SYSTEM_STATS_SIZE;
    stats->tick_hz = RT_TICK_PER_SECOND;
    stats->boot_count = hdr->rt_boot_count;
    stats->cpu_usage_permille = RTPA_SYSTEM_STATS_UNSUPPORTED;
    stats->cpu_idle_permille = RTPA_SYSTEM_STATS_UNSUPPORTED;
    stats->heap_usage_permille = RTPA_SYSTEM_STATS_UNSUPPORTED;
}

void rtpa_system_stats_start(void)
{
#ifdef RT_USING_HOOK
    rtpa_cpu_account_start();
#endif
    rtpa_system_stats_update();
}

void rtpa_system_stats_update(void)
{
    struct rtpa_shm_header *hdr = rtpa_shm_header();
    struct rtpa_system_stats *stats = rtpa_system_stats_block();
    rt_tick_t tick;
    rt_uint32_t seq;
    rt_uint32_t cpu_usage = RTPA_SYSTEM_STATS_UNSUPPORTED;
    rt_uint32_t cpu_idle = RTPA_SYSTEM_STATS_UNSUPPORTED;
    rt_size_t heap_total = 0;
    rt_size_t heap_used = 0;
    rt_size_t heap_max_used = 0;

    if ((hdr == RT_NULL) || (stats == RT_NULL))
    {
        return;
    }

    if (stats->magic != RTPA_SYSTEM_STATS_MAGIC)
    {
        rtpa_system_stats_reset();
    }

    seq = stats->update_seq + 1U;
    if ((seq & 1U) == 0U)
    {
        seq++;
    }
    stats->update_seq = seq;
    rtpa_shm_barrier();

    tick = rt_tick_get();

#ifdef RT_USING_HOOK
    rtpa_cpu_account_snapshot(&cpu_usage, &cpu_idle);
#endif

#ifdef RT_USING_HEAP
    rt_memory_info(&heap_total, &heap_used, &heap_max_used);
#endif

    stats->heartbeat++;
    stats->updated_tick = (rt_uint32_t)tick;
    stats->uptime_ms = rtpa_tick_to_ms_u32(tick);
    stats->tick_hz = RT_TICK_PER_SECOND;
    stats->boot_count = hdr->rt_boot_count;
    stats->cpu_usage_permille = cpu_usage;
    stats->cpu_idle_permille = cpu_idle;
    stats->thread_count = (rt_uint32_t)rt_object_get_length(RT_Object_Class_Thread);
    stats->active_thread_count = (stats->thread_count > 1U) ? (stats->thread_count - 1U) : stats->thread_count;
    stats->heap_total_bytes = rtpa_u32_saturate((rt_uint64_t)heap_total);
    stats->heap_used_bytes = rtpa_u32_saturate((rt_uint64_t)heap_used);
    stats->heap_free_bytes = (heap_total >= heap_used) ?
                             rtpa_u32_saturate((rt_uint64_t)(heap_total - heap_used)) : 0U;
    stats->heap_max_used_bytes = rtpa_u32_saturate((rt_uint64_t)heap_max_used);
    stats->heap_usage_permille = (heap_total > 0U) ?
                                 (rt_uint32_t)(((rt_uint64_t)heap_used * 1000ULL) / (rt_uint64_t)heap_total) :
                                 RTPA_SYSTEM_STATS_UNSUPPORTED;
    stats->worker_flags = RTPA_SYSTEM_WORKER_FLAG_STATS;
    stats->last_error = hdr->last_error;

    rtpa_shm_barrier();
    seq++;
    if (seq == 0U)
    {
        seq = 2U;
    }
    stats->update_seq = seq;
    rtpa_shm_barrier();
}
