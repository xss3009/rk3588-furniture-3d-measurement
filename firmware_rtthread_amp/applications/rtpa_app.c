/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <rtthread.h>

#include "rtpa_app.h"
#include "rtpa_gimbal.h"
#include "rtpa_motion.h"
#include "rtpa_msh.h"
#include "rtpa_shm.h"
#include "rtpa_stepper.h"
#include "rtpa_system.h"

#define RTPA_HEARTBEAT_PERIOD_MS 1U
#define RTPA_SYSTEM_STATS_PERIOD_MS 500U
#define RTPA_STEPPER_POLL_PERIOD_MS 10U
#define RTPA_GIMBAL_POLL_PERIOD_MS 5U
#define RTPA_MOTION_POLL_PERIOD_MS 20U
#define RTPA_MSH_POLL_PERIOD_MS 10U
#define RTPA_HEARTBEAT_STACK_SIZE 2048U
#define RTPA_SYSTEM_STACK_SIZE 2048U
#define RTPA_STEPPER_STACK_SIZE 16384U
#define RTPA_GIMBAL_STACK_SIZE 8192U
#define RTPA_MOTION_STACK_SIZE 8192U
#define RTPA_MSH_STACK_SIZE 8192U
#define RTPA_HEARTBEAT_THREAD_PRIORITY 17U
#define RTPA_MSH_THREAD_PRIORITY 18U
#define RTPA_SYSTEM_THREAD_PRIORITY 19U
#define RTPA_MOTION_THREAD_PRIORITY 20U
#define RTPA_GIMBAL_THREAD_PRIORITY 22U
#define RTPA_STEPPER_THREAD_PRIORITY 22U
#define RTPA_ENABLE_GIMBAL_HW RT_TRUE
#define RTPA_ENABLE_GIMBAL_THREAD RT_TRUE

static struct rt_thread g_rtpa_heartbeat_thread;
static struct rt_thread g_rtpa_system_thread;
static struct rt_thread g_rtpa_stepper_thread;
static struct rt_thread g_rtpa_gimbal_thread;
static struct rt_thread g_rtpa_motion_thread;
static struct rt_thread g_rtpa_msh_thread;
ALIGN(RT_ALIGN_SIZE)
static rt_uint8_t g_rtpa_heartbeat_stack[RTPA_HEARTBEAT_STACK_SIZE];
ALIGN(RT_ALIGN_SIZE)
static rt_uint8_t g_rtpa_system_stack[RTPA_SYSTEM_STACK_SIZE];
ALIGN(RT_ALIGN_SIZE)
static rt_uint8_t g_rtpa_stepper_stack[RTPA_STEPPER_STACK_SIZE];
ALIGN(RT_ALIGN_SIZE)
static rt_uint8_t g_rtpa_gimbal_stack[RTPA_GIMBAL_STACK_SIZE];
ALIGN(RT_ALIGN_SIZE)
static rt_uint8_t g_rtpa_motion_stack[RTPA_MOTION_STACK_SIZE];
ALIGN(RT_ALIGN_SIZE)
static rt_uint8_t g_rtpa_msh_stack[RTPA_MSH_STACK_SIZE];
static rt_bool_t g_rtpa_started = RT_FALSE;

static rt_size_t rtpa_thread_stack_used(rt_thread_t thread)
{
    const rt_uint8_t *stack;
    rt_size_t unused = 0U;

    if ((thread == RT_NULL) || (thread->stack_addr == RT_NULL))
    {
        return 0U;
    }

    stack = (const rt_uint8_t *)thread->stack_addr;
    while ((unused < thread->stack_size) && (stack[unused] == (rt_uint8_t)'#'))
    {
        unused++;
    }

    return thread->stack_size - unused;
}

static void rtpa_heartbeat_thread_entry(void *parameter)
{
    struct rtpa_shm_header *hdr;

    RT_UNUSED(parameter);

    while (1)
    {
        hdr = rtpa_shm_header();
        if (hdr != RT_NULL)
        {
            hdr->heartbeat++;
        }

        rt_thread_mdelay(RTPA_HEARTBEAT_PERIOD_MS);
    }
}

static void rtpa_system_thread_entry(void *parameter)
{
    RT_UNUSED(parameter);

    while (1)
    {
        rtpa_system_stats_update();
        rt_thread_mdelay(RTPA_SYSTEM_STATS_PERIOD_MS);
    }
}

static void rtpa_stepper_thread_entry(void *parameter)
{
    rt_thread_t self;
    rt_bool_t self_matches;
    rt_uint8_t timer_type;
    rt_size_t stack_used;

    RT_UNUSED(parameter);

    self = rt_thread_self();
    self_matches = (self == &g_rtpa_stepper_thread);
    timer_type = (self != RT_NULL) ?
        rt_object_get_type((rt_object_t)&self->thread_timer) : RT_Object_Class_Null;
    stack_used = rtpa_thread_stack_used(self);
    rt_kprintf("rtpa_stp context: self=%p expected=%p match=%u timer_type=%u stack_used=%u/%u\n",
               self,
               &g_rtpa_stepper_thread,
               self_matches ? 1U : 0U,
               (unsigned)timer_type,
               (unsigned)stack_used,
               (unsigned)((self != RT_NULL) ? self->stack_size : 0U));
    RT_ASSERT(self_matches);
    RT_ASSERT(timer_type == RT_Object_Class_Timer);

    while (1)
    {
        rtpa_stepper_poll();
        rt_thread_mdelay(RTPA_STEPPER_POLL_PERIOD_MS);
    }
}

static void rtpa_gimbal_thread_entry(void *parameter)
{
    RT_UNUSED(parameter);

    while (1)
    {
        rtpa_gimbal_poll();
        rt_thread_mdelay(RTPA_GIMBAL_POLL_PERIOD_MS);
    }
}

static void rtpa_motion_thread_entry(void *parameter)
{
    RT_UNUSED(parameter);

    while (1)
    {
        rtpa_motion_poll();
        rt_thread_mdelay(RTPA_MOTION_POLL_PERIOD_MS);
    }
}

static void rtpa_msh_thread_entry(void *parameter)
{
    RT_UNUSED(parameter);

    while (1)
    {
        rtpa_msh_poll();
        rt_thread_mdelay(RTPA_MSH_POLL_PERIOD_MS);
    }
}

int rtpa_app_init(void)
{
    rt_err_t ret;
    rt_err_t first_error = RT_EOK;
    rt_bool_t stepper_ready = RT_FALSE;
    rt_bool_t gimbal_ready = RT_FALSE;
    rt_bool_t motion_ready = RT_FALSE;

    if (g_rtpa_started)
    {
        return RT_EOK;
    }

    ret = rtpa_shm_init();
    if (ret != RT_EOK)
    {
        return ret;
    }

    rtpa_system_stats_reset();
    rtpa_system_stats_start();

    ret = rtpa_msh_init();
    if (ret != RT_EOK)
    {
        rt_kprintf("rtpa_app: msh init failed %d\n", ret);
        return ret;
    }

    ret = rt_thread_init(&g_rtpa_heartbeat_thread,
                         "rtpa_hb",
                         rtpa_heartbeat_thread_entry,
                         RT_NULL,
                         g_rtpa_heartbeat_stack,
                         sizeof(g_rtpa_heartbeat_stack),
                         RTPA_HEARTBEAT_THREAD_PRIORITY,
                         10);
    if (ret != RT_EOK)
    {
        rt_kprintf("rtpa_app: heartbeat thread init failed %d\n", ret);
        return ret;
    }

    ret = rt_thread_startup(&g_rtpa_heartbeat_thread);
    if (ret != RT_EOK)
    {
        rt_kprintf("rtpa_app: heartbeat thread startup failed %d\n", ret);
        return ret;
    }

    ret = rt_thread_init(&g_rtpa_system_thread,
                         "rtpa_sys",
                         rtpa_system_thread_entry,
                         RT_NULL,
                         g_rtpa_system_stack,
                         sizeof(g_rtpa_system_stack),
                         RTPA_SYSTEM_THREAD_PRIORITY,
                         10);
    if (ret != RT_EOK)
    {
        rt_kprintf("rtpa_app: system thread init failed %d\n", ret);
        return ret;
    }

    ret = rt_thread_startup(&g_rtpa_system_thread);
    if (ret != RT_EOK)
    {
        rt_kprintf("rtpa_app: system thread startup failed %d\n", ret);
        return ret;
    }

    if (RTPA_ENABLE_GIMBAL_HW)
    {
        ret = rtpa_gimbal_init();
        if (ret == RT_EOK)
        {
            gimbal_ready = RT_TRUE;
        }
        else
        {
            rt_kprintf("rtpa_app: gimbal init failed %d, continuing\n", ret);
            if (first_error == RT_EOK)
            {
                first_error = ret;
            }
        }
    }

    ret = rtpa_stepper_init();
    if (ret == RT_EOK)
    {
        stepper_ready = RT_TRUE;
    }
    else
    {
        rt_kprintf("rtpa_app: stepper init failed %d, continuing\n", ret);
        if (first_error == RT_EOK)
        {
            first_error = ret;
        }
    }

    ret = rtpa_motion_init();
    if (ret != RT_EOK)
    {
        rt_kprintf("rtpa_app: motion init failed %d\n", ret);
        if (first_error == RT_EOK)
        {
            first_error = ret;
        }
    }

    if (stepper_ready)
    {
        ret = rt_thread_init(&g_rtpa_stepper_thread,
                             "rtpa_stp",
                             rtpa_stepper_thread_entry,
                             RT_NULL,
                             g_rtpa_stepper_stack,
                             sizeof(g_rtpa_stepper_stack),
                             RTPA_STEPPER_THREAD_PRIORITY,
                             10);
        if (ret != RT_EOK)
        {
            rt_kprintf("rtpa_app: stepper thread init failed %d\n", ret);
            if (first_error == RT_EOK)
            {
                first_error = ret;
            }
            stepper_ready = RT_FALSE;
        }
    }

    if (RTPA_ENABLE_GIMBAL_THREAD && gimbal_ready)
    {
        ret = rt_thread_init(&g_rtpa_gimbal_thread,
                             "rtpa_gmb",
                             rtpa_gimbal_thread_entry,
                             RT_NULL,
                             g_rtpa_gimbal_stack,
                             sizeof(g_rtpa_gimbal_stack),
                             RTPA_GIMBAL_THREAD_PRIORITY,
                             10);
        if (ret != RT_EOK)
        {
            rt_kprintf("rtpa_app: gimbal thread init failed %d\n", ret);
            if (first_error == RT_EOK)
            {
                first_error = ret;
            }
            gimbal_ready = RT_FALSE;
        }
    }

    ret = rt_thread_init(&g_rtpa_motion_thread,
                         "rtpa_lnk",
                         rtpa_motion_thread_entry,
                         RT_NULL,
                         g_rtpa_motion_stack,
                         sizeof(g_rtpa_motion_stack),
                         RTPA_MOTION_THREAD_PRIORITY,
                         10);
    if (ret != RT_EOK)
    {
        rt_kprintf("rtpa_app: motion thread init failed %d\n", ret);
        if (first_error == RT_EOK)
        {
            first_error = ret;
        }
    }
    else
    {
        motion_ready = RT_TRUE;
    }

    ret = rt_thread_init(&g_rtpa_msh_thread,
                         "rtpa_msh",
                         rtpa_msh_thread_entry,
                         RT_NULL,
                         g_rtpa_msh_stack,
                         sizeof(g_rtpa_msh_stack),
                         RTPA_MSH_THREAD_PRIORITY,
                         10);
    if (ret != RT_EOK)
    {
        rt_kprintf("rtpa_app: msh thread init failed %d\n", ret);
        return ret;
    }

    if (stepper_ready)
    {
        ret = rt_thread_startup(&g_rtpa_stepper_thread);
        if (ret != RT_EOK)
        {
            rt_kprintf("rtpa_app: stepper thread startup failed %d\n", ret);
            if (first_error == RT_EOK)
            {
                first_error = ret;
            }
        }
    }

    if (RTPA_ENABLE_GIMBAL_THREAD && gimbal_ready)
    {
        ret = rt_thread_startup(&g_rtpa_gimbal_thread);
        if (ret != RT_EOK)
        {
            rt_kprintf("rtpa_app: gimbal thread startup failed %d\n", ret);
            if (first_error == RT_EOK)
            {
                first_error = ret;
            }
        }
    }

    if (motion_ready)
    {
        ret = rt_thread_startup(&g_rtpa_motion_thread);
        if (ret != RT_EOK)
        {
            rt_kprintf("rtpa_app: motion thread startup failed %d\n", ret);
            if (first_error == RT_EOK)
            {
                first_error = ret;
            }
            motion_ready = RT_FALSE;
        }
    }

    ret = rt_thread_startup(&g_rtpa_msh_thread);
    if (ret != RT_EOK)
    {
        rt_kprintf("rtpa_app: msh thread startup failed %d\n", ret);
        return ret;
    }

    g_rtpa_started = RT_TRUE;
    rt_kprintf("rtpa_app: started first_error=%d stepper=%u gimbal=%u linkage=%u\n",
               first_error,
               stepper_ready ? 1U : 0U,
               gimbal_ready ? 1U : 0U,
               motion_ready ? 1U : 0U);

    return first_error;
}
