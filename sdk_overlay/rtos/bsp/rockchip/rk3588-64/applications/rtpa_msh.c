/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <rtthread.h>
#include <rthw.h>
#include <msh.h>

#include "rtpa_msh.h"
#include "rtpa_shm.h"

#define RTPA_MSH_DEFAULT_TIMEOUT_MS 5000U

static console_hook g_prev_console_hook = RT_NULL;
static volatile rt_bool_t g_capture_active = RT_FALSE;
static volatile rt_bool_t g_hook_active = RT_FALSE;
static rt_thread_t g_capture_thread = RT_NULL;
static struct rtpa_msh_block *g_capture_block = RT_NULL;
static volatile rt_uint8_t *g_capture_output = RT_NULL;
static volatile rt_uint8_t *g_console_output = RT_NULL;
static rt_bool_t g_msh_inited = RT_FALSE;

static void rtpa_msh_append_console_log(const char *str)
{
    struct rtpa_msh_block *block = rtpa_msh_block();
    rt_size_t len;
    rt_uint32_t size;
    rt_uint32_t write;
    rt_size_t i;

    if ((block == RT_NULL) || (g_console_output == RT_NULL) || (str == RT_NULL))
    {
        return;
    }

    size = block->console_size;
    if ((size == 0U) || (block->console_offset == 0U))
    {
        return;
    }

    len = rt_strlen(str);
    write = block->console_write;
    for (i = 0; i < len; i++)
    {
        g_console_output[write % size] = (rt_uint8_t)str[i];
        write++;
    }
    block->console_write = write;
    if (len > size)
    {
        block->console_dropped += (rt_uint32_t)(len - size);
    }
}

static void rtpa_msh_append_output(const char *str)
{
    struct rtpa_msh_block *block = g_capture_block;
    rt_size_t len;
    rt_uint32_t pos;
    rt_uint32_t room;
    rt_uint32_t copy_len;

    if ((!g_capture_active) || (block == RT_NULL) ||
        (g_capture_output == RT_NULL) || (str == RT_NULL))
    {
        return;
    }

    len = rt_strlen(str);
    if (len == 0)
    {
        return;
    }

    pos = block->output_len;
    if ((block->output_size == 0U) || (pos >= (block->output_size - 1U)))
    {
        block->truncated = 1U;
        block->flags |= RTPA_MSH_FLAG_TRUNCATED;
        return;
    }

    room = (block->output_size - 1U) - pos;
    copy_len = (len > room) ? room : (rt_uint32_t)len;
    rt_memcpy((void *)(g_capture_output + pos), str, copy_len);
    pos += copy_len;
    g_capture_output[pos] = '\0';
    block->output_len = pos;

    if (copy_len < len)
    {
        block->truncated = 1U;
        block->flags |= RTPA_MSH_FLAG_TRUNCATED;
    }
}

static void rtpa_msh_console_hook(const char *str, int flush)
{
    rt_base_t level;
    rt_bool_t capture_this_thread;

    level = rt_hw_interrupt_disable();
    if (g_hook_active)
    {
        rt_hw_interrupt_enable(level);
        return;
    }
    g_hook_active = RT_TRUE;
    rt_hw_interrupt_enable(level);

    if (g_prev_console_hook != RT_NULL)
    {
        g_prev_console_hook(str, flush);
    }
    rtpa_msh_append_console_log(str);

    capture_this_thread = (g_capture_active &&
                           (g_capture_thread != RT_NULL) &&
                           (rt_thread_self() == g_capture_thread));
    if (!capture_this_thread)
    {
        level = rt_hw_interrupt_disable();
        g_hook_active = RT_FALSE;
        rt_hw_interrupt_enable(level);
        return;
    }

    level = rt_hw_interrupt_disable();
    rtpa_msh_append_output(str);
    g_hook_active = RT_FALSE;
    rt_hw_interrupt_enable(level);
}

static void rtpa_msh_finish(struct rtpa_msh_block *block,
                            rt_uint32_t seq,
                            rt_uint32_t status,
                            rt_int32_t result,
                            rt_uint32_t error)
{
    block->result = result;
    block->last_error = error;
    block->finished_tick = rt_tick_get();
    block->status = status;
    rtpa_shm_barrier();
    block->ack = seq;
    rtpa_shm_barrier();
}

static rt_uint32_t rtpa_msh_command_len(volatile rt_uint8_t *cmd, rt_uint32_t max_len)
{
    rt_uint32_t i;

    for (i = 0; i < max_len; i++)
    {
        if (cmd[i] == '\0')
        {
            break;
        }
    }

    return i;
}

void rtpa_msh_poll(void)
{
    struct rtpa_msh_block *block = rtpa_msh_block();
    char local_cmd[RTPA_MSH_CMD_MAX];
    rt_uint32_t seq;
    rt_uint32_t cmd_len;
    rt_int32_t result;

    if (block == RT_NULL)
    {
        return;
    }

    block->heartbeat++;
    seq = block->seq;
    if ((seq == block->ack) || (block->status == RTPA_MSH_STATUS_BUSY))
    {
        return;
    }

    cmd_len = block->cmd_len;
    if (cmd_len == 0U)
    {
        cmd_len = rtpa_msh_command_len(block->cmd, RTPA_MSH_CMD_MAX);
    }

    if ((cmd_len == 0U) || (cmd_len >= RTPA_MSH_CMD_MAX))
    {
        block->flags = 0U;
        block->output_len = 0U;
        block->truncated = 0U;
        if (g_capture_output != RT_NULL)
        {
            g_capture_output[0] = '\0';
        }
        rtpa_msh_finish(block, seq, RTPA_MSH_STATUS_ERROR, -RT_EINVAL, RT_EINVAL);
        return;
    }

    rt_memset(local_cmd, 0, sizeof(local_cmd));
    rt_memcpy(local_cmd, (const void *)block->cmd, cmd_len);
    local_cmd[cmd_len] = '\0';

    block->status = RTPA_MSH_STATUS_BUSY;
    block->result = 0;
    block->flags = 0U;
    block->output_len = 0U;
    block->truncated = 0U;
    block->started_tick = rt_tick_get();
    block->finished_tick = 0U;
    if (block->timeout_ms == 0U)
    {
        block->timeout_ms = RTPA_MSH_DEFAULT_TIMEOUT_MS;
    }
    if (g_capture_output != RT_NULL)
    {
        rt_memset((void *)g_capture_output, 0, block->output_size);
    }
    rtpa_shm_barrier();

    g_capture_block = block;
    g_capture_thread = rt_thread_self();
    g_capture_active = RT_TRUE;
    result = msh_exec(local_cmd, rt_strlen(local_cmd));
    g_capture_active = RT_FALSE;
    g_capture_thread = RT_NULL;
    g_capture_block = RT_NULL;

    rtpa_msh_finish(block, seq, RTPA_MSH_STATUS_DONE, result, 0U);
}

int rtpa_msh_init(void)
{
    struct rtpa_shm_header *header = rtpa_shm_header();
    struct rtpa_msh_block *block = rtpa_msh_block();

    if ((header == RT_NULL) || (block == RT_NULL))
    {
        return -RT_EINVAL;
    }

    if (g_msh_inited)
    {
        return RT_EOK;
    }

    g_capture_output = (volatile rt_uint8_t *)((rt_uint8_t *)header + RTPA_MSH_OUTPUT_OFFSET);
    g_console_output = (volatile rt_uint8_t *)((rt_uint8_t *)header + RTPA_MSH_CONSOLE_OFFSET);
    g_prev_console_hook = rt_console_set_output_hook(rtpa_msh_console_hook);
    g_msh_inited = RT_TRUE;
    return RT_EOK;
}
