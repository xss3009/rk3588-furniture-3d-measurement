/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <rtthread.h>
#include <rtdevice.h>
#include <rthw.h>
#include <drivers/can.h>
#include <stdint.h>

#include "rtpa_mks_servo_can.h"

#define RTPA_MKS_CMD_READ_POS        0x31U
#define RTPA_MKS_CMD_READ_IO_STATUS  0x34U
#define RTPA_MKS_CMD_READ_POSITION_ERROR 0x39U
#define RTPA_MKS_CMD_READ_ENABLE_STATUS 0x3AU
#define RTPA_MKS_CMD_READ_RUN_STATUS 0xF1U
#define RTPA_MKS_CMD_WORK_MODE       0x82U
#define RTPA_MKS_CMD_ENABLE          0xF3U
#define RTPA_MKS_CMD_REPLY_MODE      0x8CU
#define RTPA_MKS_CMD_MOVE_REL        0xF4U
#define RTPA_MKS_CMD_MOVE_ABS        0xF5U
#define RTPA_MKS_CMD_EMERGENCY_STOP  0xF7U
#define RTPA_MKS_CMD_MOVE_PULSE_REL  0xFDU
#define RTPA_MKS_CMD_CLEAR_STALL     0x3DU
#define RTPA_MKS_CMD_READ_STALL      0x3EU
#define RTPA_MKS_CMD_HOME            0x91U
#define RTPA_MKS_CMD_SET_HOME_PARAMS 0x90U
#define RTPA_MKS_CMD_SET_HOME_LIMIT  0x94U
#define RTPA_MKS_CMD_SET_ZERO        0x92U
#define RTPA_MKS_CMD_READ_HOME_STAT  0x3BU
#define RTPA_MKS_CMD_READ_VERSION    0x40U
#define RTPA_MKS_CMD_SYNC_ENABLE     0x4AU
#define RTPA_MKS_CMD_SYNC_RUN        0x4BU
#define RTPA_MKS_CMD_REBOOT          0x41U

#define RTPA_MKS_CAN_TIMEOUT_MS      80U
#define RTPA_MKS_CAN_STATUS_TIMEOUT_MS 250U
#define RTPA_MKS_CAN_READ_TIMEOUT_MS 300U
#define RTPA_MKS_MAX_PAYLOAD         8U
#define RTPA_MKS_CAN_TEST_TIMEOUT_MS 500U
#define RTPA_MKS_FIXED_CRC_VALUE     0x6BU
#define RTPA_MKS_DEFAULT_ACCEL       4U
#define RTPA_MKS_CAN_WRITE_RETRIES   12U
#define RTPA_MKS_CAN_MOVE_WRITE_RETRIES 1U
#define RTPA_MKS_F5_ACK_RETRY_LIMIT  3U
#define RTPA_MKS_CAN_HOME_WRITE_RETRIES 3U
#define RTPA_MKS_CAN_WRITE_RETRY_MS  100U
#define RTPA_MKS_SYNC_RUN_GAP_MS     1U
#define RTPA_MKS_HOME_LIMIT_STATUS_TIMEOUT_MS 2000U
#define RTPA_MKS_HOME_LIMIT_READBACK_RETRIES  3U
#define RTPA_MKS_HOME_LIMIT_READBACK_RETRY_MS 500U
#define RTPA_MKS_REPLY_MODE_ACK_ATTEMPTS       2U
#define RTPA_MKS_READ_TIMEOUT_REOPEN_LIMIT 2U
#define RTPA_MKS_READ_TIMEOUT_REOPEN_COOLDOWN_MS 3000U

#define MKS_PRINTF(...) do { if (g_mks_log_enabled) rt_kprintf(__VA_ARGS__); } while (0)

static rt_bool_t g_mks_log_enabled = RT_TRUE;
static rt_uint32_t g_mks_move_accel = RTPA_MKS_DEFAULT_ACCEL;

static rt_device_t g_can_dev = RT_NULL;
static rt_uint32_t g_can_bitrate = 0U;
static rt_uint32_t g_can_mode = RT_CAN_MODE_NORMAL;
static rt_bool_t g_can_mode_valid = RT_FALSE;
static struct rt_mutex g_can_lock;
static rt_bool_t g_can_lock_ready = RT_FALSE;
static rt_uint32_t g_can_generation = 1U;
static rt_uint32_t g_read_position_timeout_streak = 0U;
static rt_tick_t g_last_hard_reopen_tick = 0U;
static rt_uint8_t g_home_event_mask = 0U;

static void rtpa_mks_lock(void)
{
    if (g_can_lock_ready)
    {
        rt_mutex_take(&g_can_lock, RT_WAITING_FOREVER);
    }
}

static void rtpa_mks_unlock(void)
{
    if (g_can_lock_ready)
    {
        rt_mutex_release(&g_can_lock);
    }
}

static void rtpa_mks_bump_can_generation_locked(void)
{
    g_can_generation++;
    if (g_can_generation == 0U)
    {
        g_can_generation = 1U;
    }
}

rt_uint32_t rtpa_mks_servo_can_get_generation(void)
{
    rt_uint32_t generation;

    rtpa_mks_lock();
    generation = g_can_generation;
    rtpa_mks_unlock();
    return generation;
}

int rtpa_mks_servo_can_transaction_begin(void)
{
    rt_err_t ret;

    if (!g_can_lock_ready)
    {
        ret = rt_mutex_init(&g_can_lock, "mks_can", RT_IPC_FLAG_FIFO);
        if (ret != RT_EOK)
        {
            return ret;
        }
        g_can_lock_ready = RT_TRUE;
    }

    return rt_mutex_take(&g_can_lock, RT_WAITING_FOREVER);
}

void rtpa_mks_servo_can_transaction_end(void)
{
    if (g_can_lock_ready)
    {
        (void)rt_mutex_release(&g_can_lock);
    }
}

void rtpa_mks_servo_can_set_log_enabled(rt_bool_t enabled)
{
    g_mks_log_enabled = enabled;
}

static rt_err_t rtpa_mks_set_can_mode_locked(rt_uint32_t mode)
{
    rt_err_t ret;

    if (g_can_dev == RT_NULL)
    {
        return -RT_ENOSYS;
    }

    if (g_can_mode_valid && (g_can_mode == mode))
    {
        return RT_EOK;
    }

    rtpa_mks_bump_can_generation_locked();
    ret = rt_device_control(g_can_dev, RT_CAN_CMD_SET_MODE, (void *)(uintptr_t)mode);
    if (ret == RT_EOK)
    {
        g_can_mode = mode;
        g_can_mode_valid = RT_TRUE;
    }

    return ret;
}

static int rtpa_mks_to_can_baud(rt_uint32_t bitrate, rt_uint32_t *baud)
{
    if (bitrate == 0U)
    {
        *baud = CAN500kBaud;
        return RT_EOK;
    }
    if (bitrate == RTPA_MKS_CAN_BITRATE_125K)
    {
        *baud = CAN125kBaud;
        return RT_EOK;
    }
    if (bitrate == RTPA_MKS_MAX_BITRATE)
    {
        *baud = CAN1MBaud;
        return RT_EOK;
    }
    if (bitrate == RTPA_MKS_LOW_BITRATE)
    {
        *baud = CAN250kBaud;
        return RT_EOK;
    }
    if (bitrate == RTPA_MKS_DEFAULT_BITRATE)
    {
        *baud = CAN500kBaud;
        return RT_EOK;
    }

    return -RT_EINVAL;
}

rt_uint8_t rtpa_mks_checksum(rt_uint32_t can_id, const rt_uint8_t *payload, rt_uint32_t len)
{
    rt_uint32_t i;
    rt_uint32_t sum = can_id & 0xFFU;

    for (i = 0; i < len; i++)
    {
        sum += payload[i];
    }

    return (rt_uint8_t)(sum & 0xFFU);
}

static void rtpa_mks_put_i24(rt_uint8_t *out, rt_int32_t value)
{
    rt_uint32_t raw = (rt_uint32_t)value & 0xFFFFFFU;

    out[0] = (rt_uint8_t)((raw >> 16) & 0xFFU);
    out[1] = (rt_uint8_t)((raw >> 8) & 0xFFU);
    out[2] = (rt_uint8_t)(raw & 0xFFU);
}

static rt_int64_t rtpa_mks_get_i48(const rt_uint8_t *in)
{
    rt_uint64_t raw = ((rt_uint64_t)in[0] << 40) |
                      ((rt_uint64_t)in[1] << 32) |
                      ((rt_uint64_t)in[2] << 24) |
                      ((rt_uint64_t)in[3] << 16) |
                      ((rt_uint64_t)in[4] << 8) |
                      (rt_uint64_t)in[5];

    if ((raw & 0x800000000000ULL) != 0ULL)
    {
        raw |= 0xFFFF000000000000ULL;
    }

    return (rt_int64_t)raw;
}

static void rtpa_mks_poll_can_rx(void)
{
    struct rt_can_status status;

    if (g_can_dev != RT_NULL)
    {
        rt_device_control(g_can_dev, RT_CAN_CMD_GET_STATUS, &status);
    }
}

static void rtpa_mks_prepare_rx_msg(struct rt_can_msg *msg)
{
    rt_memset(msg, 0, sizeof(*msg));
    msg->hdr = -1;
}

static void rtpa_mks_capture_home_event_locked(const struct rt_can_msg *msg)
{
    if ((msg == RT_NULL) || (msg->id != 2U) || (msg->len != 3U) ||
        (msg->data[0] != RTPA_MKS_CMD_HOME) || (msg->data[1] > 2U) ||
        (rtpa_mks_checksum(msg->id, msg->data, msg->len - 1U) !=
         msg->data[msg->len - 1U]))
    {
        return;
    }

    g_home_event_mask |= (rt_uint8_t)(1U << msg->data[1]);
    MKS_PRINTF("mks home event latched status=%u\n",
               (unsigned)msg->data[1]);
}

static void rtpa_mks_drain_rx_locked(void)
{
    struct rt_can_msg rxmsg;

    if (g_can_dev == RT_NULL)
    {
        return;
    }

    rtpa_mks_poll_can_rx();
    rtpa_mks_prepare_rx_msg(&rxmsg);
    while (rt_device_read(g_can_dev, 0, &rxmsg, sizeof(rxmsg)) == sizeof(rxmsg))
    {
        rtpa_mks_capture_home_event_locked(&rxmsg);
        rtpa_mks_poll_can_rx();
        rtpa_mks_prepare_rx_msg(&rxmsg);
    }
}

static void rtpa_mks_print_can_status(const char *tag)
{
    struct rt_can_status status;

    if (g_can_dev == RT_NULL)
    {
        return;
    }

    rt_memset(&status, 0, sizeof(status));
    if (rt_device_control(g_can_dev, RT_CAN_CMD_GET_STATUS, &status) == RT_EOK)
    {
        MKS_PRINTF("mks can %s: rx=%u tx=%u drop_rx=%u drop_tx=%u rxerr=%u txerr=%u err=0x%x\n",
                   tag,
                   (unsigned)status.rcvpkg,
                   (unsigned)status.sndpkg,
                   (unsigned)status.dropedrcvpkg,
                   (unsigned)status.dropedsndpkg,
                   (unsigned)status.rcverrcnt,
                   (unsigned)status.snderrcnt,
                   (unsigned)status.errcode);
    }
}

static void rtpa_mks_print_can_fifo(const char *tag)
{
    struct rt_can_device *can;
    struct rt_can_rx_fifo *rx_fifo;
    rt_base_t level;
    rt_uint32_t used;
    rt_uint32_t free_count;

    if (g_can_dev == RT_NULL)
    {
        return;
    }

    can = (struct rt_can_device *)g_can_dev;
    rx_fifo = (struct rt_can_rx_fifo *)can->can_rx;
    if (rx_fifo == RT_NULL)
    {
        MKS_PRINTF("mks can %s fifo: rx_fifo=null open=0x%x ref=%u\n",
                   tag,
                   (unsigned)g_can_dev->open_flag,
                   (unsigned)g_can_dev->ref_count);
        return;
    }

    level = rt_hw_interrupt_disable();
    used = rt_list_len(&rx_fifo->uselist);
    free_count = rx_fifo->freenumbers;
    rt_hw_interrupt_enable(level);

    MKS_PRINTF("mks can %s fifo: used=%u free=%u open=0x%x ref=%u\n",
               tag,
               (unsigned)used,
               (unsigned)free_count,
               (unsigned)g_can_dev->open_flag,
               (unsigned)g_can_dev->ref_count);
}

static void rtpa_mks_print_can_msg(const char *tag, const struct rt_can_msg *msg)
{
    MKS_PRINTF("mks can %s: id=0x%x ide=%u rtr=%u len=%u hdr=%d fd=%u brs=%u data=%02x %02x %02x %02x %02x %02x %02x %02x\n",
               tag,
               (unsigned)msg->id,
               (unsigned)msg->ide,
               (unsigned)msg->rtr,
               (unsigned)msg->len,
               (int)msg->hdr,
#ifdef RT_CAN_USING_CANFD
               (unsigned)msg->fd_frame,
               (unsigned)msg->brs,
#else
               0U,
               0U,
#endif
               (unsigned)msg->data[0],
               (unsigned)msg->data[1],
               (unsigned)msg->data[2],
               (unsigned)msg->data[3],
               (unsigned)msg->data[4],
               (unsigned)msg->data[5],
               (unsigned)msg->data[6],
               (unsigned)msg->data[7]);
}

static rt_bool_t rtpa_mks_should_log_tx(rt_uint8_t cmd)
{
    return ((cmd == RTPA_MKS_CMD_READ_RUN_STATUS) ||
            (cmd == RTPA_MKS_CMD_READ_VERSION) ||
            (cmd == RTPA_MKS_CMD_ENABLE) ||
            (cmd == RTPA_MKS_CMD_WORK_MODE) ||
            (cmd == RTPA_MKS_CMD_REPLY_MODE) ||
            (cmd == RTPA_MKS_CMD_MOVE_REL) ||
            (cmd == RTPA_MKS_CMD_MOVE_ABS) ||
            (cmd == RTPA_MKS_CMD_EMERGENCY_STOP) ||
            (cmd == RTPA_MKS_CMD_CLEAR_STALL) ||
            (cmd == RTPA_MKS_CMD_HOME) ||
            (cmd == RTPA_MKS_CMD_SET_HOME_PARAMS) ||
            (cmd == RTPA_MKS_CMD_SET_HOME_LIMIT) ||
            (cmd == RTPA_MKS_CMD_SET_ZERO) ||
            (cmd == RTPA_MKS_CMD_SYNC_ENABLE) ||
            (cmd == RTPA_MKS_CMD_SYNC_RUN) ||
            (cmd == RTPA_MKS_CMD_REBOOT)) ? RT_TRUE : RT_FALSE;
}

static rt_bool_t rtpa_mks_is_position_move_cmd(rt_uint8_t cmd)
{
    return ((cmd == RTPA_MKS_CMD_MOVE_REL) ||
            (cmd == RTPA_MKS_CMD_MOVE_ABS)) ? RT_TRUE : RT_FALSE;
}

static rt_uint32_t rtpa_mks_write_retries_for_cmd(rt_uint8_t cmd)
{
    if (cmd == RTPA_MKS_CMD_SET_HOME_LIMIT)
    {
        return 1U;
    }
    if (rtpa_mks_is_position_move_cmd(cmd))
    {
        return RTPA_MKS_CAN_MOVE_WRITE_RETRIES;
    }
    if (cmd == RTPA_MKS_CMD_HOME)
    {
        return RTPA_MKS_CAN_HOME_WRITE_RETRIES;
    }

    return RTPA_MKS_CAN_WRITE_RETRIES;
}

static rt_uint32_t rtpa_mks_status_timeout_for_cmd(rt_uint8_t cmd)
{
    if ((cmd == RTPA_MKS_CMD_MOVE_REL) ||
        (cmd == RTPA_MKS_CMD_MOVE_ABS) ||
        (cmd == RTPA_MKS_CMD_HOME))
    {
        return 300U;
    }
    if ((cmd == RTPA_MKS_CMD_SET_HOME_PARAMS) ||
        (cmd == RTPA_MKS_CMD_SET_HOME_LIMIT))
    {
        return RTPA_MKS_CAN_READ_TIMEOUT_MS;
    }

    return RTPA_MKS_CAN_STATUS_TIMEOUT_MS;
}

static rt_err_t rtpa_mks_hard_reopen_locked(rt_uint32_t baud, const char *tag)
{
    rt_err_t ret;
    rt_err_t config_ret = RT_EOK;

    if (g_can_dev == RT_NULL)
    {
        return -RT_ENOSYS;
    }
    if (g_can_dev->ref_count != 1U)
    {
        MKS_PRINTF("mks can hard-reopen refused: ref=%u open=0x%x\n",
                   (unsigned)g_can_dev->ref_count,
                   (unsigned)g_can_dev->open_flag);
        return -RT_EBUSY;
    }

    rtpa_mks_bump_can_generation_locked();
    rtpa_mks_drain_rx_locked();
    ret = rt_device_close(g_can_dev);
    if (ret != RT_EOK)
    {
        MKS_PRINTF("mks can hard-reopen close failed ret=%d ref=%u open=0x%x\n",
                   ret,
                   (unsigned)g_can_dev->ref_count,
                   (unsigned)g_can_dev->open_flag);
        return ret;
    }

    g_can_bitrate = 0U;
    g_can_mode_valid = RT_FALSE;

#ifdef RT_CAN_USING_CANFD
    config_ret = rt_device_control(g_can_dev, RT_CAN_CMD_SET_CANFD, (void *)(uintptr_t)0U);
    if (config_ret != RT_EOK)
    {
        goto reopen_device;
    }
#endif
    config_ret = rt_device_control(g_can_dev, RT_CAN_CMD_SET_BAUD, (void *)(uintptr_t)baud);
    if (config_ret != RT_EOK)
    {
        goto reopen_device;
    }

    g_can_bitrate = baud;
    config_ret = rtpa_mks_set_can_mode_locked(RT_CAN_MODE_NORMAL);

reopen_device:
    rt_thread_mdelay(2);
    ret = rt_device_open(g_can_dev, RT_DEVICE_FLAG_INT_RX | RT_DEVICE_FLAG_INT_TX);
    if (ret != RT_EOK)
    {
        MKS_PRINTF("mks can hard-reopen open failed ret=%d ref=%u open=0x%x\n",
                   ret,
                   (unsigned)g_can_dev->ref_count,
                   (unsigned)g_can_dev->open_flag);
        return ret;
    }
    if (config_ret != RT_EOK)
    {
        MKS_PRINTF("mks can hard-reopen configure failed ret=%d\n", config_ret);
        return config_ret;
    }

    rt_thread_mdelay(2);
    rtpa_mks_drain_rx_locked();
    g_last_hard_reopen_tick = rt_tick_get();
    if (tag != RT_NULL)
    {
        rtpa_mks_print_can_status(tag);
        rtpa_mks_print_can_fifo(tag);
    }
    return RT_EOK;
}

static rt_err_t rtpa_mks_recover_can_locked(const char *tag)
{
    rt_err_t ret;

    if (g_can_dev == RT_NULL)
    {
        return -RT_ENOSYS;
    }

    rtpa_mks_bump_can_generation_locked();
#ifdef RT_CAN_USING_CANFD
    (void)rt_device_control(g_can_dev, RT_CAN_CMD_SET_CANFD, (void *)(uintptr_t)0U);
#endif
    if (g_can_bitrate != 0U)
    {
        (void)rt_device_control(g_can_dev, RT_CAN_CMD_SET_BAUD, (void *)(uintptr_t)g_can_bitrate);
    }

    g_can_mode_valid = RT_FALSE;
    ret = rtpa_mks_set_can_mode_locked(RT_CAN_MODE_NORMAL);
    if (ret == RT_EOK)
    {
        rtpa_mks_drain_rx_locked();
        if (tag != RT_NULL)
        {
            rtpa_mks_print_can_status(tag);
            rtpa_mks_print_can_fifo(tag);
        }
    }
    return ret;
}

static int rtpa_mks_send_checked_once_locked(rt_uint32_t node_id,
                                             rt_uint8_t *payload,
                                             rt_uint32_t payload_without_sum)
{
    struct rt_can_msg msg;
    rt_size_t written;
    rt_uint32_t len;

    if ((g_can_dev == RT_NULL) || (payload == RT_NULL) ||
        (payload_without_sum >= RTPA_MKS_MAX_PAYLOAD))
    {
        return -RT_EINVAL;
    }

    payload[payload_without_sum] =
        rtpa_mks_checksum(node_id, payload, payload_without_sum);
    len = payload_without_sum + 1U;
    rt_memset(&msg, 0, sizeof(msg));
    msg.id = node_id;
    msg.ide = RT_CAN_STDID;
    msg.rtr = RT_CAN_DTR;
    msg.len = len;
    rt_memcpy(msg.data, payload, len);
    rtpa_mks_print_can_msg("diag-tx-once", &msg);

    written = rt_device_write(g_can_dev, 0, &msg, sizeof(msg));
    if (written != sizeof(msg))
    {
        MKS_PRINTF("mks diagnostic write failed without recovery: id=%u cmd=0x%02x written=%u\n",
                   (unsigned)node_id,
                   (unsigned)payload[0],
                   (unsigned)written);
        return -RT_ERROR;
    }

    return RT_EOK;
}

static int rtpa_mks_write_frame(rt_uint32_t node_id, const rt_uint8_t *payload, rt_uint32_t len)
{
    struct rt_can_msg msg;
    rt_size_t written = 0U;
    rt_uint32_t attempt;
    rt_uint32_t max_attempts;

    if ((g_can_dev == RT_NULL) || (payload == RT_NULL) || (len == 0U) || (len > RTPA_MKS_MAX_PAYLOAD))
    {
        return -RT_EINVAL;
    }

    rt_memset(&msg, 0, sizeof(msg));
    msg.id = node_id;
    msg.ide = RT_CAN_STDID;
    msg.rtr = RT_CAN_DTR;
    msg.len = len;
    rt_memcpy(msg.data, payload, len);

    if (rtpa_mks_should_log_tx(payload[0]))
    {
        rtpa_mks_print_can_msg("tx", &msg);
    }

    max_attempts = rtpa_mks_write_retries_for_cmd(payload[0]);
    for (attempt = 0U; attempt < max_attempts; attempt++)
    {
        written = rt_device_write(g_can_dev, 0, &msg, sizeof(msg));
        if (written == sizeof(msg))
        {
            if (attempt > 0U)
            {
                MKS_PRINTF("mks can write retry ok: id=%u cmd=0x%02x attempt=%u\n",
                           (unsigned)node_id,
                           (unsigned)payload[0],
                           (unsigned)(attempt + 1U));
            }
            return RT_EOK;
        }

        if ((attempt + 1U) < max_attempts)
        {
            if ((attempt == 0U) || ((attempt + 1U) == (max_attempts / 2U)))
            {
                (void)rtpa_mks_recover_can_locked("write-recover");
            }
            rtpa_mks_poll_can_rx();
            rt_thread_mdelay(RTPA_MKS_CAN_WRITE_RETRY_MS);
        }
    }

    MKS_PRINTF("mks can write failed: id=%u cmd=0x%02x written=%u\n",
               (unsigned)node_id,
               (unsigned)payload[0],
               (unsigned)written);
    if (rtpa_mks_is_position_move_cmd(payload[0]))
    {
        MKS_PRINTF("mks can motion write completion uncertain: id=%u cmd=0x%02x, verify by feedback\n",
                   (unsigned)node_id,
                   (unsigned)payload[0]);
        rtpa_mks_print_can_status("write-uncertain");
        return RT_EOK;
    }
    rtpa_mks_print_can_status("write-fail");
    (void)rtpa_mks_recover_can_locked("write-fail-recover");
    return -RT_ERROR;
}

static rt_size_t rtpa_mks_thread_stack_used(rt_thread_t thread)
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

static void rtpa_mks_log_read_timeout_context(rt_uint32_t node_id,
                                              rt_uint8_t cmd,
                                              rt_uint32_t timeout_ms)
{
    rt_thread_t self = rt_thread_self();
    rt_uint8_t timer_type = RT_Object_Class_Null;
    rt_size_t stack_used = 0U;
    rt_size_t stack_size = 0U;
    char thread_name[RT_NAME_MAX + 1] = "none";

    if (self != RT_NULL)
    {
        timer_type = rt_object_get_type((rt_object_t)&self->thread_timer);
        stack_used = rtpa_mks_thread_stack_used(self);
        stack_size = self->stack_size;
        rt_memcpy(thread_name, self->name, RT_NAME_MAX);
        thread_name[RT_NAME_MAX] = '\0';
    }

    MKS_PRINTF("mks read timeout context: id=%u cmd=0x%02x timeout_ms=%u thread=%s self=%p timer_type=%u stack_used=%u/%u\n",
               (unsigned)node_id,
               (unsigned)cmd,
               (unsigned)timeout_ms,
               thread_name,
               self,
               (unsigned)timer_type,
               (unsigned)stack_used,
               (unsigned)stack_size);
}

static int rtpa_mks_wait_next_tick(void)
{
    rt_thread_t self = rt_thread_self();

    if ((self == RT_NULL) || (rt_interrupt_get_nest() != 0U))
    {
        MKS_PRINTF("mks wait rejected: no thread context self=%p nest=%u\n",
                   self,
                   (unsigned)rt_interrupt_get_nest());
        return -RT_EINVAL;
    }

    if (rt_object_get_type((rt_object_t)&self->thread_timer) != RT_Object_Class_Timer)
    {
        MKS_PRINTF("mks wait rejected: invalid thread timer self=%p type=%u\n",
                   self,
                   (unsigned)rt_object_get_type((rt_object_t)&self->thread_timer));
        return -RT_ERROR;
    }

    return rt_thread_delay(1);
}

static int rtpa_mks_read_frame(rt_uint32_t node_id, rt_uint8_t cmd,
                               rt_uint8_t min_len,
                               struct rt_can_msg *msg, rt_uint32_t timeout_ms)
{
    rt_tick_t start = rt_tick_get();
    rt_tick_t timeout = rt_tick_from_millisecond(timeout_ms);
    int wait_ret;

    while ((rt_tick_t)(rt_tick_get() - start) < timeout)
    {
        rtpa_mks_poll_can_rx();
        rtpa_mks_prepare_rx_msg(msg);
        if (rt_device_read(g_can_dev, 0, msg, sizeof(*msg)) == sizeof(*msg))
        {
            rtpa_mks_capture_home_event_locked(msg);
            if ((msg->id == node_id) && (msg->len >= min_len) && (msg->data[0] == cmd))
            {
                return RT_EOK;
            }
        }
        wait_ret = rtpa_mks_wait_next_tick();
        if (wait_ret != RT_EOK)
        {
            return wait_ret;
        }
    }

    rtpa_mks_log_read_timeout_context(node_id, cmd, timeout_ms);
    return -RT_ETIMEOUT;
}

static int rtpa_mks_send_checked(rt_uint32_t node_id, rt_uint8_t *payload, rt_uint32_t payload_without_sum)
{
    if (payload_without_sum >= RTPA_MKS_MAX_PAYLOAD)
    {
        return -RT_EINVAL;
    }

    payload[payload_without_sum] = rtpa_mks_checksum(node_id, payload, payload_without_sum);
    return rtpa_mks_write_frame(node_id, payload, payload_without_sum + 1U);
}

static int rtpa_mks_send_checked_with_status(rt_uint32_t node_id,
                                             rt_uint8_t *payload,
                                             rt_uint32_t payload_without_sum,
                                             rt_uint8_t *status_out,
                                             const char *tag)
{
    struct rt_can_msg rxmsg;
    int ret;

    rtpa_mks_drain_rx_locked();
    ret = rtpa_mks_send_checked(node_id, payload, payload_without_sum);
    if (ret != RT_EOK)
    {
        return ret;
    }

    rtpa_mks_prepare_rx_msg(&rxmsg);
    ret = rtpa_mks_read_frame(node_id,
                              payload[0],
                              3U,
                              &rxmsg,
                              rtpa_mks_status_timeout_for_cmd(payload[0]));
    if (ret != RT_EOK)
    {
        MKS_PRINTF("mks %s: no status reply for cmd=0x%02x\n",
                   tag,
                   (unsigned)payload[0]);
        if (rtpa_mks_is_position_move_cmd(payload[0]) ||
            (payload[0] == RTPA_MKS_CMD_HOME))
        {
            MKS_PRINTF("mks %s: motion command rejected because start ACK is missing\n",
                       tag);
            return ret;
        }
        (void)rtpa_mks_recover_can_locked("status-read-timeout");
        return ret;
    }

    if (rxmsg.len < 3U)
    {
        MKS_PRINTF("mks %s: short status reply for cmd=0x%02x len=%u\n",
                   tag,
                   (unsigned)payload[0],
                   (unsigned)rxmsg.len);
        return -RT_EINVAL;
    }

    if (rtpa_mks_checksum(node_id, rxmsg.data, rxmsg.len - 1U) != rxmsg.data[rxmsg.len - 1U])
    {
        MKS_PRINTF("mks %s: bad status checksum cmd=0x%02x len=%u\n",
                   tag,
                   (unsigned)payload[0],
                   (unsigned)rxmsg.len);
        rtpa_mks_print_can_msg(tag, &rxmsg);
        return -RT_EINVAL;
    }

    if (status_out != RT_NULL)
    {
        *status_out = rxmsg.data[1];
    }
    rtpa_mks_print_can_msg(tag, &rxmsg);
    return RT_EOK;
}

static int rtpa_mks_verify_home_limit_readback_locked(rt_uint32_t node_id,
                                                      const rt_uint8_t *write_payload,
                                                      rt_uint8_t *status_out)
{
    rt_uint8_t read_payload[3];
    struct rt_can_msg rxmsg;
    rt_uint32_t frame_attempt;
    int ret;

    if (write_payload == RT_NULL)
    {
        return -RT_EINVAL;
    }

    read_payload[0] = 0x00U;
    read_payload[1] = RTPA_MKS_CMD_SET_HOME_LIMIT;

    rtpa_mks_drain_rx_locked();
    ret = rtpa_mks_send_checked(node_id, read_payload, 2U);
    if (ret != RT_EOK)
    {
        return ret;
    }

    for (frame_attempt = 0U; frame_attempt < 3U; frame_attempt++)
    {
        rtpa_mks_prepare_rx_msg(&rxmsg);
        ret = rtpa_mks_read_frame(node_id,
                                  RTPA_MKS_CMD_SET_HOME_LIMIT,
                                  3U,
                                  &rxmsg,
                                  RTPA_MKS_HOME_LIMIT_STATUS_TIMEOUT_MS);
        if (ret != RT_EOK)
        {
            return ret;
        }

        if (rxmsg.len == 3U)
        {
            MKS_PRINTF("mks home-limit-readback: ignored delayed status frame status=%u\n",
                       (unsigned)rxmsg.data[1]);
            continue;
        }
        if (rxmsg.len != 8U)
        {
            MKS_PRINTF("mks home-limit-readback: unexpected dlc=%u\n",
                       (unsigned)rxmsg.len);
            rtpa_mks_print_can_msg("home-limit-readback", &rxmsg);
            return -RT_EINVAL;
        }
        if (rtpa_mks_checksum(node_id, rxmsg.data, rxmsg.len - 1U) !=
            rxmsg.data[rxmsg.len - 1U])
        {
            MKS_PRINTF("mks home-limit-readback: bad checksum\n");
            rtpa_mks_print_can_msg("home-limit-readback", &rxmsg);
            return -RT_EINVAL;
        }
        if (rt_memcmp(&rxmsg.data[1], &write_payload[1], 6U) != 0)
        {
            MKS_PRINTF("mks home-limit-readback: persisted values do not match request\n");
            rtpa_mks_print_can_msg("home-limit-readback", &rxmsg);
            return -RT_ERROR;
        }

        if (status_out != RT_NULL)
        {
            *status_out = 1U;
        }
        rtpa_mks_print_can_msg("home-limit-readback-verified", &rxmsg);
        return RT_EOK;
    }

    return -RT_ETIMEOUT;
}

static int rtpa_mks_send_home_limit_checked(rt_uint32_t node_id,
                                            rt_uint8_t *payload,
                                            rt_uint32_t payload_without_sum,
                                            rt_uint8_t *status_out)
{
    struct rt_can_msg rxmsg;
    rt_uint32_t attempt;
    int ret;

    /* v1.0.9 can retain a valid 0x94 configuration but reject a duplicate
     * write while its internal protection state is settling. Reuse a
     * matching persisted configuration before issuing another write. */
    ret = rtpa_mks_verify_home_limit_readback_locked(node_id,
                                                     payload,
                                                     status_out);
    if (ret == RT_EOK)
    {
        MKS_PRINTF("mks home-limit-status: persisted 0x94 already matches; skip write\n");
        return RT_EOK;
    }

    rtpa_mks_drain_rx_locked();
    ret = rtpa_mks_send_checked(node_id, payload, payload_without_sum);
    if (ret != RT_EOK)
    {
        return ret;
    }

    rtpa_mks_prepare_rx_msg(&rxmsg);
    ret = rtpa_mks_read_frame(node_id,
                              RTPA_MKS_CMD_SET_HOME_LIMIT,
                              3U,
                              &rxmsg,
                              RTPA_MKS_HOME_LIMIT_STATUS_TIMEOUT_MS);
    if (ret == RT_EOK)
    {
        if (rxmsg.len != 3U)
        {
            MKS_PRINTF("mks home-limit-status: unexpected dlc=%u\n",
                       (unsigned)rxmsg.len);
            rtpa_mks_print_can_msg("home-limit-status", &rxmsg);
            ret = -RT_EINVAL;
        }
        else if (rtpa_mks_checksum(node_id, rxmsg.data, rxmsg.len - 1U) !=
                 rxmsg.data[rxmsg.len - 1U])
        {
            MKS_PRINTF("mks home-limit-status: bad checksum len=%u\n",
                       (unsigned)rxmsg.len);
            rtpa_mks_print_can_msg("home-limit-status", &rxmsg);
            ret = -RT_EINVAL;
        }
        else
        {
            if (status_out != RT_NULL)
            {
                *status_out = rxmsg.data[1];
            }
            rtpa_mks_print_can_msg("home-limit-status", &rxmsg);
            return RT_EOK;
        }
    }
    else
    {
        MKS_PRINTF("mks home-limit-status: no status reply after %u ms result=%d; verify persisted parameters without resending 0x94\n",
                   (unsigned)RTPA_MKS_HOME_LIMIT_STATUS_TIMEOUT_MS,
                   ret);
    }

    for (attempt = 0U; attempt < RTPA_MKS_HOME_LIMIT_READBACK_RETRIES; attempt++)
    {
        int readback_ret;

        if (attempt > 0U)
        {
            rt_thread_mdelay(RTPA_MKS_HOME_LIMIT_READBACK_RETRY_MS);
        }
        (void)rtpa_mks_set_can_mode_locked(RT_CAN_MODE_NORMAL);
        readback_ret = rtpa_mks_verify_home_limit_readback_locked(node_id,
                                                                  payload,
                                                                  status_out);
        if (readback_ret == RT_EOK)
        {
            MKS_PRINTF("mks home-limit-status: accepted verified 0x94 readback attempt=%u/%u\n",
                       (unsigned)(attempt + 1U),
                       (unsigned)RTPA_MKS_HOME_LIMIT_READBACK_RETRIES);
            return RT_EOK;
        }
        MKS_PRINTF("mks home-limit-status: readback verification failed attempt=%u/%u result=%d\n",
                   (unsigned)(attempt + 1U),
                   (unsigned)RTPA_MKS_HOME_LIMIT_READBACK_RETRIES,
                   readback_ret);
    }

    return ret;
}

int rtpa_mks_servo_can_init(rt_uint32_t bitrate)
{
    rt_err_t ret;
    rt_uint32_t baud;

    ret = rtpa_mks_to_can_baud(bitrate, &baud);
    if (ret != RT_EOK)
    {
        return ret;
    }

    if (!g_can_lock_ready)
    {
        rt_mutex_init(&g_can_lock, "mks_can", RT_IPC_FLAG_FIFO);
        g_can_lock_ready = RT_TRUE;
    }

    rtpa_mks_lock();

    if (g_can_dev == RT_NULL)
    {
        rtpa_mks_bump_can_generation_locked();
        g_can_dev = rt_device_find(RTPA_MKS_CAN_DEVICE_NAME);
        if (g_can_dev == RT_NULL)
        {
            rtpa_mks_unlock();
            return -RT_ENOSYS;
        }

        ret = rt_device_open(g_can_dev, RT_DEVICE_FLAG_INT_RX | RT_DEVICE_FLAG_INT_TX);
        if ((ret != RT_EOK) && (ret != -RT_EBUSY))
        {
            rtpa_mks_unlock();
            return ret;
        }
    }

    if (g_can_bitrate != baud)
    {
        rtpa_mks_bump_can_generation_locked();
#ifdef RT_CAN_USING_CANFD
        ret = rt_device_control(g_can_dev, RT_CAN_CMD_SET_CANFD, (void *)(uintptr_t)0U);
        if (ret != RT_EOK)
        {
            rtpa_mks_unlock();
            return ret;
        }
#endif
        ret = rt_device_control(g_can_dev, RT_CAN_CMD_SET_BAUD, (void *)(uintptr_t)baud);
        if (ret != RT_EOK)
        {
            rtpa_mks_unlock();
            return ret;
        }
        g_can_bitrate = baud;
    }

    ret = rtpa_mks_set_can_mode_locked(RT_CAN_MODE_NORMAL);
    if (ret != RT_EOK)
    {
        rtpa_mks_unlock();
        return ret;
    }

    rtpa_mks_unlock();
    return RT_EOK;
}

int rtpa_mks_servo_can_reset(rt_uint32_t bitrate)
{
    rt_err_t ret;
    rt_uint32_t baud;

    ret = rtpa_mks_to_can_baud(bitrate, &baud);
    if (ret != RT_EOK)
    {
        return ret;
    }

    ret = rtpa_mks_servo_can_init(bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    rtpa_mks_lock();
    ret = rtpa_mks_hard_reopen_locked(baud, "hard-reopen-after");
    if (ret == RT_EOK)
    {
        g_read_position_timeout_streak = 0U;
    }
    rtpa_mks_unlock();
    return ret;
}

int rtpa_mks_servo_can_reboot(const struct rtpa_mks_motor_cfg *cfg)
{
    rt_uint8_t payload[3];
    int ret;

    if (cfg == RT_NULL)
    {
        return -RT_EINVAL;
    }
    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    payload[0] = RTPA_MKS_CMD_REBOOT;
    rtpa_mks_lock();
    ret = rtpa_mks_send_checked(cfg->node_id, payload, 1U);
    rtpa_mks_unlock();
    return ret;
}

static int rtpa_mks_servo_can_set_enable_once(
    const struct rtpa_mks_motor_cfg *cfg,
    rt_bool_t enable,
    const char *ack_tag)
{
    rt_uint8_t payload[4];
    struct rt_can_msg rxmsg;
    int ret;

    if ((cfg == RT_NULL) || (cfg->node_id != 2U))
    {
        return -RT_EINVAL;
    }

    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    payload[0] = RTPA_MKS_CMD_ENABLE;
    payload[1] = enable ? 0x01U : 0x00U;
    rtpa_mks_lock();
    rtpa_mks_drain_rx_locked();
    ret = rtpa_mks_send_checked_once_locked(cfg->node_id, payload, 2U);
    if (ret == RT_EOK)
    {
        rtpa_mks_prepare_rx_msg(&rxmsg);
        ret = rtpa_mks_read_frame(cfg->node_id,
                                  RTPA_MKS_CMD_ENABLE,
                                  3U,
                                  &rxmsg,
                                  RTPA_MKS_CAN_STATUS_TIMEOUT_MS);
    }
    if ((ret == RT_EOK) &&
        ((rxmsg.len != 3U) ||
         (rxmsg.data[0] != RTPA_MKS_CMD_ENABLE) ||
         (rxmsg.data[1] != 1U) ||
         (rxmsg.data[2] != 0xF6U) ||
         (rtpa_mks_checksum(cfg->node_id, rxmsg.data, rxmsg.len - 1U) !=
          rxmsg.data[rxmsg.len - 1U])))
    {
        ret = -RT_EINVAL;
    }
    if (ret == RT_EOK)
    {
        rtpa_mks_print_can_msg(ack_tag, &rxmsg);
    }
    else
    {
        MKS_PRINTF("mks enable-once failed: id=%u enable=%u ret=%d\n",
                   (unsigned)cfg->node_id,
                   enable ? 1U : 0U,
                   ret);
    }
    rtpa_mks_unlock();

    return ret;
}

int rtpa_mks_servo_can_disable_once(const struct rtpa_mks_motor_cfg *cfg)
{
    return rtpa_mks_servo_can_set_enable_once(cfg,
                                              RT_FALSE,
                                              "disable-once-ack");
}

int rtpa_mks_servo_can_enable_once(const struct rtpa_mks_motor_cfg *cfg)
{
    return rtpa_mks_servo_can_set_enable_once(cfg,
                                              RT_TRUE,
                                              "enable-once-ack");
}

int rtpa_mks_servo_can_enable(const struct rtpa_mks_motor_cfg *cfg, rt_bool_t enable)
{
    rt_uint8_t payload[4];
    rt_uint8_t status = 0U;
    int ret;

    if (cfg == RT_NULL)
    {
        return -RT_EINVAL;
    }

    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    payload[0] = RTPA_MKS_CMD_ENABLE;
    payload[1] = enable ? 0x01U : 0x00U;

    rtpa_mks_lock();
    ret = rtpa_mks_send_checked_with_status(cfg->node_id, payload, 2U, &status, "enable-status");
    rtpa_mks_unlock();
    if ((ret == RT_EOK) && (status != 1U))
    {
        MKS_PRINTF("mks enable: rejected status=%u\n", (unsigned)status);
        return -RT_ERROR;
    }
    return ret;
}

int rtpa_mks_servo_can_set_work_mode(const struct rtpa_mks_motor_cfg *cfg, rt_uint32_t mode)
{
    rt_uint8_t payload[4];
    rt_uint8_t status = 0U;
    int ret;

    if ((cfg == RT_NULL) || (mode > 0xFFU))
    {
        return -RT_EINVAL;
    }

    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    payload[0] = RTPA_MKS_CMD_WORK_MODE;
    payload[1] = (rt_uint8_t)mode;

    rtpa_mks_lock();
    ret = rtpa_mks_send_checked_with_status(cfg->node_id, payload, 2U, &status, "mode-status");
    rtpa_mks_unlock();
    if ((ret == RT_EOK) && (status != 1U))
    {
        MKS_PRINTF("mks mode: rejected status=%u\n", (unsigned)status);
        return -RT_ERROR;
    }

    return ret;
}

int rtpa_mks_servo_can_restore_home_reply_mode_once(
    const struct rtpa_mks_motor_cfg *cfg,
    rt_uint32_t *ack_generation_out)
{
    rt_uint8_t payload[5];
    struct rt_can_msg rxmsg;
    int ret;

    if ((cfg == RT_NULL) || (cfg->node_id != 2U))
    {
        return -RT_EINVAL;
    }
    if (ack_generation_out != RT_NULL)
    {
        *ack_generation_out = 0U;
    }

    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    payload[0] = RTPA_MKS_CMD_REPLY_MODE;
    payload[1] = 1U;
    payload[2] = 0U;

    rtpa_mks_lock();
    rtpa_mks_drain_rx_locked();
    ret = rtpa_mks_send_checked_once_locked(cfg->node_id, payload, 3U);
    if (ret == RT_EOK)
    {
        rtpa_mks_prepare_rx_msg(&rxmsg);
        ret = rtpa_mks_read_frame(cfg->node_id,
                                  RTPA_MKS_CMD_REPLY_MODE,
                                  3U,
                                  &rxmsg,
                                  RTPA_MKS_CAN_STATUS_TIMEOUT_MS);
    }
    if ((ret == RT_EOK) &&
        ((rxmsg.id != cfg->node_id) ||
         (rxmsg.len != 3U) ||
         (rxmsg.data[0] != RTPA_MKS_CMD_REPLY_MODE) ||
         (rxmsg.data[1] != 1U) ||
         (rtpa_mks_checksum(cfg->node_id, rxmsg.data, rxmsg.len - 1U) !=
          rxmsg.data[rxmsg.len - 1U])))
    {
        ret = -RT_EINVAL;
    }
    if (ret == RT_EOK)
    {
        if (ack_generation_out != RT_NULL)
        {
            *ack_generation_out = g_can_generation;
        }
        rtpa_mks_print_can_msg("home-mode00-once-ack", &rxmsg);
    }
    else
    {
        MKS_PRINTF("mks home mode00-once no confirmed ACK: id=%u ret=%d\n",
                   (unsigned)cfg->node_id,
                   ret);
    }
    rtpa_mks_unlock();

    return ret;
}

int rtpa_mks_servo_can_set_reply_mode_confirmed(
    const struct rtpa_mks_motor_cfg *cfg,
    rt_bool_t reply_enabled,
    rt_bool_t active_report_enabled,
    rt_uint32_t *ack_generation_out)
{
    rt_uint8_t payload[5];
    rt_uint8_t status;
    struct rt_can_msg rxmsg;
    rt_uint32_t attempt;
    rt_err_t reopen_ret;
    int ret;

    if (cfg == RT_NULL)
    {
        return -RT_EINVAL;
    }
    if (ack_generation_out != RT_NULL)
    {
        *ack_generation_out = 0U;
    }

    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    payload[0] = RTPA_MKS_CMD_REPLY_MODE;
    payload[1] = reply_enabled ? 1U : 0U;
    payload[2] = active_report_enabled ? 1U : 0U;

    rtpa_mks_lock();
    for (attempt = 0U; attempt < RTPA_MKS_REPLY_MODE_ACK_ATTEMPTS; attempt++)
    {
        rtpa_mks_drain_rx_locked();
        ret = rtpa_mks_send_checked(cfg->node_id, payload, 3U);
        if (ret != RT_EOK)
        {
            rtpa_mks_unlock();
            return ret;
        }

        rtpa_mks_prepare_rx_msg(&rxmsg);
        ret = rtpa_mks_read_frame(cfg->node_id,
                                  RTPA_MKS_CMD_REPLY_MODE,
                                  3U,
                                  &rxmsg,
                                  RTPA_MKS_CAN_STATUS_TIMEOUT_MS);
        if (ret == RT_EOK)
        {
            break;
        }

        MKS_PRINTF("mks reply-mode: ACK required id=%u reply=%u active=%u attempt=%u ret=%d\n",
                   (unsigned)cfg->node_id,
                   reply_enabled ? 1U : 0U,
                   active_report_enabled ? 1U : 0U,
                   (unsigned)(attempt + 1U),
                   ret);
        if (ret != -RT_ETIMEOUT)
        {
            rtpa_mks_unlock();
            return ret;
        }
        if ((attempt + 1U) >= RTPA_MKS_REPLY_MODE_ACK_ATTEMPTS)
        {
            if (reply_enabled && !active_report_enabled)
            {
                if (ack_generation_out != RT_NULL)
                {
                    *ack_generation_out = 0U;
                }
                MKS_PRINTF("mks reply-mode: mode00 accepted provisionally without ACK; cache disabled\n");
                rtpa_mks_unlock();
                return RT_EOK;
            }
            rtpa_mks_unlock();
            return ret;
        }

        reopen_ret = rtpa_mks_hard_reopen_locked(g_can_bitrate,
                                                  "reply-mode-timeout");
        if (reopen_ret != RT_EOK)
        {
            rtpa_mks_unlock();
            return reopen_ret;
        }
        MKS_PRINTF("mks reply-mode: CAN hard-reopen complete, retry same 8CH once\n");
        continue;
    }

    if ((rxmsg.len < 3U) ||
        (rtpa_mks_checksum(cfg->node_id, rxmsg.data, rxmsg.len - 1U) != rxmsg.data[rxmsg.len - 1U]))
    {
        rtpa_mks_print_can_msg("reply-mode-status", &rxmsg);
        rtpa_mks_unlock();
        return -RT_EINVAL;
    }

    status = rxmsg.data[1];
    rtpa_mks_print_can_msg("reply-mode-status", &rxmsg);
    if (status != 1U)
    {
        MKS_PRINTF("mks reply-mode: rejected status=%u\n", (unsigned)status);
        rtpa_mks_unlock();
        return -RT_ERROR;
    }
    if (ack_generation_out != RT_NULL)
    {
        *ack_generation_out = g_can_generation;
    }
    rtpa_mks_unlock();

    return RT_EOK;
}

int rtpa_mks_servo_can_set_reply_mode(const struct rtpa_mks_motor_cfg *cfg,
                                      rt_bool_t reply_enabled,
                                      rt_bool_t active_report_enabled)
{
    return rtpa_mks_servo_can_set_reply_mode_confirmed(cfg,
                                                       reply_enabled,
                                                       active_report_enabled,
                                                       RT_NULL);
}

int rtpa_mks_servo_can_stop_once(const struct rtpa_mks_motor_cfg *cfg)
{
    rt_uint8_t payload[3];
    struct rt_can_msg rxmsg;
    int ret;

    if ((cfg == RT_NULL) || (cfg->node_id != 2U))
    {
        return -RT_EINVAL;
    }

    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    payload[0] = RTPA_MKS_CMD_EMERGENCY_STOP;
    rtpa_mks_lock();
    rtpa_mks_drain_rx_locked();
    ret = rtpa_mks_send_checked_once_locked(cfg->node_id, payload, 1U);
    if (ret == RT_EOK)
    {
        rtpa_mks_prepare_rx_msg(&rxmsg);
        ret = rtpa_mks_read_frame(cfg->node_id,
                                  RTPA_MKS_CMD_EMERGENCY_STOP,
                                  3U,
                                  &rxmsg,
                                  RTPA_MKS_CAN_STATUS_TIMEOUT_MS);
    }
    if ((ret == RT_EOK) &&
        ((rxmsg.id != cfg->node_id) ||
         (rxmsg.len != 3U) ||
         (rxmsg.data[0] != RTPA_MKS_CMD_EMERGENCY_STOP) ||
         (rxmsg.data[1] != 1U) ||
         (rtpa_mks_checksum(cfg->node_id, rxmsg.data, rxmsg.len - 1U) !=
          rxmsg.data[rxmsg.len - 1U])))
    {
        ret = -RT_EINVAL;
    }
    if (ret == RT_EOK)
    {
        rtpa_mks_print_can_msg("stop-once-ack", &rxmsg);
    }
    else
    {
        MKS_PRINTF("mks stop-once failed: id=%u ret=%d\n",
                   (unsigned)cfg->node_id,
                   ret);
    }
    rtpa_mks_unlock();

    return ret;
}

int rtpa_mks_servo_can_stop(const struct rtpa_mks_motor_cfg *cfg)
{
    rt_uint8_t payload[3];
    rt_uint8_t status = 0U;
    int ret;

    if (cfg == RT_NULL)
    {
        return -RT_EINVAL;
    }

    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    payload[0] = RTPA_MKS_CMD_EMERGENCY_STOP;

    rtpa_mks_lock();
    ret = rtpa_mks_send_checked_with_status(cfg->node_id,
                                            payload,
                                            1U,
                                            &status,
                                            "stop-status");
    rtpa_mks_unlock();
    if ((ret == RT_EOK) && (status != 1U))
    {
        MKS_PRINTF("mks emergency stop: rejected status=%u\n", (unsigned)status);
        return -RT_ERROR;
    }
    return ret;
}

int rtpa_mks_servo_can_read_stall_once(const struct rtpa_mks_motor_cfg *cfg,
                                        rt_uint8_t *status)
{
    rt_uint8_t payload[3];
    struct rt_can_msg rxmsg;
    int ret;

    if ((cfg == RT_NULL) || (status == RT_NULL) || (cfg->node_id != 2U))
    {
        return -RT_EINVAL;
    }

    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    payload[0] = RTPA_MKS_CMD_READ_STALL;
    rtpa_mks_lock();
    rtpa_mks_drain_rx_locked();
    ret = rtpa_mks_send_checked_once_locked(cfg->node_id, payload, 1U);
    if (ret == RT_EOK)
    {
        rtpa_mks_prepare_rx_msg(&rxmsg);
        ret = rtpa_mks_read_frame(cfg->node_id,
                                  RTPA_MKS_CMD_READ_STALL,
                                  3U,
                                  &rxmsg,
                                  RTPA_MKS_CAN_STATUS_TIMEOUT_MS);
    }
    if ((ret == RT_EOK) &&
        ((rxmsg.len != 3U) ||
         (rxmsg.data[0] != RTPA_MKS_CMD_READ_STALL) ||
         (rxmsg.data[1] > 1U) ||
         (rtpa_mks_checksum(cfg->node_id, rxmsg.data, rxmsg.len - 1U) !=
          rxmsg.data[rxmsg.len - 1U])))
    {
        ret = -RT_EINVAL;
    }
    if (ret == RT_EOK)
    {
        *status = rxmsg.data[1];
        rtpa_mks_print_can_msg("stall-once-status", &rxmsg);
    }
    else
    {
        MKS_PRINTF("mks stall-once failed: id=%u ret=%d\n",
                   (unsigned)cfg->node_id,
                   ret);
    }
    rtpa_mks_unlock();

    return ret;
}

int rtpa_mks_servo_can_read_stall_status(const struct rtpa_mks_motor_cfg *cfg,
                                          rt_uint8_t *status)
{
    rt_uint8_t payload[3];
    struct rt_can_msg rxmsg;
    int ret;

    if ((cfg == RT_NULL) || (status == RT_NULL))
    {
        return -RT_EINVAL;
    }

    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    payload[0] = RTPA_MKS_CMD_READ_STALL;
    rtpa_mks_lock();
    rtpa_mks_drain_rx_locked();
    ret = rtpa_mks_send_checked(cfg->node_id, payload, 1U);
    if (ret != RT_EOK)
    {
        rtpa_mks_unlock();
        return ret;
    }

    ret = rtpa_mks_read_frame(cfg->node_id,
                              RTPA_MKS_CMD_READ_STALL,
                              3U,
                              &rxmsg,
                              RTPA_MKS_CAN_STATUS_TIMEOUT_MS);
    if (ret != RT_EOK)
    {
        (void)rtpa_mks_recover_can_locked("read-stall-timeout");
        rtpa_mks_unlock();
        return ret;
    }

    if (rxmsg.len < 3U)
    {
        rtpa_mks_unlock();
        return -RT_EINVAL;
    }

    if (rtpa_mks_checksum(cfg->node_id, rxmsg.data, rxmsg.len - 1U) != rxmsg.data[rxmsg.len - 1U])
    {
        rtpa_mks_unlock();
        return -RT_EINVAL;
    }

    *status = rxmsg.data[1];
    if (*status != 0U)
    {
        rtpa_mks_print_can_msg("stall-status", &rxmsg);
    }
    rtpa_mks_unlock();

    return RT_EOK;
}

int rtpa_mks_servo_can_read_stall_diagnostic(const struct rtpa_mks_motor_cfg *cfg,
                                              rt_uint8_t *status)
{
    rt_uint8_t payload[3];
    struct rt_can_msg rxmsg;
    struct rt_can_msg matched_msg;
    rt_tick_t start;
    rt_tick_t timeout;
    rt_uint32_t rx_count = 0U;
    rt_uint32_t log_count = 0U;
    rt_bool_t matched = RT_FALSE;
    int ret;

    if ((cfg == RT_NULL) || (status == RT_NULL))
    {
        return -RT_EINVAL;
    }

    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    payload[0] = RTPA_MKS_CMD_READ_STALL;
    rtpa_mks_lock();
    rtpa_mks_drain_rx_locked();
    ret = rtpa_mks_send_checked_once_locked(cfg->node_id, payload, 1U);
    if (ret == RT_EOK)
    {
        start = rt_tick_get();
        timeout = rt_tick_from_millisecond(RTPA_MKS_CAN_READ_TIMEOUT_MS);
        while ((rt_tick_t)(rt_tick_get() - start) < timeout)
        {
            rtpa_mks_poll_can_rx();
            rtpa_mks_prepare_rx_msg(&rxmsg);
            if (rt_device_read(g_can_dev, 0, &rxmsg, sizeof(rxmsg)) == sizeof(rxmsg))
            {
                rx_count++;
                if (log_count < 16U)
                {
                    rtpa_mks_print_can_msg("stall-rx-any", &rxmsg);
                    log_count++;
                }
                if ((!matched) &&
                    (rxmsg.id == cfg->node_id) &&
                    (rxmsg.len >= 1U) &&
                    (rxmsg.data[0] == RTPA_MKS_CMD_READ_STALL))
                {
                    matched_msg = rxmsg;
                    matched = RT_TRUE;
                }
            }
            else
            {
                if (rtpa_mks_wait_next_tick() != RT_EOK)
                {
                    break;
                }
            }
        }
        MKS_PRINTF("mks stall diagnostic: rx_count=%u matched=%u\n",
                   (unsigned)rx_count,
                   matched ? 1U : 0U);
        if (matched)
        {
            rxmsg = matched_msg;
            ret = RT_EOK;
        }
        else
        {
            ret = -RT_ETIMEOUT;
        }
    }
    if (ret == RT_EOK)
    {
        rtpa_mks_print_can_msg("stall-raw", &rxmsg);
    }
    if ((ret == RT_EOK) && (rxmsg.len != 3U))
    {
        ret = -RT_EINVAL;
    }
    if ((ret == RT_EOK) &&
        (rtpa_mks_checksum(cfg->node_id, rxmsg.data, rxmsg.len - 1U) !=
         rxmsg.data[rxmsg.len - 1U]))
    {
        ret = -RT_EINVAL;
    }
    if (ret == RT_EOK)
    {
        *status = rxmsg.data[1];
    }
    rtpa_mks_unlock();

    return ret;
}

int rtpa_mks_servo_can_clear_stall_once(const struct rtpa_mks_motor_cfg *cfg)
{
    rt_uint8_t payload[3];
    struct rt_can_msg rxmsg;
    int ret;

    if ((cfg == RT_NULL) || (cfg->node_id != 2U))
    {
        return -RT_EINVAL;
    }

    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    payload[0] = RTPA_MKS_CMD_CLEAR_STALL;
    rtpa_mks_lock();
    rtpa_mks_drain_rx_locked();
    ret = rtpa_mks_send_checked_once_locked(cfg->node_id, payload, 1U);
    if (ret == RT_EOK)
    {
        rtpa_mks_prepare_rx_msg(&rxmsg);
        ret = rtpa_mks_read_frame(cfg->node_id,
                                  RTPA_MKS_CMD_CLEAR_STALL,
                                  3U,
                                  &rxmsg,
                                  RTPA_MKS_CAN_STATUS_TIMEOUT_MS);
    }
    if ((ret == RT_EOK) &&
        ((rxmsg.len != 3U) ||
         (rxmsg.data[0] != RTPA_MKS_CMD_CLEAR_STALL) ||
         (rxmsg.data[1] != 1U) ||
         (rxmsg.data[2] != 0x40U) ||
         (rtpa_mks_checksum(cfg->node_id, rxmsg.data, rxmsg.len - 1U) !=
          rxmsg.data[rxmsg.len - 1U])))
    {
        ret = -RT_EINVAL;
    }
    if (ret == RT_EOK)
    {
        rtpa_mks_print_can_msg("clear-stall-once-ack", &rxmsg);
    }
    else
    {
        MKS_PRINTF("mks clear-stall-once failed: id=%u ret=%d\n",
                   (unsigned)cfg->node_id,
                   ret);
    }
    rtpa_mks_unlock();

    return ret;
}

int rtpa_mks_servo_can_clear_stall(const struct rtpa_mks_motor_cfg *cfg)
{
    rt_uint8_t payload[3];
    rt_uint8_t status = 0U;
    int ret;

    if (cfg == RT_NULL)
    {
        return -RT_EINVAL;
    }

    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    payload[0] = RTPA_MKS_CMD_CLEAR_STALL;
    rtpa_mks_lock();
    ret = rtpa_mks_send_checked_with_status(cfg->node_id, payload, 1U, &status, "stall-clear-status");
    rtpa_mks_unlock();
    if ((ret == RT_EOK) && (status != 1U))
    {
        MKS_PRINTF("mks stall clear: rejected status=%u\n", (unsigned)status);
        return -RT_ERROR;
    }

    return ret;
}

static int rtpa_mks_servo_can_move_internal(const struct rtpa_mks_motor_cfg *cfg,
                                            rt_bool_t absolute,
                                            rt_int64_t counts,
                                            rt_uint32_t speed_rpm,
                                            rt_bool_t sync_queued,
                                            rt_bool_t allow_sync_status,
                                            rt_uint8_t *status_out)
{
    static const rt_int64_t ack_retry_offsets[RTPA_MKS_F5_ACK_RETRY_LIMIT + 1U] =
    {
        0LL, 1LL, -1LL, 2LL
    };
    rt_uint8_t payload[8];
    rt_uint8_t status = 0U;
    rt_uint32_t attempt;
    rt_uint32_t attempt_count;
    rt_uint32_t rpm;
    rt_int64_t retry_counts;
    int ret;

    if (cfg == RT_NULL)
    {
        return -RT_EINVAL;
    }

    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    rpm = speed_rpm;
    if (rpm == 0U)
    {
        rpm = cfg->default_speed_rpm;
    }
    if (rpm > 3000U)
    {
        return -RT_EINVAL;
    }
    if ((counts > 0x7FFFFFLL) || (counts < -0x800000LL))
    {
        return -RT_EINVAL;
    }

    attempt_count = absolute ? (RTPA_MKS_F5_ACK_RETRY_LIMIT + 1U) : 1U;
    if (absolute && (cfg->node_id == RTPA_MKS_LINEAR_NODE_ID))
    {
        attempt_count = 1U;
    }
    rtpa_mks_lock();
    ret = -RT_ERROR;
    for (attempt = 0U; attempt < attempt_count; attempt++)
    {
        retry_counts = counts + ack_retry_offsets[attempt];
        if ((retry_counts > 0x7FFFFFLL) || (retry_counts < -0x800000LL))
        {
            ret = -RT_EINVAL;
            break;
        }

        payload[0] = absolute ? RTPA_MKS_CMD_MOVE_ABS : RTPA_MKS_CMD_MOVE_REL;
        payload[1] = (rt_uint8_t)((rpm >> 8) & 0xFFU);
        payload[2] = (rt_uint8_t)(rpm & 0xFFU);
        payload[3] = (rt_uint8_t)g_mks_move_accel;
        rtpa_mks_put_i24(&payload[4], (rt_int32_t)retry_counts);
        status = 0U;
        ret = rtpa_mks_send_checked_with_status(cfg->node_id,
                                                payload,
                                                7U,
                                                &status,
                                                "move-status");
        if (ret == RT_EOK)
        {
            break;
        }
        if (absolute &&
            (ret == -RT_ETIMEOUT) &&
            ((attempt + 1U) < attempt_count))
        {
            MKS_PRINTF("mks F5 ACK retry: id=%u attempt=%u offset=%d\n",
                       (unsigned)cfg->node_id,
                       (unsigned)(attempt + 1U),
                       (int)ack_retry_offsets[attempt + 1U]);
            continue;
        }
        break;
    }
    rtpa_mks_unlock();
    if (status_out != RT_NULL)
    {
        *status_out = status;
    }
    if ((ret == RT_EOK) && sync_queued && (status != 5U))
    {
        MKS_PRINTF("mks move sync: rejected status=%u\n", (unsigned)status);
        return -RT_ERROR;
    }
    if ((ret == RT_EOK) && !sync_queued && (status != 1U) && (status != 2U) &&
        (!allow_sync_status || (status != 5U)))
    {
        MKS_PRINTF("mks move: rejected status=%u\n", (unsigned)status);
        return -RT_ERROR;
    }
    return ret;
}

int rtpa_mks_servo_can_move(const struct rtpa_mks_motor_cfg *cfg,
                            rt_bool_t absolute,
                            rt_int64_t counts,
                            rt_uint32_t speed_rpm)
{
    return rtpa_mks_servo_can_move_internal(cfg, absolute, counts, speed_rpm,
                                            RT_FALSE, RT_FALSE, RT_NULL);
}

int rtpa_mks_servo_can_move_start(const struct rtpa_mks_motor_cfg *cfg,
                                  rt_bool_t absolute,
                                  rt_int64_t counts,
                                  rt_uint32_t speed_rpm,
                                  rt_uint8_t *status_out)
{
    int cancel_ret = RT_EOK;
    int sync_ret = RT_EOK;
    int ret = rtpa_mks_servo_can_move_internal(cfg, absolute, counts, speed_rpm,
                                               RT_FALSE, RT_FALSE, status_out);

    if ((ret != RT_EOK) && (status_out != RT_NULL) && (*status_out == 5U))
    {
        MKS_PRINTF("mks move-start: unexpected queued status; cancel latent sync command\n");
        cancel_ret = rtpa_mks_servo_can_stop(cfg);
        sync_ret = rtpa_mks_servo_can_set_sync_enabled(cfg, RT_FALSE);
        if ((cancel_ret != RT_EOK) || (sync_ret != RT_EOK))
        {
            MKS_PRINTF("mks move-start: queued cancellation unconfirmed stop_ret=%d sync_ret=%d\n",
                       cancel_ret,
                       sync_ret);
            ret = -RT_ETIMEOUT;
        }
    }
    return ret;
}

int rtpa_mks_servo_can_read_move_status(const struct rtpa_mks_motor_cfg *cfg,
                                        rt_bool_t absolute,
                                        rt_uint8_t *status_out,
                                        rt_uint32_t timeout_ms)
{
    struct rt_can_msg rxmsg;
    rt_uint8_t cmd;
    int ret;

    if ((cfg == RT_NULL) || (status_out == RT_NULL))
    {
        return -RT_EINVAL;
    }

    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    cmd = absolute ? RTPA_MKS_CMD_MOVE_ABS : RTPA_MKS_CMD_MOVE_REL;
    if (timeout_ms == 0U)
    {
        timeout_ms = 1U;
    }

    rtpa_mks_lock();
    ret = rtpa_mks_read_frame(cfg->node_id, cmd, 3U, &rxmsg, timeout_ms);
    if (ret != RT_EOK)
    {
        rtpa_mks_unlock();
        return ret;
    }

    if ((rxmsg.len < 3U) ||
        (rtpa_mks_checksum(cfg->node_id, rxmsg.data, rxmsg.len - 1U) != rxmsg.data[rxmsg.len - 1U]))
    {
        rtpa_mks_print_can_msg("move-active-status", &rxmsg);
        rtpa_mks_unlock();
        return -RT_EINVAL;
    }

    *status_out = rxmsg.data[1];
    rtpa_mks_print_can_msg("move-active-status", &rxmsg);
    rtpa_mks_unlock();
    return RT_EOK;
}

int rtpa_mks_servo_can_move_nowait(const struct rtpa_mks_motor_cfg *cfg,
                                   rt_bool_t absolute,
                                   rt_int64_t counts,
                                   rt_uint32_t speed_rpm)
{
    rt_uint8_t payload[8];
    rt_uint32_t rpm;
    int ret;

    if (cfg == RT_NULL)
    {
        return -RT_EINVAL;
    }

    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    rpm = speed_rpm;
    if (rpm == 0U)
    {
        rpm = cfg->default_speed_rpm;
    }
    if (rpm > 3000U)
    {
        return -RT_EINVAL;
    }
    if ((counts > 0x7FFFFFLL) || (counts < -0x800000LL))
    {
        return -RT_EINVAL;
    }

    payload[0] = absolute ? RTPA_MKS_CMD_MOVE_ABS : RTPA_MKS_CMD_MOVE_REL;
    payload[1] = (rt_uint8_t)((rpm >> 8) & 0xFFU);
    payload[2] = (rt_uint8_t)(rpm & 0xFFU);
    payload[3] = (rt_uint8_t)g_mks_move_accel;
    rtpa_mks_put_i24(&payload[4], (rt_int32_t)counts);

    rtpa_mks_lock();
    rtpa_mks_drain_rx_locked();
    ret = rtpa_mks_send_checked(cfg->node_id, payload, 7U);
    rtpa_mks_unlock();

    return ret;
}

int rtpa_mks_servo_can_move_pulse_rel_start(const struct rtpa_mks_motor_cfg *cfg,
                                            rt_int64_t pulses,
                                            rt_uint32_t speed_rpm,
                                            rt_uint8_t *status_out)
{
    (void)cfg;
    (void)pulses;
    (void)speed_rpm;

    if (status_out != RT_NULL)
    {
        *status_out = 0U;
    }

    MKS_PRINTF("mks pulse-relative command disabled: unsupported 0x%02x command avoided\n",
               (unsigned)RTPA_MKS_CMD_MOVE_PULSE_REL);
    return -RT_ENOSYS;
}

int rtpa_mks_servo_can_queue_sync_move(const struct rtpa_mks_motor_cfg *cfg,
                                       rt_bool_t absolute,
                                       rt_int64_t counts,
                                       rt_uint32_t speed_rpm)
{
    return rtpa_mks_servo_can_move_internal(cfg, absolute, counts, speed_rpm,
                                            RT_TRUE, RT_FALSE, RT_NULL);
}

int rtpa_mks_servo_can_set_sync_enabled(const struct rtpa_mks_motor_cfg *cfg,
                                        rt_bool_t enable)
{
    rt_uint8_t payload[4];
    rt_uint8_t status = 0U;
    int ret;

    if (cfg == RT_NULL)
    {
        return -RT_EINVAL;
    }

    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    payload[0] = RTPA_MKS_CMD_SYNC_ENABLE;
    payload[1] = enable ? 0x01U : 0x00U;

    rtpa_mks_lock();
    ret = rtpa_mks_send_checked_with_status(cfg->node_id, payload, 2U, &status, "sync-status");
    rtpa_mks_unlock();
    if ((ret == RT_EOK) && (status != 1U))
    {
        MKS_PRINTF("mks sync: rejected status=%u\n", (unsigned)status);
        return -RT_ERROR;
    }

    return ret;
}

int rtpa_mks_servo_can_sync_run(rt_uint32_t bitrate, rt_uint32_t repeat_count)
{
    rt_uint8_t payload[3];
    rt_uint32_t i;
    int ret;

    if (repeat_count == 0U)
    {
        repeat_count = 1U;
    }

    ret = rtpa_mks_servo_can_init(bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    payload[0] = RTPA_MKS_CMD_SYNC_RUN;

    rtpa_mks_lock();
    for (i = 0U; i < repeat_count; i++)
    {
        ret = rtpa_mks_send_checked(0U, payload, 1U);
        if (ret != RT_EOK)
        {
            break;
        }
        if ((i + 1U) < repeat_count)
        {
            rt_thread_mdelay(RTPA_MKS_SYNC_RUN_GAP_MS);
        }
    }
    rtpa_mks_unlock();

    return ret;
}

int rtpa_mks_servo_can_set_move_accel(rt_uint32_t accel)
{
    if (accel > 255U)
    {
        return -RT_EINVAL;
    }

    g_mks_move_accel = accel;
    return RT_EOK;
}

rt_uint32_t rtpa_mks_servo_can_get_move_accel(void)
{
    return g_mks_move_accel;
}

int rtpa_mks_servo_can_set_home_params(const struct rtpa_mks_motor_cfg *cfg,
                                       rt_uint32_t home_trig,
                                       rt_uint32_t home_dir,
                                       rt_uint32_t home_speed_rpm,
                                       rt_uint32_t end_limit,
                                       rt_uint32_t home_mode)
{
    rt_uint8_t payload[8];
    rt_uint8_t status = 0U;
    int ret;

    if (cfg == RT_NULL)
    {
        return -RT_EINVAL;
    }

    if ((home_trig > 1U) || (home_dir > 1U) || (home_speed_rpm > 3000U) ||
        (end_limit > 1U) || (home_mode > 2U))
    {
        return -RT_EINVAL;
    }

    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    payload[0] = RTPA_MKS_CMD_SET_HOME_PARAMS;
    payload[1] = (rt_uint8_t)home_trig;
    payload[2] = (rt_uint8_t)home_dir;
    payload[3] = (rt_uint8_t)((home_speed_rpm >> 8) & 0xFFU);
    payload[4] = (rt_uint8_t)(home_speed_rpm & 0xFFU);
    payload[5] = (rt_uint8_t)end_limit;
    payload[6] = (rt_uint8_t)home_mode;

    rtpa_mks_lock();
    ret = rtpa_mks_send_checked_with_status(cfg->node_id, payload, 7U, &status, "home-param-status");
    rtpa_mks_unlock();
    if ((ret == RT_EOK) && (status != 1U))
    {
        MKS_PRINTF("mks home params: rejected status=%u\n", (unsigned)status);
        return -RT_ERROR;
    }

    return ret;
}

int rtpa_mks_servo_can_read_home_limit_once(const struct rtpa_mks_motor_cfg *cfg,
                                            rt_int32_t *return_counts,
                                            rt_uint32_t *current_ma,
                                            rt_uint32_t timeout_ms)
{
    rt_uint8_t payload[4];
    struct rt_can_msg rxmsg;
    rt_uint32_t raw_return_counts;
    int ret;

    if ((cfg == RT_NULL) || (return_counts == RT_NULL) ||
        (current_ma == RT_NULL) || (cfg->node_id != 2U) ||
        (timeout_ms == 0U))
    {
        return -RT_EINVAL;
    }

    *return_counts = 0;
    *current_ma = 0U;
    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    payload[0] = 0x00U;
    payload[1] = RTPA_MKS_CMD_SET_HOME_LIMIT;
    rtpa_mks_lock();
    rtpa_mks_print_can_status("home-limit-readback-before");
    rtpa_mks_drain_rx_locked();
    ret = rtpa_mks_send_checked_once_locked(cfg->node_id, payload, 2U);
    if (ret == RT_EOK)
    {
        rtpa_mks_prepare_rx_msg(&rxmsg);
        ret = rtpa_mks_read_frame(cfg->node_id,
                                  RTPA_MKS_CMD_SET_HOME_LIMIT,
                                  8U,
                                  &rxmsg,
                                  timeout_ms);
    }
    if ((ret == RT_EOK) &&
        ((rxmsg.id != 2U) ||
         (rxmsg.len != 8U) ||
         (rxmsg.data[0] != RTPA_MKS_CMD_SET_HOME_LIMIT) ||
         (rtpa_mks_checksum(cfg->node_id, rxmsg.data, rxmsg.len - 1U) !=
          rxmsg.data[rxmsg.len - 1U])))
    {
        ret = -RT_EINVAL;
    }
    if (ret == RT_EOK)
    {
        raw_return_counts = ((rt_uint32_t)rxmsg.data[1] << 24) |
                            ((rt_uint32_t)rxmsg.data[2] << 16) |
                            ((rt_uint32_t)rxmsg.data[3] << 8) |
                            (rt_uint32_t)rxmsg.data[4];
        *return_counts = (rt_int32_t)raw_return_counts;
        *current_ma = ((rt_uint32_t)rxmsg.data[5] << 8) |
                      (rt_uint32_t)rxmsg.data[6];
        rtpa_mks_print_can_msg("home-limit-readback-once", &rxmsg);
    }
    else
    {
        MKS_PRINTF("mks home-limit readback-once failed: id=%u timeout=%u ret=%d\n",
                   (unsigned)cfg->node_id,
                   (unsigned)timeout_ms,
                   ret);
    }
    rtpa_mks_print_can_status("home-limit-readback-after");
    rtpa_mks_unlock();

    return ret;
}

int rtpa_mks_servo_can_set_home_limit(const struct rtpa_mks_motor_cfg *cfg,
                                      rt_int64_t return_counts,
                                      rt_uint32_t current_ma)
{
    rt_uint8_t payload[8];
    rt_uint8_t status = 0U;
    int ret;

    if (cfg == RT_NULL)
    {
        return -RT_EINVAL;
    }

    if ((current_ma > RTPA_MKS_MAX_HOME_CURRENT_MA) ||
        (return_counts > 0x7FFFFFFFLL) || (return_counts < -0x80000000LL))
    {
        return -RT_EINVAL;
    }

    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    payload[0] = RTPA_MKS_CMD_SET_HOME_LIMIT;
    payload[1] = (rt_uint8_t)(((rt_uint32_t)return_counts >> 24) & 0xFFU);
    payload[2] = (rt_uint8_t)(((rt_uint32_t)return_counts >> 16) & 0xFFU);
    payload[3] = (rt_uint8_t)(((rt_uint32_t)return_counts >> 8) & 0xFFU);
    payload[4] = (rt_uint8_t)((rt_uint32_t)return_counts & 0xFFU);
    payload[5] = (rt_uint8_t)((current_ma >> 8) & 0xFFU);
    payload[6] = (rt_uint8_t)(current_ma & 0xFFU);

    rtpa_mks_lock();
    ret = rtpa_mks_send_home_limit_checked(cfg->node_id, payload, 7U, &status);
    rtpa_mks_unlock();
    if ((ret == RT_EOK) && (status != 1U))
    {
        MKS_PRINTF("mks home limit: rejected status=%u\n", (unsigned)status);
        return -RT_ERROR;
    }

    return ret;
}

int rtpa_mks_servo_can_set_home_limit_once(const struct rtpa_mks_motor_cfg *cfg,
                                           rt_int64_t return_counts,
                                           rt_uint32_t current_ma,
                                           rt_uint32_t timeout_ms,
                                           rt_uint8_t *status_out)
{
    rt_uint8_t payload[8];
    struct rt_can_msg rxmsg;
    int ret;

    if ((cfg == RT_NULL) || (status_out == RT_NULL) ||
        (cfg->node_id != 2U) || (timeout_ms == 0U))
    {
        return -RT_EINVAL;
    }

    if ((current_ma > RTPA_MKS_MAX_HOME_CURRENT_MA) ||
        (return_counts > 0x7FFFFFFFLL) || (return_counts < -0x80000000LL))
    {
        return -RT_EINVAL;
    }

    *status_out = 0U;
    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    payload[0] = RTPA_MKS_CMD_SET_HOME_LIMIT;
    payload[1] = (rt_uint8_t)(((rt_uint32_t)return_counts >> 24) & 0xFFU);
    payload[2] = (rt_uint8_t)(((rt_uint32_t)return_counts >> 16) & 0xFFU);
    payload[3] = (rt_uint8_t)(((rt_uint32_t)return_counts >> 8) & 0xFFU);
    payload[4] = (rt_uint8_t)((rt_uint32_t)return_counts & 0xFFU);
    payload[5] = (rt_uint8_t)((current_ma >> 8) & 0xFFU);
    payload[6] = (rt_uint8_t)(current_ma & 0xFFU);

    rtpa_mks_lock();
    rtpa_mks_drain_rx_locked();
    ret = rtpa_mks_send_checked_once_locked(cfg->node_id, payload, 7U);
    if (ret == RT_EOK)
    {
        rtpa_mks_prepare_rx_msg(&rxmsg);
        ret = rtpa_mks_read_frame(cfg->node_id,
                                  RTPA_MKS_CMD_SET_HOME_LIMIT,
                                  3U,
                                  &rxmsg,
                                  timeout_ms);
    }
    if ((ret == RT_EOK) &&
        ((rxmsg.id != 2U) ||
         (rxmsg.len != 3U) ||
         (rxmsg.data[0] != RTPA_MKS_CMD_SET_HOME_LIMIT) ||
         (rxmsg.data[1] != 1U) ||
         (rxmsg.data[2] != 0x97U) ||
         (rtpa_mks_checksum(cfg->node_id, rxmsg.data, rxmsg.len - 1U) !=
          rxmsg.data[rxmsg.len - 1U])))
    {
        ret = -RT_EINVAL;
    }
    if (ret == RT_EOK)
    {
        *status_out = rxmsg.data[1];
        rtpa_mks_print_can_msg("home-limit-once-ack", &rxmsg);
    }
    else
    {
        MKS_PRINTF("mks home-limit-once failed: id=%u timeout=%u ret=%d\n",
                   (unsigned)cfg->node_id,
                   (unsigned)timeout_ms,
                   ret);
    }
    rtpa_mks_unlock();

    return ret;
}

int rtpa_mks_servo_can_read_config(const struct rtpa_mks_motor_cfg *cfg,
                                   rt_uint8_t function_code,
                                   rt_uint8_t *param,
                                   rt_uint32_t param_capacity,
                                   rt_uint32_t *param_len)
{
    rt_uint8_t payload[3];
    struct rt_can_msg rxmsg;
    rt_uint32_t value_len;
    int ret;

    if ((cfg == RT_NULL) || (param == RT_NULL) ||
        (param_len == RT_NULL) || (param_capacity == 0U) ||
        (function_code == 0U))
    {
        return -RT_EINVAL;
    }

    *param_len = 0U;
    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    payload[0] = 0x00U;
    payload[1] = function_code;

    rtpa_mks_lock();
    rtpa_mks_drain_rx_locked();
    ret = rtpa_mks_send_checked(cfg->node_id, payload, 2U);
    if (ret == RT_EOK)
    {
        rtpa_mks_prepare_rx_msg(&rxmsg);
        ret = rtpa_mks_read_frame(cfg->node_id,
                                  function_code,
                                  3U,
                                  &rxmsg,
                                  RTPA_MKS_HOME_LIMIT_STATUS_TIMEOUT_MS);
    }
    if (ret == RT_EOK)
    {
        if (rtpa_mks_checksum(cfg->node_id, rxmsg.data, rxmsg.len - 1U) !=
            rxmsg.data[rxmsg.len - 1U])
        {
            ret = -RT_EINVAL;
        }
        else
        {
            value_len = rxmsg.len - 2U;
            if (value_len > param_capacity)
            {
                ret = -RT_EFULL;
            }
            else
            {
                rt_memcpy(param, &rxmsg.data[1], value_len);
                *param_len = value_len;
            }
        }
        rtpa_mks_print_can_msg("read-config", &rxmsg);
    }
    else
    {
        MKS_PRINTF("mks read-config: code=0x%02x no reply ret=%d\n",
                   (unsigned)function_code,
                   ret);
    }
    rtpa_mks_unlock();

    return ret;
}

int rtpa_mks_servo_can_discard_home_events(const struct rtpa_mks_motor_cfg *cfg)
{
    int ret;

    if ((cfg == RT_NULL) || (cfg->node_id != 2U))
    {
        return -RT_EINVAL;
    }

    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    rtpa_mks_lock();
    rtpa_mks_drain_rx_locked();
    g_home_event_mask = 0U;
    rtpa_mks_unlock();
    return RT_EOK;
}

int rtpa_mks_servo_can_take_home_event(const struct rtpa_mks_motor_cfg *cfg,
                                       rt_uint8_t *status_out)
{
    rt_uint8_t event_bit;
    int ret;

    if ((cfg == RT_NULL) || (status_out == RT_NULL) || (cfg->node_id != 2U))
    {
        return -RT_EINVAL;
    }

    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    rtpa_mks_lock();
    rtpa_mks_drain_rx_locked();
    if (g_home_event_mask == 0U)
    {
        rtpa_mks_unlock();
        return -RT_ETIMEOUT;
    }

    if ((g_home_event_mask & RTPA_MKS_HOME_EVENT_FAILED) != 0U)
    {
        *status_out = 0U;
        event_bit = RTPA_MKS_HOME_EVENT_FAILED;
    }
    else if ((g_home_event_mask & RTPA_MKS_HOME_EVENT_STARTED) != 0U)
    {
        *status_out = 1U;
        event_bit = RTPA_MKS_HOME_EVENT_STARTED;
    }
    else
    {
        *status_out = 2U;
        event_bit = RTPA_MKS_HOME_EVENT_COMPLETED;
    }
    g_home_event_mask &= (rt_uint8_t)~event_bit;
    rtpa_mks_unlock();
    return RT_EOK;
}

int rtpa_mks_servo_can_home_once(const struct rtpa_mks_motor_cfg *cfg,
                                 rt_uint8_t *status_out)
{
    rt_uint8_t payload[4];
    struct rt_can_msg rxmsg;
    rt_bool_t checksum_ok;
    int ret;

    if ((cfg == RT_NULL) || (status_out == RT_NULL) ||
        (cfg->node_id != 2U))
    {
        return -RT_EINVAL;
    }

    *status_out = 0U;
    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    payload[0] = RTPA_MKS_CMD_HOME;
    payload[1] = 0x00U;
    rtpa_mks_lock();
    rtpa_mks_drain_rx_locked();
    g_home_event_mask = 0U;
    ret = rtpa_mks_send_checked_once_locked(cfg->node_id, payload, 2U);
    if (ret == RT_EOK)
    {
        rtpa_mks_prepare_rx_msg(&rxmsg);
        ret = rtpa_mks_read_frame(cfg->node_id,
                                  RTPA_MKS_CMD_HOME,
                                  3U,
                                  &rxmsg,
                                  rtpa_mks_status_timeout_for_cmd(
                                      RTPA_MKS_CMD_HOME));
    }
    checksum_ok = RT_FALSE;
    if (ret == RT_EOK)
    {
        checksum_ok =
            ((rxmsg.len == 3U) &&
             (rtpa_mks_checksum(cfg->node_id,
                                rxmsg.data,
                                rxmsg.len - 1U) ==
              rxmsg.data[rxmsg.len - 1U])) ? RT_TRUE : RT_FALSE;
        if ((rxmsg.len != 3U) ||
            (rxmsg.data[0] != RTPA_MKS_CMD_HOME) ||
            (rxmsg.data[1] > 2U) ||
            !checksum_ok)
        {
            ret = -RT_EINVAL;
        }
        else
        {
            *status_out = rxmsg.data[1];
            if (rxmsg.data[1] == 1U)
            {
                g_home_event_mask &=
                    (rt_uint8_t)~RTPA_MKS_HOME_EVENT_STARTED;
                rtpa_mks_print_can_msg("home-once-ack", &rxmsg);
                rtpa_mks_unlock();
                return RT_EOK;
            }
            ret = -RT_EINVAL;
        }
        MKS_PRINTF("mks home-once rejected raw frame: id=0x%x len=%u data=%02x %02x %02x status=%u checksum=%s\n",
                   (unsigned)rxmsg.id,
                   (unsigned)rxmsg.len,
                   (unsigned)rxmsg.data[0],
                   (unsigned)rxmsg.data[1],
                   (unsigned)rxmsg.data[2],
                   (unsigned)*status_out,
                   checksum_ok ? "ok" : "bad");
    }
    if (ret != RT_EOK)
    {
        MKS_PRINTF("mks home-once failed: id=%u ret=%d\n",
                   (unsigned)cfg->node_id,
                   ret);
    }
    rtpa_mks_unlock();

    return ret;
}

int rtpa_mks_servo_can_home(const struct rtpa_mks_motor_cfg *cfg,
                            rt_uint32_t current_ma,
                            rt_int64_t offset_counts)
{
    rt_uint8_t payload[4];
    rt_uint8_t status = 0U;
    int ret;

    if (cfg == RT_NULL)
    {
        return -RT_EINVAL;
    }

    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    (void)current_ma;
    (void)offset_counts;

    payload[0] = RTPA_MKS_CMD_HOME;
    payload[1] = 0x00U;

    rtpa_mks_lock();
    ret = rtpa_mks_send_checked_with_status(cfg->node_id, payload, 2U, &status, "home-status");
    rtpa_mks_unlock();
    if ((ret == RT_EOK) && (status != 1U) && (status != 2U))
    {
        MKS_PRINTF("mks home: rejected status=%u\n", (unsigned)status);
        return -RT_ERROR;
    }
    return ret;
}

int rtpa_mks_servo_can_set_zero(const struct rtpa_mks_motor_cfg *cfg)
{
    rt_uint8_t payload[3];
    int ret;

    if (cfg == RT_NULL)
    {
        return -RT_EINVAL;
    }

    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    payload[0] = RTPA_MKS_CMD_SET_ZERO;
    rtpa_mks_lock();
    ret = rtpa_mks_send_checked(cfg->node_id, payload, 1U);
    rtpa_mks_unlock();
    return ret;
}

int rtpa_mks_servo_can_set_zero_status(const struct rtpa_mks_motor_cfg *cfg,
                                       rt_uint8_t *status_out)
{
    rt_uint8_t payload[3];
    rt_uint8_t status = 0U;
    int ret;

    if ((cfg == RT_NULL) || (status_out == RT_NULL))
    {
        return -RT_EINVAL;
    }

    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    payload[0] = RTPA_MKS_CMD_SET_ZERO;
    rtpa_mks_lock();
    ret = rtpa_mks_send_checked_with_status(cfg->node_id,
                                            payload,
                                            1U,
                                            &status,
                                            "set-zero-status");
    rtpa_mks_unlock();
    *status_out = status;

    if ((ret == RT_EOK) && (status != 1U))
    {
        MKS_PRINTF("mks set zero: rejected status=%u\n", (unsigned)status);
        return -RT_ERROR;
    }

    return ret;
}

int rtpa_mks_servo_can_probe_home_evidence_once(
    const struct rtpa_mks_motor_cfg *cfg,
    rt_uint32_t timeout_ms,
    struct rtpa_mks_home_evidence *evidence)
{
    rt_uint8_t payload[3];
    struct rt_can_msg run_msg;
    struct rt_can_msg home_msg;
    int run_ret = -RT_ETIMEOUT;
    int home_ret = -RT_ETIMEOUT;
    int ret;

    if ((cfg == RT_NULL) || (cfg->node_id != 2U) ||
        (timeout_ms == 0U) || (evidence == RT_NULL))
    {
        return -RT_EINVAL;
    }

    rt_memset(evidence, 0, sizeof(*evidence));
    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    rtpa_mks_lock();
    rtpa_mks_drain_rx_locked();
    evidence->event_mask |= g_home_event_mask;
    g_home_event_mask = 0U;

    payload[0] = RTPA_MKS_CMD_READ_RUN_STATUS;
    run_ret = rtpa_mks_send_checked_once_locked(cfg->node_id, payload, 1U);
    if (run_ret == RT_EOK)
    {
        rtpa_mks_prepare_rx_msg(&run_msg);
        run_ret = rtpa_mks_read_frame(cfg->node_id,
                                      RTPA_MKS_CMD_READ_RUN_STATUS,
                                      3U,
                                      &run_msg,
                                      timeout_ms);
    }
    if (run_ret == RT_EOK)
    {
        if ((run_msg.len != 3U) ||
            (run_msg.data[0] != RTPA_MKS_CMD_READ_RUN_STATUS) ||
            (rtpa_mks_checksum(cfg->node_id,
                               run_msg.data,
                               run_msg.len - 1U) !=
             run_msg.data[run_msg.len - 1U]))
        {
            run_ret = -RT_EINVAL;
        }
        else
        {
            evidence->run_status = run_msg.data[1];
            evidence->run_status_valid = RT_TRUE;
        }
    }
    if ((run_ret != RT_EOK) && (run_ret != -RT_ETIMEOUT))
    {
        goto probe_done;
    }

    payload[0] = RTPA_MKS_CMD_READ_HOME_STAT;
    home_ret = rtpa_mks_send_checked_once_locked(cfg->node_id, payload, 1U);
    if (home_ret == RT_EOK)
    {
        rtpa_mks_prepare_rx_msg(&home_msg);
        home_ret = rtpa_mks_read_frame(cfg->node_id,
                                       RTPA_MKS_CMD_READ_HOME_STAT,
                                       4U,
                                       &home_msg,
                                       timeout_ms);
    }
    if (home_ret == RT_EOK)
    {
        if ((home_msg.len != 4U) ||
            (home_msg.data[0] != RTPA_MKS_CMD_READ_HOME_STAT) ||
            (rtpa_mks_checksum(cfg->node_id,
                               home_msg.data,
                               home_msg.len - 1U) !=
             home_msg.data[home_msg.len - 1U]))
        {
            home_ret = -RT_EINVAL;
        }
        else
        {
            evidence->single_status = home_msg.data[1];
            evidence->limit_status = home_msg.data[2];
            evidence->home_status_valid = RT_TRUE;
        }
    }

probe_done:
    rtpa_mks_drain_rx_locked();
    evidence->event_mask |= g_home_event_mask;
    g_home_event_mask = 0U;
    rtpa_mks_unlock();

    if ((run_ret != RT_EOK) && (run_ret != -RT_ETIMEOUT))
    {
        return run_ret;
    }
    if ((home_ret != RT_EOK) && (home_ret != -RT_ETIMEOUT))
    {
        return home_ret;
    }
    if (evidence->run_status_valid || evidence->home_status_valid ||
        (evidence->event_mask != 0U))
    {
        return RT_EOK;
    }
    return -RT_ETIMEOUT;
}

int rtpa_mks_servo_can_read_home_status(const struct rtpa_mks_motor_cfg *cfg,
                                        rt_uint8_t *single_status,
                                        rt_uint8_t *limit_status)
{
    rt_uint8_t payload[3];
    struct rt_can_msg rxmsg;
    int ret;

    if (cfg == RT_NULL)
    {
        return -RT_EINVAL;
    }

    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    payload[0] = RTPA_MKS_CMD_READ_HOME_STAT;
    rtpa_mks_lock();
    rtpa_mks_drain_rx_locked();
    ret = rtpa_mks_send_checked(cfg->node_id, payload, 1U);
    if (ret != RT_EOK)
    {
        rtpa_mks_unlock();
        return ret;
    }

    ret = rtpa_mks_read_frame(cfg->node_id,
                              RTPA_MKS_CMD_READ_HOME_STAT,
                              4U,
                              &rxmsg,
                              RTPA_MKS_CAN_STATUS_TIMEOUT_MS);
    if (ret != RT_EOK)
    {
        rtpa_mks_unlock();
        return ret;
    }

    if (rxmsg.len < 4U)
    {
        rtpa_mks_unlock();
        return -RT_EINVAL;
    }

    if (rtpa_mks_checksum(cfg->node_id, rxmsg.data, rxmsg.len - 1U) != rxmsg.data[rxmsg.len - 1U])
    {
        rtpa_mks_unlock();
        return -RT_EINVAL;
    }

    if (single_status != RT_NULL)
    {
        *single_status = rxmsg.data[1];
    }
    if (limit_status != RT_NULL)
    {
        *limit_status = rxmsg.data[2];
    }
    rtpa_mks_unlock();

    return RT_EOK;
}

static int rtpa_mks_servo_can_read_direct(const struct rtpa_mks_motor_cfg *cfg,
                                          rt_uint8_t command,
                                          rt_uint8_t expected_len,
                                          struct rt_can_msg *rxmsg)
{
    rt_uint8_t payload[3];
    int ret;

    if ((cfg == RT_NULL) || (rxmsg == RT_NULL) || (expected_len < 3U))
    {
        return -RT_EINVAL;
    }

    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    payload[0] = command;
    rtpa_mks_lock();
    rtpa_mks_drain_rx_locked();
    ret = rtpa_mks_send_checked(cfg->node_id, payload, 1U);
    if (ret == RT_EOK)
    {
        ret = rtpa_mks_read_frame(cfg->node_id,
                                  command,
                                  expected_len,
                                  rxmsg,
                                  RTPA_MKS_CAN_READ_TIMEOUT_MS);
    }
    if ((ret == RT_EOK) &&
        ((rxmsg->len != expected_len) ||
         (rtpa_mks_checksum(cfg->node_id, rxmsg->data, rxmsg->len - 1U) !=
          rxmsg->data[rxmsg->len - 1U])))
    {
        ret = -RT_EINVAL;
    }
    if (ret == RT_EOK)
    {
        rtpa_mks_print_can_msg("diag-read", rxmsg);
    }
    rtpa_mks_unlock();
    return ret;
}

int rtpa_mks_servo_can_read_run_status(const struct rtpa_mks_motor_cfg *cfg,
                                       rt_uint8_t *status)
{
    struct rt_can_msg rxmsg;
    int ret;

    if (status == RT_NULL)
    {
        return -RT_EINVAL;
    }
    ret = rtpa_mks_servo_can_read_direct(cfg, RTPA_MKS_CMD_READ_RUN_STATUS, 3U, &rxmsg);
    if (ret == RT_EOK)
    {
        *status = rxmsg.data[1];
    }
    return ret;
}

int rtpa_mks_servo_can_read_position_error(const struct rtpa_mks_motor_cfg *cfg,
                                           rt_int32_t *error_counts)
{
    struct rt_can_msg rxmsg;
    rt_uint32_t raw;
    int ret;

    if (error_counts == RT_NULL)
    {
        return -RT_EINVAL;
    }
    ret = rtpa_mks_servo_can_read_direct(cfg, RTPA_MKS_CMD_READ_POSITION_ERROR, 6U, &rxmsg);
    if (ret == RT_EOK)
    {
        raw = ((rt_uint32_t)rxmsg.data[1] << 24) |
              ((rt_uint32_t)rxmsg.data[2] << 16) |
              ((rt_uint32_t)rxmsg.data[3] << 8) |
              (rt_uint32_t)rxmsg.data[4];
        *error_counts = (rt_int32_t)raw;
    }
    return ret;
}

int rtpa_mks_servo_can_read_enable_status(const struct rtpa_mks_motor_cfg *cfg,
                                          rt_uint8_t *enabled)
{
    struct rt_can_msg rxmsg;
    int ret;

    if (enabled == RT_NULL)
    {
        return -RT_EINVAL;
    }
    ret = rtpa_mks_servo_can_read_direct(cfg, RTPA_MKS_CMD_READ_ENABLE_STATUS, 3U, &rxmsg);
    if (ret == RT_EOK)
    {
        *enabled = rxmsg.data[1];
    }
    return ret;
}

int rtpa_mks_servo_can_read_io_status(const struct rtpa_mks_motor_cfg *cfg,
                                      rt_uint8_t *status)
{
    struct rt_can_msg rxmsg;
    int ret;

    if (status == RT_NULL)
    {
        return -RT_EINVAL;
    }
    ret = rtpa_mks_servo_can_read_direct(cfg, RTPA_MKS_CMD_READ_IO_STATUS, 3U, &rxmsg);
    if (ret == RT_EOK)
    {
        *status = rxmsg.data[1];
    }
    return ret;
}

int rtpa_mks_servo_can_read_position(const struct rtpa_mks_motor_cfg *cfg,
                                     struct rtpa_mks_motor_feedback *feedback)
{
    rt_uint8_t payload[3];
    struct rt_can_msg rxmsg;
    rt_tick_t now;
    rt_tick_t reopen_cooldown;
    rt_err_t reopen_ret = -RT_ERROR;
    int ret;

    if ((cfg == RT_NULL) || (feedback == RT_NULL))
    {
        return -RT_EINVAL;
    }

    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    payload[0] = RTPA_MKS_CMD_READ_POS;
    rtpa_mks_lock();
    rtpa_mks_drain_rx_locked();
    ret = rtpa_mks_send_checked(cfg->node_id, payload, 1U);
    if (ret != RT_EOK)
    {
        rtpa_mks_unlock();
        feedback->can_error_count++;
        return ret;
    }

    ret = rtpa_mks_read_frame(cfg->node_id,
                              RTPA_MKS_CMD_READ_POS,
                              8U,
                              &rxmsg,
                              RTPA_MKS_CAN_READ_TIMEOUT_MS);
    if (ret != RT_EOK)
    {
        g_read_position_timeout_streak++;
        now = rt_tick_get();
        reopen_cooldown = rt_tick_from_millisecond(
            (rt_int32_t)RTPA_MKS_READ_TIMEOUT_REOPEN_COOLDOWN_MS);
        if ((g_read_position_timeout_streak >= RTPA_MKS_READ_TIMEOUT_REOPEN_LIMIT) &&
            ((g_last_hard_reopen_tick == 0U) ||
             ((rt_tick_t)(now - g_last_hard_reopen_tick) >= reopen_cooldown)))
        {
            MKS_PRINTF("mks read-position timeout streak=%u, hard-reopen CAN RX/TX FIFO\n",
                       (unsigned)g_read_position_timeout_streak);
            reopen_ret = rtpa_mks_hard_reopen_locked(g_can_bitrate, "read-pos-timeout");
            if (reopen_ret == RT_EOK)
            {
                g_read_position_timeout_streak = 0U;
            }
        }
        if (reopen_ret != RT_EOK)
        {
            (void)rtpa_mks_recover_can_locked("read-pos-timeout");
        }
        rtpa_mks_unlock();
        feedback->can_error_count++;
        return ret;
    }

    if (rxmsg.len != 8U)
    {
        rtpa_mks_unlock();
        feedback->can_error_count++;
        return -RT_EINVAL;
    }

    if (rtpa_mks_checksum(cfg->node_id, rxmsg.data, rxmsg.len - 1U) != rxmsg.data[rxmsg.len - 1U])
    {
        rtpa_mks_unlock();
        feedback->can_error_count++;
        return -RT_EINVAL;
    }
    feedback->actual_position_counts = rtpa_mks_get_i48(&rxmsg.data[1]);
    feedback->mks_status = 0U;
    g_read_position_timeout_streak = 0U;
    rtpa_mks_unlock();

    return RT_EOK;
}

int rtpa_mks_servo_can_read_version(const struct rtpa_mks_motor_cfg *cfg,
                                    rt_uint8_t *calibration_status,
                                    rt_uint8_t *hardware_version,
                                    rt_uint32_t *firmware_version)
{
    rt_uint8_t payload[3];
    struct rt_can_msg rxmsg;
    struct rt_can_msg matched_msg;
    rt_tick_t start;
    rt_tick_t timeout;
    rt_uint32_t rx_count = 0U;
    rt_uint32_t log_count = 0U;
    rt_bool_t matched = RT_FALSE;
    int ret;

    if ((cfg == RT_NULL) || (calibration_status == RT_NULL) ||
        (hardware_version == RT_NULL) || (firmware_version == RT_NULL))
    {
        return -RT_EINVAL;
    }

    ret = rtpa_mks_servo_can_init(cfg->can_bitrate);
    if (ret != RT_EOK)
    {
        return ret;
    }

    payload[0] = RTPA_MKS_CMD_READ_VERSION;
    rtpa_mks_lock();
    rtpa_mks_drain_rx_locked();
    ret = rtpa_mks_send_checked_once_locked(cfg->node_id, payload, 1U);
    if (ret == RT_EOK)
    {
        start = rt_tick_get();
        timeout = rt_tick_from_millisecond(RTPA_MKS_CAN_READ_TIMEOUT_MS);
        while ((rt_tick_t)(rt_tick_get() - start) < timeout)
        {
            rtpa_mks_poll_can_rx();
            rtpa_mks_prepare_rx_msg(&rxmsg);
            if (rt_device_read(g_can_dev, 0, &rxmsg, sizeof(rxmsg)) == sizeof(rxmsg))
            {
                rx_count++;
                if (log_count < 16U)
                {
                    rtpa_mks_print_can_msg("version-rx-any", &rxmsg);
                    log_count++;
                }
                if ((!matched) &&
                    (rxmsg.id == cfg->node_id) &&
                    (rxmsg.len >= 1U) &&
                    (rxmsg.data[0] == RTPA_MKS_CMD_READ_VERSION))
                {
                    matched_msg = rxmsg;
                    matched = RT_TRUE;
                }
            }
            else
            {
                if (rtpa_mks_wait_next_tick() != RT_EOK)
                {
                    break;
                }
            }
        }
        MKS_PRINTF("mks version diagnostic: rx_count=%u matched=%u\n",
                   (unsigned)rx_count,
                   matched ? 1U : 0U);
        if (matched)
        {
            rxmsg = matched_msg;
            ret = RT_EOK;
        }
        else
        {
            ret = -RT_ETIMEOUT;
        }
    }
    if (ret == RT_EOK)
    {
        rtpa_mks_print_can_msg("version-raw", &rxmsg);
    }
    if ((ret == RT_EOK) && (rxmsg.len != 7U))
    {
        ret = -RT_EINVAL;
    }
    if ((ret == RT_EOK) &&
        (rtpa_mks_checksum(cfg->node_id, rxmsg.data, rxmsg.len - 1U) !=
         rxmsg.data[rxmsg.len - 1U]))
    {
        ret = -RT_EINVAL;
    }
    if (ret == RT_EOK)
    {
        *calibration_status = (rt_uint8_t)((rxmsg.data[1] >> 4) & 0x0FU);
        *hardware_version = (rt_uint8_t)(rxmsg.data[1] & 0x0FU);
        *firmware_version =
            ((rt_uint32_t)rxmsg.data[2] << 16) |
            ((rt_uint32_t)rxmsg.data[3] << 8) |
            (rt_uint32_t)rxmsg.data[4];
        rtpa_mks_print_can_msg("version", &rxmsg);
    }
    rtpa_mks_unlock();

    return ret;
}

int rtpa_mks_servo_can_probe_crc(const struct rtpa_mks_motor_cfg *cfg,
                                 rt_bool_t fixed_6b_crc,
                                 rt_uint32_t timeout_ms)
{
    struct rtpa_mks_diag_stats stats;
    int ret;

    if (cfg == RT_NULL)
    {
        return -RT_EINVAL;
    }
    if (timeout_ms == 0U)
    {
        timeout_ms = 300U;
    }

    ret = rtpa_mks_servo_can_diag_probe_range(cfg->can_bitrate,
                                               cfg->node_id,
                                               cfg->node_id,
                                               RTPA_MKS_CMD_READ_POS,
                                               fixed_6b_crc,
                                               timeout_ms,
                                               &stats);
    MKS_PRINTF("mks probe: id=%u bitrate=%u crc=%s tx=%u rx=%u valid=%u mismatch=%u ret=%d\n",
               (unsigned)cfg->node_id,
               (unsigned)cfg->can_bitrate,
               fixed_6b_crc ? "6b" : "sum8",
               (unsigned)stats.tx,
               (unsigned)stats.rx,
               (unsigned)stats.valid,
               (unsigned)stats.mismatch,
               ret);
    return ret;
}

int rtpa_mks_servo_can_probe(const struct rtpa_mks_motor_cfg *cfg, rt_uint32_t timeout_ms)
{
    return rtpa_mks_servo_can_probe_crc(cfg, RT_FALSE, timeout_ms);
}

struct rtpa_mks_diag_transport_snapshot
{
    rt_uint32_t bitrate;
    rt_uint32_t mode;
};

static void rtpa_mks_diag_snapshot_transport(
    struct rtpa_mks_diag_transport_snapshot *snapshot)
{
    snapshot->bitrate = RTPA_MKS_DEFAULT_BITRATE;
    snapshot->mode = RT_CAN_MODE_NORMAL;

    if (!g_can_lock_ready)
    {
        return;
    }

    rtpa_mks_lock();
    if (g_can_bitrate != 0U)
    {
        snapshot->bitrate = g_can_bitrate;
    }
    if (g_can_mode_valid)
    {
        snapshot->mode = g_can_mode;
    }
    rtpa_mks_unlock();
}

static int rtpa_mks_diag_restore_transport(
    const struct rtpa_mks_diag_transport_snapshot *snapshot)
{
    int ret;
    int saved_ret;

    ret = rtpa_mks_servo_can_init(snapshot->bitrate);
    if (ret == RT_EOK)
    {
        rtpa_mks_lock();
        g_can_mode_valid = RT_FALSE;
        ret = rtpa_mks_set_can_mode_locked(snapshot->mode);
        rtpa_mks_unlock();
    }
    if (ret == RT_EOK)
    {
        return RT_EOK;
    }

    saved_ret = ret;
    MKS_PRINTF("mks diagnostic restore failed: bitrate=%u mode=%u ret=%d; fallback to 500k normal\n",
               (unsigned)snapshot->bitrate,
               (unsigned)snapshot->mode,
               ret);

    ret = rtpa_mks_servo_can_init(RTPA_MKS_DEFAULT_BITRATE);
    if (ret == RT_EOK)
    {
        rtpa_mks_lock();
        g_can_mode_valid = RT_FALSE;
        ret = rtpa_mks_set_can_mode_locked(RT_CAN_MODE_NORMAL);
        rtpa_mks_unlock();
    }
    if (ret != RT_EOK)
    {
        MKS_PRINTF("mks diagnostic 500k normal fallback failed: ret=%d\n", ret);
        return ret;
    }

    return saved_ret;
}

static rt_uint8_t rtpa_mks_diag_expected_reply_len(rt_uint8_t command)
{
    if (command == RTPA_MKS_CMD_READ_POS)
    {
        return 8U;
    }
    if (command == RTPA_MKS_CMD_READ_VERSION)
    {
        return 7U;
    }

    return 0U;
}

static rt_bool_t rtpa_mks_diag_reply_valid(rt_uint32_t node_id,
                                            rt_uint8_t command,
                                            rt_bool_t fixed_6b_crc,
                                            const struct rt_can_msg *msg)
{
    rt_uint8_t expected_len;
    rt_uint8_t expected_crc;

    if (msg == RT_NULL)
    {
        return RT_FALSE;
    }

    expected_len = rtpa_mks_diag_expected_reply_len(command);
    if ((expected_len == 0U) ||
        (msg->id != node_id) ||
        (msg->ide != RT_CAN_STDID) ||
        (msg->rtr != RT_CAN_DTR) ||
        (msg->len != expected_len) ||
        (msg->data[0] != command))
    {
        return RT_FALSE;
    }

    expected_crc = fixed_6b_crc ?
                   RTPA_MKS_FIXED_CRC_VALUE :
                   rtpa_mks_checksum(node_id, msg->data, msg->len - 1U);
    return (msg->data[msg->len - 1U] == expected_crc) ? RT_TRUE : RT_FALSE;
}

static int rtpa_mks_diag_write_query_once_locked(rt_uint32_t node_id,
                                                  rt_uint8_t command,
                                                  rt_bool_t fixed_6b_crc)
{
    struct rt_can_msg msg;
    rt_size_t written;

    if ((g_can_dev == RT_NULL) || (node_id == 0U) || (node_id > 2047U) ||
        ((command != RTPA_MKS_CMD_READ_POS) &&
         (command != RTPA_MKS_CMD_READ_VERSION)))
    {
        return -RT_EINVAL;
    }

    rt_memset(&msg, 0, sizeof(msg));
    msg.id = node_id;
    msg.ide = RT_CAN_STDID;
    msg.rtr = RT_CAN_DTR;
    msg.len = 2U;
    msg.data[0] = command;
    msg.data[1] = fixed_6b_crc ?
                  RTPA_MKS_FIXED_CRC_VALUE :
                  rtpa_mks_checksum(node_id, msg.data, 1U);
    rtpa_mks_print_can_msg("diag-query-tx", &msg);

    written = rt_device_write(g_can_dev, 0, &msg, sizeof(msg));
    return (written == sizeof(msg)) ? RT_EOK : -RT_ERROR;
}

static void rtpa_mks_diag_collect_replies_locked(rt_uint32_t node_id,
                                                  rt_uint8_t command,
                                                  rt_bool_t fixed_6b_crc,
                                                  rt_uint32_t timeout_ms,
                                                  rt_uint32_t *rx_count,
                                                  rt_uint32_t *valid_count,
                                                  rt_uint32_t *mismatch_count)
{
    struct rt_can_msg rxmsg;
    rt_tick_t start;
    rt_tick_t timeout;

    start = rt_tick_get();
    timeout = rt_tick_from_millisecond(timeout_ms);
    while ((rt_tick_t)(rt_tick_get() - start) < timeout)
    {
        rtpa_mks_poll_can_rx();
        rtpa_mks_prepare_rx_msg(&rxmsg);
        if (rt_device_read(g_can_dev, 0, &rxmsg, sizeof(rxmsg)) == sizeof(rxmsg))
        {
            (*rx_count)++;
            if (rtpa_mks_diag_reply_valid(node_id,
                                          command,
                                          fixed_6b_crc,
                                          &rxmsg))
            {
                (*valid_count)++;
                break;
            }
            (*mismatch_count)++;
        }
        else if (rtpa_mks_wait_next_tick() != RT_EOK)
        {
            break;
        }
    }
}

int rtpa_mks_servo_can_diag_probe_range(rt_uint32_t bitrate,
                                        rt_uint32_t first_id,
                                        rt_uint32_t last_id,
                                        rt_uint8_t command,
                                        rt_bool_t fixed_6b_crc,
                                        rt_uint32_t timeout_ms,
                                        struct rtpa_mks_diag_stats *stats)
{
    struct rtpa_mks_diag_transport_snapshot snapshot;
    rt_uint32_t id;
    rt_bool_t can_locked = RT_FALSE;
    int restore_ret;
    int ret;

    if (stats == RT_NULL)
    {
        return -RT_EINVAL;
    }
    rt_memset(stats, 0, sizeof(*stats));

    if ((first_id > last_id) || (last_id > 2047U) ||
        ((command != RTPA_MKS_CMD_READ_POS) &&
         (command != RTPA_MKS_CMD_READ_VERSION)) ||
        (timeout_ms < 10U) || (timeout_ms > 500U))
    {
        return -RT_EINVAL;
    }

    rtpa_mks_diag_snapshot_transport(&snapshot);
    ret = rtpa_mks_servo_can_init(bitrate);
    if (ret != RT_EOK)
    {
        goto diag_restore;
    }

    rtpa_mks_lock();
    can_locked = RT_TRUE;
    g_can_mode_valid = RT_FALSE;
    ret = rtpa_mks_set_can_mode_locked(RT_CAN_MODE_NORMAL);
    if (ret != RT_EOK)
    {
        goto diag_restore;
    }

    for (id = first_id; id <= last_id; id++)
    {
        if (id == 0U)
        {
            continue;
        }

        rtpa_mks_drain_rx_locked();
        stats->tx++;
        ret = rtpa_mks_diag_write_query_once_locked(id,
                                                     command,
                                                     fixed_6b_crc);
        if (ret != RT_EOK)
        {
            MKS_PRINTF("mks diagnostic query write failed: id=%u ret=%d\n",
                       (unsigned)id,
                       ret);
            continue;
        }

        rtpa_mks_diag_collect_replies_locked(id,
                                              command,
                                              fixed_6b_crc,
                                              timeout_ms,
                                              &stats->rx,
                                              &stats->valid,
                                              &stats->mismatch);
    }

    ret = (stats->valid == 0U) ? -RT_ETIMEOUT : RT_EOK;

diag_restore:
    if (can_locked)
    {
        rtpa_mks_drain_rx_locked();
        rtpa_mks_unlock();
    }
    restore_ret = rtpa_mks_diag_restore_transport(&snapshot);
    if (restore_ret != RT_EOK)
    {
        MKS_PRINTF("mks diagnostic transport cleanup result=%d\n", restore_ret);
        return restore_ret;
    }
    return ret;
}

int rtpa_mks_servo_can_scan(rt_uint32_t bitrate,
                            rt_uint32_t first_id,
                            rt_uint32_t last_id,
                            rt_bool_t fixed_6b_crc,
                            rt_uint32_t timeout_ms)
{
    struct rtpa_mks_diag_stats stats;
    int ret;

    if ((first_id == 0U) || (first_id > last_id) || (last_id > 2047U))
    {
        return -RT_EINVAL;
    }
    if (timeout_ms == 0U)
    {
        timeout_ms = 120U;
    }

    MKS_PRINTF("mks scan: id=%u..%u bitrate=%u crc=%s timeout=%u\n",
               (unsigned)first_id,
               (unsigned)last_id,
               (unsigned)bitrate,
               fixed_6b_crc ? "6b" : "sum8",
               (unsigned)timeout_ms);

    ret = rtpa_mks_servo_can_diag_probe_range(bitrate,
                                               first_id,
                                               last_id,
                                               RTPA_MKS_CMD_READ_POS,
                                               fixed_6b_crc,
                                               timeout_ms,
                                               &stats);
    MKS_PRINTF("mks scan: tx=%u rx=%u hit_count=%u mismatch=%u ret=%d\n",
               (unsigned)stats.tx,
               (unsigned)stats.rx,
               (unsigned)stats.valid,
               (unsigned)stats.mismatch,
               ret);
    return ret;
}

int rtpa_mks_servo_can_sniff(rt_uint32_t bitrate, rt_uint32_t timeout_ms, rt_uint32_t max_frames)
{
    struct rt_can_msg rxmsg;
    rt_tick_t start;
    rt_tick_t timeout;
    rt_uint32_t rx_count = 0U;
    rt_uint32_t log_count = 0U;
    int ret;

    if (timeout_ms == 0U)
    {
        timeout_ms = 1000U;
    }
    if (max_frames == 0U)
    {
        max_frames = 64U;
    }

    ret = rtpa_mks_servo_can_init(bitrate);
    if (ret != RT_EOK)
    {
        MKS_PRINTF("mks sniff: init failed %d\n", ret);
        return ret;
    }

    rtpa_mks_lock();
    g_can_mode_valid = RT_FALSE;
    ret = rtpa_mks_set_can_mode_locked(RT_CAN_MODE_NORMAL);
    if (ret != RT_EOK)
    {
        rtpa_mks_unlock();
        MKS_PRINTF("mks sniff: set normal failed %d\n", ret);
        return ret;
    }

    MKS_PRINTF("mks sniff: bitrate=%u timeout=%u max_frames=%u\n",
               (unsigned)bitrate,
               (unsigned)timeout_ms,
               (unsigned)max_frames);
    rtpa_mks_print_can_status("sniff-before");
    rtpa_mks_print_can_fifo("sniff-before");

    start = rt_tick_get();
    timeout = rt_tick_from_millisecond(timeout_ms);
    while ((rt_tick_t)(rt_tick_get() - start) < timeout)
    {
        rtpa_mks_poll_can_rx();
        rtpa_mks_prepare_rx_msg(&rxmsg);
        if (rt_device_read(g_can_dev, 0, &rxmsg, sizeof(rxmsg)) == sizeof(rxmsg))
        {
            rx_count++;
            if (log_count < max_frames)
            {
                rtpa_mks_print_can_msg("sniff-rx", &rxmsg);
                log_count++;
            }
        }
        else
        {
            if (rtpa_mks_wait_next_tick() != RT_EOK)
            {
                rtpa_mks_unlock();
                return -RT_EINVAL;
            }
        }
    }

    rtpa_mks_print_can_status("sniff-after");
    rtpa_mks_print_can_fifo("sniff-after");
    rtpa_mks_unlock();
    MKS_PRINTF("mks sniff: rx_count=%u logged=%u\n",
               (unsigned)rx_count,
               (unsigned)log_count);
    return (rx_count == 0U) ? -RT_ETIMEOUT : RT_EOK;
}

int rtpa_mks_servo_can_loopback_test(void)
{
    rt_device_t dev;
    struct rt_can_msg txmsg;
    struct rt_can_msg rxmsg;
    rt_tick_t start;
    rt_tick_t timeout;
    rt_size_t written;
    rt_err_t ret;
    rt_uint32_t unexpected_count = 0U;
    rt_uint32_t read_log_count = 0U;
    rt_uint32_t final_i;

    ret = rtpa_mks_servo_can_init(RTPA_MKS_DEFAULT_BITRATE);
    if (ret != RT_EOK)
    {
        MKS_PRINTF("mks cantest: init failed %d\n", ret);
        return ret;
    }

    dev = g_can_dev;
    if (dev == RT_NULL)
    {
        MKS_PRINTF("mks cantest: no can device\n");
        return -RT_ENOSYS;
    }

    rtpa_mks_lock();

    ret = rtpa_mks_set_can_mode_locked(RT_CAN_MODE_LOOPBACK);
    if (ret != RT_EOK)
    {
        rtpa_mks_unlock();
        MKS_PRINTF("mks cantest: set loopback failed %d\n", ret);
        return ret;
    }
    rtpa_mks_print_can_status("loopback-before");
    rtpa_mks_print_can_fifo("loopback-before");

    rtpa_mks_poll_can_rx();
    rtpa_mks_prepare_rx_msg(&rxmsg);
    while (rt_device_read(dev, 0, &rxmsg, sizeof(rxmsg)) == sizeof(rxmsg))
    {
        rtpa_mks_poll_can_rx();
        rtpa_mks_prepare_rx_msg(&rxmsg);
    }
    rtpa_mks_print_can_fifo("after-drain");

    rt_memset(&txmsg, 0, sizeof(txmsg));
    txmsg.id = 0x123U;
    txmsg.ide = RT_CAN_STDID;
    txmsg.rtr = RT_CAN_DTR;
    txmsg.len = 3U;
    txmsg.data[0] = 0x55U;
    txmsg.data[1] = 0xAAU;
    txmsg.data[2] = 0x5AU;

    written = rt_device_write(dev, 0, &txmsg, sizeof(txmsg));
    MKS_PRINTF("mks cantest: write size=%u expect=%u\n",
               (unsigned)written,
               (unsigned)sizeof(txmsg));
    rtpa_mks_print_can_fifo("after-write");
    if (written != sizeof(txmsg))
    {
        rtpa_mks_set_can_mode_locked(RT_CAN_MODE_NORMAL);
        rtpa_mks_unlock();
        MKS_PRINTF("mks cantest: loopback write failed written=%u\n", (unsigned)written);
        return -RT_ERROR;
    }

    start = rt_tick_get();
    timeout = rt_tick_from_millisecond(RTPA_MKS_CAN_TEST_TIMEOUT_MS);
    while ((rt_tick_t)(rt_tick_get() - start) < timeout)
    {
        rt_size_t read_size;

        rtpa_mks_poll_can_rx();
        rtpa_mks_prepare_rx_msg(&rxmsg);
        read_size = rt_device_read(dev, 0, &rxmsg, sizeof(rxmsg));
        if ((read_size != 0U) && (read_log_count < 8U))
        {
            MKS_PRINTF("mks cantest: read size=%u expect=%u\n",
                       (unsigned)read_size,
                       (unsigned)sizeof(rxmsg));
            if (read_size == sizeof(rxmsg))
            {
                rtpa_mks_print_can_msg("loopback-rx", &rxmsg);
            }
            read_log_count++;
        }
        if (read_size == sizeof(rxmsg))
        {
            if ((rxmsg.id == txmsg.id) &&
                (rxmsg.len == txmsg.len) &&
                (rxmsg.data[0] == txmsg.data[0]) &&
                (rxmsg.data[1] == txmsg.data[1]) &&
                (rxmsg.data[2] == txmsg.data[2]))
            {
                rtpa_mks_set_can_mode_locked(RT_CAN_MODE_NORMAL);
                rtpa_mks_unlock();
                MKS_PRINTF("mks cantest: loopback pass\n");
                return RT_EOK;
            }
            unexpected_count++;
        }
        if (rtpa_mks_wait_next_tick() != RT_EOK)
        {
            rtpa_mks_set_can_mode_locked(RT_CAN_MODE_NORMAL);
            rtpa_mks_unlock();
            return -RT_EINVAL;
        }
    }

    rtpa_mks_print_can_status("loopback-timeout");
    rtpa_mks_print_can_fifo("loopback-timeout");
    for (final_i = 0U; final_i < 8U; final_i++)
    {
        rt_size_t read_size;

        rtpa_mks_poll_can_rx();
        rtpa_mks_prepare_rx_msg(&rxmsg);
        read_size = rt_device_read(dev, 0, &rxmsg, sizeof(rxmsg));
        MKS_PRINTF("mks cantest: final read[%u]=%u\n",
                   (unsigned)final_i,
                   (unsigned)read_size);
        if (read_size == sizeof(rxmsg))
        {
            rtpa_mks_print_can_msg("final-rx", &rxmsg);
            if ((rxmsg.id == txmsg.id) &&
                (rxmsg.len == txmsg.len) &&
                (rxmsg.data[0] == txmsg.data[0]) &&
                (rxmsg.data[1] == txmsg.data[1]) &&
                (rxmsg.data[2] == txmsg.data[2]))
            {
                rtpa_mks_set_can_mode_locked(RT_CAN_MODE_NORMAL);
                rtpa_mks_unlock();
                MKS_PRINTF("mks cantest: loopback pass after final drain\n");
                return RT_EOK;
            }
        }
        if (rtpa_mks_wait_next_tick() != RT_EOK)
        {
            rtpa_mks_set_can_mode_locked(RT_CAN_MODE_NORMAL);
            rtpa_mks_unlock();
            return -RT_EINVAL;
        }
    }

    rtpa_mks_print_can_fifo("loopback-final");
    rtpa_mks_set_can_mode_locked(RT_CAN_MODE_NORMAL);
    rtpa_mks_unlock();
    MKS_PRINTF("mks cantest: loopback rx timeout unexpected=%u\n",
               (unsigned)unexpected_count);
    return -RT_ETIMEOUT;

}

rt_int64_t rtpa_mks_turntable_mdeg_to_counts(rt_int32_t mdeg)
{
    return ((rt_int64_t)mdeg * RTPA_MKS_TURNTABLE_COUNTS_PER_DEGREE) / 1000LL;
}

rt_int64_t rtpa_mks_linear_um_to_counts(rt_int32_t um)
{
    return ((rt_int64_t)um * RTPA_MKS_ENCODER_COUNTS_PER_REV) / RTPA_MKS_LINEAR_UM_PER_REV;
}

rt_int32_t rtpa_mks_turntable_counts_to_mdeg(rt_int64_t counts)
{
    return (rt_int32_t)((counts * 1000LL) / RTPA_MKS_TURNTABLE_COUNTS_PER_DEGREE);
}

rt_int32_t rtpa_mks_linear_counts_to_um(rt_int64_t counts)
{
    return (rt_int32_t)((counts * RTPA_MKS_LINEAR_UM_PER_REV) / RTPA_MKS_ENCODER_COUNTS_PER_REV);
}
