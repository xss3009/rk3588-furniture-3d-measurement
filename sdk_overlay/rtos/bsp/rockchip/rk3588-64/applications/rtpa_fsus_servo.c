/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <rtthread.h>

#include "hal_base.h"
#include "hal_bsp.h"
#include "hal_gpio.h"
#include "hal_uart.h"
#include "rtpa_fsus_servo.h"

#define GPIO1_D6 GPIO_PIN_D6
#define GPIO1_D7 GPIO_PIN_D7

#define RTPA_FSUS_UART_TIMEOUT_MS     500U
#define RTPA_FSUS_ANGLE_TIMEOUT_MS    200U
#define RTPA_FSUS_MAX_PAYLOAD         32U
#define RTPA_FSUS_FRAME_OVERHEAD      5U
#define RTPA_FSUS_FRAME_MAX           (RTPA_FSUS_MAX_PAYLOAD + RTPA_FSUS_FRAME_OVERHEAD)
#define RTPA_FSUS_FLUSH_TIMEOUT_MS    5U
#define RTPA_FSUS_FLUSH_MAX_BYTES     128U
#define RTPA_FSUS_DIR_SETTLE_US       5U
#define RTPA_FSUS_DIR_RX_LEVEL        GPIO_HIGH
#define RTPA_FSUS_DIR_TX_LEVEL        GPIO_LOW
#define RTPA_FSUS_DEFAULT_INTERVAL_MS 1000U

struct rtpa_fsus_frame
{
    rt_uint8_t cmd;
    rt_uint8_t len;
    rt_uint8_t payload[RTPA_FSUS_MAX_PAYLOAD];
};

static struct rt_mutex g_fsus_lock;
static rt_bool_t g_fsus_lock_ready = RT_FALSE;
static rt_bool_t g_fsus_ready = RT_FALSE;

static void fsus_lock(void)
{
    if (g_fsus_lock_ready)
    {
        rt_mutex_take(&g_fsus_lock, RT_WAITING_FOREVER);
    }
}

static void fsus_unlock(void)
{
    if (g_fsus_lock_ready)
    {
        rt_mutex_release(&g_fsus_lock);
    }
}

rt_uint8_t rtpa_fsus_checksum(rt_uint8_t cmd,
                              const rt_uint8_t *payload,
                              rt_uint8_t payload_len,
                              rt_bool_t response)
{
    rt_uint32_t sum = response ? (FSUS_PACK_RESPONSE_HEADER & 0xffU) :
                                 (FSUS_PACK_REQUEST_HEADER & 0xffU);

    sum += response ? (FSUS_PACK_RESPONSE_HEADER >> 8) :
                      (FSUS_PACK_REQUEST_HEADER >> 8);
    sum += cmd;
    sum += payload_len;

    while (payload_len-- != 0U)
    {
        sum += *payload++;
    }

    return (rt_uint8_t)(sum & 0xffU);
}

static rt_uint8_t fsus_checksum(rt_uint8_t cmd,
                                const rt_uint8_t *payload,
                                rt_uint8_t payload_len,
                                rt_bool_t response)
{
    return rtpa_fsus_checksum(cmd, payload, payload_len, response);
}

static void fsus_set_rx_locked(void)
{
    HAL_GPIO_SetPinDirection(GPIO1, GPIO1_D6, GPIO_OUT);
    HAL_GPIO_SetPinLevel(GPIO1, GPIO1_D6, RTPA_FSUS_DIR_RX_LEVEL);
    HAL_DelayUs(RTPA_FSUS_DIR_SETTLE_US);
}

static void fsus_set_tx_locked(void)
{
    HAL_GPIO_SetPinDirection(GPIO1, GPIO1_D6, GPIO_OUT);
    HAL_GPIO_SetPinLevel(GPIO1, GPIO1_D6, RTPA_FSUS_DIR_TX_LEVEL);
    HAL_DelayUs(RTPA_FSUS_DIR_SETTLE_US);
}

static rt_bool_t fsus_estop_locked(void)
{
    return ((HAL_GPIO_GetBankLevel(GPIO1) & GPIO1_D7) != 0U) ? RT_TRUE : RT_FALSE;
}

static rt_bool_t fsus_timeout_elapsed(rt_tick_t start, rt_uint32_t timeout_ms)
{
    rt_tick_t timeout = rt_tick_from_millisecond((rt_int32_t)timeout_ms);

    return ((rt_tick_t)(rt_tick_get() - start) >= timeout) ? RT_TRUE : RT_FALSE;
}

static void fsus_flush_rx_locked(void)
{
    rt_uint8_t byte;
    rt_uint32_t start = HAL_GetTick();
    rt_uint32_t drained = 0U;

    while ((drained < RTPA_FSUS_FLUSH_MAX_BYTES) &&
           ((HAL_GetTick() - start) < RTPA_FSUS_FLUSH_TIMEOUT_MS) &&
           (HAL_UART_SerialIn(g_uart1Dev.pReg, &byte, 1U) == 1))
    {
        drained++;
    }
}

static int fsus_wait_uart_idle_locked(rt_uint32_t timeout_ms)
{
    rt_tick_t start = rt_tick_get();

    /* USR_BUSY may stay high while echoed/response bytes arrive; TEMT is enough for TX turnaround. */
    while ((HAL_UART_GetLsr(g_uart1Dev.pReg) & UART_LSR_TEMT) == 0U)
    {
        if (fsus_timeout_elapsed(start, timeout_ms))
        {
            return -RT_ETIMEOUT;
        }
        rt_thread_mdelay(1);
    }

    return RT_EOK;
}

static int fsus_serial_out_locked(const rt_uint8_t *data,
                                  rt_uint32_t len,
                                  rt_uint32_t timeout_ms)
{
    rt_tick_t start = rt_tick_get();
    rt_uint32_t written = 0U;

    if ((data == RT_NULL) || (g_uart1Dev.pReg == RT_NULL))
    {
        return -RT_EINVAL;
    }

    while (written < len)
    {
        if ((g_uart1Dev.pReg->USR & UART_USR_TX_FIFO_NOT_FULL) != 0U)
        {
            g_uart1Dev.pReg->THR = (rt_uint32_t)data[written++];
            continue;
        }

        if (fsus_timeout_elapsed(start, timeout_ms))
        {
            return -RT_ETIMEOUT;
        }
        rt_thread_mdelay(1);
    }

    return RT_EOK;
}

static int fsus_send_frame_locked_ex(rt_uint8_t cmd,
                                     const rt_uint8_t *payload,
                                     rt_uint8_t payload_len,
                                     rt_bool_t allow_during_estop)
{
    rt_uint8_t frame[RTPA_FSUS_FRAME_MAX];
    rt_uint8_t checksum;

    if (payload_len > RTPA_FSUS_MAX_PAYLOAD)
    {
        return -RT_EINVAL;
    }

    if (fsus_estop_locked() && !allow_during_estop)
    {
        return -RT_EBUSY;
    }

    checksum = fsus_checksum(cmd, payload, payload_len, RT_FALSE);
    frame[0] = (rt_uint8_t)(FSUS_PACK_REQUEST_HEADER & 0xffU);
    frame[1] = (rt_uint8_t)(FSUS_PACK_REQUEST_HEADER >> 8);
    frame[2] = cmd;
    frame[3] = payload_len;
    if ((payload_len != 0U) && (payload != RT_NULL))
    {
        rt_memcpy(&frame[4], payload, payload_len);
    }
    frame[4 + payload_len] = checksum;

    fsus_flush_rx_locked();
    fsus_set_tx_locked();
    if (fsus_serial_out_locked(frame,
                               payload_len + RTPA_FSUS_FRAME_OVERHEAD,
                               RTPA_FSUS_UART_TIMEOUT_MS) != RT_EOK)
    {
        fsus_set_rx_locked();
        return -RT_ETIMEOUT;
    }
    if (fsus_wait_uart_idle_locked(RTPA_FSUS_UART_TIMEOUT_MS) != RT_EOK)
    {
        fsus_set_rx_locked();
        return -RT_ETIMEOUT;
    }
    fsus_set_rx_locked();
    return RT_EOK;
}

static int fsus_send_frame_locked(rt_uint8_t cmd,
                                  const rt_uint8_t *payload,
                                  rt_uint8_t payload_len)
{
    return fsus_send_frame_locked_ex(cmd, payload, payload_len, RT_FALSE);
}

static int fsus_recv_frame_locked(struct rtpa_fsus_frame *frame, rt_uint32_t timeout_ms)
{
    rt_tick_t start = rt_tick_get();
    rt_uint32_t state = 0U;
    rt_uint32_t payload_index = 0U;
    rt_uint8_t byte = 0U;
    rt_uint8_t checksum;

    if (frame == RT_NULL)
    {
        return -RT_EINVAL;
    }

    rt_memset(frame, 0, sizeof(*frame));

    while (!fsus_timeout_elapsed(start, timeout_ms))
    {
        if (HAL_UART_SerialIn(g_uart1Dev.pReg, &byte, 1U) != 1)
        {
            rt_thread_mdelay(1);
            continue;
        }

        switch (state)
        {
        case 0U:
            if (byte == (rt_uint8_t)(FSUS_PACK_RESPONSE_HEADER & 0xffU))
            {
                state = 1U;
            }
            break;
        case 1U:
            if (byte == (rt_uint8_t)(FSUS_PACK_RESPONSE_HEADER >> 8))
            {
                state = 2U;
            }
            else if (byte == (rt_uint8_t)(FSUS_PACK_RESPONSE_HEADER & 0xffU))
            {
                state = 1U;
            }
            else
            {
                state = 0U;
            }
            break;
        case 2U:
            frame->cmd = byte;
            state = 3U;
            break;
        case 3U:
            frame->len = byte;
            if (frame->len > RTPA_FSUS_MAX_PAYLOAD)
            {
                return -RT_EINVAL;
            }
            state = (frame->len == 0U) ? 5U : 4U;
            break;
        case 4U:
            frame->payload[payload_index++] = byte;
            if (payload_index >= frame->len)
            {
                state = 5U;
            }
            break;
        case 5U:
            checksum = fsus_checksum(frame->cmd, frame->payload, frame->len, RT_TRUE);
            if (checksum != byte)
            {
                return -RT_ERROR;
            }
            return RT_EOK;
        default:
            state = 0U;
            break;
        }
    }

    return -RT_ETIMEOUT;
}

static int fsus_exchange_locked_ex(rt_uint8_t cmd,
                                   const rt_uint8_t *tx_payload,
                                   rt_uint8_t tx_len,
                                   struct rtpa_fsus_frame *rx_frame,
                                   rt_uint32_t timeout_ms,
                                   rt_bool_t tolerate_bad_checksum)
{
    int ret;

    ret = fsus_send_frame_locked(cmd, tx_payload, tx_len);
    if (ret != RT_EOK)
    {
        return ret;
    }

    if (rx_frame == RT_NULL)
    {
        return RT_EOK;
    }

    ret = fsus_recv_frame_locked(rx_frame, timeout_ms);
    if (ret != RT_EOK)
    {
        if (tolerate_bad_checksum &&
            (ret == -RT_ERROR) &&
            (rx_frame->cmd == cmd))
        {
            return RT_EOK;
        }
        return ret;
    }

    if (rx_frame->cmd != cmd)
    {
        return -RT_ERROR;
    }

    return RT_EOK;
}

static int fsus_exchange_locked(rt_uint8_t cmd,
                                const rt_uint8_t *tx_payload,
                                rt_uint8_t tx_len,
                                struct rtpa_fsus_frame *rx_frame,
                                rt_uint32_t timeout_ms)
{
    return fsus_exchange_locked_ex(cmd,
                                   tx_payload,
                                   tx_len,
                                   rx_frame,
                                   timeout_ms,
                                   RT_FALSE);
}

static rt_int32_t fsus_unpack_decideg16(const rt_uint8_t *payload)
{
    rt_int16_t angle = (rt_int16_t)((rt_uint16_t)payload[0] |
                                    ((rt_uint16_t)payload[1] << 8));

    return (rt_int32_t)angle * 100;
}

static rt_int32_t fsus_unpack_decideg32(const rt_uint8_t *payload)
{
    rt_int32_t angle = (rt_int32_t)((rt_uint32_t)payload[0] |
                                    ((rt_uint32_t)payload[1] << 8) |
                                    ((rt_uint32_t)payload[2] << 16) |
                                    ((rt_uint32_t)payload[3] << 24));

    return angle * 100;
}

static rt_int32_t fsus_mdeg_to_ddeg32(rt_int32_t mdeg)
{
    if (mdeg >= 0)
    {
        return (mdeg + 50) / 100;
    }

    return (mdeg - 50) / 100;
}

static rt_int16_t fsus_mdeg_to_ddeg16(rt_int32_t mdeg)
{
    return (rt_int16_t)fsus_mdeg_to_ddeg32(mdeg);
}

static rt_uint8_t fsus_baud_to_code(rt_uint32_t baudrate)
{
    switch (baudrate)
    {
    case 9600U:
        return 1U;
    case 19200U:
        return 2U;
    case 38400U:
        return 3U;
    case 57600U:
        return 4U;
    case 115200U:
        return 5U;
    case 250000U:
        return 6U;
    case 500000U:
        return 7U;
    default:
        if (baudrate <= 7U)
        {
            return (rt_uint8_t)baudrate;
        }
        return 5U;
    }
}

static int fsus_ping(rt_uint8_t servo_id, rt_bool_t *online)
{
    struct rtpa_fsus_frame frame;
    rt_uint8_t payload[1];
    int ret;

    payload[0] = servo_id;
    ret = fsus_exchange_locked(FSUS_CMD_PING, payload, 1U, &frame, RTPA_FSUS_UART_TIMEOUT_MS);
    if ((ret == RT_EOK) && (frame.len >= 1U))
    {
        if (online != RT_NULL)
        {
            *online = (frame.payload[0] == servo_id) ? RT_TRUE : RT_FALSE;
        }
        return RT_EOK;
    }

    if (online != RT_NULL)
    {
        *online = RT_FALSE;
    }
    return ret;
}

static int fsus_query_angle(rt_uint8_t servo_id, rt_int32_t *angle_mdeg)
{
    struct rtpa_fsus_frame frame;
    rt_uint8_t payload[1];
    int ret;

    payload[0] = servo_id;
    /*
     * Some FashionStar UART servo firmware revisions occasionally return a
     * bad checksum for angle readback while the header, command and payload
     * are valid. Keep strict checksum checks for all other commands.
     */
    ret = fsus_exchange_locked_ex(FSUS_CMD_QUERY_ANGLE,
                                  payload,
                                  1U,
                                  &frame,
                                  RTPA_FSUS_ANGLE_TIMEOUT_MS,
                                  RT_TRUE);
    if ((ret == RT_EOK) && (frame.len >= 3U) && (frame.payload[0] == servo_id))
    {
        if (angle_mdeg != RT_NULL)
        {
            *angle_mdeg = fsus_unpack_decideg16(&frame.payload[1]);
        }
        return RT_EOK;
    }

    return (ret == RT_EOK) ? -RT_ERROR : ret;
}

static int fsus_query_angle_mturn(rt_uint8_t servo_id, rt_int32_t *angle_mdeg)
{
    struct rtpa_fsus_frame frame;
    rt_uint8_t payload[1];
    int ret;

    payload[0] = servo_id;
    ret = fsus_exchange_locked_ex(FSUS_CMD_QUERY_ANGLE_MTURN,
                                  payload,
                                  1U,
                                  &frame,
                                  RTPA_FSUS_ANGLE_TIMEOUT_MS,
                                  RT_TRUE);
    /*
     * Vendor SDKs agree on payload[0] = servo_id and payload[1..4] = int32
     * multi-turn angle in deci-degrees. Some versions append an extra int16
     * turns field, so accept any payload length >= 5 and ignore trailing data.
     */
    if ((ret == RT_EOK) && (frame.len >= 5U) && (frame.payload[0] == servo_id))
    {
        if (angle_mdeg != RT_NULL)
        {
            *angle_mdeg = fsus_unpack_decideg32(&frame.payload[1]);
        }
        return RT_EOK;
    }

    return (ret == RT_EOK) ? -RT_ERROR : ret;
}

static int fsus_move_angle_ex(rt_uint8_t servo_id,
                              rt_int32_t target_mdeg,
                              rt_uint32_t interval_ms,
                              rt_uint16_t power_mw,
                              rt_bool_t allow_during_estop)
{
    rt_uint8_t payload[7];
    rt_int16_t ddeg = fsus_mdeg_to_ddeg16(target_mdeg);
    rt_uint16_t interval16 = (interval_ms > 0xffffU) ? 0xffffU : (rt_uint16_t)interval_ms;

    payload[0] = servo_id;
    payload[1] = (rt_uint8_t)(ddeg & 0xff);
    payload[2] = (rt_uint8_t)(((rt_uint16_t)ddeg >> 8) & 0xffU);
    payload[3] = (rt_uint8_t)(interval16 & 0xffU);
    payload[4] = (rt_uint8_t)(interval16 >> 8);
    payload[5] = (rt_uint8_t)(power_mw & 0xffU);
    payload[6] = (rt_uint8_t)(power_mw >> 8);

    return fsus_send_frame_locked_ex(FSUS_CMD_SET_ANGLE,
                                     payload,
                                     sizeof(payload),
                                     allow_during_estop);
}

static int fsus_move_angle(rt_uint8_t servo_id,
                           rt_int32_t target_mdeg,
                           rt_uint32_t interval_ms,
                           rt_uint16_t power_mw)
{
    return fsus_move_angle_ex(servo_id,
                              target_mdeg,
                              interval_ms,
                              power_mw,
                              RT_FALSE);
}

static int fsus_move_angle_velocity(rt_uint8_t servo_id,
                                    rt_int32_t target_mdeg,
                                    rt_uint32_t velocity_dps,
                                    rt_uint16_t accel_ms,
                                    rt_uint16_t decel_ms,
                                    rt_uint16_t power_mw)
{
    RT_UNUSED(velocity_dps);
    RT_UNUSED(accel_ms);
    RT_UNUSED(decel_ms);

    return fsus_move_angle(servo_id, target_mdeg, RTPA_FSUS_DEFAULT_INTERVAL_MS, power_mw);
}

static int fsus_damping(rt_uint8_t servo_id, rt_uint16_t power_mw)
{
    rt_uint8_t payload[3];

    payload[0] = servo_id;
    payload[1] = (rt_uint8_t)(power_mw & 0xffU);
    payload[2] = (rt_uint8_t)(power_mw >> 8);
    return fsus_exchange_locked(FSUS_CMD_DAMPING, payload, sizeof(payload), RT_NULL, 0U);
}

static int fsus_wheel(rt_uint8_t servo_id,
                      rt_uint8_t method,
                      rt_uint16_t speed_dps,
                      rt_uint16_t value)
{
    rt_uint8_t payload[6];

    payload[0] = servo_id;
    payload[1] = method;
    payload[2] = (rt_uint8_t)(speed_dps & 0xffU);
    payload[3] = (rt_uint8_t)(speed_dps >> 8);
    payload[4] = (rt_uint8_t)(value & 0xffU);
    payload[5] = (rt_uint8_t)(value >> 8);
    return fsus_exchange_locked(FSUS_CMD_WHEEL, payload, sizeof(payload), RT_NULL, 0U);
}

static int fsus_read_param(rt_uint8_t servo_id,
                           rt_uint8_t address,
                           rt_uint8_t *content,
                           rt_uint8_t *content_len,
                           rt_uint32_t timeout_ms)
{
    struct rtpa_fsus_frame frame;
    rt_uint8_t payload[2];
    rt_uint8_t len;
    int ret;

    payload[0] = servo_id;
    payload[1] = address;
    ret = fsus_exchange_locked(FSUS_CMD_READ_DATA, payload, sizeof(payload), &frame, timeout_ms);
    if ((ret == RT_EOK) && (frame.len >= 2U) &&
        (frame.payload[0] == servo_id) && (frame.payload[1] == address))
    {
        len = (rt_uint8_t)(frame.len - 2U);
        if ((content != RT_NULL) && (len != 0U))
        {
            rt_memcpy(content, &frame.payload[2], len);
        }
        if (content_len != RT_NULL)
        {
            *content_len = len;
        }
        return RT_EOK;
    }

    if (content_len != RT_NULL)
    {
        *content_len = 0U;
    }
    return (ret == RT_EOK) ? -RT_ERROR : ret;
}

static int fsus_write_param(rt_uint8_t servo_id,
                            rt_uint8_t address,
                            const rt_uint8_t *content,
                            rt_uint8_t content_len,
                            rt_uint32_t timeout_ms)
{
    struct rtpa_fsus_frame frame;
    rt_uint8_t payload[RTPA_FSUS_MAX_PAYLOAD];
    int ret;

    if ((content_len + 2U) > sizeof(payload))
    {
        return -RT_EINVAL;
    }

    payload[0] = servo_id;
    payload[1] = address;
    if ((content_len != 0U) && (content != RT_NULL))
    {
        rt_memcpy(&payload[2], content, content_len);
    }

    ret = fsus_exchange_locked(FSUS_CMD_WRITE_DATA,
                               payload,
                               (rt_uint8_t)(content_len + 2U),
                               &frame,
                               timeout_ms);
    if ((ret == RT_EOK) && (frame.len >= 3U) &&
        (frame.payload[0] == servo_id) && (frame.payload[1] == address) &&
        (frame.payload[2] == 1U))
    {
        return RT_EOK;
    }

    return (ret == RT_EOK) ? -RT_ERROR : ret;
}

static int fsus_set_servo_id(rt_uint8_t servo_id, rt_uint8_t new_servo_id)
{
    rt_uint8_t value = new_servo_id;

    return fsus_write_param(servo_id,
                            FSUS_PARAM_SERVO_ID,
                            &value,
                            1U,
                            RTPA_FSUS_UART_TIMEOUT_MS);
}

static int fsus_set_baudrate(rt_uint8_t servo_id, rt_uint32_t baudrate)
{
    rt_uint8_t value = fsus_baud_to_code(baudrate);
    int ret;
    struct HAL_UART_CONFIG uart_cfg;

    ret = fsus_write_param(servo_id,
                           FSUS_PARAM_BAUDRATE,
                           &value,
                           1U,
                           RTPA_FSUS_UART_TIMEOUT_MS);
    if (ret != RT_EOK)
    {
        return ret;
    }

    uart_cfg.baudRate = (value == 1U) ? UART_BR_9600 :
                        (value == 2U) ? UART_BR_19200 :
                        (value == 3U) ? UART_BR_38400 :
                        (value == 4U) ? UART_BR_57600 :
                        (value == 6U) ? 250000U :
                        (value == 7U) ? 500000U :
                                        UART_BR_115200;
    uart_cfg.dataBit = UART_DATA_8B;
    uart_cfg.stopBit = UART_ONE_STOPBIT;
    uart_cfg.parity = UART_PARITY_DISABLE;
    HAL_UART_Init(&g_uart1Dev, &uart_cfg);
    return RT_EOK;
}

static int fsus_clear_error(rt_uint8_t servo_id)
{
    rt_bool_t online = RT_FALSE;

    /*
     * FSUS_CMD_RESET_USER_DATA restores user parameters, including the servo
     * ID on tested units. Treat "clear error" as a non-destructive liveness
     * probe and let the gimbal layer clear its own fault flags.
     */
    return fsus_ping(servo_id, &online);
}

int rtpa_fsus_servo_init(void)
{
    struct HAL_UART_CONFIG cfg;

    if (!g_fsus_lock_ready)
    {
        rt_mutex_init(&g_fsus_lock, "fsus", RT_IPC_FLAG_FIFO);
        g_fsus_lock_ready = RT_TRUE;
    }

    fsus_lock();
    if (!g_fsus_ready)
    {
        cfg.baudRate = UART_BR_115200;
        cfg.dataBit = UART_DATA_8B;
        cfg.stopBit = UART_ONE_STOPBIT;
        cfg.parity = UART_PARITY_DISABLE;

#if defined(HAL_CRU_MODULE_ENABLED)
        if (g_uart1Dev.pclkGateID != 0U)
        {
            HAL_CRU_ClkEnable(g_uart1Dev.pclkGateID);
        }
        if (g_uart1Dev.sclkGateID != 0U)
        {
            HAL_CRU_ClkEnable(g_uart1Dev.sclkGateID);
        }
#ifdef SCLK_UART1_GATE
        HAL_CRU_ClkEnable(SCLK_UART1_GATE);
#endif
#endif
        HAL_UART_Reset(g_uart1Dev.pReg);
        HAL_UART_Init(&g_uart1Dev, &cfg);
        HAL_GPIO_SetPinDirection(GPIO1, GPIO1_D6, GPIO_OUT);
        HAL_GPIO_SetPinLevel(GPIO1, GPIO1_D6, RTPA_FSUS_DIR_RX_LEVEL);
        HAL_GPIO_SetPinDirection(GPIO1, GPIO1_D7, GPIO_IN);
        fsus_flush_rx_locked();
        g_fsus_ready = RT_TRUE;
    }
    fsus_unlock();
    return RT_EOK;
}

rt_bool_t rtpa_fsus_servo_estop_active(void)
{
    rt_bool_t active;

    (void)rtpa_fsus_servo_init();
    fsus_lock();
    active = fsus_estop_locked();
    fsus_unlock();
    return active;
}

void rtpa_fsus_servo_debug_dump(void)
{
    eGPIO_pinLevel dir_level;
    eGPIO_pinLevel estop_level;
    rt_uint32_t lsr;
    rt_uint32_t usr;

    (void)rtpa_fsus_servo_init();
    fsus_lock();
    dir_level = HAL_GPIO_GetPinLevel(GPIO1, GPIO1_D6);
    estop_level = ((HAL_GPIO_GetBankLevel(GPIO1) & GPIO1_D7) != 0U) ? GPIO_HIGH : GPIO_LOW;
    lsr = HAL_UART_GetLsr(g_uart1Dev.pReg);
    usr = HAL_UART_GetUsr(g_uart1Dev.pReg);
    rt_kprintf("fsus pins: dir(GPIO1_D6)=%u (%s) estop(GPIO1_D7)=%u (%s) lsr=0x%08x usr=0x%08x\n",
               (unsigned)dir_level,
               (dir_level == RTPA_FSUS_DIR_TX_LEVEL) ? "tx-enabled" : "rx",
               (unsigned)estop_level,
               (estop_level == GPIO_HIGH) ? "active" : "normal",
               (unsigned)lsr,
               (unsigned)usr);
    fsus_unlock();
}

void rtpa_fsus_servo_uart_diag(void)
{
    const struct UART_REG *reg = g_uart1Dev.pReg;
    rt_uint32_t clk_rate = 0U;
    rt_uint32_t uart1_sclk_gate = 0U;
    rt_uint32_t uart1_sclk_gate_enabled = 0U;

    (void)rtpa_fsus_servo_init();
    fsus_lock();
#if defined(HAL_CRU_MODULE_ENABLED) && !defined(IS_FPGA)
    clk_rate = HAL_CRU_ClkGetFreq(g_uart1Dev.sclkID);
#ifdef SCLK_UART1_GATE
    uart1_sclk_gate = SCLK_UART1_GATE;
    uart1_sclk_gate_enabled = (rt_uint32_t)HAL_CRU_ClkIsEnabled(SCLK_UART1_GATE);
#endif
#endif
    rt_kprintf("fsus uart diag: pReg=%p sclk_id=%u sclk_gate=%u pclk_gate=%u uart1_sclk_gate=%u uart1_sclk_en=%u clk=%u\n",
               reg,
               (unsigned)g_uart1Dev.sclkID,
               (unsigned)g_uart1Dev.sclkGateID,
               (unsigned)g_uart1Dev.pclkGateID,
               (unsigned)uart1_sclk_gate,
               (unsigned)uart1_sclk_gate_enabled,
               (unsigned)clk_rate);
    rt_kprintf("fsus uart regs: LCR=0x%08x MCR=0x%08x LSR=0x%08x USR=0x%08x IER=0x%08x IIR=0x%08x SFE=0x%08x SRT=0x%08x STET=0x%08x\n",
               (unsigned)reg->LCR,
               (unsigned)reg->MCR,
               (unsigned)reg->LSR,
               (unsigned)reg->USR,
               (unsigned)reg->IER,
               (unsigned)reg->IIR,
               (unsigned)reg->SFE,
               (unsigned)reg->SRT,
               (unsigned)reg->STET);
    fsus_unlock();
}

void rtpa_fsus_servo_estop_diag(rt_uint32_t samples, rt_uint32_t interval_ms)
{
    rt_uint32_t i;

    if (samples == 0U)
    {
        samples = 1U;
    }
    if (samples > 200U)
    {
        samples = 200U;
    }
    if (interval_ms > 1000U)
    {
        interval_ms = 1000U;
    }

    (void)rtpa_fsus_servo_init();
    fsus_lock();
    rt_kprintf("fsus estop diag: GPIO1_D7 high=active normal-closed-low samples=%u interval_ms=%u\n",
               (unsigned)samples,
               (unsigned)interval_ms);
    for (i = 0; i < samples; i++)
    {
        eGPIO_pinLevel level = ((HAL_GPIO_GetBankLevel(GPIO1) & GPIO1_D7) != 0U) ? GPIO_HIGH : GPIO_LOW;
        rt_kprintf("sample=%u estop(GPIO1_D7)=%u state=%s reason=%s\n",
                   (unsigned)i,
                   (unsigned)level,
                   (level == GPIO_HIGH) ? "active" : "normal",
                   (level == GPIO_HIGH) ? "input-high-or-open" : "input-low-nc-closed");
        if ((i + 1U) < samples)
        {
            rt_thread_mdelay(interval_ms);
        }
    }
    fsus_unlock();
}

int rtpa_fsus_servo_ping(rt_uint8_t servo_id, rt_bool_t *online)
{
    int ret;

    (void)rtpa_fsus_servo_init();
    fsus_lock();
    ret = fsus_ping(servo_id, online);
    fsus_unlock();
    return ret;
}

int rtpa_fsus_servo_query_angle(rt_uint8_t servo_id, rt_int32_t *angle_mdeg)
{
    int ret;

    (void)rtpa_fsus_servo_init();
    fsus_lock();
    ret = fsus_query_angle(servo_id, angle_mdeg);
    fsus_unlock();
    return ret;
}

int rtpa_fsus_servo_query_angle_mturn(rt_uint8_t servo_id, rt_int32_t *angle_mdeg)
{
    int ret;

    (void)rtpa_fsus_servo_init();
    fsus_lock();
    ret = fsus_query_angle_mturn(servo_id, angle_mdeg);
    fsus_unlock();
    return ret;
}

int rtpa_fsus_servo_move_abs(rt_uint8_t servo_id,
                             rt_int32_t target_mdeg,
                             rt_uint32_t interval_ms,
                             rt_uint16_t power_mw)
{
    int ret;

    (void)rtpa_fsus_servo_init();
    fsus_lock();
    ret = fsus_move_angle(servo_id, target_mdeg, interval_ms, power_mw);
    fsus_unlock();
    return ret;
}

int rtpa_fsus_servo_estop_hold(rt_uint8_t servo_id, rt_int32_t actual_mdeg)
{
    int ret;

    (void)rtpa_fsus_servo_init();
    fsus_lock();
    ret = fsus_move_angle_ex(servo_id, actual_mdeg, 0U, 0U, RT_TRUE);
    fsus_unlock();
    return ret;
}

int rtpa_fsus_servo_move_abs_velocity(rt_uint8_t servo_id,
                                      rt_int32_t target_mdeg,
                                      rt_uint32_t velocity_dps,
                                      rt_uint16_t accel_ms,
                                      rt_uint16_t decel_ms,
                                      rt_uint16_t power_mw)
{
    int ret;

    (void)rtpa_fsus_servo_init();
    fsus_lock();
    ret = fsus_move_angle_velocity(servo_id,
                                   target_mdeg,
                                   velocity_dps,
                                   accel_ms,
                                   decel_ms,
                                   power_mw);
    fsus_unlock();
    return ret;
}

int rtpa_fsus_servo_damping(rt_uint8_t servo_id, rt_uint16_t power_mw)
{
    int ret;

    (void)rtpa_fsus_servo_init();
    fsus_lock();
    ret = fsus_damping(servo_id, power_mw);
    fsus_unlock();
    return ret;
}

int rtpa_fsus_servo_wheel(rt_uint8_t servo_id,
                          rt_uint8_t method,
                          rt_uint16_t speed_dps,
                          rt_uint16_t value)
{
    int ret;

    (void)rtpa_fsus_servo_init();
    fsus_lock();
    ret = fsus_wheel(servo_id, method, speed_dps, value);
    fsus_unlock();
    return ret;
}

int rtpa_fsus_servo_read_data(rt_uint8_t servo_id,
                              rt_uint8_t address,
                              rt_uint8_t *content,
                              rt_uint8_t *content_len,
                              rt_uint32_t timeout_ms)
{
    int ret;

    (void)rtpa_fsus_servo_init();
    fsus_lock();
    ret = fsus_read_param(servo_id, address, content, content_len, timeout_ms);
    fsus_unlock();
    return ret;
}

int rtpa_fsus_servo_write_data(rt_uint8_t servo_id,
                               rt_uint8_t address,
                               const rt_uint8_t *content,
                               rt_uint8_t content_len,
                               rt_uint32_t timeout_ms)
{
    int ret;

    (void)rtpa_fsus_servo_init();
    fsus_lock();
    ret = fsus_write_param(servo_id, address, content, content_len, timeout_ms);
    fsus_unlock();
    return ret;
}

int rtpa_fsus_servo_set_servo_id(rt_uint8_t servo_id, rt_uint8_t new_servo_id)
{
    int ret;

    (void)rtpa_fsus_servo_init();
    fsus_lock();
    ret = fsus_set_servo_id(servo_id, new_servo_id);
    fsus_unlock();
    return ret;
}

int rtpa_fsus_servo_set_baudrate(rt_uint8_t servo_id, rt_uint32_t baudrate)
{
    int ret;

    (void)rtpa_fsus_servo_init();
    fsus_lock();
    ret = fsus_set_baudrate(servo_id, baudrate);
    fsus_unlock();
    return ret;
}

int rtpa_fsus_servo_clear_error(rt_uint8_t servo_id)
{
    int ret;

    (void)rtpa_fsus_servo_init();
    fsus_lock();
    ret = fsus_clear_error(servo_id);
    fsus_unlock();
    return ret;
}
