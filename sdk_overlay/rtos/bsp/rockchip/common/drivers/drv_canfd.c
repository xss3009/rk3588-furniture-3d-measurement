/**
  * Copyright (c) 2021 Fuzhou Rockchip Electronics Co., Ltd
  *
  * SPDX-License-Identifier: Apache-2.0
  ******************************************************************************
  * @file    drv_canfd.c
  * @version V0.1
  * @brief  canfd interface
  *
  * Change Logs:
  * Date           Author          Notes
  * 2021-04-29     Elaine.Zhang      first implementation
  *
  ******************************************************************************
  */

/** @addtogroup RKBSP_Driver_Reference
*  @{
*/

/** @addtogroup CANFD
 *  @{
 */

/** @defgroup CANFDn_How_To_Use How To Use
 *  @{

The CANFD driver use to configure CAN work mode and bit rate, and CAN bus transmits and receives data,
 it can be used in the following three scenarios:

- **Configure CAN**:
    - The device set CAN work mode and bit rate by rockchip_canfd_control(struct rt_can_device *can, int cmd, void *arg);
    - The device set CAN work mode and bit rate directly by rockchip_canfd_init(struct CAN_REG *pcan, rt_uint32_t baud, rt_uint32_t mode);

- **CAN Tx**:
    - The CAN bus transmit by rockchip_canfd_sendmsg(struct rt_can_device *can, const void *buf, rt_uint32_t boxno);

- **CAN Rx**:
    - The CAN bus receive In the interrupt function by HAL_CAN_Receive(CANx, RxMessage) and rockchip_canfd_recvmsg(struct rt_can_device *can, void *buf, rt_uint32_t boxno);

 @} */

#include <rtthread.h>
#include <rtdevice.h>
#include <stdint.h>
#include <board.h>
#include <rthw.h>

#include "hal_base.h"
#include "hal_bsp.h"

#ifdef RT_USING_CAN

#define ROCKCHIP_CAN_CLK_RATE       200000000
#define ROCKCHIP_CANFD_TX_POLL_US   20000

static uint32_t tx_finsh = 0, rx_finsh = 0, rx_full = 0, err_int = 0;

struct rockchip_canfd
{
    const struct HAL_CANFD_DEV *dev;
    struct CANFD_CONFIG *configs;
    struct CANFD_MSG *RxMessage;
    struct CANFD_MSG *TxMessage;
    void *irq;
};

static rt_err_t rockchip_canfd_baud_to_bps(rt_uint32_t baud, eCANFD_Bps *bps)
{
    if (bps == RT_NULL)
    {
        return -RT_EINVAL;
    }

    switch (baud)
    {
    case CANFD5MBaud:
        *bps = CANFD_BPS_5MBAUD;
        break;
    case CANFD4MBaud:
        *bps = CANFD_BPS_4MBAUD;
        break;
    case CANFD3MBaud:
        *bps = CANFD_BPS_3MBAUD;
        break;
    case CANFD2MBaud:
        *bps = CANFD_BPS_2MBAUD;
        break;
    case CAN1MBaud:
        *bps = CANFD_BPS_1MBAUD;
        break;
    case CAN800kBaud:
        *bps = CANFD_BPS_800KBAUD;
        break;
    case CAN500kBaud:
        *bps = CANFD_BPS_500KBAUD;
        break;
    case CAN250kBaud:
        *bps = CANFD_BPS_250KBAUD;
        break;
    case CAN125kBaud:
        *bps = CANFD_BPS_125KBAUD;
        break;
    case CAN100kBaud:
        *bps = CANFD_BPS_100KBAUD;
        break;
    case CAN50kBaud:
        *bps = CANFD_BPS_50KBAUD;
        break;
    default:
        return -RT_EINVAL;
    }

    return RT_EOK;
}

static void rockchip_canfd_free_buffers(struct rockchip_canfd *rkcan)
{
    if (rkcan == RT_NULL)
    {
        return;
    }

    if (rkcan->configs != RT_NULL)
    {
        rt_free(rkcan->configs);
        rkcan->configs = RT_NULL;
    }
    if (rkcan->TxMessage != RT_NULL)
    {
        rt_free(rkcan->TxMessage);
        rkcan->TxMessage = RT_NULL;
    }
    if (rkcan->RxMessage != RT_NULL)
    {
        rt_free(rkcan->RxMessage);
        rkcan->RxMessage = RT_NULL;
    }
}

static rt_err_t rockchip_canfd_alloc_buffers(struct rockchip_canfd *rkcan)
{
    if (rkcan == RT_NULL)
    {
        return -RT_EINVAL;
    }

    rkcan->configs = rt_calloc(1, sizeof(struct CANFD_CONFIG));
    rkcan->TxMessage = rt_calloc(1, sizeof(struct CANFD_MSG));
    rkcan->RxMessage = rt_calloc(1, sizeof(struct CANFD_MSG));
    if ((rkcan->configs == RT_NULL) ||
            (rkcan->TxMessage == RT_NULL) ||
            (rkcan->RxMessage == RT_NULL))
    {
        rockchip_canfd_free_buffers(rkcan);
        return -RT_ENOMEM;
    }

    return RT_EOK;
}

static rt_err_t rockchip_canfd_prepare_hw(const struct HAL_CANFD_DEV *dev,
        uint32_t resetID, uint32_t pResetID)
{
    if (dev == RT_NULL)
    {
        return -RT_EINVAL;
    }

    if (HAL_CRU_ClkEnable(dev->pclkGateID) != HAL_OK)
    {
        return -RT_ERROR;
    }
    if (HAL_CRU_ClkEnable(dev->sclkGateID) != HAL_OK)
    {
        HAL_CRU_ClkDisable(dev->pclkGateID);
        return -RT_ERROR;
    }

    if (HAL_CRU_ClkResetAssert(resetID) != HAL_OK)
    {
        goto err_disable_clocks;
    }
    if (HAL_CRU_ClkResetAssert(pResetID) != HAL_OK)
    {
        goto err_disable_clocks;
    }
    HAL_DelayUs(10);
    if (HAL_CRU_ClkSetFreq(dev->sclkID, ROCKCHIP_CAN_CLK_RATE) != HAL_OK)
    {
        goto err_disable_clocks;
    }
    if (HAL_CRU_ClkResetDeassert(pResetID) != HAL_OK)
    {
        goto err_disable_clocks;
    }
    if (HAL_CRU_ClkResetDeassert(resetID) != HAL_OK)
    {
        goto err_disable_clocks;
    }

    return RT_EOK;

err_disable_clocks:
    HAL_CRU_ClkDisable(dev->sclkGateID);
    HAL_CRU_ClkDisable(dev->pclkGateID);
    return -RT_ERROR;
}

static rt_bool_t rockchip_canfd_rx_ready(struct rt_can_device *can)
{
    if ((can == RT_NULL) || (can->can_rx == RT_NULL))
    {
        return RT_FALSE;
    }

    return (can->parent.open_flag & RT_DEVICE_FLAG_INT_RX) ? RT_TRUE : RT_FALSE;
}

static rt_bool_t rockchip_canfd_tx_ready(struct rt_can_device *can)
{
    if ((can == RT_NULL) || (can->can_tx == RT_NULL))
    {
        return RT_FALSE;
    }

    return (can->parent.open_flag & RT_DEVICE_FLAG_INT_TX) ? RT_TRUE : RT_FALSE;
}

static rt_bool_t rockchip_canfd_tx_error_is_fatal(rt_uint32_t status)
{
    return ((status & CAN_INT_BUS_OFF_INT_MASK) != 0U) ? RT_TRUE : RT_FALSE;
}

static void rockchip_canfd_handle_polled_status(struct rt_can_device *can,
        struct rockchip_canfd *rkcan,
        rt_uint32_t status,
        rt_uint32_t boxno)
{
    if ((can == RT_NULL) || (rkcan == RT_NULL) || (rkcan->dev == RT_NULL))
    {
        return;
    }

    if (status & rx_finsh)
    {
        HAL_CANFD_Receive(rkcan->dev->pReg, rkcan->RxMessage);
        if (rockchip_canfd_rx_ready(can))
        {
            rt_hw_can_isr(can, RT_CAN_EVENT_RX_IND);
        }
    }

    if (status & rx_full)
    {
        if (rockchip_canfd_rx_ready(can))
        {
            rt_hw_can_isr(can, RT_CAN_EVENT_RXOF_IND);
        }
    }

    if ((status & err_int) && !(status & tx_finsh) &&
            rockchip_canfd_tx_error_is_fatal(status))
    {
        if (rockchip_canfd_tx_ready(can))
        {
            rt_hw_can_isr(can, RT_CAN_EVENT_TX_FAIL | (boxno << 8));
        }
    }
    if (status & tx_finsh)
    {
        if (rockchip_canfd_tx_ready(can))
        {
            rt_hw_can_isr(can, RT_CAN_EVENT_TX_DONE | (boxno << 8));
        }
    }
}

static void rockchip_canfd_poll_tx_done(struct rt_can_device *can,
        struct rockchip_canfd *rkcan,
        rt_uint32_t boxno)
{
    rt_uint32_t i;
    rt_bool_t fatal_error = RT_FALSE;

    if ((can == RT_NULL) || (rkcan == RT_NULL) || (rkcan->dev == RT_NULL))
    {
        return;
    }

    /* AMP guests may miss peripheral interrupts when the GIC route is owned by
     * Linux or left masked. Poll briefly so RT-Thread CAN writes still complete. */
    for (i = 0; i < ROCKCHIP_CANFD_TX_POLL_US; i++)
    {
        rt_uint32_t status = HAL_CANFD_GetInterrupt(rkcan->dev->pReg);

        if (status != 0U)
        {
            rockchip_canfd_handle_polled_status(can, rkcan, status, boxno);
            if (status & tx_finsh)
            {
                return;
            }
            if (status & err_int)
            {
                if (rockchip_canfd_tx_error_is_fatal(status))
                {
                    fatal_error = RT_TRUE;
                    return;
                }
            }
        }

        HAL_DelayUs(1);
    }

    /* Some AMP setups can successfully place the frame on the bus while the
     * TX-done interrupt bit never reaches RT-Thread. In that case upper
     * rt_device_write() retries the same CAN frame many times even though a
     * logic analyzer shows valid traffic on the bus. When transmit returned
     * HAL_OK and no fatal bus-off error appeared within the poll window, treat
     * the transfer as done and let protocol-level reply/position feedback
     * handle true no-response cases. */
    if (!fatal_error && rockchip_canfd_tx_ready(can))
    {
        rt_hw_can_isr(can, RT_CAN_EVENT_TX_DONE | (boxno << 8));
    }
}

static void rockchip_canfd_poll_rx(struct rt_can_device *can,
        struct rockchip_canfd *rkcan)
{
    rt_uint32_t status;

    if ((can == RT_NULL) || (rkcan == RT_NULL) || (rkcan->dev == RT_NULL))
    {
        return;
    }

    status = HAL_CANFD_GetInterrupt(rkcan->dev->pReg);
    if (status != 0U)
    {
        rockchip_canfd_handle_polled_status(can, rkcan, status, 0);
    }
}

/********************* Public Function Definition ****************************/

/** @defgroup CANFD_Public_Functions Public Functions
 *  @{
 */

/**
 * @brief  rockchip canfd init.
 * @param can: rt_can_device.
 * @param baud: canfd bit rate
 * @param mode: canfd work mode
 */
static rt_err_t rockchip_canfd_init(struct rt_can_device *can, rt_uint32_t baud, rt_uint32_t mode)
{
    struct rockchip_canfd *rkcan;
    eCANFD_Bps bps;
    rt_bool_t nbps_custom = RT_FALSE;
#ifdef RT_CAN_USING_CANFD
    rt_bool_t dbps_custom = RT_FALSE;
#endif

    if (can == RT_NULL)
    {
        return -RT_EINVAL;
    }

    rkcan = (struct rockchip_canfd *) can->parent.user_data;

    if ((rkcan == RT_NULL) ||
            (rkcan->configs == RT_NULL) ||
            (rkcan->RxMessage == RT_NULL) ||
            (rkcan->TxMessage == RT_NULL))
    {
        return -RT_EINVAL;
    }

    if (rockchip_canfd_baud_to_bps(baud, &bps) != RT_EOK)
    {
        nbps_custom = RT_TRUE;
        bps = CANFD_BPS_1MBAUD;
    }

#ifdef RT_CAN_USING_CANFD
    if (can->config.enable_canfd)
    {
        eCANFD_Bps data_bps_enum;
        if (rockchip_canfd_baud_to_bps(can->config.baud_rate_fd, &data_bps_enum) != RT_EOK)
            dbps_custom = RT_TRUE;
    }
#endif

    rkcan->configs->bps = bps;
    rkcan->configs->canfdMode = 0U;
    switch (mode)
    {
    case RT_CAN_MODE_NORMAL:
        break;
    case RT_CAN_MODE_LISTEN:
        rkcan->configs->canfdMode |= CANFD_MODE_LISTENONLY;
        break;
    case RT_CAN_MODE_LOOPBACK:
        rkcan->configs->canfdMode |= CANFD_MODE_LOOPBACK;
        break;
    case RT_CAN_MODE_LOOPBACKANLISTEN:
        rkcan->configs->canfdMode |= CANFD_MODE_LOOPBACK | CANFD_MODE_LISTENONLY;
        break;
    default:
        return -RT_EINVAL;
    }
#ifdef RT_CAN_USING_CANFD
    if (can->config.enable_canfd)
    {
        rkcan->configs->canfdMode |= CANFD_MODE_FD;
    }
#endif
    if (HAL_CANFD_Init(rkcan->dev->pReg, rkcan->configs) != HAL_OK)
    {
        return -RT_ERROR;
    }

    if (nbps_custom)
    {
        rt_kprintf("canfd: custom arb baud %u Hz\n", baud);
        HAL_CANFD_SetNBpsHz(rkcan->dev->pReg, baud);
        rt_kprintf("canfd: FD_NOMINAL_BITTIMING=0x%08x\n",
                   (unsigned)rkcan->dev->pReg->FD_NOMINAL_BITTIMING);
    }

#ifdef RT_CAN_USING_CANFD
    if (can->config.enable_canfd)
    {
        if (dbps_custom)
        {
            rt_kprintf("canfd: custom data baud %u Hz\n", can->config.baud_rate_fd);
            HAL_CANFD_SetDBpsHz(rkcan->dev->pReg, can->config.baud_rate_fd);
            rt_kprintf("canfd: FD_DATA_BITTIMING=0x%08x TDC=0x%08x\n",
                       (unsigned)rkcan->dev->pReg->FD_DATA_BITTIMING,
                       (unsigned)rkcan->dev->pReg->TRANSMIT_DELAY_COMPENSATION);
        }
        else
        {
            eCANFD_Bps data_bps_enum;
            rockchip_canfd_baud_to_bps(can->config.baud_rate_fd, &data_bps_enum);
            if (HAL_CANFD_SetDBps(rkcan->dev->pReg, data_bps_enum) != HAL_OK)
            {
                return -RT_ERROR;
            }
        }
    }
#endif

    if (HAL_CANFD_Start(rkcan->dev->pReg) != HAL_OK)
    {
        return -RT_ERROR;
    }

    return RT_EOK;
}

/**
 * @brief  rockchip canfd configure.
 * @param can: rt_can_device.
 * @param config: struct can_configure
 * @retval RT_EOK
 */
static rt_err_t rockchip_canfd_configure(struct rt_can_device *can, struct can_configure *config)
{
    if (config == RT_NULL)
    {
        return -RT_EINVAL;
    }

    return rockchip_canfd_init(can, config->baud_rate, config->mode);
}

/**
 * @brief  rockchip canfd control.
 * @param cmd: command.
 * @param arg: void
 * @retval RT_EOK
 */
static rt_err_t rockchip_canfd_control(struct rt_can_device *can, int cmd, void *arg)
{
    struct rockchip_canfd *rkcan;
    rt_uint32_t argval;

    if (can == RT_NULL)
    {
        return -RT_EINVAL;
    }

    rkcan = (struct rockchip_canfd *) can->parent.user_data;
    if (rkcan == RT_NULL)
    {
        return -RT_EINVAL;
    }

    switch (cmd)
    {
    case RT_DEVICE_CTRL_SET_INT:
        RT_UNUSED(arg);
        rt_hw_interrupt_umask(rkcan->dev->irqNum);
        break;
    case RT_DEVICE_CTRL_CLR_INT:
        rt_hw_interrupt_mask(rkcan->dev->irqNum);
        (void)HAL_CANFD_GetInterrupt(rkcan->dev->pReg);
        (void)HAL_GIC_ClearPending(rkcan->dev->irqNum);
        break;
    case RT_CAN_CMD_SET_MODE:
        argval = (rt_uint32_t)(uintptr_t)arg;
        if (argval != RT_CAN_MODE_NORMAL &&
                argval != RT_CAN_MODE_LISTEN &&
                argval != RT_CAN_MODE_LOOPBACK &&
                argval != RT_CAN_MODE_LOOPBACKANLISTEN)
        {
            return RT_ERROR;
        }
        if (argval != can->config.mode)
        {
            can->config.mode = argval;
        }
        return rockchip_canfd_init(can, can->config.baud_rate, can->config.mode);
    case RT_CAN_CMD_SET_BAUD:
        argval = (rt_uint32_t)(uintptr_t)arg;
        can->config.baud_rate = argval;
        return rockchip_canfd_init(can, can->config.baud_rate, can->config.mode);
#ifdef RT_CAN_USING_CANFD
    case RT_CAN_CMD_SET_CANFD:
        argval = ((rt_uint32_t)(uintptr_t)arg) ? 1U : 0U;
        can->config.enable_canfd = argval;
        return rockchip_canfd_init(can, can->config.baud_rate, can->config.mode);
    case RT_CAN_CMD_SET_BAUD_FD:
        argval = (rt_uint32_t)(uintptr_t)arg;
        can->config.baud_rate_fd = argval;
        return rockchip_canfd_init(can, can->config.baud_rate, can->config.mode);
#endif
    case RT_CAN_CMD_GET_STATUS:
    {
        rt_uint32_t errtype;

        rockchip_canfd_poll_rx(can, rkcan);

        errtype = rkcan->dev->pReg->RXERRORCNT;
        can->status.rcverrcnt = errtype ;
        errtype = rkcan->dev->pReg->TXERRORCNT;
        can->status.snderrcnt = errtype ;
        errtype = rkcan->dev->pReg->ERROR_CODE;

        can->status.errcode = errtype ;
        if (arg != &can->status)
        {
            rt_memcpy(arg, &can->status, sizeof(can->status));
        }
    }
    break;
    default:
        return -RT_ENOSYS;
    }

    return RT_EOK;
}

/**
 * @brief  rockchip canfd sendmsg.
 * @param can: rt_can_device.
 * @param buf: sendmsg
 * @param boxno: sendmsg size
 * @retval RT_EOK
 */
static int rockchip_canfd_sendmsg(struct rt_can_device *can, const void *buf, rt_uint32_t boxno)
{
    struct rockchip_canfd *rkcan;
    struct rt_can_msg *pmsg = (struct rt_can_msg *) buf;
    rt_uint32_t len;
    int i;

    if (can == RT_NULL)
    {
        return -RT_EINVAL;
    }

    rkcan = (struct rockchip_canfd *) can->parent.user_data;
    if ((rkcan == RT_NULL) || (rkcan->TxMessage == RT_NULL) || (pmsg == RT_NULL))
    {
        return -RT_EINVAL;
    }

    len = pmsg->len;
    if (len > sizeof(rkcan->TxMessage->data))
    {
        len = sizeof(rkcan->TxMessage->data);
    }

    rkcan->TxMessage->stdId = pmsg->id;
    rkcan->TxMessage->extId = pmsg->id;
    rkcan->TxMessage->rtr = pmsg->rtr;
    rkcan->TxMessage->ide = pmsg->ide;
    rkcan->TxMessage->dlc = (uint8_t)len;

#ifdef RT_CAN_USING_CANFD
    if (pmsg->fd_frame)
    {
        rkcan->TxMessage->fdf = CANFD_FD_FORMAT;
        rkcan->TxMessage->brs = pmsg->brs ? 1U : 0U;
    }
    else
#endif
    {
        rkcan->TxMessage->fdf = CANFD_FORMAT;
    }
    for (i = 0; i < rkcan->TxMessage->dlc; i++)
    {
        rkcan->TxMessage->data[i] = pmsg->data[i];
    }
    if (HAL_CANFD_Transmit(rkcan->dev->pReg, rkcan->TxMessage) != HAL_OK)
    {
        return -RT_ERROR;
    }

    rockchip_canfd_poll_tx_done(can, rkcan, boxno);

    return RT_EOK;
}

/**
 * @brief  rockchip canfd recvmsg.
 * @param can: rt_can_device.
 * @param buf: recvmsg
 * @param boxno: recvmsg size
 * @retval RT_EOK
 */
static int rockchip_canfd_recvmsg(struct rt_can_device *can, void *buf, rt_uint32_t boxno)
{
    struct rockchip_canfd *rkcan;
    struct rt_can_msg *pmsg = (struct rt_can_msg *) buf;
    rt_uint32_t len;
    int i;

    if ((can == RT_NULL) || (buf == RT_NULL))
    {
        return -RT_EINVAL;
    }

    rkcan = (struct rockchip_canfd *) can->parent.user_data;
    if ((rkcan == RT_NULL) || (rkcan->RxMessage == RT_NULL))
    {
        return -RT_EINVAL;
    }

    pmsg->ide = (rt_uint32_t) rkcan->RxMessage->ide;
    if (rkcan->RxMessage->ide == 1)
        pmsg->id = rkcan->RxMessage->extId;
    else
        pmsg->id = rkcan->RxMessage->stdId;

    len = rkcan->RxMessage->dlc;
    if (len > sizeof(pmsg->data))
    {
        len = sizeof(pmsg->data);
    }

    pmsg->len = len;
    pmsg->rtr = rkcan->RxMessage->rtr;
    pmsg->hdr = 0;
#ifdef RT_CAN_USING_CANFD
    pmsg->fd_frame = rkcan->RxMessage->fdf ? 1U : 0U;
    pmsg->brs = rkcan->RxMessage->brs ? 1U : 0U;
#endif

    for (i = 0; i < pmsg->len; i++)
    {
        pmsg->data[i] = rkcan->RxMessage->data[i];
    }
    return RT_EOK;
}

static const struct rt_can_ops canops =
{
    rockchip_canfd_configure,
    rockchip_canfd_control,
    rockchip_canfd_sendmsg,
    rockchip_canfd_recvmsg,
};

#ifdef RT_USING_CAN0
static struct rt_can_device rockchip_canfd0;
void rockchip_canfd0_irqhandler(int irq, void *param)
{
    struct rockchip_canfd *rkcan = (struct rockchip_canfd *) rockchip_canfd0.parent.user_data;
    struct CAN_REG *CANx = g_can0Dev.pReg;
    unsigned status;

    rt_interrupt_enter();

    status = HAL_CANFD_GetInterrupt(CANx);
    if (status & rx_finsh)
    {
        HAL_CANFD_Receive(CANx, rkcan->RxMessage);
        if (rockchip_canfd_rx_ready(&rockchip_canfd0))
        {
            rt_hw_can_isr(&rockchip_canfd0, RT_CAN_EVENT_RX_IND);
        }
    }
    if (status & tx_finsh)
    {
        if (rockchip_canfd_tx_ready(&rockchip_canfd0))
        {
            rt_hw_can_isr(&rockchip_canfd0, RT_CAN_EVENT_TX_DONE | 0 << 8);
        }
    }
    if (status & rx_full)
    {
        if (rockchip_canfd_rx_ready(&rockchip_canfd0))
        {
            rt_hw_can_isr(&rockchip_canfd0, RT_CAN_EVENT_RXOF_IND);
        }
    }
    if ((status & err_int) && !(status & tx_finsh) &&
            rockchip_canfd_tx_error_is_fatal(status))
    {
        /* Only bus-off is treated as fatal here. Non-fatal TX error bits can
         * arrive before TX_FINISH in AMP mode, so the poll path lets the
         * protocol layer verify delivery by reply or position feedback. */
        if (rockchip_canfd_tx_ready(&rockchip_canfd0))
        {
            rt_hw_can_isr(&rockchip_canfd0, RT_CAN_EVENT_TX_FAIL | 0 << 8);
        }
    }
    rt_interrupt_leave();
}

static struct rockchip_canfd rockchip_canfd0data =
{
    .dev = &g_can0Dev,
    .irq = rockchip_canfd0_irqhandler,
};
#endif /*USING_CAN0*/

#ifdef RT_USING_CAN1
static struct rt_can_device rockchip_canfd1;
void rockchip_canfd1_irqhandler(int irq, void *param)
{
    struct rockchip_canfd *rkcan = (struct rockchip_canfd *) rockchip_canfd1.parent.user_data;
    struct CAN_REG *CANx = g_can1Dev.pReg;
    unsigned status;

    rt_interrupt_enter();

    status = HAL_CANFD_GetInterrupt(CANx);
    if (status & rx_finsh)
    {
        HAL_CANFD_Receive(CANx, rkcan->RxMessage);
        if (rockchip_canfd_rx_ready(&rockchip_canfd1))
        {
            rt_hw_can_isr(&rockchip_canfd1, RT_CAN_EVENT_RX_IND);
        }
    }
    if (status & tx_finsh)
    {
        if (rockchip_canfd_tx_ready(&rockchip_canfd1))
        {
            rt_hw_can_isr(&rockchip_canfd1, RT_CAN_EVENT_TX_DONE | 0 << 8);
        }
    }
    if (status & rx_full)
    {
        if (rockchip_canfd_rx_ready(&rockchip_canfd1))
        {
            rt_hw_can_isr(&rockchip_canfd1, RT_CAN_EVENT_RXOF_IND);
        }
    }
    if ((status & err_int) && !(status & tx_finsh) &&
            rockchip_canfd_tx_error_is_fatal(status))
    {
        if (rockchip_canfd_tx_ready(&rockchip_canfd1))
        {
            rt_hw_can_isr(&rockchip_canfd1, RT_CAN_EVENT_TX_FAIL | 0 << 8);
        }
    }
    rt_interrupt_leave();

}
static struct rockchip_canfd rockchip_canfd1data =
{
    .dev = &g_can1Dev,
    .irq = rockchip_canfd1_irqhandler,
};
#endif /*USING_CAN1*/

#ifdef RT_USING_CAN2
static struct rt_can_device rockchip_canfd2;
void rockchip_canfd2_irqhandler(int irq, void *param)
{
    struct rockchip_canfd *rkcan = (struct rockchip_canfd *) rockchip_canfd2.parent.user_data;
    struct CAN_REG *CANx = g_can2Dev.pReg;
    unsigned status;

    rt_interrupt_enter();

    status = HAL_CANFD_GetInterrupt(CANx);
    if (status & rx_finsh)
    {
        HAL_CANFD_Receive(CANx, rkcan->RxMessage);
        if (rockchip_canfd_rx_ready(&rockchip_canfd2))
        {
            rt_hw_can_isr(&rockchip_canfd2, RT_CAN_EVENT_RX_IND);
        }
    }
    if (status & tx_finsh)
    {
        if (rockchip_canfd_tx_ready(&rockchip_canfd2))
        {
            rt_hw_can_isr(&rockchip_canfd2, RT_CAN_EVENT_TX_DONE | 0 << 8);
        }
    }
    if (status & rx_full)
    {
        if (rockchip_canfd_rx_ready(&rockchip_canfd2))
        {
            rt_hw_can_isr(&rockchip_canfd2, RT_CAN_EVENT_RXOF_IND);
        }
    }
    if ((status & err_int) && !(status & tx_finsh) &&
            rockchip_canfd_tx_error_is_fatal(status))
    {
        if (rockchip_canfd_tx_ready(&rockchip_canfd2))
        {
            rt_hw_can_isr(&rockchip_canfd2, RT_CAN_EVENT_TX_FAIL | 0 << 8);
        }
    }
    rt_interrupt_leave();
}
static struct rockchip_canfd rockchip_canfd2data =
{
    .dev = &g_can2Dev,
    .irq = rockchip_canfd2_irqhandler,
};
#endif /*USING_CAN2*/

int rockchip_canfd_dev_init(void)
{
#if defined(RT_USING_CAN1) || defined(RT_USING_CAN2)
    rt_err_t ret;
#endif

#ifdef RT_USING_CAN0
    rockchip_canfd0.config.baud_rate = CAN500kBaud;
    rockchip_canfd0.config.msgboxsz = 1;
    rockchip_canfd0.config.sndboxnumber = 1;
    rockchip_canfd0.config.mode = RT_CAN_MODE_NORMAL;
    rockchip_canfd0.config.privmode = 0;
    rockchip_canfd0.config.ticks = 50;

    rockchip_canfd0data.configs = rt_calloc(1, sizeof(struct CANFD_CONFIG));
    rockchip_canfd0data.TxMessage = rt_calloc(1, sizeof(struct CANFD_MSG));
    rockchip_canfd0data.RxMessage = rt_calloc(1, sizeof(struct CANFD_MSG));

    rt_hw_can_register(&rockchip_canfd0, "rk_can0", &canops, &rockchip_canfd0data);
    rt_kprintf("rockchip_canfd0 register! \r\n");

    rt_hw_interrupt_install(rockchip_canfd0data.dev->irqNum, (rt_isr_handler_t)rockchip_canfd0data.irq, RT_NULL, "can0");
    rt_hw_interrupt_umask(rockchip_canfd0data.dev->irqNum);
    HAL_CRU_ClkSetFreq(rockchip_canfd0data.dev->sclkID, ROCKCHIP_CAN_CLK_RATE);

#endif

#ifdef RT_USING_CAN1
    rockchip_canfd1.config.baud_rate = CAN500kBaud;
    rockchip_canfd1.config.msgboxsz = 16;
    rockchip_canfd1.config.sndboxnumber = 1;
    rockchip_canfd1.config.mode = RT_CAN_MODE_NORMAL;
    rockchip_canfd1.config.privmode = 0;
    rockchip_canfd1.config.ticks = 50;
#ifdef RT_CAN_USING_CANFD
    rockchip_canfd1.config.baud_rate_fd = CAN1MBaud;
    rockchip_canfd1.config.enable_canfd = 1;
#endif
#ifdef RT_CAN_USING_HDR
    rockchip_canfd1.config.maxhdr = 4;
#endif

    ret = rockchip_canfd_alloc_buffers(&rockchip_canfd1data);
    if (ret != RT_EOK)
    {
        rt_kprintf("rockchip_canfd1 alloc buffers failed: %d\r\n", ret);
        return ret;
    }

    ret = rockchip_canfd_prepare_hw(rockchip_canfd1data.dev, SRST_CAN1, SRST_P_CAN1);
    if (ret != RT_EOK)
    {
        rt_kprintf("rockchip_canfd1 prepare hw failed: %d\r\n", ret);
        rockchip_canfd_free_buffers(&rockchip_canfd1data);
        return ret;
    }

    ret = rt_hw_can_register(&rockchip_canfd1, "rk_can1", &canops, &rockchip_canfd1data);
    if (ret != RT_EOK)
    {
        rt_kprintf("rockchip_canfd1 register failed: %d\r\n", ret);
        rockchip_canfd_free_buffers(&rockchip_canfd1data);
        return ret;
    }
    rt_kprintf("rockchip_canfd1 register! \r\n");

    rt_hw_interrupt_install(rockchip_canfd1data.dev->irqNum, (rt_isr_handler_t)rockchip_canfd1data.irq, RT_NULL, "can1");
    rt_hw_interrupt_mask(rockchip_canfd1data.dev->irqNum);

#endif

#ifdef RT_USING_CAN2
    rockchip_canfd2.config.baud_rate = CAN500kBaud;
    rockchip_canfd2.config.msgboxsz = 16;
    rockchip_canfd2.config.sndboxnumber = 1;
    rockchip_canfd2.config.mode = RT_CAN_MODE_NORMAL;
    rockchip_canfd2.config.privmode = 0;
    rockchip_canfd2.config.ticks = 50;
#ifdef RT_CAN_USING_CANFD
    rockchip_canfd2.config.baud_rate_fd = CAN1MBaud;
    rockchip_canfd2.config.enable_canfd = 1;
#endif
#ifdef RT_CAN_USING_HDR
    rockchip_canfd2.config.maxhdr = 4;
#endif

    ret = rockchip_canfd_alloc_buffers(&rockchip_canfd2data);
    if (ret != RT_EOK)
    {
        rt_kprintf("rockchip_canfd2 alloc buffers failed: %d\r\n", ret);
        return ret;
    }

    ret = rockchip_canfd_prepare_hw(rockchip_canfd2data.dev, SRST_CAN2, SRST_P_CAN2);
    if (ret != RT_EOK)
    {
        rt_kprintf("rockchip_canfd2 prepare hw failed: %d\r\n", ret);
        rockchip_canfd_free_buffers(&rockchip_canfd2data);
        return ret;
    }

    ret = rt_hw_can_register(&rockchip_canfd2, "rk_can2", &canops, &rockchip_canfd2data);
    if (ret != RT_EOK)
    {
        rt_kprintf("rockchip_canfd2 register failed: %d\r\n", ret);
        rockchip_canfd_free_buffers(&rockchip_canfd2data);
        return ret;
    }
    rt_kprintf("rockchip_canfd2 register! \r\n");

    rt_hw_interrupt_install(rockchip_canfd2data.dev->irqNum, (rt_isr_handler_t)rockchip_canfd2data.irq, RT_NULL, "can2");
    rt_hw_interrupt_mask(rockchip_canfd2data.dev->irqNum);

#endif

    err_int = HAL_CANFD_GetErrInterruptMaskCombin(CANFD_INT_ERR);
    rx_full = HAL_CANFD_GetErrInterruptMaskCombin(CANFD_INT_RX_OF);
    tx_finsh = HAL_CANFD_GetErrInterruptMaskCombin(CANFD_INT_TX_FINISH);
    rx_finsh = HAL_CANFD_GetErrInterruptMaskCombin(CANFD_INT_RX_FINISH);

    return RT_EOK;
}
INIT_DEVICE_EXPORT(rockchip_canfd_dev_init);

#ifdef RT_USING_FINSH
#include <finsh.h>
#define CAN_DEV_NAME       "rk_can1"
static struct rt_semaphore rx_sem;
static rt_device_t can_dev;

static rt_err_t can_rx_call(rt_device_t dev, rt_size_t size)
{
    rt_sem_release(&rx_sem);
    return RT_EOK;
}

static void can_rx_thread(void *parameter)
{
    int i;
    struct rt_can_msg rxmsg = {0};

    rt_device_set_rx_indicate(can_dev, can_rx_call);

#ifdef RT_CAN_USING_HDR
    struct rt_can_filter_item items[4] =
    {
        RT_CAN_FILTER_ITEM_INIT(0x100, 0, 0, 1, 0x700, RT_NULL, RT_NULL),
        RT_CAN_FILTER_ITEM_INIT(0x300, 0, 0, 1, 0x700, RT_NULL, RT_NULL),
        RT_CAN_FILTER_ITEM_INIT(0x211, 0, 0, 1, 0x7ff, RT_NULL, RT_NULL),
        RT_CAN_FILTER_STD_INIT(0x486, RT_NULL, RT_NULL),
    };
    struct rt_can_filter_config cfg = {4, 1, items};
    rt_device_control(can_dev, RT_CAN_CMD_SET_FILTER, &cfg);
#endif

    while (1)
    {
        rxmsg.hdr = -1;
        rt_sem_take(&rx_sem, RT_WAITING_FOREVER);
        rt_device_read(can_dev, 0, &rxmsg, sizeof(rxmsg));
        rt_kprintf("ID:%x , LEN:%x DATA:\n", rxmsg.id, rxmsg.len);
        for (i = 0; i < rxmsg.len; i++)
        {
            rt_kprintf("%2x", rxmsg.data[i]);
        }
        rt_kprintf("\n");
    }
}

int can_sample(int argc, char *argv[])
{
    struct rt_can_msg msg = {0};
    rt_err_t res = 0;
    rt_size_t  size;
    rt_thread_t thread;
    char can_name[RT_NAME_MAX];

    if (argc == 2)
    {
        rt_strncpy(can_name, argv[1], RT_NAME_MAX);
    }
    else
    {
        rt_strncpy(can_name, CAN_DEV_NAME, RT_NAME_MAX);
    }
    can_dev = rt_device_find(can_name);
    if (!can_dev)
    {
        rt_kprintf("find %s failed!\n", can_name);
        return RT_ERROR;
    }

    rt_sem_init(&rx_sem, "rx_sem", 0, RT_IPC_FLAG_FIFO);
    res = rt_device_open(can_dev, RT_DEVICE_FLAG_INT_TX | RT_DEVICE_FLAG_INT_RX);
    RT_ASSERT(res == RT_EOK);
    rt_device_control(can_dev, RT_CAN_CMD_SET_MODE, (void *)RT_CAN_MODE_NORMAL);
    thread = rt_thread_create("can_rx", can_rx_thread, RT_NULL, 1024, 25, 10);
    if (thread != RT_NULL)
    {
        rt_thread_startup(thread);
    }
    else
    {
        rt_kprintf("create can_rx thread failed!\n");
    }
    msg.id = 0x123;
    msg.ide = RT_CAN_STDID;
    msg.rtr = RT_CAN_DTR;
    msg.len = 8;
    msg.data[0] = 0x12;
    msg.data[1] = 0x34;
    msg.data[2] = 0x56;
    msg.data[3] = 0x78;
    msg.data[4] = 0x87;
    msg.data[5] = 0x65;
    msg.data[6] = 0x43;
    msg.data[7] = 0x21;
    size = rt_device_write(can_dev, 0, &msg, sizeof(msg));
    if (size == 0)
    {
        rt_kprintf("can dev write data failed!\n");
    }
    return res;
}
MSH_CMD_EXPORT(can_sample, can device sample);
#endif


/** @} */

#endif

/** @} */

/** @} */
