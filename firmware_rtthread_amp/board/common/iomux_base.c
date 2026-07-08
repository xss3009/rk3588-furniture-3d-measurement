/*
 * Copyright (c) 2021 Rockchip Electronics Co., Ltd.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2021-04-12     Steven Liu   first implementation
 */

#include "rtdef.h"
#include "iomux.h"
#include "hal_base.h"

#ifndef RTPA_FSUS_ESTOP_PIN_PULL
#define RTPA_FSUS_ESTOP_PIN_PULL PIN_CONFIG_PUL_UP
#endif

/**
 * @brief  Config iomux m1 for UART1 on LubanCat 5 40pin expansion path
 */
RT_WEAK void uart1_m1_iomux_config(void)
{
    /* UART1 M1 RX-1B7 TX-1B6, direction GPIO1_D6, estop GPIO1_D7. */
    HAL_PINCTRL_SetParam(GPIO_BANK1,
                         GPIO_PIN_B6 |
                         GPIO_PIN_B7,
                         PIN_CONFIG_MUX_FUNC10 |
                         PIN_CONFIG_PUL_UP);
    HAL_PINCTRL_SetParam(GPIO_BANK1,
                         GPIO_PIN_D6,
                         PIN_CONFIG_MUX_FUNC0 |
                         PIN_CONFIG_PUL_NORMAL);
    HAL_PINCTRL_SetParam(GPIO_BANK1,
                         GPIO_PIN_D7,
                         PIN_CONFIG_MUX_FUNC0 |
                         RTPA_FSUS_ESTOP_PIN_PULL);
}

/**
 * @brief  Config iomux m0 for UART2
 */
RT_WEAK void uart2_m0_iomux_config(void)
{
    /* UART2 M0 RX-0D0 TX-0D1 */
    HAL_PINCTRL_SetIOMUX(GPIO_BANK0,
                         GPIO_PIN_B5 |
                         GPIO_PIN_B6,
                         PIN_CONFIG_MUX_FUNC10);
}

/**
 * @brief  Config iomux m0 for UART3
 */
RT_WEAK void uart3_m0_iomux_config(void)
{
    /* UART3 M0 RX-1C0 TX-1C1 */
    HAL_PINCTRL_SetParam(GPIO_BANK1,
                         GPIO_PIN_C0 |
                         GPIO_PIN_C1,
                         PIN_CONFIG_MUX_FUNC10 |
                         PIN_CONFIG_PUL_UP);
}

/**
 * @brief  Config iomux m0 for UART5
 */
RT_WEAK void uart5_m0_iomux_config(void)
{
    /* UART5 M0 RX-0D0 TX-0D1 */
    HAL_PINCTRL_SetIOMUX(GPIO_BANK4,
                         GPIO_PIN_D4 |
                         GPIO_PIN_D5,
                         PIN_CONFIG_MUX_FUNC10);
}

/**
 * @brief  Config iomux m1 for CAN1 on LubanCat 5 40pin
 */
RT_WEAK void can1_m1_iomux_config(void)
{
    /* CAN1 M1 RX-4B2 TX-4B3, physical pins 38/40. */
    HAL_PINCTRL_SetIOMUX(GPIO_BANK4,
                         GPIO_PIN_B2 |
                         GPIO_PIN_B3,
                         PIN_CONFIG_MUX_FUNC12);
}


/**
 * @brief  Config io domian for board of rk3588 evb1
 */
RT_WEAK void rt_hw_iodomain_config(void)
{
}

/**
 * @brief  Config iomux for RK3588
 */
RT_WEAK void rt_hw_iomux_config(void)
{
    rt_hw_iodomain_config();

#ifdef RT_USING_UART
#ifdef RT_USING_UART1
    uart1_m1_iomux_config();
#endif
#ifdef RT_USING_UART2
    uart2_m0_iomux_config();
#endif
#ifdef RT_USING_UART3
    uart3_m0_iomux_config();
#endif
#ifdef RT_USING_UART5
    uart5_m0_iomux_config();
#endif
#endif
#ifdef RT_USING_CAN
#ifdef RT_USING_CAN1
    can1_m1_iomux_config();
#endif
#endif
}
