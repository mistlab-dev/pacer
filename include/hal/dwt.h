/**
 * @file dwt.h
 * @brief DWT 周期计数器 — 精确计时工具
 *
 * 用法:
 *   dwt_init();                    // 启动前调一次
 *   uint32_t t0 = DWT->CYCCNT;
 *   ... 操作 ...
 *   uint32_t cycles = DWT->CYCCNT - t0;
 *   float us = dwt_cyc_to_us(cycles);
 */

#ifndef PACER_DWT_H
#define PACER_DWT_H

#include <stdint.h>
#include "stm32h7xx_hal.h"  /* DWT register definitions */

/**
 * @brief 初始化 DWT 周期计数器
 *        必须在使用 CYCCNT 前调用一次
 */
static inline void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

/**
 * @brief 周期数 → 微秒 (float)
 */
static inline float dwt_cyc_to_us(uint32_t cyc)
{
    return (float)cyc / ((float)SystemCoreClock / 1000000.0f);
}

/**
 * @brief 周期数 → 微秒 (uint32, 舍入)
 */
static inline uint32_t dwt_cyc_to_us_u32(uint32_t cyc)
{
    return cyc / (SystemCoreClock / 1000000U);
}

/**
 * @brief 周期数 → 毫秒 (float)
 */
static inline float dwt_cyc_to_ms(uint32_t cyc)
{
    return (float)cyc / ((float)SystemCoreClock / 1000.0f);
}

#endif /* PACER_DWT_H */
