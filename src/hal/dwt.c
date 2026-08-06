/**
 * @file dwt.c
 * @brief DWT 周期计数器 — run time stats 支持
 *
 * FreeRTOS run time stats 需要一个单调递增的计数器作为时间基准。
 * 这里复用 DWT->CYCCNT (CPU 周期计数), 无需额外定时器外设。
 *
 * 关联配置 (FreeRTOSConfig.h):
 *   configGENERATE_RUN_TIME_STATS            1
 *   portCONFIGURE_TIMER_FOR_RUN_TIME_STATS   dwt_run_time_init()
 *   portGET_RUN_TIME_COUNTER_VALUE()         pacer_run_time_cnt()
 */

#include "hal/dwt.h"

/**
 * @brief 初始化 run-time-stats 计数器 (调度器启动前调用一次)
 * @note FreeRTOS 通过 portCONFIGURE_TIMER_FOR_RUN_TIME_STATS 触发.
 *       直接复用 dwt_init() 即可.
 */
void dwt_run_time_init(void)
{
    dwt_init();
}

/**
 * @brief 读取 run-time-stats 计数器值 (CYCCNT)
 * @return 自启动以来的 CPU 周期数 (32-bit, 自动回绕)
 */
unsigned long pacer_run_time_cnt(void)
{
    return (unsigned long)DWT->CYCCNT;
}
