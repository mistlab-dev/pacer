/**
 * @file panic.c
 * @brief 致命错误处理实现
 */

#include "hal/panic.h"
#include "hal/led.h"
#include "app/config.h"
#include "usart_printf.h"
#include "stm32h7xx_hal.h"

#include <stdio.h>

void panic(const char *msg)
{
    /* 1. 打印错误信息 */
    if (msg) {
#if CFG_UART_PLAIN_DEBUG
        uart_puts(msg);
        uart_puts("\r\n");
#else
        printf("%s\r\n", msg);
#endif
    }

    /* 2. 永久 LED 双闪 */
    led_set_state(LED_BLINK_DOUBLE);

    /* 3. 无限循环, 保持空闲 (WFI) */
    while (1) {
        led_tick();
        /* WFI 让 CPU 休眠直到下一个中断醒来再检查 */
        __WFI();
    }
}
