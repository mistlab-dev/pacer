/**
 * @file usart_printf.h
 * @brief UART printf 重定向 — 通过 USART2 输出调试日志
 *
 * 使用方法:
 *   1. 在 main 中调用 usart_printf_init()
 *   2. 正常使用 printf() 即可输出到 UART
 *
 * 硬件: USART2 PA2(TX) / PA3(RX), 115200 baud
 */

#ifndef USART_PRINTF_H
#define USART_PRINTF_H

#include <stdio.h>
#include <stdint.h>

/* STM32 UART 句柄类型向前声明, 避免拉 stm32h7xx_hal.h 到所有模块 */
struct __UART_HandleTypeDef;
typedef struct __UART_HandleTypeDef UART_HandleTypeDef;

/**
 * @brief 初始化调试 UART
 * 配置 USART2, 重定向 stdout
 */
void usart_printf_init(void);
void usart_debug_nvic_enable(void);
void uart_write_bytes(const uint8_t *buf, uint16_t len);
void uart_puts(const char *s);

/**
 * @brief 获取调试 UART 句柄 (供 CLI 中断接收使用)
 */
UART_HandleTypeDef *get_debug_uart(void);

/**
 * @brief 非阻塞日志输出 (ISR 安全, 写入环形缓冲区)
 * 在控制环等高频代码中使用, 不会阻塞等待串口.
 */
void log_printf(const char *fmt, ...)
    __attribute__((format(printf, 1, 2)));

/**
 * @brief 刷新环形日志缓冲区到串口
 * @return 实际输出的字节数
 * 在遥测任务或空闲循环中调用.
 */
uint16_t log_flush(void);

#endif /* USART_PRINTF_H */
