/**
 * @file usart_printf.h
 * @brief UART printf 重定向 + 运行时日志等级
 *
 * 使用方法:
 *   1. 在 main 中调用 usart_printf_init()
 *   2. 正常使用 printf() 即可输出到 UART
 *   3. 各模块用 LOGE/LOGI/LOGD 宏输出带等级的日志
 *   4. CLI 用 log set debug/info/warn/error/off 动态调节
 *
 * 硬件: USART2 PA2(TX) / PA3(RX), 115200 baud
 */

#ifndef USART_PRINTF_H
#define USART_PRINTF_H

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>

/* ================ 日志等级 ================ */

typedef enum {
    LOG_OFF   = 0,
    LOG_ERROR = 1,
    LOG_WARN  = 2,
    LOG_INFO  = 3,
    LOG_DEBUG = 4,
} log_level_t;

/**
 * @brief 设置运行时日志等级
 */
void log_set_level(log_level_t level);

/**
 * @brief 获取当前日志等级
 */
log_level_t log_get_level(void);

/**
 * @brief 日志等级名称字符串
 */
const char *log_level_name(log_level_t level);

/**
 * @brief 从字符串解析日志等级 (off/error/warn/info/debug)
 * @return 解析失败返回 -1
 */
int log_level_from_str(const char *s);

/* ================ 带等级的日志宏 ================ */

/**
 * 各 .c 文件顶部可定义 LOG_TAG 来标记模块来源:
 *   #define LOG_TAG "ICM"
 * 不定义则默认 "?"
 */
#ifndef LOG_TAG
#define LOG_TAG "?"
#endif

/**
 * 带等级+标签的日志输出 (写入环形缓冲区, 非阻塞)
 */
void log_printf_tagged(log_level_t level, const char *tag, const char *fmt, ...)
    __attribute__((format(printf, 3, 4)));

#define LOGE(fmt, ...) log_printf_tagged(LOG_ERROR, LOG_TAG, fmt, ##__VA_ARGS__)
#define LOGW(fmt, ...) log_printf_tagged(LOG_WARN,  LOG_TAG, fmt, ##__VA_ARGS__)
#define LOGI(fmt, ...) log_printf_tagged(LOG_INFO,  LOG_TAG, fmt, ##__VA_ARGS__)
#define LOGD(fmt, ...) log_printf_tagged(LOG_DEBUG, LOG_TAG, fmt, ##__VA_ARGS__)

/* ================ UART 基础接口 ================ */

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
