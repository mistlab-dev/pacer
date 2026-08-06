/**
 * @file usart_printf.c
 * @brief UART printf 重定向 + MSP 实现 — STM32H743
 */

#include "usart_printf.h"
#include "app/config.h"
#include "app/cli.h"
#include "remote/remote.h"
#include "stm32h7xx_hal.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart3;

#ifdef CFG_UART_TX_DMA
DMA_HandleTypeDef hdma_dbg_tx;          /* 调试口 TX DMA (DMA1 Stream 6) */
#endif

/* 调试串口 (printf/日志) 和 CLI 共用同一个 huart2,
 * 但 CLI 用中断接收, printf 用阻塞发送.
 * 控制环内避免直接 printf, 改用 buffer 推送到遥测任务.
 *
 * 如需物理分离: 将 CLI 切到 USART2 (PA2/PA3 TX, PA3/RX),
 * 调试日志仍走 USART1 (PA9/PA10), 见 docs/BRINGUP.md.
 */

static SemaphoreHandle_t uart_tx_mtx;

/* ----- DMA 发送环形队列 ----- */

#ifdef CFG_UART_TX_DMA

#define TX_DMA_QUEUE_SIZE  1024
static uint8_t  tx_dma_queue[TX_DMA_QUEUE_SIZE];
static volatile uint16_t tx_q_wr = 0;   /* 生产者写入位置 */
static volatile uint16_t tx_q_rd = 0;   /* 消费者(DMA)读出位置 */

/* DMA 单次搬运的线性中转 buffer (避免环形边界问题) */
#define TX_DMA_CHUNK_MAX  256
static uint8_t  tx_dma_buf[TX_DMA_CHUNK_MAX];
static volatile uint8_t tx_dma_busy = 0;   /* 1 = DMA 正在搬运 */

static void tx_dma_kick(void);          /* 前置声明 */

#endif /* CFG_UART_TX_DMA */

/* ----- 非阻塞环形日志缓冲区 (控制环安全输出) ----- */

#define LOG_BUF_SIZE  512
static char log_buf[LOG_BUF_SIZE];
static volatile uint16_t log_wr = 0;
static volatile uint16_t log_rd = 0;

/* ----- 运行时日志等级 ----- */

static volatile log_level_t g_log_level = LOG_INFO;  /* 默认 INFO */

void log_set_level(log_level_t level)
{
    g_log_level = level;
}

log_level_t log_get_level(void)
{
    return g_log_level;
}

const char *log_level_name(log_level_t level)
{
    switch (level) {
    case LOG_OFF:   return "off";
    case LOG_ERROR: return "error";
    case LOG_WARN:  return "warn";
    case LOG_INFO:  return "info";
    case LOG_DEBUG: return "debug";
    default:        return "?";
    }
}

int log_level_from_str(const char *s)
{
    if (!s) return -1;
    if (strcmp(s, "off") == 0)   return LOG_OFF;
    if (strcmp(s, "error") == 0) return LOG_ERROR;
    if (strcmp(s, "warn") == 0)  return LOG_WARN;
    if (strcmp(s, "info") == 0)  return LOG_INFO;
    if (strcmp(s, "debug") == 0) return LOG_DEBUG;
    return -1;
}

/* ----- 带等级+标签的日志输出 ----- */

static void log_push_str(const char *s, int len)
{
    for (int i = 0; i < len; i++) {
        uint16_t next = (log_wr + 1) % LOG_BUF_SIZE;
        if (next == log_rd) break;
        log_buf[log_wr] = s[i];
        log_wr = next;
    }
}

void log_printf_tagged(log_level_t level, const char *tag, const char *fmt, ...)
{
    if (level > g_log_level) return;  /* 等级高于当前设置, 丢弃 */

    char tmp[LOG_BUF_SIZE];

    /* 前缀: [LEVEL][TAG] */
    int prefix = snprintf(tmp, sizeof(tmp), "[%s][%s] ",
                          log_level_name(level), tag);
    if (prefix < 0) prefix = 0;
    if (prefix >= (int)sizeof(tmp)) prefix = (int)sizeof(tmp) - 1;

    va_list args;
    va_start(args, fmt);
    int body = vsnprintf(tmp + prefix, sizeof(tmp) - prefix, fmt, args);
    va_end(args);

    if (body < 0) body = 0;
    int total = prefix + body;
    if (total >= (int)sizeof(tmp)) total = (int)sizeof(tmp) - 1;

    log_push_str(tmp, total);
}

void log_printf(const char *fmt, ...)
{
    va_list args;
    va_start(args, fmt);

    char tmp[LOG_BUF_SIZE];
    int len = vsnprintf(tmp, sizeof(tmp), fmt, args);
    va_end(args);

    if (len <= 0) return;
    if (len >= (int)sizeof(tmp)) len = (int)sizeof(tmp) - 1;

    /* 推入环形缓冲区 (ISR 安全, 无锁单消费者) */
    for (int i = 0; i < len; i++) {
        uint16_t next = (log_wr + 1) % LOG_BUF_SIZE;
        if (next == log_rd) break;  /* 满则丢弃 */
        log_buf[log_wr] = tmp[i];
        log_wr = next;
    }
}

/**
 * @brief 从环形缓冲区拉取并输出到串口 (在遥测或空闲任务中调用)
 * @return 实际输出的字节数
 */
uint16_t log_flush(void)
{
    if (log_rd == log_wr) return 0;

    uint16_t avail = (log_wr >= log_rd)
                      ? (log_wr - log_rd)
                      : (LOG_BUF_SIZE - log_rd);

    if (avail > 0) {
        uart_write_bytes((const uint8_t *)&log_buf[log_rd], avail);
        log_rd = (log_rd + avail) % LOG_BUF_SIZE;
    }

    return avail;
}

#if (CFG_DEBUG_UART_PORT == PACER_DEBUG_USART1)
#  define DBG_UART_INSTANCE     USART1
#  define DBG_UART_CLK_ENABLE() __HAL_RCC_USART1_CLK_ENABLE()
#  define DBG_UART_CLK_DISABLE() __HAL_RCC_USART1_CLK_DISABLE()
#  define DBG_UART_AF           GPIO_AF7_USART1
#  define DBG_UART_TX_PIN       GPIO_PIN_9
#  define DBG_UART_RX_PIN       GPIO_PIN_10
#  define DBG_UART_DMA_IRQn     DMA1_Stream6_IRQn
#  define DBG_UART_TX_DMA_REQUEST DMA_REQUEST_USART1_TX
#elif (CFG_DEBUG_UART_PORT == PACER_DEBUG_USART2)
#  define DBG_UART_INSTANCE     USART2
#  define DBG_UART_CLK_ENABLE() __HAL_RCC_USART2_CLK_ENABLE()
#  define DBG_UART_CLK_DISABLE() __HAL_RCC_USART2_CLK_DISABLE()
#  define DBG_UART_AF           GPIO_AF7_USART2
#  define DBG_UART_TX_PIN       GPIO_PIN_2
#  define DBG_UART_RX_PIN       GPIO_PIN_3
#  define DBG_UART_DMA_IRQn     DMA1_Stream6_IRQn
#  define DBG_UART_TX_DMA_REQUEST DMA_REQUEST_USART2_TX
#else
#  error "CFG_DEBUG_UART_PORT must be PACER_DEBUG_USART1 or PACER_DEBUG_USART2"
#endif

UART_HandleTypeDef *get_debug_uart(void)
{
    return &huart2;
}

void usart_printf_init(void)
{
    RCC_PeriphCLKInitTypeDef pclk = {0};
    pclk.PeriphClockSelection = RCC_PERIPHCLK_USART16;
    pclk.Usart16ClockSelection = RCC_USART16CLKSOURCE_D2PCLK2;
    HAL_RCCEx_PeriphCLKConfig(&pclk);

    huart2.Instance        = DBG_UART_INSTANCE;
    huart2.Init.BaudRate   = CFG_DEBUG_UART_BAUD;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits   = UART_STOPBITS_1;
    huart2.Init.Parity     = UART_PARITY_NONE;
    huart2.Init.Mode       = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl  = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(&huart2);

#ifdef CFG_UART_TX_DMA
    /* ---- 调试口 TX DMA 配置 ----
     * DMA1 Stream 6, 请求线由 DMAMUX 映射到 USARTx_TX.
     * H7 上使能 DMA 时钟即启用 DMAMUX (RCC 一并管理), 无需单独使能.
     */
    __HAL_RCC_DMA1_CLK_ENABLE();

    hdma_dbg_tx.Instance                 = DMA1_Stream6;
    hdma_dbg_tx.Init.Request             = DBG_UART_TX_DMA_REQUEST;
    hdma_dbg_tx.Init.Direction           = DMA_MEMORY_TO_PERIPH;
    hdma_dbg_tx.Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma_dbg_tx.Init.MemInc              = DMA_MINC_ENABLE;
    hdma_dbg_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_dbg_tx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    hdma_dbg_tx.Init.Mode                = DMA_NORMAL;
    hdma_dbg_tx.Init.Priority            = DMA_PRIORITY_HIGH;
    hdma_dbg_tx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    HAL_DMA_Init(&hdma_dbg_tx);

    /* 绑定到 UART 句柄 */
    __HAL_LINKDMA(&huart2, hdmatx, hdma_dbg_tx);

    /* DMA TX 完成中断 (优先级高于控制环, 减少丢数) */
    HAL_NVIC_SetPriority(DBG_UART_DMA_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(DBG_UART_DMA_IRQn);
#endif /* CFG_UART_TX_DMA */

#if CFG_UART_PLAIN_DEBUG
    /* 空板联调：不用 FreeRTOS 互斥，避免调度器未启动时 API 副作用 */
    uart_tx_mtx = NULL;
#else
    uart_tx_mtx = xSemaphoreCreateMutex();
#endif
    setvbuf(stdout, NULL, _IONBF, 0);

    static const char boot[] = "PACER BOOT\r\n";
    uart_write_bytes((const uint8_t *)boot, (uint16_t)(sizeof(boot) - 1));
}

void uart_write_bytes(const uint8_t *buf, uint16_t len)
{
    if (!buf || len == 0) {
        return;
    }

#ifdef CFG_WIRELESS_LOG_MIRROR
    /* 无线日志镜像: 把调试口输出同时转发到 USART3 (机载 ESP32 → 电脑),
     * 让远程地面站能看到 CLI 命令输出 / 日志. 与遥测帧共用一条回传链路. */
    if (huart3.Instance != NULL) {
        HAL_UART_Transmit(&huart3, (uint8_t *)buf, len, 10);
    }
#endif

#ifdef CFG_UART_TX_DMA
    /* ---- DMA 发送路径: 入队即返回, 不阻塞 ---- */

    if (uart_tx_mtx != NULL &&
        xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
        xSemaphoreTake(uart_tx_mtx, portMAX_DELAY);
    }

    /* 拷入环形发送队列 (满则丢弃 — 日志连发丢新不丢旧) */
    for (uint16_t i = 0; i < len; i++) {
        uint16_t next = (tx_q_wr + 1) % TX_DMA_QUEUE_SIZE;
        if (next == tx_q_rd) break;
        tx_dma_queue[tx_q_wr] = buf[i];
        tx_q_wr = next;
    }

    /* 若 DMA 空闲, 启动下一段搬运 */
    tx_dma_kick();

    if (uart_tx_mtx != NULL &&
        xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
        xSemaphoreGive(uart_tx_mtx);
    }

#else
    /* ---- 阻塞轮询路径 (回退, 与旧行为一致) ---- */
    if (uart_tx_mtx != NULL &&
        xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
        xSemaphoreTake(uart_tx_mtx, portMAX_DELAY);
    }

    HAL_UART_Transmit(&huart2, (uint8_t *)buf, len, 100);

    if (uart_tx_mtx != NULL &&
        xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
        xSemaphoreGive(uart_tx_mtx);
    }
#endif /* CFG_UART_TX_DMA */
}

#ifdef CFG_UART_TX_DMA

/**
 * @brief 从队列拉一段连续数据到线性缓冲并启动 DMA
 * @note 无锁调用 — 仅操作 tx_q_rd (消费侧指针), 不从 ISR 拿锁
 *       生产者 (uart_write_bytes) 持锁写 tx_q_wr, 不冲突
 */
static void tx_dma_kick(void)
{
    if (tx_dma_busy) return;                 /* 上一段还在搬 */
    if (tx_q_rd == tx_q_wr) return;          /* 队列空 */

    /* 连续读一段 (不跨越环形边界) */
    uint16_t avail;
    if (tx_q_wr >= tx_q_rd) {
        avail = tx_q_wr - tx_q_rd;
    } else {
        avail = TX_DMA_QUEUE_SIZE - tx_q_rd;
    }
    if (avail > TX_DMA_CHUNK_MAX) avail = TX_DMA_CHUNK_MAX;

    memcpy(tx_dma_buf, &tx_dma_queue[tx_q_rd], avail);
    tx_q_rd = (tx_q_rd + avail) % TX_DMA_QUEUE_SIZE;

    tx_dma_busy = 1;
    HAL_UART_Transmit_DMA(&huart2, tx_dma_buf, avail);
}

/**
 * @brief DMA 发送完成中断 — 续传或置空闲 (ISR-safe, 无锁)
 *
 * 设计要点:
 *   - tx_dma_busy 是 volatile 原子标志, ISR 独占读写
 *   - tx_q_rd 只由 DMA 消费侧 (本函数/kick) 修改
 *   - tx_q_wr 只由生产者 (uart_write_bytes, 持锁) 修改
 *   - 环形队列单生产者 + 单消费者, 各写各的指针, 无需锁
 *
 * 由 HAL_UART_TxCpltCallback 调用. 禁止在 ISR 里取 mutex.
 */
void uart_tx_dma_complete(void)
{
    tx_dma_busy = 0;
    tx_dma_kick();
}

#endif /* CFG_UART_TX_DMA */

void uart_puts(const char *s)
{
    if (!s) {
        return;
    }

    uint16_t len = 0;
    while (s[len] != '\0') {
        len++;
    }
    uart_write_bytes((const uint8_t *)s, len);
}

void usart_debug_nvic_enable(void)
{
#if (CFG_DEBUG_UART_PORT == PACER_DEBUG_USART1)
    HAL_NVIC_SetPriority(USART1_IRQn, 7, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
#else
    HAL_NVIC_SetPriority(USART2_IRQn, 7, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
#endif
}

void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
    if (huart->Instance == DBG_UART_INSTANCE) {
        DBG_UART_CLK_ENABLE();
        __HAL_RCC_GPIOA_CLK_ENABLE();

        GPIO_InitTypeDef g = {0};
        g.Pin       = DBG_UART_TX_PIN | DBG_UART_RX_PIN;
        g.Mode      = GPIO_MODE_AF_PP;
        g.Pull      = GPIO_PULLUP;
        g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
        g.Alternate = DBG_UART_AF;
        HAL_GPIO_Init(GPIOA, &g);
    }

    if (huart->Instance == USART3) {
        __HAL_RCC_USART3_CLK_ENABLE();
        __HAL_RCC_GPIOD_CLK_ENABLE();

        GPIO_InitTypeDef g = {0};
        g.Pin       = GPIO_PIN_8 | GPIO_PIN_9;
        g.Mode      = GPIO_MODE_AF_PP;
        g.Pull      = GPIO_PULLUP;
        g.Speed     = GPIO_SPEED_FREQ_HIGH;
        g.Alternate = GPIO_AF7_USART3;
        HAL_GPIO_Init(GPIOD, &g);
    }
}


void HAL_UART_MspDeInit(UART_HandleTypeDef *huart)
{
    if (huart->Instance == DBG_UART_INSTANCE) {
        HAL_GPIO_DeInit(GPIOA, DBG_UART_TX_PIN | DBG_UART_RX_PIN);
        DBG_UART_CLK_DISABLE();
    }

    if (huart->Instance == USART3) {
        __HAL_RCC_USART3_FORCE_RESET();
        __HAL_RCC_USART3_RELEASE_RESET();
        HAL_GPIO_DeInit(GPIOD, GPIO_PIN_8 | GPIO_PIN_9);
        __HAL_RCC_USART3_CLK_DISABLE();
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3) {
        __HAL_UART_CLEAR_OREFLAG(huart);
        huart->ErrorCode = HAL_UART_ERROR_NONE;
        HAL_UART_Receive_IT(huart, &rx_byte, 1);
    } else if (huart->Instance == DBG_UART_INSTANCE) {
        __HAL_UART_CLEAR_OREFLAG(huart);
        huart->ErrorCode = HAL_UART_ERROR_NONE;
#ifdef CFG_UART_TX_DMA
        /* DMA TX 出错: 复位 busy 标志, 允许续传队列 */
        tx_dma_busy = 0;
        tx_dma_kick();
#endif
        HAL_UART_Receive_IT(huart, &cli_rx_byte, 1);
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == DBG_UART_INSTANCE) {
        cli_rx_byte_cb(cli_rx_byte);
        HAL_UART_Receive_IT(get_debug_uart(), &cli_rx_byte, 1);
    } else if (huart->Instance == USART3) {
        remote_uart_rx_callback(rx_byte);
        HAL_UART_Receive_IT(&huart3, &rx_byte, 1);
    }
}

#ifdef CFG_UART_TX_DMA

/**
 * @brief 调试口 TX 完成 → 续传队列中剩余数据
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == DBG_UART_INSTANCE) {
        uart_tx_dma_complete();
    }
}

/**
 * @brief DMA1 Stream6 中断 (调试口 TX)
 */
void DMA1_Stream6_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_dbg_tx);
}

#endif /* CFG_UART_TX_DMA */
