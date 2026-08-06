/**
 * @file remote.c
 * @brief 遥控接收 — UART 串口实现
 *
 * 协议 (19 字节帧, v2 — 含 XOR 校验):
 *   [0]     0xAA       帧头 1
 *   [1]     0x55       帧头 2
 *   [2..5]  throttle   float, 0~1,   小端
 *   [6..9]  roll       float, -1~+1, 小端
 *   [10..13] pitch     float, -1~+1, 小端
 *   [14..17] yaw       float, -1~+1, 小端
 *   [18]    XOR        前 18 字节异或校验
 *
 * 解析状态机, USART3 中断接收 → 解析 → 更新 g_cmd。
 */

#include "remote/remote.h"
#include "remote/remote_fsm.h"
#include "app/config.h"
#include "app/runtime_config.h"
#include "app/cli.h"
#include "usart_printf.h"
#include "stm32h7xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

#define LOG_TAG "RC"

/* ================ 无线命令帧协议 ================
 * [0]=0xAA [1]=0x5A [2]=文本长度N [3..3+N-1]=命令文本 [末位]=XOR(前 3+N 字节)
 * 与遥控帧 (0xAA 0x55) 通过第 2 字节区分.
 */
#define CMD_FRAME_HDR1    0xAA
#define CMD_FRAME_HDR2    0x5A
#define CMD_FRAME_MAX     64   /* 命令文本最大长度 */

/* ================ 内部状态 ================ */

static struct {
    uint32_t     last_rx_ms;     /* 最后收到数据的毫秒时间 */
    bool         connected;      /* 是否已建立遥控连接 */
} g;

/* 帧解析状态机 (纯 C, 无锁; 与 g 一起受临界区保护) */
static remote_fsm_t g_fsm;

/* ================ 帧解析 ================ */

/*
 * 帧解析由 remote_fsm 状态机完成 (纯 C, 可单测):
 *   字节流 -> 19 字节帧 -> XOR 校验 -> 浮点命令 + 统计
 * 这里负责: UART 中断字节喂入 fsm, 并维护连接/时间戳。
 */

void remote_uart_rx_callback(uint8_t b)
{
    /* 两个解析器都喂: 各按帧头第 2 字节自行同步,
     * 遥控帧 (0x55) / 命令帧 (0x5A) 互不干扰 */
    bool completed = remote_fsm_push_byte(&g_fsm, b);
    if (completed) {
        g.last_rx_ms  = HAL_GetTick();
        g.connected   = true;
    }

    remote_cmd_rx_callback(b);
}

/* ================ 无线命令帧解析 ================ */

static struct {
    uint8_t buf[CMD_FRAME_MAX + 4];
    uint8_t idx;
    uint8_t len;      /* 命令文本长度 */
    uint8_t stage;    /* 0=等帧头1, 1=等帧头2/长度, 2=收文本, 3=收校验 */
} g_cmd;

void remote_cmd_rx_callback(uint8_t b)
{
    switch (g_cmd.stage) {
    case 0:
        if (b == CMD_FRAME_HDR1) { g_cmd.buf[0] = b; g_cmd.stage = 1; }
        return;
    case 1:
        if (b != CMD_FRAME_HDR2) { g_cmd.stage = 0; return; }
        g_cmd.buf[1] = b;
        g_cmd.stage = 2;
        return;
    case 2: /* 长度字节 */
        g_cmd.len = b;
        if (g_cmd.len == 0 || g_cmd.len > CMD_FRAME_MAX) { g_cmd.stage = 0; return; }
        g_cmd.buf[2] = b;
        g_cmd.idx  = 3;
        g_cmd.stage = 3;
        return;
    case 3: /* 命令文本 */
        if (g_cmd.idx < CMD_FRAME_MAX + 3) {
            g_cmd.buf[g_cmd.idx++] = b;
        }
        if (g_cmd.idx < (uint8_t)(3 + g_cmd.len)) return;
        g_cmd.stage = 4;
        return;
    case 4: /* 校验字节 */
    {
        uint8_t crc = 0;
        for (uint8_t i = 0; i < 3 + g_cmd.len; i++) crc ^= g_cmd.buf[i];
        if (crc == b) {
            g_cmd.buf[3 + g_cmd.len] = '\0';
            cli_exec_command((const char *)&g_cmd.buf[3]);
        } else {
            printf("[RC] cmd CRC fail\r\n");
        }
        g_cmd.stage = 0;
        return;
    }
    default:
        g_cmd.stage = 0;
        return;
    }
}


/* ---- UART 接收 ---- */

/* 方式: USART3 中断接收, 每收 1 字节喂给 fsm */

uint8_t  rx_byte;   /* 去掉 static — usart_printf.c ErrorCallback 需 extern */

UART_HandleTypeDef huart3;  /* USART3 全局句柄 */

/* ---- USART3 硬件初始化 (UART + NVIC) ----
 * GPIO 配置由 HAL_UART_MspInit() 完成 (PD8 TX / PD9 RX, AF7)
 */
static void remote_uart_init(void)
{
    huart3.Instance          = USART3;
    huart3.Init.BaudRate     = CFG_REMOTE_UART_BAUD;
    huart3.Init.WordLength   = UART_WORDLENGTH_8B;
    huart3.Init.StopBits     = UART_STOPBITS_1;
    huart3.Init.Parity       = UART_PARITY_NONE;
    huart3.Init.Mode         = UART_MODE_TX_RX;
    huart3.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart3.Init.OverSampling = UART_OVERSAMPLING_16;

    if (HAL_UART_Init(&huart3) != HAL_OK) {
        LOGE("[REMOTE] UART3 init FAILED!\r\n");
        return;
    }

    /* 使能 USART3 全局中断 */
    HAL_NVIC_SetPriority(USART3_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(USART3_IRQn);

    LOGI("[REMOTE] UART3 init OK\r\n");
}

static void remote_uart_start(void)
{
    HAL_UART_Receive_IT(&huart3, &rx_byte, 1);
}

/* ================ 公开接口 ================ */

void remote_init(void)
{
    memset(&g, 0, sizeof(g));
    remote_fsm_init(&g_fsm);

    remote_uart_init();
    remote_uart_start();
    LOGI("[REMOTE] UART3 ready, baud=%d\r\n", CFG_REMOTE_UART_BAUD);
}

void remote_deinit(void)
{
    HAL_UART_AbortReceive(&huart3);
    HAL_NVIC_DisableIRQ(USART3_IRQn);
}

/* fsm 自身无锁, 读取时加临界区与 ISR 写的 g_fsm 互斥 */
int remote_poll(remote_cmd_t *out)
{
    int r;
    taskENTER_CRITICAL();
    r = remote_fsm_poll(&g_fsm, out);
    taskEXIT_CRITICAL();
    return r;
}

bool remote_is_connected(void)
{
    uint32_t elapsed = (HAL_GetTick() - g.last_rx_ms);
    uint32_t timeout_ms = (uint32_t)(runtime_config_get()->no_signal_timeout_s * 1000.0f);
    return g.connected && (elapsed < timeout_ms);
}

void remote_disconnect(void)
{
    g.connected = false;
}

void remote_get_cmd(remote_cmd_t *out)
{
    taskENTER_CRITICAL();
    *out = g_fsm.cmd;
    taskEXIT_CRITICAL();
}

void remote_get_stats(remote_stats_t *out)
{
    taskENTER_CRITICAL();
    out->frame_count = g_fsm.frame_count;
    out->drop_count  = g_fsm.drop_count;
    out->last_rx_ms  = g.last_rx_ms;
    out->connected   = remote_is_connected();
    taskEXIT_CRITICAL();
}

/* ================ 遥测回传 (USART3 TX → 机载 ESP32) ================ */

/* 简单的发送互斥: USART3 TX 只由遥测任务调用, 与 RX 中断不冲突 */
bool remote_send_telem(const uint8_t *frame, uint16_t len)
{
    if (!frame || len == 0) {
        return false;
    }
    if (HAL_UART_Transmit(&huart3, (uint8_t *)frame, len, 20) != HAL_OK) {
        return false;
    }
    return true;
}

