/**
 * @file remote_fsm.h
 * @brief 遥控帧解析状态机 — 纯 C，无 HAL/FreeRTOS 依赖
 *
 * 从 remote.c 抽出的可测试解析逻辑。职责单一：
 *   字节流输入 -> 帧校验 -> 浮点命令 + 接收统计
 *
 * 由 UART 中断驱动的调用方 (remote.c) 只需:
 *   remote_fsm_push_byte(fsm, b)
 *   remote_fsm_poll(fsm, &cmd)  // 有新命令时返回 0
 *
 * 协议 (19 字节 v2, 与 tools/espnow-remote/protocol.h 一致):
 *   [0]      0xAA       帧头 1
 *   [1]      0x55       帧头 2
 *   [2..5]   throttle   float 0~1   小端
 *   [6..9]   roll       float -1~+1 小端
 *   [10..13] pitch      float -1~+1 小端
 *   [14..17] yaw        float -1~+1 小端
 *   [18]     XOR        前 18 字节异或校验
 */
#ifndef PACER_REMOTE_FSM_H
#define PACER_REMOTE_FSM_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* 与 remote.h 保持一致，避免重复定义冲突 */
#include "remote/remote.h"

/* 协议常量 (与 espnow protocol.h 对齐) */
#define REMOTE_FSM_HDR0      0xAA
#define REMOTE_FSM_HDR1      0x55
#define REMOTE_FSM_FRAME     19
#define REMOTE_FSM_DATA      (REMOTE_FSM_FRAME - 1)   /* 前 18 字节 */
#define REMOTE_FSM_CRC_IDX   (REMOTE_FSM_FRAME - 1)   /* 第 19 字节 */

/* 状态机内部状态 */
typedef enum {
    REMOTE_FSM_SYNC0 = 0,   /* 等待帧头0 (0xAA) */
    REMOTE_FSM_SYNC1,       /* 等待帧头1 (0x55) */
    REMOTE_FSM_BODY,        /* 收集数据字节 */
} remote_fsm_state_t;

typedef struct {
    remote_fsm_state_t state;
    uint8_t            buf[REMOTE_FSM_FRAME];
    uint8_t            idx;            /* 当前缓冲游标 */
    uint32_t           frame_count;    /* 成功帧数 */
    uint32_t           drop_count;     /* 校验/帧头失败数 */
    /* 最近解析结果 */
    remote_cmd_t       cmd;
    bool               new_data;
} remote_fsm_t;

/**
 * @brief 初始化状态机
 */
void remote_fsm_init(remote_fsm_t *fsm);

/**
 * @brief 压入一个原始字节 (UART 中断上下文可调用，无锁)
 * @return true 表示本字节促成一帧解析完成
 */
bool remote_fsm_push_byte(remote_fsm_t *fsm, uint8_t b);

/**
 * @brief 取走最新命令 (若 new_data, 清零标志)
 * @return 0=有命令, -1=暂无
 */
int remote_fsm_poll(remote_fsm_t *fsm, remote_cmd_t *out);

/**
 * @brief 统计输出
 */
void remote_fsm_get_stats(const remote_fsm_t *fsm, remote_stats_t *out);

/* 测试辅助：构造一帧 (与 pacer_frame_xor 等价) */
static inline uint8_t remote_fsm_crc(const uint8_t *frame)
{
    uint8_t crc = 0;
    for (int i = 0; i < REMOTE_FSM_DATA; i++)
        crc ^= frame[i];
    return crc;
}

#endif /* PACER_REMOTE_FSM_H */
