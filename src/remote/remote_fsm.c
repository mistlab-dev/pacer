/**
 * @file remote_fsm.c
 * @brief 遥控帧解析状态机 — 纯 C 实现
 *
 * 设计要点:
 * 1. 无锁、无堆、无 HAL/FreeRTOS 依赖
 * 2. 中断级安全: 调用方保证互斥即可
 * 3. 帧同步保护: 数据段遇到 0xAA 时尝试重新同步
 *    避免数据字节恰好等于帧头导致的同步漂移
 */
#include "remote/remote_fsm.h"
#include <string.h>

void remote_fsm_init(remote_fsm_t *fsm)
{
    memset(fsm, 0, sizeof(*fsm));
    fsm->state = REMOTE_FSM_SYNC0;
    fsm->cmd.throttle = 0.0f;
    fsm->cmd.roll     = 0.0f;
    fsm->cmd.pitch    = 0.0f;
    fsm->cmd.yaw      = 0.0f;
    fsm->cmd.valid    = false;
}

/* ---- 内部: 解析完整帧 (从 buf 中) ---- */
static void parse_frame(remote_fsm_t *fsm)
{
    const uint8_t *frame = fsm->buf;

    /* 帧头校验 */
    if (frame[0] != REMOTE_FSM_HDR0 || frame[1] != REMOTE_FSM_HDR1) {
        fsm->drop_count++;
        return;
    }

    /* XOR 校验: 前 18 字节异或 */
    uint8_t crc = 0;
    for (int i = 0; i < REMOTE_FSM_DATA; i++)
        crc ^= frame[i];
    if (crc != frame[REMOTE_FSM_CRC_IDX]) {
        fsm->drop_count++;
        return;
    }

    /* 解包浮点 (小端) */
    float throttle, roll, pitch, yaw;
    memcpy(&throttle, &frame[2],  4);
    memcpy(&roll,     &frame[6],  4);
    memcpy(&pitch,    &frame[10], 4);
    memcpy(&yaw,      &frame[14], 4);

    /* 钳位 */
    if (throttle < 0.0f) throttle = 0.0f;
    if (throttle > 1.0f) throttle = 1.0f;
    if (roll < -1.0f) roll = -1.0f;
    if (roll > 1.0f)  roll = 1.0f;
    if (pitch < -1.0f) pitch = -1.0f;
    if (pitch > 1.0f)  pitch = 1.0f;
    if (yaw < -1.0f) yaw = -1.0f;
    if (yaw > 1.0f)  yaw = 1.0f;

    fsm->cmd.throttle = throttle;
    fsm->cmd.roll     = roll;
    fsm->cmd.pitch    = pitch;
    fsm->cmd.yaw      = yaw;
    fsm->cmd.valid    = true;
    fsm->new_data     = true;
    fsm->frame_count++;
}

bool remote_fsm_push_byte(remote_fsm_t *fsm, uint8_t b)
{
    bool completed = false;

    switch (fsm->state) {

    case REMOTE_FSM_SYNC0:
        if (b == REMOTE_FSM_HDR0) {
            fsm->buf[0] = b;
            fsm->idx    = 1;
            fsm->state  = REMOTE_FSM_SYNC1;
        }
        /* 不是 0xAA → 忽略，继续等待 */
        break;

    case REMOTE_FSM_SYNC1:
        if (b == REMOTE_FSM_HDR1) {
            fsm->buf[1] = b;
            fsm->idx    = 2;
            fsm->state  = REMOTE_FSM_BODY;
        } else if (b == REMOTE_FSM_HDR0) {
            /* 连续 0xAA: 重置到 0xAA 处 */
            fsm->buf[0] = b;
            fsm->idx    = 1;
            /* state 保持 SYNC1 */
        } else {
            fsm->state = REMOTE_FSM_SYNC0;
            fsm->idx   = 0;
        }
        break;

    case REMOTE_FSM_BODY:
        /* 数据段: 只在刚同步、还没收任何数据时 (idx==2) 检查帧头欺骗 */
        if (fsm->idx == 2 && b == REMOTE_FSM_HDR0) {
            /* 当前只有 AA 55, 收到另一个 AA: 可能是新帧头 */
            fsm->drop_count++;
            fsm->buf[0] = b;
            fsm->idx    = 1;
            fsm->state  = REMOTE_FSM_SYNC1;
            break;
        }

        /* 已有数据后, 直接收 (数据字节碰巧为 0xAA/0x55 很正常) */
        fsm->buf[fsm->idx++] = b;

        if (fsm->idx >= REMOTE_FSM_FRAME) {
            parse_frame(fsm);
            fsm->idx   = 0;
            fsm->state = REMOTE_FSM_SYNC0;
            completed = true;
        }
        break;
    }

    return completed;
}

int remote_fsm_poll(remote_fsm_t *fsm, remote_cmd_t *out)
{
    if (!fsm->new_data)
        return -1;

    *out = fsm->cmd;
    fsm->new_data = false;
    return 0;
}

void remote_fsm_get_stats(const remote_fsm_t *fsm, remote_stats_t *out)
{
    out->frame_count = fsm->frame_count;
    out->drop_count  = fsm->drop_count;
    out->connected   = (fsm->frame_count > 0);
    out->last_rx_ms  = 0;  /* 纯逻辑层不维护时间戳，由调用方提供 */
}