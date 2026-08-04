/**
 * @file telemetry.c
 * @brief 遥测编解码 — 纯 C 实现, 无 HAL/FreeRTOS 依赖
 *
 * 编码在飞控 (USART1 发送), 解码可在地面站/上位机使用。
 * 与 remote_fsm 一样保持无锁、可单测。
 */
#include "telemetry/telemetry.h"
#include <string.h>

void telemetry_encode(uint8_t *out, const telemetry_data_t *data)
{
    out[0] = TELEM_FRAME_HDR0;
    out[1] = TELEM_FRAME_HDR1;

    /* 状态位 */
    uint8_t st = 0;
    if (data->armed)     st |= TELEM_STATE_ARMED;
    if (data->flying)    st |= TELEM_STATE_FLYING;
    if (data->emergency) st |= TELEM_STATE_EMERGENCY;
    if (data->imu_ok)    st |= TELEM_STATE_IMU_OK;
    if (data->voltage < 3.3f) st |= TELEM_STATE_BAT_CRITICAL;
    out[2] = st;

    /* 姿态 (度) */
    float r = data->roll_deg,  p = data->pitch_deg, y = data->yaw_deg;
    memcpy(&out[3],  &r, 4);
    memcpy(&out[7],  &p, 4);
    memcpy(&out[11], &y, 4);

    /* 电压 10mV 单位, 钳位 0~655.35V */
    float mv_f = data->voltage * 100.0f;
    if (mv_f < 0.0f) mv_f = 0.0f;
    if (mv_f > 65535.0f) mv_f = 65535.0f;
    uint16_t mv = (uint16_t)mv_f;
    out[15] = (uint8_t)(mv & 0xFF);
    out[16] = (uint8_t)((mv >> 8) & 0xFF);

    /* 油门 0~255 */
    float thr = data->throttle;
    if (thr < 0.0f) thr = 0.0f;
    if (thr > 1.0f) thr = 1.0f;
    out[17] = (uint8_t)(thr * 255.0f);

    out[18] = 0x00;   /* 保留 */

    out[19] = telemetry_crc(out);
}

int telemetry_decode(const uint8_t *frame, telemetry_data_t *out)
{
    if (!frame || !out) return -3;

    if (frame[0] != TELEM_FRAME_HDR0 || frame[1] != TELEM_FRAME_HDR1)
        return -1;

    if (frame[TELEM_FRAME_SIZE - 1] != telemetry_crc(frame))
        return -2;

    memset(out, 0, sizeof(*out));

    uint8_t st = frame[2];
    out->armed     = (st & TELEM_STATE_ARMED)    != 0;
    out->flying    = (st & TELEM_STATE_FLYING)   != 0;
    out->emergency = (st & TELEM_STATE_EMERGENCY)!= 0;
    out->imu_ok    = (st & TELEM_STATE_IMU_OK)   != 0;

    memcpy(&out->roll_deg,  &frame[3],  4);
    memcpy(&out->pitch_deg, &frame[7],  4);
    memcpy(&out->yaw_deg,   &frame[11], 4);

    uint16_t mv = (uint16_t)(frame[15] | (frame[16] << 8));
    out->voltage = (float)mv / 100.0f;

    out->throttle = (float)frame[17] / 255.0f;

    return 0;
}
