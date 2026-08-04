/**
 * @file telemetry.h
 * @brief 遥测上行 (飞控→地面) — 二进制帧协议
 *
 * 与 CLI 共用 USART1 (调试串口), 使用帧头区分:
 *   0xAA 0xA5 → 遥测帧
 *   人类可读文本 → CLI 输出
 *
 * 帧格式 (20 字节):
 *   [0]      0xAA        帧头1
 *   [1]      0xA5        帧头2 (与遥控帧 0xAA 0x55 区分)
 *   [2]      状态位        bit0=armed, bit1=flying, bit2=emergency,
 *                          bit3=imu_ok, bit4=battery_critical
 *   [3..6]   roll         float32, 度, 小端
 *   [7..10]  pitch        float32, 度, 小端
 *   [11..14] yaw          float32, 度, 小端
 *   [15..16] voltage      uint16, 10mV 单位 (e.g. 1240 = 12.40V)
 *   [17]     throttle     uint8, 0~255 (归一化 0.0~1.0)
 *   [18]     保留          0x00 (将来扩展)
 *   [19]     XOR 校验      前 19 字节异或和
 */
#ifndef PACER_TELEMETRY_H
#define PACER_TELEMETRY_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define TELEM_FRAME_HDR0    0xAA
#define TELEM_FRAME_HDR1    0xA5
#define TELEM_FRAME_SIZE    20

/* 状态位 (bit 掩码) */
#define TELEM_STATE_ARMED          (1 << 0)
#define TELEM_STATE_FLYING         (1 << 1)
#define TELEM_STATE_EMERGENCY      (1 << 2)
#define TELEM_STATE_IMU_OK         (1 << 3)
#define TELEM_STATE_BAT_CRITICAL   (1 << 4)

/* 遥测数据载荷 (飞控填充, 地面站解析) */
typedef struct {
    float   roll_deg;       /* 横滚 (度) */
    float   pitch_deg;      /* 俯仰 (度) */
    float   yaw_deg;        /* 偏航 (度) */
    float   throttle;       /* 油门 0~1 */
    float   voltage;        /* 电池电压 (V) */
    bool    armed;
    bool    flying;
    bool    emergency;
    bool    imu_ok;
} telemetry_data_t;

/**
 * @brief 编码遥测数据为二进制帧
 * @param out  输出缓冲区 (至少 TELEM_FRAME_SIZE 字节)
 * @param data 要编码的遥测数据
 */
void telemetry_encode(uint8_t *out, const telemetry_data_t *data);

/**
 * @brief 解码二进制帧为遥测数据
 * @param  frame 输入缓冲区 (TELEM_FRAME_SIZE 字节)
 * @param  out   解码后的遥测数据
 * @return 0=成功, -1=帧头错误, -2=XOR 校验失败
 */
int  telemetry_decode(const uint8_t *frame, telemetry_data_t *out);

/**
 * @brief 计算 XOR 校验 (前 19 字节异或)
 */
static inline uint8_t telemetry_crc(const uint8_t *buf)
{
    uint8_t crc = 0;
    for (int i = 0; i < TELEM_FRAME_SIZE - 1; i++)
        crc ^= buf[i];
    return crc;
}

#endif /* PACER_TELEMETRY_H */