/**
 * @file test_telemetry.c
 * @brief telemetry 编解码单元测试
 *
 * 编译 (Linux):
 *   gcc -I../include test_telemetry.c ../src/telemetry/telemetry.c \
 *       -lm -o test_telemetry && ./test_telemetry
 */
#include <stdio.h>
#include <string.h>
#include <math.h>

#include "telemetry/telemetry.h"

static int passed = 0, failed = 0;

static void check(int cond, const char *msg)
{
    if (cond) passed++;
    else { failed++; printf("  FAIL: %s\n", msg); }
}

static void check_float(float val, float expect, float eps, const char *msg)
{
    if (isnan(val) || fabsf(val - expect) < eps) passed++;
    else { failed++; printf("  FAIL: %s (got %.4f, expected %.4f)\n", msg, val, expect); }
}

/* 1. 编解码往返一致 */
static void test_roundtrip(void)
{
    telemetry_data_t in = {
        .roll_deg = 12.5f, .pitch_deg = -3.25f, .yaw_deg = 45.0f,
        .throttle = 0.65f, .voltage = 12.40f,
        .armed = true, .flying = true, .emergency = false, .imu_ok = true,
    };

    uint8_t frame[TELEM_FRAME_SIZE];
    telemetry_encode(frame, &in);

    /* 帧头正确 */
    check(frame[0] == TELEM_FRAME_HDR0, "roundtrip: hdr0");
    check(frame[1] == TELEM_FRAME_HDR1, "roundtrip: hdr1");
    /* 校验正确 */
    check(frame[TELEM_FRAME_SIZE-1] == telemetry_crc(frame), "roundtrip: crc");

    telemetry_data_t out;
    check(telemetry_decode(frame, &out) == 0, "roundtrip: decode OK");

    check_float(out.roll_deg,  12.5f,  0.001f, "roundtrip: roll");
    check_float(out.pitch_deg, -3.25f, 0.001f, "roundtrip: pitch");
    check_float(out.yaw_deg,   45.0f,  0.001f, "roundtrip: yaw");
    check_float(out.throttle,  0.65f,  0.01f,  "roundtrip: throttle (8bit)");
    check_float(out.voltage,   12.40f, 0.011f, "roundtrip: voltage");
    check(out.armed,     "roundtrip: armed");
    check(out.flying,    "roundtrip: flying");
    check(!out.emergency, "roundtrip: !emergency");
    check(out.imu_ok,    "roundtrip: imu_ok");
}

/* 2. 状态位全部置位 */
static void test_all_flags(void)
{
    telemetry_data_t in = {
        .armed = true, .flying = true, .emergency = true, .imu_ok = true,
        .voltage = 3.0f,   /* < 3.3V → critical */
        .roll_deg = 0, .pitch_deg = 0, .yaw_deg = 0,
        .throttle = 0,
    };
    uint8_t frame[TELEM_FRAME_SIZE];
    telemetry_encode(frame, &in);

    /* bit4 critical 由 encode 自动置位 */
    check(frame[2] & TELEM_STATE_ARMED,      "all_flags: armed bit");
    check(frame[2] & TELEM_STATE_FLYING,     "all_flags: flying bit");
    check(frame[2] & TELEM_STATE_EMERGENCY,  "all_flags: emergency bit");
    check(frame[2] & TELEM_STATE_IMU_OK,     "all_flags: imu_ok bit");
    check(frame[2] & TELEM_STATE_BAT_CRITICAL, "all_flags: bat critical bit");

    telemetry_data_t out;
    telemetry_decode(frame, &out);
    check(out.emergency, "all_flags: decode emergency");
}

/* 3. 帧头错误 */
static void test_bad_header(void)
{
    telemetry_data_t in = {0};
    uint8_t frame[TELEM_FRAME_SIZE];
    telemetry_encode(frame, &in);
    frame[0] = 0xBB;

    telemetry_data_t out;
    check(telemetry_decode(frame, &out) == -1, "bad_hdr: return -1");
}

/* 4. 校验错误 */
static void test_bad_crc(void)
{
    telemetry_data_t in = {0};
    uint8_t frame[TELEM_FRAME_SIZE];
    telemetry_encode(frame, &in);
    frame[5] ^= 0x55;   /* 改数据, 不改crc */

    telemetry_data_t out;
    check(telemetry_decode(frame, &out) == -2, "bad_crc: return -2");
}

/* 5. 钳位: 超范围输入 */
static void test_clamp(void)
{
    telemetry_data_t in = {
        .throttle = 5.0f, .voltage = 999.0f,
        .roll_deg = 0, .pitch_deg = 0, .yaw_deg = 0,
        .armed = false, .flying = false, .emergency = false, .imu_ok = false,
    };
    uint8_t frame[TELEM_FRAME_SIZE];
    telemetry_encode(frame, &in);

    check(frame[17] == 255, "clamp: throttle max 255");
    check(frame[15] == 0xFF && frame[16] == 0xFF, "clamp: voltage max 65535");

    telemetry_data_t out;
    telemetry_decode(frame, &out);
    check_float(out.throttle, 1.0f, 0.01f, "clamp: decoded throttle 1.0");
    check_float(out.voltage, 655.35f, 0.01f, "clamp: decoded voltage capped");
}

/* 6. 负油门钳位到 0 */
static void test_neg_throttle(void)
{
    telemetry_data_t in = {
        .voltage = 12.0f, .throttle = -1.0f,
    };
    uint8_t frame[TELEM_FRAME_SIZE];
    telemetry_encode(frame, &in);
    check(frame[17] == 0, "neg_thr: throttle min 0");
}

/* 7. 连续多帧编解码 (并发流: 遥控帧 + 遥测帧类型区分) */
static void test_distinct_from_remote(void)
{
    /* 遥测帧头 0xAA 0xA5, 遥控帧 0xAA 0x55 — 应能区分 */
    telemetry_data_t td = {0};
    uint8_t telem[TELEM_FRAME_SIZE];
    telemetry_encode(telem, &td);

    check(telem[1] == 0xA5, "distinct: telemetry hdr1 is 0xA5");
    check(telem[0] == 0xAA, "distinct: telemetry hdr0 is 0xAA (shared)");

    /* 用遥控帧头喂遥测解码 → 必须失败 */
    uint8_t remote_hdr[TELEM_FRAME_SIZE];
    memcpy(remote_hdr, telem, TELEM_FRAME_SIZE);
    remote_hdr[1] = 0x55;   /* 变成遥控帧头 */
    remote_hdr[19] = telemetry_crc(remote_hdr);
    telemetry_data_t out;
    check(telemetry_decode(remote_hdr, &out) == -1,
          "distinct: remote frame rejected by telemetry decoder");
}

int main(void)
{
    printf("=== telemetry 单元测试 ===\n\n");

    test_roundtrip();
    test_all_flags();
    test_bad_header();
    test_bad_crc();
    test_clamp();
    test_neg_throttle();
    test_distinct_from_remote();

    printf("\n--- 结果: %d 通过, %d 失败 ---\n", passed, failed);
    return failed > 0 ? 1 : 0;
}
