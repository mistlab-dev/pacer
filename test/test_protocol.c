/**
 * @file test_protocol.c
 * @brief ESP-NOW 19 字节遥控帧协议单元测试
 *
 * 编译: gcc -I../tools/espnow-remote test_protocol.c -lm -o test_protocol
 */

#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "protocol.h"

static int total = 0, passed = 0;

#define ASSERT(cond, fmt, ...) do { \
    total++; \
    if (!(cond)) { \
        printf("  FAIL %s:%d: " fmt "\n", __FILE__, __LINE__, ##__VA_ARGS__); \
    } else { \
        passed++; \
    } \
} while(0)

static void test_frame_construct(void)
{
    printf("[PROTO] frame construction\n");
    uint8_t f[PACER_FRAME_SIZE];
    f[0] = PACER_FRAME_HDR1;
    f[1] = PACER_FRAME_HDR2;
    float thr = 0.5f, roll = -0.1f, pitch = 0.2f, yaw = 0.0f;
    memcpy(f + 2, &thr, 4);
    memcpy(f + 6, &roll, 4);
    memcpy(f + 10, &pitch, 4);
    memcpy(f + 14, &yaw, 4);
    f[18] = pacer_frame_xor(f);

    ASSERT(pacer_frame_valid(f, PACER_FRAME_SIZE), "valid frame should pass");

    float r_thr, r_roll, r_pitch, r_yaw;
    memcpy(&r_thr, f + 2, 4);
    memcpy(&r_roll, f + 6, 4);
    memcpy(&r_pitch, f + 10, 4);
    memcpy(&r_yaw, f + 14, 4);

    ASSERT(r_thr == 0.5f, "throttle mismatch");
    ASSERT(r_roll == -0.1f, "roll mismatch");
    ASSERT(r_pitch == 0.2f, "pitch mismatch");
    ASSERT(r_yaw == 0.0f, "yaw mismatch");
}

static void test_wrong_length(void)
{
    printf("[PROTO] wrong length\n");
    uint8_t f[PACER_FRAME_SIZE];
    f[0] = PACER_FRAME_HDR1;
    f[1] = PACER_FRAME_HDR2;
    memset(f + 2, 0, PACER_FRAME_SIZE - 2);
    f[18] = pacer_frame_xor(f);

    ASSERT(pacer_frame_valid(f, PACER_FRAME_SIZE) != 0, "correct size OK");
    ASSERT(pacer_frame_valid(f, 5) == 0, "too short rejected");
    ASSERT(pacer_frame_valid(f, 30) == 0, "too long rejected");
}

static void test_wrong_header(void)
{
    printf("[PROTO] wrong header\n");
    uint8_t f[PACER_FRAME_SIZE];
    f[0] = 0x00; f[1] = 0x00;
    memset(f + 2, 0, PACER_FRAME_SIZE - 2);
    f[18] = pacer_frame_xor(f);
    ASSERT(pacer_frame_valid(f, PACER_FRAME_SIZE) == 0, "wrong hdr rejected");
}

static void test_bad_checksum(void)
{
    printf("[PROTO] bad checksum\n");
    uint8_t f[PACER_FRAME_SIZE];
    f[0] = PACER_FRAME_HDR1;
    f[1] = PACER_FRAME_HDR2;
    memset(f + 2, 0, PACER_FRAME_SIZE - 2);
    /* corrupt payload byte 4, don't fix XOR */
    f[4] = 0x42;
    /* correct xor for original 0xAA 0x55 + all zeros would be 0xFF.
     * after corruption it's 0xAA ^ 0x55 ^ 0x42 = 0xBD, but we leave 0xFF */
    ASSERT(pacer_frame_valid(f, PACER_FRAME_SIZE) == 0, "bad xor rejected");
}

static void test_frame_xor_correctness(void)
{
    printf("[PROTO] XOR correctness\n");
    uint8_t f[PACER_FRAME_SIZE];
    /* 全 0 帧 */
    memset(f, 0, PACER_FRAME_SIZE);
    uint8_t xor_val = pacer_frame_xor(f);
    ASSERT(xor_val == 0, "all-zero xor should be 0");

    /* 单字节置 1 */
    memset(f, 0, PACER_FRAME_SIZE);
    f[0] = PACER_FRAME_HDR1;
    f[1] = PACER_FRAME_HDR2;
    f[5] = 0x01;
    xor_val = pacer_frame_xor(f);
    ASSERT(xor_val == (PACER_FRAME_HDR1 ^ PACER_FRAME_HDR2 ^ 0x01),
           "xor mismatch: 0x%02x", xor_val);
}

int main(void)
{
    printf("=== PACER ESP-NOW Protocol Unit Tests ===\n\n");

    test_frame_construct();
    test_wrong_length();
    test_wrong_header();
    test_bad_checksum();
    test_frame_xor_correctness();

    printf("\n--- %d/%d passed ---\n", passed, total);
    return (passed == total) ? 0 : 1;
}
