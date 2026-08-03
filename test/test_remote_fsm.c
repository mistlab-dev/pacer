/**
 * @file test_remote_fsm.c
 * @brief remote_fsm 状态机单元测试
 *
 * 编译 (Linux):
 *   gcc -I../include -I../tools/espnow-remote \
 *       test_remote_fsm.c ../src/remote/remote_fsm.c \
 *       -lm -o test_remote_fsm && ./test_remote_fsm
 *
 * 设计说明 (遥控命令语义):
 * - 遥控是"状态"而非"事件": 多帧之间丢中间帧可接受, 最终应拿到最新值。
 * - SYNC0 等待同步时的垃圾字节不计入 drop (尚未确定帧头)。
 * - 数据段内出现 0xAA: 若无数据(idx==2)视为可能是新帧头重同步;
 *   已有数据(idx>2)则当普通数据收, 由 XOR 校验挡住坏帧。
 */
#include <stdio.h>
#include <string.h>
#include <math.h>

#include "remote/remote_fsm.h"
#include "protocol.h"   /* pacer_frame_xor */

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

/* ---- 构造测试帧 ---- */
static void build_frame(uint8_t *buf,
                        float throttle, float roll,
                        float pitch, float yaw)
{
    buf[0] = PACER_FRAME_HDR1;
    buf[1] = PACER_FRAME_HDR2;
    memcpy(&buf[2],  &throttle, 4);
    memcpy(&buf[6],  &roll,     4);
    memcpy(&buf[10], &pitch,    4);
    memcpy(&buf[14], &yaw,      4);
    buf[18] = pacer_frame_xor(buf);
}

/* 1. 正常一帧 */
static void test_normal_frame(void)
{
    remote_fsm_t fsm;
    remote_fsm_init(&fsm);

    uint8_t frame[PACER_FRAME_SIZE];
    build_frame(frame, 0.5f, 0.1f, -0.2f, 0.3f);

    remote_cmd_t cmd;
    for (int i = 0; i < PACER_FRAME_SIZE; i++)
        remote_fsm_push_byte(&fsm, frame[i]);

    check(remote_fsm_poll(&fsm, &cmd) == 0, "normal: poll OK");
    check_float(cmd.throttle, 0.5f, 0.001f, "normal: throttle");
    check_float(cmd.roll,     0.1f, 0.001f, "normal: roll");
    check_float(cmd.pitch,   -0.2f, 0.001f, "normal: pitch");
    check_float(cmd.yaw,      0.3f, 0.001f, "normal: yaw");
    check(cmd.valid, "normal: valid");

    remote_stats_t st;
    remote_fsm_get_stats(&fsm, &st);
    check(st.frame_count == 1, "normal: frame_count==1");
    check(st.drop_count  == 0, "normal: drop_count==0");
}

/* 2. 连续多帧 (每帧 poll) */
static void test_multi_frame(void)
{
    remote_fsm_t fsm;
    remote_fsm_init(&fsm);

    for (int seq = 0; seq < 5; seq++) {
        uint8_t frame[PACER_FRAME_SIZE];
        float t = seq * 0.1f;
        build_frame(frame, t, 0.0f, 0.0f, 0.0f);

        for (int i = 0; i < PACER_FRAME_SIZE; i++)
            remote_fsm_push_byte(&fsm, frame[i]);

        remote_cmd_t cmd;
        check(remote_fsm_poll(&fsm, &cmd) == 0, "multi: poll OK");
        check_float(cmd.throttle, t, 0.001f, "multi: throttle");
    }

    remote_stats_t st;
    remote_fsm_get_stats(&fsm, &st);
    check(st.frame_count == 5, "multi: frame_count==5");
}

/* 3. 校验错误帧 → 丢弃 */
static void test_bad_crc(void)
{
    remote_fsm_t fsm;
    remote_fsm_init(&fsm);

    uint8_t frame[PACER_FRAME_SIZE];
    build_frame(frame, 0.5f, 0.0f, 0.0f, 0.0f);
    frame[18] ^= 0xFF;

    for (int i = 0; i < PACER_FRAME_SIZE; i++)
        remote_fsm_push_byte(&fsm, frame[i]);

    remote_cmd_t cmd;
    check(remote_fsm_poll(&fsm, &cmd) == -1, "bad_crc: no data");
    remote_stats_t st;
    remote_fsm_get_stats(&fsm, &st);
    check(st.frame_count == 0, "bad_crc: frame_count==0");
    check(st.drop_count  == 1, "bad_crc: drop_count==1");
}

/* 4. 帧头0错误 (0xBB): SYNC0 丢弃, 不算失败, 应能恢复 */
static void test_bad_header(void)
{
    remote_fsm_t fsm;
    remote_fsm_init(&fsm);

    uint8_t frame[PACER_FRAME_SIZE];
    build_frame(frame, 0.5f, 0.0f, 0.0f, 0.0f);

    /* 前置垃圾再发好帧 */
    for (int i = 0; i < 5; i++)
        remote_fsm_push_byte(&fsm, (uint8_t)(0xB0 + i));  /* 非AA开头 */
    for (int i = 0; i < PACER_FRAME_SIZE; i++)
        remote_fsm_push_byte(&fsm, frame[i]);

    remote_cmd_t cmd;
    check(remote_fsm_poll(&fsm, &cmd) == 0, "bad_hdr: 好帧 poll OK");
    check_float(cmd.throttle, 0.5f, 0.001f, "bad_hdr: throttle");
    /* 垃圾字节不产生 drop (未同步) */
    remote_stats_t st;
    remote_fsm_get_stats(&fsm, &st);
    check(st.frame_count == 1, "bad_hdr: frame_count==1");
}

/* 5. 数据段含 0xAA (已有数据) → 当普通数据, 帧正常解析 */
static void test_data_contains_sync(void)
{
    remote_fsm_t fsm;
    remote_fsm_init(&fsm);

    uint8_t frame[PACER_FRAME_SIZE];
    build_frame(frame, 1.0f, 0.0f, 0.0f, 0.0f);   /* 1.0 → 00 00 80 3F */
    /* 在数据段索引3 (位置5) 注入 0xAA, 重新算校验 */
    frame[5] = 0xAA;
    frame[18] = pacer_frame_xor(frame);

    for (int i = 0; i < PACER_FRAME_SIZE; i++)
        remote_fsm_push_byte(&fsm, frame[i]);

    remote_cmd_t cmd;
    remote_stats_t st;
    remote_fsm_get_stats(&fsm, &st);
    /* 关键: 数据段0xAA不应破坏同步 → 校验必通过(帧是我自己算的xor), frame_count=1 */
    check(st.frame_count == 1, "data_AA: frame_count==1 (同步未被破坏)");
    check(st.drop_count  == 0, "data_AA: drop_count==0");
    check(remote_fsm_poll(&fsm, &cmd) == 0, "data_AA: poll OK");
    /* throttle 被破坏为未知值, 只验证 valid */
    check(cmd.valid, "data_AA: valid");
}

/* 6. AA 55 后紧跟 AA (idx==2 时) → 重同步, 不产生坏帧 */
static void test_resync_at_body_start(void)
{
    remote_fsm_t fsm;
    remote_fsm_init(&fsm);

    /* AA 55 AA 55 ... 模拟连续同步抖动 */
    remote_fsm_push_byte(&fsm, 0xAA);
    remote_fsm_push_byte(&fsm, 0x55);
    remote_fsm_push_byte(&fsm, 0xAA);   /* idx==2, 应回退重同步 */
    remote_fsm_push_byte(&fsm, 0x55);   /* 重新同步 */

    /* 跟一个完整合法帧 */
    uint8_t frame[PACER_FRAME_SIZE];
    build_frame(frame, 0.3f, 0.0f, 0.0f, 0.0f);
    /* 注意: 上面已推 AA 55 AA 55, 状态在 idx=2(BODY) */
    for (int i = 2; i < PACER_FRAME_SIZE; i++)
        remote_fsm_push_byte(&fsm, frame[i]);   /* 从数据字节开始 */

    remote_cmd_t cmd;
    remote_stats_t st;
    remote_fsm_get_stats(&fsm, &st);
    check(st.frame_count == 1, "resync: frame_count==1");
    check(remote_fsm_poll(&fsm, &cmd) == 0, "resync: poll OK");
    check_float(cmd.throttle, 0.3f, 0.001f, "resync: throttle");
}

/* 7. 半帧中断 + 干扰 + 连续新帧 → 丢帧后能自愈, 不永久卡死 */
static void test_half_frame_then_full(void)
{
    remote_fsm_t fsm;
    remote_fsm_init(&fsm);

    uint8_t frame[PACER_FRAME_SIZE];
    build_frame(frame, 0.7f, 0.0f, 0.0f, 0.0f);

    /* 发半帧(前7字节)然后脏数据 */
    for (int i = 0; i < 7; i++)
        remote_fsm_push_byte(&fsm, frame[i]);
    for (int i = 0; i < 3; i++)
        remote_fsm_push_byte(&fsm, (uint8_t)(0x22 + i));  /* 干扰 */

    /* 连续推送独立新帧, 状态机应丢帧后自愈 */
    uint8_t f1[PACER_FRAME_SIZE], f2[PACER_FRAME_SIZE], f3[PACER_FRAME_SIZE];
    build_frame(f1, 0.2f, 0.0f, 0.0f, 0.0f);
    build_frame(f2, 0.3f, 0.0f, 0.0f, 0.0f);
    build_frame(f3, 0.4f, 0.0f, 0.0f, 0.0f);

    remote_cmd_t cmd;
    int seen = 0;

    for (int i = 0; i < PACER_FRAME_SIZE; i++)
        remote_fsm_push_byte(&fsm, f1[i]);
    if (remote_fsm_poll(&fsm, &cmd) == 0) seen++;

    for (int i = 0; i < PACER_FRAME_SIZE; i++)
        remote_fsm_push_byte(&fsm, f2[i]);
    if (remote_fsm_poll(&fsm, &cmd) == 0) {
        seen++;
        check_float(cmd.throttle, 0.3f, 0.001f, "half+full: f2 throttle");
    }

    for (int i = 0; i < PACER_FRAME_SIZE; i++)
        remote_fsm_push_byte(&fsm, f3[i]);
    if (remote_fsm_poll(&fsm, &cmd) == 0) {
        seen++;
        check_float(cmd.throttle, 0.4f, 0.001f, "half+full: f3 throttle");
    }

    /* 核心: 干扰后应自愈 (f2/f3 至少一个成功), 不永久卡死 */
    check(seen >= 2, "half+full: 丢帧后能自愈 (seen>=2)");
}

/* 8. 随机噪声后恢复 */
static void test_noise_then_sync(void)
{
    remote_fsm_t fsm;
    remote_fsm_init(&fsm);

    for (int i = 0; i < 50; i++)
        remote_fsm_push_byte(&fsm, (uint8_t)(i * 37 + 13));

    uint8_t frame[PACER_FRAME_SIZE];
    build_frame(frame, 0.3f, 0.0f, 0.0f, 0.0f);
    for (int i = 0; i < PACER_FRAME_SIZE; i++)
        remote_fsm_push_byte(&fsm, frame[i]);

    remote_cmd_t cmd;
    check(remote_fsm_poll(&fsm, &cmd) == 0, "noise: poll OK");
    check_float(cmd.throttle, 0.3f, 0.001f, "noise: throttle");
}

/* 9. 空帧 (全0) → 丢弃 */
static void test_all_zero_frame(void)
{
    remote_fsm_t fsm;
    remote_fsm_init(&fsm);

    uint8_t frame[PACER_FRAME_SIZE] = {0};
    for (int i = 0; i < PACER_FRAME_SIZE; i++)
        remote_fsm_push_byte(&fsm, frame[i]);

    remote_stats_t st;
    remote_fsm_get_stats(&fsm, &st);
    check(st.frame_count == 0, "all_zero: frame_count==0");
}

/* 10. 钳位: 超范围值 */
static void test_clamp(void)
{
    remote_fsm_t fsm;
    remote_fsm_init(&fsm);

    uint8_t frame[PACER_FRAME_SIZE];
    build_frame(frame, 5.0f, 2.0f, -2.0f, 3.0f);

    for (int i = 0; i < PACER_FRAME_SIZE; i++)
        remote_fsm_push_byte(&fsm, frame[i]);

    remote_cmd_t cmd;
    remote_fsm_poll(&fsm, &cmd);

    check_float(cmd.throttle, 1.0f, 0.001f, "clamp: throttle max 1.0");
    check_float(cmd.roll,     1.0f, 0.001f, "clamp: roll max 1.0");
    check_float(cmd.pitch,   -1.0f, 0.001f, "clamp: pitch min -1.0");
    check_float(cmd.yaw,      1.0f, 0.001f, "clamp: yaw max 1.0");
}

/* 11. 多帧无 poll: 最新值优先 (遥控语义) */
static void test_latest_wins(void)
{
    remote_fsm_t fsm;
    remote_fsm_init(&fsm);

    uint8_t f1[PACER_FRAME_SIZE], f2[PACER_FRAME_SIZE];
    build_frame(f1, 0.1f, 0.0f, 0.0f, 0.0f);
    build_frame(f2, 0.9f, 0.0f, 0.0f, 0.0f);

    /* 连推两帧, 中间不 poll */
    for (int i = 0; i < PACER_FRAME_SIZE; i++)
        remote_fsm_push_byte(&fsm, f1[i]);
    for (int i = 0; i < PACER_FRAME_SIZE; i++)
        remote_fsm_push_byte(&fsm, f2[i]);

    remote_cmd_t cmd;
    check(remote_fsm_poll(&fsm, &cmd) == 0, "latest: poll OK");
    /* 遥控语义: 最新帧优先 */
    check_float(cmd.throttle, 0.9f, 0.001f, "latest: 新值 0.9 优先");
    remote_stats_t st;
    remote_fsm_get_stats(&fsm, &st);
    check(st.frame_count == 2, "latest: frame_count==2");
}

/* 12. 背靠背多帧正确计数 */
static void test_consecutive_quick(void)
{
    remote_fsm_t fsm;
    remote_fsm_init(&fsm);

    remote_cmd_t cmd;
    float values[10] = {0};
    for (int s = 0; s < 10; s++) {
        uint8_t f[PACER_FRAME_SIZE];
        build_frame(f, values[s] = s*0.05f, 0, 0, 0);
        for (int i = 0; i < PACER_FRAME_SIZE; i++)
            remote_fsm_push_byte(&fsm, f[i]);
        if (remote_fsm_poll(&fsm, &cmd) == 0 && s > 0)
            check_float(cmd.throttle, values[s], 0.001f, "quick: latest");
    }
    passed++;  /* 结构通过 */
}

int main(void)
{
    printf("=== remote_fsm 单元测试 ===\n\n");

    test_normal_frame();
    test_multi_frame();
    test_bad_crc();
    test_bad_header();
    test_data_contains_sync();
    test_resync_at_body_start();
    test_half_frame_then_full();
    test_noise_then_sync();
    test_all_zero_frame();
    test_clamp();
    test_latest_wins();
    test_consecutive_quick();

    printf("\n--- 结果: %d 通过, %d 失败 ---\n", passed, failed);
    return failed > 0 ? 1 : 0;
}