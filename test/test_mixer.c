/**
 * @file test_mixer.c
 * @brief 四旋翼混控器单元测试
 *
 * 编译: gcc -I../include test_mixer.c ../src/ctrl/quad_mixer.c -lm -o test_mixer
 */

#include <stdio.h>
#include <math.h>
#include <string.h>
#include "ctrl/quad_mixer.h"

/* 屏蔽 CFG_UART_PLAIN_DEBUG 里的 printf，减少测试输出 */
#define printf(...)

static int total = 0, passed = 0;

#define ASSERT(cond, fmt, ...) do { \
    total++; \
    if (!(cond)) { \
        printf("  FAIL %s:%d: " fmt "\n", __FILE__, __LINE__, ##__VA_ARGS__); \
    } else { \
        passed++; \
    } \
} while(0)

#undef printf

static void test_init(void)
{
    printf("[MIXER] init\n");
    quad_mixer_t m;
    mixer_config_t cfg = MIXER_CONFIG_DEFAULT;
    ASSERT(quad_mixer_init(&m, &cfg) == 0, "init failed");
    ASSERT(m.armed == false, "should be disarmed");
    ASSERT(m.enabled == false, "should be disabled");
    ASSERT(quad_mixer_is_armed(&m) == false, "is_armed false");
}

static void test_hover_only(void)
{
    printf("[MIXER] hover (throttle=0.5, no correction)\n");
    quad_mixer_t m;
    mixer_config_t cfg = MIXER_CONFIG_DEFAULT;
    quad_mixer_init(&m, &cfg);
    quad_mixer_arm(&m);

    mixer_output_t out = quad_mixer_update(&m, 0.5f, 0.0f, 0.0f, 0.0f);

    /* 悬停: 所有电机相等 */
    ASSERT(fabsf(out.motor[QUAD_FL] - out.motor[QUAD_FR]) < 1e-6f, "FL!=FR");
    ASSERT(fabsf(out.motor[QUAD_FL] - out.motor[QUAD_RL]) < 1e-6f, "FL!=RL");
    ASSERT(fabsf(out.motor[QUAD_FL] - out.motor[QUAD_RR]) < 1e-6f, "FL!=RR");
    ASSERT(fabsf(out.motor[QUAD_FL] - 0.5f) < 1e-4f, "motor=%.4f, expect 0.5", out.motor[QUAD_FL]);
}

static void test_roll_right(void)
{
    printf("[MIXER] roll right (+)\n");
    quad_mixer_t m;
    mixer_config_t cfg = MIXER_CONFIG_DEFAULT;
    quad_mixer_init(&m, &cfg);
    quad_mixer_arm(&m);

    /* roll 正=右倾 → 右侧减速, 左侧加速 */
    mixer_output_t out = quad_mixer_update(&m, 0.5f, 0.2f, 0.0f, 0.0f);

    ASSERT(out.motor[QUAD_FL] > out.motor[QUAD_FR], "FL(%.4f) should > FR(%.4f)",
           out.motor[QUAD_FL], out.motor[QUAD_FR]);
    ASSERT(out.motor[QUAD_RL] > out.motor[QUAD_RR], "RL(%.4f) should > RR(%.4f)",
           out.motor[QUAD_RL], out.motor[QUAD_RR]);

    /* 对称: left - center == center - right */
    float diff_left  = out.motor[QUAD_FL] - 0.5f;
    float diff_right = 0.5f - out.motor[QUAD_FR];
    ASSERT(fabsf(diff_left - diff_right) < 1e-4f, "roll asymmetry: L=%.4f R=%.4f",
           diff_left, diff_right);
}

static void test_pitch_forward(void)
{
    printf("[MIXER] pitch forward (+)\n");
    quad_mixer_t m;
    mixer_config_t cfg = MIXER_CONFIG_DEFAULT;
    quad_mixer_init(&m, &cfg);
    quad_mixer_arm(&m);

    /* pitch 正=前倾 → 前侧减速, 后侧加速 */
    mixer_output_t out = quad_mixer_update(&m, 0.5f, 0.0f, 0.2f, 0.0f);

    ASSERT(out.motor[QUAD_RL] > out.motor[QUAD_FL], "RL(%.4f) should > FL(%.4f)",
           out.motor[QUAD_RL], out.motor[QUAD_FL]);
    ASSERT(out.motor[QUAD_RR] > out.motor[QUAD_FR], "RR(%.4f) should > FR(%.4f)",
           out.motor[QUAD_RR], out.motor[QUAD_FR]);
}

static void test_yaw_cw(void)
{
    printf("[MIXER] yaw CW (+)\n");
    quad_mixer_t m;
    mixer_config_t cfg = MIXER_CONFIG_DEFAULT;
    quad_mixer_init(&m, &cfg);
    quad_mixer_arm(&m);

    /* yaw 正=顺时针 → CCW加速(FR,RL), CW减速(FL,RR) */
    mixer_output_t out = quad_mixer_update(&m, 0.5f, 0.0f, 0.0f, 0.2f);

    ASSERT(out.motor[QUAD_FR] > out.motor[QUAD_FL], "FR(%.4f) should > FL(%.4f) CCW accel",
           out.motor[QUAD_FR], out.motor[QUAD_FL]);
    ASSERT(out.motor[QUAD_RL] > out.motor[QUAD_RR], "RL(%.4f) should > RR(%.4f) CCW accel",
           out.motor[QUAD_RL], out.motor[QUAD_RR]);
}

static void test_throttle_clamp(void)
{
    printf("[MIXER] throttle clamp\n");
    quad_mixer_t m;
    mixer_config_t cfg = MIXER_CONFIG_DEFAULT;
    quad_mixer_init(&m, &cfg);
    quad_mixer_arm(&m);

    /* 油门超范围应限幅 */
    mixer_output_t out = quad_mixer_update(&m, 2.0f, 0.0f, 0.0f, 0.0f);
    for (int i = 0; i < QUAD_NUM_MOTORS; i++) {
        ASSERT(out.motor[i] <= 1.0f + 1e-6f, "motor[%d]=%.4f > 1.0", i, out.motor[i]);
    }

    out = quad_mixer_update(&m, -1.0f, 0.0f, 0.0f, 0.0f);
    for (int i = 0; i < QUAD_NUM_MOTORS; i++) {
        ASSERT(out.motor[i] >= 0.0f - 1e-6f, "motor[%d]=%.4f < 0", i, out.motor[i]);
    }
}

static void test_disarmed_no_output(void)
{
    printf("[MIXER] disarmed = no output\n");
    quad_mixer_t m;
    mixer_config_t cfg = MIXER_CONFIG_DEFAULT;
    quad_mixer_init(&m, &cfg);
    /* 未解锁 */
    mixer_output_t out = quad_mixer_update(&m, 0.5f, 0.0f, 0.0f, 0.0f);
    for (int i = 0; i < QUAD_NUM_MOTORS; i++) {
        ASSERT(fabsf(out.motor[i]) < 1e-6f, "motor[%d]=%.4f, expect 0", i, out.motor[i]);
    }
}

static void test_full_thrust(void)
{
    printf("[MIXER] full thrust\n");
    quad_mixer_t m;
    mixer_config_t cfg = MIXER_CONFIG_DEFAULT;
    quad_mixer_init(&m, &cfg);
    quad_mixer_arm(&m);

    mixer_output_t out = quad_mixer_update(&m, 1.0f, 0.0f, 0.0f, 0.0f);
    for (int i = 0; i < QUAD_NUM_MOTORS; i++) {
        ASSERT(fabsf(out.motor[i] - 1.0f) < 1e-4f, "motor[%d]=%.4f, expect 1.0",
               i, out.motor[i]);
    }
}

static void test_stop(void)
{
    printf("[MIXER] stop\n");
    quad_mixer_t m;
    mixer_config_t cfg = MIXER_CONFIG_DEFAULT;
    quad_mixer_init(&m, &cfg);
    quad_mixer_arm(&m);

    quad_mixer_stop(&m);
    ASSERT(m.enabled == false, "enabled after stop");
    mixer_output_t out = quad_mixer_update(&m, 0.5f, 0.0f, 0.0f, 0.0f);
    for (int i = 0; i < QUAD_NUM_MOTORS; i++) {
        ASSERT(fabsf(out.motor[i]) < 1e-6f, "motor[%d]=%.4f after stop", i, out.motor[i]);
    }
}

int main(void)
{
    printf("=== PACER Mixer Unit Tests ===\n\n");

    test_init();
    test_hover_only();
    test_roll_right();
    test_pitch_forward();
    test_yaw_cw();
    test_throttle_clamp();
    test_disarmed_no_output();
    test_full_thrust();
    test_stop();

    printf("\n--- %d/%d passed ---\n", passed, total);
    return (passed == total) ? 0 : 1;
}
