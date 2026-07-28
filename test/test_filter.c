/**
 * @file test_filter.c
 * @brief 姿态滤波器单元测试 (Madgwick + 互补滤波)
 *
 * 编译: gcc -I../include test_filter.c ../src/filter/filter.c -lm -o test_filter
 */

#include <stdio.h>
#include <math.h>
#include "filter/filter.h"
#include "sensor/imu.h"

static int total = 0, passed = 0;

#define ASSERT(cond, fmt, ...) do { \
    total++; \
    if (!(cond)) { \
        printf("  FAIL %s:%d: " fmt "\n", __FILE__, __LINE__, ##__VA_ARGS__); \
    } else { \
        passed++; \
    } \
} while(0)

static int assert_fuzzy(float val, float expect, float eps, const char *name)
{
    if (fabsf(val - expect) > eps) {
        printf("  FAIL %s: %.4f, expect %.4f (eps=%.4f)\n", name, val, expect, eps);
        total++;
        return 0;
    }
    total++;
    passed++;
    return 1;
}

static imu_sample_t make_sample(float ax, float ay, float az,
                                 float gx, float gy, float gz)
{
    imu_sample_t s = {0};
    s.accel.x = ax; s.accel.y = ay; s.accel.z = az;
    s.gyro.x  = gx; s.gyro.y  = gy; s.gyro.z  = gz;
    return s;
}

static void test_filter_init_madgwick(void)
{
    printf("[FILTER] init Madgwick\n");
    filter_config_t cfg = {
        .type  = FILTER_MADGWICK,
        .alpha = 0.98f,
        .beta  = 0.1f,
    };
    ASSERT(filter_init(&cfg) == 0, "init failed");

    attitude_t att = filter_get_attitude();
    ASSERT(fabsf(att.roll) < 1e-4f, "init roll=%.4f", att.roll);
    ASSERT(fabsf(att.pitch) < 1e-4f, "init pitch=%.4f", att.pitch);
    ASSERT(fabsf(att.yaw) < 1e-4f, "init yaw=%.4f", att.yaw);
}

static void test_filter_init_complementary(void)
{
    printf("[FILTER] init Complementary\n");
    filter_config_t cfg = {
        .type  = FILTER_COMPLEMENTARY,
        .alpha = 0.98f,
        .beta  = 0.04f,
    };
    ASSERT(filter_init(&cfg) == 0, "init failed");
}

static void test_filter_reset(void)
{
    printf("[FILTER] reset\n");
    filter_config_t cfg = { .type = FILTER_MADGWICK, .beta = 0.1f };
    filter_init(&cfg);

    imu_sample_t s = make_sample(0, 0, 9.81f, 10.0f, 0, 0);
    filter_update(&s, 0.01f);

    filter_reset();
    attitude_t att = filter_get_attitude();
    ASSERT(fabsf(att.roll) < 1e-4f, "reset roll=%.4f", att.roll);
    ASSERT(fabsf(att.pitch) < 1e-4f, "reset pitch=%.4f", att.pitch);
}

static void test_madgwick_static_flat(void)
{
    printf("[FILTER] Madgwick static flat (accel=0,0,9.81)\n");
    filter_config_t cfg = { .type = FILTER_MADGWICK, .beta = 0.1f };
    filter_init(&cfg);

    imu_sample_t s = make_sample(0, 0, 9.81f, 0, 0, 0);
    attitude_t att = {0};

    /* 多跑几步让滤波器收敛 */
    for (int i = 0; i < 100; i++) {
        att = filter_update(&s, 0.01f);
    }

    ASSERT(fabsf(att.roll) < 3.0f, "flat roll=%.2f, expect near 0", att.roll);
    ASSERT(fabsf(att.pitch) < 3.0f, "flat pitch=%.2f, expect near 0", att.pitch);
}

static void test_madgwick_static_roll_90(void)
{
    printf("[FILTER] Madgwick static roll 90° (accel=0,-9.81,0)\n");
    filter_config_t cfg = { .type = FILTER_MADGWICK, .beta = 0.5f };
    filter_init(&cfg);

    /* 侧立: 重力在 Y 轴 -9.81 */
    imu_sample_t s = make_sample(0, -9.81f, 0, 0, 0, 0);
    attitude_t att = {0};

    /* 跑足够多步, 让四元数从 (1,0,0,0) 收敛到 (√2/2, √2/2, 0, 0) */
    for (int i = 0; i < 50000; i++) {
        att = filter_update(&s, 0.01f);
    }

    ASSERT(fabsf(fabsf(att.roll) - 90.0f) < 15.0f, "roll=%.2f, expect ~±90°", att.roll);
}

static void test_madgwick_static_pitch_45(void)
{
    printf("[FILTER] Madgwick static pitch 45°\n");
    filter_config_t cfg = { .type = FILTER_MADGWICK, .beta = 0.5f };
    filter_init(&cfg);

    /* 前倾45°: ax 和 az 各 6.94 m/s² (9.81 * sin45) */
    float g = 9.81f;
    float ip = 1.0f / sqrtf(2.0f);
    imu_sample_t s = make_sample(-g * ip, 0, g * ip, 0, 0, 0);
    attitude_t att;

    for (int i = 0; i < 50000; i++) {
        att = filter_update(&s, 0.01f);
    }

    ASSERT(fabsf(fabsf(att.pitch) - 45.0f) < 15.0f, "pitch=%.2f, expect ~±45°", att.pitch);
}

static void test_gyro_integration(void)
{
    printf("[FILTER] gyro integration (Madgwick, no accel correction)\n");
    filter_config_t cfg = { .type = FILTER_MADGWICK, .beta = 0.001f };  /* 弱修正 */
    filter_init(&cfg);

    imu_sample_t s = make_sample(0, 0, 9.81f, 30.0f, 0, 0);  /* 30°/s roll */
    attitude_t att;

    for (int i = 0; i < 100; i++) {
        att = filter_update(&s, 0.01f);
    }

    /* 100 步 × 0.01s × 30°/s = 30° roll */
    ASSERT(fabsf(att.roll - 30.0f) < 5.0f, "gyro roll=%.2f, expect ~30°", att.roll);
}

static void test_complementary_static_flat(void)
{
    printf("[FILTER] Complementary static flat\n");
    filter_config_t cfg = { .type = FILTER_COMPLEMENTARY, .alpha = 0.9f };
    filter_init(&cfg);

    imu_sample_t s = make_sample(0, 0, 9.81f, 0, 0, 0);
    attitude_t att;

    for (int i = 0; i < 50; i++) {
        att = filter_update(&s, 0.01f);
    }

    ASSERT(fabsf(att.roll) < 3.0f, "comp roll=%.2f", att.roll);
    ASSERT(fabsf(att.pitch) < 3.0f, "comp pitch=%.2f", att.pitch);
}

int main(void)
{
    printf("=== PACER Filter Unit Tests ===\n\n");

    test_filter_init_madgwick();
    test_filter_init_complementary();
    test_filter_reset();
    test_madgwick_static_flat();
    test_madgwick_static_roll_90();
    test_madgwick_static_pitch_45();
    test_gyro_integration();
    test_complementary_static_flat();

    printf("\n--- %d/%d passed ---\n", passed, total);
    return (passed == total) ? 0 : 1;
}
