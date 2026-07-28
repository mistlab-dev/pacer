/**
 * @file test_pid.c
 * @brief PID 控制器单元测试
 *
 * 编译: gcc -I../include test_pid.c ../src/ctrl/pid.c -lm -o test_pid
 */

#include <stdio.h>
#include <math.h>
#include "ctrl/pid.h"

static int total = 0, passed = 0;

#define ASSERT(cond, fmt, ...) do { \
    total++; \
    if (!(cond)) { \
        printf("  FAIL %s:%d: " fmt "\n", __FILE__, __LINE__, ##__VA_ARGS__); \
    } else { \
        passed++; \
    } \
} while(0)

static void test_init(void)
{
    printf("[PID] init\n");
    pacer_pid_t pid;

    pid_init(&pid, 1.0f, 0.1f, 0.05f, 10.0f, 50.0f);

    ASSERT(fabsf(pid.kp - 1.0f) < 1e-6f, "kp=%.2f", pid.kp);
    ASSERT(fabsf(pid.ki - 0.1f) < 1e-6f, "ki=%.2f", pid.ki);
    ASSERT(fabsf(pid.kd - 0.05f) < 1e-6f, "kd=%.2f", pid.kd);
    ASSERT(fabsf(pid.integral_limit - 10.0f) < 1e-6f, "ilimit=%.2f", pid.integral_limit);
    ASSERT(fabsf(pid.output_limit - 50.0f) < 1e-6f, "olimit=%.2f", pid.output_limit);
    ASSERT(fabsf(pid.integral) < 1e-6f, "int=%.2f", pid.integral);
    ASSERT(fabsf(pid.output) < 1e-6f, "out=%.2f", pid.output);
}

static void test_proportional(void)
{
    printf("[PID] proportional\n");
    pacer_pid_t pid;
    pid_init(&pid, 2.0f, 0.0f, 0.0f, 0.0f, 0.0f);

    float out = pid_compute(&pid, 5.0f, 0.01f);
    ASSERT(fabsf(out - 10.0f) < 1e-5f, "P-only: out=%.4f, expect 10.0", out);

    /* error=0 → output=0 */
    pid_reset(&pid);
    out = pid_compute(&pid, 0.0f, 0.01f);
    ASSERT(fabsf(out) < 1e-6f, "P-zero: out=%.4f, expect 0", out);

    /* negative error */
    pid_reset(&pid);
    out = pid_compute(&pid, -3.0f, 0.01f);
    ASSERT(fabsf(out - (-6.0f)) < 1e-5f, "P-neg: out=%.4f, expect -6.0", out);
}

static void test_integral(void)
{
    printf("[PID] integral\n");
    pacer_pid_t pid;
    pid_init(&pid, 0.0f, 0.5f, 0.0f, 10.0f, 0.0f);

    /* 恒定误差持续积分 */
    float out;
    out = pid_compute(&pid, 2.0f, 1.0f);
    ASSERT(fabsf(out - 1.0f) < 1e-5f, "I-1: out=%.4f, expect 1.0", out);

    out = pid_compute(&pid, 2.0f, 1.0f);
    ASSERT(fabsf(out - 2.0f) < 1e-5f, "I-2: out=%.4f, expect 2.0", out);

    out = pid_compute(&pid, 2.0f, 1.0f);
    ASSERT(fabsf(out - 3.0f) < 1e-5f, "I-3: out=%.4f, expect 3.0", out);
}

static void test_integral_windup(void)
{
    printf("[PID] integral windup limit\n");
    pacer_pid_t pid;
    pid_init(&pid, 0.0f, 2.0f, 0.0f, 5.0f, 0.0f);

    /* 大误差快速积满 */
    float out;
    for (int i = 0; i < 100; i++) {
        out = pid_compute(&pid, 3.0f, 1.0f);
    }
    ASSERT(fabsf(out - 10.0f) < 1e-4f, "I-windup: out=%.4f, expect 10.0 (clamped)", out);
}

static void test_derivative(void)
{
    printf("[PID] derivative\n");
    pacer_pid_t pid;
    pid_init(&pid, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f);

    /* 误差从 0 → 2 → 0，微分项应有正负 */
    float out;

    out = pid_compute(&pid, 0.0f, 0.1f);
    ASSERT(fabsf(out) < 1e-6f, "D-1: out=%.4f, expect 0", out);

    out = pid_compute(&pid, 2.0f, 0.1f);
    float expected = (2.0f - 0.0f) / 0.1f;
    ASSERT(fabsf(out - expected) < 1e-4f, "D-2: out=%.4f, expect %.4f", out, expected);

    out = pid_compute(&pid, 0.0f, 0.1f);
    expected = (0.0f - 2.0f) / 0.1f;
    ASSERT(fabsf(out - expected) < 1e-4f, "D-3: out=%.4f, expect %.4f", out, expected);
}

static void test_output_clamp(void)
{
    printf("[PID] output clamp\n");
    pacer_pid_t pid;
    pid_init(&pid, 10.0f, 0.0f, 0.0f, 0.0f, 5.0f);

    float out = pid_compute(&pid, 10.0f, 0.01f);
    ASSERT(fabsf(out - 5.0f) < 1e-5f, "clamp: out=%.4f, expect 5.0", out);

    out = pid_compute(&pid, -10.0f, 0.01f);
    ASSERT(fabsf(out - (-5.0f)) < 1e-5f, "clamp-neg: out=%.4f, expect -5.0", out);
}

static void test_reset(void)
{
    printf("[PID] reset\n");
    pacer_pid_t pid;
    pid_init(&pid, 1.0f, 1.0f, 1.0f, 10.0f, 10.0f);

    pid_compute(&pid, 5.0f, 0.1f);
    pid_compute(&pid, 5.0f, 0.1f);

    pid_reset(&pid);
    ASSERT(fabsf(pid.integral) < 1e-6f, "reset int=%.4f", pid.integral);
    ASSERT(fabsf(pid.prev_error) < 1e-6f, "reset prev=%.4f", pid.prev_error);
    ASSERT(fabsf(pid.output) < 1e-6f, "reset out=%.4f", pid.output);
}

static void test_set_gains(void)
{
    printf("[PID] set gains\n");
    pacer_pid_t pid;
    pid_init(&pid, 1.0f, 2.0f, 3.0f, 10.0f, 10.0f);

    pid_set_gains(&pid, 4.0f, 5.0f, 6.0f);
    ASSERT(fabsf(pid.kp - 4.0f) < 1e-6f, "kp=%.2f", pid.kp);
    ASSERT(fabsf(pid.ki - 5.0f) < 1e-6f, "ki=%.2f", pid.ki);
    ASSERT(fabsf(pid.kd - 6.0f) < 1e-6f, "kd=%.2f", pid.kd);
}

int main(void)
{
    printf("=== PACER PID Unit Tests ===\n\n");

    test_init();
    test_proportional();
    test_integral();
    test_integral_windup();
    test_derivative();
    test_output_clamp();
    test_reset();
    test_set_gains();

    printf("\n--- %d/%d passed ---\n", passed, total);
    return (passed == total) ? 0 : 1;
}
