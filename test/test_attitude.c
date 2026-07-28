/**
 * @file test_attitude.c
 * @brief 姿态控制器单元测试（rate mode + angle mode）
 *
 * 编译: gcc -I../include test_attitude.c \
 *          ../src/ctrl/attitude.c ../src/ctrl/pid.c \
 *          -lm -o test_attitude
 *
 * 覆盖:
 *   - 初始状态
 *   - Rate mode: 输入遥控 → 输出对应校正量
 *   - Angle mode: 角度环跟踪目标角度
 *   - 使能/禁用 输出归零
 *   - 模式切换 PID 重置
 *   - PID 参数动态修改
 */

#include <stdio.h>
#include <math.h>
#include <string.h>

/* 模拟 app/config.h 定义，不然 attitude.c 会引用不存在的宏 */
#define CFG_UART_PLAIN_DEBUG 1

#include "ctrl/attitude.h"
#include "ctrl/pid.h"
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

/* ---------- 辅助 ---------- */

static imu_sample_t make_imu(float ax, float ay, float az,
                              float gx, float gy, float gz)
{
    imu_sample_t s;
    memset(&s, 0, sizeof(s));
    s.accel.x = ax; s.accel.y = ay; s.accel.z = az;
    s.gyro.x  = gx; s.gyro.y  = gy; s.gyro.z  = gz;
    return s;
}

static attitude_t make_att(float r, float p, float y)
{
    attitude_t a;
    a.roll = r; a.pitch = p; a.yaw = y;
    return a;
}

/* ================ 测试 ================ */

static void test_attitude_init(void)
{
    printf("[ATT] init\n");
    attitude_ctrl_t ac;
    attitude_init(&ac);

    ASSERT(ac.mode == ATT_MODE_RATE, "默认 mode=RATE");
    ASSERT(ac.enabled == false, "默认 disabled");
    ASSERT(fabsf(ac.output.throttle) < 1e-6f, "初始 throttle=0");
    ASSERT(fabsf(ac.output.roll) < 1e-6f, "初始 roll=0");
}

static void test_attitude_disabled_returns_zero(void)
{
    printf("[ATT] disabled returns zero\n");
    attitude_ctrl_t ac;
    attitude_init(&ac);
    /* 故意设一些 target，但 disabled 应该输出全是 0 */
    attitude_set_input(&ac, 0.7f, 0.5f, 0.3f, -0.2f);

    imu_sample_t s = make_imu(0, 0, 9.81f, 0, 0, 0);
    attitude_t a = make_att(0, 0, 0);

    const attitude_output_t *out = attitude_update(&ac, &a, &s, 0.0025f);

    ASSERT(fabsf(out->throttle) < 1e-6f, "disabled 时 throttle=0");
    ASSERT(fabsf(out->roll) < 1e-6f, "disabled 时 roll=0");
    ASSERT(fabsf(out->pitch) < 1e-6f, "disabled 时 pitch=0");
    ASSERT(fabsf(out->yaw) < 1e-6f, "disabled 时 yaw=0");
}

static void test_attitude_enable(void)
{
    printf("[ATT] enable/disable\n");
    attitude_ctrl_t ac;
    attitude_init(&ac);

    attitude_enable(&ac, true);
    ASSERT(ac.enabled == true, "enable 后 enabled=true");

    /* enable 后输入输出应正常 */
    attitude_set_input(&ac, 0.5f, 0.0f, 0.0f, 0.0f);
    imu_sample_t s = make_imu(0, 0, 9.81f, 0, 0, 0);
    attitude_t a = make_att(0, 0, 0);
    const attitude_output_t *out = attitude_update(&ac, &a, &s, 0.0025f);
    ASSERT(fabsf(out->throttle - 0.5f) < 0.001f, "throttle=0.5, got=%.4f", out->throttle);

    attitude_enable(&ac, false);
    ASSERT(ac.enabled == false, "disable 后 enabled=false");
    /* disable 后输出归零 */
    out = attitude_update(&ac, &a, &s, 0.0025f);
    ASSERT(fabsf(out->throttle) < 1e-6f, "disable 后 throttle=0");
}

static void test_attitude_rate_mode(void)
{
    printf("[ATT] rate mode: 遥控输入 → 角速度误差 → PID 输出\n");
    attitude_ctrl_t ac;
    attitude_init(&ac);
    attitude_enable(&ac, true);

    /* 遥控杆: 50% roll, -30% pitch, 20% yaw */
    attitude_set_input(&ac, 0.6f, 0.5f, -0.3f, 0.2f);

    /* IMU 静止: 角速度全 0 */
    imu_sample_t s = make_imu(0, 0, 9.81f, 0, 0, 0);
    attitude_t a = make_att(0, 0, 0);

    const attitude_output_t *out = attitude_update(&ac, &a, &s, 0.0025f);

    /* 有误差 = 有输出 */
    ASSERT(fabsf(out->throttle - 0.6f) < 0.001f, "throttle=0.6, got=%.4f", out->throttle);

    /* 由于 PID 有比例系数，roll 误差=0.5*360=180°/s，乘以 Kp=0.4 → 72% 
     * 但受输出限幅 ±1.0 限制，具体看 clamp */
    /* 实际上 attitude_set_input 会把 0.5*CFG_QUAD_MAX_ROLL_RATE=180 作为 target_roll_rate */
    /* 所以 roll_error = target_roll_rate - gyro_x = 180 - 0 = 180 */
    /* pid_compute: P = 180 * 0.4 = 72, 被 clamp 到 [-1,1] */
    ASSERT(fabsf(out->roll) >= 0.7f, "roll 输出应接近 1.0, got=%.4f", out->roll);
    ASSERT(fabsf(out->pitch) >= 0.7f, "pitch 输出应接近 1.0, got=%.4f", out->pitch);
    ASSERT(fabsf(out->yaw) >= 0.3f, "yaw 输出正常, got=%.4f", out->yaw);
}

static void test_attitude_rate_mode_zero_error(void)
{
    printf("[ATT] rate mode: 无误差时输出接近 0\n");
    attitude_ctrl_t ac;
    attitude_init(&ac);
    attitude_enable(&ac, true);

    /* 遥控输入 0 */
    attitude_set_input(&ac, 0.5f, 0.0f, 0.0f, 0.0f);

    /* IMU 静止 */
    imu_sample_t s = make_imu(0, 0, 9.81f, 0, 0, 0);
    attitude_t a = make_att(0, 0, 0);

    const attitude_output_t *out = attitude_update(&ac, &a, &s, 0.0025f);

    ASSERT(fabsf(out->throttle - 0.5f) < 0.001f, "throttle=0.5");
    /* 无误差时比例项为 0，但积分项可能稍有积累，多跑几步 */
    float max_ctl = fmaxf(fabsf(out->roll), fmaxf(fabsf(out->pitch), fabsf(out->yaw)));
    ASSERT(max_ctl < 0.01f, "无误差时校正量应接近 0, max=%.4f", max_ctl);
}

static void test_attitude_hold_static(void)
{
    printf("[ATT] rate mode: 保持静止时输出稳定\n");
    attitude_ctrl_t ac;
    attitude_init(&ac);
    attitude_enable(&ac, true);

    attitude_set_input(&ac, 0.5f, 0.0f, 0.0f, 0.0f);
    imu_sample_t s = make_imu(0, 0, 9.81f, 0.1f, -0.2f, 0.3f); /* 微小扰动 */

    attitude_t a = make_att(0, 0, 0);
    float prev_roll_out = 0;
    int stable_steps = 0;

    for (int i = 0; i < 400; i++) {
        const attitude_output_t *out = attitude_update(&ac, &a, &s, 0.0025f);

        float delta = fabsf(out->roll - prev_roll_out);
        if (delta < 0.001f) stable_steps++;
        else stable_steps = 0;
        prev_roll_out = out->roll;

        if (stable_steps > 50) break;
    }

    ASSERT(stable_steps > 50, "连续噪声下 PID 应快速收敛 (稳定步数=%d)", stable_steps);
}

static void test_attitude_mode_switch_resets_pid(void)
{
    printf("[ATT] mode switch resets PID\n");
    attitude_ctrl_t ac;
    attitude_init(&ac);
    attitude_enable(&ac, true);

    /* 在 rate mode 下积累积分 */
    attitude_set_input(&ac, 0.5f, 0.3f, 0.0f, 0.0f);
    imu_sample_t s = make_imu(0, 0, 9.81f, 0, 0, 0);
    attitude_t a = make_att(0, 0, 0);
    for (int i = 0; i < 100; i++) {
        attitude_update(&ac, &a, &s, 0.0025f);
    }

    /* 切换到 angle mode → PID 应 reset */
    attitude_set_mode(&ac, ATT_MODE_ANGLE);
    ASSERT(ac.mode == ATT_MODE_ANGLE, "mode=ANGLE");

    /* 切回后积分应清零 */
    attitude_set_input(&ac, 0.5f, 0.0f, 0.0f, 0.0f);
    const attitude_output_t *out = attitude_update(&ac, &a, &s, 0.0025f);
    ASSERT(fabsf(out->roll) < 0.01f, "reset 后无误差时 roll=0, got=%.4f", out->roll);

    /* 再切回 rate mode */
    attitude_set_mode(&ac, ATT_MODE_RATE);
    ASSERT(ac.mode == ATT_MODE_RATE, "mode=RATE");
}

static void test_attitude_rate_gains(void)
{
    printf("[ATT] set_rate_gains\n");
    attitude_ctrl_t ac;
    attitude_init(&ac);
    attitude_enable(&ac, true);

    /* 改为很弱的增益 */
    attitude_set_rate_gains(&ac, 0.01f, 0.0f, 0.0f,   /* roll */
                                     0.01f, 0.0f, 0.0f,   /* pitch */
                                     0.01f, 0.0f, 0.0f);  /* yaw */

    attitude_set_input(&ac, 0.5f, 1.0f, 0.0f, 0.0f);
    imu_sample_t s = make_imu(0, 0, 9.81f, 0, 0, 0);
    attitude_t a = make_att(0, 0, 0);

    /* Kp=0.01, error=360°/s, P=3.6, clamp 到 [-1,1] */
    /* 实际上 target_roll_rate = 1.0*360 = 360, error = 360-0 = 360 */
    /* P = 360 * 0.01 = 3.6, clamp 到 1.0 */
    /* 但 Kp 很小，所以还是有输出的 */

    /* 积分项和微分项都为 0，只有比例 */
    const attitude_output_t *out = attitude_update(&ac, &a, &s, 0.0025f);
    /* P = 360*0.01 = 3.6 → clamped to 1.0 */
    ASSERT(fabsf(out->roll - 1.0f) < 0.1f,
           "roll out=%.4f (Kp=0.01, 大误差应饱和)", out->roll);
}

static void test_attitude_yaw_hold(void)
{
    printf("[ATT] rate mode: yaw 保持\n");
    attitude_ctrl_t ac;
    attitude_init(&ac);
    attitude_enable(&ac, true);

    /* 无 yaw 输入 */
    attitude_set_input(&ac, 0.5f, 0.0f, 0.0f, 0.0f);
    imu_sample_t s = make_imu(0, 0, 9.81f, 0, 0, 5.0f); /* 外界干扰 5°/s yaw */
    attitude_t a = make_att(0, 0, 0);

    const attitude_output_t *out = attitude_update(&ac, &a, &s, 0.0025f);

    /* error = 0 - 5 = -5, P = -5*0.3 = -1.5 → clamp 到 -1 */
    /* 应有 yaw 输出抵消干扰 */
    ASSERT(fabsf(out->yaw) > 0.1f, "应产生 yaw 校正抵消干扰, got=%.4f", out->yaw);
}

/* ================ Angle Mode ================ */

static void test_angle_mode_initial(void)
{
    printf("[ATT] angle mode init\n");
    attitude_ctrl_t ac;
    attitude_init(&ac);
    attitude_enable(&ac, true);
    attitude_set_mode(&ac, ATT_MODE_ANGLE);
    ASSERT(ac.mode == ATT_MODE_ANGLE, "mode=ANGLE");
}

static void test_angle_mode_static(void)
{
    printf("[ATT] angle mode: 静止时角度环跟踪\n");
    attitude_ctrl_t ac;
    attitude_init(&ac);
    attitude_enable(&ac, true);
    attitude_set_mode(&ac, ATT_MODE_ANGLE);

    /* 遥控杆给 30% roll → 目标角度 9° (MAX_ANGLE=30) */
    attitude_set_input(&ac, 0.5f, 0.3f, 0.0f, 0.0f);

    /* 当前姿态 roll=0, IMU 静止 */
    imu_sample_t s = make_imu(0, 0, 9.81f, 0, 0, 0);
    attitude_t a = make_att(0, 0, 0);

    /* 角度环: error = 9 - 0 = 9°, P = 9*4 = 36°/s → 内环 target
     * 内环: error = 36 - 0 = 36, P = 36*0.4 = 14.4 → clamp 到 1.0 */
    /* 我预期饱和输出 */
    /* 但多跑几步看趋势 */
    float prev_roll = 0;
    for (int i = 0; i < 100; i++) {
        const attitude_output_t *out = attitude_update(&ac, &a, &s, 0.0025f);
        prev_roll = out->roll;
        (void)prev_roll;
    }

    /* 检查 debug 信息 */
    const attitude_debug_t *dbg = attitude_get_debug(&ac);
    ASSERT(fabsf(dbg->roll_target - 9.0f) < 0.1f, "roll_target=9, got=%.2f", dbg->roll_target);
    (void)dbg;
}

/* ================ main ================ */

int main(void)
{
    printf("=== PACER Attitude Controller Tests ===\n\n");

    test_attitude_init();
    test_attitude_disabled_returns_zero();
    test_attitude_enable();
    test_attitude_rate_mode();
    test_attitude_rate_mode_zero_error();
    test_attitude_hold_static();
    test_attitude_mode_switch_resets_pid();
    test_attitude_rate_gains();
    test_attitude_yaw_hold();

    printf("\n--- Angle Mode ---\n\n");

    test_angle_mode_initial();
    test_angle_mode_static();

    printf("\n--- %d/%d passed ---\n", passed, total);
    return (passed == total) ? 0 : 1;
}
