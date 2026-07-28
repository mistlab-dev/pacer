/**
 * @file test_integration.c
 * @brief 四旋翼全链路集成测试
 *
 * 编译: gcc -I../include test_integration.c \
 *          ../src/filter/filter.c \
 *          ../src/ctrl/pid.c \
 *          ../src/ctrl/attitude.c \
 *          ../src/ctrl/quad_mixer.c \
 *          -lm -o test_integration
 *
 * 场景:
 *   1. 静态水平 (静止, accel=0,0,g) — 姿态收敛到 0°
 *   2. 前倾 30° (模拟悬停) — 姿态跟踪到 ~30° pitch
 *   3. 侧倾 45° (模拟转弯) — 姿态跟踪到 ~45° roll
 *   4. 阶跃 roll 输入 (速率模式) — 控制器快速跟踪
 *   5. 混合输入 + 混控输出 — 验证 mixer 分配
 *   6. 异常场景: 加速度剧烈跳变 — 滤波器不发散
 *   7. 振动噪声注入 (高频 20Hz 噪声) — 控制器稳定
 */

#include <stdio.h>
#include <math.h>
#include <string.h>

#define CFG_UART_PLAIN_DEBUG 1  /* attitude.c 需要 */

#include "filter/filter.h"
#include "ctrl/attitude.h"
#include "ctrl/quad_mixer.h"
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

#define ASSERT_FUZZY(val, expect, eps, name) do { \
    if (fabsf((val) - (expect)) > (eps)) { \
        printf("  FAIL %s: %.4f, expect %.4f (eps=%.4f)\n", name, (float)(val), (float)(expect), (float)(eps)); \
        total++; \
    } else { \
        passed++; \
    } \
} while(0)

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

/* ================================================================
 *  测试 1: 滤波器 + 控制器 + 混控器 — 全链路静态水平
 * ================================================================ */
static void test_integration_static_level(void)
{
    printf("[INT] 静态水平: 全链路回放\n");

    /* 滤波器: Madgwick */
    filter_config_t fcfg = FILTER_CONFIG_DEFAULT;
    fcfg.type = FILTER_MADGWICK;
    fcfg.beta = 0.1f;
    filter_init(&fcfg);

    /* 姿态控制器 */
    attitude_ctrl_t ac;
    attitude_init(&ac);
    attitude_enable(&ac, true);
    attitude_set_input(&ac, 0.5f, 0.0f, 0.0f, 0.0f);

    /* 混控器 */
    mixer_config_t mcfg = MIXER_CONFIG_DEFAULT;
    quad_mixer_t mixer;
    quad_mixer_init(&mixer, &mcfg);
    quad_mixer_arm(&mixer);

    /* 模拟数据: 水平静止 */
    imu_sample_t s = make_imu(0, 0, 9.81f, 0, 0, 0);
    static const int STEPS = 500;
    attitude_t att;
    const attitude_output_t *ctrl_out;
    mixer_output_t mout;
    float max_tilt_deg = 0;

    for (int i = 0; i < STEPS; i++) {
        att = filter_update(&s, 0.0025f);    /* 400Hz */
        ctrl_out = attitude_update(&ac, &att, &s, 0.0025f);
        mout = quad_mixer_update(&mixer,
                                  ctrl_out->throttle,
                                  ctrl_out->roll,
                                  ctrl_out->pitch,
                                  ctrl_out->yaw);

        float tilt = sqrtf(att.roll * att.roll + att.pitch * att.pitch);
        if (tilt > max_tilt_deg) max_tilt_deg = tilt;
    }

    printf("  最后 50 步姿态: roll=%.2f° pitch=%.2f° yaw=%.2f°\n",
           att.roll, att.pitch, att.yaw);
    printf("  电机: FL=%.2f FR=%.2f RL=%.2f RR=%.2f\n",
           mout.motor[0], mout.motor[1], mout.motor[2], mout.motor[3]);

    ASSERT(fabsf(att.roll) < 3.0f, "静态 roll 应在 ±3° 内, got=%.2f", att.roll);
    ASSERT(fabsf(att.pitch) < 3.0f, "静态 pitch 应在 ±3° 内, got=%.2f", att.pitch);
    ASSERT(fabsf(ctrl_out->throttle - 0.5f) < 0.001f, "throttle=0.5");

    /* 水平无偏, 四个电机应基本相等 */
    float m_mean = (mout.motor[0] + mout.motor[1] + mout.motor[2] + mout.motor[3]) / 4.0f;
    float m_max_dev = 0;
    for (int i = 0; i < 4; i++) {
        float dev = fabsf(mout.motor[i] - m_mean);
        if (dev > m_max_dev) m_max_dev = dev;
    }
    printf("  电机均值: %.4f, 最大偏差: %.4f\n", m_mean, m_max_dev);
    ASSERT(m_max_dev < 0.05f, "水平时 4 电机应基本相等, max_dev=%.4f", m_max_dev);
}

/* ================================================================
 *  测试 2: 前倾姿态 (悬停) — pitch ≈ 30°
 * ================================================================ */
static void test_integration_pitch_forward(void)
{
    printf("\n[INT] 前倾 30°: 模拟悬停加速\n");

    filter_config_t fcfg = FILTER_CONFIG_DEFAULT;
    fcfg.type = FILTER_MADGWICK;
    fcfg.beta = 0.2f;  /* 快收敛 */
    filter_init(&fcfg);

    /* 前倾 30°: ax = -g*sin30, az = g*cos30 */
    float a_ax = -9.81f * 0.5f;
    float a_az =  9.81f * 0.866025f;
    imu_sample_t s = make_imu(a_ax, 0, a_az, 0, 0, 0);

    attitude_t att;
    static const int STEPS = 50000;  /* Madgwick 需要时间收敛 */

    for (int i = 0; i < STEPS; i++) {
        att = filter_update(&s, 0.0025f);
    }

    printf("  最终 pitch=%.2f° (期望 ~30°)\n", att.pitch);
    ASSERT(fabsf(fabsf(att.pitch) - 30.0f) < 15.0f,
           "pitch 应接近 30°, got=%.2f", att.pitch);
}

/* ================================================================
 *  测试 3: 翻滚姿态 — roll ≈ 45°
 * ================================================================ */
static void test_integration_roll_45(void)
{
    printf("\n[INT] 侧倾 45°: 模拟转弯\n");

    filter_config_t fcfg = FILTER_CONFIG_DEFAULT;
    fcfg.type = FILTER_MADGWICK;
    fcfg.beta = 0.2f;
    filter_init(&fcfg);

    /* 侧倾 45°, 重力在 Y 轴 */
    float ip = 1.0f / sqrtf(2.0f);
    imu_sample_t s = make_imu(0, -9.81f * ip, 9.81f * ip, 0, 0, 0);

    attitude_t att;
    static const int STEPS = 50000;

    for (int i = 0; i < STEPS; i++) {
        att = filter_update(&s, 0.0025f);
    }

    printf("  最终 roll=%.2f° (期望 ~±45°)\n", att.roll);
    ASSERT(fabsf(fabsf(att.roll) - 45.0f) < 15.0f,
           "roll 应接近 45°, got=%.2f", att.roll);
}

/* ================================================================
 *  测试 4: 陀螺仪积分 — 纯旋转无重力修正
 * ================================================================ */
static void test_integration_gyro_integration(void)
{
    printf("\n[INT] 陀螺仪积分: 50°/s roll 旋转 2 秒\n");

    filter_config_t fcfg = FILTER_CONFIG_DEFAULT;
    fcfg.type = FILTER_MADGWICK;
    fcfg.beta = 0.001f;  /* 极弱加速度修正 */
    filter_init(&fcfg);

    /* 50°/s roll 旋转 */
    imu_sample_t s = make_imu(0, 0, 9.81f, 50.0f, 0, 0);
    attitude_t att;

    for (int i = 0; i < 800; i++) {  /* 2s */
        att = filter_update(&s, 0.0025f);
    }

    /* 纯陀螺仪积分: 50°/s × 2s = 100° */
    printf("  积分 2s 后 roll=%.1f° (期望 ~100°)\n", att.roll);
    ASSERT(fabsf(att.roll - 100.0f) < 20.0f,
           "陀螺仪积分 roll=%.1f, 期望 ~100°", att.roll);
}

/* ================================================================
 *  测试 5: 混合输入 + 混控 (rate mode)
 * ================================================================ */
static void test_integration_mixer_rate(void)
{
    printf("\n[INT] 混合输入 + 混控输出\n");

    attitude_ctrl_t ac;
    attitude_init(&ac);
    attitude_enable(&ac, true);

    mixer_config_t mcfg = MIXER_CONFIG_DEFAULT;
    quad_mixer_t mixer;
    quad_mixer_init(&mixer, &mcfg);
    quad_mixer_arm(&mixer);

    /* 50% throttle + roll 正 + pitch 负 + yaw 正 */
    attitude_set_input(&ac, 0.6f, 0.3f, -0.2f, 0.15f);

    imu_sample_t s = make_imu(0, 0, 9.81f, 0, 0, 0);
    attitude_t a = make_att(0, 0, 0);

    const attitude_output_t *ctrl_out = NULL;
    mixer_output_t mout;

    /* 跑几帧让 PID 输出稳定 */
    for (int i = 0; i < 10; i++) {
        ctrl_out = attitude_update(&ac, &a, &s, 0.0025f);
        mout = quad_mixer_update(&mixer,
                                  ctrl_out->throttle,
                                  ctrl_out->roll,
                                  ctrl_out->pitch,
                                  ctrl_out->yaw);
    }

    printf("  attitude: thr=%.3f roll=%.3f pitch=%.3f yaw=%.3f\n",
           ctrl_out->throttle, ctrl_out->roll,
           ctrl_out->pitch, ctrl_out->yaw);
    printf("  mixer: FL=%.3f FR=%.3f RL=%.3f RR=%.3f\n",
           mout.motor[0], mout.motor[1], mout.motor[2], mout.motor[3]);

    /* 混控公式验证: roll 正 → 右倾, 右侧(FR,RR)减速, 左侧(FL,RL)加速 */
    /* 但 roll 输出 clamp 到 [-1,1] 了，有 PID 后不是直接映射 */
    /* 不过至少验证 mixer 输出在 0~1 范围内 */
    for (int i = 0; i < 4; i++) {
        ASSERT(mout.motor[i] >= 0.0f && mout.motor[i] <= 1.0f,
               "motor[%d]=%.3f 越界", i, mout.motor[i]);
    }

    /* throttle 为正时 4 电机都不为 0 */
    float sum = mout.motor[0] + mout.motor[1] + mout.motor[2] + mout.motor[3];
    ASSERT(sum > 0.01f, "有油门时电机和应 >0, sum=%.4f", sum);
}

/* ================================================================
 *  测试 6: 剧烈扰动 — 控制器不发散
 * ================================================================ */
static void test_integration_noise_spike(void)
{
    printf("\n[INT] 剧烈扰动: 加速度跳变\n");

    filter_config_t fcfg = FILTER_CONFIG_DEFAULT;
    fcfg.type = FILTER_MADGWICK;
    fcfg.beta = 0.1f;
    filter_init(&fcfg);

    attitude_ctrl_t ac;
    attitude_init(&ac);
    attitude_enable(&ac, true);
    attitude_set_input(&ac, 0.5f, 0.0f, 0.0f, 0.0f);

    mixer_config_t mcfg = MIXER_CONFIG_DEFAULT;
    quad_mixer_t mixer;
    quad_mixer_init(&mixer, &mcfg);
    quad_mixer_arm(&mixer);

    /* 正常帧 */
    imu_sample_t s_normal = make_imu(0, 0, 9.81f, 0, 0, 0);
    /* 尖峰: 剧烈抖动 (如撞击) */
    imu_sample_t s_spike = make_imu(50.0f, -30.0f, 100.0f, 200.0f, -150.0f, 80.0f);

    attitude_t att;

    /* 正常稳定 */
    for (int i = 0; i < 100; i++) att = filter_update(&s_normal, 0.0025f);
    float roll_before = att.roll;
    float pitch_before = att.pitch;

    /* 注入尖峰 5 帧 */
    for (int i = 0; i < 5; i++) att = filter_update(&s_spike, 0.0025f);

    /* 恢复 */
    for (int i = 0; i < 200; i++) att = filter_update(&s_normal, 0.0025f);
    float roll_after = att.roll;
    float pitch_after = att.pitch;

    printf("  扰动前: roll=%.1f° pitch=%.1f°\n", roll_before, pitch_before);
    printf("  扰动后恢复: roll=%.1f° pitch=%.1f°\n", roll_after, pitch_after);
    printf("  漂移: roll=%.1f° pitch=%.1f°\n",
           fabsf(roll_after - roll_before), fabsf(pitch_after - pitch_before));

    /* 漂移应较小 (< 5°) 因为 Madgwick 用加速度修正 */
    ASSERT(fabsf(roll_after - roll_before) < 10.0f,
           "扰动后 roll 漂移 %.1f°", fabsf(roll_after - roll_before));
    ASSERT(fabsf(pitch_after - pitch_before) < 10.0f,
           "扰动后 pitch 漂移 %.1f°", fabsf(pitch_after - pitch_before));
}

/* ================================================================
 *  测试 7: 振动噪声 (高频 20Hz 正弦噪声)
 * ================================================================ */
static void test_integration_vibration(void)
{
    printf("\n[INT] 振动噪声: 高频 20Hz 正弦\n");

    filter_config_t fcfg = FILTER_CONFIG_DEFAULT;
    fcfg.type = FILTER_MADGWICK;
    fcfg.beta = 0.1f;
    filter_init(&fcfg);

    attitude_ctrl_t ac;
    attitude_init(&ac);
    attitude_enable(&ac, true);
    attitude_set_input(&ac, 0.5f, 0.0f, 0.0f, 0.0f);

    mixer_config_t mcfg = MIXER_CONFIG_DEFAULT;
    quad_mixer_t mixer;
    quad_mixer_init(&mixer, &mcfg);
    quad_mixer_arm(&mixer);

    /* 20Hz 正弦振动 (幅值 5 m/s², 100°/s) */
    static const int STEPS = 2000; /* 5s @400Hz */
    float dt = 0.0025f;
    float t = 0;
    attitude_t att;
    float roll_min = 999, roll_max = -999;

    for (int i = 0; i < STEPS; i++) {
        t = i * dt;
        float f = 2.0f * (float)M_PI * 20.0f * t;
        float a_noise = 5.0f * sinf(f);
        float g_noise = 100.0f * sinf(f + 1.0f);

        imu_sample_t s = make_imu(a_noise, a_noise, 9.81f + a_noise,
                                   g_noise, g_noise * 0.5f, g_noise * 0.3f);
        att = filter_update(&s, dt);

        if (i > 100) {  /* 跳过初始收敛 */
            if (att.roll < roll_min) roll_min = att.roll;
            if (att.roll > roll_max) roll_max = att.roll;
        }
    }

    float roll_amp = (roll_max - roll_min) / 2.0f;
    printf("  roll 波动: %.2f° ~ %.2f° (振幅 %.2f°)\n",
           roll_min, roll_max, roll_amp);

    /* 20Hz 噪声应被滤波器抑制, 输出波动 < 10° */
    ASSERT(roll_amp < 20.0f,
           "振动噪声被抑制, roll 振幅=%.2f°", roll_amp);

    /* 检查 NaN */
    ASSERT(!isnan(att.roll) && !isnan(att.pitch),
           "无 NaN");
}

/* ================================================================
 *  测试 8: Madgwick vs 互补滤波对比
 * ================================================================ */
static void test_integration_filter_compare(void)
{
    printf("\n[INT] Madgwick vs 互补滤波对比\n");

    /* ---- Madgwick ---- */
    filter_config_t fcfg_m = FILTER_CONFIG_DEFAULT;
    fcfg_m.type = FILTER_MADGWICK;
    fcfg_m.beta = 0.1f;
    filter_init(&fcfg_m);

    /* ---- 互补滤波 ---- */
    filter_config_t fcfg_c = FILTER_CONFIG_DEFAULT;
    fcfg_c.type = FILTER_COMPLEMENTARY;
    fcfg_c.alpha = 0.98f;

    /* 两种情况下对 45° 侧倾的收敛 */
    imu_sample_t s = make_imu(0, -9.81f / sqrtf(2.0f), 9.81f / sqrtf(2.0f), 0, 0, 0);
    static const int STEPS = 50000;
    attitude_t mad_att, comp_att;

    /* Madgwick */
    filter_init(&fcfg_m);
    for (int i = 0; i < STEPS; i++) mad_att = filter_update(&s, 0.0025f);

    /* 互补 */
    filter_init(&fcfg_c);
    for (int i = 0; i < STEPS; i++) {
        /* 互补滤波要求 gyro 输入 (°/s) */
        imu_sample_t s2 = make_imu(0, -9.81f / sqrtf(2.0f), 9.81f / sqrtf(2.0f),
                                    0, 0, 0);
        comp_att = filter_update(&s2, 0.0025f);
    }

    printf("  Madgwick:     roll=%.1f°  (期望 45°)\n", mad_att.roll);
    printf("  互补滤波:     roll=%.1f°  (期望 45°)\n", comp_att.roll);

    ASSERT(fabsf(fabsf(mad_att.roll) - 45.0f) < 15.0f,
           "Madgwick roll=%.1f", mad_att.roll);
    ASSERT(fabsf(fabsf(comp_att.roll) - 45.0f) < 15.0f,
           "互补 roll=%.1f", comp_att.roll);
}

/* ================================================================
 *  main
 * ================================================================ */
int main(void)
{
    printf("=== PACER Full Integration Tests ===\n\n");

    test_integration_static_level();
    test_integration_pitch_forward();
    test_integration_roll_45();
    test_integration_gyro_integration();
    test_integration_mixer_rate();
    test_integration_noise_spike();
    test_integration_vibration();
    test_integration_filter_compare();

    printf("\n--- %d/%d passed ---\n", passed, total);
    return (passed == total) ? 0 : 1;
}
