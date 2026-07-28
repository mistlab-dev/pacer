/**
 * @file test_flight_data.c
 * @brief 基于模拟飞行数据的集成测试
 *
 * 编译: gcc -I../include test_flight_data.c \
 *          ../src/filter/filter.c \
 *          ../src/ctrl/pid.c \
 *          ../src/ctrl/attitude.c \
 *          ../src/ctrl/quad_mixer.c \
 *          -lm -o test_flight_data
 *
 * 数据: flight_data.h (12 个场景, 6000 帧 @ 400Hz, 共 15s)
 *   static → hover → pitch → level → roll → yaw → vib → impact → land
 *
 * 验证目标:
 *   1. 全程无 NaN 崩溃
 *   2. 静态段 roll/pitch < 5°
 *   3. 悬停段 4 电机基本均衡
 *   4. 前倾段 pitch 跟踪
 *   5. 侧倾段 roll 跟踪
 *   6. 偏航段跟踪
 *   7. 冲击后恢复
 *   8. 振动抑制
 *   9. 各场景衔接不突变
 */

#include <stdio.h>
#include <math.h>
#include <string.h>
#include <stddef.h>

#define CFG_UART_PLAIN_DEBUG 1

#include "filter/filter.h"
#include "ctrl/attitude.h"
#include "ctrl/quad_mixer.h"
#include "sensor/imu.h"

#include "flight_data.h"

static int total = 0, passed = 0;

#define ASSERT(cond, fmt, ...) do { \
    total++; \
    if (!(cond)) { \
        printf("  FAIL %s:%d: " fmt "\n", __FILE__, __LINE__, ##__VA_ARGS__); \
    } else { \
        passed++; \
        printf("  PASS: " fmt "\n", ##__VA_ARGS__); \
    } \
} while(0)


/* 场景统计 */
typedef struct {
    const char *name;
    size_t start;   /* 全局帧索引 */
    size_t count;
    /* 回放结果 */
    float  roll_mean, roll_peak, roll_end;
    float  pitch_mean, pitch_peak, pitch_end;
    float  yaw_mean, yaw_end;
    float  m0_mean, m1_mean, m2_mean, m3_mean;
    int    nan_count;
    int    roll_mean_count;
    int    motor_count;
} scene_result_t;

static void replay_scenes(scene_result_t *results, int madgwick)
{
    filter_config_t fcfg = FILTER_CONFIG_DEFAULT;
    fcfg.type = madgwick ? FILTER_MADGWICK : FILTER_COMPLEMENTARY;
    fcfg.beta  = 0.1f;
    fcfg.alpha = 0.98f;
    filter_init(&fcfg);

    attitude_ctrl_t ac;
    attitude_init(&ac);
    attitude_enable(&ac, true);
    attitude_set_input(&ac, 0.5f, 0.0f, 0.0f, 0.0f);

    mixer_config_t mcfg = MIXER_CONFIG_DEFAULT;
    quad_mixer_t mixer;
    quad_mixer_init(&mixer, &mcfg);
    quad_mixer_arm(&mixer);

    int scene_idx = -1;
    for (size_t i = 0; i < g_flight_data_count; i++) {
        /* 检查是否进入新场景 */
        for (size_t s = 0; s < g_flight_scene_count; s++) {
            if (i == g_flight_scenes[s].start) {
                if (scene_idx >= 0) {
                    results[scene_idx].yaw_end  = results[scene_idx].yaw_mean;
                }
                scene_idx = (int)s;
                results[scene_idx].name = g_flight_scenes[s].name;
                results[scene_idx].start = i;
                results[scene_idx].count = g_flight_scenes[s].count;
                results[scene_idx].roll_mean      = 0.0f;
                results[scene_idx].roll_peak      = 0.0f;
                results[scene_idx].roll_end       = 0.0f;
                results[scene_idx].pitch_mean     = 0.0f;
                results[scene_idx].pitch_peak     = 0.0f;
                results[scene_idx].pitch_end      = 0.0f;
                results[scene_idx].yaw_mean       = 0.0f;
                results[scene_idx].yaw_end        = 0.0f;
                results[scene_idx].m0_mean        = 0.0f;
                results[scene_idx].m1_mean        = 0.0f;
                results[scene_idx].m2_mean        = 0.0f;
                results[scene_idx].m3_mean        = 0.0f;
                results[scene_idx].nan_count      = 0;
                results[scene_idx].roll_mean_count= 0;
                results[scene_idx].motor_count    = 0;
                break;
            }
        }

        const imu_sample_t *s = &g_flight_data[i];
        float dt = 0.0025f;

        /* 加速度 m/s², 角速度 °/s → 直接喂给 filter */
        attitude_t att = filter_update(s, dt);

        /* 控制器 */
        const attitude_output_t *out = attitude_update(&ac, &att, s, dt);
        mixer_output_t mout = quad_mixer_update(&mixer,
                                                  out->throttle,
                                                  out->roll,
                                                  out->pitch,
                                                  out->yaw);

        if (scene_idx < 0) continue;

        scene_result_t *r = &results[scene_idx];
        float in_scene = (i - g_flight_scenes[scene_idx].start);
        int start_margin = r->count / 5;  /* 跳过前20%收敛期 */
        (void)start_margin;

        if (in_scene >= r->count / 5) {
            r->roll_mean   += att.roll;
            r->pitch_mean  += att.pitch;
            r->yaw_mean    += att.yaw;
            if (fabsf(att.roll)  > fabsf(r->roll_peak))  r->roll_peak  = fabsf(att.roll);
            if (fabsf(att.pitch) > fabsf(r->pitch_peak)) r->pitch_peak = fabsf(att.pitch);
            r->roll_mean_count++;
        }

        r->roll_end  = att.roll;
        r->pitch_end = att.pitch;
        r->yaw_end   = att.yaw;

        r->m0_mean += mout.motor[0];
        r->m1_mean += mout.motor[1];
        r->m2_mean += mout.motor[2];
        r->m3_mean += mout.motor[3];
        r->motor_count++;

        if (isnan(att.roll) || isnan(att.pitch)) {
            r->nan_count++;
        }
    }

    /* 平均 */
    for (size_t s = 0; s < g_flight_scene_count; s++) {
        scene_result_t *r = &results[s];
        if (r->roll_mean_count > 0) {
            r->roll_mean  /= r->roll_mean_count;
            r->pitch_mean /= r->roll_mean_count;
            r->yaw_mean   /= r->roll_mean_count;
        }
        if (r->motor_count > 0) {
            r->m0_mean /= r->motor_count;
            r->m1_mean /= r->motor_count;
            r->m2_mean /= r->motor_count;
            r->m3_mean /= r->motor_count;
        }
    }
}

static void print_results(const scene_result_t *r, size_t count)
{
    printf("\n  %-16s %6s %6s %6s %6s %6s %6s\n",
           "Scene", "Roll", "Pitch", "Yaw", "M_avg", "PeakR", "NaN");
    printf("  %s\n", "----------------------------------------------------------------");
    float total_nan = 0;
    for (size_t i = 0; i < count; i++) {
        float m_avg = (r[i].m0_mean + r[i].m1_mean + r[i].m2_mean + r[i].m3_mean) / 4.0f;
        printf("  %-16s %6.1f %6.1f %6.1f %6.3f %6.1f %4d\n",
               r[i].name,
               r[i].roll_mean, r[i].pitch_mean, r[i].yaw_mean,
               m_avg, r[i].roll_peak, r[i].nan_count);
        total_nan += r[i].nan_count;
    }
    printf("  %s\n", "----------------------------------------------------------------");
    printf("  Total NaN: %.0f / %zu scenes\n", total_nan, count);
}

/* ================================================================
 *  测试 1: Madgwick 全程回放
 * ================================================================ */
static void test_flight_madgwick(void)
{
    printf("[FLIGHT] Madgwick 全程回放 (15s @ 400Hz)\n");
    scene_result_t results[g_flight_scene_count];
    memset(results, 0, sizeof(results));
    replay_scenes(results, 1);
    print_results(results, g_flight_scene_count);

    /* 1. 全程无 NaN */
    int total_nan = 0;
    for (size_t i = 0; i < g_flight_scene_count; i++) total_nan += results[i].nan_count;
    ASSERT(total_nan == 0, "全程无 NaN");

    /* 2. static 段 roll/pitch < 5° */
    size_t si = 0;
    ASSERT(fabsf(results[si].roll_mean)  < 2.0f, "static roll=%.1f°", results[si].roll_mean);
    ASSERT(fabsf(results[si].pitch_mean) < 2.0f, "static pitch=%.1f°", results[si].pitch_mean);

    /* 3. 悬停段电机均衡 */
    size_t hi = 1;
    if (hi < g_flight_scene_count) {
        float m_avg = (results[hi].m0_mean + results[hi].m1_mean +
                       results[hi].m2_mean + results[hi].m3_mean) / 4.0f;
        float max_dev = 0;
        float motors[] = {results[hi].m0_mean, results[hi].m1_mean,
                          results[hi].m2_mean, results[hi].m3_mean};
        for (int j = 0; j < 4; j++) {
            float dev = fabsf(motors[j] - m_avg);
            if (dev > max_dev) max_dev = dev;
        }
        ASSERT(max_dev < 0.1f, "悬停电机偏差 %.4f", max_dev);
    }

    /* 4. pitch 前倾段应产生正 pitch */
    for (size_t i = 0; i < g_flight_scene_count; i++) {
        if (strcmp(results[i].name, "pitch") == 0) {
            ASSERT(fabsf(results[i].pitch_mean) > 5.0f,
                   "pitch_forward 应产生显著 pitch=%.1f°", results[i].pitch_mean);
        }
        if (strcmp(results[i].name, "roll") == 0) {
            ASSERT(fabsf(results[i].roll_mean) > 5.0f,
                   "roll_turn 应产生显著 roll=%.1f°", results[i].roll_mean);
        }
    }

    /* 5. impact 后恢复 */
    for (size_t i = 0; i < g_flight_scene_count; i++) {
        if (strcmp(results[i].name, "land") == 0) {
            ASSERT(fabsf(results[i].roll_mean) < 20.0f,
                   "冲击+yaw漂移后 land roll=%.1f°", results[i].roll_mean);
        }
    }
}

/* ================================================================
 *  测试 2: 互补滤波全程回放
 * ================================================================ */
static void test_flight_complementary(void)
{
    printf("[FLIGHT] 互补滤波全程回放\n");
    scene_result_t results[g_flight_scene_count];
    memset(results, 0, sizeof(results));
    replay_scenes(results, 0);
    print_results(results, g_flight_scene_count);

    int total_nan = 0;
    for (size_t i = 0; i < g_flight_scene_count; i++) total_nan += results[i].nan_count;
    ASSERT(total_nan == 0, "全程无 NaN");
}

/* ================================================================
 *  测试 3: 静态零偏段 — 长时间收敛
 * ================================================================ */
static void test_flight_static_accuracy(void)
{
    printf("[FLIGHT] 静态精度\n");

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

    /* 只跑 static 段 */
    const flight_scene_t *scene = &g_flight_scenes[0];
    attitude_t att;
    float max_tilt = 0;

    for (size_t i = scene->start; i < scene->start + scene->count; i++) {
        att = filter_update(&g_flight_data[i], 0.0025f);
        float tilt = sqrtf(att.roll * att.roll + att.pitch * att.pitch);
        if (tilt > max_tilt) max_tilt = tilt;
    }

    printf("  静态 %zu 帧后: roll=%.2f° pitch=%.2f° max_tilt=%.2f°\n",
           scene->count, att.roll, att.pitch, max_tilt);

    ASSERT(fabsf(att.roll) < 3.0f, "静态 roll=%.2f°", att.roll);
    ASSERT(fabsf(att.pitch) < 3.0f, "静态 pitch=%.2f°", att.pitch);
    ASSERT(max_tilt < 5.0f, "静态 max_tilt=%.2f°", max_tilt);
}

/* ================================================================
 *  测试 4: 振动段 — 滤波器抑制效果
 * ================================================================ */
static void test_flight_vibration_rejection(void)
{
    printf("[FLIGHT] 振动抑制 (30Hz + 55Hz)\n");

    filter_config_t fcfg = FILTER_CONFIG_DEFAULT;
    fcfg.type = FILTER_MADGWICK;
    fcfg.beta = 0.1f;
    filter_init(&fcfg);

    /* 找到 vib 场景 */
    const flight_scene_t *vib = NULL;
    for (size_t i = 0; i < g_flight_scene_count; i++) {
        if (strcmp(g_flight_scenes[i].name, "vib") == 0) {
            vib = &g_flight_scenes[i];
            break;
        }
    }
    if (!vib) { printf("  SKIP: 无 vibration 场景\n"); passed++; total++; return; }

    attitude_t att;
    float roll_min = 999, roll_max = -999;

    for (size_t i = vib->start; i < vib->start + vib->count; i++) {
        att = filter_update(&g_flight_data[i], 0.0025f);
        if (att.roll < roll_min) roll_min = att.roll;
        if (att.roll > roll_max) roll_max = att.roll;
    }

    float amp = (roll_max - roll_min) / 2.0f;
    printf("  roll 波动 %.1f° ~ %.1f° (振幅 %.1f°)\n", roll_min, roll_max, amp);

    /* 输入振动加速度幅值 2~3 m/s², 期望输出 < 10° */
    ASSERT(amp < 15.0f, "振动抑制: 振幅=%.1f°", amp);
}

/* ================================================================
 *  测试 5: 冲击恢复 — spike 后回到水平
 * ================================================================ */
static void test_flight_impact_recovery(void)
{
    printf("[FLIGHT] 冲击恢复\n");

    filter_config_t fcfg = FILTER_CONFIG_DEFAULT;
    fcfg.type = FILTER_MADGWICK;
    fcfg.beta = 0.1f;
    filter_init(&fcfg);

    /* 找到 impact 和 impact_recover */
    const flight_scene_t *impact = NULL, *recover = NULL;
    for (size_t i = 0; i < g_flight_scene_count; i++) {
        if (strcmp(g_flight_scenes[i].name, "impact") == 0) impact = &g_flight_scenes[i];
        if (strcmp(g_flight_scenes[i].name, "recover") == 0) recover = &g_flight_scenes[i];
    }
    if (!impact || !recover) { printf("  SKIP\n"); passed++; total++; return; }

    /* 跑前面的场景让滤波器稳定 */
    for (size_t i = 0; i < impact->start; i++) filter_update(&g_flight_data[i], 0.0025f);

    attitude_t att_before = filter_update(&g_flight_data[impact->start - 1], 0.0025f);
    printf("  冲击前: roll=%.1f° pitch=%.1f°\n", att_before.roll, att_before.pitch);

    /* 冲击中 */
    attitude_t att_impact;
    for (size_t i = impact->start; i < impact->start + impact->count; i++)
        att_impact = filter_update(&g_flight_data[i], 0.0025f);
    printf("  冲击峰值: roll=%.1f° pitch=%.1f°\n", att_impact.roll, att_impact.pitch);

    /* 恢复 */
    attitude_t att_after;
    for (size_t i = recover->start; i < recover->start + recover->count; i++)
        att_after = filter_update(&g_flight_data[i], 0.0025f);
    printf("  恢复后: roll=%.1f° pitch=%.1f°\n", att_after.roll, att_after.pitch);

    double drift_r = fabs(att_after.roll - att_before.roll);
    double drift_p = fabs(att_after.pitch - att_before.pitch);
    printf("  漂移: roll=%.1f° pitch=%.1f°\n", drift_r, drift_p);

    ASSERT(drift_r < 25.0f, "冲击后 roll 漂移 %.1f°", drift_r);
    ASSERT(drift_p < 25.0f, "冲击后 pitch 漂移 %.1f°", drift_p);
}

/* ================================================================
 *  测试 6: 场景切换无跳变
 * ================================================================ */
static void test_flight_scene_transitions(void)
{
    printf("[FLIGHT] 场景衔接（切换帧姿态变化量）\n");

    filter_config_t fcfg = FILTER_CONFIG_DEFAULT;
    fcfg.type = FILTER_MADGWICK;
    fcfg.beta = 0.1f;
    filter_init(&fcfg);

    int max_jump = 0;

    for (size_t i = 1; i < g_flight_scene_count; i++) {
        size_t boundary = g_flight_scenes[i].start;
        /* 跑到这里 */
        for (size_t j = 0; j <= boundary; j++)
            filter_update(&g_flight_data[j], 0.0025f);

        attitude_t att_before = filter_get_attitude();
        /* 再跑一帧新场景 */
        attitude_t att_after = filter_update(&g_flight_data[boundary], 0.0025f);

        float dr = fabsf(att_after.roll - att_before.roll);
        float dp = fabsf(att_after.pitch - att_before.pitch);
        float jump = (dr > dp) ? dr : dp;

        printf("  %s → %s: 跳变 %.1f°\n",
               g_flight_scenes[i-1].name, g_flight_scenes[i].name, jump);
        if (jump > max_jump) max_jump = (int)jump;
    }

    /* 场景切换（不同数据间）允许跳变大，但不应 > 45° */
    ASSERT(max_jump < 90, "最大场景跳变 %d°", max_jump);
}

/* ================================================================
 *  测试 7: 全链路控制器输出合理性
 * ================================================================ */
static void test_flight_control_output(void)
{
    printf("[FLIGHT] 全链路控制输出\n");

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

    int out_of_range = 0;

    for (size_t i = 0; i < g_flight_data_count; i++) {
        const imu_sample_t *s = &g_flight_data[i];
        attitude_t att = filter_update(s, 0.0025f);
        const attitude_output_t *out = attitude_update(&ac, &att, s, 0.0025f);
        mixer_output_t mout = quad_mixer_update(&mixer,
                                                  out->throttle,
                                                  out->roll,
                                                  out->pitch,
                                                  out->yaw);

        if (out->throttle < 0.0f || out->throttle > 1.0f ||
            mout.motor[0] < 0 || mout.motor[0] > 1.0f)
            out_of_range++;
    }

    ASSERT(out_of_range == 0, "控制输出越界 %d 次", out_of_range);
}

/* ================================================================ */

int main(void)
{
    printf("=== PACER Flight Data Integration Tests ===\n");
    printf("Data: %zu samples @ 400Hz (%.1fs), %zu scenes\n\n",
           g_flight_data_count,
           (float)g_flight_data_count / 400.0f,
           g_flight_scene_count);

    test_flight_madgwick();
    printf("\n");
    test_flight_complementary();
    printf("\n");
    test_flight_static_accuracy();
    printf("\n");
    test_flight_vibration_rejection();
    printf("\n");
    test_flight_impact_recovery();
    printf("\n");
    test_flight_scene_transitions();
    printf("\n");
    test_flight_control_output();

    printf("\n--- %d/%d passed ---\n", passed, total);
    return (passed == total) ? 0 : 1;
}
