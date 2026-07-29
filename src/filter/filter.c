/**
 * @file filter.c
 * @brief 姿态滤波器 — 接口层
 *
 * 根据 config 选择 Madgwick 或互补滤波。
 */

#include "filter/filter.h"
#include "app/config.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

#define DEG2RAD(x)  ((x) * (float)M_PI / 180.0f)
#define RAD2DEG(x)  ((x) * 180.0f / (float)M_PI)

/* ================ 内部状态 ================ */

static struct {
    filter_config_t cfg;
    attitude_t      att;

    /* Madgwick 四元数 q = {w, x, y, z} */
    float q[4];

    /* 互补滤波上一帧角度 */
    float comp_roll;
    float comp_pitch;
    float comp_yaw;
} g;

/* ================ Madgwick (含磁力计) ================ */

/**
 * Madgwick 梯度下降姿态估计 (完整版: 加速度 + 磁力计)
 *
 * 参考: Sebastian Madgwick, "An efficient orientation filter
 *       for inertial and inertial/magnetic sensor arrays", 2010
 *
 * 核心思想:
 *   陀螺仪积分提供高频姿态 (短期准, 长期漂)
 *   加速度计修正 roll/pitch 漂移 (水平参考)
 *   磁力计修正 yaw 漂移 (地磁北参考)
 *
 * beta 控制修正强度: 越大越信任参考传感器, 越小越信任陀螺仪
 */
static attitude_t madgwick_update(const imu_sample_t *s, float dt)
{
    float *q = g.q;
    float w = q[0], x = q[1], y = q[2], z = q[3];

    float gx = DEG2RAD(s->gyro.x);
    float gy = DEG2RAD(s->gyro.y);
    float gz = DEG2RAD(s->gyro.z);

    float ax = s->accel.x, ay = s->accel.y, az = s->accel.z;
    float mx = s->mag.x,   my = s->mag.y,   mz = s->mag.z;

    /* 有磁力计数据才做磁融合 */
    bool have_mag = (fabsf(mx) > 0.001f || fabsf(my) > 0.001f || fabsf(mz) > 0.001f);

    /* ==================== 加速度归一化 ==================== */
    float a_norm = sqrtf(ax * ax + ay * ay + az * az);
    if (a_norm < 0.001f) return g.att;
    float inv_a = 1.0f / a_norm;
    ax *= inv_a; ay *= inv_a; az *= inv_a;

    /* ==================== 磁力归一化 ==================== */
    float mx_norm = mx, my_norm = my, mz_norm = mz;
    if (have_mag) {
        float m_norm = sqrtf(mx * mx + my * my + mz * mz);
        if (m_norm > 0.001f) {
            float inv_m = 1.0f / m_norm;
            mx_norm *= inv_m; my_norm *= inv_m; mz_norm *= inv_m;
        } else {
            have_mag = false;
        }
    }

    /* ==================== 从四元数推算参考方向 ==================== */

    /* 重力方向在体坐标系的估计 (四元数旋转 (0,0,1) → 体坐标) */
    float g_bx = 2.0f * (x * z - w * y);
    float g_by = 2.0f * (w * x + y * z);
    float g_bz = w * w - x * x - y * y + z * z;

    /* 地磁场方向在体坐标系的估计:
     *   1. 将地磁从体坐标系旋转到世界坐标系 → h
     *   2. 在世界坐标系中忽略水平 x/y 分量, 只取北向分量 b
     *      (假设地磁场只有北和垂直分量, 无东西分量)
     *   3. 将 b 旋转回体坐标系 → 估计磁方向
     */
    float hx, hy, hz, bx, bz;
    (void)hx; (void)hy; (void)hz; (void)bx; (void)bz;

    if (have_mag) {
        /* 体坐标 → 世界坐标 */
        hx = 2.0f * mx_norm * (0.5f - y * y - z * z)
           + 2.0f * my_norm * (x * y - w * z)
           + 2.0f * mz_norm * (x * z + w * y);
        hy = 2.0f * mx_norm * (x * y + w * z)
           + 2.0f * my_norm * (0.5f - x * x - z * z)
           + 2.0f * mz_norm * (y * z - w * x);
        hz = 2.0f * mx_norm * (x * z - w * y)
           + 2.0f * my_norm * (y * z + w * x)
           + 2.0f * mz_norm * (0.5f - x * x - y * y);

        /* 地磁水平分量大小, yaw 参考 */
        bx = sqrtf(hx * hx + hy * hy);
        bz = hz;

        /* 世界坐标 → 体坐标 (只用了 bx, bz) */
        float wbx = bx * (0.5f - y * y - z * z) + bz * (x * z - w * y);
        float wby = bx * (x * y - w * z)        + bz * (y * z + w * x);
        float wbz = bx * (w * y + x * z)        + bz * (0.5f - x * x - y * y);

        mx_norm = wbx; my_norm = wby; mz_norm = wbz;
    }

    /* ==================== 误差 ==================== */

    /* 加速度误差: 估计重力方向 × 实测加速度方向 (叉积) */
    float ex = ay * g_bz - az * g_by;
    float ey = az * g_bx - ax * g_bz;
    float ez = ax * g_by - ay * g_bx;

    /* 磁力计误差: 估计磁方向 × 实测磁方向 (叉积) */
    if (have_mag) {
        ex += (my_norm * g_bz - mz_norm * g_by);
        ey += (mz_norm * g_bx - mx_norm * g_bz);
        ez += (mx_norm * g_by - my_norm * g_bx);
    }

    /* 误差归一化 (单位化) */
    float e_norm = sqrtf(ex * ex + ey * ey + ez * ez);
    if (e_norm > 0.001f) {
        float inv_e = 1.0f / e_norm;
        ex *= inv_e; ey *= inv_e; ez *= inv_e;
    }

    /* ==================== 梯度下降修正 + 陀螺仪积分 ==================== */

    float beta = g.cfg.beta;
    gx += beta * ex;
    gy += beta * ey;
    gz += beta * ez;

    float half_dt = 0.5f * dt;
    w += (-x * gx - y * gy - z * gz) * half_dt;
    x += ( w * gx + y * gz - z * gy) * half_dt;
    y += ( w * gy - x * gz + z * gx) * half_dt;
    z += ( w * gz + x * gy - y * gx) * half_dt;

    /* 归一化四元数 */
    float norm = sqrtf(w * w + x * x + y * y + z * z);
    float inv_q = 1.0f / norm;
    q[0] = w * inv_q; q[1] = x * inv_q; q[2] = y * inv_q; q[3] = z * inv_q;

    /* ==================== 四元数 → 欧拉角 ==================== */

    float sinr = 2.0f * (q[0] * q[1] + q[2] * q[3]);
    float cosr = 1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2]);
    g.att.roll = RAD2DEG(atan2f(sinr, cosr));

    float sinp = 2.0f * (q[0] * q[2] - q[3] * q[1]);
    if (sinp > 1.0f) sinp = 1.0f;
    if (sinp < -1.0f) sinp = -1.0f;
    g.att.pitch = RAD2DEG(asinf(sinp));

    float siny = 2.0f * (q[0] * q[3] + q[1] * q[2]);
    float cosy = 1.0f - 2.0f * (q[2] * q[2] + q[3] * q[3]);
    g.att.yaw = RAD2DEG(atan2f(siny, cosy));

    return g.att;
}

/* ================ 互补滤波 ================ */

/**
 * 一阶互补滤波
 *
 * 原理: 陀螺仪积分 (高频好, 低频漂移)
 *       + 加速度计角度 (低频好, 高频噪声)
 *       → 高通取陀螺仪 + 低通取加速度计
 *
 * alpha 越大越信任陀螺仪 (典型 0.96~0.99)
 */
static attitude_t complementary_update(const imu_sample_t *s, float dt)
{
    /* 加速度计求角度 */
    float acc_roll  = RAD2DEG(atan2f(s->accel.y, s->accel.z));
    float acc_pitch = RAD2DEG(atan2f(-s->accel.x,
                           sqrtf(s->accel.y * s->accel.y + s->accel.z * s->accel.z)));

    float a = g.cfg.alpha;

    /* 融合 */
    g.comp_roll  = a * (g.comp_roll  + s->gyro.x * dt) + (1.0f - a) * acc_roll;
    g.comp_pitch = a * (g.comp_pitch + s->gyro.y * dt) + (1.0f - a) * acc_pitch;
    g.comp_yaw  += s->gyro.z * dt;  /* 无修正, 会漂移 */

    g.att.roll  = g.comp_roll;
    g.att.pitch = g.comp_pitch;
    g.att.yaw   = g.comp_yaw;

    return g.att;
}

/* ================ 公开接口 ================ */

/* ================ 初始姿态估算 ================ */

/**
 * @brief 用加速度计估算初始姿态, 初始化四元数
 *
 * 原理: 静止时加速度计只感受重力, 方向即 "下"。
 * 从 accel 向量计算 roll/pitch, 假设 yaw=0 (磁力计后续修正).
 */
static void init_attitude_from_accel(const imu_sample_t *sample)
{
    float ax = sample->accel.x;
    float ay = sample->accel.y;
    float az = sample->accel.z;

    float norm = sqrtf(ax * ax + ay * ay + az * az);
    if (norm < 0.001f) return;

    float roll  = RAD2DEG(atan2f(ay, az));
    float pitch = RAD2DEG(atan2f(-ax, sqrtf(ay * ay + az * az)));

    float roll_rad  = DEG2RAD(roll);
    float pitch_rad = DEG2RAD(pitch);

    /* 从 roll/pitch 构造四元数: ZYX 顺序 (yaw=0) */
    float cr = cosf(roll_rad * 0.5f);
    float sr = sinf(roll_rad * 0.5f);
    float cp = cosf(pitch_rad * 0.5f);
    float sp = sinf(pitch_rad * 0.5f);

    g.q[0] = cr * cp;
    g.q[1] = sr * cp;
    g.q[2] = cr * sp;
    g.q[3] = -sr * sp;

    g.comp_roll  = roll;
    g.comp_pitch = pitch;
    g.comp_yaw   = 0.0f;

    g.att.roll  = roll;
    g.att.pitch = pitch;
    g.att.yaw   = 0.0f;
}

int filter_init(const filter_config_t *cfg)
{
    g.cfg = *cfg;

    g.q[0] = 1.0f;
    g.q[1] = g.q[2] = g.q[3] = 0.0f;

    g.comp_roll = g.comp_pitch = g.comp_yaw = 0.0f;
    g.att.roll = g.att.pitch = g.att.yaw = 0.0f;

    const char *name = (cfg->type == FILTER_MADGWICK) ? "Madgwick" : "Complementary";
#if !CFG_UART_PLAIN_DEBUG
    printf("[FILTER] %s init (alpha=%.2f, beta=%.3f)\n",
           name, cfg->alpha, cfg->beta);
#endif
    (void)name;
    return 0;
}

/**
 * @brief 用第一帧加速度数据初始化姿态 (上电后调用一次)
 */
void filter_init_with_accel(const imu_sample_t *first_sample)
{
    init_attitude_from_accel(first_sample);
#if !CFG_UART_PLAIN_DEBUG
    printf("[FILTER] init from accel: R=%.1f P=%.1f Y=%.1f\n",
           g.att.roll, g.att.pitch, g.att.yaw);
#endif
}

void filter_reset(void)
{
    g.q[0] = 1.0f;
    g.q[1] = g.q[2] = g.q[3] = 0.0f;
    g.comp_roll = g.comp_pitch = g.comp_yaw = 0.0f;
    g.att.roll = g.att.pitch = g.att.yaw = 0.0f;
}

attitude_t filter_update(const imu_sample_t *sample, float dt)
{
    if (g.cfg.type == FILTER_MADGWICK)
        return madgwick_update(sample, dt);
    else
        return complementary_update(sample, dt);
}

attitude_t filter_get_attitude(void)
{
    return g.att;
}
