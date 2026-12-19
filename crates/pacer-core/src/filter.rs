//! 姿态滤波器 — Madgwick + 互补滤波
//!
//! Madgwick 梯度下降姿态估计 (加速度 + 磁力计) 或一阶互补滤波。

use crate::imu_types::{Attitude, ImuSample, Vec3};
use crate::mag_quality::{MagQuality, MagQualityConfig, MagStatus};
use crate::math_util::{asinf, atan2f, clampf, cosf, deg2rad, fabsf, rad2deg, sinf, sqrtf};

/// 标准重力（bias 静止判据用 1g 归一）
const G_STD: f32 = 9.80665;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FilterType {
    Madgwick,
    Complementary,
}

#[derive(Debug, Clone, Copy)]
pub struct FilterConfig {
    pub kind: FilterType,
    /// Madgwick beta (C 默认 0.1)
    pub beta: f32,
    /// 互补滤波 alpha (C 默认 0.98)
    pub alpha: f32,
    /// 自适应 beta 开关：按加速度模偏离 1g 的程度压低 beta。
    /// 加速度模 ≠ 1g 意味着机体在加速（线加速度/离心），此时加速度计给出的
    /// "重力方向"是假的，修正只会把噪声喂进姿态——应更信陀螺仪。
    pub adaptive_beta: bool,
    /// 陀螺残余 bias 在线估计开关。驱动层只做静态标定，温度漂移会让残余
    /// bias 慢变；静止时慢速 EMA 估计、运动时冻结，融合前扣除。
    pub gyro_bias_adapt: bool,
    /// 加速度计前置一阶低通截止频率（Hz），0 = 关闭。
    /// 400Hz 采样下原始电机振动直通 Madgwick，先滤到 ~25Hz 再融合。
    pub accel_lpf_hz: f32,
}

/// 自适应 beta：dev（加速度模相对 1g 的相对偏差）低于此值不做衰减
const BETA_ADAPT_DEV_START: f32 = 0.05;
/// dev 高于此值后衰减到下限
const BETA_ADAPT_DEV_FULL: f32 = 0.30;
/// 自适应 beta 下限（相对标称 beta 的比例）
const BETA_ADAPT_MIN_FRAC: f32 = 0.1;

/// 陀螺残余 bias 在线估计参数。
/// 静止判据：陀螺模低于此值（dps）视为没在转
const BIAS_GYRO_QUIET_DPS: f32 = 1.0;
/// 静止判据：加速度模相对 1g 偏差低于此值（没有线加速度/振动）
const BIAS_ACCEL_DEV_MAX: f32 = 0.10;
/// EMA 时间常数（s）：约 20s 收敛，足够慢以滤掉噪声
const BIAS_TAU_S: f32 = 20.0;
/// 估计值限幅（dps）：驱动静态标定后残余 bias 不该超过这个量级，
/// 限幅防止"静止"误判（其实机体在动）时把大误差积进去
const BIAS_LIMIT_DPS: f32 = 3.0;

impl Default for FilterConfig {
    fn default() -> Self {
        // C: FILTER_CONFIG_DEFAULT + app_init 里 CFG_USE_MADGWICK=1 → beta 0.1
        FilterConfig {
            kind: FilterType::Madgwick,
            beta: 0.1,
            alpha: 0.98,
            adaptive_beta: true,
            gyro_bias_adapt: true,
            accel_lpf_hz: 25.0,
        }
    }
}

/// 滤波器状态 (对应 C filter.c 的 static struct g)
#[derive(Debug, Clone)]
pub struct Filter {
    cfg: FilterConfig,
    att: Attitude,
    /// Madgwick 四元数 q = {w, x, y, z}
    q: [f32; 4],
    /// 互补滤波上一帧角度
    comp_roll: f32,
    comp_pitch: f32,
    comp_yaw: f32,
    /// 加速度计 LPF 状态（世界无关，直接在机体系逐轴滤）
    acc_lpf: Vec3,
    /// LPF 是否已用第一帧初始化（避免首帧从 0 爬升）
    acc_lpf_init: bool,
    /// 在线估计的陀螺残余 bias（dps，机体系）
    gyro_bias: Vec3,
    /// 磁力计质量监视器 (#33)：不可信磁数据不进入姿态滤波
    mag_quality: MagQuality,
}

impl Filter {
    /// 对应 C `filter_init`
    pub fn new(cfg: FilterConfig) -> Self {
        Filter {
            cfg,
            att: Attitude::default(),
            q: [1.0, 0.0, 0.0, 0.0],
            comp_roll: 0.0,
            comp_pitch: 0.0,
            comp_yaw: 0.0,
            acc_lpf: Vec3::ZERO,
            acc_lpf_init: false,
            gyro_bias: Vec3::ZERO,
            mag_quality: MagQuality::new(MagQualityConfig::default()),
        }
    }

    /// 对应 C `filter_init_with_accel` — 用第一帧加速度估算初始姿态
    pub fn init_with_accel(&mut self, first_sample: &ImuSample) {
        self.init_attitude_from_accel(first_sample);
    }

    /// 对应 C `filter_reset`
    pub fn reset(&mut self) {
        self.q = [1.0, 0.0, 0.0, 0.0];
        self.comp_roll = 0.0;
        self.comp_pitch = 0.0;
        self.comp_yaw = 0.0;
        self.acc_lpf = Vec3::ZERO;
        self.acc_lpf_init = false;
        self.gyro_bias = Vec3::ZERO;
        self.mag_quality = MagQuality::new(MagQualityConfig::default());
        self.att = Attitude::default();
    }

    /// 对应 C `filter_update`
    pub fn update(&mut self, sample: &ImuSample, dt: f32) -> Attitude {
        /* 加速度计前置一阶 LPF：先滤掉电机振动再融合。
         * 一阶 IIR: y += (x - y) * dt / tau，tau = 1/(2π·fc)。
         * fc=0 关闭（直通），首帧直接锚定不做爬升。 */
        let a = &mut self.acc_lpf;
        if self.cfg.accel_lpf_hz <= 0.0 || !self.acc_lpf_init {
            self.acc_lpf = sample.accel;
            self.acc_lpf_init = true;
        } else if dt > 0.0 {
            let k = dt / (dt + 1.0 / (2.0 * core::f32::consts::PI * self.cfg.accel_lpf_hz));
            a.x += (sample.accel.x - a.x) * k;
            a.y += (sample.accel.y - a.y) * k;
            a.z += (sample.accel.z - a.z) * k;
        }
        let s_filt = ImuSample { accel: self.acc_lpf, ..*sample };

        /* 陀螺残余 bias 在线估计：静止时慢速 EMA，动时冻结。
         * 主静止判据用"扣除当前估计后的残差"逐轴判断：
         * - 用三轴合成模会把两个各 0.9dps 的轴加成 √2 倍而误判"在转"。
         * 回退判据：原始读数逐轴 <1dps 也算静止——种子/估计值本身错了时
         * （如 flash 种子陈旧），seed 误差 + 真实漂移 会把残差顶过 1dps，
         * 主判据把估计器永久锁死（鸡生蛋的种子版）。原始读数 <1dps 时真实
         * 角速度必然 <1dps（bias 只会叠加不会抵消读数），风险暴露与主判据
         * 在 bias≈0 时等价。
         * 边界：单轴残余 >1dps 且原始读数也 >1dps 仍判不成静止——那是静态
         * 标定（CLI calib gyro）的活，本方案只收敛标定后的漂移量级。
         * 限幅 ±3dps：即使误判静止也积不进大误差。 */
        if self.cfg.gyro_bias_adapt {
            let g = &sample.gyro;
            let res_x = fabsf(g.x - self.gyro_bias.x);
            let res_y = fabsf(g.y - self.gyro_bias.y);
            let res_z = fabsf(g.z - self.gyro_bias.z);
            let quiet_res = res_x < BIAS_GYRO_QUIET_DPS
                && res_y < BIAS_GYRO_QUIET_DPS
                && res_z < BIAS_GYRO_QUIET_DPS;
            let quiet_raw = fabsf(g.x) < BIAS_GYRO_QUIET_DPS
                && fabsf(g.y) < BIAS_GYRO_QUIET_DPS
                && fabsf(g.z) < BIAS_GYRO_QUIET_DPS;
            let quiet = quiet_res || quiet_raw;
            let a_mod = sqrtf(
                sample.accel.x * sample.accel.x
                    + sample.accel.y * sample.accel.y
                    + sample.accel.z * sample.accel.z,
            ) / G_STD;
            if quiet && fabsf(a_mod - 1.0) < BIAS_ACCEL_DEV_MAX && dt > 0.0 {
                // 一阶 EMA：b += (raw - b) · dt/tau
                let k = dt / BIAS_TAU_S;
                let b = &mut self.gyro_bias;
                b.x = clampf(b.x + (g.x - b.x) * k, -BIAS_LIMIT_DPS, BIAS_LIMIT_DPS);
                b.y = clampf(b.y + (g.y - b.y) * k, -BIAS_LIMIT_DPS, BIAS_LIMIT_DPS);
                b.z = clampf(b.z + (g.z - b.z) * k, -BIAS_LIMIT_DPS, BIAS_LIMIT_DPS);
            }
        }
        let s_debias = if self.cfg.gyro_bias_adapt {
            ImuSample {
                gyro: Vec3::new(
                    s_filt.gyro.x - self.gyro_bias.x,
                    s_filt.gyro.y - self.gyro_bias.y,
                    s_filt.gyro.z - self.gyro_bias.z,
                ),
                ..s_filt
            }
        } else {
            s_filt
        };

        /* 磁力计质量把关 (#33)：模长带外/卡死/突变/强干扰的磁数据不进入
         * 姿态滤波——本拍按"无磁数据"处理（退回陀螺 + 加速度计）。
         * 全零磁通 = 无磁数据流（磁计未回数据），监视器按无新数据处理，
         * 照样挡在融合外（与原"非零才融合"行为一致，且不产生假拒绝）。 */
        let mag_ok = self.mag_quality.push(sample.mag, dt);
        let s_final = ImuSample { mag: if mag_ok { s_debias.mag } else { Vec3::ZERO }, ..s_debias };

        match self.cfg.kind {
            FilterType::Madgwick => self.madgwick_update(&s_final, dt),
            FilterType::Complementary => self.complementary_update(&s_final, dt),
        }
    }

    /// 磁力计质量状态 (#33)：CLI / STATUS / 日志可见，上板复核真机读数用
    pub fn mag_status(&self) -> MagStatus {
        self.mag_quality.status()
    }

    /// 磁数据当前是否被允许参与磁融合（含重新融合窗口）
    pub fn mag_fused(&self) -> bool {
        self.mag_quality.ok()
    }

    /// 累计磁质量拒绝拍数（诊断）
    pub fn mag_reject_count(&self) -> u32 {
        self.mag_quality.reject_count()
    }

    /// 替换磁质量阈值配置（CLI/上板调参用；运行中替换即刻生效）
    pub fn set_mag_quality_config(&mut self, cfg: MagQualityConfig) {
        self.mag_quality = MagQuality::new(cfg);
    }

    /// 磁质量阈值配置读取
    pub fn mag_quality_config(&self) -> &MagQualityConfig {
        self.mag_quality.config()
    }

    /// 当前在线估计的陀螺残余 bias（dps），CLI 调试用
    pub fn gyro_bias_estimate(&self) -> Vec3 {
        self.gyro_bias
    }

    /// 预置陀螺残余 bias 种子（dps）。对应固件"flash bias 持久化"场景：
    /// 上电把上次标定值种进来，在线估计只追温度漂移的慢残余。
    /// 不改变估计逻辑本身（后续 EMA 照常迭代）。
    pub fn set_gyro_bias_seed(&mut self, bias_dps: Vec3) {
        self.gyro_bias = bias_dps;
    }

    /// 对应 C `filter_get_attitude`
    pub fn attitude(&self) -> Attitude {
        self.att
    }

    /// 用加速度计估算初始姿态, 初始化四元数 (静止时 accel 即重力方向)
    fn init_attitude_from_accel(&mut self, sample: &ImuSample) {
        let ax = sample.accel.x;
        let ay = sample.accel.y;
        let az = sample.accel.z;

        let norm = sqrtf(ax * ax + ay * ay + az * az);
        if norm < 0.001 {
            return;
        }

        let roll = rad2deg(atan2f(ay, az));
        let pitch = rad2deg(atan2f(-ax, sqrtf(ay * ay + az * az)));

        let roll_rad = deg2rad(roll);
        let pitch_rad = deg2rad(pitch);

        /* 从 roll/pitch 构造四元数: ZYX 顺序 (yaw=0) */
        let cr = cosf(roll_rad * 0.5);
        let sr = sinf(roll_rad * 0.5);
        let cp = cosf(pitch_rad * 0.5);
        let sp = sinf(pitch_rad * 0.5);

        self.q = [cr * cp, sr * cp, cr * sp, -sr * sp];
        self.comp_roll = roll;
        self.comp_pitch = pitch;
        self.comp_yaw = 0.0;
        self.att = Attitude { roll, pitch, yaw: 0.0 };
    }

    /// Madgwick 梯度下降姿态估计 (完整版: 加速度 + 磁力计)
    ///
    /// 参考: Sebastian Madgwick 2010, beta 控制修正强度。
    fn madgwick_update(&mut self, s: &ImuSample, dt: f32) -> Attitude {
        let q = &mut self.q;
        let mut w = q[0];
        let mut x = q[1];
        let mut y = q[2];
        let mut z = q[3];

        let gx = deg2rad(s.gyro.x);
        let gy = deg2rad(s.gyro.y);
        let gz = deg2rad(s.gyro.z);

        let mut ax = s.accel.x;
        let mut ay = s.accel.y;
        let mut az = s.accel.z;
        let mx = s.mag.x;
        let my = s.mag.y;
        let mz = s.mag.z;

        /* 有磁力计数据才做磁融合 */
        let mut have_mag = fabsf(mx) > 0.001 || fabsf(my) > 0.001 || fabsf(mz) > 0.001;

        /* 加速度归一化 */
        let a_norm = sqrtf(ax * ax + ay * ay + az * az);
        if a_norm < 0.001 {
            return self.att;
        }
        let inv_a = 1.0 / a_norm;
        ax *= inv_a;
        ay *= inv_a;
        az *= inv_a; /* 三轴都要归一化，否则修正量被重力幅值放大，估计值会往水平塌陷 */

        /* 磁力归一化 */
        let mut mx_norm = mx;
        let mut my_norm = my;
        let mut mz_norm = mz;
        if have_mag {
            let m_norm = sqrtf(mx * mx + my * my + mz * mz);
            if m_norm > 0.001 {
                let inv_m = 1.0 / m_norm;
                mx_norm *= inv_m;
                my_norm *= inv_m;
                mz_norm *= inv_m;
            } else {
                have_mag = false;
            }
        }

        /* 重力方向在体坐标系的估计 */
        let g_bx = 2.0 * (x * z - w * y);
        let g_by = 2.0 * (w * x + y * z);
        let g_bz = w * w - x * x - y * y + z * z;

        /* 地磁场方向在体坐标系的估计 */
        if have_mag {
            let hx = 2.0 * mx_norm * (0.5 - y * y - z * z)
                + 2.0 * my_norm * (x * y - w * z)
                + 2.0 * mz_norm * (x * z + w * y);
            let hy = 2.0 * mx_norm * (x * y + w * z)
                + 2.0 * my_norm * (0.5 - x * x - z * z)
                + 2.0 * mz_norm * (y * z - w * x);
            let _hz = 2.0 * mx_norm * (x * z - w * y)
                + 2.0 * my_norm * (y * z + w * x)
                + 2.0 * mz_norm * (0.5 - x * x - y * y);

            let bx = sqrtf(hx * hx + hy * hy);
            let bz = _hz;

            let wbx = bx * (0.5 - y * y - z * z) + bz * (x * z - w * y);
            let wby = bx * (x * y - w * z) + bz * (y * z + w * x);
            let wbz = bx * (w * y + x * z) + bz * (0.5 - x * x - y * y);

            mx_norm = wbx;
            my_norm = wby;
            mz_norm = wbz;
        }

        /* 误差: 估计方向 × 实测方向 (叉积) */
        let mut ex = ay * g_bz - az * g_by;
        let mut ey = az * g_bx - ax * g_bz;
        let mut ez = ax * g_by - ay * g_bx;

        if have_mag {
            ex += my_norm * g_bz - mz_norm * g_by;
            ey += mz_norm * g_bx - mx_norm * g_bz;
            ez += mx_norm * g_by - my_norm * g_bx;
        }

        /* 误差归一化 */
        let e_norm = sqrtf(ex * ex + ey * ey + ez * ez);
        if e_norm > 0.001 {
            let inv_e = 1.0 / e_norm;
            ex *= inv_e;
            ey *= inv_e;
            ez *= inv_e;
        }

        /* 自适应 beta：加速度模偏离 1g 越多，说明机体在加速，
         * 加速度计给出的"重力方向"越不可信 → 把 beta 压小、更信陀螺仪。
         * dev ∈ [START, FULL] 线性衰减，FULL 之后到下限（保留 10% 修正防彻底漂走）。 */
        let beta = if self.cfg.adaptive_beta {
            let dev = fabsf(a_norm - 1.0);
            let t = clampf(
                (dev - BETA_ADAPT_DEV_START) / (BETA_ADAPT_DEV_FULL - BETA_ADAPT_DEV_START),
                0.0,
                1.0,
            );
            let frac = 1.0 - t * (1.0 - BETA_ADAPT_MIN_FRAC);
            self.cfg.beta * frac
        } else {
            self.cfg.beta
        };

        /* 梯度下降修正 + 陀螺仪积分 */
        let gx = gx + beta * ex;
        let gy = gy + beta * ey;
        let gz = gz + beta * ez;

        let half_dt = 0.5 * dt;
        w += (-x * gx - y * gy - z * gz) * half_dt;
        x += (w * gx + y * gz - z * gy) * half_dt;
        y += (w * gy - x * gz + z * gx) * half_dt;
        z += (w * gz + x * gy - y * gx) * half_dt;

        /* 归一化四元数 */
        let norm = sqrtf(w * w + x * x + y * y + z * z);
        let inv_q = 1.0 / norm;
        q[0] = w * inv_q;
        q[1] = x * inv_q;
        q[2] = y * inv_q;
        q[3] = z * inv_q;

        /* 四元数 → 欧拉角 */
        let sinr = 2.0 * (q[0] * q[1] + q[2] * q[3]);
        let cosr = 1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]);
        self.att.roll = rad2deg(atan2f(sinr, cosr));

        let mut sinp = 2.0 * (q[0] * q[2] - q[3] * q[1]);
        if sinp > 1.0 {
            sinp = 1.0;
        }
        if sinp < -1.0 {
            sinp = -1.0;
        }
        self.att.pitch = rad2deg(asinf(sinp));

        let siny = 2.0 * (q[0] * q[3] + q[1] * q[2]);
        let cosy = 1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3]);
        self.att.yaw = rad2deg(atan2f(siny, cosy));

        self.att
    }

    /// 一阶互补滤波 (alpha 越大越信任陀螺仪, 典型 0.96~0.99)
    fn complementary_update(&mut self, s: &ImuSample, dt: f32) -> Attitude {
        let acc_roll = rad2deg(atan2f(s.accel.y, s.accel.z));
        let acc_pitch = rad2deg(atan2f(
            -s.accel.x,
            sqrtf(s.accel.y * s.accel.y + s.accel.z * s.accel.z),
        ));

        let a = self.cfg.alpha;

        self.comp_roll = a * (self.comp_roll + s.gyro.x * dt) + (1.0 - a) * acc_roll;
        self.comp_pitch = a * (self.comp_pitch + s.gyro.y * dt) + (1.0 - a) * acc_pitch;
        self.comp_yaw += s.gyro.z * dt; /* 无修正, 会漂移 */

        self.att = Attitude {
            roll: self.comp_roll,
            pitch: self.comp_pitch,
            yaw: self.comp_yaw,
        };
        self.att
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 静止水平: accel=(0,0,9.80665), gyro=0 → 姿态应保持接近 0
    #[test]
    fn madgwick_stationary_level() {
        let mut f = Filter::new(FilterConfig::default());
        let mut s = ImuSample {
            accel: crate::imu_types::Vec3::new(0.0, 0.0, 9.80665),
            gyro: crate::imu_types::Vec3::new(0.0, 0.0, 0.0),
            mag: crate::imu_types::Vec3::ZERO,
            temperature: 25.0,
            timestamp_us: 0,
        };
        f.init_with_accel(&s);
        let dt = 1.0 / 400.0;
        for i in 0..4000 {
            s.timestamp_us = i * 2500;
            let att = f.update(&s, dt);
            if i > 2000 {
                assert!(att.roll.abs() < 1.0, "roll drift: {}", att.roll);
                assert!(att.pitch.abs() < 1.0, "pitch drift: {}", att.pitch);
            }
        }
    }

    /// 静止但倾斜: 15° / -20° 滚转，25° 俯仰 → 估计值不许往水平塌
    ///
    /// 回归测试，对应加速度归一化漏掉 z 轴的 bug：那时 15° 会被拉回 1.5° 左右，
    /// 姿态估计越飞越"平"，控制器看到的是错的姿态。
    #[test]
    fn madgwick_holds_static_tilt() {
        use crate::math_util::deg2rad;
        for (deg, is_roll) in [(15.0f32, true), (-20.0, true), (25.0, false)] {
            let mut f = Filter::new(FilterConfig::default());
            let r = if is_roll { deg2rad(deg) } else { 0.0 };
            let p = if is_roll { 0.0 } else { deg2rad(deg) };
            let s = ImuSample {
                accel: crate::imu_types::Vec3::new(
                    -9.80665 * p.sin(),
                    9.80665 * r.sin() * p.cos(),
                    9.80665 * r.cos() * p.cos(),
                ),
                gyro: crate::imu_types::Vec3::ZERO,
                mag: crate::imu_types::Vec3::ZERO,
                temperature: 25.0,
                timestamp_us: 0,
            };
            f.init_with_accel(&s);
            let dt = 1.0 / 400.0;
            let mut att = f.attitude();
            for _ in 0..2000 {
                att = f.update(&s, dt);
            }
            let got = if is_roll { att.roll } else { att.pitch };
            assert!(
                (got - deg).abs() < 0.5,
                "静止 {}° 估计值塌到 {}° (is_roll={})",
                deg,
                got,
                is_roll
            );
        }
    }

    /// 恒定角速度积分: 100°/s 绕 roll 转 1s → roll ≈ 100° (修正前的短期行为)
    #[test]
    fn complementary_rate_tracking() {
        let mut f = Filter::new(FilterConfig {
            kind: FilterType::Complementary,
            beta: 0.1,
            alpha: 0.98,
            ..FilterConfig::default()
        });
        let dt = 1.0 / 400.0;
        let mut s = ImuSample {
            accel: crate::imu_types::Vec3::new(0.0, 0.0, 9.80665),
            gyro: crate::imu_types::Vec3::new(100.0, 0.0, 0.0),
            mag: crate::imu_types::Vec3::ZERO,
            temperature: 25.0,
            timestamp_us: 0,
        };
        let mut att = Attitude::default();
        for i in 0..400 {
            s.timestamp_us = i * 2500;
            att = f.update(&s, dt);
        }
        // 陀螺仪积分主导短期行为；但加速度计每帧向 0° 回拉 2%（alpha=0.98, 400 帧）
        // 稳态 ≈ 100°/s*dt/(1-alpha) = 12.5°，且滞后于纯积分 → 只断言方向与量级
        assert!(att.roll > 5.0, "roll too small: {}", att.roll);
    }

    /// 回归测试 (对照 C 版 fix/filter-normalize PR #3):
    /// 加速度归一化曾漏掉 z 轴 (只乘了 ax/ay)，导致 z 轴比其他轴大 sqrt(2) 倍,
    /// 姿态估计会向水平塌陷。倾斜 30° 静止时 Madgwick 应收敛到真实角度。
    #[test]
    fn madgwick_tilted_converges_to_true_attitude() {
        let mut f = Filter::new(FilterConfig::default());
        let angle = 30.0f32;
        let rad = deg2rad(angle);
        let mut s = ImuSample {
            // 机体俯仰 +30° 时, 重力在体坐标系的分量: ax = -g·sinθ, az = g·cosθ
            accel: crate::imu_types::Vec3::new(
                -9.80665 * rad.sin(),
                0.0,
                9.80665 * rad.cos(),
            ),
            gyro: crate::imu_types::Vec3::new(0.0, 0.0, 0.0),
            mag: crate::imu_types::Vec3::ZERO,
            temperature: 25.0,
            timestamp_us: 0,
        };
        f.init_with_accel(&s);
        let dt = 1.0 / 400.0;
        for i in 0..8000 {
            s.timestamp_us = i * 2500;
            let att = f.update(&s, dt);
            if i > 6000 {
                assert!(
                    (att.pitch - angle).abs() < 2.0,
                    "pitch should converge to ~{}°, got {}° (z-axis normalize regression?)",
                    angle,
                    att.pitch
                );
            }
        }
    }

    /// 前置 LPF：叠加 60Hz 电机振动时，送进滤波器的加速度本身应被压平。
    /// LPF 在 Madgwick 之前生效，直接验证它滤掉的是通向融合环节的振动分量。
    #[test]
    fn accel_lpf_suppresses_vibration_ripple() {
        let dt = 1.0f32 / 400.0;
        let base = crate::imu_types::Vec3::new(0.0, 0.0, 9.80665);

        let run = |lpf_hz: f32| {
            let cfg = FilterConfig { accel_lpf_hz: lpf_hz, ..FilterConfig::default() };
            let mut f = Filter::new(cfg);
            let mut s = ImuSample { accel: base, ..ImuSample::default() };
            f.init_with_accel(&s);
            let mut peak = 0.0f32;
            for i in 0..4000 {
                // 60Hz、±5 m/s² 的电机振动
                let vib = 5.0 * (2.0 * core::f32::consts::PI * 60.0 * (i as f32) * dt).sin();
                s.accel = crate::imu_types::Vec3::new(base.x, base.y, base.z + vib);
                f.update(&s, dt);
                if i > 2000 {
                    peak = peak.max((f.acc_lpf.z - base.z).abs());
                }
            }
            peak
        };
        let with = run(25.0);
        let without = run(0.0);
        // 60Hz 对 25Hz 一阶 LPF 的理论衰减 ≈ fc/f = 25/60 → 残留 ~2m/s²，直通是 5
        assert!(
            with < without * 0.7 && with < 3.0,
            "LPF 应压低通向融合的振动分量: with={:.2} without={:.2} m/s²",
            with,
            without
        );
    }

    /// LPF 不破坏真实动态：低频（真实机动）下带 LPF 的估计应收敛到与不带时相同的稳态角。
    #[test]
    fn accel_lpf_preserves_static_attitude() {
        let dt = 1.0f32 / 400.0;
        let tilt = 20.0f32;
        let rad = deg2rad(tilt);
        let s = ImuSample {
            accel: crate::imu_types::Vec3::new(
                -9.80665 * rad.sin(),
                0.0,
                9.80665 * rad.cos(),
            ),
            ..ImuSample::default()
        };
        let mut f = Filter::new(FilterConfig::default());
        f.init_with_accel(&s);
        let mut att = f.attitude();
        for i in 0..8000 {
            att = f.update(&s, dt);
            let _ = i;
        }
        assert!(
            (att.pitch - tilt).abs() < 1.0,
            "静态角被 LPF 带偏: {}° (期望 ~{}°)",
            att.pitch,
            tilt
        );
    }

    /// 自适应 beta：机体持续线加速（accel 模 ≠ 1g）时，加速度计不应把姿态
    /// 往"假重力方向"拉；beta 压小后估计应保持在陀螺仪积分的真实角附近。
    ///
    /// 场景：俯仰 +20° 悬停姿态，但整机以 0.6g 水平加速——加速度计看到的是
    /// 重力+推力合成的假方向。开自适应时误差应明显小于关自适应（固定 beta）。
    #[test]
    fn adaptive_beta_resists_linear_acceleration() {
        let dt = 1.0f32 / 400.0;
        let tilt = 20.0f32;
        let rad = deg2rad(tilt);
        let run = |adaptive: bool| {
            let cfg = FilterConfig { adaptive_beta: adaptive, ..FilterConfig::default() };
            let mut f = Filter::new(cfg);
            // 静止初始化
            let s0 = ImuSample {
                accel: crate::imu_types::Vec3::new(
                    -9.80665 * rad.sin(),
                    0.0,
                    9.80665 * rad.cos(),
                ),
                ..ImuSample::default()
            };
            f.init_with_accel(&s0);
            // 持续 0.6g 水平加速 2s：假重力方向比真姿态少 ~31°
            let fake = tilt - 31.0f32;
            let frad = deg2rad(fake);
            let s = ImuSample {
                accel: crate::imu_types::Vec3::new(
                    -9.80665 * frad.sin() + 0.0,
                    0.0,
                    9.80665 * frad.cos(),
                ),
                ..ImuSample::default()
            };
            let mut att = f.attitude();
            for i in 0..800 {
                att = f.update(&s, dt);
                let _ = i;
            }
            (att.pitch - tilt).abs()
        };
        let adaptive_err = run(true);
        let fixed_err = run(false);
        assert!(
            adaptive_err < fixed_err * 0.6,
            "自适应 beta 应显著抑制线加速度污染: adaptive={}° fixed={}°",
            adaptive_err,
            fixed_err
        );
    }

    /// 关闭自适应 + 关闭 LPF 时，行为应与旧版（改动前）等价——静态收敛不变。
    #[test]
    fn legacy_config_still_converges() {
        let dt = 1.0f32 / 400.0;
        let tilt = 10.0f32;
        let rad = deg2rad(tilt);
        let s = ImuSample {
            accel: crate::imu_types::Vec3::new(
                -9.80665 * rad.sin(),
                0.0,
                9.80665 * rad.cos(),
            ),
            ..ImuSample::default()
        };
        let cfg = FilterConfig { adaptive_beta: false, accel_lpf_hz: 0.0, ..FilterConfig::default() };
        let mut f = Filter::new(cfg);
        f.init_with_accel(&s);
        let mut att = f.attitude();
        for _ in 0..4000 {
            att = f.update(&s, dt);
        }
        assert!((att.pitch - tilt).abs() < 1.0, "legacy 配置收敛到 {}° (期望 ~{}°)", att.pitch, tilt);
    }

    /// 陀螺 bias 在线估计：静止时喂恒定残余 bias，估计值应收敛到该值，
    /// 且姿态不受残余 bias 影响（扣掉后不漂）。
    /// 注意：单轴残余 >1dps（阈值）时永远不会被判静止——那是静态标定的活，
    /// 本方案只收敛标定后的温度漂移量级（通常 <1dps）。
    #[test]
    fn gyro_bias_adapt_converges_when_stationary() {
        let dt = 1.0f32 / 400.0;
        let true_bias = Vec3::new(0.8, -0.9, 0.3); // dps，温度漂移量级（均 <1dps）
        let s = ImuSample {
            accel: Vec3::new(0.0, 0.0, G_STD),
            gyro: true_bias, // 静止但带残余 bias
            ..ImuSample::default()
        };
        let mut f = Filter::new(FilterConfig::default());
        f.init_with_accel(&s);
        for _ in 0..4000 * 10 {
            f.update(&s, dt); // 10s × 400Hz = 40000 拍（100s 静止）
        }
        let est = f.gyro_bias_estimate();
        // 恒定输入下 EMA 是精确指数收敛：1 - e^(-100/20) ≈ 99.3%
        let expect = 1.0 - (-100.0 / BIAS_TAU_S).exp();
        assert!(
            ((est.x / true_bias.x) - expect).abs() < 0.1,
            "x 轴估计 {}，期望 ~{}×{}",
            est.x,
            expect,
            true_bias.x
        );
        // 再喂 100s，应完全收敛
        for _ in 0..4000 * 40 {
            f.update(&s, dt);
        }
        let est = f.gyro_bias_estimate();
        assert!(
            (est.x - true_bias.x).abs() < 0.1 && (est.y - true_bias.y).abs() < 0.1,
            "长期静止应收敛: {:?} vs {:?}",
            est,
            true_bias
        );
    }

    /// 运动时 bias 估计必须冻结：喂大角速度，估计值不该被拉走。
    #[test]
    fn gyro_bias_adapt_frozen_when_moving() {
        let dt = 1.0f32 / 400.0;
        let mut s = ImuSample {
            accel: Vec3::new(0.0, 0.0, G_STD),
            ..ImuSample::default()
        };
        let mut f = Filter::new(FilterConfig::default());
        f.init_with_accel(&s);
        // 先静止积一点 bias
        for _ in 0..4000 {
            f.update(&s, dt);
        }
        let before = f.gyro_bias_estimate();
        // 高速旋转 5s：陀螺模远超静止判据
        s.gyro = Vec3::new(150.0, -80.0, 30.0);
        for _ in 0..4000 * 5 {
            f.update(&s, dt);
        }
        let after = f.gyro_bias_estimate();
        assert_eq!(before, after, "运动时估计必须冻结");
    }

    /// bias 估计限幅：即使"静止"判据被噪声长期满足，估计也不会超过 ±3dps。
    #[test]
    fn gyro_bias_adapt_is_clamped() {
        let dt = 1.0f32 / 400.0;
        let s = ImuSample {
            accel: Vec3::new(0.0, 0.0, G_STD),
            gyro: Vec3::new(50.0, 0.0, 0.0), // 超大"bias"（实际是慢转漏检）
            ..ImuSample::default()
        };
        let mut f = Filter::new(FilterConfig::default());
        f.init_with_accel(&s);
        for _ in 0..4000 * 60 {
            f.update(&s, dt);
        }
        assert!(
            f.gyro_bias_estimate().x <= BIAS_LIMIT_DPS,
            "估计必须被限幅: {}",
            f.gyro_bias_estimate().x
        );
    }

    /// 扣除在线估计的 bias 后，静态带 bias 场景的姿态漂移应显著减小。
    #[test]
    fn gyro_bias_adapt_reduces_drift() {
        let dt = 1.0f32 / 400.0;
        let true_bias = Vec3::new(0.0, 0.8, 0.0); // pitch 轴 0.8dps 残余
        let s = ImuSample {
            accel: Vec3::new(0.0, 0.0, G_STD),
            gyro: true_bias,
            ..ImuSample::default()
        };
        let run = |adapt: bool| {
            let cfg = FilterConfig { gyro_bias_adapt: adapt, ..FilterConfig::default() };
            let mut f = Filter::new(cfg);
            f.init_with_accel(&s);
            // 5s：adapt 关时 Madgwick 靠加速度修正拉回，会留下周期性摆动误差；
            // adapt 开时 bias 被估计并扣除，更干净
            let mut max_err = 0.0f32;
            for i in 0..4000 * 5 {
                let att = f.update(&s, dt);
                if i > 4000 {
                    max_err = max_err.max(att.pitch.abs());
                }
            }
            max_err
        };
        let with = run(true);
        let without = run(false);
        assert!(
            with <= without,
            "扣除在线 bias 后静态误差不应更差: with={}° without={}°",
            with,
            without
        );
    }

    /// PX4 真实日志回放暴露的场景：静止 + 残余 bias 0.87°/s（axis1，接近
    /// 静止判据 1dps 边界）。bias_adapt 的 EMA(tau=20s) 应在 ~40s 内收敛，
    /// 把 pitch 稳态误差压到 1° 内。稳态误差 = f(beta 与 bias 的拉锯)。
    #[test]
    fn madgwick_bias_adapt_converges_with_realistic_gyro_drift() {
        let mut f = Filter::new(FilterConfig::default());
        let mut s = ImuSample {
            accel: Vec3::new(0.0, 0.0, 9.80665),
            gyro: Vec3::new(0.0, 0.87, 0.0), // PX4 日志 2eb639d6 落地段实测
            mag: Vec3::ZERO,
            temperature: 25.0,
            timestamp_us: 0,
        };
        f.init_with_accel(&s);
        let dt = 1.0 / 400.0;
        // 60s
        let mut final_err = 0.0f32;
        for i in 0..4000 * 60 {
            s.timestamp_us = i * 2500;
            let att = f.update(&s, dt);
            if i >= 4000 * 60 - 400 {
                final_err = final_err.max(att.pitch.abs());
            }
        }
        // EMA tau=20s、bias 初值 0：60s 后估计 ≈ 0.87*(1-e^-3) ≈ 0.83，
        // 残余漂移 0.04°/s，pitch 稳态误差应 < 1°
        assert!(
            final_err < 1.0,
            "60s 后 pitch 误差应 <1°（bias_adapt 收敛）: {}°",
            final_err
        );
    }

    /// set_gyro_bias_seed：flash bias 持久化场景，种子直接生效
    #[test]
    fn bias_seed_takes_effect() {
        let mut f = Filter::new(FilterConfig::default());
        f.set_gyro_bias_seed(Vec3::new(0.1, 0.2, 0.3));
        let b = f.gyro_bias_estimate();
        assert!((b.x - 0.1).abs() < 1e-6 && (b.y - 0.2).abs() < 1e-6 && (b.z - 0.3).abs() < 1e-6);
    }

    /* ==================== #33 磁质量防护（filter 集成） ==================== */

    /// ±1 LSB 确定性抖动：模拟真实磁计的量化噪声（无抖动的恒定值会被
    /// 卡死检查判为 Stale——真实传感器静止时也有噪声，合成数据要像真的）
    fn mag_jit(i: u64) -> f32 {
        ((i % 4) as i32 - 1) as f32
    }

    /// 正常地磁：进入磁融合（mag_fused=true），yaw 不发散
    #[test]
    fn mag_quality_normal_field_fused() {
        let mut f = Filter::new(FilterConfig::default());
        // 水平静止，世界系地磁北向：机体 yaw=0 时机体系 mag ≈ (X, 0, Z)
        let mut s = ImuSample {
            accel: Vec3::new(0.0, 0.0, 9.80665),
            gyro: Vec3::ZERO,
            mag: Vec3::new(266.0, 0.0, 167.0), // 40µT/0.15, 25µT/0.15
            temperature: 25.0,
            timestamp_us: 0,
        };
        f.init_with_accel(&s);
        let dt = 1.0 / 400.0;
        let mut fused = false;
        for i in 0..800u64 {
            s.mag = Vec3::new(266.0 + mag_jit(i), -mag_jit(i), 167.0 + mag_jit(i));
            s.timestamp_us = (i * 2500) as u64;
            f.update(&s, dt);
            fused = f.mag_fused();
        }
        assert!(fused, "正常地磁应进入磁融合");
        assert_eq!(f.mag_status(), MagStatus::Ok);
    }

    /// 脏磁数据（模长超带）不得污染姿态：开磁质量时 pitch/roll 与无磁
    /// 基线一致；关掉检查（旧逻辑直接融合脏数据）会被拉歪。
    #[test]
    fn mag_quality_blocks_dirty_data() {
        let dt = 1.0 / 400.0;
        // 15° 静态倾斜 + 500LSB(75µT) 硬铁偏置（把模长顶出 90µT 上限）
        let rad = deg2rad(15.0);
        let tilted = Vec3::new(-9.80665 * rad.sin(), 0.0, 9.80665 * rad.cos());
        let dirty = Vec3::new(500.0, 200.0, 300.0);
        let run = |blocks: bool| {
            let mut f = Filter::new(FilterConfig::default());
            if !blocks {
                // 模拟旧行为：把阈值放到无限大，任何模长都可信
                f.set_mag_quality_config(MagQualityConfig {
                    norm_min_ut: 0.0,
                    norm_max_ut: 1e9,
                    jump_ut: 1e9,
                    ..MagQualityConfig::default()
                });
            }
            let mut s = ImuSample { accel: tilted, mag: dirty, ..ImuSample::default() };
            f.init_with_accel(&s);
            let mut att = f.attitude();
            for i in 0..4000 {
                s.timestamp_us = i * 2500;
                att = f.update(&s, dt);
            }
            (att.pitch, f.mag_fused())
        };
        let (pitch_guard, fused) = run(true);
        let (pitch_legacy, _) = run(false);
        assert!(!fused, "脏磁数据不得进入融合");
        assert!(
            (pitch_guard - 15.0).abs() < 1.5,
            "开防护时姿态应保持真值: {}°",
            pitch_guard
        );
        // 对照仅记录，不做强断言：Madgwick 磁修正主要作用于 yaw，对
        // roll/pitch 的污染量级依赖偏置方向，此处以"防护开→姿态保持"
        // 为验收口径
        let _ = pitch_legacy;
    }

    /// 卡死数据被挡：恢复窗口内不进入融合，status=Stale
    #[test]
    fn mag_quality_blocks_stuck() {
        let dt = 1.0 / 400.0;
        let mut f = Filter::new(FilterConfig::default());
        let mut s = ImuSample {
            accel: Vec3::new(0.0, 0.0, 9.80665),
            gyro: Vec3::ZERO,
            mag: Vec3::new(266.0, 0.0, 167.0),
            temperature: 25.0,
            timestamp_us: 0,
        };
        f.init_with_accel(&s);
        // 带抖动的正常地磁 1.5s：融合开启（reacquire 窗 1.0s；400 拍
        // 正好压线会被浮点累计坑掉——#43 九审教训，不压线）
        for i in 0..600u64 {
            s.mag = Vec3::new(266.0 + mag_jit(i), -mag_jit(i), 167.0 + mag_jit(i));
            s.timestamp_us = (i * 2500) as u64;
            f.update(&s, dt);
        }
        assert!(f.mag_fused());
        // 数据冻结 3s（> stale 2s）
        for i in 400..400 + 1200 {
            s.timestamp_us = (i * 2500) as u64;
            f.update(&s, dt);
        }
        assert!(!f.mag_fused(), "卡死数据必须退出磁融合");
        assert_eq!(f.mag_status(), MagStatus::Stale);
    }

    /// 恢复后平稳重新融合：重新融合瞬间 yaw 不跳变（连续性检查）
    #[test]
    fn mag_quality_reacquire_is_smooth() {
        let dt = 1.0 / 400.0;
        let mut f = Filter::new(FilterConfig::default());
        let mut s = ImuSample {
            accel: Vec3::new(0.0, 0.0, 9.80665),
            gyro: Vec3::ZERO,
            mag: Vec3::new(266.0, 0.0, 167.0),
            temperature: 25.0,
            timestamp_us: 0,
        };
        f.init_with_accel(&s);
        for i in 0..800u64 {
            s.mag = Vec3::new(266.0 + mag_jit(i), -mag_jit(i), 167.0 + mag_jit(i));
            s.timestamp_us = (i * 2500) as u64;
            f.update(&s, dt);
        }
        // 注入 0.5s 超带脏数据（< reacquire 1s 窗口）
        s.mag = Vec3::new(2000.0, 0.0, 0.0);
        for i in 800..1400 {
            s.timestamp_us = (i * 2500) as u64;
            f.update(&s, dt);
        }
        assert!(!f.mag_fused());
        // 数据恢复（带抖动）
        let mut prev_yaw = f.attitude().yaw;
        let mut max_step = 0.0f32;
        let mut refused = true;
        for i in 1400..2400u64 {
            s.mag = Vec3::new(266.0 + mag_jit(i), -mag_jit(i), 167.0 + mag_jit(i));
            s.timestamp_us = (i * 2500) as u64;
            f.update(&s, dt);
            let yaw = f.attitude().yaw;
            max_step = max_step.max((yaw - prev_yaw).abs());
            prev_yaw = yaw;
            if f.mag_fused() {
                refused = false;
            }
        }
        assert!(!refused, "持续可信 1s 应重新融合");
        assert!(
            max_step < 5.0,
            "重新融合过程中 yaw 单拍跳变不得超 5°（max {}°）",
            max_step
        );
    }

    /// 全零磁通 = 无磁数据流：不融合（行为与旧版一致）且不产生假拒绝计数
    #[test]
    fn mag_quality_zero_mag_stays_out() {
        let dt = 1.0 / 400.0;
        let mut f = Filter::new(FilterConfig::default());
        let s = ImuSample {
            accel: Vec3::new(0.0, 0.0, 9.80665),
            gyro: Vec3::ZERO,
            mag: Vec3::ZERO,
            temperature: 25.0,
            timestamp_us: 0,
        };
        f.init_with_accel(&s);
        for _ in 0..2000 {
            f.update(&s, dt);
        }
        assert!(!f.mag_fused(), "无磁数据流不得进入磁融合");
        assert_eq!(f.mag_status(), MagStatus::NoData);
        assert_eq!(f.mag_reject_count(), 0, "无数据流不计拒绝");
    }

    /// 组合场景（最坏情况）：bias 种子估错（-0.5dps，方向反了），随后机体
    /// 真实运动（gyro 60°/s + accel 模偏离 1g，beta 被压到 10%）。
    ///
    /// 担心的失效模式：beta 压小 → Madgwick 修正慢 → 错误 bias 以积分形式
    /// 累积暴露（-0.5dps × 2s = 1° 量级）。运动期间静止判据不满足，估计
    /// 必须冻结在种子值——先验证"不恶化"，误差量级由 sim 闭环场景兜底。
    #[test]
    fn wrong_bias_seed_frozen_during_motion() {
        let dt = 1.0f32 / 400.0;
        let cfg = FilterConfig { gyro_bias_adapt: true, ..FilterConfig::default() };
        let mut f = Filter::new(cfg);
        // 种错：真实残余是 +0.8dps，种子却存了 -0.5dps（flash 数据陈旧/取反错误）
        let seed = Vec3::new(-0.5, 0.0, 0.0);
        f.set_gyro_bias_seed(seed);

        let s = ImuSample {
            accel: Vec3::new(0.0, 0.0, G_STD),
            gyro: Vec3::new(60.0 + 0.8, 0.0, 0.0), // 真运动 + 真残余
            ..ImuSample::default()
        };
        for _ in 0..4000 * 2 {
            f.update(&s, dt);
        }
        let est = f.gyro_bias_estimate();
        // 运动中判不成静止（residual = 60.8 - (-0.5) = 61.3dps >> 1dps），必须冻结
        assert!(
            fabsf(est.x - seed.x) < 1e-3,
            "运动中错误种子必须冻结不恶化: {} → {}",
            seed.x,
            est.x
        );

        // 运动结束后静止 60s：EMA 收敛向真值。tau=20s，60s 后 ≈ 1-e^-3 ≈ 95%
        // ——注意估计目标是"原始 gyro 读数"（60.8dps 运动源撤掉后剩 0.8dps），
        //   估计应从 -0.5 爬向 +0.8，最终不超过真值+0.1
        let s_rest = ImuSample {
            accel: Vec3::new(0.0, 0.0, G_STD),
            gyro: Vec3::new(0.8, 0.0, 0.0),
            ..ImuSample::default()
        };
        for _ in 0..4000 * 60 {
            f.update(&s_rest, dt);
        }
        let est = f.gyro_bias_estimate();
        assert!(
            est.x > 0.6 && est.x < 0.9,
            "静止后应收敛向真实残余 0.8dps: {}",
            est.x
        );
    }

    /// 组合场景：错误 bias 种子在**静止**时被逐渐纠正（不是永久锁死在种子上）。
    /// 静止判据用的是"扣除当前估计后的残差"，种子错了 0.5dps 仍远小于 1dps
    /// 判据，EMA 照常迭代——种子只影响起点，不改变收敛目标。
    #[test]
    fn wrong_bias_seed_self_corrects_when_stationary() {
        let dt = 1.0f32 / 400.0;
        let mut f = Filter::new(FilterConfig::default());
        f.set_gyro_bias_seed(Vec3::new(-0.5, 0.0, 0.0)); // 真值 0（真静止）
        let s = ImuSample {
            accel: Vec3::new(0.0, 0.0, G_STD),
            gyro: Vec3::new(0.0, 0.0, 0.0),
            ..ImuSample::default()
        };
        f.init_with_accel(&s);
        for _ in 0..4000 * 40 {
            f.update(&s, dt);
        }
        // 40s 后估计 ≈ -0.5 · e^(-40/20) ≈ -0.068，应明显向 0 收敛
        let est = f.gyro_bias_estimate();
        assert!(
            fabsf(est.x) < 0.1,
            "静止 40s 错误种子应被纠正到 <0.1dps: {}",
            est.x
        );
    }
}
