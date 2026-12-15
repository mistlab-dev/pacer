//! 定高：ToF 测距 + 加速度互补融合，PI 高度保持
//!
//! 为什么不是直接用 ToF：激光 50Hz、有量化噪声，单靠它做速度环会因为微分噪声炸掉；
//! 加速度短期准但会漂。所以照姿态滤波那套做互补：
//!   加速度二次积分给短期动态，ToF 给长期绝对高度。
//!
//! 量程按 VL53L1X 给（4 cm 盲区 ~ 4 m），换传感器只改常量。

use crate::imu_types::Vec3;
use crate::math_util::{clampf, cosf, deg2rad, sinf};

/// 重力加速度
pub const G: f32 = 9.81;

/// ToF 有效下限（mm）—— 低于这个是盲区
pub const TOF_MIN_MM: u16 = 40;
/// ToF 有效上限（mm）
pub const TOF_MAX_MM: u16 = 4000;
/// 超过这个偏差就当野值丢掉（m）
pub const TOF_OUTLIER_M: f32 = 1.0;
/// 连续丢帧多久判失效（s）
pub const TOF_TIMEOUT_S: f32 = 0.3;
/// #43 六审：ToF 差分速度窗口（s）——两帧有效 ToF 间隔超过此窗则
/// 不再更新差分速度（太旧差分噪声大）。

/// 竖直加速度限幅（m/s²）：正常飞行（含起降冲击）不会超过这个量级，
/// 超过基本是螺旋桨振动的毛刺直通积分，限掉防止 vz 被毛刺打飞。
pub const A_VERT_LIMIT: f32 = 8.0;
/// ToF 失效后 vz 向 0 衰减的时间常数（s）：盲积分会漂，让速度慢慢"信不过自己"
const VZ_DECAY_TAU_S: f32 = 0.5;
/// 悬停油门 EMA 时间常数（s）：比典型刹车/追逐瞬态（<0.5s）长得多，
/// 2s 窗口的均值在定高稳态时贴近真实悬停油门
pub const HOVER_EMA_TAU_S: f32 = 2.0;

/// 高度估计融合增益（1/s）
const K_Z: f32 = 8.0;
const K_VZ: f32 = 6.0;

/// 高度 / 垂直速度估计
#[derive(Debug, Clone, Copy, Default)]
pub struct AltitudeEstimator {
    /// 对地高度（m）
    pub z: f32,
    /// 垂直速度（m/s，向上为正）
    pub vz: f32,
    /// ToF 数据是否新鲜可用
    pub valid: bool,
    /// 是否已用第一帧 ToF 对齐
    pub initialized: bool,
    /// 距上次有效 ToF 的时间（s）
    pub since_tof: f32,
    /// 累计野值帧数
    pub outliers: u32,
}

impl AltitudeEstimator {
    pub fn new() -> Self {
        AltitudeEstimator {
            since_tof: TOF_TIMEOUT_S,
            ..Default::default()
        }
    }

    pub fn reset(&mut self) {
        *self = AltitudeEstimator::new();
    }

    /// 机体加速度 → 竖直方向线加速度（去除重力分量）
    ///
    /// 加速度计静止时读数在机体系为 `(-g·sin p, g·sin r·cos p, g·cos r·cos p)`，
    /// 也就是"上"方向在机体系的分量乘 g。这里把三轴读数点乘该单位向量投回竖直方向，再减 g。
    /// 只拿 z 轴乘 cos 是不对的：z 轴本身已经是 `g·cos r·cos p`，再乘一次就把 1g 削掉了。
    pub fn vertical_accel(accel: Vec3, roll_deg: f32, pitch_deg: f32) -> f32 {
        let r = deg2rad(roll_deg);
        let p = deg2rad(pitch_deg);
        let up = -accel.x * sinf(p) + accel.y * sinf(r) * cosf(p) + accel.z * cosf(r) * cosf(p);
        up - G
    }

    /// 推进一拍
    ///
    /// * `tof_mm` —— 本拍测距，`None` 表示没读到
    /// * `a_vert` —— 竖直线加速度（用 [`vertical_accel`] 算）
    pub fn update(&mut self, tof_mm: Option<u16>, a_vert: f32, dt: f32) {
        /* 预测：加速度积分。
         * a_vert 先限幅：振动毛刺直通二次积分会把 vz 打飞。
         * ToF 失效（超时）后加速度不再可信（z 也没法修正），vz 向 0 衰减，
         * 避免"盲积分漂移"在重新捕获 ToF 时产生大的假速度。 */
        let a = clampf(a_vert, -A_VERT_LIMIT, A_VERT_LIMIT);
        if dt > 0.0 {
            self.vz += a * dt;
            if !self.valid {
                let k = dt / VZ_DECAY_TAU_S;
                self.vz *= (1.0 - k).max(0.0);
            }
        }
        self.z += self.vz * dt;

        /* 修正：ToF 观测 */
        match tof_mm {
            Some(mm) if (TOF_MIN_MM..=TOF_MAX_MM).contains(&mm) => {
                let meas = mm as f32 / 1000.0;
                if !self.initialized {
                    self.z = meas;
                    self.vz = 0.0;
                    self.initialized = true;
                    self.valid = true;
                    self.since_tof = 0.0;
                } else if (meas - self.z).abs() <= TOF_OUTLIER_M {
                    let err = meas - self.z;
                    self.z += K_Z * err * dt;
                    self.vz += K_VZ * err * dt;
                    self.since_tof = 0.0;
                    self.valid = true;
                } else {
                    /* 野值：不参与修正，但也不算"丢帧"——传感器还在，只是这帧不可信 */
                    self.outliers = self.outliers.wrapping_add(1);
                }
            }
            _ => {
                self.since_tof += dt;
                if self.since_tof > TOF_TIMEOUT_S {
                    self.valid = false;
                }
            }
        }

        /* 防跑飞 */
        if self.z < 0.0 {
            self.z = 0.0;
            if self.vz < 0.0 {
                self.vz = 0.0;
            }
        }
        if self.z > 20.0 {
            self.z = 20.0;
        }
    }
}

/// 高度保持：位置 P → 目标垂直速度，速度 PI → 油门
///
/// 为什么串两级：直接"高度误差 → 油门"的单环，带宽一提就振荡——估计器的 z 自带
/// 0.1~0.2s 滞后，单环增益一大就被这个滞后顶成周期振荡（仿真里实测 0.2m 上下摆）。
/// 拆开后位置环是秒级慢环、速度环快一档，整定时只要速度环够阻尼，位置环就不会振。
#[derive(Debug, Clone, Copy)]
pub struct AltitudeHold {
    pub enabled: bool,
    /// 目标高度（m）
    pub target: f32,
    /// 位置环增益（1/s）：高度误差 → 目标垂直速度
    pub kp_pos: f32,
    /// 速度环增益（油门/(m/s)）
    pub kv: f32,
    /// 速度环积分增益（油门/(m·s)）
    pub ki: f32,
    /// 本拍给出的目标垂直速度（m/s）
    pub vz_target: f32,
    /// 积分项，用来吃掉真实悬停油门与标称值 0.5 的差
    pub integral: f32,
    /// 最后一拍油门输出，调试用
    pub output: f32,
    /// 悬停油门慢速估计（EMA，tau≈2s，throttle() 每拍更新）：
    /// 瞬时输出含刹车/追逐瞬态，长期平均才贴近真实悬停点（Betaflight
    /// hover throttle 学习同一思路）。c-wind 二审：失联等待无高度反馈
    /// 时以此为起步油门——不编造读数，用传感器尚有效时的信息。
    pub thr_ema: f32,
    /// 降落模式：true 时不做位置 P 环，目标高度以 LAND_RATE_MPS 匀速下压，
    /// vz_target 直接给设定点（PX4/Betaflight 式速度设定点跟踪）。
    /// 关键性质：切入时对既有 vz 不做特殊处理——它立刻成为速度环误差项，
    /// 由带限幅的闭环产生减速度，"低油门切入带爬升速度"由此被自然折下。
    pub landing: bool,
}

/// 目标垂直速度限幅（m/s）：定高只管高度，不允许它自己猛蹿
pub const VZ_TARGET_LIMIT: f32 = 0.6;

/// 闭环降落下降速度（m/s）：速度设定点式降落，目标高度以该速率匀速下压。
/// 对应 PX4 MPC_LAND_SPEED / Betaflight landingDescentRate 的角色。
pub use crate::config::CFG_LAND_RATE_MPS as LAND_RATE_MPS;
/// 触地判定高度（m）：ToF 有效时，估计高度低于该值且在下降即判触地
pub const LAND_TOUCHDOWN_M: f32 = 0.10;

impl Default for AltitudeHold {
    fn default() -> Self {
        Self::new()
    }
}

impl AltitudeHold {
    pub fn new() -> Self {
        AltitudeHold {
            enabled: false,
            target: 0.0,
            kp_pos: 0.9,
            kv: 0.15,
            ki: 0.6,
            vz_target: 0.0,
            integral: 0.0,
            output: 0.0,
            thr_ema: 0.0,
            landing: false,
        }
    }

    /// 锁定在当前高度
    pub fn engage(&mut self, z: f32) {
        self.target = z;
        self.integral = 0.0;
        self.vz_target = 0.0;
        self.landing = false;
        self.enabled = true;
    }

    /// 进入闭环降落：目标高度定格当前值，之后每拍以 LAND_RATE_MPS 下压。
    /// 复用定高的速度 PI——这就是"降落=速度设定点跟踪"的实现形态。
    pub fn start_landing(&mut self, z: f32) {
        self.target = z;
        self.integral = 0.0;
        self.vz_target = 0.0;
        self.landing = true;
        self.enabled = true;
    }

    pub fn disengage(&mut self) {
        self.enabled = false;
        self.integral = 0.0;
        self.vz_target = 0.0;
        self.output = 0.0;
        self.landing = false;
    }

    /// 给目标高度加减（摇杆微调）
    pub fn nudge(&mut self, delta_m: f32) {
        self.target = (self.target + delta_m).clamp(0.15, 6.0);
    }

    /// 算这一拍的油门
    pub fn throttle(&mut self, z: f32, vz: f32, dt: f32) -> f32 {
        /* 位置环：高度误差 → 目标垂直速度 */
        let err = self.target - z;
        self.vz_target = if self.landing {
            /* 降落模式：目标高度以 LAND_RATE_MPS 匀速下压，速度设定点
             * 直接给 -LAND_RATE_MPS。设定点跳变（切入瞬间）由速度环的
             * 限幅+积分连续性吸收——与 PX4 jerk 平滑器同一角色。 */
            self.target = (self.target - LAND_RATE_MPS * dt).max(0.0);
            -LAND_RATE_MPS
        } else {
            clampf(self.kp_pos * err, -VZ_TARGET_LIMIT, VZ_TARGET_LIMIT)
        };
        /* 速度环：PI → 油门 */
        let ev = self.vz_target - vz;
        self.integral = (self.integral + self.ki * ev * dt).clamp(-0.30, 0.30);
        let out = crate::config::CFG_HOVER_THROTTLE + self.kv * ev + self.integral;
        self.output = out.clamp(0.05, 0.95);
        /* 悬停油门 EMA：只在悬停稳态（|vz| 误差小且非降落）更新，
         * 刹车/追逐瞬态不参与平均——失联后无高度反馈时以此为准
         * （Betaflight hover throttle 学习同思路：长期稳态均值才贴近
         * 真实悬停点）。tau=2s。 */
        if !self.landing && self.vz_target.abs() < 0.10 && vz.abs() < 0.30 {
            let k = dt / HOVER_EMA_TAU_S;
            self.thr_ema = if self.thr_ema <= 0.0 {
                self.output
            } else {
                self.thr_ema + (self.output - self.thr_ema) * k.min(1.0)
            };
        }
        self.output
    }
}

/// #43 四审（c-wind）：无高度反馈的失联等待——**盲竖直速度估计 +
/// 油门速度伺服**。三审的"a_vert 阈值探索"被验收证伪：停止阈值
/// CFG_NO_TOF_TRIM_A_THR=-0.15 意味着稳态恒定欠推力 0.15 m/s²，
/// 有阻尼时 0.15~0.20 m/s 匀速掉高直到落地；下探限幅 0.06 又消不掉
/// 巡航期积累的爬升速度（关阻尼实测爬到 40.17m）。根本缺陷：纯 IMU
/// 下匀速运动不可观测没错，但**竖直速度并非完全不可估**——起飞瞬间
/// 是可观测锚点（地面 vz=0），从起飞起对 a_vert 低通后积分即可跟踪
/// 真实 vz（误差 = 噪声随机游走，低通后有界）。有了速度估计就能做
/// 速度伺服：驱动估计 vz → 0，阻尼开/关都收敛到悬停，不爬升也
/// 不落地。参数在 config.rs（CFG_NO_TOF_*）。
///
/// 不编造高度读数：只用 IMU 的竖直加速度，位置/ToF 一概不用。
#[derive(Debug, Clone, Copy)]
pub struct BlindVz {
    /// 盲竖直速度估计（m/s，向上为正）
    pub vz: f32,
    /// a_vert 一阶低通状态（m/s²）
    a_lpf: f32,
    /// 低通是否已初始化（首帧锚定，防从 0 爬）
    lpf_init: bool,
    /// 低通系数（临时诊断可配，跑完删回 const；默认 0.04）
    pub beta: f32,
    /// 锚定后 raw 直积窗剩余拍数（起飞/交接锚点后动态大、低通滞后
    /// 会造成 τ·Δa 的积分损失——实测起飞 ramp 损失 0.12m/s 永久
    /// 污染盲 vz。锚定后 2s 内 β=1 直积（2s 随机游走 σ=0.0035m/s
    /// 可忽略），窗后恢复默认 β）。
    fast_ticks: u32,
}

/// a_vert 低通截止对应的每拍系数（一阶 IIR，400Hz 下 β=0.08 ≈ 5Hz
/// 截止）：螺旋桨振动远高于此被压掉，机体竖直动态（<2Hz）保留。
/// β 越小积分随机游走越慢（σ_vz ≈ σ_a·√(dt/β) 有界），但相位滞后
/// 越大——伺服增益必须与之匹配。
/// 临时诊断（跑完删）：β 提为字段级可配（默认 0.04 不变），供实验 bin 切换
pub const BLIND_A_LPF_BETA_DEFAULT: f32 = 0.04;
/// 盲 vz 限幅（m/s）：积分漂移的最终防线。真实等待期 vz 不会超过
/// 巡航爬升量级（<3 m/s），估计值超限即认为漂移失控。
const BLIND_VZ_LIMIT: f32 = 4.0;

impl BlindVz {
    pub fn new() -> Self {
        Default::default()
    }

    /// 推进一拍。`a_vert` 为竖直线加速度（同 AltitudeEstimator 口径）。
    /// 低通先行：原始 a_vert 每拍 ±0.05 m/s² 噪声直通积分 = 随机游走
    /// 无界；低通后噪声被压掉，随机游走有界。
    pub fn update(&mut self, a_vert: f32, dt: f32) {
        // 刹停段（raw 直积）不加限幅：真实刹车减速度可达 2g（>8m/s²），
        // 限幅会把盲积分少算一截（实测低估 0.06m/s），限幅只在大噪声
        // 低通模式下防毛刺。
        let lim = if self.beta >= 1.0 { 4.0 * A_VERT_LIMIT } else { A_VERT_LIMIT };
        let a = clampf(a_vert, -lim, lim);
        if !self.lpf_init {
            self.a_lpf = a;
            self.lpf_init = true;
        } else {
            let beta = if self.fast_ticks > 0 { 1.0 } else { self.beta };
            self.a_lpf += (a - self.a_lpf) * beta;
        }
        if self.fast_ticks > 0 {
            self.fast_ticks -= 1;
        }
        self.vz += self.a_lpf * dt;
        self.vz = clampf(self.vz, -BLIND_VZ_LIMIT, BLIND_VZ_LIMIT);
    }

    /// 软锚定（每拍维护用）：只覆盖 vz，**不动低通状态**（a_lpf/
    /// lpf_init/fast_ticks 保留）——硬锚每拍重置 fast 窗会让 β=1 直积
    /// 永续重启、噪声直灌积分；软锚下盲 vz 跟随观测，积分状态保持
    /// 连续，交接（ToF 失效）后从连续的积分状态自然接管。
    pub fn anchor_soft(&mut self, vz_now: f32) {
        self.vz = clampf(vz_now, -BLIND_VZ_LIMIT, BLIND_VZ_LIMIT);
    }

    /// 锚定：当前真实 vz 已知（起飞离地瞬间 vz≈0、触地 vz=0）。
    /// 低通**重新首帧锚定**（lpf_init=false）：下一拍 a_lpf=a 直接
    /// 赋值无起步滞后。设 a_lpf=0 会让起飞段积分损失 a·τ≈0.06m/s
    /// 的速度（0.98m/s² × 62ms），交接时残差永久污染盲 vz。
    pub fn anchor(&mut self, vz_now: f32) {
        self.vz = vz_now;
        self.a_lpf = 0.0;
        self.lpf_init = false;
        // 锚定后 2s raw 直积窗（400Hz×2s=800 拍）：锚点常落在动态大
        // 的时刻（起飞油门跳变/失联交接），低通起步滞后造成 τ·Δa
        // 积分损失（实测 0.12m/s）；窗内 σ 随机游走 0.0035m/s 可忽略。
        self.fast_ticks = 800;
    }

    /// 超前估计（#43 六审刹停段用）：低通对 a 的相位滞后在稳态下
    /// 等价于 vz 估计滞后 τ·a，τ=1/(β·f_s)。vz_now ≈ vz + a_lpf·τ。
    /// 稳态时 a_lpf≈a_raw，用它补偿"减速过程中冻结油门"留下的残速
    /// （实测关阻尼旋翼无阻尼时残速 −0.143m/s 会把高度匀速吃掉）。
    pub fn vz_lead(&self) -> f32 {
        let fs = 400.0; // 控制节拍（与 A_LPF 系数口径一致）
        let tau = 1.0 / (self.beta.max(0.001) * fs);
        clampf(
            self.vz + self.a_lpf * tau,
            -BLIND_VZ_LIMIT,
            BLIND_VZ_LIMIT,
        )
    }

    /// 视野打开/关闭 a 低通（#43 六审刹停段用）：刹停是剧烈减速过程，
    /// 低通（β=0.04，τ≈62ms）在减速段有积分滞后——实测冻结时刻真实
    /// vz=−0.14m/s 而盲估计 −0.008（0.13 偏差，关阻尼下被永久冻结→
    /// 匀速吃掉高度）。刹停段 1.5s 内关低通直积：随机游走
    /// σ_v=σ_a·√(dt·T)≈0.003m/s 可忽略，滞后归零。
    pub fn set_raw_integrate(&mut self, on: bool) {
        self.beta = if on { 1.0 } else { BLIND_A_LPF_BETA_DEFAULT };
    }

    /// 重置（落地/上电）：速度归零、低通状态清除，下拍重新锚定。
    pub fn reset(&mut self) {
        *self = BlindVz::new();
    }
}

impl Default for BlindVz {
    fn default() -> Self {
        BlindVz { vz: 0.0, a_lpf: 0.0, lpf_init: false, beta: BLIND_A_LPF_BETA_DEFAULT, fast_ticks: 0 }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn feed(e: &mut AltitudeEstimator, tof_mm: Option<u16>, a: f32, ticks: u32) {
        for _ in 0..ticks {
            e.update(tof_mm, a, 0.0025);
        }
    }

    /// 机体倾斜时加速度计各轴分量按真实重力分配，投回竖直后必须仍为 0
    fn level_accel(roll: f32, pitch: f32) -> Vec3 {
        let r = deg2rad(roll);
        let p = deg2rad(pitch);
        Vec3::new(-G * sinf(p), G * sinf(r) * cosf(p), G * cosf(r) * cosf(p))
    }

    #[test]
    fn vertical_accel_removes_gravity() {
        let a = AltitudeEstimator::vertical_accel(Vec3::new(0.0, 0.0, G), 0.0, 0.0);
        assert!(a.abs() < 0.01, "静止时应为 0，实际 {}", a);
        for (roll, pitch) in [(30.0, 0.0), (0.0, 25.0), (-20.0, 35.0)] {
            let a = AltitudeEstimator::vertical_accel(level_accel(roll, pitch), roll, pitch);
            assert!(a.abs() < 0.02, "倾斜静止应为 0，实际 {}", a);
        }
        // 真爬升 2 m/s²：读数 = 静止读数 + 竖直加速度在机体系的分量
        let mut acc = level_accel(0.0, 0.0);
        acc.z += 2.0;
        let a = AltitudeEstimator::vertical_accel(acc, 0.0, 0.0);
        assert!((a - 2.0).abs() < 0.02, "应解出 2 m/s²，实际 {}", a);
    }

    #[test]
    fn estimator_locks_onto_tof() {
        let mut e = AltitudeEstimator::new();
        feed(&mut e, Some(1000), 0.0, 2);
        assert!(e.initialized);
        assert!((e.z - 1.0).abs() < 0.01);
        assert!(e.valid);
    }

    #[test]
    fn estimator_follows_constant_accel() {
        let mut e = AltitudeEstimator::new();
        feed(&mut e, Some(1000), 0.0, 40);
        // 持续 1 m/s² 上加速 → 速度应该涨起来，高度也被 ToF 拉住
        for _ in 0..400 {
            e.update(Some(((e.z) * 1000.0) as u16), 1.0, 0.0025);
        }
        assert!(e.vz > 0.3, "速度应积起来，实际 {}", e.vz);
    }

    #[test]
    fn estimator_rejects_outlier() {
        let mut e = AltitudeEstimator::new();
        feed(&mut e, Some(1000), 0.0, 400);
        let before = e.z;
        // 一帧 2.5m 的野值（比如打到窗外的墙）
        feed(&mut e, Some(2500), 0.0, 1);
        assert!((e.z - before).abs() < 0.05, "野值不该拉动高度 {}", e.z);
        assert_eq!(e.outliers, 1);
        assert!(e.valid, "野值不算丢帧");
    }

    #[test]
    fn estimator_goes_invalid_after_dropout() {
        let mut e = AltitudeEstimator::new();
        feed(&mut e, Some(1000), 0.0, 100);
        assert!(e.valid);
        feed(&mut e, None, 0.0, 80); // 0.2s
        assert!(e.valid, "0.2s 内还算新鲜");
        feed(&mut e, None, 0.0, 80); // 再 0.2s
        assert!(!e.valid, "超过 0.3s 应判失效");
    }

    #[test]
    fn estimator_ignores_out_of_range() {
        let mut e = AltitudeEstimator::new();
        feed(&mut e, Some(10), 0.0, 10); // 盲区内
        assert!(!e.initialized, "盲区数据不该初始化");
    }

    /// 一阶竖直模型：推力直接映射成加速度，验证闭环能收敛且不振荡
    #[test]
    fn hold_converges_on_simple_plant() {
        let mut h = AltitudeHold::new();
        let mut e = AltitudeEstimator::new();
        let mut z = 1.0f32;
        let mut vz = 0.0f32;
        h.engage(z);
        h.nudge(0.5); // 目标 1.5m
        let dt = 0.0025;
        for _ in 0..8000 {
            let thr = h.throttle(z, vz, dt);
            // 悬停油门 0.62，推力偏差按 2g 折算
            let a = (thr - 0.62) * 2.0 * G;
            vz += a * dt;
            z += vz * dt;
            e.update(Some((z * 1000.0) as u16), 0.0, dt);
        }
        assert!((z - 1.5).abs() < 0.06, "应稳定在 1.5m，实际 {}", z);
        assert!(vz.abs() < 0.15, "末速度应接近 0，实际 {}", vz);
    }

    #[test]
    fn hold_output_is_clamped() {
        let mut h = AltitudeHold::new();
        h.engage(0.5);
        // 目标远高于当前 → 输出不能超过 0.95
        assert!(h.throttle(0.0, 0.0, 0.0025) <= 0.95);
        // 目标远低于当前 → 不能低于 0.05
        h.target = 0.0;
        assert!(h.throttle(10.0, 0.0, 0.0025) >= 0.05);
    }

    /// a_vert 限幅：振动毛刺（±50 m/s²）直通积分不应把 vz 打飞。
    /// ToF 有效时融合会把误差拉回来，这里对比开/关限幅后的速度峰值。
    #[test]
    fn vertical_accel_spike_is_clamped() {
        let mut e = AltitudeEstimator::new();
        feed(&mut e, Some(1000), 0.0, 400);
        // 一帧 50 m/s² 的毛刺（电机振动/碰撞尖峰）
        feed(&mut e, Some(1000), 50.0, 1);
        // 限幅后 vz 最多被推 8 m/s² × 2.5ms = 0.02 m/s
        assert!(
            e.vz.abs() <= A_VERT_LIMIT * 0.0025 + 0.01,
            "毛刺不应把 vz 打飞: {}",
            e.vz
        );
    }

    /// ToF 失效后 vz 向 0 衰减：盲积分会漂，失效期间速度应逐渐衰减而不是持续增长。
    #[test]
    fn vz_decays_after_tof_dropout() {
        let mut e = AltitudeEstimator::new();
        feed(&mut e, Some(1000), 0.0, 400);
        // 先积起一个速度
        feed(&mut e, Some(1000), 2.0, 200); // 0.5s × 2 m/s²
        assert!(e.vz > 0.5);
        // ToF 消失，同加速度继续喂 → vz 不应无界增长。
        // 失效后衰减与积分平衡：稳态 vz ≈ a·tau = 2×0.5 = 1.0（有界），
        // 没有衰减的话 2.5s 会积到 ~4.9。
        for _ in 0..800 {
            e.update(None, 2.0, 0.0025); // 2s，失效（>0.3s）后衰减
        }
        assert!(
            e.vz < 2.0 * VZ_DECAY_TAU_S + 0.3,
            "失效后 vz 应有界（≈a·tau）: {}",
            e.vz
        );
        // 撤掉加速度后应最终趋 0（不发散）
        feed(&mut e, None, 0.0, 1200); // 再 3s
        assert!(e.vz.abs() < 0.2, "撤掉加速度后 vz 应明显回落: {}", e.vz);
    }

    /// ToF 有效时限幅不影响正常动态：2 m/s² 的真实加速仍应正常积分。
    #[test]
    fn normal_accel_not_clamped() {
        let mut e = AltitudeEstimator::new();
        feed(&mut e, Some(1000), 0.0, 40);
        for _ in 0..400 {
            e.update(Some(((e.z) * 1000.0) as u16), 2.0, 0.0025);
        }
        assert!(e.vz > 0.4, "正常 2 m/s² 不应被限幅影响，实际 vz={}", e.vz);
    }

    /// 闭环降落核心性质：带爬升速度切入，油门应立即低于悬停产生减速度，
    /// 而不是像旧开环方案那样从悬停油门起步、爬升速度原样保持。
    #[test]
    fn landing_engage_with_climb_speed_brakes() {
        let mut h = AltitudeHold::new();
        // 切入瞬间：1.2m 高度、+1.0 m/s 爬升
        h.start_landing(1.2);
        let thr = h.throttle(1.2, 1.0, 0.0025);
        assert!(
            thr < crate::config::CFG_HOVER_THROTTLE - 0.05,
            "带爬升速度切入应立刻给出低油门刹车，实际 {}",
            thr
        );
        // 目标高度以 LAND_RATE_MPS 下压
        assert!(h.target < 1.2, "目标高度应开始下压");
    }

    /// 闭环降落全程：一阶竖直 plant，切入带 +1 m/s 爬升 → 减速 → 匀速
    /// 下降 → 触地。全程高度不得高于切入高度（旧 bug 是冲高十几米）。
    #[test]
    fn landing_closed_loop_no_overshoot() {
        let mut h = AltitudeHold::new();
        let z0 = 1.2f32;
        let mut z = z0;
        let mut vz = 1.0f32; // 切入时带爬升速度
        h.start_landing(z0);
        let dt = 0.0025;
        let mut peak = z;
        let mut landed_at = None;
        for i in 0..12000 {
            let thr = h.throttle(z, vz, dt);
            let a = (thr - 0.62) * 2.0 * G;
            vz += a * dt;
            z += vz * dt;
            if z > peak {
                peak = z;
            }
            if z <= 0.0 {
                landed_at = Some(i as f32 * dt);
                break;
            }
        }
        assert!(landed_at.is_some(), "应在 30s 内落地");
        assert!(
            peak < z0 + 0.5,
            "带爬升切入冲高应有界（<0.5m，旧 bug 冲 14m），峰值 {}",
            peak
        );
        // 落地时长合理：减速 ~1s + 1.2m/0.5m/s ≈ 2.4s + 余量
        let t = landed_at.unwrap();
        assert!(t > 1.0 && t < 8.0, "落地用时 {:.2}s 不合理", t);
    }

    /// #43 四审：盲 vz 跟踪——起飞锚定后对持续加速度积分应跟上真实速度。
    fn fake_loop(thrust_bias: f32, damping: Option<f32>, secs: f32) -> (f32, f32, f32) {
        // 一阶竖直 plant：vz += (thr_bias*2g - damping*vz)*dt
        // BlindVz 从真实加速度积分；返回 (末真实vz, 末盲vz, 估计误差)
        let mut bv = BlindVz::new();
        bv.anchor(0.0);
        let mut vz = 0.0f32;
        let dt = 0.0025;
        let n = (secs / dt) as u32;
        for _ in 0..n {
            let a = thrust_bias * 2.0 * G
                - damping.map(|d| vz * d).unwrap_or(0.0);
            vz += a * dt;
            // 喂带小噪声的 a_vert（±0.05 均匀噪声会破坏确定性，用固定
            // 偏置 0.03 模拟加速度计零偏——真机必然有）
            bv.update(a + 0.03, dt);
        }
        (vz, bv.vz, bv.vz - vz)
    }

    #[test]
    fn blind_vz_tracks_with_damping() {
        // 阻尼开：恒定 0.1 油门欠推力 → 真实 vz 收敛到 -0.1·2g/1.0 =
        // -1.96 m/s。开环积分误差 = 零偏 0.03×20s = 0.6 m/s——这正是
        // 伺服环存在的意义：control.rs 的速度伺服用积分项把零偏吃掉
        // （闭环稳定性/稳态误差在 control 层测试，见
        // lostlink_no_tof_vz_servo_converges）。这里只断言开环误差有界
        // （零偏线性增长），证明"积分漂移"不是发散而是可控量。
        let (vz, est, err) = fake_loop(-0.10, Some(1.0), 20.0);
        assert!(vz < -1.0, "真实 vz 应为明显下降: {}", vz);
        assert!(
            err.abs() < 1.0,
            "开环 20s 零偏漂移应 <1.0 m/s（伺服会进一步修正）: 真 {} 估 {}",
            vz,
            est
        );
    }

    #[test]
    fn blind_vz_tracks_without_damping() {
        // 阻尼关：匀速爬升（a≈0）阶段盲 vz 必须记住已积累的速度——
        // 这正是 c-wind 指出"匀速爬不可观测"时，锚点+积分的价值所在
        let (vz, est, err) = fake_loop(0.01, None, 20.0);
        assert!(vz > 1.0, "关阻尼下 0.01 油门偏差 20s 应积出明显速度: {}", vz);
        assert!(
            err.abs() < 0.5,
            "关阻尼时盲 vz 误差应 <0.5 m/s: 真 {} 估 {}",
            vz,
            est
        );
    }

    #[test]
    fn blind_vz_noise_walk_is_bounded() {
        // 纯噪声（a≈0 带固定偏置）30s：随机游走有界，不允许漂出 1 m/s
        let mut bv = BlindVz::new();
        bv.anchor(0.0);
        for i in 0..12000 {
            // 伪随机 ±0.05 交替（确定性），均值≈偏置 0.02
            let n = if i % 2 == 0 { 0.07 } else { -0.03 };
            bv.update(n, 0.0025);
        }
        assert!(
            bv.vz.abs() < 1.0,
            "噪声+零偏 30s 随机游走应有界: {}",
            bv.vz
        );
    }

    #[test]
    fn blind_vz_anchor_resets() {
        let mut bv = BlindVz::new();
        bv.update(2.0, 0.0025);
        bv.anchor(-1.5);
        assert!((bv.vz - (-1.5)).abs() < 1e-6);
        // 锚定后低通状态清零，静止 2s 估计不应明显漂离锚点
        for _ in 0..800 {
            bv.update(0.0, 0.0025);
        }
        assert!(
            (bv.vz - (-1.5)).abs() < 0.1,
            "锚定后静止漂移应 <0.1 m/s: {}",
            bv.vz
        );
    }
}