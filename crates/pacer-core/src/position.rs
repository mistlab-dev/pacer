//! 水平位置控制 (#17) — 返航的地基
//!
//! 架构参照 ArduPilot/PX4 的简化两级链：
//!   位置误差 P → 速度设定点（限幅） → 速度误差 P → 目标倾角（限幅）
//!
//! 只做软件层：输入是"当前位置/速度反馈"，来源（GPS/光流）由上层接，
//! 本模块不猜传感器、不接硬件。没有定位反馈时上层不启用（tof 失效
//! 交回手动的同一思路）。
//!
//! 坐标约定与 sim plant 一致：世界系 x/y 平面（NED 平面），yaw 为
//! 机体系 → 世界系的旋转角（度）。输出目标 roll/pitch（度，与
//! AttitudeCtrl Angle 模式同一符号约定），由调用方折算成杆量。

use crate::config::CFG_CONTROL_DT;
use crate::math_util::{clampf, cosf, deg2rad, sinf, sqrtf};
use core::cell::Cell;

/// 位置误差 → 速度设定点 的 P 增益（1/s）：误差 1m 想要 1m/s
pub const CFG_POS_P_TO_VEL: f32 = 1.0;
/// 水平速度设定点限幅（m/s）
pub const CFG_POS_VEL_MAX_MPS: f32 = 2.0;
/// 速度误差 → 目标倾角 的 P 增益（deg / (m/s)）：误差 1m/s 倾 10°
pub const CFG_POS_P_TO_TILT: f32 = 10.0;
/// 位置环目标倾角限幅（度），覆盖时不得超过机体安全 tilt_max
pub const CFG_POS_TILT_MAX_DEG: f32 = 20.0;
/// 速度死区（m/s）：小于该值不输出倾角，防悬停极限环抖动
pub const CFG_POS_VEL_DEADBAND: f32 = 0.08;

/// #79：位置差分速度的物理上限（m/s）。差分速度 = Δpos/Δt，来自
/// 相邻两帧定位坐标；机体物理上飞不过 ~2 m/s（CFG_POS_VEL_MAX_MPS），
/// 差分出更大"速度"只可能是定位噪声（带噪声 GPS 下相邻帧坐标差
/// 可达 ±3m，折算 ±30 m/s 的假速度尖峰，直通速度环会打出抖振）。
/// 本上限只削差分尖峰、不改真实运动（既有场景差分速度 ≤2 m/s 永不
/// 触及，数值逐位不变）；EMA 平滑照旧在其后。
pub const POS_DIFF_V_MAX_MPS: f32 = 4.0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PosVel {
    /// 世界系水平位置（m）
    pub x: f32,
    pub y: f32,
    /// 世界系水平速度（m/s）
    pub vx: f32,
    pub vy: f32,
}

/// #79 复验五：innovation 门控的直通门限（m）。位置反馈相对「信任
/// 位置 + 速度反馈外推」的跳变超过此值 → 判为逐帧独立噪声的帧沿跳
/// 变（物理上不可能的真实运动：真实帧沿变化 ≤ CFG_POS_VEL_MAX_MPS
/// ×帧距 = 2.0×0.2s = 0.4m @5Hz / 0.2m @10Hz），位置反馈走拒收分支；
/// ≤ 此值 → 接受（真实运动/静止，返航真值反馈全程接受零滞后）。
/// 门限 0.5m 在两种帧率下都落在「真实 ≤0.4 / 噪声 ~1.5–2.1」之间。
pub const CFG_POS_INNOV_DIRECT_M: f32 = 0.5;

/// #79 复验五：innovation 门控拒收分支的信任位置收敛时间常数（s）。
/// 噪声帧沿被拒后信任位置按此向测量缓慢收敛：τ=2.0s、帧距 0.2s →
/// 每噪声帧泄漏 ~9.5%×1.5m≈0.14m 且强相关，位置反馈噪声 ~0.05m 以
/// 下（原始 ±1.5m）；真实漂移仍被跟踪（不冻结），跟踪延迟 ~2s 由位
/// 置环 P 项消化（返航真值反馈全程接受、不受影响）。CI 实测 τ=1.5
/// 时未挑选种子 10Hz 仍有 1/120 贴线 2.51m。
pub const CFG_POS_REJECT_TAU_S: f32 = 2.0;

/// 水平位置保持/朝目标飞行的两级控制器
///
/// 输出直接是目标 roll/pitch 角（度），调用方喂给 AttitudeCtrl
/// （折算杆量 = 角度 / CFG_QUAD_MAX_ANGLE）。
#[derive(Debug, Clone)]
pub struct PosHoldCtrl {
    /// 锁定的目标位置（世界系，m）；None = 未锁定
    pub target: Option<(f32, f32)>,
    /// #79 复验五：innovation 门控的**信任反馈位置**（世界系 m）。
    /// 逐帧独立的定位噪声会让位置 P 项逐帧产生 ±1.5 m/s 的假设定点
    /// （→ ±15° 目标倾角抖动），控制器照单全收时真实位置被噪声驱动
    /// 着随机游走（产品复验：官方 20 种子贴线 2.48m、未挑选种子最大
    /// 2.9m 超限）。位置反馈按 innovation 门控更新：跳变 ≤
    /// CFG_POS_INNOV_DIRECT_M（真实帧沿 ≤ VEL_MAX×帧距=0.4m@5Hz）→
    /// 接受（真实运动/静止零延迟）；> 门限（噪声帧沿 ~1.5–2.1m，物
    /// 理上不可能的真实运动）→ 拒收，信任位置按
    /// CFG_POS_REJECT_TAU_S 缓慢收敛（噪声泄漏 ~12%/帧且强相关，位
    /// 置反馈噪声 ~0.05–0.1 m，比原始 ±1.5m 低一个量级以上）。返航
    /// 真值反馈全程接受、零滞后。
    /// Cell 保持 update(&self) 签名不变（调用方持 &self）。
    trust: Cell<(f32, f32)>,
    /// innovation 门控的预测位置（信任位置 + 速度反馈×控制拍外推）
    innov_pred: Cell<(f32, f32)>,
    /// engage/disengage 后首拍接受（预测未建立）
    innov_cold: Cell<bool>,
}

impl PosHoldCtrl {
    pub fn new() -> Self {
        PosHoldCtrl {
            target: None,
            trust: Cell::new((0.0, 0.0)),
            innov_pred: Cell::new((0.0, 0.0)),
            innov_cold: Cell::new(true),
        }
    }

    /// 锁定当前位置为目标（进入定点）
    pub fn engage(&mut self, x: f32, y: f32) {
        self.target = Some((x, y));
        // 信任位置在首拍重建（innov_cold）
        self.innov_cold.set(true);
    }

    pub fn disengage(&mut self) {
        self.target = None;
        self.innov_cold.set(true);
    }

    /// 目标倾角（度）。位置/速度反馈与 yaw 由调用方给。
    /// 返回 (target_pitch, target_roll)——与 AttitudeCtrl 同约定：
    /// pitch 正 = 机头上仰对应机体 -x 方向加速（见 sim plant 投影
    /// accel.x = −G·sin p，即 pitch 正产生世界系 x 负向加速，yaw=0）。
    pub fn update(&self, pv: PosVel, yaw_deg: f32, tilt_max: f32) -> (f32, f32) {
        let (tx, ty) = match self.target {
            Some(t) => t,
            None => return (0.0, 0.0),
        };

        /* 1. #79 复验五：位置反馈的 innovation 门控更新（替代复验四
         * 之前尝试的设定点低通——设定点平滑给返航等真实机动加纯滞后
         * （CI 实测 τ=0.6 全程平滑 rth_boundary_full 10s 末 0.75m 超
         * 标），且帧间拍会把平滑状态拉回原始值使压制失效）。
         *
         * 逐帧独立定位噪声的差分噪声（±1.5m/帧 → 位置 P 项 ±1.5 m/s
         * 假设定点 → ±15° 倾角抖动）会让真实位置被噪声驱动着随机游走
         * （产品复验：官方 20 种子贴线 2.48m、未挑选种子最大 2.9m）。
         * 门控判据：位置反馈相对「信任位置 + 速度反馈外推」的跳变。
         * 真实帧沿变化 ≤ CFG_POS_VEL_MAX_MPS×帧距（5Hz 0.4m / 10Hz
         * 0.2m，速度反馈≈真实速度）；逐帧独立噪声的帧沿跳变 ~1.5–
         * 2.1m——物理上不可能的真实运动。跳变 ≤
         * CFG_POS_INNOV_DIRECT_M（0.5m）→ 接受（真实运动/静止零延迟，
         * 返航真值反馈全程接受）；> 门限 → 拒收，信任位置按
         * CFG_POS_REJECT_TAU_S 缓慢收敛（噪声泄漏 ~12%/帧且强相关，
         * 位置反馈噪声比原始 ±1.5m 低一个量级以上）。update() 恒由
         * 固定 400Hz 控制拍调用，dt 取 CFG_CONTROL_DT。 */
        let (tx0, ty0) = self.trust.get();
        let (ppx, ppy) = self.innov_pred.get();
        let innov_dx = pv.x - ppx;
        let innov_dy = pv.y - ppy;
        let innov = sqrtf(innov_dx * innov_dx + innov_dy * innov_dy);
        let (nx, ny) = if self.innov_cold.get() || innov <= CFG_POS_INNOV_DIRECT_M {
            // 接受：真实运动/静止/首拍
            (pv.x, pv.y)
        } else {
            // 拒收：信任位置向测量缓慢收敛（不冻结——真实漂移仍被
            // 跟踪，噪声跳变被强衰减）
            let a_rj = CFG_CONTROL_DT / (CFG_POS_REJECT_TAU_S + CFG_CONTROL_DT);
            (tx0 + (pv.x - tx0) * a_rj, ty0 + (pv.y - ty0) * a_rj)
        };
        self.trust.set((nx, ny));
        self.innov_pred.set((nx + pv.vx * CFG_CONTROL_DT, ny + pv.vy * CFG_CONTROL_DT));
        self.innov_cold.set(false);
        let pv = PosVel { x: nx, y: ny, vx: pv.vx, vy: pv.vy };

        /* 2. 位置误差 → 速度设定点（限幅；用门控后的信任位置） */
        let ex = tx - pv.x;
        let ey = ty - pv.y;
        let mut vsp_x = CFG_POS_P_TO_VEL * ex;
        let mut vsp_y = CFG_POS_P_TO_VEL * ey;
        // 统一按速度向量限幅（不是逐轴，防斜向合成超速）
        let vsp_norm = sqrtf(vsp_x * vsp_x + vsp_y * vsp_y);
        if vsp_norm > CFG_POS_VEL_MAX_MPS {
            let k = CFG_POS_VEL_MAX_MPS / vsp_norm;
            vsp_x *= k;
            vsp_y *= k;
        }

        /* 2. 速度误差 → 目标加速度方向（世界系） */
        let dvx = vsp_x - pv.vx;
        let dvy = vsp_y - pv.vy;
        let dv_norm = sqrtf(dvx * dvx + dvy * dvy);

        /* 速度死区：到位即零输出，防极限环抖动 */
        if dv_norm < CFG_POS_VEL_DEADBAND {
            return (0.0, 0.0);
        }

        /* 3. 加速度需求 → 世界系目标倾角（小角近似 a ≈ G·tanθ），
         *    限幅后按 yaw 旋转到机体系输出 */
        let tilt_w = clampf(dv_norm * CFG_POS_P_TO_TILT, 0.0, tilt_max.min(CFG_POS_TILT_MAX_DEG));
        // 世界系水平加速方向（单位向量）
        let ax_w = dvx / dv_norm;
        let ay_w = dvy / dv_norm;
        // 世界 → 机体（逆 yaw 旋转）
        let (s, c) = (sinf(deg2rad(yaw_deg)), cosf(deg2rad(yaw_deg)));
        let ax_b = ax_w * c + ay_w * s;
        let ay_b = -ax_w * s + ay_w * c;
        // tilt_x = −sin p ≈ −p_rad → pitch 负角对应机体 +x 方向加速
        let pitch_deg = -tilt_w * ax_b;
        let roll_deg = tilt_w * ay_b;
        (pitch_deg, roll_deg)
    }
}

impl Default for PosHoldCtrl {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn disengaged_outputs_zero() {
        let c = PosHoldCtrl::new();
        let (p, r) = c.update(PosVel { x: 100.0, y: 100.0, vx: 5.0, vy: 5.0 }, 0.0, 30.0);
        assert_eq!((p, r), (0.0, 0.0));
    }

    #[test]
    fn yaw_zero_pitch_drives_toward_target() {
        let mut c = PosHoldCtrl::new();
        // 目标在 +x 方向 1m 处，静止悬停
        c.engage(1.0, 0.0);
        let pv = PosVel { x: 0.0, y: 0.0, vx: 0.0, vy: 0.0 };
        // innovation 门控（#79 复验五）：反馈静止 → 接受，稳态核对增益链
        let mut pitch = 0.0;
        let mut roll = 0.0;
        for _ in 0..4000 {
            let (p, r) = c.update(pv, 0.0, 30.0);
            pitch = p;
            roll = r;
        }
        // yaw=0 时世界 +x 加速 → 需要 pitch 负（机头下压朝前）
        assert!(pitch < 0.0, "yaw=0 目标在 +x 应给负 pitch，got {}", pitch);
        assert!(roll.abs() < 1e-4, "纯 x 方向误差不应给 roll，got {}", roll);
        // 增益链核对：误差 1m → vsp 1m/s → dv 1m/s → tilt 10°
        assert!((pitch.abs() - 10.0).abs() < 1e-3, "got {}", pitch);
        // 首拍即全输出（反馈接受零延迟，无设定点平滑）
        let mut c2 = PosHoldCtrl::new();
        c2.engage(1.0, 0.0);
        let (p_first, _) = c2.update(pv, 0.0, 30.0);
        assert!(
            (p_first.abs() - 10.0).abs() < 1e-3,
            "反馈接受应让首拍即达稳态输出，got {}",
            p_first
        );
        // 噪声帧沿拒收：反馈跳变 1.0m（> CFG_POS_INNOV_DIRECT_M=0.5，
        // 物理上不可能的真实运动）→ 信任位置按 τ=1.5s 缓慢收敛，首拍
        // 输出仍 ≈ 旧稳态（10°×0.9984），不是一拍跳到新稳态 0°
        let pv2 = PosVel { x: 1.0, y: 0.0, vx: 0.0, vy: 0.0 };
        let (p_step, _) = c2.update(pv2, 0.0, 30.0);
        assert!(
            p_step.abs() > 9.5,
            "噪声帧沿（innovation 1.0m>0.5m）应被拒收（输出仍≈旧稳态），got {}",
            p_step
        );
        // 真实运动量级的反馈变化（0.4m = 2m/s×0.2s 帧沿，≤ 门限）→
        // 接受，一拍到位
        let mut c3 = PosHoldCtrl::new();
        c3.engage(1.0, 0.0);
        let _ = c3.update(pv, 0.0, 30.0);
        let pv3 = PosVel { x: 0.4, y: 0.0, vx: 0.0, vy: 0.0 };
        let (p_real, _) = c3.update(pv3, 0.0, 30.0);
        assert!(
            (p_real.abs() - 6.0).abs() < 1e-3,
            "真实运动量级跳变（0.4m≤0.5m 门限）应接受一拍到位（误差 0.6m→6°），got {}",
            p_real
        );
    }

    #[test]
    fn yaw_rotates_output_to_body_frame() {
        let mut c = PosHoldCtrl::new();
        // 机头朝世界 +y（yaw=90°），目标在世界 +x 方向——
        // 机体右 = 世界 −x，+x 在机体左侧 → 左滚，roll 负
        c.engage(1.0, 0.0);
        let pv = PosVel { x: 0.0, y: 0.0, vx: 0.0, vy: 0.0 };
        let (mut pitch, mut roll) = (0.0, 0.0);
        for _ in 0..4000 {
            let (p, r) = c.update(pv, 90.0, 30.0);
            pitch = p;
            roll = r;
        }
        assert!(roll < 0.0, "yaw=90 目标在 +x（机体左侧）应给负 roll，got {}", roll);
        assert!(pitch.abs() < 1e-3, "got {}", pitch);
        // 反向验证：目标在机体正前方（世界 +y）→ pitch 负机头下压
        c.engage(0.0, 1.0);
        for _ in 0..4000 {
            let (p, r) = c.update(pv, 90.0, 30.0);
            pitch = p;
            roll = r;
        }
        assert!(pitch < 0.0, "got {}", pitch);
        assert!(roll.abs() < 1e-3, "got {}", roll);
    }

    #[test]
    fn velocity_setpoint_limited_by_norm_not_axis() {
        let mut c = PosHoldCtrl::new();
        // 对角误差 (3,3)：按向量限幅到 CFG_POS_VEL_MAX_MPS，
        // 逐轴限幅会得 (√2)·2.0 的合成速度（超 41%）
        c.engage(3.0, 3.0);
        let pv = PosVel { x: 0.0, y: 0.0, vx: 0.0, vy: 0.0 };
        let (mut pitch, mut roll) = (0.0, 0.0);
        for _ in 0..4000 {
            let (p, r) = c.update(pv, 0.0, 30.0);
            pitch = p;
            roll = r;
        }
        // vsp_norm = 2.0 → dv = 2.0 → tilt 20°，对角两轴各 20/√2
        let expect = 20.0 / 2.0f32.sqrt();
        assert!((pitch.abs() - expect).abs() < 1e-3, "got {}", pitch);
        assert!((roll.abs() - expect).abs() < 1e-3, "got {}", roll);
    }

    #[test]
    fn tilt_clamped_by_both_cfg_and_safety() {
        let mut c = PosHoldCtrl::new();
        // 巨大误差 + 安全限幅 5° → 输出不超过 5°（取两者较小）
        c.engage(100.0, 0.0);
        let pv = PosVel { x: 0.0, y: 0.0, vx: 0.0, vy: 0.0 };
        let mut pitch = 0.0;
        for _ in 0..4000 {
            let (p, _) = c.update(pv, 0.0, 5.0);
            pitch = p;
        }
        assert!((pitch.abs() - 5.0).abs() < 1e-3, "got {}", pitch);
    }

    #[test]
    fn deadband_stops_limit_cycle() {
        let mut c = PosHoldCtrl::new();
        c.engage(0.0, 0.0);
        // 已在目标点、速度为 0 → 零输出（不追历史误差抖动）
        let pv = PosVel { x: 0.0, y: 0.0, vx: 0.0, vy: 0.0 };
        assert_eq!(c.update(pv, 0.0, 30.0), (0.0, 0.0));
        // 低通收敛后仍为零（vsp 平滑状态在稳态=0 时不产生输出）
        for _ in 0..4000 {
            let out = c.update(pv, 0.0, 30.0);
            assert_eq!(out, (0.0, 0.0), "稳态零误差应恒零输出");
        }
    }
}
