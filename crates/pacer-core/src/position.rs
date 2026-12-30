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

/// #79 复验五（产品第 1 条）：位置环速度设定点低通时间常数（s）。
/// 逐帧独立的 ±1.5m 定位噪声会让位置 P 项逐帧产生 ±1.5 m/s 的假速
/// 度设定点（→ ±15° 目标倾角抖动），控制器照单全收时真实位置被噪声
/// 驱动着随机游走（产品复验：官方 20 种子贴线 2.48m、未挑选种子
/// 最大 2.9m 超限）。对**速度设定点**（限幅后、与速度反馈相减前）做
/// 一阶低通：独立噪声在低通后大幅对消（400Hz 下残差 ~√(dt/2τ)≈
/// 1/20），真实位置误差（慢变）几乎无衰减地保留；速度反馈本身不经
/// 此滤波——对真实运动的阻尼响应保持全带宽。τ=0.6s（CI 实测 0.5s
/// 时未挑选种子 5Hz 仍有 1/120 贴线 2.52m，0.6s 后余量恢复）；位置
/// 环收敛多 ~0.6s 滞后，由冷启动直通（见 update() 注释）补偿返航
/// 起步段，rth_boundary_full 等 10s 收敛窗不受影响。
pub const CFG_POS_VSP_TAU_S: f32 = 0.5;

/// #79 复验五：innovation 门控的直通门限（m）。位置反馈相对「上帧
/// 反馈 + 速度反馈外推」的跳变超过此值 → 判为逐帧独立噪声的帧沿跳
/// 变（物理上不可能的真实运动：真实帧沿变化 ≤ CFG_POS_VEL_MAX_MPS
/// ×帧距 = 2.0×0.2s = 0.4m @5Hz / 0.2m @10Hz），速度设定点走低通；
/// ≤ 此值 → 直通（真实运动/静止，返航真值反馈全程直通无滞后）。
/// 门限 0.5m 在两种帧率下都落在「真实 ≤0.4 / 噪声 ~1.5–2.1」之间。
pub const CFG_POS_INNOV_DIRECT_M: f32 = 0.5;

/// 水平位置保持/朝目标飞行的两级控制器
///
/// 输出直接是目标 roll/pitch 角（度），调用方喂给 AttitudeCtrl
/// （折算杆量 = 角度 / CFG_QUAD_MAX_ANGLE）。
#[derive(Debug, Clone)]
pub struct PosHoldCtrl {
    /// 锁定的目标位置（世界系，m）；None = 未锁定
    pub target: Option<(f32, f32)>,
    /// #79 复验五：速度设定点低通状态（世界系 vx/vy m/s）。update()
    /// 以固定控制拍频调用（CFG_CONTROL_DT），一阶低通在此推进。
    /// Cell 保持 update(&self) 签名不变（调用方持 &self）。
    vsp_smooth: Cell<(f32, f32)>,
    /// #79 复验五：innovation 门控的预测位置（上帧反馈 + 速度反馈×
    /// 控制拍外推）。
    innov_pred: Cell<(f32, f32)>,
    /// #79 复验五：engage/disengage 后首拍直通（预测未建立）。
    innov_cold: Cell<bool>,
}

impl PosHoldCtrl {
    pub fn new() -> Self {
        PosHoldCtrl {
            target: None,
            vsp_smooth: Cell::new((0.0, 0.0)),
            innov_pred: Cell::new((0.0, 0.0)),
            innov_cold: Cell::new(true),
        }
    }

    /// 锁定当前位置为目标（进入定点）
    pub fn engage(&mut self, x: f32, y: f32) {
        self.target = Some((x, y));
        // 新目标从零设定点起步（不清会把上一段定点的低通残量带进新目标，
        // 产生一次指向旧目标的假输出）
        self.vsp_smooth.set((0.0, 0.0));
        // 首拍直通（预测位置未建立）
        self.innov_cold.set(true);
    }

    pub fn disengage(&mut self) {
        self.target = None;
        // 低通残量一并清零（下次 engage 从零起步）
        self.vsp_smooth.set((0.0, 0.0));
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

        /* 1. 位置误差 → 速度设定点（限幅） */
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

        /* 1.5 #79 复验五：速度设定点低通（CFG_POS_VSP_TAU_S），按
         * **位置反馈 innovation 门控**逐拍切换直通/平滑。
         *
         * 逐帧独立定位噪声的差分噪声（±1.5m/帧 → 位置 P 项 ±1.5 m/s
         * 假设定点 → ±15° 倾角抖动）会让真实位置被噪声驱动着随机游走
         * （产品复验：官方 20 种子贴线 2.48m、未挑选种子最大 2.9m）；
         * 但全程平滑又给返航等真实机动加纯滞后（CI 实测 τ=0.6 全程
         * 平滑时 rth_boundary_full 10s 末 0.75m 超标）。
         *
         * 门控判据：位置反馈相对「上帧反馈 + 速度反馈外推」的跳变
         *（innovation）。真实帧沿变化 ≤ CFG_POS_VEL_MAX_MPS×帧距
         *（5Hz 0.4m / 10Hz 0.2m，速度反馈≈真实速度）；逐帧独立噪声
         * 的帧沿跳变 ~1.5–2.1m——物理上不可能的真实运动。innovation
         * ≤ CFG_POS_INNOV_DIRECT_M（0.5m）→ 直通（真实运动/静止，返
         * 航全程真值反馈 innovation≈0 恒直通、无滞后）；> 0.5m → 平
         * 滑（噪声跳变被压制）。噪声帧沿泄漏直通的概率 ~2%（两帧独
         * 立噪声之差恰好小于门限），单帧踢腿在 ~τ 内衰减。
         * engage/disengage 后首拍（pred 未建立）直通。update() 恒由
         * 固定 400Hz 控制拍调用，dt 取 CFG_CONTROL_DT。 */
        let (px0, py0) = self.innov_pred.get();
        let innov_dx = pv.x - px0;
        let innov_dy = pv.y - py0;
        let innov = sqrtf(innov_dx * innov_dx + innov_dy * innov_dy);
        let (sx0, sy0) = self.vsp_smooth.get();
        let vsx_s;
        let vsy_s;
        if self.innov_cold.get() || innov <= CFG_POS_INNOV_DIRECT_M {
            // 直通：真实运动/静止/首拍
            vsx_s = vsp_x;
            vsy_s = vsp_y;
        } else {
            // 噪声跳变：平滑压制
            let alpha_vsp = CFG_CONTROL_DT / (CFG_POS_VSP_TAU_S + CFG_CONTROL_DT);
            vsx_s = sx0 + (vsp_x - sx0) * alpha_vsp;
            vsy_s = sy0 + (vsp_y - sy0) * alpha_vsp;
        }
        self.vsp_smooth.set((vsx_s, vsy_s));
        // 预测外推：锚定到当前反馈 + 速度反馈×控制拍（帧间 pv 不变 →
        // innovation≈0 恒直通；帧沿跳变才被门控捕获）
        self.innov_pred.set((pv.x + pv.vx * CFG_CONTROL_DT, pv.y + pv.vy * CFG_CONTROL_DT));
        self.innov_cold.set(false);
        let vsp_x = vsx_s;
        let vsp_y = vsy_s;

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
        // 速度设定点低通（#79 复验五）：反复推进到稳态后核对增益链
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
        // 冷启动直通：engage 后第一拍即全输出（返航切入时设定点本就
        // 是限幅满值，从 0 爬升会白丢起步行程）
        let mut c2 = PosHoldCtrl::new();
        c2.engage(1.0, 0.0);
        let (p_first, _) = c2.update(pv, 0.0, 30.0);
        assert!(
            (p_first.abs() - 10.0).abs() < 1e-3,
            "冷启动直通应让首拍即达稳态输出，got {}",
            p_first
        );
        // innovation 门控平滑：位置反馈跳变 1.0m（> CFG_POS_INNOV_
        // DIRECT_M=0.5，物理上不可能的真实运动 → 判噪声帧沿）后，输
        // 出按 τ=0.5s 缓慢逼近新稳态（首拍仍 ≈ 旧值 10°×0.995），而
        // 不是一拍跳到新稳态 0°；随后反馈静止（innovation≈0）→ 直通
        // 逐拍逼近。
        let pv2 = PosVel { x: 1.0, y: 0.0, vx: 0.0, vy: 0.0 };
        let (p_step, _) = c2.update(pv2, 0.0, 30.0);
        assert!(
            p_step.abs() > 9.0,
            "噪声帧沿（innovation 1.0m>0.5m）后首拍应被低通平滑（仍≈旧稳态），got {}",
            p_step
        );
        // 反向验证：真实运动量级的反馈变化（0.4m = 2m/s×0.2s 帧沿，
        // ≤ 门限）→ 直通，一拍到位
        let mut c3 = PosHoldCtrl::new();
        c3.engage(1.0, 0.0);
        let _ = c3.update(pv, 0.0, 30.0);
        let pv3 = PosVel { x: 0.4, y: 0.0, vx: 0.0, vy: 0.0 };
        let (p_real, _) = c3.update(pv3, 0.0, 30.0);
        assert!(
            (p_real.abs() - 6.0).abs() < 1e-3,
            "真实运动量级跳变（0.4m≤0.5m 门限）应直通一拍到位（误差 0.6m→6°），got {}",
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
