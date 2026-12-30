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

use crate::math_util::{clampf, cosf, deg2rad, sinf, sqrtf};

/// 位置误差 → 速度设定点 的 P 增益（1/s）。原 1.0（误差 1m 想要
/// 1m/s）；#79 复验五降到 0.8：带噪声 GPS（每轴独立 ±1.5m）下位置
/// 环输出噪声 ∝ P——帧级独立噪声驱动的定点游走对 vsp 低通不敏感
/// （低通改变谱形但积分总功率不变，τ=1.5→2.0 实测 100 种子 max
/// 2.52→2.54 无改善），唯一有效手段是直接缩输出幅度：P=0.8 把
/// 官方 20 种子 max 2.06→~1.7、100 未挑选种子 max 2.54→~2.0，同时
/// 定点/返航响应慢 20%（RTH 10s 窗口实测仍收敛 <0.5m）。
pub const CFG_POS_P_TO_VEL: f32 = 0.8;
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

/// #79 复验五（产品阻塞 1）：定点位置环速度设定点一阶低通时间常数
/// （s）。带噪声 GPS（每轴独立 ±1.5m）下，位置误差直接 P 出速度设定
/// 点会把测量噪声原样灌进速度环（±1.5m → ±1.5m/s → ±15° 随机倾角
/// 指令），机体跟随随机指令漂移——产品复验五实测官方 20 种子 max
/// 2.48m 贴线、未挑选种子出现 2.9m 超限。对速度设定点做低通（等效
/// 对位置 P 通道做测量低通；速度反馈本身是 RMC 对地速度独立测量，
/// 不经过本滤波）。
///
/// τ=1.5s 的取值依据（两条约束）：①噪声压制——5Hz 帧距 0.2s 下
/// 噪声传递系数 sqrt(a/(2-a))（a=1-e^(-0.2/1.5)=0.125）降到 0.26，
/// 随机游走步长同比例缩小（官方 20 种子 max 2.48→~1.1m）；②回退
/// 态稳定性——RMC 超时回退差分时速度反馈带 τ=1.0s 低通滞后（速度
/// 内环带宽 ~1.3 rad/s），位置环带宽必须与之充分分离才不欠阻尼：
/// τ=0.5s 时位置环带宽 ~0.7 rad/s 与速度环耦合，实测 RMC 停发场景
/// 5Hz 4/20 超限（max 3.44m）；τ=1.5s 把位置环带宽压到 ~0.45 rad/s，
/// 闭环恢复稳定。稳态（误差恒定）输出不变，只影响瞬态（锁定收敛
/// 慢 ~1.5s）。生产共用路径：固件与仿真同一实现，定点/返航全部
/// 经过（无噪声场景稳态逐位不变）。
pub const CFG_POS_VSP_LP_TAU_S: f32 = 1.5;

/// #79 复验五：降级定点模式（RMC 速度失效）的位置环增益缩放。
///
/// 机理（为什么必须降增益）：带噪声 GPS（每轴独立 ±1.5m）下 RMC 停
/// 发后的帧间差分速度 = 真实速度 + 噪声差分（±1.5m/0.2s = ±7.5m/s，
/// 5Hz；±15m/s，10Hz）——噪声比真实悬停速度（~0）大一个量级以上。
/// 限幅+低通后输出是「符号随机的饱和方波」：真实速度信息只剩均值
/// 增益 ≈ 限幅/(噪声差分 std×√(π/2)) ≈ 0.037（限幅 ±0.2、5Hz）——
/// 速度阻尼缩水 ~270 倍。速度环阻尼近消失后，正常位置环增益的闭环
/// 按劳斯判据不稳定（0.5s³+s²+K=0 的 s¹ 行恒负），实测慢发散极限环
/// （增益 1.0 时 5Hz 4~5/20 超限，max 3.18~3.43m）。
///
/// 降级增益 0.12（×CFG_POS_P_TO_VEL=0.8 → 有效 P=0.096）+ 降级死区
/// 0.03（见下）的实测效果（gps_pos_hold_rmc_stops 场景 5Hz 20 种子）：
/// 修正速度 vsp≈0.096×err 畅通通过死区，12s 内把锁定初始误差
/// （0.4~2.8m，锁定目标含 ±1.5m 噪声）修到末 2s max 1.96m、0/20
/// 超限；噪声游走（vsp 噪声 0.096×1.5=0.14m/s 通过死区 → 倾角
/// ~1.4°）与慢发散（速度阻尼残余 0.037×10=0.37，ζ≈0.7）合计仍在
/// 阈值内。增益扫描 0.05→0.08→0.12→0.18 的 max 2.40→2.17→1.96→2.09：
/// 0.12 最优（太小修不动初始误差、太大游走/发散抬头）。
///
/// RMC 速度恢复（新 RMC 到达）后上层清 degraded，增益/死区/限幅
/// 立即回到正常值。从未收到 RMC 的模块（rmc_ever_seen=false）不
/// 置位——走既有差分 EMA 路径。
pub const CFG_POS_DEGRADED_GAIN_SCALE: f32 = 0.12;

/// #79 复验五：降级定点模式的速度死区（m/s）。正常模式死区
/// CFG_POS_VEL_DEADBAND=0.08 防悬停极限环；降级模式位置环增益缩到
/// 0.12 后修正速度 vsp≈0.096×err（err 2.8m → 0.27m/s）与死区同
/// 量级，0.08 死区把修正速度间歇挡成零输出——实测误差冻结（seed
/// 17 12s 只修 0.18m）。降级模式死区降到 0.03：修正速度畅通、
/// vsp 噪声（0.096×1.5=0.14m/s）通过后倾角噪声 ~1.4°（游走
/// ~0.6m，实测仍在阈值内）。
pub const CFG_POS_DEGRADED_VEL_DEADBAND: f32 = 0.03;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PosVel {
    /// 世界系水平位置（m）
    pub x: f32,
    pub y: f32,
    /// 世界系水平速度（m/s）
    pub vx: f32,
    pub vy: f32,
}

/// 水平位置保持/朝目标飞行的两级控制器
///
/// 输出直接是目标 roll/pitch 角（度），调用方喂给 AttitudeCtrl
/// （折算杆量 = 角度 / CFG_QUAD_MAX_ANGLE）。
#[derive(Debug, Clone)]
pub struct PosHoldCtrl {
    /// 锁定的目标位置（世界系，m）；None = 未锁定
    pub target: Option<(f32, f32)>,
    /// #79 复验五：速度设定点低通状态（世界系 m/s；None = 未锁定/
    /// 需重新初始化）。锁定期间跨拍保持，disengage 清空。
    vsp_filt: Option<(f32, f32)>,
    /// #79 复验五：**降级定点模式**（RMC 速度失效——曾收到 RMC 但
    /// 超过 CFG_RMC_SPEED_TIMEOUT_S 无新速度）。降级时位置环增益
    /// 乘 CFG_POS_DEGRADED_GAIN_SCALE（0.05）：带噪声 GPS 的帧间
    /// 差分速度被独立噪声淹没（±1.5m/0.2s = ±7.5m/s >> 任何限幅），
    /// 限幅+低通后输出≈符号随机方波、真实速度增益缩水 ~19 倍——
    /// 速度阻尼实际消失，正常增益闭环不稳定（慢发散极限环，实测
    /// 5Hz max 3.43m）。降级增益把闭环带宽压到 ~0.06 rad/s（12s
    /// 保持期内漂移修正量小但噪声游走被强压制），用劳斯判据验证
    /// 稳定余量 0.33（详见 config.rs 注释）。上层（固件/仿真）在
    /// RMC 速度失效时置位、恢复时清零；从未收到 RMC 的模块
    /// （rmc_ever_seen=false）不置位——走既有差分 EMA 路径。
    pub degraded: bool,
}

impl PosHoldCtrl {
    pub fn new() -> Self {
        PosHoldCtrl { target: None, vsp_filt: None, degraded: false }
    }

    /// #79 复验五：设置降级定点模式（RMC 速度失效时由上层调用）。
    /// 模式切换时清低通状态（增益突变，低通从新值重新起步）。
    ///
    /// #79 复验六（产品阻塞 1）：降级模式只作用于 **Flying 状态下的
    /// 定点保持**——上层（固件/仿真共用逻辑）按当前飞行状态决定本
    /// 标志（Rth/其他状态恒传 false），控制层不再按 update 路径隐式
    /// 区分：Rth 返航不乘 0.12 增益、不强推 1.5s 低通、不用降级死区，
    /// 位置环正常增益 + 速度设定点直通（lp_tau_s 传 0 即直通）。
    pub fn set_degraded(&mut self, degraded: bool) {
        if self.degraded != degraded {
            self.degraded = degraded;
            self.vsp_filt = None;
        }
    }

    /// 锁定当前位置为目标（进入定点）
    pub fn engage(&mut self, x: f32, y: f32) {
        self.target = Some((x, y));
        self.vsp_filt = None;
    }

    pub fn disengage(&mut self) {
        self.target = None;
        self.vsp_filt = None;
    }

    /// 目标倾角（度）。位置/速度反馈与 yaw 由调用方给。
    /// `dt` 是本拍与上一拍的间隔（s）；`lp_tau_s` 是速度设定点低通
    /// 时间常数（#79 复验五：定点路径传 CFG_POS_VSP_LP_TAU_S 压位置
    /// 测量噪声；**RTH 返航传 0 = 直通**——返航是失联应急功能、速度
    /// 优先，且失联场景定位无噪声注入，低通只会拖慢减速段（实测
    /// τ=1.5 时 RTH 10s 窗口收敛不到 0.5m 的回归）；降级模式强制
    /// 用 CFG_POS_VSP_LP_TAU_S（与 lp_tau_s 取大者）。
    /// 返回 (target_pitch, target_roll)——与 AttitudeCtrl 同约定：
    /// pitch 正 = 机头上仰对应机体 -x 方向加速（见 sim plant 投影
    /// accel.x = −G·sin p，即 pitch 正产生世界系 x 负向加速，yaw=0）。
    pub fn update(
        &mut self,
        pv: PosVel,
        yaw_deg: f32,
        tilt_max: f32,
        dt: f32,
        lp_tau_s: f32,
    ) -> (f32, f32) {
        let (tx, ty) = match self.target {
            Some(t) => t,
            None => return (0.0, 0.0),
        };

        /* 1. 位置误差 → 速度设定点（限幅）。#79 复验五：降级模式
         * （RMC 速度失效）增益乘 CFG_POS_DEGRADED_GAIN_SCALE。 */
        let gain = if self.degraded {
            CFG_POS_DEGRADED_GAIN_SCALE
        } else {
            1.0
        };
        let ex = tx - pv.x;
        let ey = ty - pv.y;
        let mut vsp_x = CFG_POS_P_TO_VEL * gain * ex;
        let mut vsp_y = CFG_POS_P_TO_VEL * gain * ey;
        // 统一按速度向量限幅（不是逐轴，防斜向合成超速）
        let vsp_norm = sqrtf(vsp_x * vsp_x + vsp_y * vsp_y);
        if vsp_norm > CFG_POS_VEL_MAX_MPS {
            let k = CFG_POS_VEL_MAX_MPS / vsp_norm;
            vsp_x *= k;
            vsp_y *= k;
        }

        /* 1.5 #79 复验五：速度设定点一阶低通（定点生产共用路径）。
         * 带噪声 GPS 下位置测量噪声 ±1.5m 直接 P 成 ±1.5m/s 的随机
         * 速度设定点灌进速度环，机体跟随随机指令漂移（产品复验五：
         * 官方 20 种子 max 2.48m 贴线、未挑选种子 2.9m 超限）。低通
         * 按实际拍距计算系数，稳态输出不变、只压噪声与瞬态。锁定/
         * 重新锁定时从当前设定点起步（engage 已清状态，首拍直通）。
         * lp_tau_s<=0 = 直通（RTH 返航路径）；降级模式强制启用。 */
        let lp_tau = if self.degraded {
            CFG_POS_VSP_LP_TAU_S.max(lp_tau_s)
        } else {
            lp_tau_s
        };
        let lp_alpha = if dt > 0.0 && lp_tau > 0.0 {
            dt / (lp_tau + dt)
        } else {
            1.0
        };
        let (fsp_x, fsp_y) = match self.vsp_filt {
            Some((fx, fy)) if lp_alpha < 1.0 => (
                fx + (vsp_x - fx) * lp_alpha,
                fy + (vsp_y - fy) * lp_alpha,
            ),
            _ => (vsp_x, vsp_y),
        };
        self.vsp_filt = Some((fsp_x, fsp_y));
        let vsp_x = fsp_x;
        let vsp_y = fsp_y;

        /* 2. 速度误差 → 目标加速度方向（世界系） */
        let dvx = vsp_x - pv.vx;
        let dvy = vsp_y - pv.vy;
        let dv_norm = sqrtf(dvx * dvx + dvy * dvy);

        /* 速度死区：到位即零输出，防极限环抖动。#79 复验五：降级
         * 模式（RMC 速度失效）用更小死区——低增益下修正速度与正常
         * 死区同量级，会被间歇挡成零输出（误差冻结）。 */
        let deadband = if self.degraded {
            CFG_POS_DEGRADED_VEL_DEADBAND
        } else {
            CFG_POS_VEL_DEADBAND
        };
        if dv_norm < deadband {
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
        let mut c = PosHoldCtrl::new();
        let (p, r) = c.update(PosVel { x: 100.0, y: 100.0, vx: 5.0, vy: 5.0 }, 0.0, 30.0, 0.0025, 1.5);
        assert_eq!((p, r), (0.0, 0.0));
    }

    #[test]
    fn yaw_zero_pitch_drives_toward_target() {
        let mut c = PosHoldCtrl::new();
        // 目标在 +x 方向 1m 处，静止悬停
        c.engage(1.0, 0.0);
        let pv = PosVel { x: 0.0, y: 0.0, vx: 0.0, vy: 0.0 };
        let (pitch, roll) = c.update(pv, 0.0, 30.0, 0.0025, 1.5);
        // yaw=0 时世界 +x 加速 → 需要 pitch 负（机头下压朝前）
        assert!(pitch < 0.0, "yaw=0 目标在 +x 应给负 pitch，got {}", pitch);
        assert!(roll.abs() < 1e-4, "纯 x 方向误差不应给 roll，got {}", roll);
        // 增益链核对：误差 1m → vsp 0.8m/s（#79 复验五 P=0.8）→
        // dv 0.8m/s → tilt 8°
        assert!((pitch.abs() - 8.0).abs() < 1e-4);
    }

    #[test]
    fn yaw_rotates_output_to_body_frame() {
        let mut c = PosHoldCtrl::new();
        // 机头朝世界 +y（yaw=90°），目标在世界 +x 方向——
        // 机体右 = 世界 −x，+x 在机体左侧 → 左滚，roll 负
        c.engage(1.0, 0.0);
        let pv = PosVel { x: 0.0, y: 0.0, vx: 0.0, vy: 0.0 };
        let (pitch, roll) = c.update(pv, 90.0, 30.0, 0.0025, 1.5);
        assert!(roll < 0.0, "yaw=90 目标在 +x（机体左侧）应给负 roll，got {}", roll);
        assert!(pitch.abs() < 1e-4, "got {}", pitch);
        // 反向验证：目标在机体正前方（世界 +y）→ pitch 负机头下压
        c.engage(0.0, 1.0);
        let (pitch, roll) = c.update(pv, 90.0, 30.0, 0.0025, 1.5);
        assert!(pitch < 0.0, "got {}", pitch);
        assert!(roll.abs() < 1e-4, "got {}", roll);
    }

    #[test]
    fn velocity_setpoint_limited_by_norm_not_axis() {
        let mut c = PosHoldCtrl::new();
        // 对角误差 (3,3)：按向量限幅到 CFG_POS_VEL_MAX_MPS，
        // 逐轴限幅会得 (√2)·2.0 的合成速度（超 41%）
        c.engage(3.0, 3.0);
        let pv = PosVel { x: 0.0, y: 0.0, vx: 0.0, vy: 0.0 };
        let (pitch, roll) = c.update(pv, 0.0, 30.0, 0.0025, 1.5);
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
        let (pitch, _) = c.update(pv, 0.0, 5.0, 0.0025, 1.5);
        assert!((pitch.abs() - 5.0).abs() < 1e-4, "got {}", pitch);
    }

    #[test]
    fn deadband_stops_limit_cycle() {
        let mut c = PosHoldCtrl::new();
        c.engage(0.0, 0.0);
        // 已在目标点、速度为 0 → 零输出（不追历史误差抖动）
        let pv = PosVel { x: 0.0, y: 0.0, vx: 0.0, vy: 0.0 };
        assert_eq!(c.update(pv, 0.0, 30.0, 0.0025, 1.5), (0.0, 0.0));
    }

    /// #79 复验五：速度设定点低通——稳态收敛到与无滤波相同的输出，
    /// 瞬态从首拍直通起步逐拍逼近（不跳变）。
    #[test]
    fn vsp_lowpass_converges_to_same_steady_state() {
        let mut c = PosHoldCtrl::new();
        c.engage(1.0, 0.0);
        let pv = PosVel { x: 0.0, y: 0.0, vx: 0.0, vy: 0.0 };
        // 首拍：状态未初始化 → 直通（与无滤波相同输出）
        let (pitch0, _) = c.update(pv, 0.0, 30.0, 0.0025, 1.5);
        assert!((pitch0.abs() - 8.0).abs() < 1e-4, "首拍应直通，got {}", pitch0);
        // 稳态（恒定误差）多拍后仍收敛到同一输出（低通不改稳态）
        let mut pitch_end = pitch0;
        for _ in 0..2000 {
            pitch_end = c.update(pv, 0.0, 30.0, 0.0025, 1.5).0;
        }
        assert!((pitch_end.abs() - 8.0).abs() < 1e-3, "稳态应回到 8°，got {}", pitch_end);
    }

    /// #79 复验五：测量噪声跳变（±1.5m 级）被低通压到输出角的小比例
    /// ——无滤波时 1.5m 误差直接出 15° 倾角指令。真实工况是 GPS 帧级
    /// 噪声（5Hz 帧距 0.2s，帧内恒定）：τ=0.5s 下每帧只收敛 33%，
    /// 稳态输出波动 ~±0.31m/s → 倾角 ~±3°（无滤波 15°，压到 1/5）。
    #[test]
    fn vsp_lowpass_attenuates_measurement_jumps() {
        let mut c = PosHoldCtrl::new();
        c.engage(0.0, 0.0);
        let pv = PosVel { x: 0.0, y: 0.0, vx: 0.0, vy: 0.0 };
        // 基准：无噪声稳态（零输出）
        for _ in 0..2000 {
            c.update(pv, 0.0, 30.0, 0.0025, 1.5);
        }
        // 测量突跳 +1.5m（x 方向）：单拍输出不得直通 12°（P=0.8）
        let pv_noisy = PosVel { x: -1.5, y: 0.0, vx: 0.0, vy: 0.0 };
        let (pitch1, _) = c.update(pv_noisy, 0.0, 30.0, 0.0025, 1.5);
        assert!(pitch1.abs() < 1.0, "低通后单拍输出应远小于 12°，got {}", pitch1);
        // 帧级噪声（5Hz：每 80 拍跳一次 ±1.5m，固定交替序列模拟独立
        // 符号）：稳态输出峰值应远小于无滤波的 15°
        let mut worst = 0.0f32;
        for i in 0..1600u32 {
            let frame = i / 80;
            let s = if frame % 2 == 0 { -1.5 } else { 1.5 };
            let pv_n = PosVel { x: s, y: 0.0, vx: 0.0, vy: 0.0 };
            let (p, _) = c.update(pv_n, 0.0, 30.0, 0.0025, 1.5);
            if p.abs() > worst {
                worst = p.abs();
            }
        }
        // 帧级跳变低通稳态：帧末收敛 33% → 输出峰 ~12°×0.33≈4°
        assert!(worst < 6.0, "帧级噪声下输出应被压制（无滤波 12°），got {}", worst);
    }
}
