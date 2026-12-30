//! 水平位置输入边界 (#24)
//!
//! 与 #16 ToF / #22 GPS 边界同一族（#37 口径）：区分"未装定位源 /
//! 无新数据 / 不健康 / 有效"，有效定位经 `gps.rs::local_pos_from_fix`
//! (#27) 换算成相对家点的局部平面坐标（x=北 m，y=东 m），与
//! `position.rs::PosVel` 世界系约定一致，接进既有位置控制
//! `ControlLoop::engage_pos_hold` 路径。
//!
//! 数据来源是 GPS 边界（#22）的 fix/home：无效定位不产生可用位置
//! （#27 约定），没有家点也没有参照——两种情况都按"无可用位置"
//! 处理，位置保持不打开、不假装有位置；没有有效定位时固件保持
//! 现有降级行为。本模块不做返航动作、不猜定位来源引脚。

use crate::gps::{GpsFix, HomePoint, local_pos_from_fix};
use crate::imu_types::Vec3;
use crate::math_util::{clampf, cosf, deg2rad, sinf};
use crate::position::PosVel;
use crate::config::{
    CFG_CONTROL_DT, CFG_RMC_SPEED_TIMEOUT_S, CFG_VEST_ACC_TAU_S, CFG_VEST_CORR_GAIN,
    CFG_VEST_OUT_TAU_S,
};

/// 位置样本状态（#37 口径；与 #16/#22 边界语义平行）
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PosStatus {
    /// 未装定位源（固件默认；无定位不产生可用位置）
    NotInstalled,
    /// 本拍无新定位（帧间/静默）
    NoNewData,
    /// 数据不健康（定位无效、太旧或没有家点参照）
    Unhealthy,
    /// 有新的可用位置
    Fresh,
}

/// 位置输入健康阈值（可调；取值依据见字段注释）
#[derive(Debug, Clone, Copy)]
pub struct PosHealthConfig {
    /// 位置样本有效时长（s）：GPS 边界的 fix 距上次有效定位超过此时长
    /// 后，位置视为太旧不再可用（与 #22 GPS 断流判定同量级）。
    pub max_age_s: f32,
}

impl Default for PosHealthConfig {
    fn default() -> Self {
        PosHealthConfig { max_age_s: 1.0 }
    }
}

/// 水平位置输入边界：GPS fix 进、局部平面位置出。
#[derive(Debug)]
pub struct PosBoundary {
    installed: bool,
    cfg: PosHealthConfig,
    /// 最近可用位置（含产生时刻 μs）
    last_pos: Option<(PosVel, u64)>,
    /// 上一帧测量（局部坐标, 时刻）：按时间门控去重（控制拍会反复
    /// 喂同一 fix，帧距 < 0.05s 的喂入不算新测量帧）
    last_frame: Option<((f32, f32), u64)>,
    /// 最近一次刷新的判定（诊断可见）
    last_status: PosStatus,
    /// 累计不可用拍数（诊断可见：定位无效/太旧/无家点）
    unhealthy_count: u32,
    /// #79 复验四：最后一次**新 RMC 速度**的接收时刻（μs；push_speed
    /// 刷新）。None = 从未收到 RMC 速度。RMC 速度新鲜性按此时长判定
    /// （CFG_RMC_SPEED_TIMEOUT_S 内 = 活跃；超时 = 失效，回退差分）。
    last_rmc_us: Option<u64>,
    /// #79 复验四：是否曾经收到过 RMC 速度。区分两条差分路径：
    /// 从未收到 RMC → 既有 EMA(k=2/3) 原路径（逐位不变）；曾收到但
    /// 超时 → 互补速度估计器（复验五第 2 条，产品明示许可「改用更
    /// 稳的速度估计」；估计器不可用时退回加强低通差分）。
    rmc_ever_seen: bool,
    /// #79 复验五：互补速度估计器状态（世界系 vx/vy m/s）。RMC 活跃
    /// 期跟踪 RMC 速度；RMC 超时后按「世界系水平加速度低通积分 +
    /// 位置 innovation 校正」推进（tick_imu 每控制拍积分、push_fix
    /// 帧沿校正）。悬停 ESKF 姿态精度 ~0.05°（osc_probe 实测）→ 重
    /// 力泄漏 ~0.007 m/s²，12s 积分漂移 ~0.08 m/s，位置校正可压住。
    vest: (f32, f32),
    /// 估计器输出的低通副本（世界系 vx/vy m/s）：帧沿位置校正每帧
    /// 注入 ±K×1.5m≈±0.45 m/s 的校正噪声（稳态 std ~0.18 m/s → 速
    /// 度环倾角抖动 ~1.8°，CI 实测回退闭环仍有 3~7/20 超限），输出
    /// 低通（CFG_VEST_OUT_TAU_S）后残差 ~0.01 m/s（倾角 <0.1°）；
    /// 真实速度响应延迟 ~0.5s，阻尼仍存在（悬停漂移是慢过程，位置
    /// 环 P 项主导拉回）。
    vest_out: (f32, f32),
    /// 估计器帧沿锚定的测量位置（innovation 校正基准）
    vest_pos: (f32, f32),
    /// 世界系水平加速度低通状态（m/s²）
    vest_acc: (f32, f32),
}

impl PosBoundary {
    pub fn new(installed: bool) -> Self {
        PosBoundary {
            installed,
            cfg: PosHealthConfig::default(),
            last_pos: None,
            last_frame: None,
            last_status: if installed { PosStatus::NoNewData } else { PosStatus::NotInstalled },
            unhealthy_count: 0,
            last_rmc_us: None,
            rmc_ever_seen: false,
            vest: (0.0, 0.0),
            vest_out: (0.0, 0.0),
            vest_pos: (0.0, 0.0),
            vest_acc: (0.0, 0.0),
        }
    }

    pub fn installed(&self) -> bool {
        self.installed
    }

    pub fn config(&self) -> &PosHealthConfig {
        &self.cfg
    }

    /// 运行中切换安装状态（断开定位源不残留旧位置）。
    pub fn set_installed(&mut self, installed: bool) {
        self.installed = installed;
        self.last_pos = None;
        self.last_frame = None;
        self.last_status = if installed { PosStatus::NoNewData } else { PosStatus::NotInstalled };
        self.last_rmc_us = None;
        self.rmc_ever_seen = false;
        self.vest = (0.0, 0.0);
        self.vest_out = (0.0, 0.0);
        self.vest_pos = (0.0, 0.0);
        self.vest_acc = (0.0, 0.0);
    }

    /// 最近一次刷新的判定（诊断可见）
    pub fn status(&self) -> PosStatus {
        if !self.installed {
            return PosStatus::NotInstalled;
        }
        self.last_status
    }

    /// 累计不可用拍数（诊断可见）
    pub fn unhealthy_count(&self) -> u32 {
        self.unhealthy_count
    }

    /// 最近可用位置（诊断可见）
    pub fn last_pos(&self) -> Option<PosVel> {
        self.last_pos.map(|(p, _)| p)
    }

    /// #79 复验四：最后一次新 RMC 速度的接收时刻（诊断可见）
    pub fn last_rmc_speed_us(&self) -> Option<u64> {
        self.last_rmc_us
    }

    // #79 复验五（产品第 3 条）：删除了复验四引入的「仅评估场景打开
    // 的 RMC 速度低通开关」——固件、主场景、分拍场景和速度噪声场景
    // 走同一套速度处理：push_speed 一律立即更新（真实 RMC 对地速度
    // 是物理测量，不含位置噪声；速度目标与反馈一致时数值不变）。

    /// #79 复验五：互补速度估计器的**每控制拍积分推进**（固件/仿真
    /// 同一链路，每拍调用——与 GPS 帧节奏无关）。
    ///
    /// * `now_us` —— 当前时刻（μs）
    /// * `roll_deg` / `pitch_deg` / `yaw_deg` —— 姿态估计（ESKF 输出，
    ///   与控制层同源）
    /// * `accel` —— 本拍机体加速度（含重力，IMU 原始量级）；None =
    ///   本拍无 IMU 样本（丢帧）→ 跳过积分（低通状态保持，速度不变）
    ///
    /// 仅在「曾收到 RMC 速度且 RMC 已超时」的回退工况推进：世界系水
    /// 平加速度 = 机体加速度去重力（按姿态估计投影）后按 yaw 旋转到
    /// 世界系，低通（CFG_VEST_ACC_TAU_S）后积分。悬停 ESKF 姿态精度
    /// ~0.05°（osc_probe 实测 0.03–0.04°）→ 重力泄漏 ~0.007 m/s²，
    /// 12s 积分漂移 ~0.08 m/s，由帧沿位置校正（CFG_VEST_CORR_GAIN）
    /// 压住。RMC 活跃期不推进（速度直接跟 RMC）；从未收到 RMC 的模
    /// 块估计器不激活（既有 EMA 路径逐位不变）。
    pub fn tick_imu(&mut self, now_us: u64, roll_deg: f32, pitch_deg: f32, yaw_deg: f32, accel: Option<Vec3>) {
        if !self.installed || !self.rmc_ever_seen || accel.is_none() {
            return;
        }
        // 回退工况判定：RMC 速度超时（与 push_fix 的 rmc_active 同式）
        let rmc_active = match self.last_rmc_us {
            Some(t_us) => now_us.saturating_sub(t_us)
                <= (CFG_RMC_SPEED_TIMEOUT_S * 1_000_000.0) as u64,
            None => false,
        };
        if rmc_active {
            return;
        }
        let a = accel.unwrap();
        // 机体加速度去重力（按姿态估计的小角投影，与 synth_sample 的
        // 重力投影互逆）：ah_b ≈ accel.xy + G·(sin p, −sin r·cos p)
        let sr = sinf(deg2rad(roll_deg));
        let (sp_, cp) = (sinf(deg2rad(pitch_deg)), cosf(deg2rad(pitch_deg)));
        let g = crate::altitude::G;
        let ah_bx = a.x + g * sp_;
        let ah_by = a.y - g * sr * cp;
        // 机体 → 世界（逆 yaw 旋转；x=北/y=东，与 #27 局部平面同向）
        let (sy, cy) = (sinf(deg2rad(yaw_deg)), cosf(deg2rad(yaw_deg)));
        let ax_w = ah_bx * cy - ah_by * sy;
        let ay_w = ah_bx * sy + ah_by * cy;
        // 加速度低通（压 IMU 白噪声与机体振动）+ 积分
        let alpha_a = CFG_CONTROL_DT / (CFG_VEST_ACC_TAU_S + CFG_CONTROL_DT);
        let (ax0, ay0) = self.vest_acc;
        let ax_s = ax0 + (ax_w - ax0) * alpha_a;
        let ay_s = ay0 + (ay_w - ay0) * alpha_a;
        self.vest_acc = (ax_s, ay_s);
        let (vx0, vy0) = self.vest;
        self.vest = (vx0 + ax_s * CFG_CONTROL_DT, vy0 + ay_s * CFG_CONTROL_DT);
        // 输出低通：帧沿校正噪声（±0.45 m/s/帧）被压制到 ~0.01 m/s
        let alpha_o = CFG_CONTROL_DT / (CFG_VEST_OUT_TAU_S + CFG_CONTROL_DT);
        let (ox0, oy0) = self.vest_out;
        self.vest_out = (ox0 + (self.vest.0 - ox0) * alpha_o,
                         oy0 + (self.vest.1 - oy0) * alpha_o);
    }

    /// #79 复验四：喂入一条**新到达的 RMC 对地速度**（m/s）与航向
    ///（度，真北 0–360 顺时针）。`now_us` 是 RMC 到达时刻。
    ///
    /// 语义（产品复验四第 1/2 条）：
    /// - **立即**更新送给控制器的 vx/vy——同一周期内 GGA 之后到达的
    ///   新 RMC 不再被丢弃（旧实现把 GGA+RMC 拼在同一拍、RMC 速度被
    ///   50ms 帧门控挡掉，控制器一直用落后一个周期的速度）；
    /// - **不算位置差分**：只改 last_pos 的速度分量，位置坐标与数据
    ///   时间戳都不动（不延长过期判定；重复喂旧 fix 时上层根本拿不
    ///   到新速度，不会调用本方法）；
    /// - RMC 先到、GGA 后到：本方法先记 RMC 状态，GGA 帧 push_fix
    ///   时按 RMC 活跃路径直接采用 fix 携带的速度（即最新 RMC）；
    /// - v < 0.1 m/s 置 0（悬停，course 静止时不可信）；航向缺失时
    ///   由调用方按 0.0 传入（take_new_rmc_speed 已兜底）；
    /// - 一律立即更新（复验五第 3 条：不再有任何仅在测试里打开的滤
    ///   波开关；RMC 速度是独立物理测量，立即生效）。
    pub fn push_speed(&mut self, speed_mps: f32, course_deg: f32, now_us: u64) {
        if !self.installed {
            return;
        }
        let (target_vx, target_vy) = if speed_mps < 0.1 {
            (0.0, 0.0)
        } else {
            let rad = crate::math_util::deg2rad(course_deg);
            (
                speed_mps * crate::math_util::cosf(rad),
                speed_mps * crate::math_util::sinf(rad),
            )
        };
        self.rmc_ever_seen = true;
        self.last_rmc_us = Some(now_us);
        // 估计器同步到 RMC 速度（RMC 活跃期估计器不积分，状态跟随；
        // 输出低通副本同步——RMC 速度本身无校正噪声）
        self.vest = (target_vx, target_vy);
        self.vest_out = (target_vx, target_vy);
        if let Some((pos, _)) = self.last_pos.as_mut() {
            // 只更新速度分量；位置坐标 x/y 与时间戳保持不变
            pos.vx = target_vx;
            pos.vy = target_vy;
        }
        // last_pos = None（RMC 先到、GGA 还没到）：只记状态，速度在
        // 随后的 push_fix 里按 RMC 活跃路径从 fix 采用（fix 即这条
        // RMC 的解析结果，速度字段一致）。
    }

    /// 喂入一拍 GPS 定位（fix 可能无效）与家点。`now_us` 是当前时刻。
    ///
    /// 判定（#37 口径）：
    /// - 未装 → NotInstalled；
    /// - fix 无效（校验错/quality=0/断流后旧值被解析器置无效）→ Unhealthy，
    ///   不产生可用位置（#27：无效 fix 不得产生可用位置）；
    /// - fix 有效但没有家点（尚未记录起飞点）→ Unhealthy（没有参照，
    ///   局部坐标无意义，不得编造位置）；
    /// - fix 有效 + 家点在 → 局部平面坐标 Fresh。
    pub fn push_fix(&mut self, fix: &GpsFix, home: Option<HomePoint>, now_us: u64) -> PosStatus {
        // 帧沿校正不需要 IMU（积分在 tick_imu 每拍推进）——固件/仿真
        // 同一签名；估计器的 IMU 通道只在 tick_imu。
        if !self.installed {
            self.last_status = PosStatus::NotInstalled;
            return self.last_status;
        }
        let st = if !fix.valid {
            PosStatus::Unhealthy
        } else if home.is_none() {
            PosStatus::Unhealthy
        } else {
            let local = local_pos_from_fix(fix, home.as_ref().unwrap());
            match local {
                Some(lp) => {
                    // 控制拍会反复喂同一 fix（GPS 帧率低于控制频率）：
                    // 按时间门控去重——距上一测量帧 < 0.05s 的喂入不算
                    // 新测量帧（否则 Δt 恒为拍距 2.5ms，差分速度爆掉）。
                    let is_new_frame = match self.last_frame {
                        Some((_, pt_us)) => {
                            now_us.saturating_sub(pt_us) > 50_000
                        }
                        None => true,
                    };
                    if is_new_frame {
                        // 速度反馈来源（#79 复验三，产品指定优先级）：
                        // ① fix 携带 RMC 对地速度+航向（标准 NMEA 流每周期
                        //   连发 $GNGGA+$GNRMC，GGA 帧保留上一条 RMC 的
                        //   speed/course）→ 换算世界系水平速度。多普勒/
                        //   对地速度**不含位置噪声**（位置差分把每帧独立
                        //   坐标抖动放大 Δpos/Δt，±1.5m 抖动折 ±15m/s 假
                        //   速度，限幅后仍是等幅随机符号——速度反馈被噪声
                        //   主导，定点闭环发散）；对地速度是独立测量，是
                        //   PX4 EKF2 / ArduPilot 同款速度源。
                        // ② 无 RMC 速度（speed/course 缺失，如只接 GGA 的
                        //   模块/仿真既有场景）→ 沿用差分 v=Δpos/Δt + 限幅
                        //   + 滤波（滤波系数按 RMC 历史分两条，见下）。
                        //
                        // RMC 航向 course_deg 是真北参考 0–360°（顺时针），
                        // 局部平面 x=北/y=东（#27）：vx = v·cos(course)，
                        // vy = v·sin(course)。速度小于 0.1 m/s 时航向不可
                        // 信（静止时 RMC course 抖动大），置 0 视为悬停。
                        // 差分路径的尖峰限幅（POS_DIFF_V_MAX_MPS）与滤波
                        // 照旧只作用于差分速度；RMC 速度本身是物理测量，
                        // 不经过差分限幅（量级 ≤ 真实机体速度）。
                        let raw_v = match self.last_frame {
                            Some(((px, py), pt_us)) => {
                                let dt = now_us.saturating_sub(pt_us) as f32 / 1_000_000.0;
                                if dt > 0.05 && dt < 2.0 {
                                    // #79：差分尖峰限幅（保方向，超限截断）
                                    let lim = crate::position::POS_DIFF_V_MAX_MPS;
                                    Some((
                                        clampf((lp.x - px) / dt, -lim, lim),
                                        clampf((lp.y - py) / dt, -lim, lim),
                                    ))
                                } else {
                                    None
                                }
                            }
                            None => None,
                        };
                        // 帧距（差分路径滤波系数用；首帧无 last_frame）
                        let frame_dt = match self.last_frame {
                            Some(((_, _), pt_us)) => {
                                now_us.saturating_sub(pt_us) as f32 / 1_000_000.0
                            }
                            None => 0.0,
                        };
                        // #79 复验四：RMC 速度活跃性——曾经收到过 RMC 速度
                        // 且距最后一条 ≤ CFG_RMC_SPEED_TIMEOUT_S 才算活跃。
                        // **必须先判活跃再用 fix.speed_mps**：GGA 会一直保
                        // 留最后一条 RMC 的速度字段（复验四第 2 条——RMC
                        // 停发后若继续用保留字段，控制器反馈速度恒为过期
                        // 值/0）。不活跃时 fix 里的速度字段视为过期残留，
                        // 不得使用。
                        let rmc_active = match self.last_rmc_us {
                            Some(t_us) => {
                                now_us.saturating_sub(t_us)
                                    <= (CFG_RMC_SPEED_TIMEOUT_S * 1_000_000.0) as u64
                            }
                            None => false,
                        };
                        // #79 复验三：RMC 对地速度 → 世界系水平速度（x=北，
                        // y=东；course 真北参考顺时针，与 #27 局部平面同向）
                        // 只要 RMC 活跃且 fix 携带速度字段（标准 GGA+RMC 流）
                        // 就**始终**走 RMC 路径：v<0.1 时速度置 0（悬停）——
                        // 静止时 course 抖动大不可信，但速度模长可信且 ≈0。
                        // **不得回退差分路径**：悬停定点恰是速度≈0 的工况，
                        // 回退会把逐帧独立位置噪声的差分假速度（±1.5m/0.1s
                        // 帧距 → ±15m/s，限幅后 ±4m/s 等幅随机符号）灌进速
                        // 度环——速度反馈被噪声主导，定点闭环发散（c-wind
                        // 复现机理）。字段缺失（只接 GGA 的模块）才走差分。
                        let rmc_v = if rmc_active {
                            match (fix.speed_mps, fix.course_deg) {
                                (Some(v), Some(crs)) if v >= 0.1 => {
                                    let rad = crate::math_util::deg2rad(crs);
                                    Some((
                                        v * crate::math_util::cosf(rad),
                                        v * crate::math_util::sinf(rad),
                                    ))
                                }
                                // 静止（v<0.1）：速度置 0（悬停），仍走 RMC 路径
                                (Some(_), Some(_)) => Some((0.0, 0.0)),
                                // #79 复验四（产品建议）：速度有效且低于 0.1、
                                // 航向字段为空——同样按零速度处理，避免回退
                                // 到有噪声的位置差分（低速时差分噪声相对速度
                                // 信号更占主导）。
                                (Some(_), None) => Some((0.0, 0.0)),
                                // 速度字段缺失：走差分路径（只接 GGA 模块，
                                // 或 RMC 有效但速度字段空）
                                _ => None,
                            }
                        } else {
                            None
                        };
                        self.last_frame = Some(((lp.x, lp.y), now_us));
                        let (vx, vy) = match (rmc_v, raw_v, self.last_pos) {
                            // ① RMC 速度优先：直接采用（真实测量，无位置噪声）
                            //    （帧沿锚定/校正见 match 后）
                            (Some((rvx, rvy)), _, _) => (rvx, rvy),
                            // ② 差分路径——滤波系数按 RMC 历史分两条：
                            //   a) 从未收到 RMC（只接 GGA 模块/既有场景）：
                            //      原 EMA k=2/3（等效 tau≈0.15s），既有场景
                            //      数值逐位不变；
                            //   b) 曾收到 RMC 但超时（#79 复验四/五第 2 条，
                            //      产品明示许可「改用更稳的速度估计」）：
                            //      **互补速度估计器**——RMC 活跃期 vest 跟
                            //      随 RMC 速度，超时后 tick_imu 每拍按世界
                            //      系水平加速度（低通）积分、帧沿按位置
                            //      innovation 校正（CFG_VEST_CORR_GAIN）。
                            //      逐帧独立噪声的差分（±15 m/s 假速度）
                            //      完全不进速度反馈；估计器给出低噪声、
                            //      有真实阻尼的速度（CI 实测：纯加强低通
                            //      差分无论限幅 1.0/0.3/0.1 都有 2~7/20
                            //      贴线或超限——噪声与阻尼不可兼得，唯有
                            //      独立速度源）。估计器无 IMU 通道时（本
                            //      方法包装的旧调用点）退化为「冻结速度 +
                            //      位置校正」，仅单测速度语义使用。
                            (None, Some((rvx, rvy)), Some((prev, _))) => {
                                if self.rmc_ever_seen && frame_dt > 0.0 {
                                    // 帧沿位置 innovation 校正：预测位置 =
                                    // 上帧沿锚定测量（vest_pos，上一帧的
                                    // lp）+ 估计速度×帧距
                                    let (vpx, vpy) = self.vest_pos;
                                    let (vx0, vy0) = self.vest;
                                    let pred_x = vpx + vx0 * frame_dt;
                                    let pred_y = vpy + vy0 * frame_dt;
                                    let vx1 = vx0 + CFG_VEST_CORR_GAIN * (lp.x - pred_x);
                                    let vy1 = vy0 + CFG_VEST_CORR_GAIN * (lp.y - pred_y);
                                    self.vest = (vx1, vy1);
                                    // 输出低通副本按帧距推进一步（帧沿校
                                    // 正噪声 ±0.45 m/s 被衰减到 ~29% 且与
                                    // tick_imu 的每拍低通叠加；无 IMU 通
                                    // 道（accel 恒零）时积分停摆，估计器
                                    // 退化为「校正+输出低通」——仍优于噪
                                    // 声主导的差分（速度不再随机游走））
                                    let alpha_o =
                                        frame_dt / (CFG_VEST_OUT_TAU_S + frame_dt);
                                    let (ox0, oy0) = self.vest_out;
                                    self.vest_out = (
                                        ox0 + (self.vest.0 - ox0) * alpha_o,
                                        oy0 + (self.vest.1 - oy0) * alpha_o,
                                    );
                                    (self.vest_out.0, self.vest_out.1)
                                } else {
                                    // EMA 平滑差分量化抖动：k 取 2/3（等效
                                    // tau≈0.15s）——太慢的平滑给速度环引入
                                    // 大滞后会打出欠阻尼振荡（CI 实测），太
                                    // 快则量化抖动直通；0.1s 帧距下 2/3 折中
                                    let k = 0.66;
                                    (prev.vx + (rvx - prev.vx) * k,
                                     prev.vy + (rvy - prev.vy) * k)
                                }
                            }
                            (None, Some((rvx, rvy)), None) => (rvx, rvy),
                            (None, None, Some((prev, _))) => (prev.vx, prev.vy),
                            (None, None, None) => (0.0, 0.0),
                        };
                        // 估计器帧沿锚定：每帧沿都更新（RMC 活跃期也更新
                        // ——回退校正的基准永远是上一帧沿的测量位置）
                        self.vest_pos = (lp.x, lp.y);
                        self.last_pos = Some((PosVel { x: lp.x, y: lp.y, vx, vy }, now_us));
                    }
                    PosStatus::Fresh
                }
                None => PosStatus::Unhealthy,
            }
        };
        if st == PosStatus::Unhealthy {
            self.unhealthy_count = self.unhealthy_count.wrapping_add(1);
        }
        self.last_status = st;
        self.last_status
    }

    /// 定位源判不健康（坏帧 / 断流超时 / 未收到可用定位帧）：清空
    /// 最近可用位置，控制层本拍起拿不到位置。与 push_fix 的
    /// Unhealthy 分支同一语义，供"GPS 边界报 Unhealthy/take=None 时
    /// 位置边界同步置坏"路径使用（产品评审 2026-12-19：不每拍喂
    /// 旧 fix，由 GpsStatus 驱动刷新/失效）。
    pub fn notify_loss(&mut self) {
        if !self.installed {
            return;
        }
        self.last_pos = None;
        self.last_status = PosStatus::Unhealthy;
        self.unhealthy_count = self.unhealthy_count.wrapping_add(1);
        // #79 复验四：定位源断流 → RMC 速度状态同步失效（恢复后由新
        // 的 push_speed 重新建立）
        self.last_rmc_us = None;
        self.rmc_ever_seen = false;
    }

    /// 控制拍取用（**非消费 peek**）：返回当前可用位置（None = 未装/
    /// 无新数据/不健康）。位置保持需要逐拍连续反馈，与 ToF 边界的
    /// "取走即消费"不同——同一位置样本在 max_age 窗内反复可读；样本
    /// 太旧（距产生时刻 > max_age_s）不可用——不拿旧定位假装有位置。
    pub fn take(&mut self, now_us: u64) -> Option<PosVel> {
        if !self.installed {
            return None;
        }
        let (pos, t_us) = self.last_pos?;
        if now_us.saturating_sub(t_us) > (self.cfg.max_age_s * 1_000_000.0) as u64 {
            self.last_pos = None;
            self.last_status = PosStatus::Unhealthy;
            return None;
        }
        self.last_status = PosStatus::Fresh;
        Some(pos)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fix(lat: f64, lon: f64, valid: bool) -> GpsFix {
        GpsFix {
            lat_deg: lat,
            lon_deg: lon,
            valid,
            sats: 8,
            hdop: Some(0.9),
            speed_mps: None,
            course_deg: None,
        }
    }

    fn home() -> Option<HomePoint> {
        Some(HomePoint { lat_deg: 48.0, lon_deg: 11.0 })
    }

    /// 未装：push/take 恒 NotInstalled/None
    #[test]
    fn not_installed_is_inert() {
        let mut b = PosBoundary::new(false);
        assert_eq!(b.push_fix(&fix(48.0, 11.0, true), home(), 0), PosStatus::NotInstalled);
        assert_eq!(b.take(1_000_000), None);
    }

    /// 有效定位 + 家点：局部坐标 Fresh，x=北/y=东
    #[test]
    fn valid_fix_local_pos() {
        let mut b = PosBoundary::new(true);
        // 北向偏 ~11.132m（0.0001° 纬度）
        let f = fix(48.0001, 11.0, true);
        assert_eq!(b.push_fix(&f, home(), 1_000_000), PosStatus::Fresh);
        let p = b.take(1_000_000).expect("有效定位应有可用位置");
        assert!((p.x - 11.132).abs() < 0.5, "x=北向 m, got {}", p.x);
        assert!(p.y.abs() < 0.5, "y=东向 m, got {}", p.y);
        // take 是非消费语义（peek）：位置保持需要逐拍连续反馈，与
        // ToF 的"取走即消费"不同——同一帧在 max_age 窗内反复可读
        let p2 = b.take(1_000_000).expect("窗内重复取应可用");
        assert!((p2.x - p.x).abs() < 1e-4);
    }

    /// 无效定位：不产生可用位置（#27 约定）
    #[test]
    fn invalid_fix_no_pos() {
        let mut b = PosBoundary::new(true);
        assert_eq!(b.push_fix(&fix(48.0, 11.0, false), home(), 0), PosStatus::Unhealthy);
        assert_eq!(b.take(1_000_000), None);
        assert_eq!(b.unhealthy_count(), 1);
    }

    /// 有效定位但没有家点（未记起飞点）：无参照，不给位置
    #[test]
    fn valid_fix_without_home_no_pos() {
        let mut b = PosBoundary::new(true);
        assert_eq!(b.push_fix(&fix(48.0, 11.0, true), None, 0), PosStatus::Unhealthy);
        assert_eq!(b.take(1_000_000), None);
    }

    /// 位置太旧：超过 max_age_s 不再可用（不拿旧定位假装有位置）
    #[test]
    fn stale_pos_not_served() {
        let mut b = PosBoundary::new(true);
        b.push_fix(&fix(48.0, 11.0, true), home(), 1_000_000);
        // 1.5s 后（> max_age 1.0s）：不可用
        assert_eq!(b.take(2_500_000), None);
        assert_eq!(b.status(), PosStatus::Unhealthy);
        // 刷新后恢复
        b.push_fix(&fix(48.0, 11.0, true), home(), 3_000_000);
        assert!(b.take(3_500_000).is_some(), "刷新后的位置应可用");
    }

    /// 断开定位源：清空状态
    #[test]
    fn disconnect_clears_state() {
        let mut b = PosBoundary::new(true);
        b.push_fix(&fix(48.0, 11.0, true), home(), 0);
        assert!(b.last_pos().is_some());
        b.set_installed(false);
        assert_eq!(b.status(), PosStatus::NotInstalled);
        assert!(b.last_pos().is_none());
        assert_eq!(b.take(1_000_000), None);
    }

    /// #79 复验三：fix 携带 RMC 对地速度+航向 → 世界系水平速度反馈
    /// （不含位置噪声）。course=90°（正东）+ 速度 2 m/s → vx=0、vy=2。
    /// #79 复验四：RMC 速度须经 push_speed 建立活跃态（GGA 帧保留的
    /// 旧速度只有在 RMC 活跃窗内才被采用）。
    #[test]
    fn rmc_speed_becomes_world_velocity() {
        let mut b = PosBoundary::new(true);
        let mut f = fix(48.0, 11.0, true);
        f.speed_mps = Some(2.0);
        f.course_deg = Some(90.0);
        // RMC 先到（新速度活跃态），GGA 帧随后
        b.push_speed(2.0, 90.0, 1_000_000);
        b.push_fix(&f, home(), 1_000_000);
        let p = b.take(1_000_000).expect("有效定位应有可用位置");
        assert!(p.vx.abs() < 1e-4, "正东航向 vx 应为 0，got {}", p.vx);
        assert!((p.vy - 2.0).abs() < 1e-4, "vy=2.0，got {}", p.vy);
        // 下一帧（0.1s 后，坐标不动）速度仍来自 RMC（差分=0 不覆盖）
        let mut f2 = fix(48.0, 11.0, true);
        f2.speed_mps = Some(2.0);
        f2.course_deg = Some(90.0);
        b.push_speed(2.0, 90.0, 1_100_000);
        b.push_fix(&f2, home(), 1_100_000);
        let p2 = b.take(1_100_000).expect("应有可用位置");
        assert!(p2.vx.abs() < 1e-4, "RMC 速度应持续生效，got vx={}", p2.vx);
        assert!((p2.vy - 2.0).abs() < 1e-4, "got vy={}", p2.vy);
    }

    /// #79 复验三：RMC 静止（v<0.1）→ 速度置 0（悬停），**不回退差分**
    /// （悬停恰是定点保持工况，回退差分会把位置噪声差分假速度灌进速
    /// 度环）；速度字段缺失（speed=None，只接 GGA 的模块）→ 回退差分
    /// 路径（原实现：Δpos/Δt + 限幅 + EMA）。0.1s 内北移 0.2m → 差分
    /// vx=2。
    #[test]
    fn no_rmc_speed_falls_back_to_diff() {
        let mut b = PosBoundary::new(true);
        // 首帧带 RMC 但静止（v=0.05 < 0.1 → 速度置 0，不回退差分）
        let mut f0 = fix(48.0, 11.0, true);
        f0.speed_mps = Some(0.05);
        f0.course_deg = Some(0.0);
        b.push_speed(0.05, 0.0, 1_000_000);
        b.push_fix(&f0, home(), 1_000_000);
        let p0 = b.take(1_000_000).expect("首帧应有位置");
        assert!(p0.vx.abs() < 1e-6 && p0.vy.abs() < 1e-6, "静止 RMC 速度置 0");
        // 0.1s 后坐标跳 1.5m（纯位置噪声）但 RMC 仍报静止 → 速度仍 0
        // （不被差分假速度污染）
        let mut f_noise = fix(48.0000135, 11.0, true);
        f_noise.speed_mps = Some(0.05);
        f_noise.course_deg = Some(0.0);
        b.push_speed(0.05, 0.0, 1_100_000);
        b.push_fix(&f_noise, home(), 1_100_000);
        let p1 = b.take(1_100_000).expect("应有可用位置");
        assert!(
            p1.vx.abs() < 1e-6 && p1.vy.abs() < 1e-6,
            "静止 RMC 不得回退差分（差分会把 1.5m 跳变折成 ±15m/s 假速度），got vx={} vy={}",
            p1.vx,
            p1.vy
        );
        // 速度字段缺失（只接 GGA 的模块）→ 回退估计器路径（备份：无
        // IMU 通道时积分停摆，仅帧沿校正 + 输出低通）：首帧校正用
        // vest=(0,0)、pred=上帧锚定+0×dt=上帧锚定 → 校正量 = K×Δpos
        // = 0.3×0.2 = 0.06；输出低通（τ=0.5s，帧距 0.2s → α≈0.286）
        // 首帧输出 = 0 + 0.286×0.06 ≈ 0.017。从未收到 RMC 的模块走
        // 原 EMA（0.66），由 no_rmc_ever_keeps_legacy_ema 单测覆盖。
        let f1 = fix(48.0000153, 11.0, true);
        b.push_fix(&f1, home(), 1_200_000);
        let p2 = b.take(1_200_000).expect("应有可用位置");
        assert!(
            (p2.vx - 0.017).abs() < 0.01,
            "RMC 历史存在时字段缺失应走估计器校正+输出低通路径（vx≈0.017），got {}",
            p2.vx
        );
    }

    /// #79 复验四（产品要求）：从未收到 RMC 的模块（只接 GGA）差分
    /// 路径保持既有 EMA k=2/3 行为逐位不变（0.1s 北移 0.2m → vx≈1.32）。
    #[test]
    fn no_rmc_ever_keeps_legacy_ema() {
        let mut b = PosBoundary::new(true);
        let f0 = fix(48.0, 11.0, true);
        b.push_fix(&f0, home(), 1_000_000);
        // 0.1s 北移 0.2m（0.0000018° 纬度）→ 差分 vx=2.0
        let f1 = fix(48.0000018, 11.0, true);
        b.push_fix(&f1, home(), 1_100_000);
        let p = b.take(1_100_000).expect("应有可用位置");
        assert!(
            (p.vx - 1.32).abs() < 0.2,
            "从未收到 RMC 应保持 EMA k=2/3（vx≈1.32），got {}",
            p.vx
        );
        assert!(b.last_rmc_speed_us().is_none());
    }

    /// #79 复验四（产品要求补单测 1）：5Hz/10Hz 正常交替输入时速度
    /// 不过期——RMC 每 0.2s/0.1s 一条，恒在 1s 活跃窗内，速度反馈
    /// 始终等于最新 RMC 速度。
    #[test]
    fn rmc_alternating_speed_never_expires() {
        for frame_ms in [100u64, 200] {
            let mut b = PosBoundary::new(true);
            let mut speed = 1.0f32;
            for i in 0..30u64 {
                let t_us = 1_000_000 + i * frame_ms * 1_000;
                speed += 0.1;
                let mut f = fix(48.0, 11.0, true);
                f.speed_mps = Some(speed);
                f.course_deg = Some(90.0);
                b.push_speed(speed, 90.0, t_us);
                b.push_fix(&f, home(), t_us);
                let p = b.take(t_us).expect("应有可用位置");
                // 默认关（立即更新）：反馈=最新 RMC 速度（不过期、不冻结）
                assert!(
                    (p.vy - speed).abs() < 1e-3,
                    "frame_ms={} i={} vy={} 应=最新 RMC 速度 {}（不过期）",
                    frame_ms,
                    i,
                    p.vy,
                    speed
                );
            }
        }
    }

    /// #79 复验四（产品要求补单测 2）：RMC 停止 0.8s 时（1s 窗内）
    /// fix 保留的最后一条 RMC 速度仍可使用。
    #[test]
    fn rmc_stopped_0p8s_still_usable() {
        let mut b = PosBoundary::new(true);
        let mut f = fix(48.0, 11.0, true);
        f.speed_mps = Some(1.5);
        f.course_deg = Some(90.0);
        b.push_speed(1.5, 90.0, 1_000_000);
        b.push_fix(&f, home(), 1_000_000);
        // 0.8s 内继续 GGA（无新 RMC）：保留速度仍被采用
        let mut f2 = fix(48.0, 11.0, true);
        f2.speed_mps = Some(1.5);
        f2.course_deg = Some(90.0);
        b.push_fix(&f2, home(), 1_800_000);
        let p = b.take(1_800_000).expect("应有可用位置");
        assert!(
            (p.vy - 1.5).abs() < 1e-3,
            "RMC 停止 0.8s（<1s 窗）保留速度仍应用，got vy={}",
            p.vy
        );
    }

    /// #79 复验四（产品要求补单测 3+4）：RMC 停止超过 1s 且 GGA 继续
    /// → 切换到 0.6s 低通滤波差分；RMC 恢复后重新使用 RMC 速度。
    #[test]
    fn rmc_timeout_switches_to_filtered_diff_then_recovers() {
        let mut b = PosBoundary::new(true);
        let mut f = fix(48.0, 11.0, true);
        f.speed_mps = Some(1.0);
        f.course_deg = Some(90.0);
        b.push_speed(1.0, 90.0, 1_000_000);
        b.push_fix(&f, home(), 1_000_000);
        // 停发 RMC，GGA 继续（坐标每 0.1s 北移 0.2m → 差分 vx=2）：
        // 1.5s 后（>1s 窗）必须切差分，且用 0.6s 低通（alpha≈0.143）。
        // i≤10（1s 窗内）的帧补上保留速度字段（fix.speed=1.0）——
        // RMC 活跃期 GGA 保留最后一条 RMC 的速度，不进差分路径。
        for i in 1..16u64 {
            let t_us = 1_000_000 + i * 100_000;
            let lat = 48.0 + (0.2 * i as f32 / 111_320.0) as f64;
            let mut f2 = fix(lat, 11.0, true);
            if i <= 10 {
                f2.speed_mps = Some(1.0);
                f2.course_deg = Some(90.0);
            }
            b.push_fix(&f2, home(), t_us);
        }
        // t=2.5s：距 last_rmc 1.5s > 1s → 回退路径（估计器）。估计器
        // 状态：vest 从 RMC 恢复前的 (0,0)（悬停）出发，每帧沿按位置
        // innovation 校正——差分 2.0 m/s 的真实运动经 K=0.3 逐帧收
        // 敛（不经过 ±15 m/s 噪声差分），vx 应远小于差分原值 2.0 且
        // 逐帧单调逼近真实速度。
        let p = b.take(2_500_000).expect("应有可用位置");
        assert!(
            p.vx < 1.0,
            "RMC 超时后必须切估计器路径（不应沿用 EMA 0.66 直冲 2.0），got vx={}",
            p.vx
        );
        // 恢复 RMC：速度立即回到 RMC 值
        let mut f3 = fix(48.0000153, 11.0, true);
        f3.speed_mps = Some(2.0);
        f3.course_deg = Some(90.0);
        b.push_speed(2.0, 90.0, 2_600_000);
        b.push_fix(&f3, home(), 2_600_000);
        let p2 = b.take(2_600_000).expect("应有可用位置");
        assert!(
            (p2.vy - 2.0).abs() < 1e-3 && (p2.vx - 0.0).abs() < 1e-3,
            "RMC 恢复后应立即重用 RMC 速度（东向 2m/s），got vx={} vy={}",
            p2.vx,
            p2.vy
        );
    }

    /// #79 复验四（产品要求）：push_speed 只更新速度分量——位置坐标
    /// 与数据时间戳都不动（不延长过期判定、不算第二次差分）。
    #[test]
    fn push_speed_updates_velocity_only() {
        let mut b = PosBoundary::new(true);
        let f0 = fix(48.0, 11.0, true);
        b.push_fix(&f0, home(), 1_000_000);
        let p0 = b.take(1_000_000).expect("应有可用位置");
        // GGA 之后 2.5ms 到达新 RMC（同周期分拍）
        b.push_speed(2.0, 90.0, 1_002_500);
        let p1 = b.take(1_002_500).expect("应有可用位置");
        assert!((p1.vy - 2.0).abs() < 1e-3, "新 RMC 速度应立即生效");
        assert!((p1.x - p0.x).abs() < 1e-6, "位置坐标不得被 push_speed 改动");
        assert!((p1.y - p0.y).abs() < 1e-6);
        // 时间戳仍是 1_000_000（2.5ms 后远未过期；3s 后过期判定按
        // 原时间戳——若 push_speed 刷新了时间戳，3s 后仍会错误放行）
        let p_late = b.take(3_500_000);
        assert!(p_late.is_none(), "push_speed 不得刷新数据时间戳");
    }

    /// #79 复验三：RMC 速度路径不经过差分限幅/EMA——位置坐标跳变
    /// （噪声）不影响速度反馈。两帧坐标差 1.5m（纯位置噪声）但 RMC
    /// 速度恒 0（悬停）→ 速度反馈 vx/vy=0，不被差分 ±15m/s 假速度污染。
    #[test]
    fn rmc_speed_immune_to_position_jitter() {
        let mut b = PosBoundary::new(true);
        let mut f0 = fix(48.0, 11.0, true);
        f0.speed_mps = Some(0.0);
        f0.course_deg = Some(0.0);
        b.push_speed(0.0, 0.0, 1_000_000);
        b.push_fix(&f0, home(), 1_000_000);
        // 0.1s 后坐标跳 1.5m（噪声），RMC 速度仍 0
        // （0.0000135° 纬度 ≈ 1.5m，f64 字面量精度足够）
        let mut f1 = fix(48.0000135, 11.0, true);
        f1.speed_mps = Some(0.0);
        f1.course_deg = Some(0.0);
        b.push_speed(0.0, 0.0, 1_100_000);
        b.push_fix(&f1, home(), 1_100_000);
        let p1 = b.take(1_100_000).expect("应有可用位置");
        assert!(
            p1.vx.abs() < 1e-6 && p1.vy.abs() < 1e-6,
            "RMC 速度=0 时位置噪声不得泄进速度反馈，got ({},{})",
            p1.vx,
            p1.vy
        );
    }

    /// #79 复验四（产品建议）：速度有效且低于 0.1 m/s、航向字段为空
    /// ——按零速度处理，不回退有噪声的位置差分。
    #[test]
    fn low_speed_without_course_treated_as_zero() {
        let mut b = PosBoundary::new(true);
        let mut f0 = fix(48.0, 11.0, true);
        f0.speed_mps = Some(0.05);
        f0.course_deg = None;
        // RMC 活跃态由 push_speed 建立（course 缺失时调用方兜底 0.0）
        b.push_speed(0.05, 0.0, 1_000_000);
        b.push_fix(&f0, home(), 1_000_000);
        // 0.1s 后坐标跳 1.5m（纯位置噪声），RMC 仍报低速无航向
        let mut f1 = fix(48.0000135, 11.0, true);
        f1.speed_mps = Some(0.05);
        f1.course_deg = None;
        b.push_speed(0.05, 0.0, 1_100_000);
        b.push_fix(&f1, home(), 1_100_000);
        let p1 = b.take(1_100_000).expect("应有可用位置");
        assert!(
            p1.vx.abs() < 1e-6 && p1.vy.abs() < 1e-6,
            "低速无航向不得回退差分（1.5m 噪声跳变会折成假速度），got ({},{})",
            p1.vx,
            p1.vy
        );
    }
}
