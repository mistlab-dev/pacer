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
use crate::math_util::clampf;
use crate::position::PosVel;
use crate::config::{CFG_RMC_LOST_DIFF_TAU_S, CFG_RMC_SPEED_TIMEOUT_S};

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
    /// 超时 → 产品指定的低通差分（复验五追加：差分速度先限幅到
    /// CFG_RMC_LOST_DIFF_V_MAX_MPS=±0.2m/s 再走 1.0s 低通）。
    rmc_ever_seen: bool,
    /// #79 复验六（产品阻塞 1）：返航（Rth）模式。返航中 RMC 速度
    /// 超时的差分回退走**返航专用路径**（±4 m/s 尖峰限幅 + EMA k=2/3
    /// ——即「从未收到 RMC」的既有路径），不用定点降级的 ±0.2 m/s
    /// 限幅 + 1.0s 低通：返航是失联应急功能、真实漂移速度优先，且
    /// 噪声定点场景噪声=0（无噪声差分假速度可压）。定点保持的降级
    /// 行为不变。由上层（固件/仿真共用 pacer-core 逻辑）在进入/
    /// 退出返航时切换。
    rth_mode: bool,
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
            rth_mode: false,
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
        self.rth_mode = false;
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

    /// #79 复验五：RMC 速度是否已失效（曾收到过 RMC 速度，但距最后
    /// 一条已超过 CFG_RMC_SPEED_TIMEOUT_S）。供上层把定点控制器切到
    /// 降级模式（PosHoldCtrl::set_degraded）——降级时位置环增益缩放
    /// CFG_POS_DEGRADED_GAIN_SCALE、差分限幅收紧（见 config.rs）。
    /// 从未收到 RMC 的模块恒 false（走既有差分 EMA 路径，不降级）。
    pub fn rmc_speed_lost(&self, now_us: u64) -> bool {
        match self.last_rmc_us {
            Some(t_us) => {
                now_us.saturating_sub(t_us)
                    > (CFG_RMC_SPEED_TIMEOUT_S * 1_000_000.0) as u64
            }
            None => false,
        }
    }

    /// #79 复验六（产品阻塞 1）：返航（Rth）模式开关。**必须由固件
    /// 与仿真共用的 pacer-core 逻辑在进入/退出返航时切换**——返航中
    /// RMC 速度超时的差分回退走返航专用路径（±4 m/s 尖峰限幅 + EMA
    /// k=2/3，即「从未收到 RMC」的既有路径），不用定点降级的 ±0.2
    /// m/s 限幅 + 1.0s 低通（返航应急速度优先、位置环正常增益，噪声
    /// 场景噪声=0 无假速度可压）。RMC 活跃时两条路径同走 RMC 速度，
    /// 不受本开关影响。
    pub fn set_rth_mode(&mut self, rth_mode: bool) {
        self.rth_mode = rth_mode;
    }

    /// #79 复验六：当前是否处于返航模式（诊断可见）
    pub fn rth_mode(&self) -> bool {
        self.rth_mode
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
    /// - **立即更新，无滤波**（#79 复验五产品第 3 条：删除只给评估
    ///   场景用的 set_speed_filter 开关，固件/主场景/分拍/速度噪声
    ///   场景走同一套速度处理；RMC 对地速度是独立测量，量级 ≤ 真实
    ///   机体速度，不经过差分限幅）。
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
                        // #79 复验五（产品阻塞 2）：RMC 超时回退差分时，
                        // 差分速度再限幅到 CFG_RMC_LOST_DIFF_V_MAX_MPS
                        // （±0.2 m/s）——每帧独立 ±1.5m 位置噪声的帧间
                        // 差分折 ±7.5~15m/s 假速度，POS_DIFF_V_MAX_MPS=4
                        // 只削尖峰、仍留 ±4m/s 等幅随机符号，仅 0.6s 低
                        // 通时输出 std ~0.87m/s 灌进速度环（10°/(m/s)）
                        // 打出 ~9° 随机倾角，产品复验五实测 5Hz 6/20、
                        // 10Hz 8/20 超限（max 3.44/3.60m）。噪声差分远大
                        // 于任何合理限幅（输出≈符号随机饱和方波、真实速
                        // 度增益缩水 ~19 倍）——限幅取小值（±0.2）纯粹压
                        // 噪声，真实漂移信息由上层降级模式（位置环增益
                        // CFG_POS_DEGRADED_GAIN_SCALE）兜底。只作用于
                        // 「曾收到 RMC 但超时」的回退分支；从未收到 RMC
                        // 的既有路径与 RMC 活跃路径不变。
                        //
                        // #79 复验六（产品阻塞 1）：**返航（Rth）模式不
                        // 走本降级限幅**——差分速度沿用 POS_DIFF_V_MAX_
                        // MPS=±4 m/s 尖峰限幅与 EMA k=2/3（即「从未收到
                        // RMC」的既有返航路径）：返航是失联应急功能、
                        // 真实漂移速度优先，位置环用正常增益（不乘 0.12、
                        // 不强推 1.5s 低通）；定点噪声场景噪声=0，本开关
                        // 不改变定点降级行为。
                        let raw_v = if self.rmc_ever_seen && !self.rth_mode {
                            let lim = crate::config::CFG_RMC_LOST_DIFF_V_MAX_MPS;
                            raw_v.map(|(vx, vy)| {
                                (
                                    clampf(vx, -lim, lim),
                                    clampf(vy, -lim, lim),
                                )
                            })
                        } else {
                            raw_v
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
                            (Some((rvx, rvy)), _, _) => (rvx, rvy),
                            // ② 差分路径——滤波系数按 RMC 历史分两条：
                            //   a) 从未收到 RMC（只接 GGA 模块/既有场景）：
                            //      原 EMA k=2/3（等效 tau≈0.15s），既有场景
                            //      数值逐位不变；
                            //   b) 曾收到 RMC 但超时（#79 复验四第 2 条，产品
                            //      指定）：更强的低通（τ=CFG_RMC_LOST_DIFF_
                            //      TAU_S=1.0s，复验五按产品授权从 0.6s 加强；
                            //      alpha=dt/(τ+dt) 按实际帧距计算）——压制
                            //      随机符号差分噪声（限幅 ±0.5 后输出 std
                            //      5Hz ~0.09 / 10Hz ~0.06 m/s）。
                            //      #79 复验六（产品阻塞 1）：返航模式豁免
                            //      ——返航中 RMC 超时回退差分走既有 EMA
                            //      k=2/3（±4 m/s 尖峰限幅路径），不用 1.0s
                            //      低通（应急速度优先、位置环正常增益）。
                            (None, Some((rvx, rvy)), Some((prev, _))) => {
                                if self.rmc_ever_seen && !self.rth_mode && frame_dt > 0.0 {
                                    let alpha =
                                        frame_dt / (CFG_RMC_LOST_DIFF_TAU_S + frame_dt);
                                    (prev.vx + (rvx - prev.vx) * alpha,
                                     prev.vy + (rvy - prev.vy) * alpha)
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
        // 速度字段缺失（只接 GGA 的模块）→ 回退差分路径：0.1s 北移
        // 0.2m（0.0000018° 纬度）→ 差分 vx=2.0。注意：此路径是
        // 「RMC 超时回退」分支——复验五（产品阻塞 2）差分速度先限幅
        // 到 CFG_RMC_LOST_DIFF_V_MAX_MPS=0.2，再用 1.0s 低通
        // （alpha=0.1/1.1≈0.0909）：vx = 0 + 0.2×0.0909 ≈ 0.0182。
        // 从未收到 RMC 的模块走原 EMA（0.66），由 no_rmc_ever_keeps_
        // legacy_ema 单测覆盖。
        let f1 = fix(48.0000153, 11.0, true);
        b.push_fix(&f1, home(), 1_200_000);
        let p2 = b.take(1_200_000).expect("应有可用位置");
        assert!(
            (p2.vx - 0.0182).abs() < 0.01,
            "RMC 历史存在时字段缺失应走限幅±0.2+1.0s 低通差分（vx≈0.0182），got {}",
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
        // t=2.5s：距 last_rmc 1.5s > 1s → 差分路径。vx 应显著小于
        // 差分原值 2.0（EMA 0.66 会到 ~1.6+，0.6s 低通只到 ~0.7 档），
        // 且逐帧单调逼近 2.0（低通不跳变）。
        let p = b.take(2_500_000).expect("应有可用位置");
        assert!(
            p.vx < 1.5,
            "RMC 超时后必须切 0.6s 低通差分（不应沿用 EMA 0.66 直冲 2.0），got vx={}",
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

    /// #79 复验五：push_speed 恒立即更新（删除只给评估场景用的低通
    /// 开关，生产共用路径）——速度阶跃 2→4 后 0.2s 的下一帧 vy=4。
    #[test]
    fn push_speed_always_immediate_update() {
        let mut b = PosBoundary::new(true);
        let f0 = fix(48.0, 11.0, true);
        b.push_fix(&f0, home(), 1_000_000);
        b.push_speed(2.0, 90.0, 1_000_000);
        let p = b.take(1_000_000).expect("应有可用位置");
        assert!((p.vy - 2.0).abs() < 1e-6, "应立即更新，got vy={}", p.vy);
        // 速度阶跃 2→4：0.2s 后 vy=4（立即，无低通残留）
        b.push_speed(4.0, 90.0, 1_200_000);
        let p2 = b.take(1_200_000).expect("应有可用位置");
        assert!(
            (p2.vy - 4.0).abs() < 1e-6,
            "删除开关后应恒立即更新，vy 应=4.0，got {}",
            p2.vy
        );
    }

    /// #79 复验五（产品阻塞 2）：RMC 超时回退差分时，差分速度先限幅
    /// 到 CFG_RMC_LOST_DIFF_V_MAX_MPS=0.2 再走 1.0s 低通——位置噪声
    /// 跳变 1.5m/0.1s 折 15m/s 假速度，POS_DIFF_V_MAX_MPS=4 限幅后仍
    /// 是 ±4，回退分支再限到 ±0.2。
    #[test]
    fn rmc_timeout_diff_speed_clamped_before_lowpass() {
        let mut b = PosBoundary::new(true);
        // 建立 RMC 活跃态（push_speed），首帧位置
        let mut f0 = fix(48.0, 11.0, true);
        f0.speed_mps = Some(0.0);
        f0.course_deg = Some(0.0);
        b.push_speed(0.0, 0.0, 0);
        b.push_fix(&f0, home(), 0);
        // 2s 后 RMC 已超时（CFG_RMC_SPEED_TIMEOUT_S=1.0），坐标跳 15m
        // → 差分 75m/s → POS_DIFF 限 4 → 回退分支再限 0.2
        let mut f1 = fix(48.000135, 11.0, true);
        f1.speed_mps = Some(0.0);
        f1.course_deg = Some(0.0);
        b.push_fix(&f1, home(), 2_000_000);
        let p = b.take(2_000_000).expect("应有可用位置");
        assert!(
            p.vx.abs() <= 0.2 + 1e-4,
            "RMC 超时回退差分应限幅 ±0.2，got vx={}",
            p.vx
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

    /// #79 复验六（产品阻塞 1 第 2 条）：返航模式（set_rth_mode）下
    /// RMC 超时的差分回退走**返航专用路径**——±4 m/s 尖峰限幅
    /// （POS_DIFF_V_MAX_MPS）+ EMA k=2/3（即「从未收到 RMC」的既有
    /// 返航路径），不用定点降级的 ±0.2 m/s 限幅 + 1.0s 低通。真实
    /// 漂移 2 m/s（0.1s 帧 0.2m）在返航路径应畅通通过（EMA 后逼近
    /// 2.0），在定点降级路径被 ±0.2 限幅压到 ~0.018m/s 档。
    #[test]
    fn rth_mode_diff_fallback_uses_legacy_ema_path() {
        // ① 非 RTH（定点降级路径）：2 m/s 差分被 ±0.2 限幅 + 1.0s 低通
        let mut b = PosBoundary::new(true);
        let f0 = fix(48.0, 11.0, true);
        b.push_speed(0.0, 0.0, 0); // 建立 rmc_ever_seen
        b.push_fix(&f0, home(), 0);
        // 2s 后 RMC 已超时；每 0.1s 北移 0.2m（真实 2 m/s）
        let mut vx_last = 0.0f32;
        for i in 1..16u64 {
            let t_us = i * 100_000;
            let lat = 48.0 + (0.02 * i as f32 / 111_320.0) as f64;
            b.push_fix(&fix(lat, 11.0, true), home(), t_us);
            if let Some(p) = b.take(t_us) {
                vx_last = p.vx;
            }
        }
        assert!(
            vx_last < 0.5,
            "定点路径（非 RTH）差分应被 ±0.2 限幅+1.0s 低通压制，got vx={}",
            vx_last
        );
        // ② RTH 模式：同一差分输入走 EMA k=2/3（±4 限幅路径）——
        // 0.1s 帧距下 EMA 逐帧逼近 2.0，第 15 帧应 > 1.5
        let mut b2 = PosBoundary::new(true);
        b2.set_rth_mode(true);
        b2.push_speed(0.0, 0.0, 0);
        b2.push_fix(&f0, home(), 0);
        let mut vx_rth = 0.0f32;
        for i in 1..16u64 {
            let t_us = i * 100_000;
            let lat = 48.0 + (0.02 * i as f32 / 111_320.0) as f64;
            b2.push_fix(&fix(lat, 11.0, true), home(), t_us);
            if let Some(p) = b2.take(t_us) {
                vx_rth = p.vx;
            }
        }
        assert!(
            vx_rth > 1.5,
            "RTH 模式差分回退应走 EMA k=2/3（逼近真实 2m/s），got vx={}",
            vx_rth
        );
    }

    /// #79 复验六：RMC 活跃时返航模式与定点模式的速度反馈一致
    /// （都走 RMC 对地速度——set_rth_mode 只改超时差分回退路径）。
    #[test]
    fn rth_mode_does_not_affect_active_rmc_speed() {
        let mut b = PosBoundary::new(true);
        b.set_rth_mode(true);
        let mut f = fix(48.0, 11.0, true);
        f.speed_mps = Some(2.0);
        f.course_deg = Some(90.0);
        b.push_speed(2.0, 90.0, 1_000_000);
        b.push_fix(&f, home(), 1_000_000);
        let p = b.take(1_000_000).expect("应有可用位置");
        assert!(
            (p.vy - 2.0).abs() < 1e-4 && p.vx.abs() < 1e-4,
            "RMC 活跃时 RTH 模式速度反馈仍=RMC 对地速度，got ({},{})",
            p.vx,
            p.vy
        );
    }
}
