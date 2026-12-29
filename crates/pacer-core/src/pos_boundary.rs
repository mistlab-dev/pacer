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
                        //   + EMA（原路径，既有场景数值逐位不变）。
                        //
                        // RMC 航向 course_deg 是真北参考 0–360°（顺时针），
                        // 局部平面 x=北/y=东（#27）：vx = v·cos(course)，
                        // vy = v·sin(course)。速度小于 0.1 m/s 时航向不可
                        // 信（静止时 RMC course 抖动大），置 0 视为悬停。
                        // 差分路径的尖峰限幅（POS_DIFF_V_MAX_MPS）与 EMA
                        // 平滑照旧只作用于差分速度；RMC 速度本身是物理
                        // 测量，不经过差分限幅（量级 ≤ 真实机体速度）。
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
                        // #79 复验三：RMC 对地速度 → 世界系水平速度（x=北，
                        // y=东；course 真北参考顺时针，与 #27 局部平面同向）
                        // 只要 fix 携带速度字段（标准 GGA+RMC 流）就**始终**
                        // 走 RMC 路径：v<0.1 时速度置 0（悬停）——静止时
                        // course 抖动大不可信，但速度模长可信且 ≈0。**不得
                        // 回退差分路径**：悬停定点恰是速度≈0 的工况，回退
                        // 会把逐帧独立位置噪声的差分假速度（±1.5m/0.1s 帧
                        // 距 → ±15m/s，限幅后 ±4m/s 等幅随机符号）灌进速
                        // 度环——速度反馈被噪声主导，定点闭环发散（c-wind
                        // 复现机理）。字段缺失（只接 GGA 的模块）才走差分。
                        let rmc_v = match (fix.speed_mps, fix.course_deg) {
                            (Some(v), Some(crs)) if v >= 0.1 => {
                                let rad = crate::math_util::deg2rad(crs);
                                Some((
                                    v * crate::math_util::cosf(rad),
                                    v * crate::math_util::sinf(rad),
                                ))
                            }
                            // 静止（v<0.1）：速度置 0（悬停），仍走 RMC 路径
                            (Some(_), Some(_)) => Some((0.0, 0.0)),
                            // 字段缺失：走差分路径（既有场景/只接 GGA 模块）
                            _ => None,
                        };
                        self.last_frame = Some(((lp.x, lp.y), now_us));
                        let (vx, vy) = match (rmc_v, raw_v, self.last_pos) {
                            // ① RMC 速度优先：直接采用（真实测量，无位置噪声）
                            (Some((rvx, rvy)), _, _) => (rvx, rvy),
                            // ② 差分路径（原实现，逐位不变）
                            (None, Some((rvx, rvy)), Some((prev, _))) => {
                                // EMA 平滑差分量化抖动：k 取 2/3（等效
                                // tau≈0.15s）——太慢的平滑给速度环引入
                                // 大滞后会打出欠阻尼振荡（CI 实测），太
                                // 快则量化抖动直通；0.1s 帧距下 2/3 折中
                                let k = 0.66;
                                (prev.vx + (rvx - prev.vx) * k,
                                 prev.vy + (rvy - prev.vy) * k)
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
    #[test]
    fn rmc_speed_becomes_world_velocity() {
        let mut b = PosBoundary::new(true);
        let mut f = fix(48.0, 11.0, true);
        f.speed_mps = Some(2.0);
        f.course_deg = Some(90.0);
        b.push_fix(&f, home(), 1_000_000);
        let p = b.take(1_000_000).expect("有效定位应有可用位置");
        assert!(p.vx.abs() < 1e-4, "正东航向 vx 应为 0，got {}", p.vx);
        assert!((p.vy - 2.0).abs() < 1e-4, "vy=2.0，got {}", p.vy);
        // 下一帧（0.1s 后，坐标不动）速度仍来自 RMC（差分=0 不覆盖）
        let mut f2 = fix(48.0, 11.0, true);
        f2.speed_mps = Some(2.0);
        f2.course_deg = Some(90.0);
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
        b.push_fix(&f0, home(), 1_000_000);
        let p0 = b.take(1_000_000).expect("首帧应有位置");
        assert!(p0.vx.abs() < 1e-6 && p0.vy.abs() < 1e-6, "静止 RMC 速度置 0");
        // 0.1s 后坐标跳 1.5m（纯位置噪声）但 RMC 仍报静止 → 速度仍 0
        // （不被差分假速度污染）
        let mut f_noise = fix(48.0000135, 11.0, true);
        f_noise.speed_mps = Some(0.05);
        f_noise.course_deg = Some(0.0);
        b.push_fix(&f_noise, home(), 1_100_000);
        let p1 = b.take(1_100_000).expect("应有可用位置");
        assert!(
            p1.vx.abs() < 1e-6 && p1.vy.abs() < 1e-6,
            "静止 RMC 不得回退差分（差分会把 1.5m 跳变折成 ±15m/s 假速度），got vx={} vy={}",
            p1.vx,
            p1.vy
        );
        // 速度字段缺失（只接 GGA 的模块）→ 回退差分路径：0.1s 北移
        // 0.2m（0.0000018° 纬度）→ 差分 vx=2.0，EMA(k=0.66) 后
        // vx = 0 + 2.0×0.66 ≈ 1.32
        let f1 = fix(48.0000153, 11.0, true);
        b.push_fix(&f1, home(), 1_200_000);
        let p2 = b.take(1_200_000).expect("应有可用位置");
        assert!(
            (p2.vx - 1.32).abs() < 0.2,
            "字段缺失应回退差分路径（EMA 后 vx≈1.32），got {}",
            p2.vx
        );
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
        b.push_fix(&f0, home(), 1_000_000);
        // 0.1s 后坐标跳 1.5m（噪声），RMC 速度仍 0
        // （0.0000135° 纬度 ≈ 1.5m，f64 字面量精度足够）
        let mut f1 = fix(48.0000135, 11.0, true);
        f1.speed_mps = Some(0.0);
        f1.course_deg = Some(0.0);
        b.push_fix(&f1, home(), 1_100_000);
        let p1 = b.take(1_100_000).expect("应有可用位置");
        assert!(
            p1.vx.abs() < 1e-6 && p1.vy.abs() < 1e-6,
            "RMC 速度=0 时位置噪声不得泄进速度反馈，got ({},{})",
            p1.vx,
            p1.vy
        );
    }
}
