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
                        // 速度由相邻有效定位差分估计（真实测量，不编造）：
                        // v = Δpos/Δt，帧距 < 0.05s 或 > 2s 不更新（过短是
                        // 重复帧噪声放大，过长差分失真）；毫米级定位量化
                        // 在 0.1s 帧距上折算 ±0.1m/s 抖动，直接进速度环会
                        // 打出抖振——EMA（tau≈0.3s）平滑后给控制层。无基
                        // 线时速度置 0（速度环视为静止，仅影响收敛速度）。
                        // #79：差分尖峰限幅（POS_DIFF_V_MAX_MPS）——带噪声
                        // GPS 下相邻帧坐标差可达 ±3m（折算 ±30 m/s 假速度
                        // 尖峰），直通 EMA 会把速度环打出抖振；机体物理
                        // 飞不过 ~2 m/s，超限的差分只可能是噪声，按上限
                        // 截断（保方向）。既有场景差分速度 ≤2 m/s 永不
                        // 触及，数值逐位不变。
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
                        self.last_frame = Some(((lp.x, lp.y), now_us));
                        let (vx, vy) = match (raw_v, self.last_pos) {
                            (Some((rvx, rvy)), Some((prev, _))) => {
                                // EMA 平滑差分量化抖动：k 取 2/3（等效
                                // tau≈0.15s）——太慢的平滑给速度环引入
                                // 大滞后会打出欠阻尼振荡（CI 实测），太
                                // 快则量化抖动直通；0.1s 帧距下 2/3 折中
                                let k = 0.66;
                                (prev.vx + (rvx - prev.vx) * k,
                                 prev.vy + (rvy - prev.vy) * k)
                            }
                            (Some((rvx, rvy)), None) => (rvx, rvy),
                            (None, Some((prev, _))) => (prev.vx, prev.vy),
                            (None, None) => (0.0, 0.0),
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
}
