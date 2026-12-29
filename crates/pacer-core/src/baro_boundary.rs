//! 气压样本输入边界（#78，与芯片无关）
//!
//! 统一约定与 sensor_input::TofBoundary 同族：上层（固件/仿真）把
//! 原始气压样本（Pa + 采集时刻 μs）喂进 [`BaroBoundary`]，边界负责
//! 区分四种状态——未装 / 本拍无新数据 / 数据不健康 / 有效读数。
//! 控制层只见状态 + 过滤后的读数，不拿分不清语义的裸 None。
//!
//! 芯片无关：本模块只吃 Pa 浮点，不含任何型号/引脚/总线细节。
//! 驱动存在时把原始帧喂进 [`BaroBoundary::push`] 即可；未装时
//! `installed=false`，一切行为与现在一致（气压功能还由
//! `config::CFG_BARO_ENABLED` 总开关控制，默认关闭）。
//!
//! 健康检查（#78 正文"检查数据是否异常或过期"）：
//! * 过期——采集时刻距当前超过 `max_age_s` 按"无新数据"处理；
//! * 跳变——相邻有效样本的相对高度变化超过 `jump_m` 判总线错读，
//!   本帧丢弃（不更新参照）；
//! * 卡死——读数完全不变超过 `stale_sec` 判不健康（总线挂死特征；
//!   静止时真实气压计有量化噪声不会误判）。
//!
//! 异常/过期样本被丢弃并降级：气压不可用时控制层按高度源优先级
//! 退回 ToF（还有效时继续用 ToF）或悬停油门（全失效，失联等待
//! 保持定油门不降落——产品口径）。

use crate::config::{CFG_BARO_JUMP_M, CFG_BARO_MAX_AGE_S, CFG_BARO_STALE_SEC};

/// ISA 常量（国际标准大气，与芯片无关的物理换算）
/// 海平面标准气压（Pa）
pub const ISA_P0_PA: f32 = 101_325.0;
/// 海平面标准温度（K）
pub const ISA_T0_K: f32 = 288.15;
/// 对流层温度直减率（K/m）
pub const ISA_LAPSE_K_PER_M: f32 = 0.0065;
/// g/(R·L) 折算指数（压高公式 p = p0·(1 − L·h/T0)^(g/(R·L))）
pub const ISA_EXPONENT: f32 = 5.25588;
/// 1/k（压高公式反解用；alt_from_pressure 与 plant 合成同源，避免
/// 两处常数漂移）
pub const ISA_EXPONENT_INV: f32 = 1.0 / ISA_EXPONENT;

/// 传感器样本状态（与 sensor_input::SampleStatus 同口径）
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BaroStatus {
    /// 未装气压计（默认；控制层拿到的等价于"没有这个传感器"）
    NotInstalled,
    /// 本拍没有新数据（传感器在但本拍没有回新帧）/ 帧已过期
    NoNewData,
    /// 数据不健康（跳变/卡死检查未通过，本帧不可信）
    Unhealthy,
    /// 有新的有效读数
    Fresh,
}

/// 气压健康阈值（默认值来自 config::CFG_BARO_* 常量，文档见该处）
#[derive(Debug, Clone, Copy)]
pub struct BaroHealthConfig {
    /// 帧间新鲜度上限（s）：采集时刻距当前超过此值按"无新数据"处理
    pub max_age_s: f32,
    /// 相邻有效样本相对高度跳变阈值（m）
    pub jump_m: f32,
    /// 卡死判定时长（s）：读数完全不变超过此时长判不健康
    pub stale_sec: f32,
}

impl Default for BaroHealthConfig {
    fn default() -> Self {
        BaroHealthConfig {
            max_age_s: CFG_BARO_MAX_AGE_S,
            jump_m: CFG_BARO_JUMP_M,
            stale_sec: CFG_BARO_STALE_SEC,
        }
    }
}

/// 压高公式反解（ISA 对流层）：气压 Pa → 相对海平面高度 m。
/// p = p0·(1 − L·h/T0)^k → h = T0/L·(1 − (p/p0)^(1/k))。
/// 芯片无关：只依赖物理常数；p ≤ 0 或异常时返回 None。
pub fn altitude_from_pressure(p_pa: f32) -> Option<f32> {
    if !p_pa.is_finite() || p_pa <= 0.0 {
        return None;
    }
    let ratio = p_pa / ISA_P0_PA;
    // no_std：f32 没有 powf 方法，用 libm 的 C 实现
    let h = ISA_T0_K / ISA_LAPSE_K_PER_M * (1.0 - libm::powf(ratio, ISA_EXPONENT_INV));
    Some(h)
}

/// 气压输入边界：原始气压帧进、过滤后的状态 + 读数出。
#[derive(Debug, Clone)]
pub struct BaroBoundary {
    installed: bool,
    cfg: BaroHealthConfig,
    /// 最近一次被接受的有效帧（气压 Pa，采集时刻 μs）：跳变/卡死检查
    /// 的参照（不随 take 消失）
    last_good: Option<(f32, u64)>,
    /// 自上拍 take() 以来待取走的新有效读数（Pa）
    pending: Option<f32>,
    /// 最近一帧原始帧的采集时刻（含被拒帧——帧流是否中断以此判定）
    last_seen_us: Option<u64>,
    /// 读数冻结持续时长（s，按帧时间戳推进）
    frozen_s: f32,
    /// 最近一次 push 的判定（诊断可见）
    last_status: BaroStatus,
    /// 累计不健康帧数（诊断可见）
    unhealthy_count: u32,
}

impl BaroBoundary {
    pub fn new(installed: bool) -> Self {
        BaroBoundary::with_config(installed, BaroHealthConfig::default())
    }

    pub fn with_config(installed: bool, cfg: BaroHealthConfig) -> Self {
        BaroBoundary {
            installed,
            cfg,
            last_good: None,
            pending: None,
            last_seen_us: None,
            frozen_s: 0.0,
            last_status: if installed {
                BaroStatus::NoNewData
            } else {
                BaroStatus::NotInstalled
            },
            unhealthy_count: 0,
        }
    }

    pub fn installed(&self) -> bool {
        self.installed
    }

    /// 运行中切换安装状态。切换时清空待取读数与参照（断开传感器
    /// 不应残留旧读数）。
    pub fn set_installed(&mut self, installed: bool) {
        self.installed = installed;
        self.pending = None;
        self.last_good = None;
        self.last_seen_us = None;
        self.frozen_s = 0.0;
        self.last_status = if installed {
            BaroStatus::NoNewData
        } else {
            BaroStatus::NotInstalled
        };
    }

    pub fn config(&self) -> &BaroHealthConfig {
        &self.cfg
    }

    pub fn status(&self) -> BaroStatus {
        self.last_status
    }

    /// 累计不健康帧数（诊断可见）
    pub fn unhealthy_count(&self) -> u32 {
        self.unhealthy_count
    }

    /// 推进一拍：过期检查按当前时刻判——最近一帧距 now 超过
    /// max_age_s 时状态降为 NoNewData（数据过期被丢弃）。
    pub fn on_tick(&mut self, now_us: u64) {
        if !self.installed {
            return;
        }
        if let Some(seen) = self.last_seen_us {
            let age_s = now_us.saturating_sub(seen) as f32 / 1e6;
            if age_s > self.cfg.max_age_s {
                // 帧流中断/停发：本拍无可用新数据（待取读数一并失效，
                // 过期数据不得当新读数使用）
                self.pending = None;
                self.last_status = BaroStatus::NoNewData;
            }
        }
    }

    /// 喂一帧原始气压（Pa）+ 采集时刻 μs + 当前时刻 μs。
    /// 健康检查不通过的帧被挡下并置 Unhealthy（本帧丢弃，参照不动）。
    pub fn push(&mut self, pa: Option<f32>, sample_us: u64, now_us: u64) {
        if !self.installed {
            self.last_status = BaroStatus::NotInstalled;
            return;
        }
        let pa = match pa {
            Some(v) => v,
            None => {
                self.last_status = BaroStatus::NoNewData;
                return;
            }
        };
        // 有效性检查：每一帧（含第一帧——此前只在有 last_good 的跳变
        // 检查里隐式判，无效值一旦成为跳变/卡死参照，之后所有正常帧
        // 都会被当成跳变拒绝）。无效帧立即丢弃：不更新 last_good /
        // pending / frozen_s，下一帧正常气压成为基准正常输出。
        if !pa.is_finite() || pa <= 0.0 {
            self.last_status = BaroStatus::Unhealthy;
            self.unhealthy_count = self.unhealthy_count.wrapping_add(1);
            return;
        }
        // 过期帧：采集时刻距当前太久，丢弃（防旧帧当新读数）
        let age_s = now_us.saturating_sub(sample_us) as f32 / 1e6;
        if age_s > self.cfg.max_age_s {
            self.last_status = BaroStatus::NoNewData;
            return;
        }
        self.last_seen_us = Some(sample_us);
        // 卡死检查：与上一有效帧完全相等且持续超时判不健康。
        // 气压量化噪声下静止读数不会逐位相等，恒等是挂死特征。
        // 计时按相邻帧时间戳差推进（帧流正常时等于真实时长）。
        if let Some((last, last_us)) = self.last_good {
            if pa == last {
                let delta_s = sample_us.saturating_sub(last_us) as f32 / 1e6;
                self.frozen_s += delta_s.min(0.1);
                if self.frozen_s > self.cfg.stale_sec {
                    self.last_status = BaroStatus::Unhealthy;
                    self.unhealthy_count = self.unhealthy_count.wrapping_add(1);
                    return;
                }
            } else {
                self.frozen_s = 0.0;
            }
        }
        // 跳变检查：相对高度变化超阈判总线错读（参照不更新——连续
        // 两个错读帧互相参照会"洗白"，固定参照才能挡住）
        if let Some((last, _)) = self.last_good {
            let h_now = altitude_from_pressure(pa).unwrap_or(f32::MAX);
            let h_last = altitude_from_pressure(last).unwrap_or(f32::MAX);
            if (h_now - h_last).abs() > self.cfg.jump_m {
                self.last_status = BaroStatus::Unhealthy;
                self.unhealthy_count = self.unhealthy_count.wrapping_add(1);
                return;
            }
        }
        self.last_good = Some((pa, sample_us));
        self.pending = Some(pa);
        self.last_status = BaroStatus::Fresh;
    }

    /// 取走自上拍以来的新有效读数；未装/无新数据/过期/不健康都是
    /// None（控制层按高度源优先级降级，不假装有读数）。
    pub fn take(&mut self) -> Option<f32> {
        self.pending.take()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 海平面 → 压高公式往返：alt_from(0m) ≈ 0
    #[test]
    fn isa_sea_level_is_zero() {
        let h = altitude_from_pressure(ISA_P0_PA).unwrap();
        assert!(h.abs() < 0.1, "海平面气压应解出 0m，实际 {}", h);
    }

    /// 压高公式单调且量级正确：低空 ~12 Pa/m 换算量级正确
    #[test]
    fn isa_altitude_monotonic_and_sane() {
        let h_small = altitude_from_pressure(101_318.0).unwrap();
        assert!(
            h_small > 0.2 && h_small < 1.2,
            "7Pa 压差应解出 ~0.6m（低空 ~12Pa/m），实际 {}",
            h_small
        );
        let h60 = altitude_from_pressure(ISA_P0_PA - 720.0).unwrap();
        assert!(h60 > 50.0 && h60 < 70.0, "720Pa 压差应解出 ~60m，实际 {}", h60);
        let h_neg = altitude_from_pressure(ISA_P0_PA + 50.0).unwrap();
        assert!(h_neg < 0.0, "高于海平面气压应解出负高度，实际 {}", h_neg);
    }

    #[test]
    fn invalid_pressure_rejected() {
        assert!(altitude_from_pressure(0.0).is_none());
        assert!(altitude_from_pressure(-5.0).is_none());
        // 非有限输入（inf/nan）必须被入口校验挡下，不得穿透到压高公式
        assert!(altitude_from_pressure(f32::INFINITY).is_none());
        assert!(altitude_from_pressure(f32::NEG_INFINITY).is_none());
        assert!(altitude_from_pressure(f32::NAN).is_none());
    }

    /// 未装传感器：push/take 恒 None，状态 NotInstalled
    #[test]
    fn not_installed_yields_none() {
        let mut b = BaroBoundary::new(false);
        b.push(Some(101_325.0), 0, 0);
        assert_eq!(b.status(), BaroStatus::NotInstalled);
        assert_eq!(b.take(), None);
    }

    /// 正常样本：Fresh + take() 取走
    #[test]
    fn fresh_sample_passes() {
        let mut b = BaroBoundary::new(true);
        b.push(Some(101_318.0), 1000, 1000);
        assert_eq!(b.status(), BaroStatus::Fresh);
        assert_eq!(b.take(), Some(101_318.0));
        assert_eq!(b.take(), None, "取走后应清空");
    }

    /// 过期帧被丢弃：采集时刻早于 max_age_s 以上不产生读数
    #[test]
    fn stale_timestamp_dropped() {
        let mut b = BaroBoundary::new(true);
        // 1.5s 前采的帧（> 1.0s 上限）
        b.push(Some(101_318.0), 0, 1_500_000);
        assert_eq!(b.status(), BaroStatus::NoNewData);
        assert_eq!(b.take(), None, "过期数据不得当新读数");
    }

    /// 帧流停发：on_tick 推进后过期，之前 take() 未取走的读数一并失效
    #[test]
    fn flow_stall_expires_pending() {
        let mut b = BaroBoundary::new(true);
        b.push(Some(101_318.0), 1000, 1000);
        // 停发 2s：on_tick 降级
        b.on_tick(2_100_000);
        assert_eq!(b.status(), BaroStatus::NoNewData);
        assert_eq!(b.take(), None);
    }

    /// 跳变帧被拒：单帧大幅压差（> jump_m 相对高度）丢弃且参照不动——
    /// 下一正常帧仍可被接受（拒绝是单帧语义）
    #[test]
    fn jump_frame_rejected_then_recovery() {
        let mut b = BaroBoundary::new(true);
        b.push(Some(101_318.0), 1000, 1000);
        assert_eq!(b.take(), Some(101_318.0));
        // 总线错读：压差 ~40m（远超 1.0m 跳变门限）
        b.push(Some(101_318.0 - 480.0), 2000, 2000);
        assert_eq!(b.status(), BaroStatus::Unhealthy);
        assert_eq!(b.take(), None);
        assert_eq!(b.unhealthy_count(), 1);
        // 恢复：正常帧（与参照差 < 1m）通过——错读帧不得更新参照
        b.push(Some(101_318.0), 3000, 3000);
        assert_eq!(b.status(), BaroStatus::Fresh);
        assert_eq!(b.take(), Some(101_318.0));
    }

    /// 卡死帧被拒：读数恒定超过 stale_sec 判不健康（挂死特征）
    #[test]
    fn frozen_readings_rejected() {
        let mut b = BaroBoundary::new(true);
        // 45 拍 × 50ms = 2.25s 恒定读数（模拟合成数据无量化噪声的挂死）
        for k in 0..45u64 {
            b.push(Some(101_318.0), k * 50_000, k * 50_000);
            if k < 40 {
                assert_eq!(b.status(), BaroStatus::Fresh, "k={} 未超时前应为 Fresh", k);
            }
        }
        assert_eq!(b.status(), BaroStatus::Unhealthy, "恒定读数 2s 应判卡死");
    }

    /// 复验二阻塞项：第一帧无效气压（inf/-inf/nan/0/负数）必须被
    /// 挡下且不得存为参照——否则之后的正常气压会被一直当跳变拒绝。
    /// 每种无效值：该帧 Unhealthy + take() None + 参照未污染；随后
    /// 正常气压恢复 Fresh 并取回。
    #[test]
    fn invalid_first_frame_rejected_then_recovery() {
        let bad = [
            f32::INFINITY,
            f32::NEG_INFINITY,
            f32::NAN,
            0.0,
            -5.0,
        ];
        for (k, v) in bad.iter().enumerate() {
            let mut b = BaroBoundary::new(true);
            let t0 = (k as u64 + 1) * 1_000_000;
            b.push(Some(*v), t0, t0);
            assert_eq!(
                b.status(),
                BaroStatus::Unhealthy,
                "第一帧无效气压应判 Unhealthy: {:?}",
                v
            );
            assert_eq!(b.take(), None, "无效帧不得产生读数: {:?}", v);
            assert_eq!(b.unhealthy_count(), 1, "无效帧应计数: {:?}", v);
            // 参照未被污染：随后的正常气压直接 Fresh 并取回
            let good = 101_325.0;
            b.push(Some(good), t0 + 20_000, t0 + 20_000);
            assert_eq!(
                b.status(),
                BaroStatus::Fresh,
                "无效帧后正常气压应恢复 Fresh: {:?}",
                v
            );
            assert_eq!(b.take(), Some(good), "正常气压应取回: {:?}", v);
            // 再来一帧正常气压（差 < jump_m）仍通过：基准健康
            b.push(Some(good - 5.0), t0 + 40_000, t0 + 40_000);
            assert_eq!(b.status(), BaroStatus::Fresh, "bad={:?}", v);
            assert_eq!(b.take(), Some(good - 5.0), "bad={:?}", v);
        }
    }

    /// 无效帧出现在帧流中间（已有参照）：同样被挡下，参照与
    /// frozen_s 不动，下一帧正常气压恢复。
    #[test]
    fn invalid_midstream_frame_rejected() {
        let mut b = BaroBoundary::new(true);
        b.push(Some(101_318.0), 1000, 1000);
        assert_eq!(b.take(), Some(101_318.0));
        let count_before = b.unhealthy_count();
        // 中途一帧 NaN（总线错读特征之一）
        b.push(Some(f32::NAN), 2000, 2000);
        assert_eq!(b.status(), BaroStatus::Unhealthy);
        assert_eq!(b.take(), None);
        assert_eq!(b.unhealthy_count(), count_before + 1);
        // 参照仍是首帧：下一正常帧（与首帧差 < jump_m）恢复 Fresh
        b.push(Some(101_318.0), 3000, 3000);
        assert_eq!(b.status(), BaroStatus::Fresh);
        assert_eq!(b.take(), Some(101_318.0));
    }
}
