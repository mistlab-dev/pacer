//! 传感器样本输入边界 (#37 口径, #16 落地 ToF)
//!
//! 统一约定：上层（固件/仿真）给边界的每帧原始样本带**采集时刻**
//! （sensor 侧时间戳，μs），边界负责区分四种状态——
//!   未装传感器 / 本拍无新数据 / 数据不健康 / 有效读数。
//! 控制层只见状态 + 过滤后的读数，不再拿一个分不清语义的裸 None。
//!
//! #16（ToF）：原始测距帧进入 [`TofBoundary`]，健康检查（量程带、
//! 卡死、跳变）不通过的帧被挡下并给出 Unhealthy 状态；控制拍用
//! [`TofBoundary::take()`] 取走"自上拍以来的新有效读数"，没有新数据
//! 的拍返回 None（行为同现网 None 路径：高度估计按既有 TOF_TIMEOUT_S
//! 超时降级，失联等待口径不变——无读数保持进入悬停油门）。
//!
//! 不猜传感器型号与引脚、不接具体硬件驱动：驱动存在时把原始帧
//! （值 + 采集时刻）喂进 [`TofBoundary::push`] 即可；未装时
//! `installed=false`，一切行为与现在一致。

use crate::altitude::{TOF_MAX_MM, TOF_MIN_MM};

/// 传感器样本状态（#37 口径的统一表述）
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SampleStatus {
    /// 未装传感器（固件默认；控制层拿到的等价于"没有这个传感器"）
    NotInstalled,
    /// 本拍没有新数据（传感器在但本拍没有回新帧）
    NoNewData,
    /// 数据不健康（量程/卡死/跳变检查未通过，本帧不可信）
    Unhealthy,
    /// 有新的有效读数
    Fresh,
}

/// ToF 健康阈值（全部可调；取值依据见各字段注释）
#[derive(Debug, Clone, Copy)]
pub struct TofHealthConfig {
    /// 相邻有效帧跳变阈值（m）：50Hz 量级下真实高度变化远小于此
    /// （2.5m/s 竖直速度下相邻帧也只有 5cm），超出是 I2C 错读/位翻转。
    pub jump_m: f32,
    /// 卡死判定时长（s）：读数完全不变超过此时长判不健康（I2C 挂死
    /// 常见症状，与固件 IMU STALE 同思路；静止时 ToF 有 mm 级量化
    /// 噪声，不会误判）。
    pub stale_sec: f32,
    /// 帧间新鲜度上限（s）：采集时刻距当前超过此时长的帧按"无新数据"
    /// 处理（驱动停发但控制拍还在跑的场景，防止拿旧帧当新读数）。
    pub max_age_s: f32,
}

impl Default for TofHealthConfig {
    fn default() -> Self {
        TofHealthConfig {
            jump_m: 0.5,
            stale_sec: 1.0,
            max_age_s: 0.3,
        }
    }
}

/// ToF 输入边界：原始测距帧进、过滤后的状态 + 读数出。
#[derive(Debug, Clone)]
pub struct TofBoundary {
    installed: bool,
    cfg: TofHealthConfig,
    /// 最近一次被接受的有效帧（mm, 采集时刻 μs）：跳变/卡死检查的
    /// 参照（不随 take 消失）
    last_good: Option<(u16, u64)>,
    /// 自上拍 take() 以来待取走的新有效读数
    pending: Option<u16>,
    /// 上一次 take 走的读数（诊断可见）
    last_taken: Option<u16>,
    /// 读数冻结持续时长（s，按帧时间戳推进）
    frozen_s: f32,
    /// 最近一次 push 的判定（诊断可见）
    last_status: SampleStatus,
    /// 最近一帧原始帧的采集时刻（含被拒帧——帧流是否中断以此判定）
    last_seen_us: Option<u64>,
    /// 上一帧是否因量程带被拒（超量程/盲区期间高度可能任意变化，
    /// 恢复帧不得拿旧 last_good 当参照）
    last_range_rejected: bool,
    /// 累计不健康帧数（诊断可见）
    unhealthy_count: u32,
}

impl TofBoundary {
    pub fn new(installed: bool) -> Self {
        TofBoundary::with_config(installed, TofHealthConfig::default())
    }

    pub fn with_config(installed: bool, cfg: TofHealthConfig) -> Self {
        TofBoundary {
            installed,
            cfg,
            last_good: None,
            pending: None,
            last_taken: None,
            frozen_s: 0.0,
            last_status: if installed { SampleStatus::NoNewData } else { SampleStatus::NotInstalled },
            last_seen_us: None,
            last_range_rejected: false,
            unhealthy_count: 0,
        }
    }

    pub fn installed(&self) -> bool {
        self.installed
    }

    /// 运行中切换安装状态（未装 → 已装/已装 → 未装）。切换时清空
    /// 待取读数与参照（断开传感器不应残留旧读数）。
    pub fn set_installed(&mut self, installed: bool) {
        self.installed = installed;
        self.pending = None;
        self.last_good = None;
        self.last_taken = None;
        self.frozen_s = 0.0;
        self.last_seen_us = None;
        self.last_range_rejected = false;
        self.last_status = if installed { SampleStatus::NoNewData } else { SampleStatus::NotInstalled };
    }

    pub fn config(&self) -> &TofHealthConfig {
        &self.cfg
    }

    /// 最近一帧的判定（诊断可见；未装恒为 NotInstalled）
    pub fn status(&self) -> SampleStatus {
        if !self.installed {
            return SampleStatus::NotInstalled;
        }
        self.last_status
    }

    /// 累计不健康帧数（诊断可见）
    pub fn unhealthy_count(&self) -> u32 {
        self.unhealthy_count
    }

    /// 喂入一帧原始测距（mm）与其采集时刻（μs，传感器侧时钟）。
    /// `raw=None` 表示驱动本帧没有回数据（NoNewData，不计不健康）。
    /// `now_us` 是当前时刻（判定帧龄用）。
    pub fn push(&mut self, raw_mm: Option<u16>, t_us: u64, now_us: u64) -> SampleStatus {
        if !self.installed {
            self.last_status = SampleStatus::NotInstalled;
            return self.last_status;
        }
        let mm = match raw_mm {
            Some(mm) => mm,
            None => {
                self.last_status = SampleStatus::NoNewData;
                return self.last_status;
            }
        };

        // 帧龄检查：太旧的采集帧按"无新数据"（不装旧读数冒充新帧）
        let age_s = now_us.saturating_sub(t_us) as f32 / 1_000_000.0;
        if age_s > self.cfg.max_age_s {
            self.last_status = SampleStatus::NoNewData;
            return self.last_status;
        }

        // 量程带（盲区 / 超量程：读数不可信判 Unhealthy——帧被挡、
        // 计入 unhealthy_count；估计器按"没读到"降级。量程外期间
        // 高度可能任意变化，恢复帧不得拿旧 last_good 当参照）
        if !(TOF_MIN_MM..=TOF_MAX_MM).contains(&mm) {
            self.unhealthy_count = self.unhealthy_count.wrapping_add(1);
            self.last_status = SampleStatus::Unhealthy;
            self.last_range_rejected = true;
            return self.last_status;
        }

        // 卡死检查：读数完全不变超过 stale_sec（按帧时间戳推进）
        let dt_s = match self.last_good {
            Some((_, pt_us)) => t_us.saturating_sub(pt_us) as f32 / 1_000_000.0,
            None => 0.0,
        };
        // 参照失效判定（产品评审 2026-12-19）：旧 last_good 距当前帧
        // 间隔超过 max_age_s 时视为中间已断流。两条失效路径：
        // ①帧流中断（NoNewData/丢帧超 max_age_s，按帧间隔判定）；
        // ②上一帧因量程带被拒（超量程/盲区期间高度可能已任意变化）。
        // 失效时重置 frozen_s=0 并跳过旧 last_good 的跳变/卡死参照，
        // 恢复后首个量程内有效帧重新建立 last_good——否则恢复后的
        // 正常读数会被旧参照永久拒帧或单帧误判卡死。
        let gap_s = match self.last_seen_us {
            Some(pt_us) => t_us.saturating_sub(pt_us) as f32 / 1_000_000.0,
            None => 0.0,
        };
        let reference_valid = if gap_s > self.cfg.max_age_s || self.last_range_rejected {
            self.frozen_s = 0.0;
            false
        } else {
            true
        };
        self.last_seen_us = Some(t_us);
        self.last_range_rejected = false;
        if reference_valid {
            if let Some((last_mm, _)) = self.last_good {
                if dt_s > 0.0 {
                    if mm == last_mm {
                        self.frozen_s += dt_s;
                    } else {
                        self.frozen_s = 0.0;
                    }
                }
            }
            if self.frozen_s >= self.cfg.stale_sec {
                self.unhealthy_count = self.unhealthy_count.wrapping_add(1);
                self.last_status = SampleStatus::Unhealthy;
                return self.last_status;
            }

            // 跳变检查：与上一个有效帧差值过大（I2C 错读/位翻转特征）。
            // 野值帧丢弃且不清 frozen 计时（传感器还在，只是这帧不可信）。
            if let Some((last_mm, _)) = self.last_good {
                let delta = (mm as f32 - last_mm as f32).abs() / 1000.0;
                if delta > self.cfg.jump_m {
                    self.unhealthy_count = self.unhealthy_count.wrapping_add(1);
                    self.last_status = SampleStatus::Unhealthy;
                    return self.last_status;
                }
            }
        }

        self.last_good = Some((mm, t_us));
        self.pending = Some(mm);
        self.last_status = SampleStatus::Fresh;
        self.last_status
    }

    /// 控制拍取用：返回自上拍以来最新的有效读数（取走即消费，
    /// 下拍返回 None = 本拍无新数据）。健康帧之间的拍控制层拿到
    /// None，高度估计按既有超时口径降级。健康参照（last_good）
    /// 不随 take 消失——下一帧的卡死/跳变检查仍然成立。
    pub fn take(&mut self) -> Option<u16> {
        if !self.installed {
            return None;
        }
        let taken = self.pending.take();
        if let Some(mm) = taken {
            self.last_taken = Some(mm);
        }
        taken
    }

    /// 上一次 take 走的读数（诊断可见）
    pub fn last_taken(&self) -> Option<u16> {
        self.last_taken
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 未装传感器：push/take 恒 NotInstalled/None，行为与现网 None 一致
    #[test]
    fn not_installed_is_inert() {
        let mut b = TofBoundary::new(false);
        assert_eq!(b.status(), SampleStatus::NotInstalled);
        assert_eq!(b.push(Some(1000), 0, 0), SampleStatus::NotInstalled);
        assert_eq!(b.take(), None);
        assert_eq!(b.unhealthy_count(), 0);
    }

    /// 有效读数：Fresh + take 返回值；再次 take = 无新数据
    #[test]
    fn fresh_then_no_new_data() {
        let mut b = TofBoundary::new(true);
        assert_eq!(b.push(Some(1500), 1_000_000, 1_000_000), SampleStatus::Fresh);
        assert_eq!(b.take(), Some(1500));
        // 同一帧不重复给控制层
        assert_eq!(b.take(), None);
        assert_eq!(b.status(), SampleStatus::Fresh); // 上一帧仍是 Fresh
    }

    /// 盲区/超量程：合法物理态判 Unhealthy（帧被挡、计数），估计器路径收到 None
    #[test]
    fn out_of_range_blocked() {
        let mut b = TofBoundary::new(true);
        assert_eq!(b.push(Some(20), 0, 0), SampleStatus::Unhealthy); // 盲区
        assert_eq!(b.take(), None);
        assert_eq!(b.push(Some(4500), 0, 0), SampleStatus::Unhealthy); // 超量程
        assert_eq!(b.unhealthy_count(), 2);
        // 恢复有效读数照常放行
        assert_eq!(b.push(Some(1000), 0, 0), SampleStatus::Fresh);
        assert_eq!(b.take(), Some(1000));
    }

    /// 旧帧（采集时刻太老）：按无新数据处理，不冒充新读数
    #[test]
    fn stale_timestamp_treated_as_no_new_data() {
        let mut b = TofBoundary::new(true);
        // 帧龄 0.5s > max_age 0.3s
        assert_eq!(b.push(Some(1000), 0, 500_000), SampleStatus::NoNewData);
        assert_eq!(b.take(), None);
        assert_eq!(b.unhealthy_count(), 0, "旧帧不是传感器故障");
    }

    /// 卡死：读数冻结超过 stale_sec 判 Unhealthy
    #[test]
    fn frozen_readings_blocked() {
        let mut b = TofBoundary::new(true);
        // 1500mm 连续 0.9s（36 帧 @25ms）——未到 1s 窗，放行
        for i in 0..36u64 {
            assert_eq!(b.push(Some(1500), i * 25_000, i * 25_000), SampleStatus::Fresh);
            b.take();
        }
        // 第 1.0s 之后的冻结帧：判不健康
        let mut blocked = false;
        for i in 36..60u64 {
            let st = b.push(Some(1500), i * 25_000, i * 25_000);
            b.take();
            if st == SampleStatus::Unhealthy {
                blocked = true;
            }
        }
        assert!(blocked, "冻结超过 stale_sec 必须判不健康");
    }

    /// 跳变：与上一有效帧差 > jump_m 的帧被挡（野值不清卡死计时）
    #[test]
    fn jump_blocked() {
        let mut b = TofBoundary::new(true);
        assert_eq!(b.push(Some(1000), 0, 0), SampleStatus::Fresh);
        assert_eq!(b.take(), Some(1000));
        // 1.2m 突跳（> 0.5m 阈值）
        assert_eq!(b.push(Some(2200), 25_000, 25_000), SampleStatus::Unhealthy);
        assert_eq!(b.take(), None);
        // 正常帧照常
        assert_eq!(b.push(Some(1010), 50_000, 50_000), SampleStatus::Fresh);
        assert_eq!(b.take(), Some(1010));
    }

    /// 无新数据不计不健康；恢复后正常
    #[test]
    fn no_new_data_not_counted_unhealthy() {
        let mut b = TofBoundary::new(true);
        assert_eq!(b.push(Some(1000), 0, 0), SampleStatus::Fresh);
        b.take();
        for i in 1..10u64 {
            assert_eq!(b.push(None, i * 25_000, i * 25_000), SampleStatus::NoNewData);
        }
        assert_eq!(b.unhealthy_count(), 0);
        assert_eq!(b.push(Some(1010), 250_000, 250_000), SampleStatus::Fresh);
        assert_eq!(b.take(), Some(1010));
    }

    /// #85 复验阻塞 3（回归）：单一单调时基跨 2^24 μs（≈16.78s，DWT
    /// 32 位 /256 的回绕点）前后连续帧仍 Fresh。固件整改后采集时刻与
    /// now_us 同源（都用控制拍 tick*2500 的单调计数），本测试以同一
    /// 单调时基跨回绕点喂帧——若固件再把会回绕的 DWT 微秒值与单调
    /// tick 时基混用，帧龄在回绕点后算出 ~4.29e9 μs（> max_age 0.3s）
    /// 全部变 NoNewData，此测试即抓住。
    #[test]
    fn monotonic_us_across_224us_wrap_stays_fresh() {
        let mut b = TofBoundary::new(true);
        // 固件口径：t_us = now_us = tick * 2500（400Hz 控制拍）
        // 跨越 2^24 μs = 16_777_216 μs 的回绕点前后各喂若干帧
        let wrap_us: u64 = 1u64 << 24;
        let start_tick: u64 = wrap_us / 2500 - 20; // 回绕点前 20 拍
        for i in 0..60u64 {
            let tick = start_tick + i;
            let now_us = tick * 2500; // 单调递增，跨过 2^24 无回绕
            let st = b.push(Some(1500 + (i as u16) * 2), now_us, now_us);
            assert_eq!(
                st,
                SampleStatus::Fresh,
                "tick={} now_us={} 跨回绕点后帧必须仍是 Fresh（got {:?}）",
                tick,
                now_us,
                st
            );
            assert_eq!(b.take(), Some(1500 + (i as u16) * 2));
        }
        // 断言确实跨越了回绕点
        assert!((start_tick * 2500) < wrap_us && ((start_tick + 59) * 2500) > wrap_us);
    }

    /// 断流/超量程超过 max_age_s 后恢复：旧 last_good 不再作参照，
    /// 高度已变化的恢复帧判 Fresh 且 take() 放行（不永久锁死、不误判卡死）
    #[test]
    fn recovery_after_outage_reestablishes_reference() {
        let mut b = TofBoundary::new(true);
        // 1.0m 正常读数建立参照
        assert_eq!(b.push(Some(1000), 0, 0), SampleStatus::Fresh);
        assert_eq!(b.take(), Some(1000));
        // 断流超过 max_age_s（0.3s）：期间无帧
        // 恢复时高度已变为 2.2m（变化 1.2m > jump_m 0.5m）：
        // 旧参照已失效，新帧必须重新建立 last_good 并判 Fresh
        assert_eq!(
            b.push(Some(2200), 400_000, 400_000),
            SampleStatus::Fresh,
            "断流超 max_age 后恢复帧不得被旧参照拒绝"
        );
        assert_eq!(b.take(), Some(2200));
        // 后续连续帧照常 Fresh
        assert_eq!(b.push(Some(2210), 425_000, 425_000), SampleStatus::Fresh);
        assert_eq!(b.take(), Some(2210));

        // 超量程路径同样触发参照失效：1.0m → 超量程 0.4s → 2.2m 恢复
        let mut b2 = TofBoundary::new(true);
        assert_eq!(b2.push(Some(1000), 0, 0), SampleStatus::Fresh);
        assert_eq!(b2.take(), Some(1000));
        for i in 1..16u64 {
            assert_eq!(
                b2.push(Some(4500), i * 25_000, i * 25_000),
                SampleStatus::Unhealthy
            );
        }
        assert_eq!(
            b2.push(Some(2200), 400_000, 400_000),
            SampleStatus::Fresh,
            "超量程超 max_age 后恢复帧不得被旧参照拒绝"
        );
        assert_eq!(b2.take(), Some(2200));

        // 卡死误判路径：断流超 stale_sec 后首帧恰好回到原高度，
        // 不得因 dt_s 累计单帧直接误判卡死
        let mut b3 = TofBoundary::new(true);
        assert_eq!(b3.push(Some(1000), 0, 0), SampleStatus::Fresh);
        assert_eq!(b3.take(), Some(1000));
        assert_eq!(
            b3.push(Some(1000), 500_000, 500_000),
            SampleStatus::Fresh,
            "断流后同值首帧不得单帧误判卡死"
        );
        assert_eq!(b3.take(), Some(1000));
    }
}
