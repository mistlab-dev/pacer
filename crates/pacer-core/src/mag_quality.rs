//! 磁力计数据质量防护 (#33)
//!
//! 背景：`filter.rs` 原来只判断磁力计非零就做磁融合——卡死的传感器
//! （I2C 挂死时数据长时间不变）、强电磁干扰（电机/电源）、未校准偏置
//! 都会被当成真实地磁参与姿态修正，把航向拉向错误方向。
//!
//! 本模块在磁数据进入姿态滤波**之前**做质量把关，纯软件、无硬件依赖：
//! 1. 模长范围检查：地磁模长明显偏小/偏大判为不可信；
//! 2. 卡死检查：三轴读数长时间完全不变判为不健康（I2C 挂死常见症状，
//!    与固件 IMU STALE 检查同一思路）；
//! 3. 异常突变检查：相邻样本模长突变过大判为受干扰（电机电流阶跃、
//!    上电浪涌都是毫秒级模长跳变；真实地磁在正常机动下变化平缓——
//!    方向变化已由姿态环覆盖，这里只看模长跳变，不误伤真实转弯）；
//! 4. 偏置/强干扰：持续地偏离参考地磁带（含未校准偏置把模长顶出带外）
//!    时不融合。
//!
//! 判为不可信的样本不进入姿态滤波（上层按"本拍无磁数据"处理，退回
//! 陀螺 + 加速度计）；恢复正常后需连续保持 `reacquire_sec` 才重新融合，
//! 避免干扰间歇抖动反复进出；重新融合走 Madgwick 既有 beta 修正通道，
//! 估计逐渐收敛，航向不跳变。
//!
//! 单位约定：磁通以 µT 为准（AK09916 灵敏度 0.15 µT/LSB，即 ICM-20948
//! 内置磁力计数据手册值；换算系数可配，上板后按真机读数复核）。
//! 阈值全部可调（`MagQualityConfig`），取值依据写在该常量处。

use crate::imu_types::Vec3;
use crate::math_util::sqrtf;

/// 磁质量判定结论
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MagStatus {
    /// 质量可信，允许磁融合
    Ok,
    /// 降权可信：模长在软门限带内（无卡死/突变），允许磁融合但
    /// 观测噪声按模长放大（filter.rs 弱融合，issue #62）
    Degraded,
    /// 本拍被拒：模长出带（含未校准偏置顶出带外 / 强干扰改模长）
    NormRange,
    /// 本拍被拒：相邻样本模长突变（电机电流阶跃/电源浪涌）
    Jump,
    /// 本拍被拒：读数卡死（长时间完全不变）
    Stale,
    /// 尚无样本（上电后第一拍之前）
    NoData,
}

/// 磁质量阈值配置（全部可调；默认值取值依据见各行注释）
#[derive(Debug, Clone, Copy)]
pub struct MagQualityConfig {
    /// 磁通换算：µT / LSB。ICM-20948 内置 AK09916 数据手册灵敏度
    /// 0.15 µT/LSB（16bit 输出）。驱动读出原始 LSB，模长检查按此换算
    /// 成 µT。上板后若换算系数不符真机读数，只改这一个参数。
    pub ut_per_lsb: f32,
    /// 地磁模长下限（µT）。地球磁场 25~65 µT，取 20 给未校准偏置（通常
    /// 小幅度）留裕量；低于此值接近铁磁材料屏蔽/量程边缘，不可信。
    pub norm_min_ut: f32,
    /// 地磁模长上限（µT）。取 90：正常地磁上限 65 µT + 中等硬铁偏置
    /// （~25 µT）仍在带内（偏置用方向偏离另查）；再大基本是电机/电源
    /// 强干扰。
    pub norm_max_ut: f32,
    /// 降权软门限上限（µT）。模长在 (norm_max_ut, norm_soft_max_ut] 且
    /// 无卡死/突变时判 Degraded：允许进入磁融合但观测噪声按模长放大
    /// （90 µT 时 k=1，220 µT 时 k=10，filter.rs）。取 220：PX4 真机
    /// 回归运动段电机磁干扰模长 138~206 µT（issue #62），覆盖最大值
    /// 留裕量；方向被干扰带偏的部分由弱融合低权重 + dyaw 门控兜住。
    /// 超过 220 µT 属强异常尖峰，仍然硬拒收。
    pub norm_soft_max_ut: f32,
    /// 相邻样本模长突变阈值（µT）。400Hz 下相邻两拍；电机 PWM 电流
    /// 阶跃在磁计上表现为毫秒级模长跳变（实测常见 >20 µT 级），正常
    /// 地磁 + 真实机动变化远小于此。留 15 µT 裕量。
    pub jump_ut: f32,
    /// 卡死判定时长（s）：三轴读数连续此时长完全不变判为不健康。
    /// 与固件 IMU STALE（2.5s）同量级；真实静止时磁计仍有噪声 LSB
    /// 抖动，不会误判。
    pub stale_sec: f32,
    /// 重新融合需连续可信时长（s）。干扰间歇抖动（几拍坏几拍好）时
    /// 防止磁融合反复进出；1s ≫ 单次干扰脉冲，又远小于失控累积时间。
    pub reacquire_sec: f32,
    /// 突变检查的冷却拍数：被 Jump 拒绝后，模长梯度检查暂停这么多拍
    /// （干扰阶跃后读数需几拍稳定，避免恢复沿再次触发 Jump 死循环）。
    pub jump_cool_ticks: u32,
}

impl Default for MagQualityConfig {
    fn default() -> Self {
        MagQualityConfig {
            ut_per_lsb: 0.15,
            norm_min_ut: 20.0,
            norm_max_ut: 90.0,
            norm_soft_max_ut: 220.0,
            jump_ut: 15.0,
            stale_sec: 2.0,
            reacquire_sec: 1.0,
            jump_cool_ticks: 40,
        }
    }
}

/// 磁力计质量监视器。逐拍 `push()` 最新原始磁通，返回本拍是否可信；
/// `ok()` 为当前累计判定（含重新融合窗口），上层用它决定磁数据是否
/// 进入姿态滤波。
#[derive(Debug, Clone)]
pub struct MagQuality {
    cfg: MagQualityConfig,
    status: MagStatus,
    /// 三轴读数冻结持续时长（s）——卡死（长时间完全不变）计时
    stuck_t: f32,
    /// 连续可信时长（s）——重新融合窗口计时
    trusted_t: f32,
    /// 当前累计判定：true = 允许磁融合（恢复窗口已过）
    accepted: bool,
    /// 上一拍模长（µT），None = 无历史
    prev_norm_ut: Option<f32>,
    /// 上一拍原始三轴（卡死比对）
    prev_raw: Vec3,
    /// 是否有上一拍原始三轴
    has_prev_raw: bool,
    /// Jump 拒绝后的冷却计数
    jump_cool: u32,
    /// 累计统计（诊断可见）
    reject_count: u32,
}

impl MagQuality {
    pub fn new(cfg: MagQualityConfig) -> Self {
        MagQuality {
            cfg,
            status: MagStatus::NoData,
            stuck_t: 0.0,
            trusted_t: 0.0,
            accepted: false,
            prev_norm_ut: None,
            prev_raw: Vec3::ZERO,
            has_prev_raw: false,
            jump_cool: 0,
            reject_count: 0,
        }
    }

    pub fn config(&self) -> &MagQualityConfig {
        &self.cfg
    }

    /// 上一拍判定（本拍的瞬时结论，不含重新融合窗口）
    pub fn status(&self) -> MagStatus {
        self.status
    }

    /// 当前累计判定：true = 本拍磁数据允许进入姿态滤波
    pub fn ok(&self) -> bool {
        self.accepted
    }

    /// 本拍是否为降权可信（Degraded）：模长在软门限带内且无卡死/突变。
    /// 上层据此弱融合（观测噪声按模长放大）并禁止其锚定世界磁参考。
    /// 仅在 ok()==true 且本拍瞬时应答为降权带时为 true。
    pub fn degraded(&self) -> bool {
        self.accepted && self.status == MagStatus::Degraded
    }

    /// 累计被拒拍数（诊断可见）
    pub fn reject_count(&self) -> u32 {
        self.reject_count
    }

    /// 喂入一拍原始磁通（LSB）与 dt（s）。返回当前累计判定。
    ///
    /// `mag_all_zero`：驱动约定全零 = 本拍无磁数据（磁计未回数据），
    /// 按"无新数据"处理——不计拒绝、不推进卡死计时（数据流本身就
    /// 停了），保持现有判定不变。
    pub fn push(&mut self, mag_lsb: Vec3, dt: f32) -> bool {
        let all_zero = mag_lsb.x == 0.0 && mag_lsb.y == 0.0 && mag_lsb.z == 0.0;
        if all_zero {
            // 无磁数据流：不产生新证据，不计拒绝。但累计判定必须复位——
            // 若此前已融合随后断流，上层继续拿"已融合"状态会用陈旧航向；
            // 恢复数据后必须重新走满 reacquire_sec 重融合窗口（产品评审
            // 2026-12-19：NoData 时状态不得自相矛盾、不得绕过重融合窗口）。
            self.status = MagStatus::NoData;
            if dt > 0.0 {
                self.trusted_t = 0.0;
            }
            self.stuck_t = 0.0;
            self.accepted = false;
            self.prev_norm_ut = None;
            self.has_prev_raw = false;
            return false;
        }

        // 卡死检查：三轴完全不变持续 stale_sec（I2C 挂死/寄存器冻结）。
        // 真实传感器静止时也有 LSB 噪声，单拍相同不作判定，累计满窗口才拒。
        let frozen = self.has_prev_raw
            && mag_lsb.x == self.prev_raw.x
            && mag_lsb.y == self.prev_raw.y
            && mag_lsb.z == self.prev_raw.z;
        if dt > 0.0 {
            if frozen {
                self.stuck_t += dt;
            } else {
                self.stuck_t = 0.0;
            }
        }
        let stuck = self.stuck_t >= self.cfg.stale_sec;

        // 模长（µT）
        let norm_ut = sqrtf(
            mag_lsb.x * mag_lsb.x + mag_lsb.y * mag_lsb.y + mag_lsb.z * mag_lsb.z,
        ) * self.cfg.ut_per_lsb;

        // 突变检查：相邻样本模长跳变（冷却期内不查，防恢复沿连环触发）
        let jumped = if self.jump_cool > 0 {
            self.jump_cool -= 1;
            false
        } else if let Some(prev) = self.prev_norm_ut {
            (norm_ut - prev).abs() > self.cfg.jump_ut
        } else {
            false
        };

        let instant_ok =
            norm_ut >= self.cfg.norm_min_ut && norm_ut <= self.cfg.norm_max_ut;
        // 降权带：(norm_max_ut, norm_soft_max_ut]，卡死/突变检查同样有效
        //（强异常尖峰 > norm_soft_max_ut 或模长跳变仍硬拒收，issue #62）
        let instant_degraded = !instant_ok
            && norm_ut > self.cfg.norm_max_ut
            && norm_ut <= self.cfg.norm_soft_max_ut;

        let tick_ok = (instant_ok || instant_degraded) && !stuck && !jumped;

        // status 判定顺序（与旧版一致：卡死/突变优先于质量档位——
        // 卡死的正常模长数据必须仍然判 Stale 拒收，不能被 Ok 短路）
        self.status = if stuck {
            MagStatus::Stale
        } else if jumped {
            MagStatus::Jump
        } else if instant_ok {
            MagStatus::Ok
        } else if instant_degraded {
            MagStatus::Degraded
        } else {
            MagStatus::NormRange
        };

        if tick_ok {
            if dt > 0.0 {
                self.trusted_t += dt;
            }
            if !self.accepted && self.trusted_t >= self.cfg.reacquire_sec {
                // 连续可信满窗口 → 平稳重新融合（Madgwick 经 beta 修正
                // 逐渐收敛，无航向跳变）
                self.accepted = true;
            }
        } else {
            self.reject_count = self.reject_count.wrapping_add(1);
            if dt > 0.0 {
                self.trusted_t = 0.0;
            }
            self.accepted = false;
            if self.status == MagStatus::Jump {
                self.jump_cool = self.cfg.jump_cool_ticks;
            }
        }

        self.prev_norm_ut = Some(norm_ut);
        self.prev_raw = mag_lsb;
        self.has_prev_raw = true;
        self.accepted
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f32 = 1.0 / 400.0;

    /// 正常地磁（AK09916 下 ~45µT = 300 LSB）连续可信，恢复窗口后 accepted
    #[test]
    fn normal_field_accepted_after_window() {
        let mut q = MagQuality::new(MagQualityConfig::default());
        let mag = Vec3::new(300.0, 100.0, 200.0); // ~37µT
        let mut ok = false;
        for _ in 0..600 {
            ok = q.push(mag, DT);
        }
        assert!(ok, "正常地磁应进入融合");
        assert_eq!(q.status(), MagStatus::Ok);
    }

    /// 全零 = 无数据流：不拒绝、不计拒绝；累计判定复位（断流后 ok()==false，
    /// 上层退回陀螺+加计；恢复数据后须重新走满重融合窗口）
    #[test]
    fn zero_is_no_data_not_reject() {
        let mut q = MagQuality::new(MagQualityConfig::default());
        let mag = Vec3::new(300.0, 100.0, 200.0);
        for _ in 0..600 {
            q.push(mag, DT);
        }
        assert!(q.ok());
        let rejects = q.reject_count();
        assert!(!q.push(Vec3::ZERO, DT), "断流后累计判定必须复位为不可信");
        assert_eq!(q.reject_count(), rejects, "无数据流不计拒绝");
        assert_eq!(q.status(), MagStatus::NoData);
        // 恢复数据流：第一拍仍不可信（必须重新走满 reacquire_sec 窗口）
        assert!(!q.push(mag, DT), "恢复第一拍不得直接跳过重融合窗口");
    }

    /// 未校准偏置把模长顶出带外 → 拒绝融合；强异常（> 软门限）仍硬拒收；
    /// 软门限带内降权可信（Degraded，允许融合，#62）
    #[test]
    fn out_of_range_norm_rejected() {
        let mut q = MagQuality::new(MagQualityConfig::default());
        // 2000 LSB ≈ 300 µT：超过软门限 220 µT，强异常尖峰仍硬拒收
        let mag = Vec3::new(2000.0, 0.0, 0.0);
        for _ in 0..600 {
            let ok = q.push(mag, DT);
            assert!(!ok, "超软门限强异常不得进入磁融合");
        }
        assert_eq!(q.status(), MagStatus::NormRange);
        // 模长偏小（近零背景 + 负偏置抵消）
        let mut q2 = MagQuality::new(MagQualityConfig::default());
        let mag_small = Vec3::new(30.0, 0.0, 0.0); // 4.5 µT
        for _ in 0..600 {
            assert!(!q2.push(mag_small, DT), "偏小模长不得进入磁融合");
        }
    }

    /// 软门限带（90, 220] µT 且无卡死/突变 → Degraded 降权可信（#62）：
    /// 允许进入融合但本拍状态为降权（上层弱融合 + 禁止锚定磁参考）
    #[test]
    fn soft_band_norm_is_degraded() {
        let mut q = MagQuality::new(MagQualityConfig::default());
        // 1160 LSB ≈ 174 µT：PX4 回归运动段电机磁干扰模长均值，落在软门限带。
        // 从上电起恒定喂入：前 reacquire_sec=1.0s（400 拍）走重融合窗口，
        // 窗口满后 accepted，本拍状态 Degraded。
        let mag = Vec3::new(1160.0, 0.0, 0.0);
        for _ in 0..600 {
            q.push(mag, DT);
            assert_eq!(q.status(), MagStatus::Degraded, "恒定样本整段应为降权可信");
        }
        assert!(q.ok(), "reacquire 窗口满后应允许融合");
        assert!(q.degraded(), "降权可信查询接口");
        // 软门限边界下沿：91 µT 仍 Degraded；90 µT 恢复 Ok（k=1 正常区）
        let mut q3 = MagQuality::new(MagQualityConfig::default());
        let m91 = Vec3::new(607.0, 0.0, 0.0); // ≈91 µT
        for _ in 0..600 {
            q3.push(m91, DT);
        }
        assert_eq!(q3.status(), MagStatus::Degraded);
        let mut q4 = MagQuality::new(MagQualityConfig::default());
        let m90 = Vec3::new(600.0, 0.0, 0.0); // = 90 µT，正常区上沿
        for _ in 0..600 {
            q4.push(m90, DT);
        }
        assert_eq!(q4.status(), MagStatus::Ok);
        assert!(!q4.degraded(), "正常区不得标降权");
    }

    /// 软门限带的卡死/突变检查保持不变：降权带内模长跳变 >15 µT 仍 Jump 拒收
    #[test]
    fn soft_band_still_checks_jump_and_stale() {
        let mut q = MagQuality::new(MagQualityConfig::default());
        let base = Vec3::new(300.0, 100.0, 200.0); // ~37 µT 正常区
        for _ in 0..600 {
            q.push(base, DT);
        }
        assert!(q.ok());
        // 阶跃到 ~174 µT（软门限带内）：跳变 >15 µT 仍必须被拒（不能因
        // "落在降权带"放行突变尖峰）
        let spike = Vec3::new(1160.0, 0.0, 0.0);
        assert!(!q.push(spike, DT), "软门限带内的模长阶跃仍须 Jump 拒收");
        assert_eq!(q.status(), MagStatus::Jump);
        // 干扰持续、不再跳变：reacquire_sec 后以 Degraded 平稳重新融合
        for _ in 0..600 {
            q.push(spike, DT);
        }
        assert!(q.ok(), "持续可信 1s 后应平稳重新融合");
        assert_eq!(q.status(), MagStatus::Degraded);
    }

    /// 卡死：三轴长时间完全不变 → Stale，不进入磁融合
    #[test]
    fn stuck_data_rejected() {
        let mut q = MagQuality::new(MagQualityConfig::default());
        let mag = Vec3::new(300.0, 100.0, 200.0);
        // 先喂 600 拍（1.5s，< stale_sec）：卡死计时已累计但未到窗
        for _ in 0..600 {
            q.push(mag, DT);
        }
        assert!(q.ok());
        // 继续冻结：卡死总时长（前段 1.5s + 本段）满 stale_sec=2s 时必须被拒
        let mut rejected_at = None;
        for i in 0..1200u32 {
            let ok = q.push(mag, DT);
            if !ok {
                rejected_at = Some(i);
                break;
            }
        }
        let at = rejected_at.expect("卡死数据必须被拒绝");
        // 卡死判定按"冻结持续总时长"计：600 拍(1.5s) + at 拍 ≥ 2.0s
        // 浮点累计（600×2.5ms）压线不可靠（#43 九审教训），留 2 拍裕量
        let frozen_s = (600 + at + 2) as f32 * DT;
        assert!(
            frozen_s >= 2.0,
            "卡死判定应在冻结满 stale_sec 之后（at={} 拍，冻结 {:.3}s）",
            at,
            frozen_s
        );
        assert_eq!(q.status(), MagStatus::Stale);
    }

    /// 突变：相邻样本模长阶跃 > jump_ut → Jump 拒绝；冷却后恢复沿不再连环触发
    #[test]
    fn norm_jump_rejected_then_recovers() {
        let mut q = MagQuality::new(MagQualityConfig::default());
        let base = Vec3::new(300.0, 100.0, 200.0);
        for _ in 0..600 {
            q.push(base, DT);
        }
        assert!(q.ok());
        // 电机干扰阶跃：模长 +150 LSB ≈ +22.5 µT > 15 µT 阈值
        let spike = Vec3::new(450.0, 150.0, 300.0);
        assert!(!q.push(spike, DT), "模长阶跃必须被拒");
        assert_eq!(q.status(), MagStatus::Jump);
        // 干扰持续在带内且不再跳变：reacquire_sec 后重新融合
        for _ in 0..600 {
            q.push(spike, DT);
        }
        assert!(q.ok(), "持续可信 1s 后应平稳重新融合");
    }

    /// 真实机动（模长恒定、只转方向）不触发突变拒绝——突变检查只看模长
    #[test]
    fn rotation_does_not_trip_jump_check() {
        let mut q = MagQuality::new(MagQualityConfig::default());
        // 机体绕 z 转弯：水平分量方向转、模长不变
        let mut mag;
        let mut last_ok = false;
        for i in 0..800 {
            let ang = (i as f32) * 0.05;
            let (s, c) = (crate::math_util::sinf(ang), crate::math_util::cosf(ang));
            mag = Vec3::new(300.0 * c - 100.0 * s, 300.0 * s + 100.0 * c, 200.0);
            last_ok = q.push(mag, DT);
        }
        assert!(last_ok, "真实旋转不得被误拒（status={:?}）", q.status());
    }

    /// 间歇干扰：坏几拍好几拍，reacquire_sec 内不反复进入融合
    #[test]
    fn intermittent_interference_stays_out() {
        let mut q = MagQuality::new(MagQualityConfig::default());
        let good = Vec3::new(300.0, 100.0, 200.0);
        let bad = Vec3::new(900.0, 0.0, 0.0); // 超带
        // 100ms 周期：80ms 好 + 20ms 坏，循环 10s
        for _ in 0..100 {
            for _ in 0..320 {
                q.push(good, DT);
            }
            for _ in 0..80 {
                q.push(bad, DT);
            }
        }
        assert!(
            !q.ok(),
            "间歇干扰（坏窗 < reacquire_sec）不得进入融合"
        );
    }
}
