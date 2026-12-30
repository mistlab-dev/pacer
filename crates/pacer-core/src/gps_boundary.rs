//! GPS/NMEA 输入边界 (#22)
//!
//! 约定与 #16 ToF 边界同一族（#37 口径）：上层给边界的每批字节带
//! **接收时刻**，边界区分四种状态——未装传感器 / 本批无新数据 /
//! 数据不健康（坏校验、无效定位）/ 有新定位。
//!
//! 复用 `pacer_core::gps::Gps` 既有 NMEA 解析与回家点记录（首个有效
//! 定位记为 home，之后不覆盖）。未装传感器时（固件默认）不解析、
//! 不记 home——行为与现网一致，不假装有定位。
//!
//! 不猜 GPS 型号与引脚、不占用调试/遥控串口：真实驱动就绪后把串口
//! 字节喂 [`GpsBoundary::push_bytes`] 即可；本模块不做返航动作。

use crate::gps::GpsFix;
use crate::gps::{Gps, GpsQualityConfig};

/// GPS 样本状态（#37 口径；与 #16 ToF 边界 SampleStatus 语义平行）
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GpsStatus {
    /// 未装传感器（固件默认；不解析、不记 home）
    NotInstalled,
    /// 本批没有新字节（串口静默）
    NoNewData,
    /// 数据不健康（坏校验语句 / 串口噪声 / 无效定位）
    Unhealthy,
    /// 有新的有效定位
    Fresh,
}

/// GPS 健康阈值（可调；取值依据见字段注释）
#[derive(Debug, Clone, Copy)]
pub struct GpsHealthConfig {
    /// 定位失效判定：距上次有效定位超过此时长（s）且最近解析的
    /// fix 无效，判 Unhealthy（1s：NMEA 1~10Hz 输出，正常流下远
    /// 到不了 1s 无有效帧）。
    pub invalid_hold_sec: f32,
    /// #79：解锁记录回家点的定位质量阈值（默认卫星数 ≥6、HDOP ≤2.0）。
    pub quality: GpsQualityConfig,
}

impl Default for GpsHealthConfig {
    fn default() -> Self {
        GpsHealthConfig {
            invalid_hold_sec: 1.0,
            quality: GpsQualityConfig::default(),
        }
    }
}

/// GPS 输入边界：NMEA 字节流进、过滤后的状态 + 定位出。
#[derive(Debug)]
pub struct GpsBoundary {
    installed: bool,
    cfg: GpsHealthConfig,
    /// 既有 NMEA 解析 + 回家点记录（pacer-core::gps，#27/#18）
    parser: Gps,
    /// 上次有效定位的接收时刻（μs）
    last_fix_us: Option<u64>,
    /// #79 复验四：上次解析出**带速度的有效 RMC** 的时刻（μs）。诊断
    /// 可见；速度新鲜度判定在 pos_boundary（以 push_speed 的调用时刻
    /// 为准），这里同步记录便于诊断与单测。
    last_rmc_speed_us: Option<u64>,
    /// 最近一次 push 的判定（诊断可见）
    last_status: GpsStatus,
    /// 累计不健康批数（诊断可见）
    unhealthy_count: u32,
}

impl GpsBoundary {
    pub fn new(installed: bool) -> Self {
        GpsBoundary {
            installed,
            cfg: GpsHealthConfig::default(),
            parser: Gps::new(),
            last_fix_us: None,
            last_rmc_speed_us: None,
            last_status: if installed { GpsStatus::NoNewData } else { GpsStatus::NotInstalled },
            unhealthy_count: 0,
        }
    }

    pub fn installed(&self) -> bool {
        self.installed
    }

    /// 运行中切换安装状态。切换时清空解析状态与计时
    /// （断开传感器不应残留旧定位/旧 home）。
    pub fn set_installed(&mut self, installed: bool) {
        self.installed = installed;
        self.parser = Gps::new();
        self.last_fix_us = None;
        self.last_rmc_speed_us = None;
        self.last_status = if installed { GpsStatus::NoNewData } else { GpsStatus::NotInstalled };
    }

    pub fn config(&self) -> &GpsHealthConfig {
        &self.cfg
    }

    /// #79：解锁沿记录回家点——内部先做完整质量判定（含数据未过期），
    /// 合格才把当前 fix 坐标记为 home（覆盖旧 home：每次解锁重新记录）。
    /// `now_us` 是当前时刻（μs），用于过期判定。
    ///
    /// 未安装 / 从未定位 / 数据过期（> invalid_hold_sec）时**先清空旧
    /// home 再返回 false**——上一飞留下的旧家点不得沿用（#79 复验：
    /// 降落上锁后移位、GPS 降级/过期再解锁，旧 home 会把失联返航引回
    /// 上次起飞点），本次飞行保持无回家点，失联只等待。
    ///
    /// 返回 true = 已记录；false = 质量不合格（无效定位 / 卫星数不足 /
    /// HDOP 过大 / 字段缺失 / 数据过期 / 未装），本次飞行保持无回家点。
    pub fn record_home_now(&mut self, now_us: u64) -> bool {
        if !self.installed {
            self.parser.clear_home();
            return false;
        }
        // 数据过期（距上次有效定位超过 invalid_hold_sec）视为质量不合格
        if let Some(fix_us) = self.last_fix_us {
            if now_us.saturating_sub(fix_us) > (self.cfg.invalid_hold_sec * 1_000_000.0) as u64 {
                self.parser.clear_home();
                return false;
            }
        } else {
            // 从未收到有效定位
            self.parser.clear_home();
            return false;
        }
        self.parser.set_quality_config(self.cfg.quality);
        self.parser.record_home_now()
    }

    /// 最近一批字节的判定（诊断可见；未装恒为 NotInstalled）
    pub fn status(&self) -> GpsStatus {
        if !self.installed {
            return GpsStatus::NotInstalled;
        }
        self.last_status
    }

    /// 累计不健康批数（诊断可见）
    pub fn unhealthy_count(&self) -> u32 {
        self.unhealthy_count
    }

    /// 已记录的回家点（None = 尚未记录）
    pub fn home(&self) -> Option<crate::gps::HomePoint> {
        self.parser.home()
    }

    /// 当前解析出的最近定位（可能无效；调用方必须以 valid 为准）
    pub fn fix(&self) -> &GpsFix {
        self.parser.fix()
    }

    /// #79 复验四：上次解析出带速度的有效 RMC 的时刻（μs；诊断可见，
    /// None = 从未收到）
    pub fn last_rmc_speed_us(&self) -> Option<u64> {
        self.last_rmc_speed_us
    }

    /// #79 复验四：取走「本批是否带来新 RMC 速度」。返回 Some((速度
    /// m/s, 航向 度)) = 本批 push_bytes 中解析出了带速度的有效 RMC，
    /// 调用方应立即把该速度喂给位置边界（pos_boundary::push_speed），
    /// 使**同一周期内 GGA 之后到达的新 RMC** 立即更新控制器用的
    /// vx/vy（真实串口逐字节到达，GGA 与 RMC 常分属不同控制拍）。
    /// None = 本批没有新 RMC 速度（旧 fix 重复喂入不产生新速度，
    /// 不得借此刷新任何数据时间）。
    pub fn take_new_rmc_speed(&mut self) -> Option<(f32, f32)> {
        if !self.parser.take_rmc_speed_updated() {
            return None;
        }
        let f = self.parser.fix();
        match (f.speed_mps, f.course_deg) {
            (Some(sp), Some(crs)) => Some((sp, crs)),
            // 低速且航向缺失：传出 (v, 0.0)——push_speed 的低速置零
            // 语义会按 v<0.1 处理为悬停速度（不依赖航向）。
            (Some(sp), None) if sp < 0.1 => Some((sp, 0.0)),
            // 有速度但航向缺失（残缺报文）：航向不可信，不传出——
            // 调用方不调 push_speed，速度反馈按 RMC 超时回退滤波差分
            // 路径处理（航向未知时不能把速度硬掰成朝北）。
            _ => None,
        }
    }

    /// 解析统计（诊断可见）：完整语句数 / 校验失败数 / 噪声字节数
    pub fn stats(&self) -> (u32, u32, u32) {
        (self.parser.sentences(), self.parser.checksum_errors(), self.parser.noise_bytes())
    }

    /// 喂入一批 NMEA 字节（串口噪声/分批到达都允许，解析器按行
    /// 缓冲）。`now_us` 是本批接收时刻（μs，判定无效定位持续时长）。
    /// 返回本批判定。
    ///
    /// 判定按 `feed_bytes` 前后的解析计数对比（产品评审 2026-12-19）：
    /// - 本批 `checksum_errors` 或 `noise_bytes` 增加，或新解析了语句
    ///   但 `fix().valid == false` → Unhealthy；
    /// - 本批新解析了语句且 `fix().valid == true` → 刷新 `last_fix_us`
    ///   并判 Fresh；
    /// - 三项计数均未增加（只收到半句缓冲）→ 不判 Unhealthy、不刷新
    ///   断流计时，按 `stale_status(now_us)` 判定——已有有效定位后
    ///   收到噪声字节不得误判 Fresh 并刷新断流计时；未收齐行的半句
    ///   不得在首次定位前误判 Unhealthy。
    pub fn push_bytes(&mut self, bytes: &[u8], now_us: u64) -> GpsStatus {
        if !self.installed {
            self.last_status = GpsStatus::NotInstalled;
            return self.last_status;
        }
        let st = if bytes.is_empty() {
            // 本批无新字节（串口静默）：有效定位断流计时照常推进
            self.stale_status(now_us)
        } else {
            let (sent0, ck0, noise0) = self.stats();
            self.parser.feed_bytes(bytes);
            let (sent1, ck1, noise1) = self.stats();

            // #79 复验四：本批解析出了带速度的有效 RMC → 记录接收时刻
            // （诊断可见）。速度向控制器的传递走 take_new_rmc_speed →
            // pos_boundary::push_speed（固件/仿真同一链路）。
            if self.parser.rmc_speed_updated() {
                self.last_rmc_speed_us = Some(now_us);
            }

            let new_sentences = sent1.saturating_sub(sent0);
            let new_bad = ck1.saturating_sub(ck0) + noise1.saturating_sub(noise0);
            if new_bad > 0 || (new_sentences > 0 && !self.parser.fix().valid) {
                // 坏校验/噪声字节/无效定位语句（quality=0、status=V）：
                // 定位不可用，不污染 home，本批判不健康可见
                GpsStatus::Unhealthy
            } else if new_sentences > 0 && self.parser.fix().valid {
                // 本批新解析出有效定位：刷新断流计时并记 Fresh
                self.last_fix_us = Some(now_us);
                GpsStatus::Fresh
            } else {
                // 半句缓冲（三项计数都没增加）：不判 Unhealthy、不刷新
                // 断流计时，按真实断流时长判定
                self.stale_status(now_us)
            }
        };
        if st == GpsStatus::Unhealthy {
            self.unhealthy_count = self.unhealthy_count.wrapping_add(1);
        }
        self.last_status = st;
        self.last_status
    }

    /// 有效定位断流判定：距上次**有效**定位超过 invalid_hold_sec 判
    /// 不健康（与最近 fix.valid 无关——静默期最后一条 fix 仍标有效，
    /// 但对控制层它已经太旧，不再作为可用定位来源）。
    fn stale_status(&self, now_us: u64) -> GpsStatus {
        if let Some(fix_us) = self.last_fix_us {
            if now_us.saturating_sub(fix_us) > (self.cfg.invalid_hold_sec * 1_000_000.0) as u64 {
                return GpsStatus::Unhealthy;
            }
        }
        GpsStatus::NoNewData
    }

    /// 控制拍取用：仅在传感器已装、最近判定非 Unhealthy 且 fix 有效时
    /// 返回当前定位；断流超过 invalid_hold_sec / 坏帧 / 未装 / 无效定位
    /// 一律返回 None（产品评审 2026-12-19：断流后最后一条 fix.valid 仍
    /// 为 true，但已过期不得作为可用定位放行——调用方无需再自行判
    /// valid，None 即"现在没有可用位置"，#27/#22）。
    pub fn take(&self) -> Option<&GpsFix> {
        if !self.installed
            || self.last_status == GpsStatus::Unhealthy
            || !self.parser.fix().valid
        {
            return None;
        }
        Some(self.parser.fix())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gps::nmea_checksum;
    // no_std crate 的测试里 std 宏/类型需显式引入（lib.rs 已 extern crate std）
    use std::format;
    use std::vec::Vec;

    fn hex_char(n: u8) -> char {
        if n < 10 {
            (b'0' + n) as char
        } else {
            (b'A' + n - 10) as char
        }
    }

    fn sentence(body: &str) -> heapless::String<160> {
        let cs = nmea_checksum(body);
        let mut s = heapless::String::new();
        s.push('$').ok();
        s.push_str(body).ok();
        s.push('*').ok();
        s.push(hex_char((cs >> 4) & 0x0F)).ok();
        s.push(hex_char(cs & 0x0F)).ok();
        s.push('\r').ok();
        s.push('\n').ok();
        s
    }

    fn gga(lat: &str, lon: &str, quality: u8) -> heapless::String<160> {
        sentence(&format!(
            "GPGGA,123519,{},{},{},{},{},08,0.9,545.4,M,46.9,M,,",
            lat, "N", lon, "E", quality
        ))
    }

    /// 未装：push/take 恒 NotInstalled，不解析、不记 home
    #[test]
    fn not_installed_is_inert() {
        let mut b = GpsBoundary::new(false);
        let s = gga("4807.038", "01131.000", 1);
        assert_eq!(b.push_bytes(s.as_bytes(), 0), GpsStatus::NotInstalled);
        assert!(b.home().is_none());
        assert!(!b.fix().valid);
    }

    /// 有效定位：Fresh + 解锁沿显式记录回家点（#79：解析器不自动记）
    #[test]
    fn fresh_fix_records_home() {
        let mut b = GpsBoundary::new(true);
        let s = gga("4807.038", "01131.000", 1);
        assert_eq!(b.push_bytes(s.as_bytes(), 1_000_000), GpsStatus::Fresh);
        assert!(b.fix().valid);
        // #79：解析器不自动记 home——解锁沿显式记录
        assert!(b.home().is_none(), "解析器不得自动记 home");
        assert!(b.record_home_now(1_000_000), "质量合格（sats=8, hdop=0.9）应记录");
        let home = b.home().expect("解锁沿应记为 home");
        assert!((home.lat_deg - 48.1173).abs() < 0.001);
        assert!((home.lon_deg - 11.5167).abs() < 0.001);
    }

    /// 已有 home 不被后续定位覆盖（起飞点语义；记录只在解锁沿发生）
    #[test]
    fn home_not_overwritten() {
        let mut b = GpsBoundary::new(true);
        let s1 = gga("4807.038", "01131.000", 1);
        b.push_bytes(s1.as_bytes(), 1_000_000);
        assert!(b.record_home_now(1_000_000));
        let s2 = gga("4808.000", "01132.000", 1);
        b.push_bytes(s2.as_bytes(), 2_000_000);
        let home = b.home().unwrap();
        assert!((home.lat_deg - 48.1173).abs() < 0.001, "home 必须仍是起飞点");
    }

    /// #79：解锁沿重新记录覆盖旧 home（下次解锁按同样规则重新记录）
    #[test]
    fn home_rerecorded_on_next_arm() {
        let mut b = GpsBoundary::new(true);
        let s1 = gga("4807.038", "01131.000", 1);
        b.push_bytes(s1.as_bytes(), 1_000_000);
        assert!(b.record_home_now(1_000_000));
        // 移动后的新解锁沿：覆盖式重新记录
        let s2 = gga("4808.000", "01132.000", 1);
        b.push_bytes(s2.as_bytes(), 2_000_000);
        assert!(b.record_home_now(2_000_000));
        let home = b.home().unwrap();
        assert!((home.lat_deg - 48.1333).abs() < 0.001, "新解锁点应覆盖旧 home");
        assert!((home.lon_deg - 11.5333).abs() < 0.001);
    }

    /// 坏校验语句：不健康、不污染 fix、不记错误 home
    #[test]
    fn bad_checksum_no_bad_home() {
        let mut b = GpsBoundary::new(true);
        // 位置"漂移很远"的错误坐标 + 故意破坏的校验和
        // （heapless::String 的 ToString 在 no_std 下需显式 trait，
        // 这里直接在 heapless::String 上操作末尾字节）
        let mut s = gga("9912.345", "17959.999", 1);
        // 去掉句尾 CRLF 再补一行（直接操作 heapless::String，不依赖
        // 其 ToString/ends_with——no_std 环境下 trait 可用性不同）
        while s.as_bytes().last() == Some(&b'\n') || s.as_bytes().last() == Some(&b'\r') {
            s.pop();
        }
        s.push('\r').ok();
        s.push('\n').ok();
        let bytes = s.as_bytes();
        // 破坏校验和字符（倒数第 4 个字节是校验和第二位）
        let n = bytes.len();
        let mut corrupted: Vec<u8> = bytes.to_vec();
        corrupted[n - 4] = b'0';
        assert_eq!(b.push_bytes(&corrupted, 1_000_000), GpsStatus::Unhealthy);
        assert!(!b.fix().valid, "坏帧不得产生有效定位");
        assert!(b.home().is_none(), "坏帧不得记 home");
        assert!(b.unhealthy_count() >= 1);
    }

    /// 无效定位语句（quality=0）：不记 home、判不健康
    #[test]
    fn invalid_fix_no_home() {
        let mut b = GpsBoundary::new(true);
        let s = gga("4807.038", "01131.000", 0);
        assert_eq!(b.push_bytes(s.as_bytes(), 1_000_000), GpsStatus::Unhealthy);
        assert!(!b.fix().valid);
        assert!(b.home().is_none(), "无效定位不得记 home");
    }

    /// 定位丢失：断流超过 invalid_hold_sec 判不健康；恢复后 Fresh。
    /// #79：解锁沿记录在断流前完成——恢复后 home 仍是解锁点（不自动
    /// 重记，解析器/边界都不自动记）。
    #[test]
    fn fix_loss_then_recover() {
        let mut b = GpsBoundary::new(true);
        let s1 = gga("4807.038", "01131.000", 1);
        b.push_bytes(s1.as_bytes(), 1_000_000);
        assert!(b.record_home_now(1_000_000), "解锁沿记录");
        // 2.5s 后才再来一帧，且该帧无效（status=V 的 RMC 简化：GGA quality=0）
        let s2 = gga("4807.038", "01131.000", 0);
        let st = b.push_bytes(s2.as_bytes(), 3_500_000);
        assert_eq!(st, GpsStatus::Unhealthy, "断流 2.5s + 无效帧必须判不健康");
        assert!(!b.fix().valid);
        // 恢复有效定位：Fresh（home 仍是解锁点）
        let s3 = gga("4808.500", "01133.000", 1);
        assert_eq!(b.push_bytes(s3.as_bytes(), 4_000_000), GpsStatus::Fresh);
        assert!(b.fix().valid);
        let home = b.home().unwrap();
        assert!((home.lat_deg - 48.1173).abs() < 0.001, "断流恢复后 home 仍是解锁点");
    }

    /// 串口噪声字节（非 ASCII）：丢弃计数、不污染解析、不记 home
    #[test]
    fn noise_bytes_dropped() {
        let mut b = GpsBoundary::new(true);
        let noise: [u8; 8] = [0xFF, 0x00, 0xC3, 0x28, 0x7F, 0xA5, 0x5A, 0x81];
        let st = b.push_bytes(&noise, 1_000_000);
        assert_eq!(st, GpsStatus::Unhealthy);
        assert!(b.home().is_none());
        assert!(!b.fix().valid);
        // 随后正常语句照常解析；解锁沿按质量规则记录
        let s = gga("4807.038", "01131.000", 1);
        assert_eq!(b.push_bytes(s.as_bytes(), 2_000_000), GpsStatus::Fresh);
        assert!(b.record_home_now(2_000_000));
        assert!(b.home().is_some());
    }

    /// 已有有效定位后收到噪声字节：必须判 Unhealthy，且不得刷新
    /// 断流计时（噪声不是有效定位）
    #[test]
    fn noise_after_valid_fix_is_unhealthy_no_timer_refresh() {
        let mut b = GpsBoundary::new(true);
        let s = gga("4807.038", "01131.000", 1);
        assert_eq!(b.push_bytes(s.as_bytes(), 1_000_000), GpsStatus::Fresh);
        assert!(b.take().is_some(), "有效定位 take 应放行");
        // 收到噪声字节：判 Unhealthy
        let noise: [u8; 4] = [0xFF, 0x00, 0xC3, 0x28];
        assert_eq!(b.push_bytes(&noise, 1_100_000), GpsStatus::Unhealthy);
        assert!(b.take().is_none(), "Unhealthy 批次后 take 不得放行");
        // 断流计时未被噪声刷新：距 last_fix_us 1.5s 的静默批必须判
        // Unhealthy（若被误刷成 1.1s 会判 NoNewData）
        let st = b.push_bytes(&[], 2_600_000);
        assert_eq!(
            st,
            GpsStatus::Unhealthy,
            "断流计时必须从 last_fix_us=1.0s 起算，不得被噪声刷新"
        );
    }

    /// 半句缓冲（未收齐 \n）：三项计数不增——不判 Unhealthy、不刷新断流计时
    #[test]
    fn partial_line_is_no_new_data() {
        let mut b = GpsBoundary::new(true);
        // 首次定位前先喂半句（无行尾）：不得误判 Unhealthy
        let full = gga("4807.038", "01131.000", 1);
        let bytes = full.as_bytes();
        let (body, tail) = bytes.split_at(bytes.len() - 2); // tail = "\r\n"
        let (head1, head2) = body.split_at(body.len() / 2);
        assert_eq!(
            b.push_bytes(head1, 500_000),
            GpsStatus::NoNewData,
            "半句缓冲不得在首次定位前误判 Unhealthy"
        );
        assert!(!b.fix().valid);
        // 喂完剩余半句（含行尾）：完整语句解析出有效定位 → Fresh
        let mut rest: Vec<u8> = head2.to_vec();
        rest.extend_from_slice(tail);
        assert_eq!(b.push_bytes(&rest, 600_000), GpsStatus::Fresh);
        assert!(b.fix().valid);
        // 有效定位后隔 0.5s 再喂半句：不刷新断流计时，0.5s < 1.0s 判 NoNewData
        assert_eq!(
            b.push_bytes(head1, 1_100_000),
            GpsStatus::NoNewData,
            "半句不得刷新断流计时"
        );
        // 再隔 0.6s 静默批：距 last_fix_us=0.6s 已 1.1s > 1.0s → Unhealthy
        assert_eq!(b.push_bytes(&[], 1_700_000), GpsStatus::Unhealthy);
    }

    /// take() 门控：未装 / Unhealthy / 无效定位 / 断流超时都返回 None；
    /// 断流超过 invalid_hold_sec 后过期 fix（valid 仍为 true）不得放行
    #[test]
    fn take_gated_on_status_and_validity() {
        let mut b = GpsBoundary::new(true);
        // 未装
        let b0 = GpsBoundary::new(false);
        assert!(b0.take().is_none(), "未装 take 必须 None");
        // 有效定位后 take 放行
        let s = gga("4807.038", "01131.000", 1);
        assert_eq!(b.push_bytes(s.as_bytes(), 1_000_000), GpsStatus::Fresh);
        assert!(b.take().is_some());
        // 坏帧 → Unhealthy → take None
        let mut corrupted: Vec<u8> = s.as_bytes().to_vec();
        let n = corrupted.len();
        corrupted[n - 4] = b'0';
        assert_eq!(b.push_bytes(&corrupted, 1_100_000), GpsStatus::Unhealthy);
        assert!(b.take().is_none(), "Unhealthy 批次后 take 必须 None");
        // 静默超过 invalid_hold_sec：最后一条 fix.valid 视情况仍可能为
        // true（这里上一批是坏校验帧，valid 已被解析器清零，所以先用
        // 一条有效帧重新建立），take 必须不放行过期定位
        let s2 = gga("4807.038", "01131.000", 1);
        assert_eq!(b.push_bytes(s2.as_bytes(), 2_000_000), GpsStatus::Fresh);
        assert!(b.fix().valid);
        assert!(b.take().is_some());
        b.push_bytes(&[], 5_000_000); // 距 last_fix_us=2.0s 已 3s > 1.0s
        assert_eq!(b.status(), GpsStatus::Unhealthy);
        assert!(b.take().is_none(), "断流超时后过期 fix 不得放行");
        assert!(b.fix().valid, "过期 fix 本身 valid 标志不变（由 take 门控）");
    }

    /// set_installed(false) 清空解析状态（断开传感器不残留旧定位/home）
    #[test]
    fn disconnect_clears_state() {
        let mut b = GpsBoundary::new(true);
        let s = gga("4807.038", "01131.000", 1);
        b.push_bytes(s.as_bytes(), 1_000_000);
        assert!(b.record_home_now(1_000_000));
        assert!(b.home().is_some());
        b.set_installed(false);
        assert!(b.home().is_none());
        assert_eq!(b.status(), GpsStatus::NotInstalled);
        b.set_installed(true);
        assert!(b.home().is_none(), "重装后不得残留旧 home");
        assert!(!b.fix().valid);
    }

    /* ---- #79：解锁沿记录回家点的质量判定（含过期维度） ---- */

    /// 数据过期（距上次有效定位 > invalid_hold_sec）：fix.valid 仍为
    /// true，但 record_home_now 必须拒绝——过期数据不得当起飞点
    #[test]
    fn record_home_rejected_when_fix_expired() {
        let mut b = GpsBoundary::new(true);
        let s = gga("4807.038", "01131.000", 1);
        b.push_bytes(s.as_bytes(), 1_000_000);
        assert!(b.fix().valid);
        // 1.5s 静默（> 1.0s invalid_hold_sec）：数据过期
        b.push_bytes(&[], 2_500_000);
        assert_eq!(b.status(), GpsStatus::Unhealthy);
        assert!(b.fix().valid, "过期 fix 本身 valid 标志不变");
        assert!(
            !b.record_home_now(2_500_000),
            "过期数据视为质量不合格，不得记录 home"
        );
        assert!(b.home().is_none());
        // 恢复新鲜定位后可记录
        b.push_bytes(s.as_bytes(), 3_000_000);
        assert!(b.record_home_now(3_000_000));
        assert!(b.home().is_some());
    }

    /// 卫星数不足（sats=5 < 6）：定位有效但解锁沿不得记录 home
    #[test]
    fn record_home_rejected_low_sats() {
        let mut b = GpsBoundary::new(true);
        let s = gga("4807.038", "01131.000", 1);
        // 直接构造 sats=5 的语句（gga() 固定 08 颗，这里手写 body）
        let body = "GPGGA,123519,4807.038,N,01131.000,E,1,5,0.9,545.4,M,46.9,M,,";
        let s5 = sentence(body);
        assert_eq!(b.push_bytes(s5.as_bytes(), 1_000_000), GpsStatus::Fresh);
        assert!(b.fix().valid, "卫星数不足只是质量不合格，定位仍有效");
        assert!(!b.record_home_now(1_000_000));
        assert!(b.home().is_none());
        // 合格帧（sats=8）到达后可记录
        assert_eq!(b.push_bytes(s.as_bytes(), 1_100_000), GpsStatus::Fresh);
        assert!(b.record_home_now(1_100_000));
        assert!(b.home().is_some());
    }

    /// HDOP 过大（2.1 > 2.0）：解锁沿不得记录 home
    #[test]
    fn record_home_rejected_high_hdop() {
        let mut b = GpsBoundary::new(true);
        let body = "GPGGA,123519,4807.038,N,01131.000,E,1,8,2.1,545.4,M,46.9,M,,";
        let s = sentence(body);
        assert_eq!(b.push_bytes(s.as_bytes(), 1_000_000), GpsStatus::Fresh);
        assert!(b.fix().valid);
        assert!(!b.record_home_now(1_000_000));
        assert!(b.home().is_none());
    }

    /// 质量字段缺失（短句无 sats/hdop）：解锁沿不得记录 home
    #[test]
    fn record_home_rejected_missing_quality_fields() {
        let mut b = GpsBoundary::new(true);
        let body = "GPGGA,123519,4807.038,N,01131.000,E,1";
        let s = sentence(body);
        assert_eq!(b.push_bytes(s.as_bytes(), 1_000_000), GpsStatus::Fresh);
        assert!(b.fix().valid);
        assert!(!b.record_home_now(1_000_000), "字段缺失视为质量不合格");
        assert!(b.home().is_none());
    }

    /// 阈值边界：sats=6 且 hdop=2.0（都等于阈值）→ 合格可记录
    #[test]
    fn record_home_boundary_sats6_hdop2_ok() {
        let mut b = GpsBoundary::new(true);
        let body = "GPGGA,123519,4807.038,N,01131.000,E,1,6,2.0,545.4,M,46.9,M,,";
        let s = sentence(body);
        assert_eq!(b.push_bytes(s.as_bytes(), 1_000_000), GpsStatus::Fresh);
        assert!(b.fix().valid);
        assert!(b.record_home_now(1_000_000), "sats=6/hdop=2.0 都在合格边界内");
        assert!(b.home().is_some());
    }

    /// 未装传感器：record_home_now 恒 false
    #[test]
    fn record_home_not_installed() {
        let mut b = GpsBoundary::new(false);
        let s = gga("4807.038", "01131.000", 1);
        b.push_bytes(s.as_bytes(), 1_000_000);
        assert!(!b.record_home_now(1_000_000));
        assert!(b.home().is_none());
    }

    /// 从未收到有效定位（last_fix_us=None）：record_home_now 恒 false
    #[test]
    fn record_home_never_had_fix() {
        let mut b = GpsBoundary::new(true);
        assert!(!b.record_home_now(1_000_000));
        assert!(b.home().is_none());
    }

    /* ---- #79 复验：二次解锁遇定位不合格/过期必须清空上一飞的旧 home ---- */

    /// 首飞合格解锁记 A → 降落上锁后定位降级（sats=5）二次解锁 →
    /// home() 必须变为 None（旧家点不得沿用，否则失联误返航到旧点）
    #[test]
    fn second_arm_degraded_gps_clears_old_home() {
        let mut b = GpsBoundary::new(true);
        // 首飞：合格定位解锁记 A
        let s_a = gga("4807.038", "01131.000", 1);
        b.push_bytes(s_a.as_bytes(), 1_000_000);
        assert!(b.record_home_now(1_000_000));
        assert!(b.home().is_some(), "首飞解锁应记录 home=A");
        // 降落上锁（未断电），移到 B 点后 GPS 降级：sats=5 < 6
        let s_b = sentence("GPGGA,123520,4808.500,N,01133.000,E,1,5,0.9,545.4,M,46.9,M,,");
        assert_eq!(b.push_bytes(s_b.as_bytes(), 2_000_000), GpsStatus::Fresh);
        assert!(b.fix().valid, "降级只是质量不合格，定位仍有效");
        // 二次解锁：不合格 → 旧 home 清空
        assert!(
            !b.record_home_now(2_000_000),
            "降级定位不得记录新 home"
        );
        assert!(
            b.home().is_none(),
            "二次解锁不合格必须清空上一飞的旧 home"
        );
        // 本次飞行失联只等待（无 home → pos=None → 永不满足转 Rth 条件）
        // 空中恢复合格定位也不得把空中位置记为回家点（解析器/边界都不自动记）
        let s_c = gga("4809.000", "01134.000", 1);
        assert_eq!(b.push_bytes(s_c.as_bytes(), 3_000_000), GpsStatus::Fresh);
        assert!(b.home().is_none(), "飞行中恢复合格定位也不得记空中位置");
        // 下次合格解锁沿才重新记录
        assert!(b.record_home_now(3_000_000));
        let h = b.home().expect("合格解锁沿应重新记录");
        assert!((h.lat_deg - 48.15).abs() < 0.001);
    }

    /// 首飞合格解锁记 A → 数据过期（> 1s 无有效定位）后二次解锁 →
    /// home() 必须变为 None
    #[test]
    fn second_arm_expired_gps_clears_old_home() {
        let mut b = GpsBoundary::new(true);
        let s_a = gga("4807.038", "01131.000", 1);
        b.push_bytes(s_a.as_bytes(), 1_000_000);
        assert!(b.record_home_now(1_000_000));
        assert!(b.home().is_some(), "首飞解锁应记录 home=A");
        // GPS 断流 2.5s（> invalid_hold_sec 1.0s）：数据过期
        b.push_bytes(&[], 3_500_000);
        assert_eq!(b.status(), GpsStatus::Unhealthy);
        // 二次解锁：过期 → 旧 home 清空
        assert!(!b.record_home_now(3_500_000), "过期数据不得记录 home");
        assert!(
            b.home().is_none(),
            "二次解锁数据过期必须清空上一飞的旧 home"
        );
    }

    /// 首飞合格解锁记 A → 未装传感器（拔掉 GPS）后二次解锁 →
    /// home() 必须变为 None
    #[test]
    fn second_arm_not_installed_clears_old_home() {
        let mut b = GpsBoundary::new(true);
        let s_a = gga("4807.038", "01131.000", 1);
        b.push_bytes(s_a.as_bytes(), 1_000_000);
        assert!(b.record_home_now(1_000_000));
        assert!(b.home().is_some());
        // 模拟运行中传感器被拔（不经过 set_installed 的清空路径，
        // 直接用 installed=false 的边界实例覆盖语义不成立——这里走
        // set_installed(false→true) 之外的真实路径：installed 状态
        // 翻转由 set_installed 负责，它本身已清空解析器。为覆盖
        // record_home_now 的未装分支，构造已记 home 后 installed
        // 直接置 false 的场景：经 set_installed(false) 后 home 已被
        // 清空，再验证 record_home_now 在未装下不记、不清出问题。
        b.set_installed(false);
        assert!(b.home().is_none(), "断开传感器已清空 home");
        assert!(!b.record_home_now(2_000_000), "未装 record_home_now 恒 false");
        assert!(b.home().is_none());
    }

    /// 从未定位（last_fix_us=None）但解析器已有 home（理论态：边界
    /// 层直接持有记过 home 的解析器）——record_home_now 也必须清空。
    /// 走真实路径：首飞记 home 后 set_installed(true) 重置解析器会
    /// 清 home，故此分支以「从未定位 + home=None」验证恒 false。
    #[test]
    fn second_arm_never_had_fix_clears_nothing_but_stays_none() {
        let mut b = GpsBoundary::new(true);
        assert!(!b.record_home_now(1_000_000));
        assert!(b.home().is_none());
        // 之后收到合格定位：解锁沿可正常记录（行为不变）
        let s = gga("4807.038", "01131.000", 1);
        b.push_bytes(s.as_bytes(), 1_100_000);
        assert!(b.record_home_now(1_100_000));
        assert!(b.home().is_some());
    }

    /* ---- #79 复验四：新 RMC 速度的传出 ---- */

    fn rmc_valid() -> heapless::String<160> {
        sentence("GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W")
    }

    /// GGA+RMC 同批：push_bytes 后 take_new_rmc_speed 返回该条 RMC 的
    /// 速度/航向，且取走即清（重复喂旧 fix 不产生新速度）
    #[test]
    fn same_batch_rmc_speed_taken_once() {
        let mut b = GpsBoundary::new(true);
        let s = gga("4807.038", "01131.000", 1);
        b.push_bytes(s.as_bytes(), 1_000_000);
        assert!(b.take_new_rmc_speed().is_none(), "只有 GGA 无新速度");
        // 同批 GGA+RMC
        let mut both: Vec<u8> = s.as_bytes().to_vec();
        let r = rmc_valid();
        both.extend_from_slice(r.as_bytes());
        b.push_bytes(&both, 1_100_000);
        let (sp, crs) = b
            .take_new_rmc_speed()
            .expect("本批带新 RMC 速度应传出");
        assert!((sp - 22.4f32 * 0.514_444).abs() < 1e-3, "sp={}", sp);
        assert!((crs - 84.4).abs() < 1e-3, "crs={}", crs);
        assert_eq!(b.last_rmc_speed_us(), Some(1_100_000));
        // 下一拍重复喂同一旧 fix（无新语句）：不得产生新速度
        b.push_bytes(s.as_bytes(), 1_200_000);
        assert!(b.take_new_rmc_speed().is_none(), "无新 RMC 不得传出速度");
    }

    /// 分拍到达：第 N 拍 GGA、第 N+1 拍 RMC——RMC 批的 take_new_rmc_speed
    /// 必须给出该周期的新速度（速度接收时刻 = RMC 到达批的时刻）
    #[test]
    fn split_batch_rmc_speed_arrives_on_next_tick() {
        let mut b = GpsBoundary::new(true);
        let s = gga("4807.038", "01131.000", 1);
        // 第 0 拍：GGA（无速度）
        b.push_bytes(s.as_bytes(), 0);
        assert!(b.take_new_rmc_speed().is_none());
        // 第 1 拍（2.5ms 后）：RMC
        let r = rmc_valid();
        b.push_bytes(r.as_bytes(), 2_500);
        let got = b.take_new_rmc_speed().expect("RMC 批应传出新速度");
        assert!((got.0 - 22.4f32 * 0.514_444).abs() < 1e-3);
        assert_eq!(b.last_rmc_speed_us(), Some(2_500));
        // RMC 先到、GGA 后到：GGA 批不得覆盖/清除速度（保留字段行为）
        let r2 = sentence("GPRMC,123520,A,4807.038,N,01131.000,E,010.0,090.0,230394,003.1,W");
        b.push_bytes(r2.as_bytes(), 200_000);
        let got2 = b.take_new_rmc_speed().expect("第二条 RMC 也应传出");
        assert!((got2.0 - 10.0f32 * 0.514_444).abs() < 1e-3, "应是最新的 RMC 速度");
        b.push_bytes(s.as_bytes(), 202_500);
        assert!(b.take_new_rmc_speed().is_none(), "GGA 批无新速度");
        assert!(b.fix().speed_mps.is_some(), "GGA 保留 RMC 速度字段");
    }
}
