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
use crate::gps::Gps;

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
}

impl Default for GpsHealthConfig {
    fn default() -> Self {
        GpsHealthConfig { invalid_hold_sec: 1.0 }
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
        self.last_status = if installed { GpsStatus::NoNewData } else { GpsStatus::NotInstalled };
    }

    pub fn config(&self) -> &GpsHealthConfig {
        &self.cfg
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

    /// 解析统计（诊断可见）：完整语句数 / 校验失败数 / 噪声字节数
    pub fn stats(&self) -> (u32, u32, u32) {
        (self.parser.sentences(), self.parser.checksum_errors(), self.parser.noise_bytes())
    }

    /// 喂入一批 NMEA 字节（串口噪声/分批到达都允许，解析器按行
    /// 缓冲）。`now_us` 是本批接收时刻（μs，判定无效定位持续时长）。
    /// 返回本批判定。
    pub fn push_bytes(&mut self, bytes: &[u8], now_us: u64) -> GpsStatus {
        if !self.installed {
            self.last_status = GpsStatus::NotInstalled;
            return self.last_status;
        }
        let st = if bytes.is_empty() {
            // 本批无新字节（串口静默）：有效定位断流计时照常推进
            self.stale_status(now_us)
        } else {
            self.parser.feed_bytes(bytes);

            // 坏校验/噪声字节/无效定位语句（quality=0、status=V）都会把
            // fix 置无效（gps.rs 解析器语义）：定位不可用，不污染 home，
            // 本批判不健康可见；有效帧则刷新断流计时并记 Fresh
            let now_valid = self.parser.fix().valid;
            if now_valid {
                self.last_fix_us = Some(now_us);
                GpsStatus::Fresh
            } else {
                GpsStatus::Unhealthy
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

    /// 控制拍取用：返回当前定位（可能无效）。调用方以 `fix().valid`
    /// 为准——无效定位不得产生可用位置（#27/#22），更不得记/动 home。
    pub fn take(&self) -> &GpsFix {
        self.parser.fix()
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
            "GPGGA,123519,{},{},{},{},{},08,0.9,545.4,M,46.9,M,,*",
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

    /// 有效定位：Fresh + 记下首个有效定位为回家点
    #[test]
    fn fresh_fix_records_home() {
        let mut b = GpsBoundary::new(true);
        let s = gga("4807.038", "01131.000", 1);
        assert_eq!(b.push_bytes(s.as_bytes(), 1_000_000), GpsStatus::Fresh);
        assert!(b.fix().valid);
        let home = b.home().expect("首个有效定位应记为 home");
        assert!((home.lat_deg - 48.1173).abs() < 0.001);
        assert!((home.lon_deg - 11.5167).abs() < 0.001);
    }

    /// 已有 home 不被后续定位覆盖（起飞点语义）
    #[test]
    fn home_not_overwritten() {
        let mut b = GpsBoundary::new(true);
        let s1 = gga("4807.038", "01131.000", 1);
        b.push_bytes(s1.as_bytes(), 1_000_000);
        let s2 = gga("4808.000", "01132.000", 1);
        b.push_bytes(s2.as_bytes(), 2_000_000);
        let home = b.home().unwrap();
        assert!((home.lat_deg - 48.1173).abs() < 0.001, "home 必须仍是起飞点");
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

    /// 定位丢失：断流超过 invalid_hold_sec 判不健康；恢复后 Fresh
    #[test]
    fn fix_loss_then_recover() {
        let mut b = GpsBoundary::new(true);
        let s1 = gga("4807.038", "01131.000", 1);
        b.push_bytes(s1.as_bytes(), 1_000_000);
        // 2.5s 后才再来一帧，且该帧无效（status=V 的 RMC 简化：GGA quality=0）
        let s2 = gga("4807.038", "01131.000", 0);
        let st = b.push_bytes(s2.as_bytes(), 3_500_000);
        assert_eq!(st, GpsStatus::Unhealthy, "断流 2.5s + 无效帧必须判不健康");
        assert!(!b.fix().valid);
        // 恢复有效定位：Fresh（home 仍是起飞点）
        let s3 = gga("4808.500", "01133.000", 1);
        assert_eq!(b.push_bytes(s3.as_bytes(), 4_000_000), GpsStatus::Fresh);
        assert!(b.fix().valid);
        let home = b.home().unwrap();
        assert!((home.lat_deg - 48.1173).abs() < 0.001, "断流恢复后 home 仍是起飞点");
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
        // 随后正常语句照常解析
        let s = gga("4807.038", "01131.000", 1);
        assert_eq!(b.push_bytes(s.as_bytes(), 2_000_000), GpsStatus::Fresh);
        assert!(b.home().is_some());
    }

    /// set_installed(false) 清空解析状态（断开传感器不残留旧定位/home）
    #[test]
    fn disconnect_clears_state() {
        let mut b = GpsBoundary::new(true);
        let s = gga("4807.038", "01131.000", 1);
        b.push_bytes(s.as_bytes(), 1_000_000);
        assert!(b.home().is_some());
        b.set_installed(false);
        assert!(b.home().is_none());
        assert_eq!(b.status(), GpsStatus::NotInstalled);
        b.set_installed(true);
        assert!(b.home().is_none(), "重装后不得残留旧 home");
        assert!(!b.fix().valid);
    }
}
