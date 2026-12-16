//! gps —— GPS 定位解析 + 起飞点（home）记录（纯软件，无硬件依赖）
//!
//! 范围限定（本模块仅软件部分）：
//! - 解析 NMEA 0183 GGA / RMC 语句得到纬度、经度和定位有效性；
//! - 定位有效时把首拍（起飞点）记为 home，之后不被后续定位覆盖；
//! - 无任何引脚分配、UART 外设初始化（USART1 为调试/CLI、USART3 为遥控，均不动）；
//! - 不含自动降落、返航（RTH）或失控行为改动；本模块不代表任何 GPS 硬件已接线。
//!
//! 输入格式：标准 NMEA 0183 ASCII 语句（以 '$' 开头，'*'+两位异或校验和结尾），
//! 按字节喂入（feed），缓冲上限 NMEA_MAX_LEN，超限或坏校验即标记为无效语句，不 panic。

use heapless::{String, Vec};

/// NMEA 语句缓冲上限（GGA/RMC 最长约 82 字符，留余量）
pub const NMEA_MAX_LEN: usize = 128;

/// 单条语句允许的最大逗号字段数（GGA 15 个、RMC 13 个，留余量）。
/// 超过即判整条语句无效，不 panic。
pub const MAX_FIELDS: usize = 32;

/// GPS 定位结果
#[derive(Debug, Clone, PartialEq)]
pub struct GpsFix {
    /// 纬度，十进制度，北纬为正
    pub lat_deg: f64,
    /// 经度，十进制度，东经为正
    pub lon_deg: f64,
    /// 定位有效性（GGA quality > 0 或 RMC status = 'A'）
    pub valid: bool,
}

impl GpsFix {
    pub const INVALID: GpsFix = GpsFix {
        lat_deg: 0.0,
        lon_deg: 0.0,
        valid: false,
    };
}

/// 起飞点（home）
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HomePoint {
    pub lat_deg: f64,
    pub lon_deg: f64,
}

/// GPS 状态机：字节流解析 + home 记录
#[derive(Debug)]
pub struct Gps {
    buf: String<NMEA_MAX_LEN>,
    /// 最近一次解析出的定位（无效语句时仍保留上一条有效结果，但 fix.valid 以最近解析为准）
    fix: GpsFix,
    home: Option<HomePoint>,
    /// 统计：收到的完整语句数 / 校验失败数 / 被丢弃的非 ASCII 噪声字节数
    sentences: u32,
    checksum_errors: u32,
    noise_bytes: u32,
}

impl Gps {
    pub const fn new() -> Self {
        Gps {
            buf: String::new(),
            fix: GpsFix::INVALID,
            home: None,
            sentences: 0,
            checksum_errors: 0,
            noise_bytes: 0,
        }
    }

    /// 喂入一个字节；遇到 '\n'（语句结束）即尝试解析缓冲内容。
    /// 无效/坏校验语句不 panic，只是不计入有效定位。
    pub fn feed(&mut self, byte: u8) {
        if byte == b'\n' || byte == b'\r' {
            if !self.buf.is_empty() {
                // 先把缓冲内容拷出，避免同时可变/不可变借用 self（parse_sentence 需要 &mut self）
                let line: String<NMEA_MAX_LEN> = self.buf.clone();
                self.buf.clear();
                self.parse_sentence(&line);
            }
            return;
        }
        // NMEA 是纯 ASCII 文本。0x80 以上的字节若 push 成 char 会变成 2 字节 UTF-8，
        // 后续字段切分（按字节下标切 &str）就可能落在字符边界之间而 panic。
        // 串口噪声里这种字节很常见，因此直接判整条语句作废，不进入缓冲。
        if !(0x20..=0x7E).contains(&byte) {
            self.buf.clear();
            self.noise_bytes += 1;
            return;
        }
        // 缓冲溢出：丢弃当前缓冲并计数，不 panic
        if self.buf.push(byte as char).is_err() {
            self.buf.clear();
            self.checksum_errors += 1;
        }
    }

    /// 便捷入口：一次喂入一段（含多行）字节流
    pub fn feed_bytes(&mut self, data: &[u8]) {
        for &b in data {
            self.feed(b);
        }
    }

    /// 当前定位
    pub fn fix(&self) -> &GpsFix {
        &self.fix
    }

    /// 已记录的 home（None 表示尚未记录）
    pub fn home(&self) -> Option<HomePoint> {
        self.home
    }

    /// 显式清除 home（仅此方法可清除，后续有效定位可重新记录）
    pub fn clear_home(&mut self) {
        self.home = None;
    }

    pub fn sentences(&self) -> u32 {
        self.sentences
    }

    pub fn checksum_errors(&self) -> u32 {
        self.checksum_errors
    }

    /// 被丢弃的非 ASCII 噪声字节数（串口误码、波特率不匹配时常见）
    pub fn noise_bytes(&self) -> u32 {
        self.noise_bytes
    }

    /// 解析一条完整 NMEA 语句（含 '$' 头和 '*' 校验）
    fn parse_sentence(&mut self, s: &str) {
        self.sentences += 1;
        // 基本结构：$XXYYY,data*CS
        if s.len() < 9 || !s.starts_with('$') {
            self.checksum_errors += 1;
            self.fix.valid = false;
            return;
        }
        let star = match s.rfind('*') {
            Some(i) => i,
            None => {
                self.checksum_errors += 1;
                self.fix.valid = false;
                return;
            }
        };
        // 校验和：'$' 之后、'*' 之前所有字符异或
        let body = &s[1..star];
        let cs_hex = &s[star + 1..];
        if cs_hex.len() != 2 {
            self.checksum_errors += 1;
            self.fix.valid = false;
            return;
        }
        let mut x: u8 = 0;
        for &b in body.as_bytes() {
            x ^= b;
        }
        let cs = match u8::from_str_radix(cs_hex, 16) {
            Ok(v) => v,
            Err(_) => {
                self.checksum_errors += 1;
                self.fix.valid = false;
                return;
            }
        };
        if x != cs {
            self.checksum_errors += 1;
            self.fix.valid = false;
            return;
        }
        // 类型识别：GGA 或 RMC
        // 注意不能用 `.collect()`：heapless 的 FromIterator 在超过容量时直接
        // panic("Vec::from_iter overflow")。串口收到一条逗号很多的垃圾语句
        // （校验和可以照样凑对）就会把整机打进复位。这里手动压栈，超限按无效语句处理。
        let mut fields: Vec<&str, MAX_FIELDS> = Vec::new();
        for part in body.split(',') {
            if fields.push(part).is_err() {
                self.fix.valid = false;
                return;
            }
        }
        if fields.is_empty() {
            self.fix.valid = false;
            return;
        }
        match fields[0] {
            "GPGGA" | "GNGGA" => self.parse_gga(&fields),
            "GPRMC" | "GNRMC" => self.parse_rmc(&fields),
            _ => { /* 其他语句类型忽略，fix 不变 */ }
        }
    }

    /// GGA：$GPGGA,time,lat,N/S,lon,E/W,quality,...*CS
    fn parse_gga(&mut self, f: &Vec<&str, 32>) {
        if f.len() < 7 {
            self.fix.valid = false;
            return;
        }
        let quality: u8 = f[6].parse().unwrap_or(0);
        if quality == 0 || f[1].is_empty() || f[2].is_empty() || f[4].is_empty() {
            self.fix.valid = false;
            return;
        }
        let lat = match nmea_coord(f[2]) {
            Some(v) => v,
            None => {
                self.fix.valid = false;
                return;
            }
        };
        let lon = match nmea_coord(f[4]) {
            Some(v) => v,
            None => {
                self.fix.valid = false;
                return;
            }
        };
        let lat = if f[3] == "S" { -lat } else { lat };
        let lon = if f[5] == "W" { -lon } else { lon };
        // 经纬度越界（字段被截断/拼错）：按无效处理，不写 fix、不污染 home
        if !(-90.0..=90.0).contains(&lat) || !(-180.0..=180.0).contains(&lon) {
            self.fix.valid = false;
            return;
        }
        self.fix = GpsFix {
            lat_deg: lat,
            lon_deg: lon,
            valid: true,
        };
        // 首个有效定位记为 home；已有 home 不覆盖
        if self.home.is_none() {
            self.home = Some(HomePoint {
                lat_deg: lat,
                lon_deg: lon,
            });
        }
    }

    /// RMC：$GPRMC,time,status,lat,N/S,lon,E/W,...*CS
    fn parse_rmc(&mut self, f: &Vec<&str, 32>) {
        // 需要至少 7 个字段：f[6] 是 E/W，短句（即使校验和正确）按无效处理，不越界
        if f.len() < 7 {
            self.fix.valid = false;
            return;
        }
        // status: A=有效, V=警告（无效）
        if f[1].is_empty() || f[2] != "A" || f[3].is_empty() || f[5].is_empty() {
            self.fix.valid = false;
            return;
        }
        let lat = match nmea_coord(f[3]) {
            Some(v) => v,
            None => {
                self.fix.valid = false;
                return;
            }
        };
        let lon = match nmea_coord(f[5]) {
            Some(v) => v,
            None => {
                self.fix.valid = false;
                return;
            }
        };
        let lat = if f[4] == "S" { -lat } else { lat };
        let lon = if f[6] == "W" { -lon } else { lon };
        // 经纬度越界（字段被截断/拼错）：按无效处理，不写 fix、不污染 home
        if !(-90.0..=90.0).contains(&lat) || !(-180.0..=180.0).contains(&lon) {
            self.fix.valid = false;
            return;
        }
        self.fix = GpsFix {
            lat_deg: lat,
            lon_deg: lon,
            valid: true,
        };
        if self.home.is_none() {
            self.home = Some(HomePoint {
                lat_deg: lat,
                lon_deg: lon,
            });
        }
    }
}

impl Default for Gps {
    fn default() -> Self {
        Gps::new()
    }
}

/// NMEA 坐标 ddmm.mmm… → 十进制度（dd + mm.mmm…/60）
/// 按小数点切分：小数点前紧邻的两位是整分，再往前是度；小数部分可 3/4 位甚至缺省。
/// 非法输入（缺数字、分 >=60、非数字等）返回 None，不 panic。
fn nmea_coord(s: &str) -> Option<f64> {
    // 下面按字节下标切 &str：先确认纯 ASCII，否则可能切在 UTF-8 字符边界之间而 panic。
    // （feed 已经把非 ASCII 字节挡在缓冲外，这里再兜一层，防止别处直接复用本函数）
    if !s.is_ascii() {
        return None;
    }
    // 找小数点；"ddmm"（无小数点，分小数缺省）也允许
    let (int_part, frac_part) = match s.find('.') {
        Some(i) => (&s[..i], &s[i + 1..]),
        None => (s, ""),
    };
    // 整分是小数点前最后两位；度部分至少 1 位（纬度 dd=2、经度 ddd=3 都满足）
    if int_part.len() < 3 {
        return None;
    }
    let deg_str = &int_part[..int_part.len() - 2];
    let min_str = &int_part[int_part.len() - 2..];
    // 小数部分必须全为数字（可为空串 = 无小数）
    if !frac_part.chars().all(|c| c.is_ascii_digit()) {
        return None;
    }
    let deg: f64 = deg_str.parse().ok()?;
    let min_int: f64 = min_str.parse().ok()?;
    let min_frac: f64 = if frac_part.is_empty() {
        0.0
    } else {
        let mut scale = 1.0;
        for _ in 0..frac_part.len() {
            scale *= 10.0;
        }
        frac_part.parse::<f64>().ok()? / scale
    };
    let min = min_int + min_frac;
    if !(0.0..60.0).contains(&min) {
        return None;
    }
    Some(deg + min / 60.0)
}

/// 计算一段 body 的 NMEA 异或校验和（测试/工具用）
pub fn nmea_checksum(body: &str) -> u8 {
    let mut x: u8 = 0;
    for &b in body.as_bytes() {
        x ^= b;
    }
    x
}

/* ---- #27：经纬度 → 相对家点的局部平面坐标（米） ----
 * 返航需要把"当前位置"和"回家点"放进同一个局部平面（x=北向 m，
 * y=东向 m，与 position.rs PosVel 的世界系约定一致）。用等距圆柱
 * 近似（equirectangular）：小范围（室内外近场，几公里内）误差远小于
 * GPS 本身的定位精度，无需引入完整椭球模型。纯软件，无硬件依赖。 */

/// WGS84 平均地球半径（m）
const EARTH_RADIUS_M: f64 = 6_371_000.0;

/// 相对家点的局部平面位置（米）
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LocalPos {
    /// 北向偏移（m，家点以北为正）
    pub x: f32,
    /// 东向偏移（m，家点以东为正）
    pub y: f32,
}

/// 把一个定位点换算成相对家点的局部平面坐标（米）。
/// 定位无效或没有家点时返回 None——**无效 fix 不得产生可用位置**
/// （#27）。调用方拿到 None 必须当作"没有可用位置"，不得拿去返航。
/// no_std：f64 没有 `cos` 方法（core 无 libm），坐标换算用 f32 +
/// math_util::cosf——纬度 f32 有效位 ~1e-7（≈1cm 级），远小于 GPS
/// 定位误差，f64 精度无实际收益。
pub fn local_pos_from_fix(
    fix: &GpsFix,
    home: &HomePoint,
) -> Option<LocalPos> {
    if !fix.valid {
        return None;
    }
    let r_m = EARTH_RADIUS_M as f32;
    let lat0_f32 = home.lat_deg as f32;
    let dlat_deg_f32 = (fix.lat_deg - home.lat_deg) as f32;
    let dlon_deg_f32 = (fix.lon_deg - home.lon_deg) as f32;
    let lat0_rad = crate::math_util::deg2rad(lat0_f32);
    let dlat_m = crate::math_util::deg2rad(dlat_deg_f32) * r_m;
    let dlon_m =
        crate::math_util::deg2rad(dlon_deg_f32) * crate::math_util::cosf(lat0_rad) * r_m;
    Some(LocalPos {
        x: dlat_m,
        y: dlon_m,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sentence(body: &str) -> String<160> {
        let cs = nmea_checksum(body);
        let mut s = String::new();
        s.push('$').ok();
        s.push_str(body).ok();
        s.push('*').ok();
        // 两位十六进制
        s.push(hex_hi(cs)).ok();
        s.push(hex_lo(cs)).ok();
        s.push('\n').ok();
        s
    }

    fn hex_hi(b: u8) -> char {
        let n = (b >> 4) & 0x0F;
        if n < 10 {
            (b'0' + n) as char
        } else {
            (b'A' + n - 10) as char
        }
    }

    fn hex_lo(b: u8) -> char {
        let n = b & 0x0F;
        if n < 10 {
            (b'0' + n) as char
        } else {
            (b'A' + n - 10) as char
        }
    }

    const GGA_BODY: &str = "GPGGA,123519,4807.038,N,01131.000,E,1,8,0.9,545.4,M,47.0,M,,";
    const RMC_BODY: &str = "GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W";

    #[test]
    fn valid_gga_fix_parsed() {
        let mut g = Gps::new();
        g.feed_bytes(sentence(GGA_BODY).as_bytes());
        let f = g.fix();
        assert!(f.valid);
        assert!((f.lat_deg - 48.11730).abs() < 1e-5, "lat={}", f.lat_deg);
        assert!((f.lon_deg - 11.516667).abs() < 1e-5, "lon={}", f.lon_deg);
    }

    #[test]
    fn valid_rmc_fix_parsed() {
        let mut g = Gps::new();
        g.feed_bytes(sentence(RMC_BODY).as_bytes());
        let f = g.fix();
        assert!(f.valid);
        assert!((f.lat_deg - 48.11730).abs() < 1e-5);
        assert!((f.lon_deg - 11.516667).abs() < 1e-5);
    }

    #[test]
    fn bad_checksum_reported_invalid() {
        let mut g = Gps::new();
        // 篡改校验和（no_std 下用 heapless String 拼接，&str 不能用 + 相加）
        let mut bad = String::<160>::new();
        bad.push('$').ok();
        bad.push_str(GGA_BODY).ok();
        bad.push_str("*FF\n").ok();
        g.feed_bytes(bad.as_bytes());
        assert!(!g.fix().valid);
        assert_eq!(g.checksum_errors(), 1);
    }

    #[test]
    fn no_fix_gga_quality_zero_invalid() {
        let mut g = Gps::new();
        let body = "GPGGA,123519,,,N,,E,0,0,0,,,,M,,M,,";
        g.feed_bytes(sentence(body).as_bytes());
        assert!(!g.fix().valid);
    }

    #[test]
    fn rmc_warning_status_invalid() {
        let mut g = Gps::new();
        let body = "GPRMC,123519,V,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W";
        g.feed_bytes(sentence(body).as_bytes());
        assert!(!g.fix().valid);
    }

    #[test]
    fn home_recorded_on_first_valid_fix() {
        let mut g = Gps::new();
        g.feed_bytes(sentence(GGA_BODY).as_bytes());
        let h = g.home().expect("home should be recorded");
        assert!((h.lat_deg - 48.11730).abs() < 1e-5);
        assert!((h.lon_deg - 11.516667).abs() < 1e-5);
    }

    #[test]
    fn home_not_recorded_from_invalid_fix() {
        let mut g = Gps::new();
        let body = "GPGGA,123519,,N,,E,0,0,0,,,,M,,M,,";
        g.feed_bytes(sentence(body).as_bytes());
        assert!(!g.fix().valid);
        assert!(g.home().is_none());
    }

    #[test]
    fn home_not_overwritten_by_later_fix() {
        let mut g = Gps::new();
        g.feed_bytes(sentence(GGA_BODY).as_bytes());
        let first = g.home().unwrap();
        // 移动后的第二条有效定位
        let body = "GPGGA,123520,4810.000,N,01140.000,E,1,8,0.9,545.4,M,47.0,M,,";
        g.feed_bytes(sentence(body).as_bytes());
        assert!(g.fix().valid);
        assert_eq!(g.home().unwrap(), first, "home 不得被后续定位覆盖");
    }

    #[test]
    fn clear_home_allows_rerecord() {
        let mut g = Gps::new();
        g.feed_bytes(sentence(GGA_BODY).as_bytes());
        assert!(g.home().is_some());
        g.clear_home();
        assert!(g.home().is_none());
        let body = "GPGGA,123520,4810.000,N,01140.000,E,1,8,0.9,545.4,M,47.0,M,,";
        g.feed_bytes(sentence(body).as_bytes());
        let h = g.home().unwrap();
        assert!((h.lat_deg - 48.166667).abs() < 1e-5);
    }

    #[test]
    fn overflow_buffer_no_panic() {
        let mut g = Gps::new();
        // 远超 NMEA_MAX_LEN 的长行不 panic，只计一次错误
        for _ in 0..(NMEA_MAX_LEN + 64) {
            g.feed(b'A');
        }
        g.feed(b'\n');
        assert!(!g.fix().valid);
    }

    #[test]
    fn south_west_negative() {
        let mut g = Gps::new();
        let body = "GPRMC,123519,A,4807.038,S,01131.000,W,022.4,084.4,230394,003.1,W";
        g.feed_bytes(sentence(body).as_bytes());
        let f = g.fix();
        assert!(f.valid);
        assert!(f.lat_deg < 0.0 && f.lon_deg < 0.0);
    }

    #[test]
    fn unknown_sentence_ignored() {
        let mut g = Gps::new();
        g.feed_bytes(sentence(GGA_BODY).as_bytes());
        let before = g.fix().clone();
        g.feed_bytes(sentence("GPZDA,123519,23,03,1994,00,00").as_bytes());
        assert_eq!(g.fix(), &before);
    }

    #[test]
    fn split_feed_across_bytes() {
        let mut g = Gps::new();
        let s = sentence(GGA_BODY);
        for b in s.as_bytes() {
            g.feed(*b);
        }
        assert!(g.fix().valid);
    }

    #[test]
    fn short_rmc_with_valid_checksum_invalid_no_panic() {
        // 恰好 6 个字段的 RMC（缺 E/W，f[6] 不存在），校验和正确：
        // 必须按无效处理而不是越界 panic
        let mut g = Gps::new();
        g.feed_bytes(sentence("GPRMC,123519,A,4807.038,N,01131.000").as_bytes());
        assert!(!g.fix().valid);
        assert_eq!(g.sentences(), 1);
        assert_eq!(g.checksum_errors(), 0);
    }

    #[test]
    fn coord_four_fractional_minute_digits() {
        // 4 位分小数（标准 NMEA 常见格式）也要正确解析
        let mut g = Gps::new();
        let body = "GPGGA,123519,4807.0380,N,01131.0000,E,1,8,0.9,545.4,M,47.0,M,,";
        g.feed_bytes(sentence(body).as_bytes());
        let f = g.fix();
        assert!(f.valid);
        assert!((f.lat_deg - 48.11730).abs() < 1e-5, "lat={}", f.lat_deg);
        assert!((f.lon_deg - 11.516667).abs() < 1e-5, "lon={}", f.lon_deg);
    }

    #[test]
    fn coord_malformed_rejected_no_panic() {
        // 缺度位 / 缺分位 / 分钟 >=60 / 非数字：全部返回 None，fix 无效且不 panic
        for bad in ["07.038,N", "4807..038", "4899.038", "48xx.038", "4807.03x"] {
            let body = match bad {
                "07.038,N" => "GPGGA,123519,07.038,N,01131.000,E,1,8,0.9,545.4,M,47.0,M,,",
                "4807..038" => "GPGGA,123519,4807..038,N,01131.000,E,1,8,0.9,545.4,M,47.0,M,,",
                "4899.038" => "GPGGA,123519,4899.038,N,01131.000,E,1,8,0.9,545.4,M,47.0,M,,",
                "48xx.038" => "GPGGA,123519,48xx.038,N,01131.000,E,1,8,0.9,545.4,M,47.0,M,,",
                _ => "GPGGA,123519,4807.03x,N,01131.000,E,1,8,0.9,545.4,M,47.0,M,,",
            };
            let mut g = Gps::new();
            g.feed_bytes(sentence(body).as_bytes());
            assert!(!g.fix().valid, "bad coord {} must be invalid", bad);
        }
        // 纯函数层面的边界检查：分 60.0 非法、无小数点的 ddmm 合法
        assert!(nmea_coord("4807.038").is_some());
        assert!((nmea_coord("4807.038").unwrap() - 48.1173).abs() < 1e-9);
        assert!(nmea_coord("4860.000").is_none());
        assert!(nmea_coord("01131.000").is_some());
        assert!((nmea_coord("01131.000").unwrap() - 11.516666666666667).abs() < 1e-9);
    }

    #[test]
    fn non_ascii_input_never_panics() {
        // 直接喂给 nmea_coord 的纯函数兜底：0xB5 在 UTF-8 里是 2 字节，
        // "µµ1" 的 len-2=3 会落在字符中间 —— 旧实现按字节切 &str 时 panic。
        assert!(nmea_coord("\u{b5}\u{b5}1").is_none());

        // 整条链路上：0x80 以上的串口噪声字节在 feed 阶段就被丢弃，不进缓冲
        let mut raw: std::vec::Vec<u8> = std::vec::Vec::new();
        raw.extend_from_slice(b"$GPGGA,");
        raw.extend_from_slice(&[0xB5, 0xB5, b'1']);
        raw.extend_from_slice(b",N,01131.000,E,1,8,0.9,545.4,M,47.0,M,,\r\n");
        let mut g = Gps::new();
        g.feed_bytes(&raw);
        assert!(g.noise_bytes() >= 2, "非 ASCII 字节应被计数丢弃");
        assert!(!g.fix().valid);
        assert!(g.home().is_none());
    }

    #[test]
    fn too_many_fields_rejected_no_panic() {
        // 超过 MAX_FIELDS 的语句：旧实现用 heapless `collect()`，会 panic
        // ("Vec::from_iter overflow")。校验和凑对的一条垃圾语句就能把整机打进复位。
        let mut body = String::<200>::new();
        body.push_str("GPGGA").ok();
        for _ in 0..40 {
            body.push(',').ok();
        }
        let mut g = Gps::new();
        g.feed_bytes(sentence(&body).as_bytes());
        assert!(!g.fix().valid);
        assert!(g.home().is_none());
    }

    #[test]
    fn out_of_range_coordinate_rejected() {
        // 纬度 95°（> 90）：字段被拼错时会出现，必须判无效且不写 home
        let mut g = Gps::new();
        g.feed_bytes(
            sentence("GPGGA,123519,9500.000,N,01131.000,E,1,8,0.9,545.4,M,47.0,M,,").as_bytes(),
        );
        assert!(!g.fix().valid);
        assert!(g.home().is_none());

        // 经度 200°（> 180）同理
        let mut g = Gps::new();
        g.feed_bytes(
            sentence("GPGGA,123519,4807.038,N,20000.000,E,1,8,0.9,545.4,M,47.0,M,,").as_bytes(),
        );
        assert!(!g.fix().valid);
        assert!(g.home().is_none());
    }

    /* ---- #27：经纬度 → 相对家点的局部平面坐标 ---- */

    /// 家点：慕尼黑附近（与 NMEA 测试样本同点）
    fn local_home() -> (GpsFix, HomePoint) {
        let fix = GpsFix { lat_deg: 48.11730, lon_deg: 11.516667, valid: true };
        let home = HomePoint { lat_deg: fix.lat_deg, lon_deg: fix.lon_deg };
        (fix, home)
    }

    #[test]
    fn local_pos_invalid_fix_rejected() {
        let (mut fix, home) = local_home();
        fix.valid = false;
        assert!(local_pos_from_fix(&fix, &home).is_none());
    }

    #[test]
    fn local_pos_at_home_is_zero() {
        let (fix, home) = local_home();
        let p = local_pos_from_fix(&fix, &home).unwrap();
        assert!(p.x.abs() < 1e-4);
        assert!(p.y.abs() < 1e-4);
    }

    #[test]
    fn local_pos_known_offsets() {
        let (fix, home) = local_home();
        // 往北 0.01° ≈ 1.11km，往东 0.01°（经度按 cos(lat) 收缩）
        let north = GpsFix { lat_deg: fix.lat_deg + 0.01, lon_deg: fix.lon_deg, valid: true };
        let east = GpsFix { lat_deg: fix.lat_deg, lon_deg: fix.lon_deg + 0.01, valid: true };
        let pn = local_pos_from_fix(&north, &home).unwrap();
        let pe = local_pos_from_fix(&east, &home).unwrap();
        assert!((pn.x - 1113.2).abs() < 20.0, "北向 {}", pn.x);
        assert!(pn.y.abs() < 1e-3);
        let expect_y = (0.01f64.to_radians() * 6_371_000.0 * 48.117_f64.to_radians().cos()) as f32;
        assert!((pe.y - expect_y).abs() < 20.0, "东向 {}", pe.y);
        assert!(pe.x.abs() < 1e-3);
    }
}
