//! gps —— GPS 定位解析 + 起飞点（home）记录（纯软件，无硬件依赖）
//!
//! 范围限定（本模块仅软件部分）：
//! - 解析 NMEA 0183 GGA / RMC 语句得到纬度、经度、定位有效性，以及
//!   #79 的定位质量字段：GGA 卫星数 / HDOP、RMC 对地速度（节→m/s）
//!   与航向（度）；
//! - 解锁时定位质量合格才把当前位置记为 home（#79：不再把上电后
//!   第一个有效定位固定为回家点；记录动作由上层在解锁沿显式调用
//!   [`Gps::record_home_now`]，解析器自身绝不自动记 home）；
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
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GpsFix {
    /// 纬度，十进制度，北纬为正
    pub lat_deg: f64,
    /// 经度，十进制度，东经为正
    pub lon_deg: f64,
    /// 定位有效性（GGA quality > 0 或 RMC status = 'A'）
    pub valid: bool,
    /// #79：GGA 卫星数（颗）。字段缺失/非法 = 0（质量判定不过）。
    pub sats: u8,
    /// #79：GGA HDOP（无量纲）。字段缺失/非法 = None（质量判定不过）。
    pub hdop: Option<f32>,
    /// #79：RMC 对地速度（m/s，NMEA 节 × 0.514444 换算）。
    /// 字段缺失/非法 = None。
    pub speed_mps: Option<f32>,
    /// #79：RMC 对地航向（度，真北参考 0–360）。字段缺失/非法 = None。
    pub course_deg: Option<f32>,
}

impl GpsFix {
    pub const INVALID: GpsFix = GpsFix {
        lat_deg: 0.0,
        lon_deg: 0.0,
        valid: false,
        sats: 0,
        hdop: None,
        speed_mps: None,
        course_deg: None,
    };
}

/// 起飞点（home）
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HomePoint {
    pub lat_deg: f64,
    pub lon_deg: f64,
}

/// #79：定位质量阈值（可配置；默认卫星数 ≥ 6、HDOP ≤ 2.0）。
/// 字段缺失或数据过期都视为质量不合格（过期判定在 gps_boundary 层
/// 做——本模块没有时间基准）。
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GpsQualityConfig {
    /// 最少卫星数（颗）：fix.sats >= min_sats 才合格（等于即合格）。
    pub min_sats: u8,
    /// 最大 HDOP（无量纲）：fix.hdop <= max_hdop 才合格（等于即合格）；
    /// hdop 缺失（None）不合格。
    pub max_hdop: f32,
}

impl Default for GpsQualityConfig {
    fn default() -> Self {
        GpsQualityConfig { min_sats: 6, max_hdop: 2.0 }
    }
}

/// NMEA 节（knot）→ m/s 换算系数（1 kn = 1852 m / 3600 s）
const KNOT_TO_MPS: f32 = 0.514_444;

/// GPS 状态机：字节流解析 + home 记录
#[derive(Debug)]
pub struct Gps {
    buf: String<NMEA_MAX_LEN>,
    /// 最近一次解析出的定位（无效语句时仍保留上一条有效结果，但 fix.valid 以最近解析为准）
    fix: GpsFix,
    home: Option<HomePoint>,
    /// #79：定位质量阈值（可配置，默认卫星数 ≥6、HDOP ≤2.0）
    quality_cfg: GpsQualityConfig,
    /// 统计：收到的完整语句数 / 校验失败数 / 被丢弃的非 ASCII 噪声字节数
    sentences: u32,
    checksum_errors: u32,
    noise_bytes: u32,
    /// #79 复验四：本解析器自上次取走后是否又解析出一条**带速度的
    /// 有效 RMC**（parse_rmc 有效且 speed_mps 解析成功时置位；取走后
    /// 清零）。上层用它把「新 RMC 速度」与「GGA 保留的上一周期旧速
    /// 度」区分开——分拍到达（GGA 与 RMC 不同控制拍）时，新 RMC 必
    /// 须立即更新控制器用的 vx/vy，而不是等下一帧位置。
    rmc_speed_new: bool,
}

impl Gps {
    pub const fn new() -> Self {
        Gps {
            buf: String::new(),
            fix: GpsFix::INVALID,
            home: None,
            quality_cfg: GpsQualityConfig {
                min_sats: 6,
                max_hdop: 2.0,
            },
            sentences: 0,
            checksum_errors: 0,
            noise_bytes: 0,
            rmc_speed_new: false,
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

    /// #79 复验四：自上次取走后是否解析出了新的**带速度的有效 RMC**。
    /// 读操作不清标志——与 [`Gps::take_rmc_speed_updated`] 配对使用。
    pub fn rmc_speed_updated(&self) -> bool {
        self.rmc_speed_new
    }

    /// #79 复验四：取走「新 RMC 速度」标志（读后清零）。返回 true =
    /// 上次取走后又解析出一条带速度的有效 RMC，当前 fix() 的
    /// speed_mps/course_deg 就是该条新 RMC 的值。
    pub fn take_rmc_speed_updated(&mut self) -> bool {
        let v = self.rmc_speed_new;
        self.rmc_speed_new = false;
        v
    }

    /// #79：定位质量阈值配置（读）
    pub fn quality_config(&self) -> &GpsQualityConfig {
        &self.quality_cfg
    }

    /// #79：定位质量阈值配置（写）。只影响后续 [`Gps::record_home_now`]
    /// 的判定，不影响解析。
    pub fn set_quality_config(&mut self, cfg: GpsQualityConfig) {
        self.quality_cfg = cfg;
    }

    /// #79：当前 fix 的定位质量是否合格（不含"数据过期"维度——
    /// 本模块没有时间基准，过期判定在 gps_boundary 层）。
    /// 合格条件：fix 有效 && 卫星数 ≥ min_sats && HDOP 存在且 ≤ max_hdop。
    /// 字段缺失（sats=0 / hdop=None）视为质量不合格。
    pub fn fix_quality_ok(&self) -> bool {
        self.fix.valid
            && self.fix.sats >= self.quality_cfg.min_sats
            && match self.fix.hdop {
                Some(h) => h <= self.quality_cfg.max_hdop,
                None => false,
            }
    }

    /// #79：解锁时记录回家点——**只在定位质量合格时**把当前 fix 坐标
    /// 记为 home（覆盖旧 home：每次解锁按同样规则重新记录）。不合格
    /// （无效定位 / 卫星数不足 / HDOP 过大 / 字段缺失）时**先清空旧
    /// home 再返回 false**——上一飞留下的旧家点不得沿用（降落上锁后
    /// 移位再解锁，旧 home 会把失联返航引回上次起飞点），本次飞行保持
    /// 无回家点，之后即使获得合格定位也不能把空中位置当起飞点（本
    /// 方法只在解锁沿被上层调用）。
    ///
    /// 返回 true = 已记录（或已按当前 fix 更新）。
    pub fn record_home_now(&mut self) -> bool {
        if !self.fix_quality_ok() {
            // #79 复验：二次解锁定位不合格 → 上一飞的旧 home 必须清空
            // （本次飞行无回家点，失联只等待；下次合格解锁沿重新记录）
            self.home = None;
            return false;
        }
        self.home = Some(HomePoint {
            lat_deg: self.fix.lat_deg,
            lon_deg: self.fix.lon_deg,
        });
        true
    }

    /// 显式清除 home（仅此方法可清除，后续解锁沿可重新记录）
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

    /// GGA：$GPGGA,time,lat,N/S,lon,E/W,quality,sats,hdop,...*CS
    fn parse_gga(&mut self, f: &Vec<&str, 32>) {
        // #79 复验：GGA 无效（quality=0 / 短句 / 坐标非法）时清空
        // sats/hdop——质量字段随定位失效，不得残留上一周期的合格值
        // 造成误判。先清、后判：任何 return 路径都保证已清空。
        self.fix.sats = 0;
        self.fix.hdop = None;
        if f.len() < 7 {
            self.fix.valid = false;
            return;
        }
        let quality: u8 = f[6].parse().unwrap_or(0);
        if quality == 0 || f[1].is_empty() || f[2].is_empty() || f[4].is_empty() {
            self.fix.valid = false;
            return;
        }
        // #79：卫星数（f[7]）与 HDOP（f[8]）——字段缺失/短句/非法值
        // 都按"质量字段缺失"处理（sats=0 / hdop=None），定位本身仍可
        // 有效，但质量判定不过（#79：字段缺失视为质量不合格）。
        let sats: u8 = f.get(7).and_then(|s| s.parse().ok()).unwrap_or(0);
        let hdop: Option<f32> = f
            .get(8)
            .filter(|s| !s.is_empty())
            .and_then(|s| s.parse().ok());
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
        // #79 复验：GGA/RMC 交替输入不得互相清字段——标准模块每周期
        // 连发 $GNGGA + $GNRMC，GGA 有效定位时保留上一条 RMC 带来的
        // 速度/航向（GGA 本身不携带这两项，清空会让标准流下字段丢失）。
        let prev_speed = self.fix.speed_mps;
        let prev_course = self.fix.course_deg;
        self.fix = GpsFix {
            lat_deg: lat,
            lon_deg: lon,
            valid: true,
            sats,
            hdop,
            speed_mps: prev_speed,
            course_deg: prev_course,
        };
        // #79：home 不再在此自动记录——解锁时由上层调 record_home_now()
        // 按质量规则显式记录（首个有效定位≠起飞点）。
    }

    /// RMC：$GPRMC,time,status,lat,N/S,lon,E/W,speed(kn),course(deg),...*CS
    fn parse_rmc(&mut self, f: &Vec<&str, 32>) {
        // #79 复验：RMC 无效（status='V' / 短句 / 坐标非法）时清空
        // speed/course——不得残留上一周期的旧值。先清、后判：任何
        // return 路径都保证已清空（sats/hdop 属 GGA，不动）。
        self.fix.speed_mps = None;
        self.fix.course_deg = None;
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
        // #79：对地速度（f[7]，节）与航向（f[8]，度）——字段缺失/短句/
        // 非法值都按 None 处理（质量判定不依赖 RMC 速度/航向，只记录）。
        // 单位统一：节 → m/s（×0.514444）；航向保持度。
        let speed_mps: Option<f32> = f
            .get(7)
            .filter(|s| !s.is_empty())
            .and_then(|s| s.parse::<f32>().ok())
            .map(|kn| kn * KNOT_TO_MPS);
        let course_deg: Option<f32> = f
            .get(8)
            .filter(|s| !s.is_empty())
            .and_then(|s| s.parse().ok());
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
        // #79 复验：GGA/RMC 交替输入不得互相清字段——RMC 有效定位
        // （status='A'）时保留上一条 GGA 带来的卫星数/HDOP（RMC 本身
        // 不携带这两项，硬清零会让标准流下 fix_quality_ok() 误拒）。
        // 单发 RMC（从未收过 GGA）初值本就是 sats=0/hdop=None，仍不
        // 会通过质量判定——阈值与判定逻辑未放宽。
        let prev_sats = self.fix.sats;
        let prev_hdop = self.fix.hdop;
        self.fix = GpsFix {
            lat_deg: lat,
            lon_deg: lon,
            valid: true,
            sats: prev_sats,
            hdop: prev_hdop,
            speed_mps,
            course_deg,
        };
        // #79 复验四：有效 RMC 且解析出速度字段 → 标记「新 RMC 速度」，
        // 上层（gps_boundary → pos_boundary.push_speed）据此立即更新
        // 控制器用的 vx/vy（分拍到达时不等下一帧位置）。速度字段缺失
        // 的有效 RMC 不置位（没有新速度可更新）。
        if speed_mps.is_some() {
            self.rmc_speed_new = true;
        }
        // #79：home 不再在此自动记录（同 parse_gga）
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
        // #79：home 不再自动记录——解锁沿显式调用 record_home_now()
        assert!(g.home().is_none(), "解析器不得自动记 home");
        assert!(g.record_home_now(), "质量合格（sats=8, hdop=0.9）应记录");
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
        assert!(!g.record_home_now(), "无效定位不得记 home");
        assert!(g.home().is_none());
    }

    #[test]
    fn home_not_overwritten_by_later_fix() {
        let mut g = Gps::new();
        g.feed_bytes(sentence(GGA_BODY).as_bytes());
        assert!(g.record_home_now());
        let first = g.home().unwrap();
        // 移动后的第二条有效定位
        let body = "GPGGA,123520,4810.000,N,01140.000,E,1,8,0.9,545.4,M,47.0,M,,";
        g.feed_bytes(sentence(body).as_bytes());
        assert!(g.fix().valid);
        // #79：解析不覆盖 home（记录只在解锁沿发生）
        assert_eq!(g.home().unwrap(), first, "home 不得被后续定位覆盖");
    }

    #[test]
    fn clear_home_allows_rerecord() {
        let mut g = Gps::new();
        g.feed_bytes(sentence(GGA_BODY).as_bytes());
        assert!(g.record_home_now());
        assert!(g.home().is_some());
        g.clear_home();
        assert!(g.home().is_none());
        let body = "GPGGA,123520,4810.000,N,01140.000,E,1,8,0.9,545.4,M,47.0,M,,";
        g.feed_bytes(sentence(body).as_bytes());
        // #79：解锁沿重新记录（覆盖式）
        assert!(g.record_home_now());
        let h = g.home().unwrap();
        assert!((h.lat_deg - 48.166667).abs() < 1e-5);
    }

    /* ---- #79 复验：二次解锁定位不合格必须清空上一飞的旧 home ---- */

    #[test]
    fn second_arm_degraded_clears_old_home() {
        let mut g = Gps::new();
        // 首飞：合格定位解锁记 A
        g.feed_bytes(sentence(GGA_BODY).as_bytes());
        assert!(g.record_home_now());
        assert!(g.home().is_some(), "首飞解锁应记录 home=A");
        // 降落上锁（未断电），移位后 GPS 降级（sats=5 < 6）
        let body = "GPGGA,123520,4810.000,N,01140.000,E,1,5,0.9,545.4,M,47.0,M,,";
        g.feed_bytes(sentence(body).as_bytes());
        assert!(g.fix().valid, "降级只是质量不合格，定位仍有效");
        // 二次解锁：不合格 → 旧 home 清空
        assert!(!g.record_home_now(), "降级定位不得记录新 home");
        assert!(
            g.home().is_none(),
            "二次解锁不合格必须清空上一飞的旧 home"
        );
        // 之后恢复合格定位：解锁沿可重新记录
        let body2 = "GPGGA,123521,4811.000,N,01141.000,E,1,8,0.9,545.4,M,47.0,M,,";
        g.feed_bytes(sentence(body2).as_bytes());
        assert!(g.record_home_now());
        assert!(g.home().is_some());
    }

    #[test]
    fn second_arm_invalid_fix_clears_old_home() {
        let mut g = Gps::new();
        g.feed_bytes(sentence(GGA_BODY).as_bytes());
        assert!(g.record_home_now());
        assert!(g.home().is_some());
        // 无效定位（quality=0）后二次解锁：旧 home 清空
        let body = "GPGGA,123520,4807.038,N,01131.000,E,0,8,0.9,545.4,M,47.0,M,,";
        g.feed_bytes(sentence(body).as_bytes());
        assert!(!g.fix().valid);
        assert!(!g.record_home_now());
        assert!(g.home().is_none(), "无效定位二次解锁必须清空旧 home");
    }

    /* ---- #79：定位质量判定 ---- */

    #[test]
    fn quality_ok_when_sats_and_hdop_good() {
        let mut g = Gps::new();
        // sats=8 ≥ 6、hdop=0.9 ≤ 2.0 → 合格
        g.feed_bytes(sentence(GGA_BODY).as_bytes());
        assert!(g.fix().valid);
        assert_eq!(g.fix().sats, 8);
        assert_eq!(g.fix().hdop, Some(0.9));
        assert!(g.fix_quality_ok());
    }

    #[test]
    fn quality_rejected_low_sats() {
        let mut g = Gps::new();
        // sats=5 < 6 → 不合格
        let body = "GPGGA,123519,4807.038,N,01131.000,E,1,5,0.9,545.4,M,47.0,M,,";
        g.feed_bytes(sentence(body).as_bytes());
        assert!(g.fix().valid, "卫星数不足只是质量不合格，定位本身仍有效");
        assert_eq!(g.fix().sats, 5);
        assert!(!g.fix_quality_ok());
        assert!(!g.record_home_now());
        assert!(g.home().is_none());
    }

    #[test]
    fn quality_rejected_high_hdop() {
        let mut g = Gps::new();
        // hdop=2.1 > 2.0 → 不合格
        let body = "GPGGA,123519,4807.038,N,01131.000,E,1,8,2.1,545.4,M,47.0,M,,";
        g.feed_bytes(sentence(body).as_bytes());
        assert!(g.fix().valid);
        assert_eq!(g.fix().hdop, Some(2.1));
        assert!(!g.fix_quality_ok());
        assert!(!g.record_home_now());
        assert!(g.home().is_none());
    }

    #[test]
    fn quality_boundary_sats_eq_6_hdop_eq_2_ok() {
        let mut g = Gps::new();
        // 边界：sats=6（等于阈值）且 hdop=2.0（等于阈值）→ 合格
        let body = "GPGGA,123519,4807.038,N,01131.000,E,1,6,2.0,545.4,M,47.0,M,,";
        g.feed_bytes(sentence(body).as_bytes());
        assert!(g.fix().valid);
        assert_eq!(g.fix().sats, 6);
        assert_eq!(g.fix().hdop, Some(2.0));
        assert!(g.fix_quality_ok(), "sats=6 与 hdop=2.0 都在合格边界内");
        assert!(g.record_home_now());
        assert!(g.home().is_some());
    }

    #[test]
    fn quality_rejected_missing_fields() {
        let mut g = Gps::new();
        // 短句：只有 quality，没有 sats/hdop（len=7）→ 字段缺失不合格
        let body = "GPGGA,123519,4807.038,N,01131.000,E,1";
        g.feed_bytes(sentence(body).as_bytes());
        assert!(g.fix().valid, "定位坐标仍有效");
        assert_eq!(g.fix().sats, 0, "字段缺失 sats=0");
        assert_eq!(g.fix().hdop, None, "字段缺失 hdop=None");
        assert!(!g.fix_quality_ok(), "字段缺失视为质量不合格");
        assert!(!g.record_home_now());
        assert!(g.home().is_none());
    }

    #[test]
    fn quality_config_adjustable() {
        let mut g = Gps::new();
        let body = "GPGGA,123519,4807.038,N,01131.000,E,1,5,0.9,545.4,M,47.0,M,,";
        g.feed_bytes(sentence(body).as_bytes());
        assert!(!g.fix_quality_ok(), "sats=5 默认阈值下不合格");
        // 放宽到 5 颗（可配置）→ 合格
        g.set_quality_config(GpsQualityConfig { min_sats: 5, max_hdop: 2.0 });
        assert!(g.fix_quality_ok());
    }

    #[test]
    fn rmc_speed_and_course_parsed_with_units() {
        let mut g = Gps::new();
        // RMC 标准样本：速度 022.4 节、航向 084.4 度
        g.feed_bytes(sentence(RMC_BODY).as_bytes());
        let f = g.fix();
        assert!(f.valid);
        let expect_mps = 22.4f32 * 0.514_444;
        let speed = f.speed_mps.expect("RMC 速度应被解析");
        assert!((speed - expect_mps).abs() < 1e-4, "speed={} expect={}", speed, expect_mps);
        assert!(speed > 11.0 && speed < 12.0, "22.4 节 ≈ 11.52 m/s");
        let course = f.course_deg.expect("RMC 航向应被解析");
        assert!((course - 84.4).abs() < 1e-4, "course={}", course);
        // RMC 不带 GGA 质量字段：sats=0 / hdop=None → 质量不合格
        assert!(!g.fix_quality_ok(), "RMC 单独不能过质量判定（无 sats/hdop）");
    }

    #[test]
    fn rmc_missing_speed_course_fields_none() {
        let mut g = Gps::new();
        // 短 RMC（len=7）：无速度/航向字段
        let body = "GPRMC,123519,A,4807.038,N,01131.000,E";
        g.feed_bytes(sentence(body).as_bytes());
        assert!(g.fix().valid);
        assert_eq!(g.fix().speed_mps, None);
        assert_eq!(g.fix().course_deg, None);
    }

    #[test]
    fn rmc_empty_speed_course_fields_none() {
        let mut g = Gps::new();
        // 空字段（速度/航向缺测）：None
        let body = "GPRMC,123519,A,4807.038,N,01131.000,E,,";
        g.feed_bytes(sentence(body).as_bytes());
        assert!(g.fix().valid);
        assert_eq!(g.fix().speed_mps, None);
        assert_eq!(g.fix().course_deg, None);
    }

    #[test]
    fn gga_overwrites_rmc_quality_fields() {
        // #79 复验：GGA + RMC 连续交替输入（标准 NMEA 流每周期连发
        // $GNGGA + $GNRMC）后，sats/hdop 与 speed_mps/course_deg 必须
        // 同时保留，fix_quality_ok() 为真——任一句型都不得抹掉另一
        // 句型携带的字段。
        let mut g = Gps::new();
        // 三个周期：GGA → RMC → GGA → RMC → GGA → RMC 交替
        for _ in 0..3 {
            g.feed_bytes(sentence(GGA_BODY).as_bytes());
            g.feed_bytes(sentence(RMC_BODY).as_bytes());
        }
        let f = g.fix();
        assert!(f.valid);
        assert_eq!(f.sats, 8, "GGA 卫星数必须在 RMC 之后保留");
        assert_eq!(f.hdop, Some(0.9), "GGA HDOP 必须在 RMC 之后保留");
        assert!(f.speed_mps.is_some(), "RMC 速度必须在 GGA 之后保留");
        assert!(f.course_deg.is_some(), "RMC 航向必须在 GGA 之后保留");
        assert!(
            g.fix_quality_ok(),
            "交替流下质量判定不得误拒（sats=8 ≥ 6、hdop=0.9 ≤ 2.0）"
        );
        assert!(g.record_home_now(), "标准交替流下解锁沿应能记录 home");
    }

    #[test]
    fn rmc_only_still_fails_quality_gate() {
        // #79 复验：单发 RMC（从未收过 GGA）初值 sats=0/hdop=None，
        // 字段保留语义不得让它绕过质量判定。
        let mut g = Gps::new();
        g.feed_bytes(sentence(RMC_BODY).as_bytes());
        assert!(g.fix().valid);
        assert_eq!(g.fix().sats, 0);
        assert_eq!(g.fix().hdop, None);
        assert!(!g.fix_quality_ok(), "单发 RMC 仍不得通过质量判定");
        assert!(!g.record_home_now());
        assert!(g.home().is_none());
    }

    /* ---- #79 复验四：新 RMC 速度标志 ---- */

    #[test]
    fn rmc_speed_flag_set_on_valid_speed_rmc() {
        let mut g = Gps::new();
        assert!(!g.rmc_speed_updated(), "初始无新速度");
        g.feed_bytes(sentence(RMC_BODY).as_bytes());
        assert!(g.rmc_speed_updated(), "带速度的有效 RMC 应置位");
        assert!(g.take_rmc_speed_updated(), "取走应返回 true");
        assert!(!g.rmc_speed_updated(), "取走后标志清零");
        assert!(!g.take_rmc_speed_updated(), "重复取走返回 false");
        // 随后的 GGA（保留速度字段）不得置位——GGA 不是新 RMC
        g.feed_bytes(sentence(GGA_BODY).as_bytes());
        assert!(!g.rmc_speed_updated(), "GGA 保留旧速度不得置位新 RMC 标志");
    }

    #[test]
    fn rmc_speed_flag_not_set_on_speedless_or_invalid_rmc() {
        let mut g = Gps::new();
        // 速度字段为空的有效 RMC：不置位（没有新速度可更新）
        let body = "GPRMC,123519,A,4807.038,N,01131.000,E,,";
        g.feed_bytes(sentence(body).as_bytes());
        assert!(g.fix().valid);
        assert!(!g.rmc_speed_updated(), "速度字段缺失的有效 RMC 不置位");
        // 带速度的有效 RMC 置位后，随后的无效 RMC（status=V）清字段
        // 但不得置位新速度标志（无有效新速度）
        g.feed_bytes(sentence(RMC_BODY).as_bytes());
        assert!(g.take_rmc_speed_updated(), "带速度的有效 RMC 置位");
        let warn = "GPRMC,123519,V,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W";
        g.feed_bytes(sentence(warn).as_bytes());
        assert!(!g.fix().valid);
        assert!(!g.rmc_speed_updated(), "无效 RMC 不置位新速度标志");
    }

    #[test]
    fn invalid_gga_clears_quality_fields() {
        // GGA 无效定位（quality=0）：清空 sats/hdop（质量字段随定位
        // 失效），不得残留上一周期的合格字段造成误判。
        let mut g = Gps::new();
        g.feed_bytes(sentence(GGA_BODY).as_bytes());
        assert!(g.fix_quality_ok());
        let body = "GPGGA,123519,4807.038,N,01131.000,E,0,8,0.9,545.4,M,47.0,M,,";
        g.feed_bytes(sentence(body).as_bytes());
        assert!(!g.fix().valid);
        assert_eq!(g.fix().sats, 0, "GGA 无效时 sats 清零");
        assert_eq!(g.fix().hdop, None, "GGA 无效时 hdop 清空");
        assert!(!g.fix_quality_ok());
    }

    #[test]
    fn invalid_rmc_clears_speed_course() {
        // RMC 无效（status='V'）：清空 speed/course，不得残留旧值。
        let mut g = Gps::new();
        g.feed_bytes(sentence(RMC_BODY).as_bytes());
        assert!(g.fix().speed_mps.is_some());
        let body = "GPRMC,123519,V,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W";
        g.feed_bytes(sentence(body).as_bytes());
        assert!(!g.fix().valid);
        assert_eq!(g.fix().speed_mps, None, "RMC 无效时 speed 清空");
        assert_eq!(g.fix().course_deg, None, "RMC 无效时 course 清空");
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
        let fix = GpsFix {
            lat_deg: 48.11730,
            lon_deg: 11.516667,
            valid: true,
            sats: 8,
            hdop: Some(0.9),
            speed_mps: None,
            course_deg: None,
        };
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
        let north = GpsFix {
            lat_deg: fix.lat_deg + 0.01,
            lon_deg: fix.lon_deg,
            valid: true,
            sats: 8,
            hdop: Some(0.9),
            speed_mps: None,
            course_deg: None,
        };
        let east = GpsFix {
            lat_deg: fix.lat_deg,
            lon_deg: fix.lon_deg + 0.01,
            valid: true,
            sats: 8,
            hdop: Some(0.9),
            speed_mps: None,
            course_deg: None,
        };
        let pn = local_pos_from_fix(&north, &home).unwrap();
        let pe = local_pos_from_fix(&east, &home).unwrap();
        assert!((pn.x - 1113.2).abs() < 20.0, "北向 {}", pn.x);
        assert!(pn.y.abs() < 1e-3);
        let expect_y = (0.01f64.to_radians() * 6_371_000.0 * 48.117_f64.to_radians().cos()) as f32;
        assert!((pe.y - expect_y).abs() < 20.0, "东向 {}", pe.y);
        assert!(pe.x.abs() < 1e-3);
    }
}
