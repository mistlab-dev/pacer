//! #53：串口统一调试帧 `$PDBG` — 纯 ASCII、一行一帧、异或校验。
//!
//! 格式（固件在 ctrl.step() 之后、拿到同一拍姿态与电机输出时输出）：
//!
//! ```text
//! \r\n$PDBG,seq,t_ms,state,R,P,Y,out1,out2,out3,out4,mix1,mix2,mix3,mix4,us1,us2,us3,us4*CS\r\n
//! ```
//!
//! - 行首 `\r\n`：避免接在 CLI 提示符 `> ` 后面变成 `> $PDBG...`。
//! - `seq`：帧序号，逐帧加 1；`t_ms`：启动后毫秒；`state`：飞行状态编号。
//! - `R,P,Y`：融合姿态角（度，1 位小数）。
//! - 电机顺序固定 `1=FL, 2=FR, 3=RL, 4=RR`（与 QuadMixer::Motor 一致）。
//! - `out1..4`：实际写到 PWM 的归一化输出（0~1，3 位小数）。
//! - `mix1..4`：混控计算值（0~1，3 位小数）。飞行中 = 实际混控结果；
//!   未解锁（Disarmed/Armed）= 安全预览值（`preview_mix`），只打印不写 PWM。
//! - `us1..4`：实际 PWM 脉宽（1000~2000μs 整数，`power_to_pulse()` 换算）。
//! - `CS`：从 `$PDBG` 的 `$` 起、`*` 前（含 `$`，不含 `*`）所有字节的异或，2 位大写十六进制。
//!   注意：`$` **计入**校验（与 NMEA「不含两端」的约定不同，固件/上位机/测试三处一致）。
//!
//! 格式化放 pacer-core（宿主单测），固件只调用。

use crate::motor::power_to_pulse;
// heapless::String 的 write! 需要 core::fmt::Write 在作用域
use core::fmt::Write as _;

/// 单帧 `$PDBG` 的字段（已按固件语义填好）
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PdbgFrame {
    pub seq: u32,
    /// 启动后毫秒
    pub t_ms: u32,
    /// 飞行状态编号（与 dump 一致，FlightState as u8）
    pub state: u8,
    /// 姿态角（度）
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
    /// 实际写 PWM 的归一化输出（未解锁时全 0）
    pub out: [f32; 4],
    /// 混控计算值（飞行中=实际混控；未解锁=安全预览）
    pub mix: [f32; 4],
}

impl PdbgFrame {
    /// 由 mix 计算 us（power_to_pulse）。未解锁时 out=0 → us=1000，
    /// 与 PWM 保持 1000μs 怠速一致。
    pub fn pulses(&self) -> [u16; 4] {
        [
            power_to_pulse(self.out[0]),
            power_to_pulse(self.out[1]),
            power_to_pulse(self.out[2]),
            power_to_pulse(self.out[3]),
        ]
    }

    /// `*CS`：从 `$` 起、`*` 前（含 `$`，不含 `*`）所有字节的异或，2 位大写 hex
    pub fn checksum(body: &str) -> u8 {
        let mut cs: u8 = 0;
        for &b in body.as_bytes() {
            cs ^= b;
        }
        cs
    }

    /// 格式化整行（含行首 `\r\n` 与结尾 `\r\n`）。无堆分配（heapless）。
    /// 行长上界：u32 全位数字最坏 ≈ 130 字节，body 160 / line 176 足够。
    pub fn format_line(&self) -> heapless::String<176> {
        let mut body = heapless::String::<160>::new();
        let _ = write!(
            body,
            "$PDBG,{},{},{},{:.1},{:.1},{:.1},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{},{},{},{}",
            self.seq,
            self.t_ms,
            self.state,
            self.roll,
            self.pitch,
            self.yaw,
            self.out[0],
            self.out[1],
            self.out[2],
            self.out[3],
            self.mix[0],
            self.mix[1],
            self.mix[2],
            self.mix[3],
            self.pulses()[0],
            self.pulses()[1],
            self.pulses()[2],
            self.pulses()[3],
        );
        let cs = Self::checksum(body.as_str());
        let mut line = heapless::String::<176>::new();
        let _ = line.push_str("\r\n");
        let _ = line.push_str(body.as_str());
        let _ = write!(line, "*{:02X}\r\n", cs);
        line
    }
}

/// 上位机/单测共用：从一行里提取 `$PDBG,...*CS` 帧体并校验。
/// 行里允许前面粘着 `> `、提示符或乱码；返回 `(字段切片, 是否校验通过)`。
pub fn parse_pdbg_line(line: &str) -> Option<(&str, bool)> {
    let start = line.find("$PDBG,")?;
    let body = &line[start..];
    let star = body.rfind('*')?;
    let payload = &body[..star];
    let cs_str = &body[star + 1..];
    // 校验和是 2 位 hex，后面允许 \r 等尾巴
    let hex_end = cs_str
        .char_indices()
        .take_while(|(_, c)| c.is_ascii_hexdigit())
        .map(|(i, _)| i)
        .nth(2)
        .unwrap_or(cs_str.len());
    let cs_hex = &cs_str[..hex_end];
    if cs_hex.len() != 2 {
        return Some((payload, false));
    }
    let expected = u8::from_str_radix(cs_hex, 16).ok()?;
    Some((payload, PdbgFrame::checksum(payload) == expected))
}

/// 未解锁（Disarmed / Armed）安全预览混控：用参考悬停油门和当前姿态
/// 角算一份「假如现在 armed 且姿态环按角度倾斜分配」的混控结果，
/// 桌面上倾斜机身即可看到四轴会怎么响应。
///
/// roll/pitch 为 **弧度**（与 mixer 的 X 型公式输入同口径——混控输入是
/// 归一化校正量，这里把角度按 `math_util::sinf(angle)` 折算成 0~1 量
/// 级的小量；no_std 下走 libm，不直接调 f32::sin）。
/// 只用于打印：调用方严禁把它写入 PWM（未解锁时 out 必须保持 0）。
pub fn preview_mix(hover_throttle: f32, roll_rad: f32, pitch_rad: f32, yaw_corr: f32) -> [f32; 4] {
    // 角度 → 归一化校正量：1.0 ≈ 90°，限制到 ±1（与 MixerConfig
    // max_*_rate=1.0 的限幅一致）
    let roll = crate::math_util::sinf(roll_rad).clamp(-1.0, 1.0);
    let pitch = crate::math_util::sinf(pitch_rad).clamp(-1.0, 1.0);
    let yaw = yaw_corr.clamp(-1.0, 1.0);
    let throttle = hover_throttle.clamp(0.0, 1.0);
    // X 型（与 quad_mixer.rs 一致）：
    //   FL = thr - pitch + roll - yaw
    //   FR = thr - pitch - roll + yaw
    //   RL = thr + pitch + roll + yaw
    //   RR = thr + pitch - roll - yaw
    let fl = throttle - pitch + roll - yaw;
    let fr = throttle - pitch - roll + yaw;
    let rl = throttle + pitch + roll + yaw;
    let rr = throttle + pitch - roll - yaw;
    // 与 update() 相同：逐路 clamp 到 [0,1]（预览用全量程，min 取 0
    // 让预览在静止时从 0 显示到悬停值；实际输出下限由 throttle_min
    // 管，预览不参与真实输出）
    let cl = |v: f32| v.clamp(0.0, 1.0);
    [cl(fl), cl(fr), cl(rl), cl(rr)]
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::format;
    use std::string::ToString;
    use std::vec::Vec;

    fn frame() -> PdbgFrame {
        PdbgFrame {
            seq: 42,
            t_ms: 12345,
            state: 3,
            roll: 12.34,
            pitch: -5.67,
            yaw: 178.9,
            out: [0.5, 0.25, 0.0, 1.0],
            mix: [0.5, 0.25, 0.0, 1.0],
        }
    }

    /// 字段顺序、精度、行首/行尾
    #[test]
    fn format_field_order_and_precision() {
        let line = frame().format_line();
        let s = line.as_str();
        assert!(s.starts_with("\r\n$PDBG,"), "行首要 \\r\\n: {s:?}");
        assert!(s.ends_with("*CS\r\n") == false && s.ends_with("\r\n"));
        // out 3 位小数、角度 1 位小数
        assert!(s.contains(",0.500,0.250,0.000,1.000,"), "out 精度: {s:?}");
        assert!(s.contains(",12.3,-5.7,178.9,"), "角度 1 位小数: {s:?}");
        // us：out=0.5→1500, 0.25→1250, 0→1000, 1→2000
        assert!(s.contains(",1500,1250,1000,2000*"), "us 字段: {s:?}");
        // seq/t_ms/state 开头
        assert!(s.contains("$PDBG,42,12345,3,"), "头部: {s:?}");
    }

    /// 校验和 = `$` 与 `*` 之间（不含）全字节异或，2 位大写 hex
    #[test]
    fn checksum_xor_uppercase_hex() {
        let line = frame().format_line();
        let s = line.as_str();
        // 行 = "\r\n" + body + '*' + "XX" + "\r\n"；body 从 index 2 到 len-5
        let body = &s[2..s.len() - 5];
        assert!(body.starts_with("$PDBG,"));
        assert!(!body.contains('*'));
        let star = s.rfind('*').unwrap();
        let payload = &s[2..star];
        let cs_hex = &s[star + 1..star + 3];
        assert_eq!(cs_hex.len(), 2);
        assert!(cs_hex.chars().all(|c| c.is_ascii_uppercase() || c.is_ascii_digit()));
        let expected: u8 = payload.bytes().fold(0u8, |a, b| a ^ b);
        let got = u8::from_str_radix(cs_hex, 16).unwrap();
        assert_eq!(got, expected);
    }

    /// 自解析回路：parse_pdbg_line 校验通过，字段能对回去
    #[test]
    fn parse_roundtrip() {
        let line = frame().format_line();
        let s = line.as_str().trim_end_matches(['\r', '\n']);
        let (payload, ok) = parse_pdbg_line(s).unwrap();
        assert!(ok, "校验应通过");
        let fields: Vec<&str> = payload.split(',').collect();
        // $PDBG,seq,t_ms,state,R,P,Y,out1..4,mix1..4,us1..4 = 1+3+3+4+4+4 = 19 段
        assert_eq!(fields.len(), 19, "字段数: {payload}");
        assert_eq!(fields[0], "$PDBG");
        assert_eq!(fields[1], "42");
        assert_eq!(fields[2], "12345");
        assert_eq!(fields[3], "3");
        assert_eq!(fields[15], "1500");
        assert_eq!(fields[16], "1250");
        assert_eq!(fields[17], "1000");
        assert_eq!(fields[18], "2000");
    }

    /// 前缀粘着提示符/乱码也能取出完整帧
    #[test]
    fn parse_with_leading_garbage() {
        let line = frame().format_line();
        let s = line.as_str().trim_end_matches(['\r', '\n']);
        let dirty = format!("> {s}"); // "> $PDBG,...*XX"
        let (payload, ok) = parse_pdbg_line(&dirty).unwrap();
        assert!(ok);
        assert!(payload.starts_with("$PDBG,42,"));
    }

    /// 坏校验：改一个字节后 parse 标记 ok=false
    #[test]
    fn parse_bad_checksum() {
        let line = frame().format_line();
        let mut s = line.as_str().trim_end_matches(['\r', '\n']).to_string();
        // 翻转 payload 中一个数字字符，校验必坏
        let idx = s.find("$PDBG,42,").unwrap() + 9; // 指向 '2'（seq 第二位）
        let orig = s.as_bytes()[idx];
        s.replace_range(idx..idx + 1, if orig == b'2' { "3" } else { "2" });
        let (_, ok) = parse_pdbg_line(&s).unwrap();
        assert!(!ok, "篡改后校验应失败");
    }

    /// 未解锁安全预览：水平时四路=悬停油门；随倾斜变化；被 clamp 到 [0,1]
    #[test]
    fn preview_mix_levels_and_tilts() {
        let h = 0.5;
        // 水平：全 0.5
        let m = preview_mix(h, 0.0, 0.0, 0.0);
        for v in m {
            assert!((v - 0.5).abs() < 1e-6);
        }
        // 前倾 pitch>0：FL/FR 减、RL/RR 加（X 型符号与 quad_mixer 一致）
        let m = preview_mix(h, 0.0, 0.2, 0.0);
        assert!(m[0] < 0.5 && m[1] < 0.5, "FL/FR 应减: {m:?}");
        assert!(m[2] > 0.5 && m[3] > 0.5, "RL/RR 应加: {m:?}");
        // 右滚 roll>0：按 X 型公式 FL=thr+roll、RL=thr+roll 加，
        // FR=thr−roll、RR=thr−roll 减（与 quad_mixer.rs 公式一致）
        let m = preview_mix(h, 0.2, 0.0, 0.0);
        assert!(m[0] > 0.5 && m[2] > 0.5, "FL/RL 应加: {m:?}");
        assert!(m[1] < 0.5 && m[3] < 0.5, "FR/RR 应减: {m:?}");
        // clamp：极端角度不越界
        let m = preview_mix(0.8, 1.5, 1.5, 0.0);
        for v in m {
            assert!((0.0..=1.0).contains(&v), "预览值必须在 [0,1]: {m:?}");
        }
    }

    /// 未解锁安全：out=0 → us=1000（与 PWM 怠速一致）
    #[test]
    fn disarmed_out_zero_gives_idle_pulse() {
        let mut f = frame();
        f.out = [0.0; 4];
        assert_eq!(f.pulses(), [1000, 1000, 1000, 1000]);
    }
}
