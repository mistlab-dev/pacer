//! CLI 命令解析器 — 移植自 C 版 `src/app/cli.c`
//!
//! 纯解析层: 把命令行拆分为结构化命令，不含 I/O，便于单测。
//! 命令集对照 C cmd_help (motor test/calib 等长阻塞命令在 RTIC 下不提供)。

/// 与 C 一致: CLI_BUF_SIZE 128, MAX_ARGS 16
pub const CLI_BUF_SIZE: usize = 128;
pub const MAX_ARGS: usize = 16;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PidParam {
    Kp,
    Ki,
    Kd,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Axis {
    Roll,
    Pitch,
    Yaw,
}

#[derive(Debug, Clone, PartialEq)]
pub enum CliCmd {
    Help,
    Status,
    Dump,
    Pid,
    SetPid {
        axis: Axis,
        rate_mode: bool,
        param: PidParam,
        value: f32,
    },
    ResetPid,
    Mode {
        rate: Option<bool>, // None=查询, Some(true)=rate, Some(false)=angle
    },
    Motor {
        /// None=usage, Some(-1)=all, Some(0..=3)=单通道, power 0.0~1.0
        ch: Option<i8>,
        power: f32,
    },
    MotorStop,
    MotorArm,
    MotorDisarm,
    Telem {
        on: Option<bool>,
        hz: Option<u8>,
    },
    Imu,
    Sysinfo,
    Mem,
    Reboot,
    Unknown(heapless::String<24>),
}

#[derive(Debug, PartialEq)]
pub struct ParseError;

/// 对应 C `cli_process_line` 的参数拆分 (strtok " \t\r\n")
fn tokenize(line: &str) -> heapless::Vec<&str, MAX_ARGS> {
    let mut argv = heapless::Vec::new();
    for tok in line.split([' ', '\t', '\r', '\n']).filter(|t| !t.is_empty()) {
        if argv.push(tok).is_err() {
            break;
        }
    }
    argv
}

fn parse_f32(s: &str) -> Option<f32> {
    s.parse::<f32>().ok().filter(|v| v.is_finite())
}

/// 解析一行命令。参数个数/取值非法返回 None (对应 C 的 usage 报错)。
pub fn parse(line: &str) -> Option<CliCmd> {
    let argv = tokenize(line);
    if argv.is_empty() {
        return None;
    }
    let cmd = argv[0];
    match cmd {
        "?" | "help" => Some(CliCmd::Help),
        "dump" => Some(CliCmd::Dump),
        "status" => Some(CliCmd::Status),
        "pid" => Some(CliCmd::Pid),
        "set" => {
            if argv.len() < 5 {
                return None;
            }
            let axis = match argv[1] {
                "roll" => Axis::Roll,
                "pitch" => Axis::Pitch,
                "yaw" => Axis::Yaw,
                _ => return None,
            };
            let rate_mode = match argv[2] {
                "rate" => true,
                "angle" => false,
                _ => return None,
            };
            let param = match argv[3] {
                "kp" => PidParam::Kp,
                "ki" => PidParam::Ki,
                "kd" => PidParam::Kd,
                _ => return None,
            };
            let value = parse_f32(argv[4])?;
            Some(CliCmd::SetPid {
                axis,
                rate_mode,
                param,
                value,
            })
        }
        "reset" => Some(CliCmd::ResetPid),
        "mode" => {
            if argv.len() < 2 {
                Some(CliCmd::Mode { rate: None })
            } else {
                match argv[1] {
                    "rate" => Some(CliCmd::Mode { rate: Some(true) }),
                    "angle" => Some(CliCmd::Mode { rate: Some(false) }),
                    _ => None,
                }
            }
        }
        "motor" => {
            if argv.len() < 2 {
                return Some(CliCmd::Motor { ch: None, power: 0.0 });
            }
            match argv[1] {
                "stop" => Some(CliCmd::MotorStop),
                "arm" => Some(CliCmd::MotorArm),
                "disarm" => Some(CliCmd::MotorDisarm),
                _ => {
                    let ch: i8 = argv[1].parse().ok()?;
                    if !(-1..=3).contains(&ch) {
                        return None;
                    }
                    if argv.len() < 3 {
                        return None;
                    }
                    let power = parse_f32(argv[2])?;
                    if !(0.0..=1.0).contains(&power) {
                        return None;
                    }
                    Some(CliCmd::Motor {
                        ch: Some(ch),
                        power,
                    })
                }
            }
        }
        "telem" => {
            if argv.len() < 2 {
                return Some(CliCmd::Telem { on: None, hz: None });
            }
            match argv[1] {
                "on" => {
                    let hz = if argv.len() >= 3 {
                        let h = argv[2].parse::<u8>().ok()?;
                        if !(1..=100).contains(&h) {
                            return None;
                        }
                        Some(h)
                    } else {
                        None
                    };
                    Some(CliCmd::Telem { on: Some(true), hz })
                }
                "off" => Some(CliCmd::Telem { on: Some(false), hz: None }),
                "hz" => {
                    if argv.len() < 3 {
                        return None;
                    }
                    let h = argv[2].parse::<u8>().ok()?;
                    if !(1..=100).contains(&h) {
                        return None;
                    }
                    Some(CliCmd::Telem { on: None, hz: Some(h) })
                }
                _ => None,
            }
        }
        "imu" => Some(CliCmd::Imu),
        "sysinfo" => Some(CliCmd::Sysinfo),
        "mem" => Some(CliCmd::Mem),
        "reboot" => Some(CliCmd::Reboot),
        _ => {
            let mut s = heapless::String::<24>::new();
            let _ = core::fmt::Write::write_str(&mut s, cmd);
            Some(CliCmd::Unknown(s))
        }
    }
}

/// 更新 CLI 行缓冲 (对应 C 字节累积 + 退格)
#[derive(Debug)]
pub struct CliBuf {
    buf: heapless::String<CLI_BUF_SIZE>,
}

impl Default for CliBuf {
    fn default() -> Self {
        Self::new()
    }
}

impl CliBuf {
    pub const fn new() -> Self {
        CliBuf {
            buf: heapless::String::new(),
        }
    }

    /// 输入一个可打印字节; 返回 Some(line) 表示一行完成 (发送方预清空)
    pub fn push(&mut self, b: u8) -> Option<heapless::String<CLI_BUF_SIZE>> {
        match b {
            b'\r' | b'\n' => {
                if self.buf.is_empty() {
                    None
                } else {
                    let line = self.buf.clone();
                    self.buf.clear();
                    Some(line)
                }
            }
            0x7F | 0x08 => {
                self.buf.pop();
                None
            }
            0x20..=0x7E => {
                // 图形字符 (ASCII 可打印), 与 C 版行为一致
                if self.buf.push(b as char).is_err() {
                    self.buf.clear();
                }
                None
            }
            _ => None, // 忽略控制字符
        }
    }

    pub fn is_empty(&self) -> bool {
        self.buf.is_empty()
    }

    pub fn clear(&mut self) {
        self.buf.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn help_and_unknown() {
        assert_eq!(parse("?"), Some(CliCmd::Help));
        assert_eq!(parse("help"), Some(CliCmd::Help));
        assert_eq!(
            parse("foobar"),
            Some(CliCmd::Unknown(heapless_string("foobar")))
        );
        assert_eq!(parse("  "), None);
    }

    fn heapless_string(s: &str) -> heapless::String<24> {
        let mut out = heapless::String::<24>::new();
        let _ = core::fmt::Write::write_str(&mut out, s);
        out
    }

    #[test]
    fn set_pid_full() {
        assert_eq!(
            parse("set roll rate kp 0.45"),
            Some(CliCmd::SetPid {
                axis: Axis::Roll,
                rate_mode: true,
                param: PidParam::Kp,
                value: 0.45
            })
        );
        assert!(parse("set roll rate kp").is_none());
        assert!(parse("set roll rate kp abc").is_none());
        assert!(parse("set yaw angle kd -0.01").is_some());
        assert!(parse("set roll rate xx 0.1").is_none());
        assert!(parse("set leg rate kp 0.1").is_none());
    }

    #[test]
    fn motor_forms() {
        assert_eq!(parse("motor stop"), Some(CliCmd::MotorStop));
        assert_eq!(parse("motor arm"), Some(CliCmd::MotorArm));
        assert_eq!(parse("motor disarm"), Some(CliCmd::MotorDisarm));
        assert_eq!(
            parse("motor 2 0.35"),
            Some(CliCmd::Motor {
                ch: Some(2),
                power: 0.35
            })
        );
        assert_eq!(
            parse("motor -1 1.0"),
            Some(CliCmd::Motor {
                ch: Some(-1),
                power: 1.0
            })
        );
        assert!(parse("motor 4 0.1").is_none());
        assert!(parse("motor 0 1.5").is_none());
        assert!(parse("motor 0").is_none());
        assert!(parse("motor").is_some()); // usage
    }

    #[test]
    fn telem_forms() {
        assert_eq!(parse("telem"), Some(CliCmd::Telem { on: None, hz: None }));
        assert_eq!(
            parse("telem on"),
            Some(CliCmd::Telem {
                on: Some(true),
                hz: None
            })
        );
        assert_eq!(
            parse("telem on 20"),
            Some(CliCmd::Telem {
                on: Some(true),
                hz: Some(20)
            })
        );
        assert_eq!(
            parse("telem off"),
            Some(CliCmd::Telem {
                on: Some(false),
                hz: None
            })
        );
        assert_eq!(
            parse("telem hz 100"),
            Some(CliCmd::Telem {
                on: None,
                hz: Some(100)
            })
        );
        assert!(parse("telem hz 0").is_none());
        assert!(parse("telem hz 101").is_none());
        assert!(parse("telem on 200").is_none());
    }

    #[test]
    fn mode_forms() {
        assert_eq!(parse("mode"), Some(CliCmd::Mode { rate: None }));
        assert_eq!(parse("mode rate"), Some(CliCmd::Mode { rate: Some(true) }));
        assert_eq!(
            parse("mode angle"),
            Some(CliCmd::Mode { rate: Some(false) })
        );
    }

    #[test]
    fn misc_cmds() {
        assert_eq!(parse("dump"), Some(CliCmd::Dump));
        assert_eq!(parse("reset"), Some(CliCmd::ResetPid));
        assert_eq!(parse("pid"), Some(CliCmd::Pid));
        assert_eq!(parse("imu"), Some(CliCmd::Imu));
        assert_eq!(parse("sysinfo"), Some(CliCmd::Sysinfo));
        assert_eq!(parse("mem"), Some(CliCmd::Mem));
        assert_eq!(parse("reboot"), Some(CliCmd::Reboot));
        assert!(parse("status").is_some());
    }

    #[test]
    fn tokenize_matches_strtok() {
        let v = tokenize("  set\troll  rate\nkp  0.5 ");
        assert_eq!(v.len(), 5);
        assert_eq!(v[0], "set");
        assert_eq!(v[4], "0.5");
    }

    #[test]
    fn max_args_truncation() {
        let line = "a b c d e f g h i j k l m n o p q r s t";
        let v = tokenize(line);
        assert_eq!(v.len(), MAX_ARGS);
    }

    #[test]
    fn cli_buf_line_and_backspace() {
        let mut b = CliBuf::new();
        assert_eq!(b.push(b'a'), None);
        assert_eq!(b.push(b'b'), None);
        assert_eq!(b.push(0x7F), None); // backspace pops 'b'
        let line = b.push(b'\r').unwrap();
        assert_eq!(line.as_str(), "a");
        assert!(b.is_empty());
        // 空行返回 None
        assert_eq!(b.push(b'\n'), None);
    }

    #[test]
    fn cli_buf_overflow_never_exceeds_capacity() {
        let mut b = CliBuf::new();
        for i in 0..300u32 {
            b.push(b'x' + (i % 26) as u8);
        }
        let line = b.push(b'\r').unwrap();
        assert!(line.len() <= CLI_BUF_SIZE);
        // 退格也能持续工作
        b.push(b'y');
        b.push(0x7F);
        assert_eq!(b.push(b'\r'), None); // y 被退格删除, 行为空
    }

    #[test]
    fn cli_buf_control_chars_ignored() {
        let mut b = CliBuf::new();
        assert_eq!(b.push(0x01), None);
        assert_eq!(b.push(0x1B), None);
        assert!(b.is_empty());
        assert_eq!(b.push(b'\r'), None); // 空行不触发
    }
}
