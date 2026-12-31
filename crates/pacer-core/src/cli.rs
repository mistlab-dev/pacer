//! CLI 命令解析器 — 纯逻辑，无硬件依赖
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
    /// I2C 总线扫描 (固件侧执行, 解析层仅识别)
    Scan,
    /// IMU 零偏: None=查询, Some=设置 (gyro/accel x/y/z)
    Bias {
        sensor: Option<BiasSensor>,
        axis: Option<Axis>,
        value: f32,
    },
    /// 现场重标定: gyro / accel (阻塞 ~2.5s)
    Calib {
        sensor: CalibSensor,
    },
    /// #63：磁力计硬铁校准 (非阻塞采集，start/stop/cancel)
    CalibMag {
        action: MagCalibAction,
    },
    /// #63：`bias mag reset` — 清除磁偏置 (置 0、标记无效) 并保存
    BiasMagReset,
    /// 运行时参数: None=查询全部, Some(None)=列出可写项, Some(Some(k,v))=设置
    Config {
        action: ConfigAction,
    },
    /// 定高: None=查询, Some(true)=engage(锁定当前高度), Some(false)=关闭,
    /// Nudge=目标高度微调 (m)
    Alt {
        action: AltAction,
    },
    /// #39：确认异常复位（清除解锁锁），命令字 "confirm"
    Confirm,
    /// #40：导出并清空最小飞行记录（RAM 环形缓冲），命令字 "log"
    Log,
    /// #80：未解锁短时原始 IMU 采集
    /// `imulog` = 分批导出已采集数据；`imulog start [sec]` = 开始采集
    /// （仅 Disarmed）；`imulog stop` = 停止采集；`imulog clear` = 丢弃数据
    ImuLog {
        action: ImuLogAction,
    },
    /// #22：GPS 输入边界状态查询，命令字 "gps"（上板复核真机读数用）
    Gps,
    /// #24：水平位置保持开关，命令字 "pos"（查询 / on=锁定当前位置 /
    /// off=交回遥控；仅有效定位时生效）
    Pos {
        action: PosAction,
    },
    /// #33：磁力计质量状态查询，命令字 "mag"（上板复核真机读数用）
    Mag,
    /// 磁力计 master 链路诊断，命令字 "magtest"（见 icm20948::magtest）
    MagTest,
    /// #77/#85：VL53L1X ToF 只读状态查询，命令字 "tofdiag"——输出
    /// 驱动状态（未启用/初始化失败/正常）、最近读数、最近 RANGESTATUS
    /// 原始值与短码、I2C 错误计数。只查询，不改变任何状态。
    /// （固件侧在 feature `tof_vl53l1x` 下实现；未启用时回复
    /// "tof: feature disabled"。）
    TofDiag,
    /// #86 B：PMW3901 光流只读状态查询，命令字 "flowdiag"——输出
    /// 驱动状态、最近运动计数、质量字段、换算后的世界系速度、活跃
    /// 位置源。只查询，不改变传感器或总线配置。
    /// （固件侧在 feature `flow_pmw3901` 下实现；未启用时回复
    /// "flow: feature disabled"。）
    FlowDiag,
    /// #53：串口 $PDBG 调试帧开关（None=查询, Some=on/off, hz=帧率 1~50）
    Dbg {
        on: Option<bool>,
        hz: Option<u8>,
    },
    Unknown(heapless::String<24>),
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum AltAction {
    Query,
    Engage,
    Disengage,
    Nudge(f32),
}

/// #24：位置保持动作（查询 / 打开 / 关闭）
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PosAction {
    Query,
    Engage,
    Disengage,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BiasSensor {
    Gyro,
    Accel,
    /// #63：磁硬铁偏置（`bias mag`）
    Mag,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CalibSensor {
    Gyro,
    Accel,
}

/// #63：`calib mag` 子动作
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MagCalibAction {
    /// `calib mag`（无参数）/ `calib mag start` — 开始采集
    Start,
    /// `calib mag stop` — 结束采集，判定并保存
    Stop,
    /// `calib mag cancel` — 放弃本次采集，不改已有偏置
    Cancel,
}

/// #80：`imulog` 子动作（Start 带时限秒 f32，故只 derive PartialEq）
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ImuLogAction {
    /// `imulog`（无参数）— 分批导出已采集数据（断点续传）
    Export,
    /// `imulog start [sec]` — 开始采集（仅 Disarmed；sec=时限秒，
    /// 0/缺省=不限时写满为止）
    Start(f32),
    /// `imulog stop` — 停止采集（数据保留，可供导出）
    Stop,
    /// `imulog clear` — 丢弃已采集数据并复位导出断点
    Clear,
}

#[derive(Debug, Clone, PartialEq)]
pub enum ConfigAction {
    /// `config` — 显示当前关键运行时参数
    Show,
    /// `config list` — 列出可写参数名
    List,
    /// `config set <key> <value>`
    Set(heapless::String<12>, f32),
}

/// 可写运行时参数 (精简版, 对应 C runtime_config 关键项)
/// takeoff_thr / land_rate 目前为只读展示 (flight 状态机直读 const, 待 RTIC 化后开放)
pub const CONFIG_KEYS: [&str; 4] = ["hover_thr", "max_tilt", "takeoff_thr", "land_rate"];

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
        // #39：异常复位后确认解锁资格
        "confirm" => Some(CliCmd::Confirm),
        // #40：导出最小飞行记录
        "log" => Some(CliCmd::Log),
        // #80：未解锁短时原始 IMU 采集
        "imulog" => {
            let action = match argv.len() {
                1 => ImuLogAction::Export,
                2 if argv[1] == "start" => ImuLogAction::Start(0.0),
                2 if argv[1] == "stop" => ImuLogAction::Stop,
                2 if argv[1] == "clear" => ImuLogAction::Clear,
                3 if argv[1] == "start" => {
                    let sec = parse_f32(argv[2])?;
                    if !(0.0..=30.0).contains(&sec) {
                        return None;
                    }
                    ImuLogAction::Start(sec)
                }
                _ => return None,
            };
            Some(CliCmd::ImuLog { action })
        }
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
        "dbg" => {
            // #53：dbg                     → 查询当前状态
            //      dbg on / dbg off        → 开/关调试帧
            //      dbg hz <N>              → 帧率 1~50（400Hz 拍整除分频）
            if argv.len() < 2 {
                return Some(CliCmd::Dbg { on: None, hz: None });
            }
            match argv[1] {
                "on" => {
                    if argv.len() >= 3 {
                        return None;
                    }
                    Some(CliCmd::Dbg { on: Some(true), hz: None })
                }
                "off" => {
                    if argv.len() >= 3 {
                        return None;
                    }
                    Some(CliCmd::Dbg { on: Some(false), hz: None })
                }
                "hz" => {
                    if argv.len() < 3 || argv.len() >= 4 {
                        return None;
                    }
                    let h = argv[2].parse::<u8>().ok()?;
                    if !(1..=50).contains(&h) {
                        return None;
                    }
                    Some(CliCmd::Dbg { on: None, hz: Some(h) })
                }
                _ => None,
            }
        }
        "gps" => Some(CliCmd::Gps),
        "magtest" => Some(CliCmd::MagTest),
        "mag" => Some(CliCmd::Mag),
        "tofdiag" => Some(CliCmd::TofDiag),
        "flowdiag" => Some(CliCmd::FlowDiag),
        "sysinfo" => Some(CliCmd::Sysinfo),
        "mem" => Some(CliCmd::Mem),
        "reboot" => Some(CliCmd::Reboot),
        "alt" => {
            match argv.len() {
                1 => Some(CliCmd::Alt { action: AltAction::Query }),
                2 if argv[1] == "on" => Some(CliCmd::Alt { action: AltAction::Engage }),
                2 if argv[1] == "off" => Some(CliCmd::Alt { action: AltAction::Disengage }),
                2 if argv[1].starts_with('+') || argv[1].starts_with('-') => {
                    match argv[1].parse::<f32>() {
                        Ok(v) => Some(CliCmd::Alt { action: AltAction::Nudge(v) }),
                        Err(_) => Some(CliCmd::Unknown({
                            let mut u = heapless::String::new();
                            let _ = u.push_str("alt");
                            u
                        })),
                    }
                }
                _ => Some(CliCmd::Unknown({
                    let mut u = heapless::String::new();
                    let _ = u.push_str("alt");
                    u
                })),
            }
        }
        "scan" => Some(CliCmd::Scan),
        "pos" => {
            // #24：水平位置保持开关（查询 / on=有效定位时锁定当前位置 /
            // off=交回遥控）
            match argv.len() {
                1 => Some(CliCmd::Pos { action: PosAction::Query }),
                2 if argv[1] == "on" => Some(CliCmd::Pos { action: PosAction::Engage }),
                2 if argv[1] == "off" => Some(CliCmd::Pos { action: PosAction::Disengage }),
                _ => Some(CliCmd::Unknown({
                    let mut u = heapless::String::new();
                    let _ = u.push_str("pos");
                    u
                })),
            }
        }
        "bias" => {
            // bias                          → 查询
            // bias gyro|accel               → 查询单侧
            // bias gyro|accel x|y|z <v>     → 设置单轴
            match argv.len() {
                1 => Some(CliCmd::Bias {
                    sensor: None,
                    axis: None,
                    value: 0.0,
                }),
                2 => match argv[1] {
                    "gyro" => Some(CliCmd::Bias {
                        sensor: Some(BiasSensor::Gyro),
                        axis: None,
                        value: 0.0,
                    }),
                    "accel" => Some(CliCmd::Bias {
                        sensor: Some(BiasSensor::Accel),
                        axis: None,
                        value: 0.0,
                    }),
                    // #63：bias mag 查询；reset 在 len==2 优先于查询歧义
                    "mag" => Some(CliCmd::Bias {
                        sensor: Some(BiasSensor::Mag),
                        axis: None,
                        value: 0.0,
                    }),
                    _ => None,
                },
                3 => match (argv[1], argv[2]) {
                    // #63：bias mag reset — 清除磁偏置并保存
                    ("mag", "reset") => Some(CliCmd::BiasMagReset),
                    _ => None,
                },
                4 => {
                    let sensor = match argv[1] {
                        "gyro" => BiasSensor::Gyro,
                        "accel" => BiasSensor::Accel,
                        // #63：bias mag x|y|z <v> 手动设置单轴磁偏置
                        "mag" => BiasSensor::Mag,
                        _ => return None,
                    };
                    let axis = match argv[2] {
                        "x" => Axis::Roll,
                        "y" => Axis::Pitch,
                        "z" => Axis::Yaw,
                        _ => return None,
                    };
                    let value = parse_f32(argv[3])?;
                    Some(CliCmd::Bias {
                        sensor: Some(sensor),
                        axis: Some(axis),
                        value,
                    })
                }
                _ => None,
            }
        }
        "calib" => {
            if argv.len() < 2 {
                return None;
            }
            match argv[1] {
                "gyro" => Some(CliCmd::Calib {
                    sensor: CalibSensor::Gyro,
                }),
                "accel" => Some(CliCmd::Calib {
                    sensor: CalibSensor::Accel,
                }),
                // #63：calib mag [start|stop|cancel]——非阻塞采集
                "mag" => {
                    let action = match argv.len() {
                        2 => MagCalibAction::Start,
                        3 => match argv[2] {
                            "start" => MagCalibAction::Start,
                            "stop" => MagCalibAction::Stop,
                            "cancel" => MagCalibAction::Cancel,
                            _ => return None,
                        },
                        _ => return None,
                    };
                    Some(CliCmd::CalibMag { action })
                }
                _ => None,
            }
        }
        "config" => {
            let action = match argv.len() {
                1 => ConfigAction::Show,
                2 if argv[1] == "list" => ConfigAction::List,
                4 if argv[1] == "set" => {
                    if argv[2].len() >= 12 {
                        return None;
                    }
                    let mut key = heapless::String::<12>::new();
                    let _ = core::fmt::Write::write_str(&mut key, argv[2]);
                    let value = parse_f32(argv[3])?;
                    ConfigAction::Set(key, value)
                }
                _ => return None,
            };
            Some(CliCmd::Config { action })
        }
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
                // 仅接受 ASCII 可打印字符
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

    /// #22：GPS 边界状态查询命令（风格与 imu/mag 一致：忽略多余参数）
    #[test]
    fn gps_command() {
        assert_eq!(parse("gps"), Some(CliCmd::Gps));
        assert_eq!(parse("gps extra"), Some(CliCmd::Gps));
    }

    /// #24：位置保持开关命令
    #[test]
    fn pos_command() {
        assert_eq!(parse("pos"), Some(CliCmd::Pos { action: PosAction::Query }));
        assert_eq!(parse("pos on"), Some(CliCmd::Pos { action: PosAction::Engage }));
        assert_eq!(parse("pos off"), Some(CliCmd::Pos { action: PosAction::Disengage }));
        // 非法参数与其他命令同风格：Unknown 回显命令名
        assert!(matches!(parse("pos +0.5"), Some(CliCmd::Unknown(_))));
        assert!(matches!(parse("pos a b"), Some(CliCmd::Unknown(_))));
    }

    /// #80：未解锁短时原始 IMU 采集命令
    #[test]
    fn imulog_command() {
        assert_eq!(parse("imulog"), Some(CliCmd::ImuLog { action: ImuLogAction::Export }));
        assert_eq!(parse("imulog start"), Some(CliCmd::ImuLog { action: ImuLogAction::Start(0.0) }));
        assert_eq!(parse("imulog start 2.5"), Some(CliCmd::ImuLog { action: ImuLogAction::Start(2.5) }));
        assert_eq!(parse("imulog start 0"), Some(CliCmd::ImuLog { action: ImuLogAction::Start(0.0) }));
        assert_eq!(parse("imulog stop"), Some(CliCmd::ImuLog { action: ImuLogAction::Stop }));
        assert_eq!(parse("imulog clear"), Some(CliCmd::ImuLog { action: ImuLogAction::Clear }));
        // 非法参数
        assert!(parse("imulog start 31").is_none());
        assert!(parse("imulog start -1").is_none());
        assert!(parse("imulog start abc").is_none());
        assert!(parse("imulog foo").is_none());
        assert!(parse("imulog start 1 2").is_none());
    }

    /// #33：磁质量查询命令
    #[test]
    fn mag_command() {
        assert_eq!(parse("mag"), Some(CliCmd::Mag));
        // 无参命令风格与 imu/sysinfo 一致：忽略多余参数
        assert_eq!(parse("mag extra"), Some(CliCmd::Mag));
    }

    /// #77/#85：ToF 只读状态查询命令（风格与 gps/mag 一致）
    #[test]
    fn tofdiag_command() {
        assert_eq!(parse("tofdiag"), Some(CliCmd::TofDiag));
        assert_eq!(parse("tofdiag extra"), Some(CliCmd::TofDiag));
    }

    /// #86 B：光流只读状态查询命令（风格与 tofdiag 一致）
    #[test]
    fn flowdiag_command() {
        assert_eq!(parse("flowdiag"), Some(CliCmd::FlowDiag));
        assert_eq!(parse("flowdiag extra"), Some(CliCmd::FlowDiag));
    }

    #[test]
    fn alt_command() {
        assert_eq!(parse("alt"), Some(CliCmd::Alt { action: AltAction::Query }));
        assert_eq!(parse("alt on"), Some(CliCmd::Alt { action: AltAction::Engage }));
        assert_eq!(parse("alt off"), Some(CliCmd::Alt { action: AltAction::Disengage }));
        assert_eq!(parse("alt +0.5"), Some(CliCmd::Alt { action: AltAction::Nudge(0.5) }));
        assert_eq!(parse("alt -1"), Some(CliCmd::Alt { action: AltAction::Nudge(-1.0) }));
        // 非法参数
        match parse("alt xyz") {
            Some(CliCmd::Unknown(_)) => {}
            other => panic!("alt xyz 应为 Unknown: {:?}", other),
        }
        match parse("alt on extra") {
            Some(CliCmd::Unknown(_)) => {}
            other => panic!("alt on extra 应为 Unknown: {:?}", other),
        }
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
        assert_eq!(parse("confirm"), Some(CliCmd::Confirm));
        assert_eq!(parse("log"), Some(CliCmd::Log));
        assert_eq!(parse("pid"), Some(CliCmd::Pid));
        assert_eq!(parse("imu"), Some(CliCmd::Imu));
        assert_eq!(parse("sysinfo"), Some(CliCmd::Sysinfo));
        assert_eq!(parse("mem"), Some(CliCmd::Mem));
        assert_eq!(parse("reboot"), Some(CliCmd::Reboot));
        assert!(parse("status").is_some());
    }

    /// #53：dbg 调试帧 CLI 解析（查询 / on / off / hz 1~50 / 非法参数）
    #[test]
    fn dbg_forms() {
        assert_eq!(parse("dbg"), Some(CliCmd::Dbg { on: None, hz: None }));
        assert_eq!(
            parse("dbg on"),
            Some(CliCmd::Dbg { on: Some(true), hz: None })
        );
        assert_eq!(
            parse("dbg off"),
            Some(CliCmd::Dbg { on: Some(false), hz: None })
        );
        assert_eq!(
            parse("dbg hz 20"),
            Some(CliCmd::Dbg { on: None, hz: Some(20) })
        );
        assert_eq!(
            parse("dbg hz 1"),
            Some(CliCmd::Dbg { on: None, hz: Some(1) })
        );
        assert_eq!(
            parse("dbg hz 50"),
            Some(CliCmd::Dbg { on: None, hz: Some(50) })
        );
        // 非法：越界 / 非数字 / 多余参数 / 未知子命令
        assert!(parse("dbg hz 0").is_none());
        assert!(parse("dbg hz 51").is_none());
        assert!(parse("dbg hz abc").is_none());
        assert!(parse("dbg hz").is_none());
        assert!(parse("dbg on 20").is_none());
        assert!(parse("dbg off x").is_none());
        assert!(parse("dbg foo").is_none());
    }

    #[test]
    fn scan_bias_calib_config_forms() {
        assert_eq!(parse("scan"), Some(CliCmd::Scan));

        assert_eq!(
            parse("bias"),
            Some(CliCmd::Bias {
                sensor: None,
                axis: None,
                value: 0.0
            })
        );
        assert_eq!(
            parse("bias gyro"),
            Some(CliCmd::Bias {
                sensor: Some(BiasSensor::Gyro),
                axis: None,
                value: 0.0
            })
        );
        assert_eq!(
            parse("bias accel z -0.12"),
            Some(CliCmd::Bias {
                sensor: Some(BiasSensor::Accel),
                axis: Some(Axis::Yaw),
                value: -0.12
            })
        );
        assert_eq!(
            parse("bias mag z 12.5"),
            Some(CliCmd::Bias {
                sensor: Some(BiasSensor::Mag),
                axis: Some(Axis::Yaw),
                value: 12.5
            })
        );
        // #63：bias mag 查询（产品复验建议补直接断言）
        assert_eq!(
            parse("bias mag"),
            Some(CliCmd::Bias {
                sensor: Some(BiasSensor::Mag),
                axis: None,
                value: 0.0
            })
        );
        // #63：bias mag reset
        assert_eq!(parse("bias mag reset"), Some(CliCmd::BiasMagReset));
        assert!(parse("bias gyro x").is_none());
        assert!(parse("bias gyro x abc").is_none());
        // #63：bias mag 非法形式
        assert!(parse("bias mag w 1").is_none());
        assert!(parse("bias mag x").is_none());
        assert!(parse("bias mag foo").is_none());
        assert!(parse("bias mag x 1 y 2").is_none());

        assert_eq!(
            parse("calib gyro"),
            Some(CliCmd::Calib {
                sensor: CalibSensor::Gyro
            })
        );
        assert_eq!(
            parse("calib accel"),
            Some(CliCmd::Calib {
                sensor: CalibSensor::Accel
            })
        );
        assert!(parse("calib").is_none());
        // #63：calib mag [start|stop|cancel]
        assert_eq!(
            parse("calib mag"),
            Some(CliCmd::CalibMag {
                action: MagCalibAction::Start
            })
        );
        assert_eq!(
            parse("calib mag start"),
            Some(CliCmd::CalibMag {
                action: MagCalibAction::Start
            })
        );
        assert_eq!(
            parse("calib mag stop"),
            Some(CliCmd::CalibMag {
                action: MagCalibAction::Stop
            })
        );
        assert_eq!(
            parse("calib mag cancel"),
            Some(CliCmd::CalibMag {
                action: MagCalibAction::Cancel
            })
        );
        assert!(parse("calib mag foo").is_none());
        assert!(parse("calib mag stop extra").is_none());
        assert!(parse("calib magfoo").is_none());

        assert_eq!(parse("config"), Some(CliCmd::Config { action: ConfigAction::Show }));
        assert_eq!(parse("config list"), Some(CliCmd::Config { action: ConfigAction::List }));
        assert!(matches!(
            parse("config set hover_thr 0.45"),
            Some(CliCmd::Config {
                action: ConfigAction::Set(k, v)
            }) if k.as_str() == "hover_thr" && (v - 0.45).abs() < 1e-6
        ));
        assert!(parse("config set").is_none());
        assert!(parse("config set hover_thr").is_none());
        assert!(parse("config set hover_thr abc").is_none());
        assert!(parse("config get hover_thr").is_none()); // 只支持 set
        assert!(parse("config set this_key_is_way_too_long 1.0").is_none());
        assert!(CONFIG_KEYS.contains(&"hover_thr"));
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
