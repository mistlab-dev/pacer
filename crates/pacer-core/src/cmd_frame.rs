//! 无线命令帧解析（0xAA5A）
//!
//! 协议 (与遥控帧 0xAA 0x55 通过第 2 字节区分):
//!   [0]=0xAA [1]=0x5A [2]=文本长度N [3..3+N-1]=命令文本 [末位]=XOR(前 3+N 字节)
//! 收到合法命令后回调 cli_exec (对应 C cli_exec_command)。

#![allow(dead_code)]

pub const CMD_FRAME_HDR1: u8 = 0xAA;
pub const CMD_FRAME_HDR2: u8 = 0x5A;
pub const CMD_FRAME_MAX: usize = 64;

/// #26/#43：命令帧解析结果——合法命令文本之外，还要把校验失败等
/// 拒绝原因显式暴露给调用方（固件打印原因，地面能看见为什么没执行）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CmdFrameEvent<'a> {
    /// 合法帧：命令文本
    Cmd(&'a str),
    /// XOR 校验失败（帧头/长度合法但 CRC 不对）
    CrcFail,
    /// 长度字段非法（0 或超上限）
    BadLen,
    /// 文本不是合法 UTF-8
    NotUtf8,
}

/// 命令帧状态机 (对应 C g_cmd + remote_cmd_rx_callback)
#[derive(Debug, Clone)]
pub struct CmdFrameParser {
    buf: [u8; CMD_FRAME_MAX + 4],
    idx: usize,
    len: u8,
    stage: u8, // 0=等帧头1, 1=等帧头2, 2=等长度, 3=收文本, 4=收校验
}

impl Default for CmdFrameParser {
    fn default() -> Self {
        Self::new()
    }
}

impl CmdFrameParser {
    pub fn new() -> Self {
        CmdFrameParser {
            buf: [0; CMD_FRAME_MAX + 4],
            idx: 0,
            len: 0,
            stage: 0,
        }
    }

    /// 喂入一个字节。返回 Some(事件)：合法命令、或显式的拒绝原因
    /// （#26/#43：校验失败不再静默，地面可见）。
    pub fn push_byte(&mut self, b: u8) -> Option<CmdFrameEvent<'_>> {
        match self.stage {
            0 => {
                if b == CMD_FRAME_HDR1 {
                    self.buf[0] = b;
                    self.stage = 1;
                }
                None
            }
            1 => {
                if b != CMD_FRAME_HDR2 {
                    self.stage = 0;
                } else {
                    self.buf[1] = b;
                    self.stage = 2;
                }
                None
            }
            2 => {
                self.len = b;
                if self.len == 0 || self.len as usize > CMD_FRAME_MAX {
                    self.stage = 0;
                    return Some(CmdFrameEvent::BadLen);
                }
                self.buf[2] = b;
                self.idx = 3;
                self.stage = 3;
                None
            }
            3 => {
                if self.idx < CMD_FRAME_MAX + 3 {
                    self.buf[self.idx] = b;
                }
                self.idx += 1;
                if self.idx < 3 + self.len as usize {
                    return None;
                }
                self.stage = 4;
                None
            }
            4 => {
                let mut crc: u8 = 0;
                for i in 0..3 + self.len as usize {
                    crc ^= self.buf[i];
                }
                self.stage = 0;
                if crc == b {
                    // 转成 &str (ASCII 命令)
                    match core::str::from_utf8(&self.buf[3..3 + self.len as usize]) {
                        Ok(s) => Some(CmdFrameEvent::Cmd(s)),
                        Err(_) => Some(CmdFrameEvent::NotUtf8),
                    }
                } else {
                    Some(CmdFrameEvent::CrcFail) // C: "[RC] cmd CRC fail"
                }
            }
            _ => {
                self.stage = 0;
                None
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[allow(unused_imports)]
    use super::super::*;

    fn frame(cmd: &str) -> std::vec::Vec<u8> {
        let mut f = std::vec::Vec::new();
        f.push(0xAA);
        f.push(0x5A);
        f.push(cmd.len() as u8);
        f.extend_from_slice(cmd.as_bytes());
        let mut crc = 0u8;
        for &b in &f {
            crc ^= b;
        }
        f.push(crc);
        f
    }

    #[test]
    fn parse_valid_cmd() {
        let mut p = CmdFrameParser::new();
        let mut out = None;
        for &b in &frame("status") {
            if let Some(CmdFrameEvent::Cmd(cmd)) = p.push_byte(b) {
                out = Some(std::string::ToString::to_string(cmd));
            }
        }
        assert_eq!(out.unwrap(), "status");
    }

    #[test]
    fn bad_crc_rejected() {
        let mut p = CmdFrameParser::new();
        let mut f = frame("status");
        let last = f.len() - 1;
        f[last] ^= 0xFF;
        let mut out = None;
        for &b in &f {
            if let Some(CmdFrameEvent::Cmd(cmd)) = p.push_byte(b) {
                out = Some(std::string::ToString::to_string(cmd));
            }
        }
        assert!(out.is_none());
    }

    #[test]
    fn garbage_then_valid() {
        let mut p = CmdFrameParser::new();
        for &b in &[0x01u8, 0x02, 0x55, 0xBB] {
            p.push_byte(b);
        }
        let mut out = None;
        for &b in &frame("scan") {
            if let Some(CmdFrameEvent::Cmd(cmd)) = p.push_byte(b) {
                out = Some(std::string::ToString::to_string(cmd));
            }
        }
        assert_eq!(out.unwrap(), "scan");
    }

    #[test]
    fn bad_len_rejected() {
        let mut p = CmdFrameParser::new();
        // len=0 非法
        assert!(p.push_byte(0xAA).is_none());
        assert!(p.push_byte(0x5A).is_none());
        assert_eq!(p.push_byte(0), Some(CmdFrameEvent::BadLen));
        // 状态机应复位
        let mut out = None;
        for &b in &frame("imu") {
            if let Some(CmdFrameEvent::Cmd(cmd)) = p.push_byte(b) {
                out = Some(std::string::ToString::to_string(cmd));
            }
        }
        assert_eq!(out.unwrap(), "imu");
    }

    #[test]
    fn hdr_distinguishes_from_remote_frame() {
        // 0xAA 0x55 开头 (遥控帧) 不会被命令解析器接收
        let mut p = CmdFrameParser::new();
        assert!(p.push_byte(0xAA).is_none());
        assert!(p.push_byte(0x55).is_none()); // stage 1 非法 → 复位
        assert!(p.push_byte(0x00).is_none());
    }

    #[test]
    fn crc_fail_reports_reason() {
        // #26/#43：校验失败不再静默——返回 CrcFail 供固件打印原因
        let mut p = CmdFrameParser::new();
        let mut f = frame("status");
        let last = f.len() - 1;
        f[last] ^= 0xFF;
        let mut ev = None;
        for &b in &f {
            if let Some(e) = p.push_byte(b) {
                ev = Some(match e {
                    CmdFrameEvent::Cmd(_) => "cmd",
                    CmdFrameEvent::CrcFail => "crc",
                    CmdFrameEvent::BadLen => "len",
                    CmdFrameEvent::NotUtf8 => "utf8",
                });
            }
        }
        assert_eq!(ev, Some("crc"));
    }

    #[test]
    fn bad_len_reports_reason() {
        // len=0 非法 → 显式 BadLen
        let mut p = CmdFrameParser::new();
        assert_eq!(p.push_byte(0xAA), None);
        assert_eq!(p.push_byte(0x5A), None);
        assert_eq!(p.push_byte(0), Some(CmdFrameEvent::BadLen));
    }
}
