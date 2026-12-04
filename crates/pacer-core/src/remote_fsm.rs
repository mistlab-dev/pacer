//! 遥控帧解析状态机 — 逐行移植自 C 版 `src/remote/remote_fsm.c`
//!
//! 19 字节帧 (v2, 含 XOR 校验):
//!   [0]=0xAA [1]=0x55 [2..5] throttle f32 LE [6..9] roll [10..13] pitch
//!   [14..17] yaw [18] XOR(前 18 字节)
//!
//! 设计要点: 无锁、无堆、无硬件依赖；帧同步保护（数据段 idx==2 遇 0xAA 重同步）。

#![allow(dead_code)]

pub const REMOTE_FSM_HDR0: u8 = 0xAA;
pub const REMOTE_FSM_HDR1: u8 = 0x55;
pub const REMOTE_FSM_FRAME: usize = 19;
pub const REMOTE_FSM_CRC_IDX: usize = 18;
pub const REMOTE_FSM_DATA: usize = 18;

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct RemoteCmd {
    pub throttle: f32,
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
    pub valid: bool,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct RemoteStats {
    pub frame_count: u32,
    pub drop_count: u32,
    pub connected: bool,
    pub last_rx_ms: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    Sync0,
    Sync1,
    Body,
}

/// 对应 C `remote_fsm_t` — 纯逻辑层，调用方保证互斥
#[derive(Debug, Clone)]
pub struct RemoteFsm {
    buf: [u8; REMOTE_FSM_FRAME],
    idx: usize,
    state: State,
    cmd: RemoteCmd,
    new_data: bool,
    frame_count: u32,
    drop_count: u32,
}

impl Default for RemoteFsm {
    fn default() -> Self {
        Self::new()
    }
}

impl RemoteFsm {
    /// 对应 C `remote_fsm_init`
    pub fn new() -> Self {
        RemoteFsm {
            buf: [0; REMOTE_FSM_FRAME],
            idx: 0,
            state: State::Sync0,
            cmd: RemoteCmd::default(),
            new_data: false,
            frame_count: 0,
            drop_count: 0,
        }
    }

    pub fn cmd(&self) -> RemoteCmd {
        self.cmd
    }

    fn parse_frame(&mut self) {
        let frame = &self.buf;

        if frame[0] != REMOTE_FSM_HDR0 || frame[1] != REMOTE_FSM_HDR1 {
            self.drop_count += 1;
            return;
        }

        /* XOR 校验: 前 18 字节 */
        let mut crc: u8 = 0;
        for &b in &frame[..REMOTE_FSM_DATA] {
            crc ^= b;
        }
        if crc != frame[REMOTE_FSM_CRC_IDX] {
            self.drop_count += 1;
            return;
        }

        /* 解包浮点 (小端) */
        let f32le = |b: &[u8]| f32::from_le_bytes([b[0], b[1], b[2], b[3]]);
        let clamp1 = |v: f32| v.clamp(-1.0, 1.0);
        let throttle = f32le(&frame[2..]).clamp(0.0, 1.0);
        let roll = clamp1(f32le(&frame[6..]));
        let pitch = clamp1(f32le(&frame[10..]));
        let yaw = clamp1(f32le(&frame[14..]));

        self.cmd = RemoteCmd {
            throttle,
            roll,
            pitch,
            yaw,
            valid: true,
        };
        self.new_data = true;
        self.frame_count += 1;
    }

    /// 对应 C `remote_fsm_push_byte` — 返回是否完成一帧
    pub fn push_byte(&mut self, b: u8) -> bool {
        let mut completed = false;

        match self.state {
            State::Sync0 => {
                if b == REMOTE_FSM_HDR0 {
                    self.buf[0] = b;
                    self.idx = 1;
                    self.state = State::Sync1;
                }
            }
            State::Sync1 => {
                if b == REMOTE_FSM_HDR1 {
                    self.buf[1] = b;
                    self.idx = 2;
                    self.state = State::Body;
                } else if b == REMOTE_FSM_HDR0 {
                    /* 连续 0xAA: 重置到 0xAA 处 */
                    self.buf[0] = b;
                    self.idx = 1;
                } else {
                    self.state = State::Sync0;
                    self.idx = 0;
                }
            }
            State::Body => {
                /* 只在刚同步、还没收数据时 (idx==2) 检查帧头欺骗 */
                if self.idx == 2 && b == REMOTE_FSM_HDR0 {
                    self.drop_count += 1;
                    self.buf[0] = b;
                    self.idx = 1;
                    self.state = State::Sync1;
                    return false;
                }

                if self.idx < REMOTE_FSM_FRAME {
                    self.buf[self.idx] = b;
                    self.idx += 1;
                }

                if self.idx >= REMOTE_FSM_FRAME {
                    self.parse_frame();
                    self.idx = 0;
                    self.state = State::Sync0;
                    completed = true;
                }
            }
        }

        completed
    }

    /// 对应 C `remote_fsm_poll`
    pub fn poll(&mut self) -> Option<RemoteCmd> {
        if !self.new_data {
            return None;
        }
        let cmd = self.cmd;
        self.new_data = false;
        Some(cmd)
    }

    /// 对应 C `remote_fsm_get_stats` (last_rx_ms 由调用方维护)
    pub fn stats(&self) -> RemoteStats {
        RemoteStats {
            frame_count: self.frame_count,
            drop_count: self.drop_count,
            connected: self.frame_count > 0,
            last_rx_ms: 0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 构造一帧合法遥控帧
    fn frame(throttle: f32, roll: f32, pitch: f32, yaw: f32) -> [u8; 19] {
        let mut f = [0u8; 19];
        f[0] = 0xAA;
        f[1] = 0x55;
        f[2..6].copy_from_slice(&throttle.to_le_bytes());
        f[6..10].copy_from_slice(&roll.to_le_bytes());
        f[10..14].copy_from_slice(&pitch.to_le_bytes());
        f[14..18].copy_from_slice(&yaw.to_le_bytes());
        let mut crc = 0u8;
        for &b in &f[..18] {
            crc ^= b;
        }
        f[18] = crc;
        f
    }

    #[test]
    fn parse_valid_frame() {
        let mut fsm = RemoteFsm::new();
        let f = frame(0.5, 0.1, -0.2, 0.3);
        let mut completed = false;
        for &b in &f {
            completed = fsm.push_byte(b);
        }
        assert!(completed);
        let cmd = fsm.poll().unwrap();
        assert!((cmd.throttle - 0.5).abs() < 1e-6);
        assert!((cmd.roll - 0.1).abs() < 1e-6);
        assert!((cmd.pitch - (-0.2)).abs() < 1e-6);
        assert!((cmd.yaw - 0.3).abs() < 1e-6);
        assert!(cmd.valid);
        // poll 后无新数据
        assert!(fsm.poll().is_none());
    }

    #[test]
    fn bad_crc_dropped() {
        let mut fsm = RemoteFsm::new();
        let mut f = frame(0.5, 0.0, 0.0, 0.0);
        f[18] ^= 0xFF;
        for &b in &f {
            fsm.push_byte(b);
        }
        assert!(fsm.poll().is_none());
        assert_eq!(fsm.stats().drop_count, 1);
    }

    #[test]
    fn resync_on_garbage() {
        let mut fsm = RemoteFsm::new();
        // 垃圾字节
        for &b in &[0x01u8, 0x02, 0x03] {
            fsm.push_byte(b);
        }
        let f = frame(0.5, 0.0, 0.0, 0.0);
        let mut completed = false;
        for &b in &f {
            completed = fsm.push_byte(b);
        }
        assert!(completed);
        assert!(fsm.poll().is_some());
    }

    #[test]
    fn hdr_spoof_resync() {
        let mut fsm = RemoteFsm::new();
        // AA 55 后跟 AA (疑似新帧头) → 重同步
        fsm.push_byte(0xAA);
        fsm.push_byte(0x55);
        fsm.push_byte(0xAA);
        assert_eq!(fsm.stats().drop_count, 1);
        // 之后完整帧可解析
        let f = frame(0.25, 0.0, 0.0, 0.0);
        let mut completed = false;
        for &b in &f {
            completed = fsm.push_byte(b);
        }
        assert!(completed);
        assert!((fsm.poll().unwrap().throttle - 0.25).abs() < 1e-6);
    }

    #[test]
    fn float_clamped() {
        let mut fsm = RemoteFsm::new();
        let f = frame(5.0, 3.0, -3.0, 1.5);
        for &b in &f {
            fsm.push_byte(b);
        }
        let cmd = fsm.poll().unwrap();
        assert_eq!(cmd.throttle, 1.0);
        assert_eq!(cmd.roll, 1.0);
        assert_eq!(cmd.pitch, -1.0);
        assert_eq!(cmd.yaw, 1.0);
    }
}
