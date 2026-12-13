//! 遥控帧解析状态机 — 19 B 帧（0xAA55），含重同步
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
    /// 遥控帧新鲜度（issue #8）：最后一帧合法帧距今是否在新鲜窗口内。
    /// 遥控帧新鲜度（issue #8/#23）：最后一帧合法帧距今是否在新鲜窗口内。
    /// #23 起该判定在控制闭环处决定 remote_valid（仿真/固件同源）；
    /// #7 后失联不降落（进入等待阶段），不再有"立即降落"被此字段触发。
    pub fresh: bool,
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
    /// issue #8：共享新鲜度跟踪（只记录合法帧，观测用）
    freshness: RemoteFreshness,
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
            freshness: RemoteFreshness::new(),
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
        // issue #8：只有合法帧（帧头 + XOR 通过才走到这里）刷新新鲜度时间戳。
        // 注意这里不知道当前时间——由调用方在帧完成时通过
        // freshness().note_legal_frame(t_ms) 显式给出（固件 tick 换算 /
        // 仿真 Rig.t 换算），parse 层不依赖硬件时间源。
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
            fresh: self.freshness.fresh(),
        }
    }

    /// issue #8：共享的遥控帧新鲜度跟踪器（可变借用，供喂帧/推进时间）
    pub fn freshness(&mut self) -> &mut RemoteFreshness {
        &mut self.freshness
    }

    /// issue #8：新鲜度只读查询
    pub fn fresh(&self) -> bool {
        self.freshness.fresh()
    }

    /// issue #8：在时刻 t_ms 判定新鲜度（转发到内部 RemoteFreshness，
    /// 观测用；u32 环绕安全）。调用会把内部当前时刻同步到 t_ms，
    /// 之后无参的 stats().fresh / fresh() 与这次判定同源。
    pub fn fresh_at(&mut self, t_ms: u32) -> bool {
        self.freshness.fresh_at(t_ms)
    }
}

/// 遥控帧新鲜度窗口（issue #8，检测专用）：
/// 仅用于判定"遥控帧已停止"——距最后一帧合法帧超过此窗口即判不新鲜。
/// 这不是丢信号后"等待多久再动作"的产品时长（该时长尚未决定），
/// 也不是 CFG_REMOTE_TIMEOUT_SEC / CFG_NO_SIGNAL_TIMEOUT_SEC 的复用或替代，
/// 三个数值语义不同，不得混用。
pub const CFG_REMOTE_FRESHNESS_WINDOW_MS: u32 = 500;

/// issue #8: 遥控帧新鲜度跟踪器 — 仿真与固件共用的唯一判定实现。
///
/// 调用方提供时间（固件由 400Hz tick 计数换算毫秒，仿真用 Rig.t 换算），
/// 本结构不依赖任何硬件定时器。
/// 只记录"最后一帧合法帧"（帧头 + XOR 校验通过）的时间；
/// 丢帧 / 坏校验帧不得刷新时间。
/// 结果经 fresh()/fresh_at() 暴露；#23 起由调用方接入 remote_valid
/// 判定（仿真/固件同一套）。
#[derive(Debug, Clone, Copy, Default)]
pub struct RemoteFreshness {
    /// 最后一帧合法帧的时刻（单位由调用方约定，推荐毫秒）
    last_legal_ms: u32,
    /// 是否已收到过至少一帧合法帧
    seen_legal: bool,
    /// 调用方推进到的当前时刻（note_legal_frame 时同步置为帧时刻）
    now_ms: u32,
}

impl RemoteFreshness {
    pub const fn new() -> Self {
        RemoteFreshness { last_legal_ms: 0, seen_legal: false, now_ms: 0 }
    }

    /// 记录一帧合法帧到达的时刻 t_ms（毫秒）。同时把当前时刻推进到
    /// t_ms（帧到达即"现在"）。
    pub fn note_legal_frame(&mut self, t_ms: u32) {
        self.last_legal_ms = t_ms;
        self.now_ms = t_ms;
        self.seen_legal = true;
    }

    /// 推进时间到 t_ms 并返回最新判定（可每拍调用，供 stats().fresh 观测）
    pub fn on_tick(&mut self, t_ms: u32) -> bool {
        self.fresh_at(t_ms)
    }

    /// 无参查询：基于最近一次 fresh_at / on_tick / note_legal_frame 的时刻判定。
    /// 供 RemoteStats::fresh 等无时间上下文的观测口使用。
    pub fn fresh(&self) -> bool {
        if !self.seen_legal {
            return false;
        }
        self.now_ms.wrapping_sub(self.last_legal_ms) <= CFG_REMOTE_FRESHNESS_WINDOW_MS
    }

    /// 在时刻 t_ms 判定遥控是否新鲜，并把内部"当前时刻"同步到 t_ms：
    /// 从这里之后，无参的 fresh()（stats().fresh 走这条）读到的就是 t_ms，
    /// 不会停留在上一次 note_legal_frame 的时刻。
    /// 从未收到合法帧 → 不新鲜；距最后一帧合法帧超过新鲜窗口 → 不新鲜。
    /// u32 环绕安全：用差值比较，不用绝对大小比较。
    pub fn fresh_at(&mut self, t_ms: u32) -> bool {
        self.now_ms = t_ms;
        if !self.seen_legal {
            return false;
        }
        t_ms.wrapping_sub(self.last_legal_ms) <= CFG_REMOTE_FRESHNESS_WINDOW_MS
    }

    /// 距最后一帧合法帧的毫秒数（从未收到合法帧返回 None）
    pub fn ms_since_legal(&self, t_ms: u32) -> Option<u32> {
        if !self.seen_legal {
            None
        } else {
            Some(t_ms.wrapping_sub(self.last_legal_ms))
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

    // ===== issue #8: 遥控帧新鲜度（共享判定，观测用，不接入丢控行为） =====

    use super::CFG_REMOTE_FRESHNESS_WINDOW_MS;

    /// 推一整帧并记录合法帧时间（仿真/固件共用路径：帧完成后调
    /// freshness().note_legal_frame）
    fn push_frame_at(fsm: &mut RemoteFsm, t_ms: u32) -> bool {
        let f = frame(0.5, 0.0, 0.0, 0.0);
        let mut completed = false;
        for &b in &f {
            completed = fsm.push_byte(b);
        }
        if completed {
            fsm.freshness().note_legal_frame(t_ms);
        }
        completed
    }

    #[test]
    fn fresh_right_after_legal_frame() {
        let mut fsm = RemoteFsm::new();
        assert!(push_frame_at(&mut fsm, 1000));
        // 刚收到合法帧：新鲜
        assert!(fsm.fresh_at(1000));
        assert!(fsm.stats().fresh);
    }

    #[test]
    fn stays_fresh_while_frames_keep_arriving() {
        let mut fsm = RemoteFsm::new();
        // 正常 50Hz 帧：每 20ms 一帧，持续远超一个窗口
        let mut t = 0u32;
        while t < 10_000 {
            t += 20;
            assert!(push_frame_at(&mut fsm, t), "第 {}ms 帧应合法", t);
            assert!(fsm.fresh_at(t), "连续来帧期间必须保持新鲜 (t={})", t);
        }
        assert!(fsm.stats().fresh);
    }

    #[test]
    fn becomes_stale_after_frames_stop() {
        let mut fsm = RemoteFsm::new();
        assert!(push_frame_at(&mut fsm, 1000));
        // 窗口内仍新鲜
        assert!(fsm.fresh_at(1000 + CFG_REMOTE_FRESHNESS_WINDOW_MS));
        // 窗口刚过：不新鲜
        assert!(!fsm.fresh_at(1000 + CFG_REMOTE_FRESHNESS_WINDOW_MS + 1));
        assert!(!fsm.stats().fresh);
        assert_eq!(
            fsm.freshness().ms_since_legal(1000 + CFG_REMOTE_FRESHNESS_WINDOW_MS + 1),
            Some(CFG_REMOTE_FRESHNESS_WINDOW_MS + 1)
        );
    }

    #[test]
    fn bad_crc_frame_does_not_refresh() {
        let mut fsm = RemoteFsm::new();
        assert!(push_frame_at(&mut fsm, 1000));
        // 坏 CRC 帧（帧头对、校验错）：不得刷新时间戳
        let mut bad = frame(0.9, 0.0, 0.0, 0.0);
        bad[18] ^= 0xFF;
        let mut completed = false;
        for &b in &bad {
            completed = fsm.push_byte(b);
        }
        assert!(completed, "坏 CRC 帧也会完成字节流，只是被 parse 丢弃");
        // 调用方（固件/仿真）只在 parse 接受（poll() 返回 Some）时才记时间，
        // 坏帧不会触发 note_legal_frame —— 本测试不记即正确接线的模拟。
        assert_eq!(fsm.stats().drop_count, 1);
        // 窗口外必须仍判不新鲜（坏帧没有续命）
        assert!(!fsm.fresh_at(1000 + CFG_REMOTE_FRESHNESS_WINDOW_MS + 1));
        // 对照：若是合法帧则会续命到新鲜
        assert!(push_frame_at(&mut fsm, 1000 + CFG_REMOTE_FRESHNESS_WINDOW_MS + 1));
        assert!(fsm.fresh_at(1000 + CFG_REMOTE_FRESHNESS_WINDOW_MS + 1));
    }

    #[test]
    fn no_legal_frame_ever_not_fresh() {
        let mut fsm = RemoteFsm::new();
        // 一帧合法帧都没有（哪怕推过垃圾字节）
        for &b in &[0x01u8, 0x02, 0xAA, 0x55, 0x03] {
            fsm.push_byte(b);
        }
        assert!(!fsm.fresh_at(999_999));
        assert!(!fsm.stats().fresh);
    }

    #[test]
    fn fresh_follows_last_query_time() {
        // 回归（PR #19）：fresh() 只能有一个时钟。原先 now_ms 只由
        // on_tick / note_legal_frame 推进，单独调 fresh_at 之后
        // stats().fresh 会停在旧时刻，报出"帧已停但依然新鲜"。
        let mut f = RemoteFreshness::new();
        f.note_legal_frame(1000);
        assert!(f.fresh());
        let stale_t = 1000 + CFG_REMOTE_FRESHNESS_WINDOW_MS + 1;
        assert!(!f.fresh_at(stale_t));
        assert!(!f.fresh(), "fresh_at 之后 fresh() 必须读到同一个时刻");
        assert!(f.fresh_at(1000 + CFG_REMOTE_FRESHNESS_WINDOW_MS));
        assert!(f.fresh(), "回到窗口内也要跟着同步回来");
    }

    #[test]
    fn shared_judgment_one_implementation() {
        // 仿真与固件必须用同一个 RemoteFreshness 判定——直接构造两条
        // 调用路径：固件（tick→ms）与仿真（Rig.t→ms），断言同一输入
        // 下结果一致，且都落在窗口边界语义上。
        let fw_path = {
            let mut f = RemoteFreshness::new();
            // 固件: 400Hz, tick*LOOP_US/1000 → 2.5ms/拍
            f.note_legal_frame(100 * 5 / 2); // tick=100 → 250ms
            f.fresh_at(250 + CFG_REMOTE_FRESHNESS_WINDOW_MS)
        };
        let sim_path = {
            let mut s = RemoteFreshness::new();
            // 仿真: Rig.t (s) → ms
            s.note_legal_frame((0.25f32 * 1000.0) as u32);
            s.fresh_at(250 + CFG_REMOTE_FRESHNESS_WINDOW_MS)
        };
        assert!(fw_path, "固件路径窗口内应新鲜");
        assert!(sim_path, "仿真路径窗口内应新鲜");
        assert_eq!(fw_path, sim_path, "两条路径必须同判");
        // 边界外一致
        let fw_out = {
            let mut f = RemoteFreshness::new();
            f.note_legal_frame(250);
            f.fresh_at(251 + CFG_REMOTE_FRESHNESS_WINDOW_MS)
        };
        assert!(!fw_out);
    }

    #[test]
    fn u32_wraparound_safe() {
        let mut fsm = RemoteFreshness::new();
        // 时间回绕（固件 tick.wrapping_add 场景）：最后一帧在 u32 顶部附近
        fsm.note_legal_frame(u32::MAX - 100);
        // 回绕到 0 需要 101ms（MAX-100 → MAX → 0），再加 50ms，差值 151ms，仍在窗口内
        assert!(fsm.fresh_at(50));
        assert_eq!(fsm.ms_since_legal(50), Some(151));
        // 回绕后远超窗口
        assert!(!fsm.fresh_at(CFG_REMOTE_FRESHNESS_WINDOW_MS + 200));
    }
}
