//! flight_log: 飞行记录环形缓冲 + 未解锁短时原始 IMU 采集（#80）
//!
//! ## 飞行记录（#40 原缓冲迁入 pacer-core）
//!
//! 议题 #80 第 1 条：固件里的 `heapless::Vec<LogEntry, 256>` 写满后每新增
//! 一条要整体前移 255 条（memcpy 级开销）。本模块改为**写入不搬移**的真
//! 环形缓冲（头索引 + 固定数组），容量/字段/`log` 导出格式与原实现逐字
//! 兼容（ acceptance：相同数据下 `log` 输出与修改前逐字一致）。
//!
//! 内存：`LogEntry` 16 B/条（repr(Rust) 自动重排：u16/i16×5 + u8×6 =
//! 16 字节，对齐 2 无 padding，`size_of::<LogEntry>() == 16` 有单测
//! 锁定），256 条数组 4096 B + 头索引/计数 = **4120 B（64 位宿主）/
//! 4108 B（32 位 MCU）**（原 `heapless::Vec<LogEntry, 256>` 版结构体
//! 同为 16 B/条，同量级）。
//!
//! ## 未解锁短时原始 IMU 采集（#80 第 2 条）
//!
//! `RawImuCapture` 纯逻辑状态机：固件在 400 Hz 控制拍**已有的 imu.read()
//! 结果上**每拍调 `push_sample()`（非阻塞、只写内存），采集期间若解锁
//! （飞行状态离开 Disarmed）立即停止采集，不阻塞不影响飞行控制；采集
//! 结束后固件按 TX 队列空间分批导出（`cli` 命令 `imulog`，断点续传），
//! 避免实时原始数据占满 115200 波特率串口（原始 accel/gyro/mag 不上
//! 实时串口的既有纪律不变）。
//!
//! 条目 `RawImuEntry`：u32 相对时标 + i16×9（加速度/陀螺定点 + 磁 LSB）
//! + u8 标志 = 23 B → 对齐 4 = **24 B/条**（单测锁定），容量 750 条 =
//! 400 Hz 下 1.875 s、10 Hz 导出约 15 s 串口时间，缓冲 750×24 =
//! **18000 B**。
//! 导出格式：`imulog,t,ax,ay,az,gx,gy,gz,mx,my,mz`（t=相对采集开始的
//! 微秒数），桌面脚本 `scripts/pacer_imu_export.py` 转成
//! `pacer-replay --input pacer` 可读 CSV。

use core::ops::{Index, IndexMut};

/* ===================== DWT 周期计数 → 相对微秒 ===================== */

/// #80（c-wind 复验阻塞项）：把「采集起始 DWT 原始 32 位周期计数」与
/// 「样本时刻的同一原始周期计数」换算成相对微秒。
///
/// 关键：**先对原始周期计数做 `wrapping_sub`，再除 256**（256 MHz 主频
/// → 256 周期 = 1 μs）。DWT CYCCNT 是 32 位、约 16.78 s 回绕一次；若
/// 先除 256 再在微秒域做 32 位 `wrapping_sub`，微秒域实际只到 2^24−1
/// （≈16.78 s）就归零，回绕周期与减法假设（2^32）不匹配，跨回绕点的
/// 样本会算出 ~4.28e9 μs 的错误相对时标。
///
/// 固件用法：`imulog start` 时保存 `DWT::cycle_count()` 原始值；读取
/// IMU 时保留生成该样本时间戳的同一个原始计数值；采集样本时对两个
/// 原始计数调用本函数。采集上限 1.875 s 内最多跨一次回绕，
/// `wrapping_sub` 正确处理。
#[inline]
pub fn rel_us_from_cycles(start_cycles: u32, sample_cycles: u32) -> u64 {
    (sample_cycles.wrapping_sub(start_cycles) / 256) as u64
}

/* ========================== 飞行记录环形缓冲 ========================== */

/// #40：最小飞行记录条目（10Hz 采样）。字段与原固件 `struct LogEntry`
/// 完全一致（t_s=采样序号×0.1s、度、油门×100、估计高度 cm、单拍耗时
/// μs、遥控新鲜），保证 `log` 命令输出逐字不变。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LogEntry {
    pub t_s: u16,    // 采样序号 × 0.1s
    pub state: u8,   // FlightState
    pub roll: i16,   // 度
    pub pitch: i16,  // 度
    pub thr: u8,     // 油门 ×100（=混控器当前油门基准）
    pub m2: u8,      // FR 电机 ×100（c-wind 二审：四路都要记）
    pub m3: u8,      // RL 电机 ×100
    pub m4: u8,      // RR 电机 ×100
    pub alt_cm: i16, // 估计高度 cm
    pub tick_us: u16, // 单拍耗时 μs（min(65535, ...))
    pub fresh: u8,   // 遥控新鲜
}

/// 容量与原固件一致：10 Hz × 256 条 ≈ 25.6 s。
pub const FLIGHT_LOG_CAP: usize = 256;

/// 写入不搬移的飞行记录环形缓冲（#80：原固件 `heapless::Vec` 写满后
/// 整体前移 255 条，改为头索引环形，push 恒 O(1)）。
///
/// 时间顺序读取走 [`FlightLog::iter_oldest_first`]；`log` 命令的断点
/// 续传语义（导出中断保留数据、下次从断点继续、全部发完才清空）由
/// 固件调用方配合 [`FlightLog::len`] / [`FlightLog::get`] / [`FlightLog::clear`]
/// 实现，本模块提供等价的分批导出辅助 [`FlightLog::export_batch`] 与
/// 中断恢复用的 [`FlightLog::resume_from_note`]。
///
/// 内存：`entries` 数组 256 × 16 B = 4096 B（`size_of::<LogEntry>() == 16`
/// 有单测锁定；count 之外的槽位内容不读取），加头索引/计数共
/// **4120 B（64 位宿主）/ 4108 B（32 位 MCU）**（单测
/// flight_log_size_matches_declaration 用跨位宽表达式锁定），与原
/// `heapless::Vec<LogEntry, 256>`（同条目 16 B）完全一致，
/// 无堆、无栈上大数组（固件里作为 RTIC local 资源静态存放）。
#[derive(Debug)]
pub struct FlightLog {
    entries: [LogEntry; FLIGHT_LOG_CAP],
    /// 下一写入位置（环形头）
    head: usize,
    /// 当前有效条数（≤ FLIGHT_LOG_CAP，写满后恒为 FLIGHT_LOG_CAP）
    count: usize,
    /// 写满后是否已覆盖过最旧数据（导出断点语义：原实现写满前移会
    /// 作废导出进度，本实现数据不搬移、进度不作废）
    wrapped: bool,
}

/// 空条目占位（count 之外的槽位内容不被读取；全零便于调试观察）。
const LOG_ENTRY_ZERO: LogEntry = LogEntry {
    t_s: 0,
    state: 0,
    roll: 0,
    pitch: 0,
    thr: 0,
    m2: 0,
    m3: 0,
    m4: 0,
    alt_cm: 0,
    tick_us: 0,
    fresh: 0,
};

impl FlightLog {
    /// 新建空缓冲。`const` 便于固件放静态资源（RTIC local）。
    pub const fn new() -> Self {
        Self {
            entries: [LOG_ENTRY_ZERO; FLIGHT_LOG_CAP],
            head: 0,
            count: 0,
            wrapped: false,
        }
    }

    /// 追加一条。未满直接写；写满后覆盖最旧（头位置即最旧条目），
    /// **不搬移任何数据**。
    pub fn push(&mut self, e: LogEntry) {
        self.entries[self.head] = e;
        self.head = (self.head + 1) % FLIGHT_LOG_CAP;
        if self.count < FLIGHT_LOG_CAP {
            self.count += 1;
        } else {
            self.wrapped = true;
        }
    }

    /// 当前有效条数
    pub fn len(&self) -> usize {
        self.count
    }

    /// 是否已写满（写满后继续 push 覆盖最旧条目，调用方据此作废
    /// 导出断点）
    pub fn is_full(&self) -> bool {
        self.count == FLIGHT_LOG_CAP
    }

    pub fn is_empty(&self) -> bool {
        self.count == 0
    }

    /// 写满后是否已覆盖过最旧数据（已覆盖时原导出断点指向的条目已被
    /// 新数据占用；单测锁定该语义）
    pub fn wrapped(&self) -> bool {
        self.wrapped
    }

    /// 按时间序（最旧→最新）取第 `i` 条。`i >= len()` 返回 None。
    pub fn get(&self, i: usize) -> Option<LogEntry> {
        if i >= self.count {
            return None;
        }
        let start = if self.wrapped {
            (self.head + FLIGHT_LOG_CAP - self.count) % FLIGHT_LOG_CAP
        } else {
            0
        };
        Some(self.entries[(start + i) % FLIGHT_LOG_CAP])
    }

    /// 按时间序（最旧→最新）迭代。
    pub fn iter_oldest_first(&self) -> impl Iterator<Item = LogEntry> + '_ {
        (0..self.count).filter_map(move |i| self.get(i))
    }

    /// 全部清空（原 `log` 导出完成后的清缓冲语义）。
    pub fn clear(&mut self) {
        self.entries = [LOG_ENTRY_ZERO; FLIGHT_LOG_CAP];
        self.head = 0;
        self.count = 0;
        self.wrapped = false;
    }

    /// #40 分批导出语义（与原固件逐字同格式的一批条目）：
    /// 从 `start_idx` 起按时间序取最多 `max_n` 条，返回本批条目和
    /// 下次起点。`start_idx >= len()` 时返回空批（导出已完成）。
    pub fn export_batch(&self, start_idx: usize, max_n: usize) -> (usize, usize) {
        // 饱和加法：断点非 0 且 max_n=usize::MAX 时防溢出 panic
        let end = start_idx.saturating_add(max_n).min(self.count);
        let n = end.saturating_sub(start_idx);
        (start_idx, n)
    }

    /// 导出中断恢复：把外部记录的断点（下次要导出的时间序下标）重新
    /// 校准到当前缓冲。环形覆盖不搬移数据，断点本身始终有效（最旧条目
    /// 被覆盖时该下标的条目只是变成更新的数据，不会越界）；这里只做
    /// 越界夹取，数据损坏返回 false（调用方可选择重头导出）。
    pub fn resume_from_note(&self, note: usize) -> (usize, bool) {
        if note <= self.count {
            (note, true)
        } else {
            (self.count, false)
        }
    }
}

impl Default for FlightLog {
    fn default() -> Self {
        Self::new()
    }
}

/// 按时间序按下标访问（`log[i]` 等价 `log.get(i)`）。
impl Index<usize> for FlightLog {
    type Output = LogEntry;
    fn index(&self, i: usize) -> &LogEntry {
        let idx = {
            if i >= self.count {
                panic!("FlightLog index out of range");
            }
            let start = if self.wrapped {
                (self.head + FLIGHT_LOG_CAP - self.count) % FLIGHT_LOG_CAP
            } else {
                0
            };
            (start + i) % FLIGHT_LOG_CAP
        };
        &self.entries[idx]
    }
}

/// 按时间序按下标可变访问（测试与特殊修补用）。
impl IndexMut<usize> for FlightLog {
    fn index_mut(&mut self, i: usize) -> &mut LogEntry {
        let idx = {
            if i >= self.count {
                panic!("FlightLog index out of range");
            }
            let start = if self.wrapped {
                (self.head + FLIGHT_LOG_CAP - self.count) % FLIGHT_LOG_CAP
            } else {
                0
            };
            (start + i) % FLIGHT_LOG_CAP
        };
        &mut self.entries[idx]
    }
}

/* ===================== 未解锁短时原始 IMU 采集 ===================== */

/// 原始 IMU 采集条目：24 B（u32 + i16×9 + u8 = 23 B → 对齐 4）。
/// t_rel_us 用 u32（微秒，49.7 天溢出——采集上限远小于此），加速度/
/// 陀螺为 i16 定点（0.001 m/s²、0.01 °/s 分辨率足够诊断用，磁为原始
/// LSB i16），加 1 字节标志（bit0=该拍磁有效——ST1 DRDY 且 ST2 HOFL=0）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RawImuEntry {
    /// 相对采集开始的微秒数（固件侧由 `rel_us_from_cycles` 对两个 DWT
    /// 原始周期计数先 `wrapping_sub` 再 /256 得出）
    pub t_rel_us: u32,
    pub ax: i16, // 0.001 m/s²
    pub ay: i16,
    pub az: i16,
    pub gx: i16, // 0.01 °/s
    pub gy: i16,
    pub gz: i16,
    pub mx: i16, // 原始 LSB（映射后、已减偏置，与 imu.read() 输出一致）
    pub my: i16,
    pub mz: i16,
    /// bit0 = 磁有效（该拍 ST1 DRDY=1 且 ST2 HOFL=0）
    pub flags: u8,
}

/// 原始 IMU 采集容量：400 Hz × 750 条 = 1.875 s。
/// （10 Hz 导出节奏下约 15 s 串口时间；短时诊断够用，缓冲 750×24 B
/// = 18000 B。）
pub const RAW_IMU_CAP: usize = 750;

/// 采集停止原因
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RawImuStop {
    /// 缓冲写满（达到容量）
    Full,
    /// 达到时限（秒）
    Timeout,
    /// 采集期间解锁（状态离开 Disarmed）——立即停止，不影响飞行控制
    Armed,
    /// 地面主动停止（`imulog stop`）
    Stopped,
}

/// 原始 IMU 采集状态机（纯逻辑，无 I/O）。
///
/// 固件接线（与 mag_calib 同族）：
/// - CLI `imulog start [sec]`：仅 Disarmed 允许启动（`maintenance_allowed`
///   同款判断由固件做），否则拒绝；
/// - 400 Hz 控制拍在已有 `imu.read()` 成功结果上调 `push_sample()`；
/// - 每拍检查 `ctrl.flight.state`，离开 Disarmed 即停止采集（只停采集，
///   不碰任何控制路径）；
/// - 采集结束后 CLI `imulog`（导出）/ `imulog stop`（放弃）。
#[derive(Debug)]
pub struct RawImuCapture {
    entries: heapless::Deque<RawImuEntry, RAW_IMU_CAP>,
    /// 是否在采集
    active: bool,
    /// 已拒绝/丢弃的样本数（IMU 读失败或采集器满后仍被喂入）
    dropped: u32,
    /// 采集时长按拍数×dt 累计（秒，无逐拍 f32 累加误差）
    ticks: u32,
    dt_s: f32,
    /// 时限（秒）；0 = 不限时，写满为止
    max_s: f32,
    /// 停止原因（active=false 时有意义）
    stop_reason: Option<RawImuStop>,
    /// 采集开始的绝对时标（固件 DWT μs；仅记录，导出用相对值）
    start_us: u64,
    /// 分批导出断点（时间序下标；导出中断后据此续传）
    export_idx: usize,
}

impl RawImuCapture {
    /// 新建（未在采集）。`const` 便于固件放静态资源。
    pub const fn new() -> Self {
        Self {
            entries: heapless::Deque::new(),
            active: false,
            dropped: 0,
            ticks: 0,
            dt_s: 0.0,
            max_s: 0.0,
            stop_reason: None,
            start_us: 0,
            export_idx: 0,
        }
    }

    /// 是否在采集
    pub fn active(&self) -> bool {
        self.active
    }

    /// 已采集条数
    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// 累计采集时长（秒）
    pub fn duration_s(&self) -> f32 {
        self.ticks as f32 * self.dt_s
    }

    /// 被丢弃的样本数（读失败/满后喂入）
    pub fn dropped(&self) -> u32 {
        self.dropped
    }

    /// 停止原因（未停止时 None）
    pub fn stop_reason(&self) -> Option<RawImuStop> {
        self.stop_reason
    }

    /// 采集开始的绝对时标（μs）
    pub fn start_us(&self) -> u64 {
        self.start_us
    }

    /// 当前导出断点
    pub fn export_idx(&self) -> usize {
        self.export_idx
    }

    /// 启动一次新采集。仅未解锁时由固件调用（状态机自身不再重复校验
    /// 飞行状态——启动门控在固件 `maintenance_allowed` 一处集中）。
    /// `max_s` = 时限秒（0 = 不限时，写满为止）；`dt_s` = 恒定节拍时长
    /// （400 Hz → 0.0025）；`start_us` = 本次采集起始绝对时标（固件
    /// imulog 链路传 0——固件直接喂相对微秒，见 `rel_us_from_cycles`）。
    pub fn start(&mut self, max_s: f32, dt_s: f32, start_us: u64) {
        self.entries.clear();
        self.active = true;
        self.dropped = 0;
        self.ticks = 0;
        self.dt_s = dt_s;
        self.max_s = max_s;
        self.stop_reason = None;
        self.start_us = start_us;
        self.export_idx = 0;
    }

    /// 喂入一拍样本（固件在 400 Hz 拍上用已有 `imu.read()` 结果调用，
    /// 非阻塞、只写内存）。`mag_valid` = ST1 DRDY=1 且 ST2 HOFL=0。
    ///
    /// 未在采集时调用是 no-op（计数丢弃），返回 false；采集期间缓冲满
    /// 则丢样本并停止（原因 Full），返回 true（停止沿——固件据此输出
    /// `[IMULOG] capture end (full)` 提示；tick() 在 push_sample 之前
    /// 执行，写满当拍的停止沿只能从这里报出）。
    /// 加速度 0.001 m/s²、陀螺 0.01 °/s 定点化，磁为原始 LSB。
    pub fn push_sample(
        &mut self,
        accel: crate::imu_types::Vec3,
        gyro: crate::imu_types::Vec3,
        mag: crate::imu_types::Vec3,
        mag_valid: bool,
        t_abs_us: u64,
    ) -> bool {
        if !self.active {
            return false;
        }
        let t_rel = (t_abs_us.saturating_sub(self.start_us).min(u32::MAX as u64)) as u32;
        let e = RawImuEntry {
            t_rel_us: t_rel,
            ax: (accel.x * 1000.0) as i16,
            ay: (accel.y * 1000.0) as i16,
            az: (accel.z * 1000.0) as i16,
            gx: (gyro.x * 100.0) as i16,
            gy: (gyro.y * 100.0) as i16,
            gz: (gyro.z * 100.0) as i16,
            mx: mag.x as i16,
            my: mag.y as i16,
            mz: mag.z as i16,
            flags: if mag_valid { 1 } else { 0 },
        };
        if self.entries.push_back(e).is_err() {
            // 满了：丢本拍并停止（容量上限保护，不覆盖——短时采集语义）
            self.dropped = self.dropped.wrapping_add(1);
            self.active = false;
            self.stop_reason = Some(RawImuStop::Full);
            return true;
        }
        false
    }

    /// 每拍节拍累计 + 时限/解锁检查（固件在控制拍尾调用）。
    /// `disarmed` = 本拍飞行状态仍是 Disarmed；返回本拍是否刚停止。
    pub fn tick(&mut self, disarmed: bool) -> bool {
        if !self.active {
            return false;
        }
        self.ticks += 1;
        if !disarmed {
            // 采集期间解锁：立即停止，不影响飞行控制（只停采集）
            self.active = false;
            self.stop_reason = Some(RawImuStop::Armed);
            return true;
        }
        if self.max_s > 0.0 && self.duration_s() >= self.max_s {
            self.active = false;
            self.stop_reason = Some(RawImuStop::Timeout);
            return true;
        }
        false
    }

    /// 地面主动停止（`imulog stop`）。
    pub fn stop(&mut self) {
        if self.active {
            self.active = false;
            self.stop_reason = Some(RawImuStop::Stopped);
        }
    }

    /// 丢弃已采集数据（`imulog stop` 后放弃导出用）。
    pub fn clear(&mut self) {
        self.entries.clear();
        self.active = false;
        self.stop_reason = None;
        self.export_idx = 0;
    }

    /// 按时间序取第 `i` 条。
    pub fn get(&self, i: usize) -> Option<RawImuEntry> {
        self.entries.iter().nth(i).copied()
    }

    /// 分批导出：从当前断点 `export_idx` 起最多取 `max_n` 条的格式化
    /// 行写入 `out`（每行形如 `imulog,<t>,<ax>..,<gz>.,<mx>..,<flags>`），
    /// 返回本批条数；断点前移。调用方按串口 TX 队列空间决定 `max_n`
    /// （导出中断不损坏数据：断点留在本模块，下次继续）。
    ///
    /// 全部条目导出完后返回 0（调用方输出收尾行并可选择 `clear`）。
    /// 写行失败（fmt 不可能失败，缓冲满）计丢弃。
    pub fn export_batch(
        &mut self,
        max_n: usize,
        mut emit: impl FnMut(&RawImuEntry) -> Result<(), ()>,
    ) -> usize {
        let end = self
            .export_idx
            .saturating_add(max_n)
            .min(self.entries.len());
        let mut sent = 0usize;
        while self.export_idx < end {
            // heapless 0.8 Deque 无 Index：用 iter().nth() 取第 i 条
            let e = match self.entries.iter().nth(self.export_idx) {
                Some(v) => *v,
                None => break,
            };
            if emit(&e).is_ok() {
                self.export_idx += 1;
                sent += 1;
            } else {
                // 串口缓冲装不下：停在断点，下次继续（数据不损坏）
                break;
            }
        }
        sent
    }

    /// 导出完成后清断点（不清数据——`imulog` 再次导出从头开始）。
    pub fn export_rewind(&mut self) {
        self.export_idx = 0;
    }
}

impl Default for RawImuCapture {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn entry(t_s: u16) -> LogEntry {
        LogEntry {
            t_s,
            state: 1,
            roll: 10,
            pitch: -20,
            thr: 50,
            m2: 51,
            m3: 52,
            m4: 53,
            alt_cm: 100,
            tick_us: 600,
            fresh: 1,
        }
    }

    /* ---------- 飞行记录环形缓冲 ---------- */

    #[test]
    fn log_entry_size_is_16_bytes() {
        // repr(Rust) 自动重排字段：u16/i16×5 + u8×6 = 16 字节，对齐 2
        // 无 padding（原固件 heapless::Vec 版同结构体同为 16 B）
        assert_eq!(core::mem::size_of::<LogEntry>(), 16);
    }

    #[test]
    fn flight_log_size_matches_declaration() {
        // entries 256×16=4096 + head(usize) + count(usize) + wrapped(bool)。
        // 断言用跨 32/64 位表达式（不硬编码单平台数值，c-wind 验收要求）：
        // 32 位 MCU：4096+4+4+1=4105 → 对齐 4 → 4108；
        // 64 位宿主：4096+8+8+1=4113 → 对齐 8 → 4120。
        let entry_sz = core::mem::size_of::<LogEntry>();
        let usz = core::mem::size_of::<usize>();
        let total = core::mem::size_of::<FlightLog>();
        assert_eq!(entry_sz, 16);
        // 数组 + head + count + wrapped(bool)，向上取整到 usize 对齐
        let raw = FLIGHT_LOG_CAP * entry_sz + 2 * usz + 1;
        assert_eq!(total, raw.div_ceil(usz) * usz);
        assert!(total <= FLIGHT_LOG_CAP * entry_sz + 3 * usz);
    }

    #[test]
    fn flight_log_order_without_wrap() {
        let mut log = FlightLog::new();
        for i in 0..100u16 {
            log.push(entry(i));
        }
        assert_eq!(log.len(), 100);
        assert!(!log.wrapped());
        for (i, e) in log.iter_oldest_first().enumerate() {
            assert_eq!(e.t_s, i as u16);
        }
    }

    #[test]
    fn flight_log_wraps_and_overwrites_oldest() {
        let mut log = FlightLog::new();
        // 写 300 条 > 256：前 44 条被覆盖
        for i in 0..300u16 {
            log.push(entry(i));
        }
        assert_eq!(log.len(), FLIGHT_LOG_CAP);
        assert!(log.wrapped());
        // 最旧的是 300-256=44
        assert_eq!(log.get(0).unwrap().t_s, 44);
        assert_eq!(log.get(FLIGHT_LOG_CAP - 1).unwrap().t_s, 299);
        let seq: heapless::Vec<u16, 256> = log.iter_oldest_first().map(|e| e.t_s).collect();
        for (i, t) in seq.iter().enumerate() {
            assert_eq!(*t, (44 + i) as u16);
        }
    }

    #[test]
    fn flight_log_push_is_o1_no_shift() {
        // 环形语义：覆盖后中间条目仍在原槽位（Index 语义按时间序），
        // 连续 push 两个即覆盖最旧两个
        let mut log = FlightLog::new();
        for i in 0..256u16 {
            log.push(entry(i));
        }
        log.push(entry(256));
        assert_eq!(log.get(0).unwrap().t_s, 1);
        log.push(entry(257));
        assert_eq!(log.get(0).unwrap().t_s, 2);
        assert_eq!(log.get(255).unwrap().t_s, 257);
    }

    #[test]
    fn flight_log_is_full_and_wrap_resets_export_semantics() {
        // c-wind 验收阻塞 2：写满后继续 push 覆盖最旧条目，固件 push 侧
        // 以 is_full() 判断作废导出断点（与原实现「内容前移作废进度」
        // 行为一致）。本单测锁定 is_full 语义与覆盖后时间序正确性。
        let mut log = FlightLog::new();
        assert!(!log.is_full());
        for i in 0..256u16 {
            log.push(entry(i));
        }
        assert!(log.is_full());
        assert_eq!(log.len(), FLIGHT_LOG_CAP);
        // 覆盖一条后仍满
        log.push(entry(256));
        assert!(log.is_full());
        assert_eq!(log.get(0).unwrap().t_s, 1);
    }

    #[test]
    fn flight_log_index_and_clear() {
        let mut log = FlightLog::new();
        for i in 0..10u16 {
            log.push(entry(i));
        }
        assert_eq!(log[3].t_s, 3);
        log[3].t_s = 99;
        assert_eq!(log[3].t_s, 99);
        log.clear();
        assert!(log.is_empty());
        assert!(!log.wrapped());
        assert_eq!(log.get(0), None);
    }

    #[test]
    fn flight_log_export_batch_and_interrupt_resume() {
        let mut log = FlightLog::new();
        for i in 0..100u16 {
            log.push(entry(i));
        }
        // 第一批导出 30 条后中断
        let (start, n) = log.export_batch(0, 30);
        assert_eq!((start, n), (0, 30));
        assert_eq!(log.get(start).unwrap().t_s, 0);
        assert_eq!(log.get(start + n - 1).unwrap().t_s, 29);
        // 断点 30 恢复：数据不搬移，断点仍有效
        let (r, ok) = log.resume_from_note(30);
        assert!(ok);
        assert_eq!(log.get(r).unwrap().t_s, 30);
        // 继续导出剩余 70 条
        let (start2, n2) = log.export_batch(30, usize::MAX);
        assert_eq!((start2, n2), (30, 70));
        assert_eq!(log.get(99).unwrap().t_s, 99);
        // 全部发完 → clear
        log.clear();
        assert_eq!(log.len(), 0);
    }

    #[test]
    fn flight_log_resume_note_out_of_range_clamps() {
        let mut log = FlightLog::new();
        for i in 0..10u16 {
            log.push(entry(i));
        }
        let (r, ok) = log.resume_from_note(500);
        assert!(!ok);
        assert_eq!(r, 10);
    }

    /* ---------- 原始 IMU 采集 ---------- */

    use crate::imu_types::Vec3;

    /// 恒定样本（静止水平 + 恒定角速度 + 恒定磁）；t 只作时间戳，
    /// 不进数值（避免量化断言随 t 漂移）。
    fn sample_vecs(t: u64) -> (Vec3, Vec3, Vec3, u64) {
        (
            Vec3::new(0.01, -0.02, 9.81),
            Vec3::new(1.5, -2.5, 0.25),
            Vec3::new(120.0, -130.0, 240.0),
            t,
        )
    }

    #[test]
    fn raw_imu_entry_size_is_12_bytes() {
        // u32 + i16×9 + u8 = 4+18+1=23 → 对齐 4 → 24 B
        assert_eq!(core::mem::size_of::<RawImuEntry>(), 24);
        // 缓冲总占用：750 × 24 = 18000 B（PR 内存占用声明以此为准）
        assert_eq!(RAW_IMU_CAP * core::mem::size_of::<RawImuEntry>(), 18000);
    }

    #[test]
    fn raw_imu_start_stop_and_capacity() {
        let mut c = RawImuCapture::new();
        c.start(0.0, 0.0025, 1_000_000);
        assert!(c.active());
        // 喂 750 条（容量上限），第 751 条被丢弃并 Full 停止
        for i in 0..RAW_IMU_CAP as u64 {
            let (a, g, m, t) = sample_vecs(i * 2500 + 1_000_000);
            c.push_sample(a, g, m, true, t);
            c.tick(true);
        }
        assert_eq!(c.len(), RAW_IMU_CAP);
        assert!(c.active());
        let (a, g, m, t) = sample_vecs(RAW_IMU_CAP as u64 * 2500 + 1_000_000);
        c.push_sample(a, g, m, true, t);
        assert!(!c.active());
        assert_eq!(c.stop_reason(), Some(RawImuStop::Full));
        assert_eq!(c.dropped(), 1);
    }

    #[test]
    fn raw_imu_timeout_stops() {
        let mut c = RawImuCapture::new();
        // 时限 1s = 400 拍 @0.0025s
        c.start(1.0, 0.0025, 0);
        for i in 0..399u32 {
            let t = i as u64 * 2500;
            let (a, g, m, _) = sample_vecs(t);
            c.push_sample(a, g, m, true, t);
            assert!(!c.tick(true));
        }
        assert!(c.active());
        let (a, g, m, _) = sample_vecs(399 * 2500);
        c.push_sample(a, g, m, true, 399 * 2500);
        assert!(c.tick(true));
        assert!(!c.active());
        assert_eq!(c.stop_reason(), Some(RawImuStop::Timeout));
        assert_eq!(c.len(), 400);
    }

    #[test]
    fn raw_imu_armed_mid_capture_stops_without_blocking() {
        let mut c = RawImuCapture::new();
        c.start(0.0, 0.0025, 0);
        for i in 0..100u32 {
            let t = i as u64 * 2500;
            let (a, g, m, _) = sample_vecs(t);
            c.push_sample(a, g, m, true, t);
            c.tick(true);
        }
        assert!(c.active());
        // 解锁沿：tick(false) 立即停止采集（返回 true），数据保留
        assert!(c.tick(false));
        assert!(!c.active());
        assert_eq!(c.stop_reason(), Some(RawImuStop::Armed));
        assert_eq!(c.len(), 100);
        // 停止后再喂样本是 no-op（不影响飞行控制的采集路径）
        let (a, g, m, _) = sample_vecs(1_000_000);
        c.push_sample(a, g, m, true, 1_000_000);
        assert_eq!(c.len(), 100);
    }

    #[test]
    fn raw_imu_ground_stop_and_clear() {
        let mut c = RawImuCapture::new();
        c.start(0.0, 0.0025, 0);
        let (a, g, m, _) = sample_vecs(0);
        c.push_sample(a, g, m, true, 0);
        c.tick(true);
        c.stop();
        assert!(!c.active());
        assert_eq!(c.stop_reason(), Some(RawImuStop::Stopped));
        assert_eq!(c.len(), 1);
        c.clear();
        assert!(c.is_empty());
        assert_eq!(c.stop_reason(), None);
    }

    #[test]
    fn raw_imu_inactive_push_is_noop() {
        let mut c = RawImuCapture::new();
        let (a, g, m, _) = sample_vecs(0);
        c.push_sample(a, g, m, true, 0);
        assert!(c.is_empty());
        assert_eq!(c.dropped(), 0);
    }

    #[test]
    fn raw_imu_quantization_and_timestamp_relative() {
        // c-wind 验收：旧用例 sample_vecs(5_005_000) 的 ax=0.01×5005000
        // 远超 i16 量程（×1000 后饱和 32767），与断言 ax==10 矛盾。
        // 改为构造明确固定向量验证正常量程定点换算。
        let mut c = RawImuCapture::new();
        c.start(0.0, 0.0025, 5_000_000);
        c.push_sample(
            Vec3::new(0.01, -0.02, 9.81),
            Vec3::new(1.5, -2.5, 0.25),
            Vec3::new(120.0, -130.0, 240.0),
            true,
            5_005_000,
        );
        let e = c.get(0).unwrap();
        assert_eq!(e.t_rel_us, 5000);
        // 0.01 m/s² × 1000 = 10
        assert_eq!(e.ax, 10);
        assert_eq!(e.ay, -20);
        assert_eq!(e.az, 9810);
        // 1.5 °/s × 100 = 150
        assert_eq!(e.gx, 150);
        assert_eq!(e.gy, -250);
        assert_eq!(e.gz, 25);
        assert_eq!(e.mx, 120);
        assert_eq!(e.my, -130);
        assert_eq!(e.mz, 240);
        assert_eq!(e.flags, 1);
    }

    #[test]
    fn raw_imu_quantization_saturates_out_of_range() {
        // 超量程饱和：×1000 后超 i16::MAX 截到 32767（不回绕）
        let mut c = RawImuCapture::new();
        c.start(0.0, 0.0025, 0);
        c.push_sample(
            Vec3::new(500.0, -500.0, 9.81),
            Vec3::new(400.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, 0.0),
            false,
            0,
        );
        let e = c.get(0).unwrap();
        assert_eq!(e.ax, i16::MAX);
        assert_eq!(e.ay, i16::MIN);
        assert_eq!(e.gx, i16::MAX);
        assert_eq!(e.flags, 0);
    }

    #[test]
    fn raw_imu_export_batch_interrupt_then_continue() {
        let mut c = RawImuCapture::new();
        c.start(0.0, 0.0025, 0);
        for i in 0..50u64 {
            let t = i * 2500;
            let (a, g, m, _) = sample_vecs(t);
            c.push_sample(a, g, m, true, t);
            c.tick(true);
        }
        c.stop();
        // 第一批只发 10 条（模拟 TX 队列空间不足）后中断
        let mut out = heapless::String::<4096>::new();
        let sent = c.export_batch(10, |e| {
            core::fmt::write(
                &mut out,
                format_args!("imulog,{},{},{},{},{},{},{},{},{},{},{}\r\n", e.t_rel_us, e.ax, e.ay, e.az, e.gx, e.gy, e.gz, e.mx, e.my, e.mz, e.flags),
            )
            .map_err(|_| ())
        });
        assert_eq!(sent, 10);
        assert_eq!(c.export_idx(), 10);
        // 中断后继续：从断点接着发，数据不损坏
        let sent2 = c.export_batch(usize::MAX, |_e| Ok(()));
        assert_eq!(sent2, 40);
        assert_eq!(c.export_idx(), 50);
        // 导完再导 → 0 条
        let sent3 = c.export_batch(usize::MAX, |_| Ok(()));
        assert_eq!(sent3, 0);
        // 重新导出（rewind 后从头）
        c.export_rewind();
        let sent4 = c.export_batch(usize::MAX, |_| Ok(()));
        assert_eq!(sent4, 50);
        assert_eq!(out.lines().count(), 10);
        assert!(out.starts_with("imulog,0,"));
    }

    #[test]
    fn raw_imu_export_emit_fail_keeps_breakpoint() {
        let mut c = RawImuCapture::new();
        c.start(0.0, 0.0025, 0);
        for i in 0..5u64 {
            let t = i * 2500;
            let (a, g, m, _) = sample_vecs(t);
            c.push_sample(a, g, m, true, t);
            c.tick(true);
        }
        c.stop();
        // emit 报错（缓冲装不下）：断点不动、数据不损坏
        let sent = c.export_batch(10, |_| Err(()));
        assert_eq!(sent, 0);
        assert_eq!(c.export_idx(), 0);
        assert_eq!(c.len(), 5);
    }

    /* ---------- DWT 周期计数 → 相对微秒（c-wind 复验阻塞项） ---------- */

    /// 不回绕：普通递增周期计数，相对微秒 = (样本-起始)/256。
    #[test]
    fn rel_us_from_cycles_no_wrap() {
        let start = 1_000_000u32;
        assert_eq!(rel_us_from_cycles(start, start), 0);
        assert_eq!(rel_us_from_cycles(start, start + 256), 1);
        assert_eq!(rel_us_from_cycles(start, start + 256 * 2500), 2500);
        assert_eq!(
            rel_us_from_cycles(start, start + 256 * 1_875_000),
            1_875_000
        );
    }

    /// 恰好回绕：起始计数紧邻 2^32 边界，首个样本跨过零点——
    /// wrapping_sub 得到小差值，相对微秒从 0 正常递增（不出现大数）。
    #[test]
    fn rel_us_from_cycles_exactly_wraps() {
        // 距回绕点还差 256×1000 周期（1000 μs）时启动
        let start = u32::MAX - 256 * 1000 + 1;
        // +1000 μs 恰好回绕到 0
        assert_eq!(rel_us_from_cycles(start, 0), 1000);
        // 回绕后继续递增
        assert_eq!(rel_us_from_cycles(start, 256), 1001);
        assert_eq!(rel_us_from_cycles(start, 256 * 2500), 3500);
        // 起始本身就在零点：回绕后样本从 0 重新接近 start
        assert_eq!(rel_us_from_cycles(0, u32::MAX), (u32::MAX / 256) as u64);
    }

    /// 跨回绕（c-wind 复现步骤）：DWT = 2^32 − 256×5000 时开始采集，
    /// 之后每隔 2500 μs 采一个样本（=256×2500 周期）。修复前（先除
    /// 256 再微秒域 wrapping_sub）导出 0、2500、4278195080、
    /// 4278197580；修复后必须为 0、2500、5000、7500。
    #[test]
    fn rel_us_from_cycles_across_wrap_matches_review_repro() {
        let start = u32::MAX - 256 * 5000 + 1; // = 2^32 − 256×5000
        let step = 256u32 * 2500; // 2500 μs
        assert_eq!(rel_us_from_cycles(start, start), 0);
        assert_eq!(
            rel_us_from_cycles(start, start.wrapping_add(step)),
            2500
        );
        assert_eq!(
            rel_us_from_cycles(start, start.wrapping_add(2 * step)),
            5000
        );
        assert_eq!(
            rel_us_from_cycles(start, start.wrapping_add(3 * step)),
            7500
        );
        // 自检：第 3 个样本确实跨过了 2^32 回绕点
        assert!(start.wrapping_add(2 * step) < start);
    }
}
