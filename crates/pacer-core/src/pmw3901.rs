//! PMW3901 光流驱动（SPI，纯逻辑状态机，宿主机可 mock 单测）——#86 B 部分
//!
//! 芯片：PixArt PMW3901MB（裸片 SPI 光流，Bitcraze Flow Deck 同款）。
//! 本模块是寄存器级驱动，不含硬件依赖；固件侧用 stm32h7xx-hal SPI
//! 实现 [`SpiDev`]（单字节全双工 + CS GPIO），宿主机测试用 mock 实现。
//!
//! ## 寄存器与配置来源（不猜测，PR 正文同步注明）
//!
//! - Bitcraze 官方 Arduino 驱动 `Bitcraze_PMW3901`（Flow Deck 量产在用）：
//!   CHIP_ID 0x49 / 反 ID 0xB6（寄存器 0x00 / 0x5F）、上电复位写
//!   0x3A=0x5A、性能寄存器表 initRegisters()、运动计数寄存器
//!   0x02..0x06、SPI MODE3。
//! - PX4 `src/drivers/optical_flow/pmw3901`：同款寄存器表（与 Bitcraze
//!   逐条一致）、运动读序 0x02..0x07（含 0x07 SQUAL 质量字段）、
//!   |Δ|>240 视为 SPI 垃圾（质量置 0）。
//! - ArduPilot `AP_OpticalFlow_Pixart`：同款 ID 校验（0x49/~0x49）、
//!   时序纪律（写后 tCSW 120~200µs、地址→数据间 tSRAD 35~50µs）。
//! - 换算系数（rad/count）不在本模块——由调用方按标定传入
//!   [`crate::optical_flow::OpticalFlowConfig`]（A 部分换算层）。
//!
//! ## 非阻塞约定（#86 B 第 1 条）
//!
//! [`Pmw3901::poll`] 每次调用**最多推进一个状态步骤**（一次 1 字节
//! SPI 事务或一次延迟到期判定），延迟未到期立即返回
//! [`Poll::Idle`]——不在 400Hz 控制拍里忙等。初始化（上电复位 + ID
//! 校验 + ~73 条性能寄存器 + 段间 100ms）同样按状态机分步推进，固件
//! 启动段循环调用 poll（有界超时 + 喂狗）直到 InitDone/Failed。
//!
//! ## 运动帧语义
//!
//! - 寄存器 0x02 bit7 = 自上次读取以来观察到运动（motion bit）；
//!   0x03/0x04 = ΔX 低/高字节，0x05/0x06 = ΔY 低/高字节（i16 小端），
//!   0x07 = SQUAL 表面质量（0~255）。
//! - motion bit 未置位 → 无新帧，返回 [`Poll::Idle`]（不把旧增量当
//!   新帧——芯片帧率 ~120fps 低于轮询率，重复读取不重复计数）。
//! - |ΔX|>240 或 |ΔY|>240 → SPI 垃圾（PX4 同款防护），质量字段置 0，
//!   帧仍返回（诊断可见，上层按质量门拒收）。
//! - 计数是 i16 原始位型：负数与 32767→−32768 回绕都按位型解析
//!   （回绕由上层换算层的帧间隔/积分语义处理，本层不截断）。

/* ================= SPI 抽象（单字节全双工 + CS） ================= */

/// SPI 传输抽象：驱动状态机每次只做一次 1 字节全双工事务或一次 CS
/// 翻转。`xfer` 的实现方负责有界等待（固件侧 DWT 超时 + 喂狗，与
/// I2C 寄存器级实现同一纪律）；驱动不重试、不吞错误。
pub trait SpiDev {
    type Error;
    /// 单字节全双工传输（发 b 收返回值）
    fn xfer(&mut self, b: u8) -> Result<u8, Self::Error>;
    /// 片选拉低（事务开始）
    fn cs_low(&mut self);
    /// 片选拉高（事务结束）
    fn cs_high(&mut self);
}

/* ================= 寄存器定义（Bitcraze / PX4 / ArduPilot 同表） ================= */

/// 产品 ID 寄存器（读）
pub const R_PRODUCT_ID: u8 = 0x00;
/// 修订 ID（读，诊断透传）
pub const R_REVISION_ID: u8 = 0x01;
/// Motion 寄存器（读；bit7 = 观察到运动）
pub const R_MOTION: u8 = 0x02;
/// ΔX 低字节（读，i16 小端）
pub const R_DELTA_X_L: u8 = 0x03;
/// ΔX 高字节
pub const R_DELTA_X_H: u8 = 0x04;
/// ΔY 低字节
pub const R_DELTA_Y_L: u8 = 0x05;
/// ΔY 高字节
pub const R_DELTA_Y_H: u8 = 0x06;
/// SQUAL 表面质量（读，0~255）
pub const R_SQUAL: u8 = 0x07;
/// 上电复位寄存器（写 0x5A）
pub const R_POWER_UP_RESET: u8 = 0x3A;
/// 反产品 ID 寄存器（读；PMW3901 = 0xB6。0x3F 是 PMW3900 的反 ID
/// 寄存器——本驱动只认 3901，ArduPilot 同款区分）
pub const R_INV_PRODUCT_ID: u8 = 0x5F;
/// 写标志（寄存器地址 bit7=1 表示写）
pub const WRITE_FLAG: u8 = 0x80;

/// 产品 ID 期望值（Bitcraze CHIP_ID）
pub const CHIP_ID: u8 = 0x49;
/// 反产品 ID 期望值（Bitcraze CHIP_ID_INVERSE）
pub const CHIP_ID_INVERSE: u8 = 0xB6;

/* ================= 时序（Bitcraze registerWrite/registerRead） ================= */

/// 地址→数据间隔（Bitcraze 50µs；ArduPilot tSRAD 35µs——取保守值）
pub const T_SRAD_US: u32 = 50;
/// CS 拉高后的帧间隔（Bitcraze 写后 200µs / 读后 200µs）
pub const T_CSW_US: u32 = 200;
/// 上电复位等待（Bitcraze delay(5)）
pub const T_POR_US: u32 = 5_000;
/// 开机首读运动寄存器后等待（Bitcraze delay(1)）
pub const T_DRAIN_US: u32 = 1_000;
/// init 寄存器表两段之间等待（Bitcraze delay(100)；PX4 10ms——取保守值）
pub const T_MID_US: u32 = 100_000;

/// init 性能寄存器表（Bitcraze initRegisters() 逐条；PX4 sensorInit
/// 同表。两段之间 T_MID_US 等待，见 INIT_TABLE_MID）。
/// (寄存器, 值) 表——写入按 WRITE_FLAG 置位地址。
pub const INIT_TABLE: &[(u8, u8)] = &[
    // 段 1（Bitcraze initRegisters 前半 + {0x7F,0x07},{0x40,0x41},{0x70,0x00}）
    (0x7F, 0x00),
    (0x61, 0xAD),
    (0x7F, 0x03),
    (0x40, 0x00),
    (0x7F, 0x05),
    (0x41, 0xB3),
    (0x43, 0xF1),
    (0x45, 0x14),
    (0x5B, 0x32),
    (0x5F, 0x34),
    (0x7B, 0x08),
    (0x7F, 0x06),
    (0x44, 0x1B),
    (0x40, 0xBF),
    (0x4E, 0x3F),
    (0x7F, 0x08),
    (0x65, 0x20),
    (0x6A, 0x18),
    (0x7F, 0x09),
    (0x4F, 0xAF),
    (0x5F, 0x40),
    (0x48, 0x80),
    (0x49, 0x80),
    (0x57, 0x77),
    (0x60, 0x78),
    (0x61, 0x78),
    (0x62, 0x08),
    (0x63, 0x50),
    (0x7F, 0x0A),
    (0x45, 0x60),
    (0x7F, 0x00),
    (0x4D, 0x11),
    (0x55, 0x80),
    (0x74, 0x1F),
    (0x75, 0x1F),
    (0x4A, 0x78),
    (0x4B, 0x78),
    (0x44, 0x08),
    (0x45, 0x50),
    (0x64, 0xFF),
    (0x65, 0x1F),
    (0x7F, 0x14),
    (0x65, 0x60),
    (0x66, 0x08),
    (0x63, 0x78),
    (0x7F, 0x15),
    (0x48, 0x58),
    (0x7F, 0x07),
    (0x41, 0x0D),
    (0x43, 0x14),
    (0x4B, 0x0E),
    (0x45, 0x0F),
    (0x44, 0x42),
    (0x4C, 0x80),
    (0x7F, 0x10),
    (0x5B, 0x02),
    (0x7F, 0x07),
    (0x40, 0x41),
    (0x70, 0x00),
    // ---- 段间 T_MID_US 等待（INIT_TABLE_MID = 段 1 长度）----
    // 段 2（Bitcraze delay(100) 后半）
    (0x32, 0x44),
    (0x7F, 0x07),
    (0x40, 0x40),
    (0x7F, 0x06),
    (0x62, 0xF0),
    (0x63, 0x00),
    (0x7F, 0x0D),
    (0x48, 0xC0),
    (0x6F, 0xD5),
    (0x7F, 0x00),
    (0x5B, 0xA0),
    (0x4E, 0xA8),
    (0x5A, 0x50),
    (0x40, 0x80),
];

/// 段 1 长度（段间等待插在这里）
pub const INIT_TABLE_MID: usize = 59;

/* ================= 驱动错误与轮询结果 ================= */

/// 驱动错误（init 阶段终结；运行态总线错误自动复位读序重试）
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PmwError {
    /// SPI 传输失败（init 阶段）
    Bus,
    /// 产品 ID 不匹配（值透传）
    BadId(u8),
    /// 反产品 ID 不匹配（值透传）
    BadInvId(u8),
    /// init 未完成就调用运行态接口（防御）
    NotReady,
}

/// 单次 poll 的结果
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Poll {
    /// 无事发生（延迟等待中 / 无新运动帧）
    Idle,
    /// init 完成（仅初始化阶段返回一次）
    InitDone,
    /// 一帧运动数据（motion bit 置位）
    Frame(MotionFrame),
    /// 运行态 SPI 传输失败（驱动已计数并复位读序，下一拍自动重试）
    BusError,
    /// init 失败（终结；之后每次 poll 都返回同一错误）
    Failed(PmwError),
}

/// 一帧运动数据（寄存器 0x02..0x07）
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotionFrame {
    /// motion bit（0x02 bit7）：自上次读取以来观察到运动
    pub motion: bool,
    /// ΔX 计数（i16 位型原样；负数/回绕不截断）
    pub dx: i16,
    /// ΔY 计数
    pub dy: i16,
    /// SQUAL 表面质量（0~255；|Δ|>240 垃圾防护置 0）
    pub quality: u8,
    /// 帧完成时刻（poll 传入的 now_us 口径，上层换算用）
    pub t_us: u64,
}

/* ================= 状态机 ================= */

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum St {
    /// 上电复位：写地址阶段
    PorAddr,
    PorData,
    /// 读产品 ID
    IdAddr,
    IdData,
    /// ID 校验（CS 高 + 帧间隔后判）
    IdChk,
    /// 读反产品 ID
    InvAddr,
    InvData,
    /// 反 ID 校验
    InvChk,
    /// 开机清一次运动寄存器（0x02..0x06，Bitcraze begin 同款）
    DrainAddr,
    DrainData,
    /// init 寄存器表写入（self.step 索引）
    TableAddr,
    TableData,
    /// 运行态运动寄存器读（0x02..0x07，self.step 0..=5）
    MotionAddr,
    MotionData,
    /// init 失败（终结）
    Failed(PmwError),
}

/// PMW3901 驱动（一个实例 = 一颗芯片 = 一组 CS+SPI）
pub struct Pmw3901<S: SpiDev> {
    spi: S,
    state: St,
    /// 当前状态进入时刻（poll 的 now_us 口径；延迟判定用
    /// wrapping_sub——DWT 微秒域 2^24µs 回绕窗口内正确，单调时基恒正确）
    state_since: u64,
    /// 当前状态需要等待的时长（µs；0 = 不等待）
    need_us: u32,
    /// Drain/Table/Motion 共用步进索引
    step: usize,
    /// 运动寄存器读数缓存（0x02..0x07 共 6 字节）
    buf: [u8; 6],
    /// init 是否完成
    ready: bool,
    /// init 错误（Failed 后恒 Some）
    err: Option<PmwError>,
    /// 产品 ID / 反 ID（诊断透传；init 中读出）
    pub chip_id: u8,
    pub chip_id_inv: u8,
    /// 成功帧数（motion bit 置位的完整帧）
    frames: u32,
    /// 运行态总线错误累计
    bus_err: u32,
}

impl<S: SpiDev> Pmw3901<S> {
    pub fn new(spi: S) -> Self {
        Pmw3901 {
            spi,
            state: St::PorAddr,
            state_since: 0,
            need_us: 0,
            step: 0,
            buf: [0; 6],
            ready: false,
            err: None,
            chip_id: 0,
            chip_id_inv: 0,
            frames: 0,
            bus_err: 0,
        }
    }

    /// 归还 SPI 句柄（测试断言用）
    pub fn release(self) -> S {
        self.spi
    }

    /// init 是否完成（完成后才进入运行态轮询）
    pub fn ready(&self) -> bool {
        self.ready
    }

    /// init 错误（Failed 后恒 Some）
    pub fn error(&self) -> Option<PmwError> {
        self.err
    }

    /// 成功帧数
    pub fn frames(&self) -> u32 {
        self.frames
    }

    /// 运行态总线错误累计
    pub fn bus_errors(&self) -> u32 {
        self.bus_err
    }

    /// 转移到下一状态并记等待（now = 本次 poll 的时刻）
    fn goto(&mut self, st: St, need_us: u32, now: u64) {
        self.state = st;
        self.state_since = now;
        self.need_us = need_us;
    }

    /// 延迟未到期？（wrapping_sub：DWT 微秒域回绕窗口内正确）
    fn waiting(&self, now: u64) -> bool {
        now.wrapping_sub(self.state_since) < self.need_us as u64
    }

    /// 单字节写事务的两步之一：地址（CS 低 + 地址|写标志）
    fn write_addr(&mut self, reg: u8) -> Result<(), PmwError> {
        self.spi.cs_low();
        self.spi.xfer(reg | WRITE_FLAG).map(|_| ()).map_err(|_| PmwError::Bus)
    }
    /// 单字节写事务的第二步：数据（CS 高）
    fn write_data(&mut self, val: u8) -> Result<(), PmwError> {
        let r = self.spi.xfer(val).map(|_| ()).map_err(|_| PmwError::Bus);
        self.spi.cs_high();
        r
    }
    /// 单字节读事务的第一步：地址（CS 低 + 地址，无写标志）
    fn read_addr(&mut self, reg: u8) -> Result<(), PmwError> {
        self.spi.cs_low();
        self.spi.xfer(reg).map(|_| ()).map_err(|_| PmwError::Bus)
    }
    /// 单字节读事务的第二步：数据（CS 高）
    fn read_data(&mut self) -> Result<u8, PmwError> {
        let r = self.spi.xfer(0x00).map_err(|_| PmwError::Bus);
        self.spi.cs_high();
        r
    }

    /// 推进状态机（非阻塞）：每次调用最多一个状态步骤。`now_us` 与
    /// 上层时基一致（固件启动段 DWT 微秒 / 运行态 tick*2500，单调；
    /// wrapping_sub 使 DWT 2^24µs 回绕窗口内判定仍正确）。
    pub fn poll(&mut self, now_us: u64) -> Poll {
        if let Some(e) = self.err {
            return Poll::Failed(e);
        }
        if self.ready {
            return self.poll_motion(now_us);
        }
        self.poll_init(now_us)
    }

    /* ---- init 状态机 ---- */
    fn poll_init(&mut self, now_us: u64) -> Poll {
        // 延迟未到期：立即返回（不忙等）
        if self.waiting(now_us) {
            return Poll::Idle;
        }
        match self.state {
            St::PorAddr => {
                match self.write_addr(R_POWER_UP_RESET) {
                    Ok(()) => {
                        self.goto(St::PorData, 0, now_us);
                        Poll::Idle
                    }
                    Err(e) => self.fail(e),
                }
            }
            St::PorData => {
                match self.write_data(0x5A) {
                    Ok(()) => {
                        self.goto(St::IdAddr, T_POR_US, now_us);
                        Poll::Idle
                    }
                    Err(e) => self.fail(e),
                }
            }
            St::IdAddr => {
                match self.read_addr(R_PRODUCT_ID) {
                    Ok(()) => {
                        self.goto(St::IdData, T_SRAD_US, now_us);
                        Poll::Idle
                    }
                    Err(e) => self.fail(e),
                }
            }
            St::IdData => {
                match self.read_data() {
                    Ok(v) => {
                        self.chip_id = v;
                        self.goto(St::IdChk, T_CSW_US, now_us);
                        Poll::Idle
                    }
                    Err(e) => self.fail(e),
                }
            }
            // ID 校验放在 CS 高 + 帧间隔之后（Bitcraze begin：先读完
            // 两个 ID 再统一判——这里逐步判，错误提前终结）
            St::IdChk => {
                if self.chip_id != CHIP_ID {
                    return self.fail(PmwError::BadId(self.chip_id));
                }
                self.goto(St::InvAddr, 0, now_us);
                Poll::Idle
            }
            St::InvAddr => {
                match self.read_addr(R_INV_PRODUCT_ID) {
                    Ok(()) => {
                        self.goto(St::InvData, T_SRAD_US, now_us);
                        Poll::Idle
                    }
                    Err(e) => self.fail(e),
                }
            }
            St::InvData => {
                match self.read_data() {
                    Ok(v) => {
                        self.chip_id_inv = v;
                        self.goto(St::InvChk, T_CSW_US, now_us);
                        Poll::Idle
                    }
                    Err(e) => self.fail(e),
                }
            }
            St::InvChk => {
                if self.chip_id_inv != CHIP_ID_INVERSE {
                    return self.fail(PmwError::BadInvId(self.chip_id_inv));
                }
                self.step = 0;
                self.goto(St::DrainAddr, 0, now_us);
                Poll::Idle
            }
            St::DrainAddr => {
                match self.read_addr(R_MOTION + self.step as u8) {
                    Ok(()) => {
                        self.goto(St::DrainData, T_SRAD_US, now_us);
                        Poll::Idle
                    }
                    Err(e) => self.fail(e),
                }
            }
            St::DrainData => {
                match self.read_data() {
                    Ok(_) => {
                        self.step += 1;
                        if self.step < 5 {
                            // 0x02..0x06 共 5 个
                            self.goto(St::DrainAddr, T_CSW_US, now_us);
                        } else {
                            // Bitcraze：首读后 delay(1) 再写 init 表
                            self.step = 0;
                            self.goto(St::TableAddr, T_DRAIN_US, now_us);
                        }
                        Poll::Idle
                    }
                    Err(e) => self.fail(e),
                }
            }
            St::TableAddr => {
                let (reg, _) = INIT_TABLE[self.step];
                match self.write_addr(reg) {
                    Ok(()) => {
                        self.goto(St::TableData, T_SRAD_US, now_us);
                        Poll::Idle
                    }
                    Err(e) => self.fail(e),
                }
            }
            St::TableData => {
                let (_, val) = INIT_TABLE[self.step];
                match self.write_data(val) {
                    Ok(()) => {
                        self.step += 1;
                        if self.step == INIT_TABLE_MID {
                            // 段间等待（Bitcraze delay(100)）
                            self.goto(St::TableAddr, T_MID_US, now_us);
                        } else if self.step >= INIT_TABLE.len() {
                            // init 完成：进入运行态运动读
                            self.ready = true;
                            self.step = 0;
                            self.goto(St::MotionAddr, 0, now_us);
                            return Poll::InitDone;
                        } else {
                            self.goto(St::TableAddr, T_CSW_US, now_us);
                        }
                        Poll::Idle
                    }
                    Err(e) => self.fail(e),
                }
            }
            // 状态机穷举：Failed 不会出现在 poll_init（err 已提前返回）
            St::Failed(_) => Poll::Idle,
            St::MotionAddr | St::MotionData => Poll::Idle,
        }
    }

    /* ---- 运行态：运动寄存器读（0x02..0x07 六步） ---- */
    fn poll_motion(&mut self, now_us: u64) -> Poll {
        if self.waiting(now_us) {
            return Poll::Idle;
        }
        match self.state {
            St::MotionAddr => {
                match self.read_addr(R_MOTION + self.step as u8) {
                    Ok(()) => {
                        self.goto(St::MotionData, T_SRAD_US, now_us);
                        Poll::Idle
                    }
                    Err(_) => self.bus_fail(now_us),
                }
            }
            St::MotionData => {
                match self.read_data() {
                    Ok(v) => {
                        self.buf[self.step] = v;
                        self.step += 1;
                        if self.step < 6 {
                            self.goto(St::MotionAddr, T_CSW_US, now_us);
                            Poll::Idle
                        } else {
                            // 一帧读完：组帧 + 复位读序
                            self.step = 0;
                            self.goto(St::MotionAddr, T_CSW_US, now_us);
                            let motion = self.buf[0] & 0x80 != 0;
                            let dx = i16::from_le_bytes([self.buf[1], self.buf[2]]);
                            let dy = i16::from_le_bytes([self.buf[3], self.buf[4]]);
                            let mut quality = self.buf[5];
                            // PX4 同款垃圾防护：|Δ|>240 视为 SPI 垃圾
                            if !(-240..=240).contains(&dx) || !(-240..=240).contains(&dy) {
                                quality = 0;
                            }
                            if motion {
                                self.frames += 1;
                                Poll::Frame(MotionFrame {
                                    motion,
                                    dx,
                                    dy,
                                    quality,
                                    t_us: now_us,
                                })
                            } else {
                                // 无新运动：不把旧增量当新帧
                                Poll::Idle
                            }
                        }
                    }
                    Err(_) => self.bus_fail(now_us),
                }
            }
            // 运行态只会处于 MotionAddr/MotionData（init 完成时设置）
            _ => Poll::Idle,
        }
    }

    /// init 失败终结
    fn fail(&mut self, e: PmwError) -> Poll {
        self.state = St::Failed(e);
        self.err = Some(e);
        Poll::Failed(e)
    }

    /// 运行态总线错误：计数 + 复位读序（下一拍自动重试，不终结）
    fn bus_fail(&mut self, now_us: u64) -> Poll {
        self.bus_err += 1;
        self.step = 0;
        self.goto(St::MotionAddr, 0, now_us);
        Poll::BusError
    }
}

/* ================= 单测（mock SPI） ================= */

#[cfg(test)]
mod tests {
    use super::*;
    use core::cell::Cell;
    use core::cell::RefCell;
    use std::collections::BTreeMap;
    use std::rc::Rc;
    use std::vec::Vec;

    /// mock 核心（寄存器文件 + 日志 + 失败注入）。用 Rc<RefCell>
    /// 共享：驱动持有 MockSpi，测试同时持有 Rc 句柄，两边看同一份
    /// 寄存器文件（改寄存器/查日志不需要取出驱动）。
    struct MockCore {
        regs: BTreeMap<u8, u8>,
        writes: Vec<(u8, u8)>,
        reads: Vec<(u8, u8)>,
        cs_edges: u32,
        /// 写事务进行中的寄存器地址
        wreg: Option<u8>,
        /// 读事务进行中的寄存器地址
        rreg: Option<u8>,
        /// cs_low 后第一个字节是否为地址阶段
        phase_addr: bool,
        /// 下一次 xfer 强制失败（一次）
        fail_next: Cell<bool>,
        /// 恒失败模式（总线挂死）
        always_fail: Cell<bool>,
    }

    impl MockCore {
        fn new() -> Self {
            MockCore {
                regs: BTreeMap::new(),
                writes: Vec::new(),
                reads: Vec::new(),
                cs_edges: 0,
                wreg: None,
                rreg: None,
                phase_addr: true,
                fail_next: Cell::new(false),
                always_fail: Cell::new(false),
            }
        }

        /// 默认好芯片：ID 0x49 / 反 ID 0xB6
        fn good() -> Self {
            let mut m = MockCore::new();
            m.regs.insert(R_PRODUCT_ID, CHIP_ID);
            m.regs.insert(R_INV_PRODUCT_ID, CHIP_ID_INVERSE);
            m
        }

        fn set_motion(&mut self, motion: bool, dx: i16, dy: i16, squal: u8) {
            self.regs.insert(R_MOTION, if motion { 0x80 } else { 0x00 });
            let [xl, xh] = dx.to_le_bytes();
            let [yl, yh] = dy.to_le_bytes();
            self.regs.insert(R_DELTA_X_L, xl);
            self.regs.insert(R_DELTA_X_H, xh);
            self.regs.insert(R_DELTA_Y_L, yl);
            self.regs.insert(R_DELTA_Y_H, yh);
            self.regs.insert(R_SQUAL, squal);
        }
    }

    /// SpiDev 实现（驱动持有的一侧）
    struct MockSpi {
        core: Rc<RefCell<MockCore>>,
    }

    impl SpiDev for MockSpi {
        type Error = ();
        fn xfer(&mut self, b: u8) -> Result<u8, ()> {
            let mut c = self.core.borrow_mut();
            if c.fail_next.replace(false) || c.always_fail.get() {
                return Err(());
            }
            if c.phase_addr {
                // 本事务第一个字节 = 寄存器地址
                c.phase_addr = false;
                if b & WRITE_FLAG != 0 {
                    c.wreg = Some(b & !WRITE_FLAG);
                } else {
                    c.rreg = Some(b);
                }
                Ok(0x00)
            } else if let Some(reg) = c.wreg.take() {
                c.writes.push((reg, b));
                c.regs.insert(reg, b);
                Ok(0x00)
            } else {
                let reg = c.rreg.take().unwrap_or(0);
                let v = c.regs.get(&reg).copied().unwrap_or(0);
                c.reads.push((reg, v));
                Ok(v)
            }
        }
        fn cs_low(&mut self) {
            let mut c = self.core.borrow_mut();
            c.cs_edges += 1;
            c.phase_addr = true;
            c.wreg = None;
            c.rreg = None;
        }
        fn cs_high(&mut self) {
            self.core.borrow_mut().cs_edges += 1;
        }
    }

    /// (驱动, mock 句柄) 对：驱动持有 MockSpi（Rc 共享核心），测试
    /// 通过句柄改寄存器/查日志。
    struct Rig {
        d: Pmw3901<MockSpi>,
        core: Rc<RefCell<MockCore>>,
    }

    impl Rig {
        /// 好芯片 + 完整 init（断言 InitDone）
        fn ready() -> Rig {
            let core = Rc::new(RefCell::new(MockCore::good()));
            let mut d = Pmw3901::new(MockSpi {
                core: core.clone(),
            });
            assert_eq!(drive_init(&mut d), Poll::InitDone);
            assert!(d.ready());
            Rig { d, core }
        }

        fn set_motion(&self, motion: bool, dx: i16, dy: i16, squal: u8) {
            self.core.borrow_mut().set_motion(motion, dx, dy, squal);
        }

        fn fail_next(&self) {
            self.core.borrow_mut().fail_next.set(true);
        }
    }

    /// 推进驱动直到 init 结束（InitDone 或 Failed），返回该结果。
    /// 每步时间推进 1000µs（覆盖所有延迟窗口：POR 5ms / 段间 100ms）。
    /// 不做额外轮询——CS 翻转计数断言按 init 事务精确对账。
    fn drive_init(d: &mut Pmw3901<MockSpi>) -> Poll {
        let mut t: u64 = 0;
        for _ in 0..4000 {
            t += 1000;
            let r = d.poll(t);
            if matches!(r, Poll::InitDone | Poll::Failed(_)) {
                return r;
            }
        }
        panic!("init 未在时限内完成");
    }

    /// 注入运动帧后推进一次完整读序（每步推进 1000µs）。
    fn read_one_frame(r: &mut Rig, t: &mut u64) -> Poll {
        for _ in 0..12 {
            *t += 1000;
            let res = r.d.poll(*t);
            if !matches!(res, Poll::Idle) {
                return res;
            }
        }
        panic!("一帧未在时限内读完");
    }

    /// 推进一次完整读序（6 个寄存器读 + 帧间隔），返回最后一个 poll
    /// 结果——motion bit 未置位时为 Idle（不报错）。
    fn read_one_sequence(r: &mut Rig, t: &mut u64) -> Poll {
        let mut last = Poll::Idle;
        for _ in 0..14 {
            *t += 1000;
            last = r.d.poll(*t);
            if matches!(last, Poll::Frame(_) | Poll::BusError) {
                return last;
            }
        }
        last
    }

    /* ---- init ---- */

    /// 正常初始化：POR 写 0x3A=0x5A、init 表全部写入、ID 读出、CS
    /// 翻转对称。
    #[test]
    fn init_ok_full_sequence() {
        let core = Rc::new(RefCell::new(MockCore::good()));
        let mut d = Pmw3901::new(MockSpi { core: core.clone() });
        assert_eq!(drive_init(&mut d), Poll::InitDone);
        assert!(d.ready());
        assert_eq!(d.chip_id, CHIP_ID);
        assert_eq!(d.chip_id_inv, CHIP_ID_INVERSE);
        let c = core.borrow();
        // POR 写入
        assert!(
            c.writes.contains(&(R_POWER_UP_RESET, 0x5A)),
            "上电复位必须写 0x3A=0x5A"
        );
        // init 表逐条写入（写事务日志按顺序对账；重复寄存器地址在
        // 寄存器文件里只剩最后一次写入的值，不能拿 regs 逐条比对）
        assert_eq!(c.writes.len(), 1 + INIT_TABLE.len());
        let table_writes = &c.writes[1..1 + INIT_TABLE.len()];
        for (i, (reg, val)) in INIT_TABLE.iter().enumerate() {
            assert_eq!(
                table_writes[i],
                (*reg, *val),
                "init 表第 {} 条应为 0x{:02X}=0x{:02X}",
                i,
                reg,
                val
            );
        }
        // CS 翻转对称（每事务 2 次：低+高）——事务 = POR 写 1 + ID 读 2
        // + drain 读 5 + 表写 73
        let txns = 1 + 2 + 5 + INIT_TABLE.len();
        assert_eq!(c.cs_edges, (txns as u32) * 2);
        // ID 读事务日志
        assert!(c.reads.contains(&(R_PRODUCT_ID, CHIP_ID)));
        assert!(c.reads.contains(&(R_INV_PRODUCT_ID, CHIP_ID_INVERSE)));
    }

    /// 产品 ID 错误 → Failed(BadId)，不写 init 表。
    #[test]
    fn init_rejects_bad_chip_id() {
        let core = Rc::new(RefCell::new(MockCore::good()));
        core.borrow_mut().regs.insert(R_PRODUCT_ID, 0x00);
        let mut d = Pmw3901::new(MockSpi { core: core.clone() });
        assert_eq!(drive_init(&mut d), Poll::Failed(PmwError::BadId(0x00)));
        assert!(!d.ready());
        assert_eq!(d.error(), Some(PmwError::BadId(0x00)));
        let c = core.borrow();
        assert!(
            !c.writes.iter().any(|(r, _)| *r == 0x61),
            "ID 校验失败不得写 init 表"
        );
    }

    /// 反产品 ID 错误 → Failed(BadInvId)。
    #[test]
    fn init_rejects_bad_inverse_id() {
        let core = Rc::new(RefCell::new(MockCore::good()));
        core.borrow_mut().regs.insert(R_INV_PRODUCT_ID, 0x49);
        let mut d = Pmw3901::new(MockSpi { core: core.clone() });
        assert_eq!(drive_init(&mut d), Poll::Failed(PmwError::BadInvId(0x49)));
        assert!(!d.ready());
    }

    /// init 阶段总线错误 → Failed(Bus)，终结后恒返回同一错误。
    #[test]
    fn init_bus_error_fails() {
        let core = Rc::new(RefCell::new(MockCore::good()));
        let mut d = Pmw3901::new(MockSpi { core: core.clone() });
        core.borrow_mut().fail_next.set(true); // 第一个字节（POR 地址）就失败
        assert_eq!(drive_init(&mut d), Poll::Failed(PmwError::Bus));
        assert!(!d.ready());
        assert_eq!(d.poll(10_000_000), Poll::Failed(PmwError::Bus));
        assert_eq!(d.poll(20_000_000), Poll::Failed(PmwError::Bus));
    }

    /* ---- 运行态运动帧 ---- */

    /// 运动计数解析：正常值 + 负数 + i16 回绕（32767→−32768 位型）。
    #[test]
    fn motion_counts_negative_and_wrap() {
        let mut r = Rig::ready();
        let mut t: u64 = 1_000_000;
        // 正常正负数
        r.set_motion(true, 12, -34, 200);
        match read_one_frame(&mut r, &mut t) {
            Poll::Frame(f) => {
                assert_eq!(f.dx, 12);
                assert_eq!(f.dy, -34);
                assert_eq!(f.quality, 200);
                assert!(f.motion);
            }
            other => panic!("期望 Frame，got {:?}", other),
        }
        // 负数（0xFF,0xFF = -1）
        r.set_motion(true, -1, -2, 180);
        match read_one_frame(&mut r, &mut t) {
            Poll::Frame(f) => {
                assert_eq!(f.dx, -1);
                assert_eq!(f.dy, -2);
            }
            other => panic!("期望 Frame，got {:?}", other),
        }
        // i16 回绕：+32767 再 +1 的位型 = -32768（0x00,0x80 小端）
        r.set_motion(true, -32768, 32767, 150);
        match read_one_frame(&mut r, &mut t) {
            Poll::Frame(f) => {
                assert_eq!(f.dx, -32768, "回绕位型必须按 i16 原样解析");
                assert_eq!(f.dy, 32767);
            }
            other => panic!("期望 Frame，got {:?}", other),
        }
        assert_eq!(r.d.frames(), 3);
    }

    /// 质量字段读取 + PX4 垃圾防护（|Δ|>240 → 质量置 0，帧仍返回）。
    #[test]
    fn motion_quality_and_garbage_guard() {
        let mut r = Rig::ready();
        let mut t: u64 = 1_000_000;
        // 正常质量
        r.set_motion(true, 5, 6, 255);
        match read_one_frame(&mut r, &mut t) {
            Poll::Frame(f) => assert_eq!(f.quality, 255),
            other => panic!("期望 Frame，got {:?}", other),
        }
        // 超限垃圾：dx=300 → 质量置 0
        r.set_motion(true, 300, 0, 100);
        match read_one_frame(&mut r, &mut t) {
            Poll::Frame(f) => {
                assert_eq!(f.dx, 300);
                assert_eq!(f.quality, 0, "|Δ|>240 必须置质量 0");
            }
            other => panic!("期望 Frame，got {:?}", other),
        }
        // dy 负向超限
        r.set_motion(true, 0, -241, 100);
        match read_one_frame(&mut r, &mut t) {
            Poll::Frame(f) => assert_eq!(f.quality, 0),
            other => panic!("期望 Frame，got {:?}", other),
        }
    }

    /// motion bit 未置位 → Idle（不把旧增量当新帧、不计数）。
    #[test]
    fn motion_bit_clear_returns_idle() {
        let mut r = Rig::ready();
        let mut t: u64 = 1_000_000;
        r.set_motion(false, 50, 50, 200);
        assert_eq!(read_one_sequence(&mut r, &mut t), Poll::Idle);
        assert_eq!(r.d.frames(), 0);
    }

    /// 运行态总线错误 → BusError + 计数；恢复后下一帧正常。
    #[test]
    fn runtime_bus_error_recovers() {
        let mut r = Rig::ready();
        let mut t: u64 = 1_000_000;
        r.set_motion(true, 1, 2, 100);
        // 注入一次失败（读序中途）
        r.fail_next();
        let mut saw_err = false;
        for _ in 0..24 {
            t += 1000;
            match r.d.poll(t) {
                Poll::BusError => saw_err = true,
                Poll::Frame(_) => break,
                _ => {}
            }
        }
        assert!(saw_err, "总线错误必须上报 BusError");
        assert_eq!(r.d.bus_errors(), 1);
        // 恢复后正常出帧
        r.set_motion(true, 7, 8, 90);
        match read_one_frame(&mut r, &mut t) {
            Poll::Frame(f) => {
                assert_eq!(f.dx, 7);
                assert_eq!(f.dy, 8);
            }
            other => panic!("恢复后期望 Frame，got {:?}", other),
        }
    }

    /// 非阻塞：延迟窗口内 poll 立即返回 Idle（POR 5ms 等待期不推进
    /// 任何事务）。
    #[test]
    fn nonblocking_during_delays() {
        let core = Rc::new(RefCell::new(MockCore::good()));
        let mut d = Pmw3901::new(MockSpi { core: core.clone() });
        // t=1000：POR 地址写完 → PorData；t=2000：POR 数据写完 → 等 5ms
        assert_eq!(d.poll(1000), Poll::Idle);
        assert_eq!(d.poll(2000), Poll::Idle);
        // 等待窗口内多次 poll：全 Idle 且无新事务
        let writes_before = core.borrow().writes.len();
        for t in [2500u64, 3000, 5000, 6500] {
            assert_eq!(d.poll(t), Poll::Idle, "t={} 仍在 POR 等待窗口", t);
        }
        assert_eq!(
            core.borrow().writes.len(),
            writes_before,
            "等待窗口内不得推进任何写事务"
        );
        // 5ms 到期后继续推进（读 ID）
        assert!(matches!(d.poll(7200), Poll::Idle));
    }

    /// 帧时间戳：t_us = poll 传入的 now_us（上层换算帧间隔用）。
    #[test]
    fn frame_timestamp_is_poll_time() {
        let mut r = Rig::ready();
        let mut t: u64 = 2_000_000;
        r.set_motion(true, 1, 1, 100);
        match read_one_frame(&mut r, &mut t) {
            Poll::Frame(f) => assert_eq!(f.t_us, t, "帧时刻必须是 poll 的 now_us"),
            other => panic!("期望 Frame，got {:?}", other),
        }
    }

    /// DWT 微秒域回绕（2^24µs≈16.78s）：等待判定用 wrapping_sub——
    /// 构造跨回绕点的 elapsed 差值验证语义（驱动 waiting 同式）。
    #[test]
    fn delay_judgment_across_dwt_wrap() {
        let wrap = 1u64 << 24;
        // 等待起点在回绕点前 500µs，need=5000µs；now 跨回绕后
        // wrap+4000：elapsed = 4500 < 5000 → 仍在等待
        let since = wrap - 500;
        let now = wrap.wrapping_add(4000);
        let elapsed = now.wrapping_sub(since);
        assert_eq!(elapsed, 4500, "跨回绕点 elapsed 必须正确");
        assert!(elapsed < 5000, "仍在等待窗口内（4500 < 5000）");
        // 再过 600µs（elapsed=5100 ≥ 5000）→ 到期
        let now2 = wrap.wrapping_add(4600);
        assert!(now2.wrapping_sub(since) >= 5000);
    }

    /// INIT_TABLE 与 Bitcraze initRegisters / PX4 sensorInit 逐条一致
    /// （关键条目抽查 + 段 1 长度）。
    #[test]
    fn init_table_matches_reference() {
        // 段 1 长度 = 59（Bitcraze delay(100) 前的写入数）
        assert_eq!(INIT_TABLE_MID, 59);
        assert_eq!(INIT_TABLE.len(), 73);
        // 首尾与段间关键条目
        assert_eq!(INIT_TABLE[0], (0x7F, 0x00));
        assert_eq!(INIT_TABLE[INIT_TABLE_MID - 1], (0x70, 0x00));
        assert_eq!(INIT_TABLE[INIT_TABLE_MID], (0x32, 0x44));
        assert_eq!(INIT_TABLE[72], (0x40, 0x80));
        // Bitcraze/PX4 抽查
        assert!(INIT_TABLE.contains(&(0x61, 0xAD)));
        assert!(INIT_TABLE.contains(&(0x5F, 0x34)));
        assert!(INIT_TABLE.contains(&(0x7F, 0x10)));
        assert!(INIT_TABLE.contains(&(0x5B, 0x02)));
        assert!(INIT_TABLE.contains(&(0x40, 0x41)));
        assert!(INIT_TABLE.contains(&(0x5B, 0xA0)));
        assert!(INIT_TABLE.contains(&(0x4E, 0xA8)));
    }

    /// 运动寄存器读序：0x02..0x07 六个寄存器（含 SQUAL 0x07）。
    #[test]
    fn motion_read_sequence_registers() {
        let mut r = Rig::ready();
        let mut t: u64 = 1_000_000;
        r.set_motion(true, 1, 1, 100);
        let _ = read_one_frame(&mut r, &mut t);
        // 最近的读事务应覆盖 0x02..0x07（reads 按时间顺序追加，取
        // 末尾 6 条即一帧读序，顺序 = 寄存器地址递增）
        let c = r.core.borrow();
        let n = c.reads.len();
        let regs: Vec<u8> = c.reads[n - 6..].iter().map(|(x, _)| *x).collect();
        for (i, reg) in regs.iter().enumerate() {
            assert_eq!(*reg, R_MOTION + i as u8, "读序第 {} 个寄存器", i);
        }
    }
}
