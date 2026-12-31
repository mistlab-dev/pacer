//! VL53L1X ToF 测距驱动（I2C，纯逻辑，宿主机可 mock 单测）
//!
//! #77 选型定案：定高用 VL53L1X（Crazyflie 量产同款，室内 4cm–4m）。
//! 本模块是芯片寄存器级驱动，不含硬件依赖；固件侧用 stm32h7xx-hal
//! 实现 [`I2cDev16`]（16 位寄存器地址，与 ICM20948 的 8 位 [`crate::icm20948::I2cDev`]
//! 不同——VL53L1X 寄存器空间 16 位），宿主机测试用 mock 实现。
//!
//! 参考实现：Pololu vl53l1x-arduino（ST ULD 精简版）+ UM2555。
//! 时序纪律（#77 结论）：
//! - 距离模式 Medium（Crazyflie 同款，4m 量程内精度/抗环境光平衡）
//! - timing budget 25ms → inter-measurement 25ms ≈ 40Hz，控制拍 400Hz
//!   下每 10 拍一帧，帧间高度估计按既有 TOF_TIMEOUT_S 超时口径降级
//! - RANGESTATUS + signal rate 全透传给上层（TofBoundary 只收 mm，
//!   诊断走 CLI，不吞状态）
//!
//! 非阻塞约定：[`Vl53l1x::data_ready()`] 每控制拍轮询一次，就绪才
//! [`Vl53l1x::read_frame()`]——不在 400Hz 控制拍里忙等。
//!
//! XSHUT/地址：单颗默认 0x29；多颗同总线时由固件在 init 前用 XSHUT
//! 分时复位并调 [`Vl53l1x::set_i2c_address`] 改址（本模块只提供
//! 寄存器操作，XSHUT GPIO 时序在固件侧）。

/* ================= I2C 抽象（16 位寄存器地址） ================= *//// VL53L1X 寄存器地址 16 位（与 ICM20948 的 8 位 I2cDev 不同）。
/// 固件侧 stm32h7xx-hal 0.2 实现：写 = [reg_hi, reg_lo, data...]，
/// 读 = 先写 [reg_hi, reg_lo] 再 repeated-start 读 len 字节。
pub trait I2cDev16 {
    type Error;
    /// 写寄存器组: 从 reg（16 位地址）起连续写 data
    fn write_regs(&mut self, reg: u16, data: &[u8]) -> Result<(), Self::Error>;
    /// 读寄存器组: 从 reg（16 位地址）起连续 len 字节
    fn read_regs(&mut self, reg: u16, buf: &mut [u8]) -> Result<(), Self::Error>;
}

/// 微秒级延时（软复位/等 boot 用；固件实现走硬件定时器）
pub trait DelayUs {
    fn delay_us(&mut self, us: u32);
}

/* ================= 寄存器定义（UM2555 / ST ULD） ================= */

// 系统 / 引导
pub const R_SOFT_RESET: u16 = 0x0000;
/// 0x0001..0x0005 保留
pub const R_OSC_MEASURED__FAST_OSC__FREQUENCY: u16 = 0x0006;
pub const R_VHV_CONFIG__TIMEOUT_MACROP_LOOP_BOUND: u16 = 0x0008;
pub const R_VHV_CONFIG__INIT: u16 = 0x000B;
/// 0x000E = RANGE_CONFIG__MACROP_HD (HI/LO)
pub const R_RANGE_CONFIG__MACROP_HD: u16 = 0x000E;
pub const R_RANGE_CONFIG__MACROP_HI: u16 = 0x000F;
pub const R_ALGO__PART_TO_PART_RANGE_OFFSET_MM: u16 = 0x001E;
pub const R_MM_CONFIG__OUTER_OFFSET_MM: u16 = 0x0022;
pub const R_DSS_CONFIG__TARGET_TOTAL_RATE_MCPS: u16 = 0x0024;
pub const R_ALGO__PART_TO_PART_RANGE_OFFSET_MM_HI: u16 = 0x001E;
pub const R_PAD_I2C_HV__EXTSUP_CONFIG: u16 = 0x002E;
pub const R_GPIO__TIO_HV_STATUS: u16 = 0x0031;
pub const R_SIGMA_ESTIMATOR__EFFECTIVE_PULSE_WIDTH_NS: u16 = 0x0036;
pub const R_SIGMA_ESTIMATOR__EFFECTIVE_AMBIENT_WIDTH_NS: u16 = 0x0037;
pub const R_ALGO__CROSSTALK_COMPENSATION_VALID_HEIGHT_MM: u16 = 0x0039;
pub const R_ALGO__RANGE_IGNORE_VALID_HEIGHT_MM: u16 = 0x003E;
pub const R_ALGO__RANGE_MIN_CLIP: u16 = 0x003F;
pub const R_ALGO__CONSISTENCY_CHECK__TOLERANCE: u16 = 0x0040;
pub const R_CAL_CONFIG__VCSEL_START: u16 = 0x0047;
pub const R_PHASECAL_CONFIG__TIMEOUT_MACROP: u16 = 0x004B;
pub const R_PHASECAL_CONFIG__OVERRIDE: u16 = 0x004D;
pub const R_DSS_CONFIG__ROI_MODE_CONTROL: u16 = 0x004F;
pub const R_SYSTEM__THRESH_RATE_HIGH: u16 = 0x0050;
pub const R_SYSTEM__THRESH_RATE_LOW: u16 = 0x0052;
pub const R_DSS_CONFIG__MANUAL_EFFECTIVE_SPADS_SELECT: u16 = 0x0054;
pub const R_MM_CONFIG__TIMEOUT_MACROP_A: u16 = 0x005A;
pub const R_MM_CONFIG__TIMEOUT_MACROP_B: u16 = 0x005C;
pub const R_RANGE_CONFIG__TIMEOUT_MACROP_A: u16 = 0x005E;
pub const R_RANGE_CONFIG__VCSEL_PERIOD_A: u16 = 0x0060;
pub const R_RANGE_CONFIG__TIMEOUT_MACROP_B: u16 = 0x0061;
pub const R_RANGE_CONFIG__VCSEL_PERIOD_B: u16 = 0x0063;
pub const R_RANGE_CONFIG__SIGMA_THRESH: u16 = 0x0064;
pub const R_RANGE_CONFIG__MIN_COUNT_RATE_RTN_LIMIT_MCPS: u16 = 0x0066;
pub const R_RANGE_CONFIG__VALID_PHASE_HIGH: u16 = 0x0069;
pub const R_SYSTEM__INTERMEASUREMENT_PERIOD: u16 = 0x006C;
pub const R_SYSTEM__GROUPED_PARAMETER_HOLD_0: u16 = 0x0071;
pub const R_SYSTEM__GROUPED_PARAMETER_HOLD_1: u16 = 0x007C;
pub const R_SD_CONFIG__QUANTIFIER: u16 = 0x007E;
pub const R_SYSTEM__SEED_CONFIG: u16 = 0x0077;
pub const R_SD_CONFIG__WOI_SD0: u16 = 0x0078;
pub const R_SD_CONFIG__WOI_SD1: u16 = 0x0079;
pub const R_SD_CONFIG__INITIAL_PHASE_SD0: u16 = 0x007A;
pub const R_SD_CONFIG__INITIAL_PHASE_SD1: u16 = 0x007B;
pub const R_SYSTEM__SEQUENCE_CONFIG: u16 = 0x0081;
pub const R_SYSTEM__GROUPED_PARAMETER_HOLD: u16 = 0x0082;
pub const R_SYSTEM__INTERRUPT_CLEAR: u16 = 0x0086;
pub const R_SYSTEM__MODE_START: u16 = 0x0087;
pub const R_RESULT__INTERRUPT_STATUS: u16 = 0x0088;
pub const R_RESULT__RANGE_STATUS: u16 = 0x0089;
pub const R_RESULT__STREAM_COUNT: u16 = 0x008B;
pub const R_RESULT__DSS_ACTUAL_EFFECTIVE_SPADS_SD0: u16 = 0x008C;
pub const R_RESULT__PEAK_SIGNAL_COUNT_RATE_MCPS_SD0: u16 = 0x008E;
pub const R_RESULT__AMBIENT_COUNT_RATE_MCPS_SD0: u16 = 0x0090;
pub const R_RESULT__SIGMA_SD0: u16 = 0x0092;
pub const R_RESULT__PHASE_SD0: u16 = 0x0094;
pub const R_RESULT__FINAL_CROSSTALK_CORRECTED_RANGE_MM_SD0: u16 = 0x0096;
pub const R_RESULT__PEAK_SIGNAL_COUNT_RATE_CROSSTALK_CORRECTED_MCPS_SD0: u16 = 0x0098;
pub const R_RESULT__OSC_CALIBRATE_VAL: u16 = 0x00DE;
pub const R_FIRMWARE__SYSTEM_STATUS: u16 = 0x00F5;
pub const R_IDENTIFICATION__MODEL_ID: u16 = 0x010F;
pub const R_IDENTIFICATION__MODULE_TYPE: u16 = 0x0110;
pub const R_IDENTIFICATION__REVISION_ID: u16 = 0x0111;

/// 数据手册规定值：MODEL_ID:MODULE_TYPE = 0xEA:0xCC
pub const VL53L1X_MODEL_ID: u8 = 0xEA;
pub const VL53L1X_MODULE_TYPE: u8 = 0xCC;

/* ---- 结果块（RESULT__RANGE_STATUS 起 17 字节，一次 burst 读走） ---- */
/// 17 字节结果块布局（Pololu readResults 同款）：
///   [0]  range_status
///   [1]  report_status（不用）
///   [2]  stream_count
///   [3..5]   dss_actual_effective_spads_sd0 (u16 BE)
///   [5..7]   peak_signal_count_rate_mcps_sd0 (u16 BE，不用)
///   [7..9]   ambient_count_rate_mcps_sd0 (u16 BE)
///   [9..11]  sigma_sd0（不用）
///   [11..13] phase_sd0（不用）
///   [13..15] final_crosstalk_corrected_range_mm_sd0 (u16 BE)
///   [15..17] peak_signal_count_rate_crosstalk_corrected_mcps_sd0 (u16 BE)
pub const RESULT_BLOCK_LEN: usize = 17;
/// 结果块内偏移
const OFF_RANGE_STATUS: usize = 0;
const OFF_STREAM_COUNT: usize = 2;
const OFF_SPADS: usize = 3;
const OFF_AMBIENT: usize = 7;
const OFF_RANGE_MM: usize = 13;
const OFF_SIGNAL: usize = 15;

/* ================= 距离模式 / 时序参数 ================= */

/// 距离模式（Pololu 同款三档；寄存器组见 set_distance_mode）
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DistanceMode {
    Short,
    Medium,
    Long,
}

/// TimingGuard = LOWPOWER_AUTO_OVERHEAD_BEFORE_A_RANGING +
/// LOWPOWER_AUTO_OVERHEAD_BETWEEN_A_AND_B_RANGING（Pololu 常量）
pub const TIMING_GUARD_US: u32 = 4528;
/// DSS 目标速率 0x0A00（2560 MCPS，Pololu TargetRate）
pub const TARGET_RATE_MCPS: u16 = 0x0A00;
/// #77 纪律：timing budget 25ms（Crazyflie MEDIUM 档 + 裕量），
/// inter-measurement 25ms ≈ 40Hz
pub const CFG_TIMING_BUDGET_US: u32 = 25_000;
pub const CFG_INTERMEASUREMENT_MS: u32 = 25;

/// 芯片原生 RangeStatus（RESULT__RANGE_STATUS 寄存器原始值），
/// 语义映射见 [`RangeStatus`]。原始值透传给诊断。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RangeStatus {
    /// 0..=255 原始值 + 语义分类
    Valid,
    /// 8 = MINCLIP（有效但被最小距离截断）
    ValidMinClipped,
    SigmaFail,      // 6
    SignalFail,     // 4
    BoundsFail,     // 5
    WrapFail,       // 7
    XtalkFail,      // 12
    MinRangeClip,   // 13
    HardwareFail,   // 1/2/3/17
    SyncInt,        // 18
    Other(u8),
}

impl RangeStatus {
    /// 原始寄存器值 → 语义（Pololu getRangingData ConvertStatusLite 同表）
    pub fn from_raw(raw: u8, stream_count: u8) -> Self {
        match raw {
            17 | 2 | 1 | 3 => RangeStatus::HardwareFail,
            13 => RangeStatus::MinRangeClip,
            18 => RangeStatus::SyncInt,
            5 => RangeStatus::BoundsFail,
            4 => RangeStatus::SignalFail,
            6 => RangeStatus::SigmaFail,
            7 => RangeStatus::WrapFail,
            12 => RangeStatus::XtalkFail,
            8 => RangeStatus::ValidMinClipped,
            9 => {
                if stream_count == 0 {
                    RangeStatus::WrapFail // RangeValidNoWrapCheckFail
                } else {
                    RangeStatus::Valid
                }
            }
            other => RangeStatus::Other(other),
        }
    }

    /// 是否可作为有效高度读数（Valid 与 ValidMinClipped 都给 mm）
    pub fn is_valid(&self) -> bool {
        matches!(self, RangeStatus::Valid | RangeStatus::ValidMinClipped)
    }

    /// CLI 诊断短码（固件 magdiag/tofdiag 风格）
    pub fn short_code(&self) -> &'static str {
        match self {
            RangeStatus::Valid => "ok",
            RangeStatus::ValidMinClipped => "okc",
            RangeStatus::SigmaFail => "sig",
            RangeStatus::SignalFail => "snr",
            RangeStatus::BoundsFail => "bnd",
            RangeStatus::WrapFail => "wrp",
            RangeStatus::XtalkFail => "xtk",
            RangeStatus::MinRangeClip => "roi",
            RangeStatus::HardwareFail => "hw",
            RangeStatus::SyncInt => "syn",
            RangeStatus::Other(_) => "oth",
        }
    }
}

/// 一帧测距结果（RANGESTATUS + 距离 + 信号率全透传）
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RangeFrame {
    /// 语义化状态
    pub status: RangeStatus,
    /// 原始 RANGESTATUS 寄存器值（诊断透传）
    pub status_raw: u8,
    /// 校正增益后距离（mm；仅 status.is_valid() 时可信）
    pub range_mm: u16,
    /// 峰值信号率（MCPS，6.6 定点 → f32）
    pub signal_mcps: f32,
    /// 环境光率（MCPS，6.6 定点 → f32）
    pub ambient_mcps: f32,
    /// DSS 实际有效 SPAD 数
    pub effective_spads: u16,
    /// stream count（0 = 无 wrap 检查帧）
    pub stream_count: u8,
}

/// 驱动错误（I2C 传输失败 / ID 不匹配 / boot 超时 / 参数越界）
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VlxError {
    I2c,
    BadId(u8),
    BadModuleType(u8),
    BootTimeout,
    /// timing budget ≤ TimingGuard 或 > 1.1s
    BadBudget,
    /// #91：振荡器频率读回 0（或据此算出的 macro period 为 0）——
    /// 后续 timeout 换算会除零 panic，初始化直接拒绝
    BadOscFrequency,
    /// 未初始化就调用运行时接口
    NotReady,
}

/* ================= 驱动主体 ================= */

/// VL53L1X 驱动（一个实例 = 一颗芯片 = 一个 I2C 地址）
pub struct Vl53l1x<I: I2cDev16> {
    i2c: I,
    /// fast oscillator 频率（4.12 定点，init 时读出）
    fast_osc_frequency: u16,
    /// 振荡器校准值（INTERMEASUREMENT_PERIOD 换算用）
    osc_calibrate_val: u16,
    /// 距离模式（set_distance_mode 后保存）
    mode: DistanceMode,
    /// 首帧 manual calibration 是否已做（low power auto 模式）
    calibrated: bool,
    /// 停止测距时恢复的 VHV 配置（stop_range 语义）
    saved_vhv_init: u8,
    saved_vhv_timeout: u8,
    ready: bool,
}

impl<I: I2cDev16> Vl53l1x<I> {
    pub fn new(i2c: I) -> Self {
        Vl53l1x {
            i2c,
            fast_osc_frequency: 0,
            osc_calibrate_val: 0,
            mode: DistanceMode::Medium,
            calibrated: false,
            saved_vhv_init: 0,
            saved_vhv_timeout: 0,
            ready: false,
        }
    }

    pub fn release(self) -> I {
        self.i2c
    }

    /* ---- 寄存器原语 ---- */

    fn write_reg(&mut self, reg: u16, val: u8) -> Result<(), VlxError> {
        self.i2c.write_regs(reg, &[val]).map_err(|_| VlxError::I2c)
    }
    fn write_reg16(&mut self, reg: u16, val: u16) -> Result<(), VlxError> {
        self.i2c
            .write_regs(reg, &[(val >> 8) as u8, (val & 0xFF) as u8])
            .map_err(|_| VlxError::I2c)
    }
    fn write_reg32(&mut self, reg: u16, val: u32) -> Result<(), VlxError> {
        self.i2c
            .write_regs(reg, &[(val >> 24) as u8, (val >> 16) as u8, (val >> 8) as u8, (val & 0xFF) as u8])
            .map_err(|_| VlxError::I2c)
    }
    fn read_reg(&mut self, reg: u16) -> Result<u8, VlxError> {
        let mut buf = [0u8; 1];
        self.i2c.read_regs(reg, &mut buf).map_err(|_| VlxError::I2c)?;
        Ok(buf[0])
    }
    fn read_reg16(&mut self, reg: u16) -> Result<u16, VlxError> {
        let mut buf = [0u8; 2];
        self.i2c.read_regs(reg, &mut buf).map_err(|_| VlxError::I2c)?;
        Ok(((buf[0] as u16) << 8) | buf[1] as u16)
    }

    /// 多颗同总线改址：写 I2C_SLAVE__DEVICE_ADDRESS（0x0001，bit1=LSB）。
    /// 调用前后地址由固件侧 I2cDev16 实现持有（改址后须换新实例）。
    pub fn set_i2c_address(&mut self, new_addr7: u8) -> Result<(), VlxError> {
        // 寄存器 0x0001，值 = new_addr & 0x7F（bit0 保留）
        self.i2c
            .write_regs(0x0001, &[new_addr7 & 0x7E])
            .map_err(|_| VlxError::I2c)
    }

    /* ---- init：软复位 → 等 boot → DataInit → StaticInit(preset) → 模式/时序 ---- */

    /// 完整初始化（Pololu init + StaticInit + Medium + 25ms budget）。
    /// `io_2v8`：模块 IO 电平 2.8V 时 true（市售带板模块几乎都是）。
    pub fn init(&mut self, delay: &mut impl DelayUs, io_2v8: bool) -> Result<(), VlxError> {
        // 1. ID 核对（datasheet：MODEL_ID=0xEA / MODULE_TYPE=0xCC）
        let id = self.read_reg(R_IDENTIFICATION__MODEL_ID)?;
        if id != VL53L1X_MODEL_ID {
            return Err(VlxError::BadId(id));
        }
        let mt = self.read_reg(R_IDENTIFICATION__MODULE_TYPE)?;
        if mt != VL53L1X_MODULE_TYPE {
            return Err(VlxError::BadModuleType(mt));
        }

        // 2. 软复位（SOFT_RESET 0→1，等 1ms 再轮询 boot）
        self.write_reg(R_SOFT_RESET, 0x00)?;
        delay.delay_us(100);
        self.write_reg(R_SOFT_RESET, 0x01)?;
        delay.delay_us(1000);

        // 3. 等 boot 完成（FIRMWARE__SYSTEM_STATUS bit0），有界轮询
        //    （手册典型 <3ms；给 50ms 上限防芯片异常时无限等）
        let mut booted = false;
        for _ in 0..50 {
            let st = self.read_reg(R_FIRMWARE__SYSTEM_STATUS)?;
            if st & 0x01 != 0 {
                booted = true;
                break;
            }
            delay.delay_us(1000);
        }
        if !booted {
            return Err(VlxError::BootTimeout);
        }

        // 4. DataInit：2V8 IO + 读振荡器参数
        if io_2v8 {
            let v = self.read_reg(R_PAD_I2C_HV__EXTSUP_CONFIG)?;
            self.write_reg(R_PAD_I2C_HV__EXTSUP_CONFIG, v | 0x01)?;
        }
        self.fast_osc_frequency = self.read_reg16(R_OSC_MEASURED__FAST_OSC__FREQUENCY)?;
        self.osc_calibrate_val = self.read_reg16(R_RESULT__OSC_CALIBRATE_VAL)?;
        // #91：读回 0（芯片异常/总线被干扰）时 calc_macro_period 会除零
        // panic（no_std 固件直接进 panic handler），这里直接判失败。
        if self.fast_osc_frequency == 0 {
            return Err(VlxError::BadOscFrequency);
        }

        // 5. StaticInit（preset LOWPOWER_AUTONOMOUS / standard ranging）：
        //    Pololu 注释——API 本来在 start measurement 时才写这些，
        //    这里提前写免得在内存里留一份配置副本。
        self.write_reg16(R_DSS_CONFIG__TARGET_TOTAL_RATE_MCPS, TARGET_RATE_MCPS)?;
        self.write_reg(R_GPIO__TIO_HV_STATUS, 0x02)?;
        self.write_reg(R_SIGMA_ESTIMATOR__EFFECTIVE_PULSE_WIDTH_NS, 8)?;
        self.write_reg(R_SIGMA_ESTIMATOR__EFFECTIVE_AMBIENT_WIDTH_NS, 16)?;
        self.write_reg(R_ALGO__CROSSTALK_COMPENSATION_VALID_HEIGHT_MM, 0x01)?;
        self.write_reg(R_ALGO__RANGE_IGNORE_VALID_HEIGHT_MM, 0xFF)?;
        self.write_reg(R_ALGO__RANGE_MIN_CLIP, 0)?;
        self.write_reg(R_ALGO__CONSISTENCY_CHECK__TOLERANCE, 2)?;

        self.write_reg16(R_SYSTEM__THRESH_RATE_HIGH, 0x0000)?;
        self.write_reg16(R_SYSTEM__THRESH_RATE_LOW, 0x0000)?;
        self.write_reg(R_DSS_CONFIG__APERTURE_ATTENUATION, 0x38)?;

        self.write_reg16(R_RANGE_CONFIG__SIGMA_THRESH, 360)?;
        self.write_reg16(R_RANGE_CONFIG__MIN_COUNT_RATE_RTN_LIMIT_MCPS, 192)?;

        self.write_reg(R_SYSTEM__GROUPED_PARAMETER_HOLD_0, 0x01)?;
        self.write_reg(R_SYSTEM__GROUPED_PARAMETER_HOLD_1, 0x01)?;
        self.write_reg(R_SD_CONFIG__QUANTIFIER, 2)?;

        // GPH 回 0（API 语义：GPH0/1 写入会置 GPH=1，必须复位）
        self.write_reg(R_SYSTEM__GROUPED_PARAMETER_HOLD, 0x00)?;
        self.write_reg(R_SYSTEM__SEED_CONFIG, 1)?;

        // low power auto 模式：序列 VHV, PHASECAL, DSS1, RANGE
        self.write_reg(R_SYSTEM__SEQUENCE_CONFIG, 0x8B)?;
        self.write_reg16(R_DSS_CONFIG__MANUAL_EFFECTIVE_SPADS_SELECT, 200 << 8)?;
        self.write_reg(R_DSS_CONFIG__ROI_MODE_CONTROL, 2)?; // REQUESTED_EFFFECTIVE_SPADS

        // 6. 距离模式 + timing budget（#77 纪律：Medium + 25ms）
        self.set_distance_mode(DistanceMode::Medium)?;
        self.set_timing_budget(CFG_TIMING_BUDGET_US)?;

        // 7. part-to-part offset（API 在 start range 时做，MM1/MM2 关闭）
        let outer = self.read_reg16(R_MM_CONFIG__OUTER_OFFSET_MM)?;
        self.write_reg16(R_ALGO__PART_TO_PART_RANGE_OFFSET_MM, outer * 4)?;

        self.ready = true;
        Ok(())
    }

    /// 距离模式（Pololu setDistanceMode 同表；保存当前 budget 重放）
    pub fn set_distance_mode(&mut self, mode: DistanceMode) -> Result<(), VlxError> {
        let budget = self.get_timing_budget()?;
        match mode {
            DistanceMode::Short => {
                self.write_reg(R_RANGE_CONFIG__VCSEL_PERIOD_A, 0x07)?;
                self.write_reg(R_RANGE_CONFIG__VCSEL_PERIOD_B, 0x05)?;
                self.write_reg(R_RANGE_CONFIG__VALID_PHASE_HIGH, 0x38)?;
                self.write_reg(R_SD_CONFIG__WOI_SD0, 0x07)?;
                self.write_reg(R_SD_CONFIG__WOI_SD1, 0x05)?;
                self.write_reg(R_SD_CONFIG__INITIAL_PHASE_SD0, 6)?;
                self.write_reg(R_SD_CONFIG__INITIAL_PHASE_SD1, 6)?;
            }
            DistanceMode::Medium => {
                self.write_reg(R_RANGE_CONFIG__VCSEL_PERIOD_A, 0x0B)?;
                self.write_reg(R_RANGE_CONFIG__VCSEL_PERIOD_B, 0x09)?;
                self.write_reg(R_RANGE_CONFIG__VALID_PHASE_HIGH, 0x78)?;
                self.write_reg(R_SD_CONFIG__WOI_SD0, 0x0B)?;
                self.write_reg(R_SD_CONFIG__WOI_SD1, 0x09)?;
                self.write_reg(R_SD_CONFIG__INITIAL_PHASE_SD0, 10)?;
                self.write_reg(R_SD_CONFIG__INITIAL_PHASE_SD1, 10)?;
            }
            DistanceMode::Long => {
                self.write_reg(R_RANGE_CONFIG__VCSEL_PERIOD_A, 0x0F)?;
                self.write_reg(R_RANGE_CONFIG__VCSEL_PERIOD_B, 0x0D)?;
                self.write_reg(R_RANGE_CONFIG__VALID_PHASE_HIGH, 0xB8)?;
                self.write_reg(R_SD_CONFIG__WOI_SD0, 0x0F)?;
                self.write_reg(R_SD_CONFIG__WOI_SD1, 0x0D)?;
                self.write_reg(R_SD_CONFIG__INITIAL_PHASE_SD0, 14)?;
                self.write_reg(R_SD_CONFIG__INITIAL_PHASE_SD1, 14)?;
            }
        }
        self.set_timing_budget(budget)?;
        self.mode = mode;
        Ok(())
    }

    pub fn distance_mode(&self) -> DistanceMode {
        self.mode
    }

    /* ---- timing budget（Pololu setMeasurementTimingBudget 同式） ---- */

    pub fn set_timing_budget(&mut self, budget_us: u32) -> Result<(), VlxError> {
        if budget_us <= TIMING_GUARD_US {
            return Err(VlxError::BadBudget);
        }
        // range_config_timeout = (budget - guard) / 2
        let range_config_timeout_us = (budget_us - TIMING_GUARD_US) / 2;
        if budget_us - TIMING_GUARD_US > 1_100_000 {
            return Err(VlxError::BadBudget);
        }

        // Range A：macro period → phasecal/MM/range timeout
        let vcsel_a = self.read_reg(R_RANGE_CONFIG__VCSEL_PERIOD_A)?;
        let macro_a = self.calc_macro_period(vcsel_a);
        // #91：macro period 为 0 时 timeout_us_to_mclks 会除零 panic
        //（fast_osc_frequency 异常大 / 定点移位后归零）
        if macro_a == 0 {
            return Err(VlxError::BadOscFrequency);
        }
        // phasecal timeout 1000us（tuning parm default），clamp 0xFF
        let mut phasecal_mclks = self.timeout_us_to_mclks(1000, macro_a);
        if phasecal_mclks > 0xFF {
            phasecal_mclks = 0xFF;
        }
        self.write_reg(R_PHASECAL_CONFIG__TIMEOUT_MACROP, phasecal_mclks as u8)?;
        self.write_reg16(
            R_MM_CONFIG__TIMEOUT_MACROP_A,
            self.encode_timeout(self.timeout_us_to_mclks(1, macro_a)),
        )?;
        self.write_reg16(
            R_RANGE_CONFIG__TIMEOUT_MACROP_A,
            self.encode_timeout(self.timeout_us_to_mclks(range_config_timeout_us, macro_a)),
        )?;

        // Range B：同上（VCSEL B 的 macro period 不同）
        let vcsel_b = self.read_reg(R_RANGE_CONFIG__VCSEL_PERIOD_B)?;
        let macro_b = self.calc_macro_period(vcsel_b);
        if macro_b == 0 {
            return Err(VlxError::BadOscFrequency);
        }
        self.write_reg16(
            R_MM_CONFIG__TIMEOUT_MACROP_B,
            self.encode_timeout(self.timeout_us_to_mclks(1, macro_b)),
        )?;
        self.write_reg16(
            R_RANGE_CONFIG__TIMEOUT_MACROP_B,
            self.encode_timeout(self.timeout_us_to_mclks(range_config_timeout_us, macro_b)),
        )?;
        Ok(())
    }

    pub fn get_timing_budget(&mut self) -> Result<u32, VlxError> {
        // 前提：LOWPOWER_AUTONOMOUS + 序列 VHV/PHASECAL/DSS1/RANGE
        let vcsel_a = self.read_reg(R_RANGE_CONFIG__VCSEL_PERIOD_A)?;
        let macro_a = self.calc_macro_period(vcsel_a);
        let reg = self.read_reg16(R_RANGE_CONFIG__TIMEOUT_MACROP_A)?;
        let timeout_us = self.timeout_mclks_to_us(self.decode_timeout(reg), macro_a);
        Ok(2 * timeout_us + TIMING_GUARD_US)
    }

    /* ---- 连续测距启停 ---- */

    /// 启动连续测距（timed 模式）。period_ms × osc_calibrate_val 写
    /// INTERMEASUREMENT_PERIOD（芯片内部 24.8 定点换算，Pololu 同式）。
    pub fn start_continuous(&mut self, period_ms: u32) -> Result<(), VlxError> {
        if !self.ready {
            return Err(VlxError::NotReady);
        }
        self.write_reg32(
            R_SYSTEM__INTERMEASUREMENT_PERIOD,
            period_ms * self.osc_calibrate_val as u32,
        )?;
        self.write_reg(R_SYSTEM__INTERRUPT_CLEAR, 0x01)?;
        self.write_reg(R_SYSTEM__MODE_START, 0x40)?; // mode_range__timed
        Ok(())
    }

    /// 停止测距（abort + 恢复 VHV + 去 phasecal override，Pololu 同式）
    pub fn stop_continuous(&mut self) -> Result<(), VlxError> {
        self.write_reg(R_SYSTEM__MODE_START, 0x80)?; // mode_range__abort
        self.calibrated = false;
        if self.saved_vhv_init != 0 {
            self.write_reg(R_VHV_CONFIG__INIT, self.saved_vhv_init)?;
        }
        if self.saved_vhv_timeout != 0 {
            self.write_reg(R_VHV_CONFIG__TIMEOUT_MACROP_LOOP_BOUND, self.saved_vhv_timeout)?;
        }
        self.write_reg(R_PHASECAL_CONFIG__OVERRIDE, 0x00)?;
        Ok(())
    }

    /* ---- 帧读取（非阻塞轮询） ---- */

    /// 数据就绪？GPIO__TIO_HV_STATUS bit0==0（Pololu dataReady 同式——
    /// 注意是 0 有效，寄存器复位值 0x02）
    pub fn data_ready(&mut self) -> Result<bool, VlxError> {
        let v = self.read_reg(R_GPIO__TIO_HV_STATUS)?;
        Ok((v & 0x01) == 0)
    }

    /// 读一帧结果：burst 读 17 字节结果块 → 首帧 manual calibration →
    /// DSS 更新 → 语义化状态 → 清中断。**status 非 valid 时 range_mm
    /// 仍返回（诊断透传），上层按 is_valid() 决定是否喂边界。**
    pub fn read_frame(&mut self) -> Result<RangeFrame, VlxError> {
        if !self.ready {
            return Err(VlxError::NotReady);
        }
        let mut buf = [0u8; RESULT_BLOCK_LEN];
        self.i2c
            .read_regs(R_RESULT__RANGE_STATUS, &mut buf)
            .map_err(|_| VlxError::I2c)?;

        let range_status_raw = buf[OFF_RANGE_STATUS];
        let stream_count = buf[OFF_STREAM_COUNT];
        let spads = ((buf[OFF_SPADS] as u16) << 8) | buf[OFF_SPADS + 1] as u16;
        let ambient = ((buf[OFF_AMBIENT] as u16) << 8) | buf[OFF_AMBIENT + 1] as u16;
        let range_raw = ((buf[OFF_RANGE_MM] as u16) << 8) | buf[OFF_RANGE_MM + 1] as u16;
        let signal = ((buf[OFF_SIGNAL] as u16) << 8) | buf[OFF_SIGNAL + 1] as u16;

        // 首帧 manual calibration（low power auto：VHV 保存 + phasecal
        // override，Pololu setupManualCalibration 同式）
        if !self.calibrated {
            self.saved_vhv_init = self.read_reg(R_VHV_CONFIG__INIT)?;
            self.saved_vhv_timeout = self.read_reg(R_VHV_CONFIG__TIMEOUT_MACROP_LOOP_BOUND)?;
            self.write_reg(R_VHV_CONFIG__INIT, self.saved_vhv_init & 0x7F)?; // bit7=0
            self.write_reg(
                R_VHV_CONFIG__TIMEOUT_MACROP_LOOP_BOUND,
                (self.saved_vhv_timeout & 0x03) | 0x38, // loop bound 2 + 8*16
            )?;
            self.write_reg(R_PHASECAL_CONFIG__OVERRIDE, 0x01)?;
            let start = self.read_reg(R_PHASECAL_RESULT__VCSEL_START)?;
            self.write_reg(R_CAL_CONFIG__VCSEL_START, start)?;
            self.calibrated = true;
        }

        // DSS 更新（low power auto：按本帧 spads/signal/ambient 反推
        // 下一帧目标 spads，Pololu updateDSS 同式）
        if spads != 0 {
            let mut total_rate_per_spad =
                signal as u32 + ambient as u32;
            if total_rate_per_spad > 0xFFFF {
                total_rate_per_spad = 0xFFFF;
            }
            total_rate_per_spad <<= 16;
            total_rate_per_spad /= spads as u32;
            if total_rate_per_spad != 0 {
                let mut required_spads = ((TARGET_RATE_MCPS as u32) << 16) / total_rate_per_spad;
                if required_spads > 0xFFFF {
                    required_spads = 0xFFFF;
                }
                self.write_reg16(R_DSS_CONFIG__MANUAL_EFFECTIVE_SPADS_SELECT, required_spads as u16)?;
            } else {
                self.write_reg16(R_DSS_CONFIG__MANUAL_EFFECTIVE_SPADS_SELECT, 0x8000)?;
            }
        } else {
            self.write_reg16(R_DSS_CONFIG__MANUAL_EFFECTIVE_SPADS_SELECT, 0x8000)?;
        }

        // 校正增益 2011/2048（tuning parm default，Pololu 同式）
        let range_mm = ((range_raw as u32 * 2011 + 0x0400) / 0x0800) as u16;

        // 清中断（sys_interrupt_clear_range）
        self.write_reg(R_SYSTEM__INTERRUPT_CLEAR, 0x01)?;

        Ok(RangeFrame {
            status: RangeStatus::from_raw(range_status_raw, stream_count),
            status_raw: range_status_raw,
            range_mm,
            signal_mcps: count_rate_fixed_to_float(signal),
            ambient_mcps: count_rate_fixed_to_float(ambient),
            effective_spads: spads,
            stream_count,
        })
    }

    /* ---- timeout 换算（Pololu 同式） ---- */

    fn decode_timeout(&self, reg_val: u16) -> u32 {
        (((reg_val & 0xFF) as u32) << (reg_val >> 8)) + 1
    }
    fn encode_timeout(&self, timeout_mclks: u32) -> u16 {
        if timeout_mclks == 0 {
            return 0;
        }
        let mut ls_byte = timeout_mclks - 1;
        let mut ms_byte: u16 = 0;
        while (ls_byte & 0xFFFFFF00) > 0 {
            ls_byte >>= 1;
            ms_byte += 1;
        }
        (ms_byte << 8) | (ls_byte & 0xFF) as u16
    }
    fn timeout_mclks_to_us(&self, timeout_mclks: u32, macro_period_us: u32) -> u32 {
        // 12.12 定点 macro period；u64 防溢出（Pololu 用 u64 同理）
        (((timeout_mclks as u64) * (macro_period_us as u64) + 0x800) >> 12) as u32
    }
    fn timeout_us_to_mclks(&self, timeout_us: u32, macro_period_us: u32) -> u32 {
        ((timeout_us << 12) + (macro_period_us >> 1)) / macro_period_us
    }
    fn calc_macro_period(&self, vcsel_period: u8) -> u32 {
        // PLL period 0.24 定点：2^30 / fast_osc(4.12)
        let pll_period_us = (1u32 << 30) / self.fast_osc_frequency as u32;
        let vcsel_period_pclks = ((vcsel_period as u32) + 1) << 1;
        // MACRO_PERIOD_VCSEL_PERIODS = 2304
        let mut macro_period_us = 2304u32 * pll_period_us;
        macro_period_us >>= 6;
        macro_period_us *= vcsel_period_pclks;
        macro_period_us >>= 6;
        macro_period_us
    }
}

/// PHASECAL_RESULT__VCSEL_START（结果块里，manual calibration 用）
pub const R_PHASECAL_RESULT__VCSEL_START: u16 = 0x004E;
/// I2C 从机地址寄存器（多颗改址）
pub const R_I2C_SLAVE__DEVICE_ADDRESS: u16 = 0x0001;
/// DSS_CONFIG__APERTURE_ATTENUATION（0x0047 附近，preset 用）
pub const R_DSS_CONFIG__APERTURE_ATTENUATION: u16 = 0x0047;

/// 6.6 定点 MCPS → 浮点（Pololu countRateFixedToFloat：val/(1<<6)）
pub fn count_rate_fixed_to_float(val: u16) -> f32 {
    val as f32 / 64.0
}

/* ================= 单测（mock I2C） ================= */

#[cfg(test)]
mod tests {
    use super::*;
    use core::cell::Cell;
    use std::collections::BTreeMap;
    use std::vec::Vec;

    /// 16 位寄存器 mock：按 reg 寻址，记录写日志，支持读失败注入
    struct MockI2c16 {
        regs: BTreeMap<u16, u8>,
        log: Vec<(u16, Vec<u8>)>,
        read_log: Vec<(u16, usize)>,
        fail_next: Cell<bool>,
        /// boot 完成前 FIRMWARE__SYSTEM_STATUS 返回 0 的次数
        boot_polls_left: Cell<u32>,
    }

    impl MockI2c16 {
        fn new() -> Self {
            MockI2c16 {
                regs: BTreeMap::new(),
                log: Vec::new(),
                read_log: Vec::new(),
                fail_next: Cell::new(false),
                boot_polls_left: Cell::new(0),
            }
        }
        fn set16(&mut self, reg: u16, val: u16) {
            self.regs.insert(reg, (val >> 8) as u8);
            self.regs.insert(reg + 1, (val & 0xFF) as u8);
        }
    }

    impl I2cDev16 for MockI2c16 {
        type Error = ();
        fn write_regs(&mut self, reg: u16, data: &[u8]) -> Result<(), ()> {
            self.log.push((reg, data.to_vec()));
            for (i, b) in data.iter().enumerate() {
                self.regs.insert(reg + i as u16, *b);
            }
            Ok(())
        }
        fn read_regs(&mut self, reg: u16, buf: &mut [u8]) -> Result<(), ()> {
            if self.fail_next.replace(false) {
                return Err(());
            }
            self.read_log.push((reg, buf.len()));
            for (i, b) in buf.iter_mut().enumerate() {
                let addr = reg + i as u16;
                let v = self.regs.get(&addr).copied().unwrap_or(0);
                // boot 轮询模拟：前 N 次读 FIRMWARE__SYSTEM_STATUS 返回 0
                if addr == R_FIRMWARE__SYSTEM_STATUS && self.boot_polls_left.get() > 0 {
                    self.boot_polls_left.set(self.boot_polls_left.get() - 1);
                    *b = 0;
                    continue;
                }
                *b = v;
            }
            Ok(())
        }
    }

    struct NoDelay;
    impl DelayUs for NoDelay {
        fn delay_us(&mut self, _us: u32) {}
    }

    /// 默认 mock：ID 正确 + boot 已完成 + 振荡器参数合理
    /// fast_osc_frequency = 4.12 定点典型值 ~1MHz → 0x3E8000 太大，
    /// 实际寄存器 16 位：典型 ~0x B000（≈2.76MHz，Pololu 例程同量级）
    fn mock_ready() -> MockI2c16 {
        let mut m = MockI2c16::new();
        m.regs.insert(R_IDENTIFICATION__MODEL_ID, VL53L1X_MODEL_ID);
        m.regs.insert(R_IDENTIFICATION__MODULE_TYPE, VL53L1X_MODULE_TYPE);
        m.regs.insert(R_FIRMWARE__SYSTEM_STATUS, 0x01); // boot done
        m.set16(R_OSC_MEASURED__FAST_OSC__FREQUENCY, 0xB000);
        m.set16(R_RESULT__OSC_CALIBRATE_VAL, 0x00C8); // 200
        m
    }

    fn init_ok(m: MockI2c16) -> Vl53l1x<MockI2c16> {
        let mut d = Vl53l1x::new(m);
        d.init(&mut NoDelay, true).expect("init ok");
        d
    }

    #[test]
    fn init_rejects_bad_model_id() {
        let mut m = mock_ready();
        m.regs.insert(R_IDENTIFICATION__MODEL_ID, 0xAA);
        let mut d = Vl53l1x::new(m);
        assert_eq!(d.init(&mut NoDelay, true), Err(VlxError::BadId(0xAA)));
    }

    #[test]
    fn init_rejects_bad_module_type() {
        let mut m = mock_ready();
        m.regs.insert(R_IDENTIFICATION__MODULE_TYPE, 0xCB);
        let mut d = Vl53l1x::new(m);
        assert_eq!(
            d.init(&mut NoDelay, true),
            Err(VlxError::BadModuleType(0xCB))
        );
    }

    #[test]
    fn init_boot_timeout() {
        let mut m = mock_ready();
        m.regs.remove(&R_FIRMWARE__SYSTEM_STATUS); // 恒 0
        m.boot_polls_left.set(1000); // 永不就绪
        let mut d = Vl53l1x::new(m);
        assert_eq!(d.init(&mut NoDelay, true), Err(VlxError::BootTimeout));
    }

    #[test]
    fn init_rejects_zero_osc_frequency() {
        // #91：振荡器频率读回 0 → BadOscFrequency（不得除零 panic）
        let mut m = mock_ready();
        m.set16(R_OSC_MEASURED__FAST_OSC__FREQUENCY, 0);
        let mut d = Vl53l1x::new(m);
        assert_eq!(d.init(&mut NoDelay, true), Err(VlxError::BadOscFrequency));
    }

    #[test]
    fn init_writes_soft_reset_sequence() {
        let m = mock_ready();
        let mut d = Vl53l1x::new(m);
        d.init(&mut NoDelay, true).expect("init ok");
        let log = d.release().log;
        // 软复位序列：SOFT_RESET 0x00 → 0x01
        let idx0 = log.iter().position(|(r, v)| *r == R_SOFT_RESET && v[0] == 0x00);
        let idx1 = log.iter().position(|(r, v)| *r == R_SOFT_RESET && v[0] == 0x01);
        assert!(idx0.is_some() && idx1.is_some(), "soft reset 0→1 必须都写");
        assert!(idx0.unwrap() < idx1.unwrap(), "先 0 后 1");
        // 2V8 模式：EXTSUP_CONFIG 读改写 bit0
        let ext = log.iter().position(|(r, _)| *r == R_PAD_I2C_HV__EXTSUP_CONFIG);
        assert!(ext.is_some(), "io_2v8=true 必须写 EXTSUP_CONFIG");
    }

    #[test]
    fn init_sets_medium_mode_and_budget() {
        let m = mock_ready();
        let mut d = Vl53l1x::new(m);
        d.init(&mut NoDelay, true).expect("init ok");
        assert_eq!(d.distance_mode(), DistanceMode::Medium);
        // budget 读回一致（mock 寄存器真实保存了 timeout 值）。
        // budget→timeout 编码有寄存器精度损失（±1 MCLK 档位），往返
        // 误差 < 100µs 即视为一致（25ms budget 实测损失 50µs）。
        let b = d.get_timing_budget().expect("budget");
        let diff = if b > CFG_TIMING_BUDGET_US { b - CFG_TIMING_BUDGET_US } else { CFG_TIMING_BUDGET_US - b };
        assert!(diff <= 100, "budget 往返误差 {}µs 超容差", diff);
    }

    #[test]
    fn budget_rejects_out_of_range() {
        let m = mock_ready();
        let mut d = Vl53l1x::new(m);
        d.init(&mut NoDelay, true).expect("init ok");
        assert_eq!(d.set_timing_budget(0), Err(VlxError::BadBudget));
        assert_eq!(d.set_timing_budget(TIMING_GUARD_US), Err(VlxError::BadBudget));
        assert_eq!(
            d.set_timing_budget(1_200_000),
            Err(VlxError::BadBudget)
        );
    }

    #[test]
    fn start_continuous_writes_period_and_mode() {
        let m = mock_ready();
        let mut d = Vl53l1x::new(m);
        d.init(&mut NoDelay, true).expect("init ok");
        d.start_continuous(CFG_INTERMEASUREMENT_MS).expect("start");
        let log = d.release().log;
        // INTERMEASUREMENT_PERIOD = 25 * osc_calibrate(200) = 5000
        let ip = log
            .iter()
            .find(|(r, _)| *r == R_SYSTEM__INTERMEASUREMENT_PERIOD)
            .expect("period written");
        let val = ((ip.1[0] as u32) << 24)
            | ((ip.1[1] as u32) << 16)
            | ((ip.1[2] as u32) << 8)
            | ip.1[3] as u32;
        assert_eq!(val, 25 * 200);
        // MODE_START = 0x40 (timed)
        let ms = log
            .iter()
            .find(|(r, v)| *r == R_SYSTEM__MODE_START && v[0] == 0x40);
        assert!(ms.is_some(), "timed mode start 必须写 0x40");
    }

    #[test]
    fn start_before_init_rejected() {
        let m = mock_ready();
        let mut d = Vl53l1x::new(m);
        assert_eq!(d.start_continuous(25), Err(VlxError::NotReady));
        assert_eq!(d.read_frame(), Err(VlxError::NotReady));
    }

    /// 注入一帧结果块（17 字节）
    fn inject_frame(m: &mut MockI2c16, status: u8, stream: u8, spads: u16, ambient: u16, range: u16, signal: u16) {
        let mut block = [0u8; RESULT_BLOCK_LEN];
        block[OFF_RANGE_STATUS] = status;
        block[OFF_STREAM_COUNT] = stream;
        block[OFF_SPADS] = (spads >> 8) as u8;
        block[OFF_SPADS + 1] = (spads & 0xFF) as u8;
        block[OFF_AMBIENT] = (ambient >> 8) as u8;
        block[OFF_AMBIENT + 1] = (ambient & 0xFF) as u8;
        block[OFF_RANGE_MM] = (range >> 8) as u8;
        block[OFF_RANGE_MM + 1] = (range & 0xFF) as u8;
        block[OFF_SIGNAL] = (signal >> 8) as u8;
        block[OFF_SIGNAL + 1] = (signal & 0xFF) as u8;
        for (i, b) in block.iter().enumerate() {
            m.regs.insert(R_RESULT__RANGE_STATUS + i as u16, *b);
        }
    }

    #[test]
    fn data_ready_polarity() {
        let m = mock_ready();
        let mut d = init_ok(m);
        // GPIO__TIO_HV_STATUS = 0x02 → bit0=0 → ready
        assert!(d.data_ready().expect("ready"));
        // 写 0x03 → bit0=1 → not ready
        d.i2c.regs.insert(R_GPIO__TIO_HV_STATUS, 0x03);
        assert!(!d.data_ready().expect("not ready"));
    }

    #[test]
    fn read_frame_valid_range_gain_correction() {
        let m = mock_ready();
        let mut d = init_ok(m);
        // 原始 1000mm → 校正 2011/2048 ≈ 982mm
        inject_frame(&mut d.i2c, 9, 5, 144, 20, 1000, 300);
        let f = d.read_frame().expect("frame");
        assert_eq!(f.status, RangeStatus::Valid);
        assert!(f.status.is_valid());
        assert_eq!(f.range_mm, ((1000u32 * 2011 + 0x0400) / 0x0800) as u16);
        assert_eq!(f.effective_spads, 144);
        assert!((f.signal_mcps - 300.0 / 64.0).abs() < 1e-6);
        assert!((f.ambient_mcps - 20.0 / 64.0).abs() < 1e-6);
        // 清中断必须写
        let log = d.release().log;
        assert!(
            log.iter().any(|(r, v)| *r == R_SYSTEM__INTERRUPT_CLEAR && v[0] == 0x01),
            "读帧后必须清中断"
        );
    }

    #[test]
    fn read_frame_status_mapping() {
        // 9 + stream>0 = Valid；9 + stream=0 = WrapFail；4=SignalFail 等
        let cases: [(u8, u8, RangeStatus); 6] = [
            (9, 5, RangeStatus::Valid),
            (9, 0, RangeStatus::WrapFail),
            (4, 5, RangeStatus::SignalFail),
            (6, 5, RangeStatus::SigmaFail),
            (5, 5, RangeStatus::BoundsFail),
            (8, 5, RangeStatus::ValidMinClipped),
        ];
        for (raw, stream, want) in cases {
            let m = mock_ready();
            let mut d = init_ok(m);
            inject_frame(&mut d.i2c, raw, stream, 144, 20, 500, 300);
            let f = d.read_frame().expect("frame");
            assert_eq!(f.status, want, "raw={} stream={}", raw, stream);
        }
    }

    #[test]
    fn read_frame_first_cal_then_dss() {
        let m = mock_ready();
        let mut d = init_ok(m);
        // PHASECAL_RESULT__VCSEL_START 注入（manual calibration 读它）
        d.i2c.regs.insert(R_PHASECAL_RESULT__VCSEL_START, 0x11);
        inject_frame(&mut d.i2c, 9, 1, 144, 20, 500, 300);
        let _ = d.read_frame().expect("frame1");
        // 首帧后：VHV_INIT bit7 清零、loop bound |0x38、phasecal override=1、
        // VCSEL_START 拷贝、DSS manual spads 更新
        let regs = &d.i2c.regs;
        let vhv_init = regs.get(&R_VHV_CONFIG__INIT).copied().unwrap();
        assert_eq!(vhv_init & 0x80, 0, "VHV_INIT bit7 必须清零");
        let loopb = regs
            .get(&R_VHV_CONFIG__TIMEOUT_MACROP_LOOP_BOUND)
            .copied()
            .unwrap();
        assert_eq!(loopb & 0x38, 0x38, "loop bound 必须 |0x38");
        assert_eq!(
            regs.get(&R_PHASECAL_CONFIG__OVERRIDE).copied().unwrap(),
            0x01
        );
        assert_eq!(
            regs.get(&R_CAL_CONFIG__VCSEL_START).copied().unwrap(),
            0x11
        );
        // DSS：signal 300 + ambient 20 = 320 MCPS / 144 spads →
        // required = (0x0A00 << 16) / ((320<<16)/144) = 2560*144/320 = 1152
        let dss = ((regs.get(&R_DSS_CONFIG__MANUAL_EFFECTIVE_SPADS_SELECT).copied().unwrap() as u16) << 8)
            | regs
                .get(&(R_DSS_CONFIG__MANUAL_EFFECTIVE_SPADS_SELECT + 1))
                .copied()
                .unwrap() as u16;
        assert_eq!(dss, 1152, "DSS 反推 spads");
        // 第二帧：calibrated 已置位，不再重复 calibration 写——
        // 第二帧后 override 写入次数仍等于第一帧后的次数（stop 未调用）
        let cal_writes_first = d.release().log.iter().filter(|(r, _)| *r == R_PHASECAL_CONFIG__OVERRIDE).count();
        let m2 = mock_ready();
        let mut d2 = init_ok(m2);
        inject_frame(&mut d2.i2c, 9, 2, 144, 20, 500, 300);
        let _ = d2.read_frame().expect("frame1");
        let _ = d2.read_frame().expect("frame2");
        let cal_writes_two = d2.release().log.iter().filter(|(r, _)| *r == R_PHASECAL_CONFIG__OVERRIDE).count();
        assert_eq!(cal_writes_two, cal_writes_first, "第二帧不再做 manual calibration");
    }

    #[test]
    fn read_frame_dss_zero_spads_fallback() {
        let m = mock_ready();
        let mut d = init_ok(m);
        inject_frame(&mut d.i2c, 9, 1, 0, 20, 500, 300);
        let _ = d.read_frame().expect("frame");
        // spads=0 → fallback 0x8000
        let regs = &d.i2c.regs;
        let dss = ((regs.get(&R_DSS_CONFIG__MANUAL_EFFECTIVE_SPADS_SELECT).copied().unwrap() as u16) << 8)
            | regs
                .get(&(R_DSS_CONFIG__MANUAL_EFFECTIVE_SPADS_SELECT + 1))
                .copied()
                .unwrap() as u16;
        assert_eq!(dss, 0x8000);
    }

    #[test]
    fn stop_restores_vhv_and_clears_override() {
        let m = mock_ready();
        let mut d = init_ok(m);
        d.i2c.regs.insert(R_PHASECAL_RESULT__VCSEL_START, 0x11);
        // 先保存 VHV 初值
        let vhv0 = d.i2c.regs.get(&R_VHV_CONFIG__INIT).copied().unwrap_or(0);
        inject_frame(&mut d.i2c, 9, 1, 144, 20, 500, 300);
        let _ = d.read_frame().expect("frame");
        d.stop_continuous().expect("stop");
        let log = d.release().log;
        // abort 写 0x80
        assert!(log.iter().any(|(r, v)| *r == R_SYSTEM__MODE_START && v[0] == 0x80));
        // VHV 恢复 + override 清零
        assert!(log.iter().any(|(r, v)| *r == R_VHV_CONFIG__INIT && v[0] == vhv0));
        assert!(log.iter().any(|(r, v)| *r == R_PHASECAL_CONFIG__OVERRIDE && v[0] == 0x00));
    }

    #[test]
    fn timeout_roundtrip() {
        let m = mock_ready();
        let d = Vl53l1x::new(m);
        // 编码格式 (LSByte * 2^MSByte) + 1 本身有损（寄存器精度特性，
        // Pololu 同款）：只能精确表示 2^n+1 形状的值，其余向下取。
        // 验证语义：|decode(encode(t)) - t| ≤ 一个 MSB 档位。
        for t in [1u32, 2, 255, 256, 1000, 65535] {
            let enc = d.encode_timeout(t);
            let dec = d.decode_timeout(enc);
            let msb = enc >> 8;
            let max_err = 1u32 << msb;
            let diff = if dec > t { dec - t } else { t - dec };
            assert!(
                diff <= max_err,
                "decode(encode({}))={} 误差 {} 超一个档位 {}",
                t, dec, diff, max_err
            );
        }
        assert_eq!(d.encode_timeout(0), 0);
    }

    #[test]
    fn macro_period_typical() {
        let m = mock_ready();
        let mut d = Vl53l1x::new(m);
        d.fast_osc_frequency = 0xB000; // 45056 (4.12) ≈ 11MHz? 实际典型 1MHz 档
        // 0xB000=45056 → pll_period = 2^30/45056 ≈ 23843 (0.24)
        // vcsel_period 0x0B → pclks 24
        let mp = d.calc_macro_period(0x0B);
        // 手算：pll=1073741824/45056=23841（整除截断）
        // macro = 2304*23841 >> 6 = 857, 857*24 >> 6 = 321
        assert_eq!(mp, ((2304u32 * (1073741824u32 / 45056)) >> 6) * 24 >> 6);
    }

    #[test]
    fn short_code_all_statuses() {
        assert_eq!(RangeStatus::Valid.short_code(), "ok");
        assert_eq!(RangeStatus::SignalFail.short_code(), "snr");
        assert_eq!(RangeStatus::HardwareFail.short_code(), "hw");
        assert_eq!(RangeStatus::Other(99).short_code(), "oth");
    }

    #[test]
    fn i2c_error_propagates() {
        let m = mock_ready();
        let mut d = Vl53l1x::new(m);
        d.i2c.fail_next.set(true);
        // ID 读失败 → I2c
        assert_eq!(d.init(&mut NoDelay, true), Err(VlxError::I2c));
    }
}
