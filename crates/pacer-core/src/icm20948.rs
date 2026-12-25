//! ICM20948 九轴 IMU 驱动（I2C，embedded-hal）
//!
//! 基于 embedded-hal 1.0 I2c trait，无硬件依赖（宿主机可用 mock I2c 单测）。
//! 含 AK09916 磁力计、bank 切换与零偏校准。
//!
//! 结构: ICM20948 主控经 Bank3 I2C master 读 AK09916 磁力计 (SLV0 读 ST1+HXL,
//! SLV1 写 CNTL2 连续测量模式)。

use crate::imu_types::{ImuSample, Vec3};
use crate::math_util::{fabsf, sqrtf};

/* ================ I2C 抽象 ================
 * 自带最小 trait，避免 embedded-hal 0.2/1.0 版本撕裂:
 * 固件侧用 stm32h7xx-hal (0.2 API) 实现，宿主机测试用 mock 实现。
 */
pub trait I2cDev {
    type Error;
    /// 写寄存器: reg + val
    fn write_reg(&mut self, reg: u8, val: u8) -> Result<(), Self::Error>;
    /// 读寄存器组: 从 reg 起连续 len 字节
    fn read_regs(&mut self, reg: u8, buf: &mut [u8]) -> Result<(), Self::Error>;
}

/* ================ 寄存器定义 ================ */

/* Bank 0 — 主控制 + 数据 */
pub const R0_WHO_AM_I: u8 = 0x00;
pub const R0_USER_CTRL: u8 = 0x03;
pub const R0_PWR_MGMT_1: u8 = 0x06;
pub const R0_PWR_MGMT_2: u8 = 0x07;
pub const R0_ACCEL_XOUT_H: u8 = 0x2D;
pub const R3_EXT_SENS_DATA: u8 = 0x3B; // Bank 0 视图, 复用编号 0x3B
pub const R0_BANK_SEL: u8 = 0x7F;
/// Bank0 0x0F = INT_PIN_CFG（bit1 BYPASS_EN：1 时 AUX 总线直通主控）
pub const R0_INT_PIN_CFG: u8 = 0x0F;
/// Bank0 0x2C = INT_STATUS
pub const R0_INT_STATUS: u8 = 0x2C;
pub const ICM20948_ID: u8 = 0xEA;

/* Bank 2 — 传感器配置 */
pub const R2_GYRO_SMPLRT_DIV: u8 = 0x00;
pub const R2_GYRO_CONFIG_1: u8 = 0x01;
pub const R2_ACCEL_SMPLRT_1: u8 = 0x10;
pub const R2_ACCEL_SMPLRT_2: u8 = 0x11;
pub const R2_ACCEL_CONFIG: u8 = 0x14;

/* Bank 3 — I2C master (读磁力计) */
pub const R3_I2C_MST_CTRL: u8 = 0x01;
pub const R3_SLV0_ADDR: u8 = 0x03;
pub const R3_SLV0_REG: u8 = 0x04;
pub const R3_SLV0_CTRL: u8 = 0x05;
pub const R3_SLV0_DO: u8 = 0x06;
pub const R3_SLV1_ADDR: u8 = 0x07;
pub const R3_SLV1_REG: u8 = 0x08;
pub const R3_SLV1_CTRL: u8 = 0x09;
/// SLV1 的输出数据寄存器（SLV1 为写事务时，每 sample 把该字节写到
/// 从机寄存器）。官方寄存器表 Bank3：每个 SLV 有独立 DO——
/// SLV0_DO=0x06 / SLV1_DO=0x0A / SLV2_DO=0x0E / SLV3_DO=0x12。
/// 【2026-12-22 修复：旧实现把 CNTL2 的模式字节写进 SLV0_DO(0x06)，
/// SLV1_DO(0x0A) 从未写——SLV1 每 sample 往 AK09916 CNTL2 发的是
/// 0x0A 复位默认值 0x00 = power-down 模式，AK09916 从未进入连续
/// 测量，ST1.DRDY 永不置位、磁数据恒零（磁力计读数全零的根因）。】
pub const R3_SLV1_DO: u8 = 0x0A;
/// SLV4 控制寄存器组（SLV4 是"手工单事务"通道，每次写触发一次
/// 真实传输，官方 eMD 用它做磁力计上电/SRST/单寄存器访问）
pub const R3_SLV4_ADDR: u8 = 0x13;
pub const R3_SLV4_REG: u8 = 0x14;
pub const R3_SLV4_DO: u8 = 0x15;
pub const R3_SLV4_CTRL: u8 = 0x16;
/// Bank3 0x17 = I2C_SLV4_DI（SLV4 读回数据）
pub const R3_SLV4_DI: u8 = 0x17;
/// SLV4_CTRL bit7 = SLV4_EN：写 1 触发一次事务，传输完成硬件自动清零
pub const R3_SLV4_CTRL_EN: u8 = 0x80;
/// MST_STATUS bit5 = SLV4_DONE（事务完成标志，读后自动清除）
pub const R3_MST_STATUS_SLV4_DONE: u8 = 0x20;
/// MST_STATUS bit4 = SLV4_NACK
pub const R3_MST_STATUS_SLV4_NACK: u8 = 0x10;
/// Bank3 0x17 = I2C_SLV4_DI（#53：不是 master 状态；master 状态在
/// Bank0 0x17 = R0_I2C_MST_STATUS）
pub const R3_MST_STATUS: u8 = 0x17;
/// USER_CTRL bit5 = I2C_MST_EN；bit1 = I2C_MST_RST（复位 I2C master
/// 子模块。SparkFun 官方流程：软复位后 AK09916 可能不再应答 master，
/// 需 MST_RST + 重试恢复）
pub const R0_USER_CTRL_I2C_MST_EN: u8 = 0x20;
pub const R0_USER_CTRL_I2C_MST_RST: u8 = 0x02;
/// AK09916 CNTL3 = 软复位（写 0x01 复位 AK09916 自身寄存器）
pub const AK_CNTL3: u8 = 0x32;

/* AK09916 磁力计 */
pub const AK_ADDR: u8 = 0x0C;
pub const AK_ST1: u8 = 0x10;
/// AK09916 WIA1（芯片 ID1 寄存器地址，固定值 0x48）
pub const AK_WIA1: u8 = 0x00;
/// AK09916 WIA2（芯片 ID2 寄存器地址，固定值 0x09）
pub const AK_WIA2: u8 = 0x01;
/// AK09916 CNTL2（测量模式控制）
pub const AK_CNTL2: u8 = 0x31;
/// AK09916 WHO_AM_I (WIA1) 期望值（数据手册固定值）
pub const AK09916_ID: u8 = 0x48;
/// AK09916 WHO_AM_I2 (WIA2) 期望值（数据手册固定值）
pub const AK09916_ID2: u8 = 0x09;

/* ICM20948 Bank0 — I2C master 状态（读磁力计 NACK 检查用）
 *
 * 产品审查 2026-12-21 三审阻断项 2：`I2C_MST_STATUS` **不在 Bank 3**——
 * Bank 3 的 0x13 是 `SLV4_ADDR`。真正的 `I2C_MST_STATUS` 在 **Bank 0
 * 的 0x17**，SLV0 从机 NACK 标志是 **bit0（0x01）**（bit7 是
 * PASS_THROUGH，与 NACK 无关）。该寄存器读后硬件自动清除，不能写。 */
pub const R0_I2C_MST_STATUS: u8 = 0x17;
/// I2C_MST_STATUS bit0：SLV0（AK09916）NACK
pub const I2C_MST_STATUS_SLV0_NACK: u8 = 0x01;

/* Bank 0 数据寄存器 */
pub const R0_ACCEL_XOUT: u8 = 0x2D; // 14 字节: accel(6) + gyro(6) + temp(2)

/* 量程换算 */
pub fn accel_scale_for_range(range_g: i32) -> f32 {
    range_g as f32 * 9.80665 / 32768.0
}

pub fn gyro_scale_for_range(range_dps: i32) -> f32 {
    range_dps as f32 / 32768.0
}

#[inline]
fn to_i16(hi: u8, lo: u8) -> i16 {
    (((hi as u16) << 8) | lo as u16) as i16
}

/// 驱动错误
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IcmError {
    I2c,
    /// WHO_AM_I 不匹配
    BadId(u8),
    /// AK09916 磁力计 WIA1 不匹配
    BadMagId(u8),
    NotReady,
    /// 标定期间机体在动，零偏不可信
    NotStill,
    /// 加速度标定要求水平静置；当前姿态不能当成水平零点
    NotLevel,
}

impl core::fmt::Display for IcmError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            IcmError::I2c => write!(f, "I2C error"),
            IcmError::BadId(id) => write!(f, "WHO_AM_I=0x{:02x}, expected 0x{:02x}", id, ICM20948_ID),
            IcmError::BadMagId(id) => write!(f, "MAG ID=0x{:02x}, expected WIA1=0x{:02x}/WIA2=0x{:02x}", id, AK09916_ID, AK09916_ID2),
            IcmError::NotReady => write!(f, "not ready"),
            IcmError::NotStill => write!(f, "not still"),
            IcmError::NotLevel => write!(f, "not level"),
        }
    }
}

/// 延时回调 — embedded-hal 1.0 已移除 i2c::Operation 的延时语义，
/// 初始化流程需要 ms 级延时，由调用方注入（固件用 delay source，测试用 no-op）
pub trait DelayUs {
    fn delay_us(&mut self, us: u32);
}

/// #63：AK09916 → 机体（加计/陀螺）坐标系的轴向映射。
/// 每项为 (源轴下标, 符号)。ICM-20948 数据手册：磁力计 X 与加计 X
/// 同向，Y、Z 反向 → 默认 `mx' = mx, my' = -my, mz' = -mz`。
/// 以后若板卡上 ICM-20948 的安装方向与手册默认不同，只改本常量
/// （允许换轴和改符号），不在滤波层另做旋转。
pub const MAG_AXIS_MAP: [(usize, f32); 3] = [(0, 1.0), (1, -1.0), (2, -1.0)];

/// 标准重力。加速度水平标定把静止时的 Z 轴目标定在 +1g。
const CALIB_G: f32 = 9.80665;
/// 静止判定：标定窗口内陀螺任一轴峰峰值上限（dps）
const CALIB_GYRO_SPAN_DPS: f32 = 8.0;
/// 静止判定：陀螺任一轴均值绝对值上限（dps）。常值转动峰峰值接近 0，
/// 单靠跨度分不出“静止”和“匀速旋转”。
const CALIB_GYRO_MEAN_MAX_DPS: f32 = 8.0;
/// 静止判定：加速度任一轴峰峰值上限（m/s²）
const CALIB_ACCEL_SPAN: f32 = 1.5;
/// 水平判定：|a| 相对 1g 的允许范围
const CALIB_ACCEL_NORM_MIN: f32 = 0.80 * CALIB_G;
const CALIB_ACCEL_NORM_MAX: f32 = 1.20 * CALIB_G;
/// 水平判定：倾角上限 8°，即水平分量占比 sin(8°)
const CALIB_LEVEL_SIN_MAX: f32 = 0.1392;

/// 标定采样累计：均值 + 各轴峰峰值，用来判断静止。
struct CalibAccum {
    sum: Vec3,
    min: Vec3,
    max: Vec3,
    started: bool,
}

impl CalibAccum {
    fn new() -> Self {
        Self {
            sum: Vec3::ZERO,
            min: Vec3::ZERO,
            max: Vec3::ZERO,
            started: false,
        }
    }

    fn push(&mut self, v: Vec3) {
        self.sum.x += v.x;
        self.sum.y += v.y;
        self.sum.z += v.z;
        if !self.started {
            self.min = v;
            self.max = v;
            self.started = true;
            return;
        }
        if v.x < self.min.x {
            self.min.x = v.x;
        }
        if v.y < self.min.y {
            self.min.y = v.y;
        }
        if v.z < self.min.z {
            self.min.z = v.z;
        }
        if v.x > self.max.x {
            self.max.x = v.x;
        }
        if v.y > self.max.y {
            self.max.y = v.y;
        }
        if v.z > self.max.z {
            self.max.z = v.z;
        }
    }

    fn mean(&self, samples: i32) -> Vec3 {
        let n = samples as f32;
        Vec3::new(self.sum.x / n, self.sum.y / n, self.sum.z / n)
    }

    fn still(&self, span_max: f32) -> bool {
        self.started
            && (self.max.x - self.min.x) <= span_max
            && (self.max.y - self.min.y) <= span_max
            && (self.max.z - self.min.z) <= span_max
    }
}

/// 原始加速度是否接近“水平静置、Z 轴朝上 +1g”。
fn accel_pose_is_level(raw: Vec3) -> bool {
    let norm = sqrtf(raw.x * raw.x + raw.y * raw.y + raw.z * raw.z);
    if norm < CALIB_ACCEL_NORM_MIN || norm > CALIB_ACCEL_NORM_MAX || raw.z <= 0.0 {
        return false;
    }
    let horiz = sqrtf(raw.x * raw.x + raw.y * raw.y);
    (horiz / norm) <= CALIB_LEVEL_SIN_MAX
}

/// 按下标取 Vec3 分量
fn axis_of(v: Vec3, i: usize) -> f32 {
    match i {
        0 => v.x,
        1 => v.y,
        _ => v.z,
    }
}

/// #63：把 AK09916 原始三轴（LSB）映射到机体坐标系（不加偏置）。
pub fn map_mag_axes(raw: Vec3) -> Vec3 {
    Vec3::new(
        MAG_AXIS_MAP[0].1 * axis_of(raw, MAG_AXIS_MAP[0].0),
        MAG_AXIS_MAP[1].1 * axis_of(raw, MAG_AXIS_MAP[1].0),
        MAG_AXIS_MAP[2].1 * axis_of(raw, MAG_AXIS_MAP[2].0),
    )
}

/// ICM20948 驱动
///
/// 器件地址由 `I2cDev` 实现持有（固件里 `HalI2c` 已绑定 `CFG_IMU_I2C_ADDR`），
/// 驱动本身不再重复保存，避免两处地址不一致。
pub struct Icm20948<I2C> {
    i2c: I2C,
    accel_scale: f32,
    gyro_scale: f32,
    gyro_bias: Vec3,
    accel_bias: Vec3,
    /// #63：AK09916 硬铁偏置（LSB，定义在**映射后**的机体坐标系里）。
    /// read() 输出 = map_mag_axes(原始) - mag_offset。
    /// `mag_st1_st2()` 返回的仍是原始状态字节，不受映射/偏置影响。
    mag_offset: Vec3,
    ready: bool,
    /// AK09916 是否在 init 时应答过 master（false = 磁力计缺席，
    /// 磁数据不可信，但六轴照常工作）
    mag_present: bool,
    /// 最后一次 SLV4 事务读到的 MST_STATUS 原始值（诊断用）
    last_mst_status: u8,
    /// 最近一拍 AK09916 ST1（bit0 DRDY）/ ST2（bit3 HOFL 溢出）原始值
    mag_st1: u8,
    mag_st2: u8,
}

impl<I2C> Icm20948<I2C>
where
    I2C: I2cDev,
{
    /// 创建未初始化的驱动（对应 C i2c_open）
    pub fn new(i2c: I2C) -> Self {
        Icm20948 {
            i2c,
            accel_scale: 0.0,
            gyro_scale: 0.0,
            gyro_bias: Vec3::ZERO,
            accel_bias: Vec3::ZERO,
            mag_offset: Vec3::ZERO,
            ready: false,
            mag_present: false,
            last_mst_status: 0,
            mag_st1: 0,
            mag_st2: 0,
        }
    }

    /// 最近一拍 AK09916 ST1（bit0 DRDY）/ ST2（bit3 HOFL）原始值
    pub fn mag_st1_st2(&self) -> (u8, u8) {
        (self.mag_st1, self.mag_st2)
    }

    /// AK09916 是否在 init 时应答过 master
    pub fn mag_present(&self) -> bool {
        self.mag_present
    }

    /// 最后一次 SLV4 事务的 MST_STATUS 原始值（bit5 DONE / bit4 NACK /
    /// bit3 LOST_ARB；0 = 事务始终没完成）
    pub fn last_mst_status(&self) -> u8 {
        self.last_mst_status
    }

    /// 磁力计 master 链路现场诊断（CLI `magtest`）：对 I2C_MST_CTRL 的两种
    /// 取值（0x87 官方 eMD / 0x07 SparkFun）各做一次「复位 master → 使能 →
    /// SLV4 读 AK WIA1」，逐毫秒记录 MST_STATUS。返回每个变体的
    /// USER_CTRL 读回值、状态序列和 EXT_SENS_DATA[0]（读到 0x48 = AK 活着）。
    /// 结束后关 SLV4 并复位 master，不留后台事务。
    /// 磁力计 master 链路现场诊断（CLI `magtest`）：I2C_MST_CTRL 取 SparkFun
    /// 实测值 0x17（CLK=7 | NSR bit4），强制 INT_PIN_CFG.BYPASS_EN=0，对两条
    /// 通路各测一次：① SLV4 手工单事务读 AK WIA1；② SLV0 采样驱动自动读 WIA1
    /// （每个 sample 发一次）。逐毫秒记录 MST_STATUS。同时回读 PWR_MGMT_1/2、
    /// INT_PIN_CFG、INT_STATUS 与 Bank3 SLV4 寄存器组，核对写入是否真正落地。
    /// 返回每个变体的 USER_CTRL 读回值、状态序列和 EXT_SENS_DATA[0]
    /// （0x48 = AK 应答）。结束后关 SLV0/SLV4 并复位 master。
    pub fn magtest(&mut self, delay: &mut impl DelayUs) -> Result<[MagTestResult; 2], IcmError> {
        let mut out = [MagTestResult::default(); 2];
        for (i, use_slv0) in [false, true].iter().enumerate() {
            let r = &mut out[i];
            r.mst_ctrl = 0x17;
            r.slv0_variant = *use_slv0;
            self.select_bank(3)?;
            self.write_reg(R3_I2C_MST_CTRL, 0x17)?;
            // 关掉所有自动事务与 SLV4，保证从干净状态开始
            for reg in [R3_SLV0_CTRL, R3_SLV1_CTRL, 0x0D, 0x11, R3_SLV4_CTRL] {
                self.write_reg(reg, 0x00)?;
            }
            self.select_bank(0)?;
            // 读回电源/中断配置，并强制清 BYPASS_EN（bit1；为 1 时 AUX 总线
            // 直通主控，master 被旁路）
            r.pwr[0] = self.read_reg(R0_PWR_MGMT_1)?;
            r.pwr[1] = self.read_reg(R0_PWR_MGMT_2)?;
            let ipc = self.read_reg(R0_INT_PIN_CFG)?;
            r.int_pin_before = ipc;
            self.write_reg(R0_INT_PIN_CFG, ipc & !0x02)?;
            // 复位 master 后重新使能（有些批次 MST_RST 会连带清 MST_EN）
            let mut uc = self.read_reg(R0_USER_CTRL)?;
            self.write_reg(R0_USER_CTRL, uc | R0_USER_CTRL_I2C_MST_RST)?;
            delay.delay_us(10_000);
            uc = self.read_reg(R0_USER_CTRL)?;
            self.write_reg(R0_USER_CTRL, uc | R0_USER_CTRL_I2C_MST_EN)?;
            delay.delay_us(10_000);
            r.user_ctrl = self.read_reg(R0_USER_CTRL)?;
            // 触发事务
            self.select_bank(3)?;
            if *use_slv0 {
                self.write_reg(R3_SLV0_ADDR, AK_ADDR | 0x80)?; // read
                self.write_reg(R3_SLV0_REG, AK_WIA1)?;
                self.write_reg(R3_SLV0_CTRL, 0x80 | 1)?; // EN, 1 byte
            } else {
                self.write_reg(R3_SLV4_ADDR, AK_ADDR | 0x80)?;
                self.write_reg(R3_SLV4_REG, AK_WIA1)?;
                self.write_reg(R3_SLV4_CTRL, R3_SLV4_CTRL_EN)?;
            }
            self.select_bank(0)?;
            for s in r.status.iter_mut() {
                delay.delay_us(1_000);
                *s = self.read_reg(R0_I2C_MST_STATUS)?;
            }
            r.ext0 = self.read_reg(R3_EXT_SENS_DATA)?;
            r.int_status = self.read_reg(R0_INT_STATUS)?;
            // 回读 Bank3：核对 SLV4 寄存器写入是否落地 + SLV0/SLV4_EN 是否被取走
            self.select_bank(3)?;
            let mut b3 = [0xFFu8; 5];
            if self.read_regs(R3_SLV4_ADDR, &mut b3).is_ok() {
                r.b3_slv4 = b3;
            }
            r.slv4_ctrl_after = r.b3_slv4[3];
            r.slv4_di = r.b3_slv4[4];
            r.slv0_ctrl_after = self.read_reg(R3_SLV0_CTRL)?;
            // 收尾：关 SLV0/SLV4、复位 master，避免后台事务
            self.write_reg(R3_SLV0_CTRL, 0x00)?;
            self.write_reg(R3_SLV4_CTRL, 0x00)?;
            self.select_bank(0)?;
            let uc = self.read_reg(R0_USER_CTRL)?;
            self.write_reg(R0_USER_CTRL, uc | R0_USER_CTRL_I2C_MST_RST)?;
        }
        self.select_bank(0)?;
        Ok(out)
    }

    fn write_reg(&mut self, reg: u8, val: u8) -> Result<(), IcmError> {
        self.i2c.write_reg(reg, val).map_err(|_| IcmError::I2c)
    }

    pub fn read_reg(&mut self, reg: u8) -> Result<u8, IcmError> {
        let mut buf = [0u8; 1];
        self.read_regs(reg, &mut buf)?;
        Ok(buf[0])
    }

    fn read_regs(&mut self, reg: u8, buf: &mut [u8]) -> Result<(), IcmError> {
        self.i2c.read_regs(reg, buf).map_err(|_| IcmError::I2c)
    }

    /// select_bank — 写 BANK_SEL 寄存器 (bank<<4)
    pub fn select_bank(&mut self, bank: u8) -> Result<(), IcmError> {
        self.write_reg(R0_BANK_SEL, (bank << 4) & 0xF0)
    }

    /* ---- SLV1 单次写（复位 AK09916）----
     * 【2026-12-23 实测】本板 SLV4 手工单事务从不被 master 取走，所有对
     * AK09916 的访问一律走采样驱动的 SLV0（读）/SLV1（写）：配置后等
     * ≥1 个 sample 周期，由硬件在每个 sample 自动完成一次事务。 */

    /// SLV1 单次写 AK09916 一个寄存器（CNTL3=1 软复位）。写完关 SLV1。
    fn ak09916_reset_via_slv1(&mut self, delay: &mut impl DelayUs) {
        let cfg = self
            .select_bank(3)
            .and_then(|()| self.write_reg(R3_SLV1_ADDR, AK_ADDR)) // write
            .and_then(|()| self.write_reg(R3_SLV1_REG, AK_CNTL3))
            .and_then(|()| self.write_reg(R3_SLV1_DO, 0x01))
            .and_then(|()| self.write_reg(R3_SLV1_CTRL, 0x81)); // 1 byte, enable
        if cfg.is_ok() {
            // 等 ≥1 个 sample 让事务真正发出（400Hz 采样 → 2.5ms，留裕量）
            delay.delay_us(10_000);
            let _ = self.write_reg(R3_SLV1_CTRL, 0x00);
        }
    }

    /// SLV0 读 AK09916 WIA1/WIA2 并核对（init 用，可重试）。

    /// 对应 C `icm_init` — 软复位 → ID 校验 → Bank2 配置 → Bank3 磁力计 → 启用
    pub fn init(
        &mut self,
        delay: &mut impl DelayUs,
        sample_rate_hz: u16,
        accel_range_g: i32,
        gyro_range_dps: i32,
    ) -> Result<(), IcmError> {
        if self.ready {
            return Ok(());
        }

        /* 1. 软复位 + 唤醒 (CLKSEL=PLL) */
        self.select_bank(0)?;
        self.write_reg(R0_PWR_MGMT_1, 0x80)?; // DEVICE_RESET
        delay.delay_us(50_000);
        self.write_reg(R0_PWR_MGMT_1, 0x01)?; // CLKSEL=PLL
        delay.delay_us(50_000);

        /* 2. 检查 ID */
        let id = self.read_reg(R0_WHO_AM_I)?;
        if id != ICM20948_ID {
            return Err(IcmError::BadId(id));
        }

        /* 3. Bank 2: 传感器配置 */
        self.select_bank(2)?;

        let a_div = (1125.0 / sample_rate_hz as f32) as u16 - 1;
        self.write_reg(R2_ACCEL_SMPLRT_1, ((a_div >> 8) & 0xFF) as u8)?;
        self.write_reg(R2_ACCEL_SMPLRT_2, (a_div & 0xFF) as u8)?;

        let a_fs: u8 = if accel_range_g <= 2 {
            0
        } else if accel_range_g <= 4 {
            1
        } else if accel_range_g <= 8 {
            2
        } else {
            3
        };
        self.write_reg(R2_ACCEL_CONFIG, (a_fs << 1) | 0x01)?;
        self.accel_scale = accel_scale_for_range(accel_range_g);

        let g_div = (1100.0 / sample_rate_hz as f32) as u8 - 1;
        self.write_reg(R2_GYRO_SMPLRT_DIV, g_div)?;

        let g_fs: u8 = if gyro_range_dps <= 250 {
            0
        } else if gyro_range_dps <= 500 {
            1
        } else if gyro_range_dps <= 1000 {
            2
        } else {
            3
        };
        self.write_reg(R2_GYRO_CONFIG_1, (g_fs << 1) | 0x01)?;
        self.gyro_scale = gyro_scale_for_range(gyro_range_dps);

        /* 4. 磁力计 (AK09916 经 ICM 的 I2C master)
         *
         * 【2026-12-23 上板实测修正】GY-ICM20948V2 模块上 SLV4 手工单事务
         * 从不被 master 取走（两块模块一致：SLV4_EN 永不清零、MST_STATUS
         * 恒 0），而 SLV0 采样驱动事务能稳定读回 WIA1=0x48。因此全部改走
         * 采样驱动通道：
         *   a. MST_CTRL=0x17（SparkFun 实测值，CLK=7 | NSR）→
         *   b. USER_CTRL 置 I2C_MST_EN →
         *   c. SLV1 单次写 CNTL3=1 软复位 AK09916 →
         *   d. SLV0 读 WIA1/WIA2 核对 0x48/0x09，失败则 I2C_MST_RST
         *      复位 master 后重试 →
         *   e. 恢复 SLV0 读 ST1 起 9 字节 + SLV1 每 sample 写 CNTL2。 */
        self.select_bank(3)?;
        self.write_reg(R3_I2C_MST_CTRL, 0x17)?;
        // 先停掉自动通道，配置期间不应有后台事务
        self.write_reg(R3_SLV0_CTRL, 0x00)?;
        self.write_reg(R3_SLV1_CTRL, 0x00)?;

        // b. USER_CTRL：读改写只置 I2C_MST_EN（官方不整字节盲写，
        //    避免 DMP/其他位被误清）
        self.select_bank(0)?;
        let uc = self.read_reg(R0_USER_CTRL)?;
        self.write_reg(R0_USER_CTRL, uc | R0_USER_CTRL_I2C_MST_EN)?;
        delay.delay_us(50_000);

        // c+d. SLV1 复位 AK09916 → SLV0 读 WIA 核对（带 MST_RST 重试）
        let mut mag_up = false;
        for _attempt in 0..3 {
            self.ak09916_reset_via_slv1(delay);
            // 复位后等 AK09916 自己起来
            delay.delay_us(10_000);
            if let Ok(ids) = self.probe_mag_id(delay) {
                if ids == [AK09916_ID, AK09916_ID2] {
                    mag_up = true;
                    break;
                }
            }
            // 官方恢复路径：ICM 软复位后 AK 可能停止应答 master →
            // I2C_MST_RST 复位 master 子模块后重试
            self.select_bank(0)?;
            let uc = self.read_reg(R0_USER_CTRL)?;
            self.write_reg(R0_USER_CTRL, uc | R0_USER_CTRL_I2C_MST_RST)?;
            delay.delay_us(10_000);
            // MST_RST 是自清位，重新置上 I2C_MST_EN（有些批次 MST_RST
            // 会连带清掉 MST_EN）
            self.write_reg(R0_USER_CTRL, uc | R0_USER_CTRL_I2C_MST_EN)?;
            delay.delay_us(10_000);
        }
        if !mag_up {
            // 磁力计缺席不阻断启动：六轴照常工作，磁数据标记为不可用。
            // 失败原因看 last_mst_status（bit0 NACK=AK 不应答 / 0=没读到 ID）。
            // 自动通道保持关闭，避免 SLV0 在后台持续对 AK 发 NACK 事务
            self.select_bank(3)?;
            self.write_reg(R3_SLV0_CTRL, 0x00)?;
            self.write_reg(R3_SLV1_CTRL, 0x00)?;
            self.select_bank(0)?;
            self.mag_present = false;
        } else {
            self.mag_present = true;
            // e. 常规自动事务配置（SLV0 读 ST1..ST2；SLV1 单次写 CNTL2）
            self.restore_mag_config(delay)?;
        }

        /* 5. Bank 0: 启用 */
        self.select_bank(0)?;
        delay.delay_us(10_000);
        self.write_reg(R0_PWR_MGMT_2, 0x00)?; // 唤醒所有传感器

        self.ready = true;
        Ok(())
    }

    /// 对应 C `icm_read` — 读 14B accel/gyro/temp + 9B 磁力计 (经 EXT_SENS_DATA)
    pub fn read(&mut self, out: &mut ImuSample) -> Result<(), IcmError> {
        if !self.ready {
            return Err(IcmError::NotReady);
        }

        let mut raw = [0u8; 14];
        /* Bank 0 已在 init 结束时选定, 无需重复 select_bank(0) */
        self.read_regs(R0_ACCEL_XOUT, &mut raw)?;

        out.accel.x = to_i16(raw[0], raw[1]) as f32 * self.accel_scale - self.accel_bias.x;
        out.accel.y = to_i16(raw[2], raw[3]) as f32 * self.accel_scale - self.accel_bias.y;
        out.accel.z = to_i16(raw[4], raw[5]) as f32 * self.accel_scale - self.accel_bias.z;

        out.gyro.x = to_i16(raw[6], raw[7]) as f32 * self.gyro_scale - self.gyro_bias.x;
        out.gyro.y = to_i16(raw[8], raw[9]) as f32 * self.gyro_scale - self.gyro_bias.y;
        out.gyro.z = to_i16(raw[10], raw[11]) as f32 * self.gyro_scale - self.gyro_bias.z;

        out.temperature = to_i16(raw[12], raw[13]) as f32 / 333.87 + 21.0;

        /* 磁力计：SLV0 从 AK09916 ST1(0x10) 起读 9 字节，
         * EXT_SENS_DATA[0..9] = [ST1, HXL, HXH, HYL, HYH, HZL, HZH, TMPS, ST2]
         * 【2026-12-23 上板实测修正】旧实现把 [0] 当 HXL，整体错位一字节
         * （读出来是 (HXL<<8|ST1) 这种垃圾值，模长恒超范围被融合层拒绝）。
         * AK09916 数据寄存器为小端：高字节在 +1。 */
        let mut mag = [0u8; 9];
        if self.read_regs(R3_EXT_SENS_DATA, &mut mag).is_ok() {
            self.mag_st1 = mag[0];
            self.mag_st2 = mag[8];
            // #63：先小端拼出 AK09916 原始三轴，经 map_mag_axes 映射到
            // 机体坐标系，再减去硬铁偏置（偏置定义在映射后坐标系）。
            let raw_mag = Vec3::new(
                to_i16(mag[2], mag[1]) as f32, // HXH,HXL
                to_i16(mag[4], mag[3]) as f32, // HYH,HYL
                to_i16(mag[6], mag[5]) as f32, // HZH,HZL
            );
            let mapped = map_mag_axes(raw_mag);
            out.mag.x = mapped.x - self.mag_offset.x;
            out.mag.y = mapped.y - self.mag_offset.y;
            out.mag.z = mapped.z - self.mag_offset.z;
        }

        Ok(())
    }

    /// 陀螺零偏：任意姿态均可，但必须静止。
    /// 累计的是扣偏前的原始角速度；重复标定不会把已保存零偏再叠一次。
    pub fn calibrate_gyro(
        &mut self,
        samples: i32,
        delay: &mut impl DelayUs,
    ) -> Result<(), IcmError> {
        if !self.ready {
            return Err(IcmError::NotReady);
        }
        if samples <= 0 {
            return Err(IcmError::NotStill);
        }
        let mut gyro = CalibAccum::new();
        let mut accel = CalibAccum::new();
        let mut sample = ImuSample::default();
        for _ in 0..samples {
            self.read(&mut sample)?;
            gyro.push(Vec3::new(
                sample.gyro.x + self.gyro_bias.x,
                sample.gyro.y + self.gyro_bias.y,
                sample.gyro.z + self.gyro_bias.z,
            ));
            accel.push(Vec3::new(
                sample.accel.x + self.accel_bias.x,
                sample.accel.y + self.accel_bias.y,
                sample.accel.z + self.accel_bias.z,
            ));
            delay.delay_us(5000);
        }
        if !gyro.still(CALIB_GYRO_SPAN_DPS) || !accel.still(CALIB_ACCEL_SPAN) {
            return Err(IcmError::NotStill);
        }
        let mean = gyro.mean(samples);
        if fabsf(mean.x) > CALIB_GYRO_MEAN_MAX_DPS
            || fabsf(mean.y) > CALIB_GYRO_MEAN_MAX_DPS
            || fabsf(mean.z) > CALIB_GYRO_MEAN_MAX_DPS
        {
            return Err(IcmError::NotStill);
        }
        self.gyro_bias = mean;
        Ok(())
    }

    /// 加速度零偏：必须静止且水平（Z≈+1g，X/Y≈0）。
    /// 单姿态无法区分“零偏”和“倾斜”，斜躺时拒绝写入，避免把重力分量存成 bias。
    pub fn calibrate_accel(
        &mut self,
        samples: i32,
        delay: &mut impl DelayUs,
    ) -> Result<(), IcmError> {
        if !self.ready {
            return Err(IcmError::NotReady);
        }
        if samples <= 0 {
            return Err(IcmError::NotStill);
        }
        let mut gyro = CalibAccum::new();
        let mut accel = CalibAccum::new();
        let mut sample = ImuSample::default();
        for _ in 0..samples {
            self.read(&mut sample)?;
            gyro.push(Vec3::new(
                sample.gyro.x + self.gyro_bias.x,
                sample.gyro.y + self.gyro_bias.y,
                sample.gyro.z + self.gyro_bias.z,
            ));
            accel.push(Vec3::new(
                sample.accel.x + self.accel_bias.x,
                sample.accel.y + self.accel_bias.y,
                sample.accel.z + self.accel_bias.z,
            ));
            delay.delay_us(5000);
        }
        if !gyro.still(CALIB_GYRO_SPAN_DPS) || !accel.still(CALIB_ACCEL_SPAN) {
            return Err(IcmError::NotStill);
        }
        let raw_mean = accel.mean(samples);
        if !accel_pose_is_level(raw_mean) {
            return Err(IcmError::NotLevel);
        }
        /* 理想: 水平静止 Z=+1g (9.80665 m/s²) */
        self.accel_bias = Vec3::new(raw_mean.x, raw_mean.y, raw_mean.z - CALIB_G);
        Ok(())
    }

    pub fn set_gyro_bias(&mut self, bias: &Vec3) {
        self.gyro_bias = *bias;
    }
    pub fn gyro_bias(&self) -> Vec3 {
        self.gyro_bias
    }
    pub fn set_accel_bias(&mut self, bias: &Vec3) {
        self.accel_bias = *bias;
    }
    pub fn accel_bias(&self) -> Vec3 {
        self.accel_bias
    }

    /// #63：设置磁硬铁偏置（LSB，机体坐标系，即映射后坐标系）
    pub fn set_mag_offset(&mut self, offset: &Vec3) {
        self.mag_offset = *offset;
    }
    /// #63：当前磁硬铁偏置（LSB，机体坐标系）
    pub fn mag_offset(&self) -> Vec3 {
        self.mag_offset
    }

    /// 对应 C `icm_self_test` — 读 WHO_AM_I 校验
    pub fn self_test(&mut self) -> Result<(), IcmError> {
        self.select_bank(0)?;
        let id = self.read_reg(R0_WHO_AM_I)?;
        if id == ICM20948_ID {
            Ok(())
        } else {
            Err(IcmError::BadId(id))
        }
    }

    /// 读取 AK09916 磁力计 ID（产品审查 2026-12-21：启动时必须读芯片 ID
    /// 核对，原来只配置没读）。经 ICM20948 Bank3 的 I2C master：临时把
    /// SLV0 指向 AK09916 的 WIA1(0x00，固定 0x48)/WIA2(0x01，固定 0x09)
    /// 逐个读回 EXT_SENS_DATA(0x3B) 首字节核对，然后恢复常规数据读取
    /// 配置（SLV0 读 ST1+9B）。
    ///
    /// 数据手册寄存器表（AK09916）：
    ///   0x00 = WIA1 = 0x48, 0x01 = WIA2 = 0x09
    /// （2026-12-21 二审修正：旧实现把 WIA1 写成 0x01——实际读到的是
    /// WIA2=0x09，核对 0x48 永远失败，正常板子也会启动失败。）
    ///
    /// NACK 检查（产品审查 2026-12-21 三审阻断项 2）：读 **Bank 0 的
    /// I2C_MST_STATUS(0x17) bit0（SLV0_NACK）**——旧实现读 Bank3 的
    /// 0x13（那是 SLV4_ADDR）并看 bit7（PASS_THROUGH），既读错寄存器
    /// 又看错位。该寄存器读后硬件自动清除，因此不写任何清除值。
    ///
    /// 三审非阻塞建议（2026-12-21）：探测中途出错时也必须把 SLV0 恢复成
    /// 常规"读 ST1 起 9 字节"配置并切回 Bank 0——旧实现出错直接 `return`，
    /// SLV0 停在 1 字节的 ID 探测配置且 bank 还在 3，后续 `read()` 读到的
    /// 磁力计数据是错的。启动自检失败即停机，实际不影响；但运行中若调用
    /// 它就必须留总线在可用状态，所以这里做成"无条件恢复"。
    pub fn read_mag_id(&mut self, delay: &mut impl DelayUs) -> Result<[u8; 2], IcmError> {
        let probe = self.probe_mag_id(delay);
        // 无条件恢复常规磁力计配置（成功失败都做）。
        let restored = self.restore_mag_config(delay);
        match probe {
            // 探测错误优先返回（比恢复错误信息量更大）
            Err(e) => Err(e),
            Ok(ids) => restored.map(|()| ids),
        }
    }

    /// ID 探测的内层：只做 WIA1/WIA2 读取与 NACK 核对，不负责恢复配置。
    fn probe_mag_id(&mut self, delay: &mut impl DelayUs) -> Result<[u8; 2], IcmError> {
        self.select_bank(3)?;
        // 暂时停掉 SLV0/SLV1 自动读取，避免和配置过程打架
        self.write_reg(R3_SLV0_CTRL, 0x00)?;
        self.write_reg(R3_SLV1_CTRL, 0x00)?;
        let mut ids = [0u8; 2];
        // SLV0 依次读 WIA1(0x00)、WIA2(0x01) 各 1 字节
        for (i, reg) in [AK_WIA1, AK_WIA2].iter().enumerate() {
            self.select_bank(3)?;
            self.write_reg(R3_SLV0_ADDR, AK_ADDR | 0x80)?;
            self.write_reg(R3_SLV0_REG, *reg)?;
            self.write_reg(R3_SLV0_CTRL, 0x81)?; // 1 byte, enable
            // 等 ≥1 个 sample 让 SLV0 事务真正发出（实测 1ms 偶尔还没更新）
            delay.delay_us(10_000);
            self.select_bank(0)?;
            ids[i] = self.read_reg(R3_EXT_SENS_DATA)?;
            // NACK 检查：Bank0 0x17 bit0 = SLV0（AK09916）NACK
            // （读后自动清除，不需要写）
            let st = self.read_reg(R0_I2C_MST_STATUS)?;
            self.last_mst_status = st;
            if st & I2C_MST_STATUS_SLV0_NACK != 0 {
                return Err(IcmError::I2c);
            }
        }
        Ok(ids)
    }

    /// 恢复 init 里的常规磁力计配置（Bank3 的 SLV0 读 ST1 起 9 字节），
    /// 结束时切回 Bank 0（`read()` 依赖 bank 0 已选定）。
    ///
    /// 【2026-12-23 上板实测修正】AK09916 的连续测量模式由 SLV1 **只写一次**
    /// CNTL2，然后关掉 SLV1。旧实现让 SLV1 每个采样周期（400Hz）都重写
    /// CNTL2，测量每 2.5ms 被重启一次、永远完不成（100Hz 模式一轮 ~10ms），
    /// 表现为 ST1.DRDY 恒 0、读数冻结被融合层判 stale。
    fn restore_mag_config(&mut self, delay: &mut impl DelayUs) -> Result<(), IcmError> {
        self.select_bank(3)?;
        self.write_reg(R3_SLV0_CTRL, 0x00)?;
        self.write_reg(R3_SLV0_ADDR, AK_ADDR | 0x80)?;
        self.write_reg(R3_SLV0_REG, AK_ST1)?;
        self.write_reg(R3_SLV0_CTRL, 0x89)?; // 9 bytes, enable
        // SLV1 单次写 CNTL2=连续测量模式 2（100Hz）：等 ≥1 个采样周期
        // 让事务发出，再关 SLV1。模式字节必须进 SLV1 自己的 DO(0x0A)。
        self.write_reg(R3_SLV1_ADDR, AK_ADDR)?;
        self.write_reg(R3_SLV1_REG, AK_CNTL2)?;
        self.write_reg(R3_SLV1_DO, 0x02)?;
        self.write_reg(R3_SLV1_CTRL, 0x81)?; // 1 byte, enable
        delay.delay_us(10_000);
        self.write_reg(R3_SLV1_CTRL, 0x00)?;
        self.select_bank(0)?;
        Ok(())
    }

    /// 读取并核对 AK09916 磁力计 ID（启动自检用）：
    /// WIA1(0x00)=0x48 且 WIA2(0x01)=0x09（数据手册固定值）
    pub fn verify_mag_id(&mut self, delay: &mut impl DelayUs) -> Result<(), IcmError> {
        let ids = self.read_mag_id(delay)?;
        if ids[0] != AK09916_ID {
            return Err(IcmError::BadMagId(ids[0]));
        }
        if ids[1] != AK09916_ID2 {
            return Err(IcmError::BadMagId(ids[1]));
        }
        Ok(())
    }

    pub fn is_ready(&self) -> bool {
        self.ready
    }

    /// 临时借用底层 I2C 总线 — 用于 CLI `scan` 等总线级诊断
    pub fn i2c_mut(&mut self) -> &mut I2C {
        &mut self.i2c
    }

    /// 磁力计/ICM master 诊断快照（init 后调用）。
    /// #53 修正：master 状态 I2C_MST_STATUS 在 **Bank 0** 的 0x17（读后
    /// 自动清零，日志含义按「上次读取以来」理解）；SLV0/SLV1 配置和
    /// I2C_MST_CTRL 在 Bank 3。旧版切到 Bank 3 后读 0x17，读到的是
    /// I2C_SLV4_DI，不是 NACK 状态。读取顺序：
    ///   1. Bank 0：EXT_SENS_DATA（AK ST1/HXL/HXH）+ I2C_MST_STATUS；
    ///   2. 切 Bank 3 读 SLV0/SLV1 配置与 I2C_MST_CTRL；
    ///   3. 切回 Bank 0——失败重试一次，仍失败置 `bank_restore_failed`
    ///      （`read()` 依赖 Bank 0 已选定，这个标志必须体现在日志里）。
    /// 不修改任何寄存器，不影响正常的磁力计转发。各字段读不到时填 0xFF。
    pub fn mag_diag(&mut self) -> MagDiag {
        let mut d = MagDiag {
            ext_st1: 0xFF,
            ext_x: [0xFF, 0xFF],
            mst_status: 0xFF,
            slv0_addr: 0xFF,
            slv0_reg: 0xFF,
            slv0_ctrl: 0xFF,
            slv1_ctrl: 0xFF,
            slv1_do: 0xFF,
            master_ctrl: 0xFF,
            bank_restore_failed: false,
        };
        // Bank 0：先确认停在 Bank 0 再读 EXT_SENS_DATA 与 master 状态
        // （I2C_MST_STATUS 读后自动清零，这里读到的是上次读取以来的状态）。
        if self.select_bank(0).is_ok() {
            let mut tmp = [0u8; 3];
            if self.read_regs(R3_EXT_SENS_DATA, &mut tmp).is_ok() {
                d.ext_st1 = tmp[0];
                d.ext_x = [tmp[1], tmp[2]];
            }
            if let Ok(v) = self.read_reg(R0_I2C_MST_STATUS) {
                d.mst_status = v;
            }
        }
        // 切 Bank 3 读 master/从机配置，读完必须切回 Bank 0
        if self.select_bank(3).is_ok() {
            if let Ok(v) = self.read_reg(R3_SLV0_ADDR) {
                d.slv0_addr = v;
            }
            if let Ok(v) = self.read_reg(R3_SLV0_REG) {
                d.slv0_reg = v;
            }
            if let Ok(v) = self.read_reg(R3_SLV0_CTRL) {
                d.slv0_ctrl = v;
            }
            if let Ok(v) = self.read_reg(R3_SLV1_CTRL) {
                d.slv1_ctrl = v;
            }
            if let Ok(v) = self.read_reg(R3_SLV1_DO) {
                d.slv1_do = v;
            }
            if let Ok(v) = self.read_reg(R3_I2C_MST_CTRL) {
                d.master_ctrl = v;
            }
        }
        // 切回 Bank 0：失败重试一次，仍失败置错误标志（后续 read() 会
        // 读错寄存器，固件日志要体现 bank_err）
        if self.select_bank(0).is_err() && self.select_bank(0).is_err() {
            d.bank_restore_failed = true;
        }
        d
    }
}

/// `magtest` 单个变体的读回（见 `Icm20948::magtest`）
#[derive(Debug, Clone, Copy, Default)]
pub struct MagTestResult {
    /// 本次用的 I2C_MST_CTRL 值
    pub mst_ctrl: u8,
    /// false = SLV4 单事务变体；true = SLV0 采样驱动变体
    pub slv0_variant: bool,
    /// 触发前 USER_CTRL 读回值（bit5 必须为 1 = I2C_MST_EN）
    pub user_ctrl: u8,
    /// 触发后逐毫秒 MST_STATUS（bit5 SLV4_DONE / bit4 SLV4_NACK /
    /// bit0 SLV0 NACK）
    pub status: [u8; 10],
    /// EXT_SENS_DATA[0]：读回的 AK WIA1，0x48 = AK 应答
    pub ext0: u8,
    /// 触发后 SLV4_CTRL 读回：0x00 = master 已接走事务；0x80 = 没接走
    pub slv4_ctrl_after: u8,
    /// 触发后 SLV4_DI 读回
    pub slv4_di: u8,
    /// 触发后 SLV0_CTRL 读回（SLV0 变体应保持 0x81）
    pub slv0_ctrl_after: u8,
    /// [PWR_MGMT_1, PWR_MGMT_2] 读回
    pub pwr: [u8; 2],
    /// 触发前 INT_PIN_CFG 读回（bit1 = BYPASS_EN）
    pub int_pin_before: u8,
    /// 触发后 INT_STATUS 读回（bit0 .. bit3 = 各轴数据就绪）
    pub int_status: u8,
    /// Bank3 0x13..0x17 读回：[SLV4_ADDR, SLV4_REG, SLV4_DO, SLV4_CTRL, SLV4_DI]
    /// （0xFF = 读失败）
    pub b3_slv4: [u8; 5],
}

/// `mag_diag` 读回的寄存器快照（0xFF = 该寄存器读失败）
#[derive(Debug, Clone, Copy, Default)]
pub struct MagDiag {
    /// EXT_SENS_DATA[0] (AK ST1)
    pub ext_st1: u8,
    /// EXT_SENS_DATA[1..2] (AK HXL/HXH)
    pub ext_x: [u8; 2],
    /// Bank 0 I2C_MST_STATUS (#53 修正，原误读 Bank3 0x17=I2C_SLV4_DI)：
    /// bit0=SLV0 NACK、bit3=master 丢失等；读后自动清零，含义按
    /// 「上次读取以来」理解
    pub mst_status: u8,
    /// SLV0_ADDR (应 0x8C: 0x0C|读)
    pub slv0_addr: u8,
    /// SLV0_REG (应 0x10)
    pub slv0_reg: u8,
    /// SLV0_CTRL (应 0x89: 使能+9B)
    pub slv0_ctrl: u8,
    /// SLV1_CTRL (应 0x81: 使能+1B)
    pub slv1_ctrl: u8,
    /// SLV1_DO (应 0x02: CNTL2 连续测量模式 2；0x00 = 磁力计没被点亮)
    pub slv1_do: u8,
    /// I2C_MST_CTRL (应 0x87: CLK=7|P_NSR=1)
    pub master_ctrl: u8,
    /// #53：mag_diag 结束时切回 Bank 0 失败（重试一次仍失败）——后续
    /// read() 会读错寄存器，固件日志要体现 bank_err=1
    pub bank_restore_failed: bool,
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::cell::{Cell, RefCell};
    use std::collections::BTreeMap;
    use std::vec::Vec;

    /* ---------- Mock I2C: 按 (bank, reg) 寻址, 写 0x7F 切 bank — 模拟真实芯片 ---------- */

    /// mock 注入读失败用的错误类型（NACK 单测）
    struct MockFail;
    struct MockI2c {
        bank: Cell<u8>,
        regs: RefCell<BTreeMap<(u8, u8), u8>>,
        log: RefCell<Vec<(u8, u8, u8)>>, // (bank, reg, val) 写操作
        /// 读操作日志 (bank, reg)——核对 NACK 状态确实从 Bank0 0x17 读
        read_log: RefCell<Vec<(u8, u8)>>,
        /// read_regs 失败注入（模拟 NACK/I2C 错误路径单测）
        fail_next_read: Cell<bool>,
        /// write_reg 失败注入（#53：mag_diag 切回 Bank0 失败单测）——
        /// 接下来 N 次「写 R0_BANK_SEL 切到 Bank 0」的写操作失败
        fail_bank0_select: Cell<u8>,
        /// Bank3 最近写入的 SLV0_REG（决定 EXT_SENS_DATA 读到哪个寄存器的值）
        slv0_reg: Cell<u8>,
        /// 按 SLV0_REG 映射的外设寄存器值：模拟 ICM 经 I2C master 把
        /// AK09916 指定寄存器搬到 EXT_SENS_DATA（产品审查 2026-12-21
        /// 三审阻断项 3：原 mock 单值寄存器让 WIA1/WIA2 两次读同值，
    /// 成功路径断言不了）
        ext_by_slv_reg: RefCell<BTreeMap<u8, u8>>,
        /// SLV0 事务应答模拟：>0 = 接下来这么多事务 NACK（模拟 AK
        /// 停止应答），每用掉一次减一；归零后恢复应答
        slv0_nack_left: Cell<u32>,
        /// 最近一次 SLV0 事务是否 NACK（NACK 时 EXT_SENS_DATA 不更新）
        slv0_last_nack: Cell<bool>,
        /// SLV0 事务是否曾成功过（init 重试环退出判据用）
        slv0_ever_ok: Cell<bool>,
    }

    impl Default for MockI2c {
        fn default() -> Self {
            MockI2c {
                bank: Cell::new(0),
                regs: RefCell::new(BTreeMap::new()),
                log: RefCell::new(Vec::new()),
                read_log: RefCell::new(Vec::new()),
                fail_next_read: Cell::new(false),
                fail_bank0_select: Cell::new(0),
                slv0_reg: Cell::new(0),
                ext_by_slv_reg: RefCell::new(BTreeMap::new()),
                // 默认模拟"AK09916 在 master 后面正常应答"——绝大多数
                // 用例走 init 成功路径；NACK 用例显式 set 次数。
                slv0_nack_left: Cell::new(0),
                slv0_last_nack: Cell::new(false),
                slv0_ever_ok: Cell::new(false),
            }
        }
    }

    impl I2cDev for MockI2c {
        type Error = MockFail;
        fn write_reg(&mut self, reg: u8, val: u8) -> Result<(), Self::Error> {
            // #53 单测注入：切到 Bank 0 的写失败 N 次
            if reg == R0_BANK_SEL
                && (val >> 4) & 0x0F == 0
                && self.fail_bank0_select.get() > 0
            {
                self.fail_bank0_select.set(self.fail_bank0_select.get() - 1);
                return Err(MockFail);
            }
            if reg == R0_BANK_SEL {
                self.bank.set((val >> 4) & 0x0F);
            }
            if self.bank.get() == 3 && reg == R3_SLV0_REG {
                self.slv0_reg.set(val);
            }
            if self.bank.get() == 3 && reg == R3_SLV0_CTRL && val & 0x80 != 0 {
                // 模拟硬件（采样驱动事务）：SLV0 使能后每个 sample 读一次；
                // 前 slv0_nack_left 次事务 NACK（模拟 AK 停止应答），
                // 之后恢复应答并把 AK 寄存器值放到 EXT_SENS_DATA[0]
                let nack = self.slv0_nack_left.get() > 0;
                self.slv0_last_nack.set(nack);
                if nack {
                    self.slv0_nack_left.set(self.slv0_nack_left.get().saturating_sub(1));
                } else {
                    self.slv0_ever_ok.set(true);
                }
                self.regs.borrow_mut().insert(
                    (0, R0_I2C_MST_STATUS),
                    if nack { I2C_MST_STATUS_SLV0_NACK } else { 0 },
                );
            }
            self.log.borrow_mut().push((self.bank.get(), reg, val));
            self.regs.borrow_mut().insert((self.bank.get(), reg), val);
            Ok(())
        }
        fn read_regs(&mut self, reg: u8, buf: &mut [u8]) -> Result<(), Self::Error> {
            if self.fail_next_read.replace(false) {
                return Err(MockFail);
            }
            let bank = self.bank.get();
            self.read_log.borrow_mut().push((bank, reg));
            let regs = self.regs.borrow();
            for (i, b) in buf.iter_mut().enumerate() {
                if i == 0 && bank == 0 && reg == R3_EXT_SENS_DATA && !self.slv0_last_nack.get() {
                    // EXT_SENS_DATA 首字节 = SLV0 当前指向的 AK09916 寄存器值
                    if let Some(v) = self.ext_by_slv_reg.borrow().get(&self.slv0_reg.get()) {
                        *b = *v;
                        continue;
                    }
                }
                *b = regs.get(&(bank, reg.wrapping_add(i as u8))).copied().unwrap_or(0);
            }
            Ok(())
        }
    }

    struct NoDelay;
    impl DelayUs for NoDelay {
        fn delay_us(&mut self, _us: u32) {}
    }

    /// 默认 mock：ICM 应答 + AK09916 经 SLV0 正常应答（WIA1/WIA2 正确）
    fn mock_with_id() -> MockI2c {
        let m = MockI2c::default();
        m.regs.borrow_mut().insert((0, R0_WHO_AM_I), ICM20948_ID);
        m.ext_by_slv_reg.borrow_mut().insert(AK_WIA1, AK09916_ID);
        m.ext_by_slv_reg.borrow_mut().insert(AK_WIA2, AK09916_ID2);
        m
    }

    /// 注入 Bank0 数据寄存器 (从 ACCEL_XOUT_H 开始 14 字节)
    fn inject_data(icm: &MockI2c, off: usize, hi: u8, lo: u8) {
        let mut regs = icm.regs.borrow_mut();
        regs.insert((0, R0_ACCEL_XOUT + off as u8), hi);
        regs.insert((0, R0_ACCEL_XOUT + off as u8 + 1), lo);
    }

    #[test]
    fn init_flow_registers() {
        let mut icm = Icm20948::new(mock_with_id());
        assert!(icm.init(&mut NoDelay, 400, 8, 1000).is_ok());
        assert!(icm.is_ready());

        let log = icm.i2c.log.borrow().clone();
        let find = |bank: u8, reg: u8| {
            log.iter()
                .rev()
                .find(|(b, r, _)| *b == bank && *r == reg)
                .map(|(_, _, v)| *v)
        };
        assert_eq!(find(0, R0_PWR_MGMT_2), Some(0x00));
        // USER_CTRL：读改写只置 I2C_MST_EN 位（官方写法，不整字节盲写）
        assert_eq!(find(0, R0_USER_CTRL), Some(R0_USER_CTRL_I2C_MST_EN));
        // 2026-12-23 实测：SLV4 单事务在本模块上不工作，全部走 SLV0/SLV1；
        // MST_CTRL 取 SparkFun 实测值 0x17
        assert_eq!(find(3, R3_I2C_MST_CTRL), Some(0x17));
        assert_eq!(find(3, R3_SLV0_ADDR), Some(AK_ADDR | 0x80));
        assert_eq!(find(3, R3_SLV0_REG), Some(AK_ST1));
        assert_eq!(find(3, R3_SLV0_CTRL), Some(0x89));
        assert_eq!(find(3, R3_SLV1_ADDR), Some(AK_ADDR));
        assert_eq!(find(3, R3_SLV1_REG), Some(AK_CNTL2));
        // 根因修复核对：CNTL2 模式字节必须写进 SLV1 自己的 DO(0x0A)，
        // 且 SLV0_DO(0x06) 不再被误写
        assert_eq!(find(3, R3_SLV1_DO), Some(0x02), "CNTL2 模式字节必须在 SLV1_DO");
        assert_eq!(
            find(3, R3_SLV0_DO),
            None,
            "SLV0 是读事务，不该被写 DO（旧 bug：写错寄存器）"
        );
        // SLV1 单次写 CNTL2 后必须关闭（每 sample 重写会重启测量）
        assert!(
            log.iter().any(|(b, r, v)| *b == 3 && *r == R3_SLV1_CTRL && *v == 0x81),
            "SLV1 应曾使能写 CNTL2"
        );
        assert_eq!(find(3, R3_SLV1_CTRL), Some(0x00), "SLV1 单次写完应关闭");
        // 磁力计上电流程：经 SLV1 写 CNTL3=1 复位 AK09916
        assert!(
            log.iter().any(|(b, r, v)| *b == 3 && *r == R3_SLV1_REG && *v == AK_CNTL3)
                && log.iter().any(|(b, r, v)| *b == 3 && *r == R3_SLV1_DO && *v == 0x01),
            "init 必须经 SLV1 复位 AK09916（CNTL3=1）"
        );
        // 不再使用 SLV4（本模块上 SLV4_EN 从不被取走）
        assert!(
            !log.iter().any(|(b, r, _)| *b == 3 && *r == R3_SLV4_CTRL),
            "init 不应再写 SLV4_CTRL"
        );
        assert!(icm.mag_present(), "mock AK 应答时 mag_present 必须为 true");
        // accel 400Hz: a_div = 1125/400 - 1 = 1 → SMPLRT_2 = 0x01
        assert_eq!(find(2, R2_ACCEL_SMPLRT_2), Some(0x01));
        // ±8g → a_fs=2 → (2<<1)|0x01 = 0x05
        assert_eq!(find(2, R2_ACCEL_CONFIG), Some(0x05));
        // gyro 400Hz: g_div = 1100/400 - 1 = 1
        assert_eq!(find(2, R2_GYRO_SMPLRT_DIV), Some(0x01));
        // ±1000dps → g_fs=2 → 0x05
        assert_eq!(find(2, R2_GYRO_CONFIG_1), Some(0x05));
    }

    #[test]
    fn init_bad_id() {
        let m = MockI2c::default();
        m.regs.borrow_mut().insert((0, R0_WHO_AM_I), 0x00);
        let mut icm = Icm20948::new(m);
        assert_eq!(
            icm.init(&mut NoDelay, 400, 8, 1000),
            Err(IcmError::BadId(0x00))
        );
    }

    #[test]
    fn read_scales_and_bias() {
        let mock = mock_with_id();
        let mut icm = Icm20948::new(mock);
        icm.init(&mut NoDelay, 400, 8, 1000).unwrap();

        // accel x = +8192 → 8192 * (8*9.80665/32768) = 19.6133 m/s²
        inject_data(&icm.i2c, 0, 0x20, 0x00);
        // gyro z = -16384 (offset 10,11) → -500 dps
        inject_data(&icm.i2c, 10, 0xC0, 0x00);

        icm.set_gyro_bias(&Vec3::new(0.0, 0.0, -0.5));

        let mut s = ImuSample::default();
        icm.read(&mut s).unwrap();
        assert!((s.accel.x - 19.6133).abs() < 1e-3, "accel.x={}", s.accel.x);
        assert!((s.gyro.z - (-499.5)).abs() < 1e-3, "gyro.z={}", s.gyro.z);
        // 温度原始 0 → 21.0
        assert!((s.temperature - 21.0).abs() < 1e-3);
    }

    #[test]
    fn gyro_calibration() {
        let mock = mock_with_id();
        let mut icm = Icm20948::new(mock);
        icm.init(&mut NoDelay, 400, 8, 1000).unwrap();

        // 恒定 gyro x = 66 (offset 6,7) → 2.014 dps，落在静止零偏合理范围内
        inject_data(&icm.i2c, 6, 0x00, 0x42);

        icm.calibrate_gyro(10, &mut NoDelay).unwrap();
        assert!((icm.gyro_bias().x - 2.014).abs() < 0.02);

        // 之后的 read 应减去 bias
        let mut s = ImuSample::default();
        icm.read(&mut s).unwrap();
        assert!(s.gyro.x.abs() < 1e-3, "gyro.x={}", s.gyro.x);
    }

    #[test]
    fn accel_calibration() {
        let mock = mock_with_id();
        let mut icm = Icm20948::new(mock);
        icm.init(&mut NoDelay, 400, 8, 1000).unwrap();

        // 水平静置: ax=ay=0, az=4096 LSB。±8g 下 4096 LSB = 1g = 9.80665 m/s²
        inject_data(&icm.i2c, 4, 0x10, 0x00);

        icm.calibrate_accel(10, &mut NoDelay).unwrap();
        assert!(icm.accel_bias().z.abs() < 0.02, "bias.z={}", icm.accel_bias().z);

        // 之后的 read: z ≈ 9.80665 (校准后归一化到 1g)
        let mut s = ImuSample::default();
        icm.read(&mut s).unwrap();
        assert!((s.accel.z - 9.80665).abs() < 1e-2, "az={}", s.accel.z);
    }

    #[test]
    fn accel_calibration_rejects_tilt_and_keeps_old_bias() {
        let mock = mock_with_id();
        let mut icm = Icm20948::new(mock);
        icm.init(&mut NoDelay, 400, 8, 1000).unwrap();
        icm.set_accel_bias(&Vec3::new(0.1, -0.2, 0.3));

        // 约 30° 倾斜：ax=0.5g=2048 LSB，az≈0.866g≈3547 LSB
        inject_data(&icm.i2c, 0, 0x08, 0x00);
        inject_data(&icm.i2c, 4, 0x0D, 0xDB);

        assert_eq!(
            icm.calibrate_accel(10, &mut NoDelay),
            Err(IcmError::NotLevel)
        );
        let bias = icm.accel_bias();
        assert!((bias.x - 0.1).abs() < 1e-6);
        assert!((bias.y + 0.2).abs() < 1e-6);
        assert!((bias.z - 0.3).abs() < 1e-6);
    }

    #[test]
    fn gyro_calibration_uses_raw_when_bias_already_set() {
        let mock = mock_with_id();
        let mut icm = Icm20948::new(mock);
        icm.init(&mut NoDelay, 400, 8, 1000).unwrap();
        icm.set_gyro_bias(&Vec3::new(1.5, 0.0, 0.0));

        // 原始 gyro x ≈ 2.014 dps；若错误地累计扣偏后读数，零偏会被改写
        inject_data(&icm.i2c, 6, 0x00, 0x42);
        icm.calibrate_gyro(10, &mut NoDelay).unwrap();
        assert!((icm.gyro_bias().x - 2.014).abs() < 0.02, "gx={}", icm.gyro_bias().x);
    }

    #[test]
    fn not_ready() {
        let mut icm = Icm20948::new(MockI2c::default());
        let mut s = ImuSample::default();
        assert_eq!(icm.read(&mut s), Err(IcmError::NotReady));
    }

    #[test]
    fn self_test_ok() {
        let mut icm = Icm20948::new(mock_with_id());
        icm.init(&mut NoDelay, 400, 8, 1000).unwrap();
        assert!(icm.self_test().is_ok());
    }

    #[test]
    fn scale_formulas() {
        assert!((accel_scale_for_range(8) - 8.0 * 9.80665 / 32768.0).abs() < 1e-6);
        assert!((gyro_scale_for_range(1000) - 1000.0 / 32768.0).abs() < 1e-6);
    }

    /// 注入 AK09916 寄存器值（经 SLV0_REG 映射到 EXT_SENS_DATA）
    fn set_ext(icm: &Icm20948<MockI2c>, slv_reg: u8, val: u8) {
        icm.i2c.ext_by_slv_reg.borrow_mut().insert(slv_reg, val);
    }

    /// 核对 SLV0 已回到常规配置（读 ST1 起 9 字节 + 写 CNTL2 1 字节），
    /// 且当前 bank 是 0（`read()` 依赖 bank 0 已选定）。
    /// 三审非阻塞建议（2026-12-21）：`read_mag_id` 无论成功失败都要恢复。
    fn assert_restored_to_regular(icm: &Icm20948<MockI2c>) {
        let log = icm.i2c.log.borrow().clone();
        // 取每个寄存器最后一次写入
        let last = |bank: u8, reg: u8| {
            log.iter()
                .rev()
                .find(|(b, r, _)| *b == bank && *r == reg)
                .map(|(_, _, v)| *v)
        };
        assert_eq!(last(3, R3_SLV0_REG), Some(AK_ST1), "SLV0 应回到读 ST1");
        assert_eq!(last(3, R3_SLV0_CTRL), Some(0x89), "SLV0 应回到 9 字节");
        assert_eq!(last(3, R3_SLV1_REG), Some(AK_CNTL2), "SLV1 应回到写 CNTL2");
        assert_eq!(last(3, R3_SLV1_DO), Some(0x02), "CNTL2 模式字节应进 SLV1_DO(0x0A)");
        assert_eq!(last(3, R3_SLV1_CTRL), Some(0x00), "SLV1 单次写 CNTL2 后应关闭");
        // 恢复流程最后一步是 select_bank(0)
        let bank_last = log.iter().rev().find(|(_, r, _)| *r == R0_BANK_SEL);
        if let Some((_, _, v)) = bank_last {
            assert_eq!((*v >> 4) & 0x0F, 0, "结束时必须切回 Bank 0");
        }
        assert_eq!(icm.i2c.bank.get(), 0, "结束时 bank 寄存器应为 0");
    }

    #[test]
    fn mag_id_read_ok() {
        let mock = mock_with_id();
        let mut icm = Icm20948::new(mock);
        icm.init(&mut NoDelay, 400, 8, 1000).unwrap();
        // 真实芯片语义：SLV0 指向 WIA1(0x00) 读回 0x48，指向 WIA2(0x01)
        // 读回 0x09（产品审查 2026-12-21 三审阻断项 3：原 mock 单值寄存器
        // 两次读同值，成功路径根本没被真正断言）
        set_ext(&icm, AK_WIA1, AK09916_ID);
        set_ext(&icm, AK_WIA2, AK09916_ID2);
        assert_eq!(icm.read_mag_id(&mut NoDelay), Ok([AK09916_ID, AK09916_ID2]));
        // 恢复常规配置：SLV0 重新读 ST1(0x10)、9 字节、enable；CNTL2
        // 模式字节进 SLV1_DO（根因修复）
        let log = icm.i2c.log.borrow().clone();
        assert!(log.iter().any(|(b, r, v)| *b == 3 && *r == R3_SLV0_REG && *v == AK_ST1));
        assert!(log.iter().any(|(b, r, v)| *b == 3 && *r == R3_SLV0_CTRL && *v == 0x89));
        assert!(log.iter().any(|(b, r, v)| *b == 3 && *r == R3_SLV1_DO && *v == 0x02));
        // 读取过程中 SLV0_REG 依次写成 WIA1(0x00)、WIA2(0x01)
        assert!(log.iter().any(|(b, r, v)| *b == 3 && *r == R3_SLV0_REG && *v == AK_WIA1));
        assert!(log.iter().any(|(b, r, v)| *b == 3 && *r == R3_SLV0_REG && *v == AK_WIA2));
        assert_eq!(AK_WIA1, 0x00, "WIA1 寄存器地址按数据手册固定 0x00");
        assert_eq!(AK_WIA2, 0x01, "WIA2 寄存器地址按数据手册固定 0x01");
        // NACK 状态必须从 Bank0 0x17 读（不是 Bank3 0x13）
        let rlog = icm.i2c.read_log.borrow().clone();
        assert!(rlog.iter().any(|(b, r)| *b == 0 && *r == R0_I2C_MST_STATUS));
        assert!(!rlog.iter().any(|(b, r)| *b == 3 && *r == 0x13),
            "I2C_MST_STATUS 不在 Bank3 0x13（那是 SLV4_ADDR）");
    }

    /// WIA2(0x01)=0x09 通路单独核对：只给 WIA2 映射时第一次读拿不到 0x48
    #[test]
    fn mag_id_read_wia2_value() {
        let mock = mock_with_id();
        let mut icm = Icm20948::new(mock);
        icm.init(&mut NoDelay, 400, 8, 1000).unwrap();
        icm.i2c.ext_by_slv_reg.borrow_mut().remove(&AK_WIA1); // WIA1 未映射
        set_ext(&icm, AK_WIA2, AK09916_ID2);
        assert_eq!(icm.read_mag_id(&mut NoDelay), Ok([0x00, AK09916_ID2]));
    }

    /// verify_mag_id：WIA1=0x48 + WIA2=0x09 组合 → Ok（成功路径断言）
    #[test]
    fn verify_mag_id_ok() {
        let mock = mock_with_id();
        let mut icm = Icm20948::new(mock);
        icm.init(&mut NoDelay, 400, 8, 1000).unwrap();
        set_ext(&icm, AK_WIA1, AK09916_ID);
        set_ext(&icm, AK_WIA2, AK09916_ID2);
        assert_eq!(icm.verify_mag_id(&mut NoDelay), Ok(()));
    }

    /// verify_mag_id 失败路径：WIA1 对但 WIA2 错 → BadMagId(WIA2 值)；
    /// 两次都对不上 → BadMagId(首个不符值)
    #[test]
    fn verify_mag_id_bad() {
        // 旧 bug 现场：WIA1 位置读到 WIA2 的 0x09 → 正常板判失败
        let mock = mock_with_id();
        let mut icm = Icm20948::new(mock);
        icm.init(&mut NoDelay, 400, 8, 1000).unwrap();
        set_ext(&icm, AK_WIA1, AK09916_ID2);
        set_ext(&icm, AK_WIA2, AK09916_ID2);
        assert_eq!(icm.verify_mag_id(&mut NoDelay), Err(IcmError::BadMagId(AK09916_ID2)));

        // WIA1 正确、WIA2 错（0x07）→ BadMagId(0x07)
        let mock = mock_with_id();
        let mut icm = Icm20948::new(mock);
        icm.init(&mut NoDelay, 400, 8, 1000).unwrap();
        set_ext(&icm, AK_WIA1, AK09916_ID);
        set_ext(&icm, AK_WIA2, 0x07);
        assert_eq!(icm.verify_mag_id(&mut NoDelay), Err(IcmError::BadMagId(0x07)));

        // 全 0（总线浮空/未装）→ BadMagId(0x00)
        let mock = mock_with_id();
        let mut icm = Icm20948::new(mock);
        icm.init(&mut NoDelay, 400, 8, 1000).unwrap();
        icm.i2c.ext_by_slv_reg.borrow_mut().clear();
        assert_eq!(icm.verify_mag_id(&mut NoDelay), Err(IcmError::BadMagId(0x00)));
    }

    /// NACK 用例（产品审查 2026-12-21 三审阻断项 2/3）：Bank0 0x17 bit0
    /// （SLV0 NACK）置位 → IcmError::I2c，而不是把 0x00 当坏 ID 报。
    /// 旧用例注入的是主机侧读失败，根本没碰到 ICM 的 NACK 位。
    #[test]
    fn mag_id_read_slv0_nack() {
        let mock = mock_with_id();
        let mut icm = Icm20948::new(mock);
        icm.init(&mut NoDelay, 400, 8, 1000).unwrap();
        set_ext(&icm, AK_WIA1, 0xFF); // AK09916 没应答时 EXT_SENS_DATA 是垃圾
        icm.i2c.slv0_nack_left.set(1); // 第一次 SLV0 事务（WIA1）NACK
        assert_eq!(icm.read_mag_id(&mut NoDelay), Err(IcmError::I2c));
        // 三审非阻塞建议（2026-12-21）：出错也必须恢复常规 9 字节配置并切回 Bank0
        assert_restored_to_regular(&icm);

        // 只有 bit7（PASS_THROUGH）置位不能判 NACK（旧实现的错误位）
        let mock = mock_with_id();
        let mut icm = Icm20948::new(mock);
        icm.init(&mut NoDelay, 400, 8, 1000).unwrap();
        set_ext(&icm, AK_WIA1, AK09916_ID);
        set_ext(&icm, AK_WIA2, AK09916_ID2);
        icm.i2c.regs.borrow_mut().insert((0, R0_I2C_MST_STATUS), 0x80);
        assert_eq!(icm.read_mag_id(&mut NoDelay), Ok([AK09916_ID, AK09916_ID2]));
    }

    /// 主机侧传输失败仍要能报 I2c（保留原 fail_next_read 通路）
    #[test]
    fn mag_id_read_host_error() {
        let mock = mock_with_id();
        let mut icm = Icm20948::new(mock);
        icm.init(&mut NoDelay, 400, 8, 1000).unwrap();
        icm.i2c.fail_next_read.set(true);
        assert_eq!(icm.read_mag_id(&mut NoDelay), Err(IcmError::I2c));
        // 出错也要把总线留在可用状态（SLV0 恢复 9B、bank 0）
        assert_restored_to_regular(&icm);
    }

    /// AK09916 偶发不应答（官方注释：ICM 软复位后 AK 可能停止应答
    /// master）→ init 的 SLV4 探测先失败，走 I2C_MST_RST 复位 master
    /// 后重试，之后应答成功 → init 整体 Ok，且确实发过 MST_RST。
    /// mock：SLV0 第 1 次事务（WIA1 探测）NACK，之后恢复。
    #[test]
    fn init_mag_recovers_after_mst_rst() {
        let mock = mock_with_id();
        mock.slv0_nack_left.set(1);
        let mut icm = Icm20948::new(mock);
        assert!(icm.init(&mut NoDelay, 400, 8, 1000).is_ok(), "重试后应成功");
        // 重试环确实触发过 I2C_MST_RST
        let log = icm.i2c.log.borrow().clone();
        assert!(
            log.iter()
                .any(|(b, r, v)| *b == 0 && *r == R0_USER_CTRL && v & R0_USER_CTRL_I2C_MST_RST != 0),
            "首次探测 NACK 后必须走 MST_RST 恢复"
        );
        assert!(icm.i2c.slv0_ever_ok.get());
        assert!(icm.mag_present());
    }

    /// AK09916 始终不应答 → init 不再阻断（六轴照常），但 mag_present=false、
    /// last_mst_status 记下 NACK 位；磁力计自动事务通道不得被配置
    /// （否则 SLV0/SLV1 会在后台持续 NACK）。
    #[test]
    fn init_mag_dead_degrades() {
        let mock = mock_with_id();
        mock.slv0_nack_left.set(u32::MAX);
        let mut icm = Icm20948::new(mock);
        assert!(icm.init(&mut NoDelay, 400, 8, 1000).is_ok(), "磁力计缺席不应阻断六轴");
        assert!(!icm.mag_present(), "AK 不应答时 mag_present 必须为 false");
        assert!(
            icm.last_mst_status() & I2C_MST_STATUS_SLV0_NACK != 0,
            "last_mst_status 应保留 NACK 位，实际 0x{:02x}",
            icm.last_mst_status()
        );
        // 重试环确实跑满（每次带 MST_RST 恢复动作）
        let log = icm.i2c.log.borrow().clone();
        let rst_writes = log
            .iter()
            .filter(|(b, r, v)| *b == 0 && *r == R0_USER_CTRL && v & R0_USER_CTRL_I2C_MST_RST != 0)
            .count();
        assert!(rst_writes >= 2, "重试环应触发 I2C_MST_RST，实际 {}", rst_writes);
        assert!(icm.is_ready(), "六轴应正常可用");
        // 磁力计自动通道保持关闭
        let find = |bank: u8, reg: u8| -> Option<u8> {
            log.iter()
                .filter(|(b, r, _)| *b == bank && *r == reg)
                .last()
                .map(|(_, _, v)| *v)
        };
        assert_eq!(find(3, R3_SLV0_CTRL), Some(0x00), "SLV0 应保持关闭");
        assert_eq!(find(3, R3_SLV1_CTRL), Some(0x00), "SLV1 应保持关闭");
    }

    #[test]
    fn mag_little_endian() {
        let mock = mock_with_id();
        let mut icm = Icm20948::new(mock);
        icm.init(&mut NoDelay, 400, 8, 1000).unwrap();

        // EXT_SENS_DATA (0x3B) 起 9 字节 = [ST1, HXL, HXH, HYL, HYH, HZL, HZH, TMPS, ST2]
        // AK09916 小端: x = 0x01FF = 511
        {
            let mut regs = icm.i2c.regs.borrow_mut();
            regs.insert((0, R3_EXT_SENS_DATA), 0x01); // ST1: DRDY
            regs.insert((0, R3_EXT_SENS_DATA + 1), 0xFF); // HXL
            regs.insert((0, R3_EXT_SENS_DATA + 2), 0x01); // HXH
            regs.insert((0, R3_EXT_SENS_DATA + 3), 0x00); // HYL
            regs.insert((0, R3_EXT_SENS_DATA + 4), 0x80); // HYH → y = -32768
            regs.insert((0, R3_EXT_SENS_DATA + 5), 0x34); // HZL
            regs.insert((0, R3_EXT_SENS_DATA + 6), 0x12); // HZH → z = 0x1234
        }
        let mut s = ImuSample::default();
        icm.read(&mut s).unwrap();
        // #63：轴向映射后 my = -(-32768) = 32768, mz = -0x1234
        // （y=-32768 在 i16 里溢出回自身，映射取反在 f32 域进行）
        assert_eq!(s.mag.x, 511.0);
        assert_eq!(s.mag.y, 32768.0);
        assert_eq!(s.mag.z, -(0x1234 as f32));
        assert_eq!(icm.mag_st1_st2(), (0x01, 0));
    }

    /// #63：轴向映射纯函数
    #[test]
    fn map_mag_axes_maps_y_z_negative() {
        let raw = Vec3::new(1.0, 2.0, 3.0);
        let m = map_mag_axes(raw);
        assert_eq!(m.x, 1.0);
        assert_eq!(m.y, -2.0);
        assert_eq!(m.z, -3.0);
    }

    /// #63：read() 输出 = 映射值 - 硬铁偏置
    #[test]
    fn mag_read_subtracts_offset_in_body_frame() {
        let mock = mock_with_id();
        let mut icm = Icm20948::new(mock);
        icm.init(&mut NoDelay, 400, 8, 1000).unwrap();
        {
            let mut regs = icm.i2c.regs.borrow_mut();
            regs.insert((0, R3_EXT_SENS_DATA), 0x01); // ST1: DRDY
            regs.insert((0, R3_EXT_SENS_DATA + 1), 0xFF); // HXL
            regs.insert((0, R3_EXT_SENS_DATA + 2), 0x01); // HXH → raw x=511
            regs.insert((0, R3_EXT_SENS_DATA + 3), 0x14); // HYL
            regs.insert((0, R3_EXT_SENS_DATA + 4), 0x00); // HYH → raw y=20
            regs.insert((0, R3_EXT_SENS_DATA + 5), 0x1E); // HZL
            regs.insert((0, R3_EXT_SENS_DATA + 6), 0x00); // HZH → raw z=30
        }
        // 偏置定义在映射后坐标系：mapped = (511, -20, -30)
        icm.set_mag_offset(&Vec3::new(10.0, 20.0, 30.0));
        let mut s = ImuSample::default();
        icm.read(&mut s).unwrap();
        assert_eq!(s.mag.x, 511.0 - 10.0);
        assert_eq!(s.mag.y, -20.0 - 20.0);
        assert_eq!(s.mag.z, -30.0 - 30.0);
        // ST1/ST2 仍是原始状态字节
        assert_eq!(icm.mag_st1_st2(), (0x01, 0));
    }

    /* ---------- #53：mag_diag bank/寄存器正确性 ---------- */

    /// 各字段读自正确的 bank/寄存器：master 状态必须来自 **Bank 0** 的
    /// R0_I2C_MST_STATUS（0x17）——旧实现切到 Bank 3 后读 0x17，读到的
    /// 是 I2C_SLV4_DI，不是 NACK 状态。SLV 配置和 I2C_MST_CTRL 仍在
    /// Bank 3。结束后停在 Bank 0。不修改 SLV 配置。
    #[test]
    fn mag_diag_reads_mst_status_from_bank0() {
        let mock = mock_with_id();
        let mut icm = Icm20948::new(mock);
        icm.init(&mut NoDelay, 400, 8, 1000).unwrap();
        // 预置：Bank0 0x17 = SLV0 NACK；Bank3 0x17（I2C_SLV4_DI）= 0xAA
        // ——若从 Bank3 读，mst_status 会是 0xAA 而不是 NACK 位
        icm.i2c.regs.borrow_mut().insert((0, R0_I2C_MST_STATUS), I2C_MST_STATUS_SLV0_NACK);
        icm.i2c.regs.borrow_mut().insert((3, R3_MST_STATUS), 0xAA);
        // EXT_SENS_DATA：SLV0 当前指向的 AK 寄存器值（init 后 SLV0_REG=AK_ST1）
        set_ext(&icm, AK_ST1, 0x11);
        // Bank3 配置寄存器（init 已写入，注入不同值验证读到的是 Bank3 视图）
        icm.i2c.regs.borrow_mut().insert((3, R3_SLV0_ADDR), 0x8C);
        icm.i2c.regs.borrow_mut().insert((3, R3_SLV0_CTRL), 0x89);
        icm.i2c.regs.borrow_mut().insert((3, R3_SLV1_CTRL), 0x81);
        icm.i2c.regs.borrow_mut().insert((3, R3_I2C_MST_CTRL), 0x17);

        let read_log_before = icm.i2c.read_log.borrow().len();
        let d = icm.mag_diag();
        // master 状态 = Bank0 0x17（NACK 位），不是 Bank3 的 0xAA
        assert_eq!(d.mst_status, I2C_MST_STATUS_SLV0_NACK,
            "mst_status 必须读自 Bank0 0x17");
        // SLV/master 配置 = Bank3 视图
        assert_eq!(d.slv0_addr, 0x8C);
        assert_eq!(d.slv0_ctrl, 0x89);
        assert_eq!(d.slv1_ctrl, 0x81);
        assert_eq!(d.master_ctrl, 0x17); // I2C_MST_CTRL：2026-12-23 实测改用 SparkFun 值 0x17
        // EXT_SENS_DATA = SLV0 指向的 AK ST1 值
        assert_eq!(d.ext_st1, 0x11);
        // 结束后停在 Bank 0（read() 依赖）
        assert_eq!(icm.i2c.bank.get(), 0, "mag_diag 结束必须停在 Bank 0");
        // 读取顺序：先 Bank0 的 EXT_SENS_DATA/R0_I2C_MST_STATUS，再切
        // Bank3 读配置，最后写 R0_BANK_SEL 切回 Bank0
        let new_reads = &icm.i2c.read_log.borrow()[read_log_before..];
        assert!(new_reads.contains(&(0, R0_I2C_MST_STATUS)),
            "必须从 Bank0 读 0x17: {new_reads:?}");
        assert!(!new_reads.contains(&(3, R0_I2C_MST_STATUS)));
        assert!(new_reads.contains(&(3, R3_SLV0_CTRL)),
            "SLV0_CTRL 应读自 Bank3: {new_reads:?}");
        // 不修改 SLV 配置：mag_diag 期间没有 Bank3 的写操作（除 bank 切换）
        let log = icm.i2c.log.borrow().clone();
        // 允许 init 阶段已有的写入；mag_diag 期间不应新增（用计数不精确，
        // 改为验证最后一次写入值仍是 init 的配置）
        let last = |reg: u8| {
            log.iter().rev()
                .find(|(b, r, _)| *b == 3 && *r == reg)
                .map(|(_, _, v)| *v)
        };
        assert_eq!(last(R3_SLV0_ADDR), Some(0x8C));
        assert_eq!(last(R3_SLV0_CTRL), Some(0x89));
        assert_eq!(last(R3_SLV1_CTRL), Some(0x00));
        // bank_restore_failed = false
        assert!(!d.bank_restore_failed);
    }

    /// 读取失败时填 0xFF（不部分填充旧值）
    #[test]
    fn mag_diag_read_failure_fills_ff() {
        let mock = mock_with_id();
        let mut icm = Icm20948::new(mock);
        icm.init(&mut NoDelay, 400, 8, 1000).unwrap();
        // 主机侧读全部失败
        icm.i2c.fail_next_read.set(true);
        // mag_diag 里第一次读是 Bank0 EXT_SENS_DATA——之后的读不再注入
        // fail_next_read（replace(false) 一次失效），所以只挡第一拍。
        // 要全失败：每次读前都置位做不到，改为只验证「读失败的字段=0xFF
        // 且不 panic」。逐次注入：mock 一次失败后继续成功。
        icm.i2c.fail_next_read.set(true);
        let d = icm.mag_diag();
        // 第一次读（EXT_SENS_DATA 3 字节）失败 → ext 字段 0xFF
        assert_eq!(d.ext_st1, 0xFF);
        assert_eq!(d.ext_x, [0xFF, 0xFF]);
        assert_eq!(icm.i2c.bank.get(), 0);
        assert!(!d.bank_restore_failed);
    }

    /// 切回 Bank 0 失败（重试一次仍失败）→ bank_restore_failed 置位
    #[test]
    fn mag_diag_bank_restore_failure_flag() {
        let mock = mock_with_id();
        let mut icm = Icm20948::new(mock);
        icm.init(&mut NoDelay, 400, 8, 1000).unwrap();
        // 注入 3 次「切 Bank 0」写失败：预检 select_bank(0)、结尾第一次
        // 切回、重试——全部失败 → bank_restore_failed 置位。Bank3 切换
        // 不受影响，Bank3 配置仍正常读回。
        icm.i2c.fail_bank0_select.set(3);
        let d = icm.mag_diag();
        assert!(d.bank_restore_failed, "重试仍失败应置位");
        // Bank0 侧字段因预检失败保持 0xFF
        assert_eq!(d.ext_st1, 0xFF);
        assert_eq!(d.mst_status, 0xFF);
        // Bank3 侧字段不受影响（fail_bank0_select 只挡切 Bank0）
        assert_eq!(d.slv0_ctrl, 0x89);
        assert_eq!(d.master_ctrl, 0x17); // I2C_MST_CTRL：2026-12-23 实测改用 SparkFun 值 0x17
    }

    /// 切回 Bank 0 第一次失败、重试成功 → 不置位
    #[test]
    fn mag_diag_bank_restore_retry_succeeds() {
        let mock = mock_with_id();
        let mut icm = Icm20948::new(mock);
        icm.init(&mut NoDelay, 400, 8, 1000).unwrap();
        // 只挡预检和结尾第一次切回（2 次）：结尾重试成功 → 不置位。
        icm.i2c.fail_bank0_select.set(2);
        let d = icm.mag_diag();
        assert!(!d.bank_restore_failed, "重试成功不应置位");
        assert_eq!(icm.i2c.bank.get(), 0, "重试成功后应停在 Bank 0");
    }
}
