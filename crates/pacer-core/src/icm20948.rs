//! ICM20948 九轴 IMU 驱动 — 移植自 C 版 `src/sensor/impl/imu_icm20948.c`
//!
//! 基于 embedded-hal 1.0 I2c trait，无硬件依赖（宿主机可用 mock I2c 单测）。
//! 寄存器定义、初始化流程、磁力计读取与 C 版逐条对照。
//!
//! 结构: ICM20948 主控经 Bank3 I2C master 读 AK09916 磁力计 (SLV0 读 ST1+HXL,
//! SLV1 写 CNTL2 连续测量模式)。

use crate::imu_types::{ImuSample, Vec3};
use embedded_hal::i2c::I2c;

/* ================ 寄存器定义 (与 C 版一致) ================ */

/* Bank 0 — 主控制 + 数据 */
pub const R0_WHO_AM_I: u8 = 0x00;
pub const R0_USER_CTRL: u8 = 0x03;
pub const R0_PWR_MGMT_1: u8 = 0x06;
pub const R0_PWR_MGMT_2: u8 = 0x07;
pub const R0_ACCEL_XOUT_H: u8 = 0x2D;
pub const R3_EXT_SENS_DATA: u8 = 0x3B; // Bank 0 视图, 复用编号 0x3B
pub const R0_BANK_SEL: u8 = 0x7F;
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

/* AK09916 磁力计 */
pub const AK_ADDR: u8 = 0x0C;
pub const AK_ST1: u8 = 0x10;
pub const AK_CNTL2: u8 = 0x31;

/* Bank 0 数据寄存器 */
pub const R0_ACCEL_XOUT: u8 = 0x2D; // 14 字节: accel(6) + gyro(6) + temp(2)

/* 量程换算 (与 C 版一致) */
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
    NotReady,
}

impl core::fmt::Display for IcmError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            IcmError::I2c => write!(f, "I2C error"),
            IcmError::BadId(id) => write!(f, "WHO_AM_I=0x{:02x}, expected 0x{:02x}", id, ICM20948_ID),
            IcmError::NotReady => write!(f, "not ready"),
        }
    }
}

/// 延时回调 — embedded-hal 1.0 已移除 i2c::Operation 的延时语义，
/// 初始化流程需要 ms 级延时，由调用方注入（固件用 delay source，测试用 no-op）
pub trait DelayUs {
    fn delay_us(&mut self, us: u32);
}

/// ICM20948 驱动 — 对应 C 版 icm_* 系列函数
pub struct Icm20948<I2C> {
    i2c: I2C,
    addr: u8, // 7 位地址 (C 版 i2c_dev_t 内部左移)
    accel_scale: f32,
    gyro_scale: f32,
    gyro_bias: Vec3,
    accel_bias: Vec3,
    ready: bool,
}

impl<I2C> Icm20948<I2C>
where
    I2C: I2c,
{
    /// 创建未初始化的驱动（对应 C i2c_open）
    pub fn new(i2c: I2C, addr: u8) -> Self {
        Icm20948 {
            i2c,
            addr,
            accel_scale: 0.0,
            gyro_scale: 0.0,
            gyro_bias: Vec3::ZERO,
            accel_bias: Vec3::ZERO,
            ready: false,
        }
    }

    fn write_reg(&mut self, reg: u8, val: u8) -> Result<(), IcmError> {
        self.i2c
            .write(self.addr, &[reg, val])
            .map_err(|_| IcmError::I2c)
    }

    fn read_reg(&mut self, reg: u8) -> Result<u8, IcmError> {
        let mut buf = [0u8; 1];
        self.i2c
            .write_read(self.addr, &[reg], &mut buf)
            .map_err(|_| IcmError::I2c)?;
        Ok(buf[0])
    }

    fn read_regs(&mut self, reg: u8, buf: &mut [u8]) -> Result<(), IcmError> {
        self.i2c
            .write_read(self.addr, &[reg], buf)
            .map_err(|_| IcmError::I2c)
    }

    /// select_bank — 写 BANK_SEL 寄存器 (bank<<4)
    pub fn select_bank(&mut self, bank: u8) -> Result<(), IcmError> {
        self.write_reg(R0_BANK_SEL, (bank << 4) & 0xF0)
    }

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

        /* 4. Bank 3: 磁力计 (AK09916 经 I2C master) */
        self.select_bank(3)?;
        self.write_reg(R3_I2C_MST_CTRL, 0x17)?; // 400kHz master clock
        self.write_reg(R3_SLV0_ADDR, AK_ADDR | 0x80)?; // read
        self.write_reg(R3_SLV0_REG, AK_ST1)?;
        self.write_reg(R3_SLV0_CTRL, 0x89)?; // 9 bytes, enable
        self.write_reg(R3_SLV1_ADDR, AK_ADDR)?; // write
        self.write_reg(R3_SLV1_REG, AK_CNTL2)?;
        self.write_reg(R3_SLV0_DO, 0x02)?; // CNTL2=0x02: 连续测量模式 2
        self.write_reg(R3_SLV1_CTRL, 0x81)?; // 1 byte, enable

        /* 5. Bank 0: 启用 */
        self.select_bank(0)?;
        self.write_reg(R0_USER_CTRL, 0x20)?; // I2C_MST_EN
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
        /* Bank 0 已在 init 结束时选定, 无需重复 select_bank(0) (同 C 版优化) */
        self.read_regs(R0_ACCEL_XOUT, &mut raw)?;

        out.accel.x = to_i16(raw[0], raw[1]) as f32 * self.accel_scale - self.accel_bias.x;
        out.accel.y = to_i16(raw[2], raw[3]) as f32 * self.accel_scale - self.accel_bias.y;
        out.accel.z = to_i16(raw[4], raw[5]) as f32 * self.accel_scale - self.accel_bias.z;

        out.gyro.x = to_i16(raw[6], raw[7]) as f32 * self.gyro_scale - self.gyro_bias.x;
        out.gyro.y = to_i16(raw[8], raw[9]) as f32 * self.gyro_scale - self.gyro_bias.y;
        out.gyro.z = to_i16(raw[10], raw[11]) as f32 * self.gyro_scale - self.gyro_bias.z;

        out.temperature = to_i16(raw[12], raw[13]) as f32 / 333.87 + 21.0;

        /* 磁力计 */
        let mut mag = [0u8; 9];
        if self.read_regs(R3_EXT_SENS_DATA, &mut mag).is_ok() {
            out.mag.x = to_i16(mag[1], mag[0]) as f32; // AK09916 小端 (HXL, HXH)
            out.mag.y = to_i16(mag[3], mag[2]) as f32;
            out.mag.z = to_i16(mag[5], mag[4]) as f32;
        }

        Ok(())
    }

    /// 对应 C `icm_calibrate` — 陀螺零偏 (保持静止)
    pub fn calibrate_gyro(
        &mut self,
        samples: i32,
        delay: &mut impl DelayUs,
    ) -> Result<(), IcmError> {
        if !self.ready {
            return Err(IcmError::NotReady);
        }
        let mut sum = Vec3::ZERO;
        let mut sample = ImuSample::default();
        for _ in 0..samples {
            self.read(&mut sample)?;
            sum.x += sample.gyro.x;
            sum.y += sample.gyro.y;
            sum.z += sample.gyro.z;
            delay.delay_us(5000);
        }
        self.gyro_bias = Vec3::new(sum.x / samples as f32, sum.y / samples as f32, sum.z / samples as f32);
        Ok(())
    }

    /// 对应 C `icm_calibrate_accel` — 加速度零偏 (水平静置, 理想 Z=+1g)
    pub fn calibrate_accel(
        &mut self,
        samples: i32,
        delay: &mut impl DelayUs,
    ) -> Result<(), IcmError> {
        if !self.ready {
            return Err(IcmError::NotReady);
        }
        let mut sum = Vec3::ZERO;
        let mut sample = ImuSample::default();
        for _ in 0..samples {
            self.read(&mut sample)?;
            /* undo current bias for raw sum (同 C 版) */
            sum.x += sample.accel.x + self.accel_bias.x;
            sum.y += sample.accel.y + self.accel_bias.y;
            sum.z += sample.accel.z + self.accel_bias.z;
            delay.delay_us(5000);
        }
        let n = samples as f32;
        let raw_mean = Vec3::new(sum.x / n, sum.y / n, sum.z / n);
        /* 理想: 水平静止 Z=+1g (9.80665 m/s²) */
        self.accel_bias = Vec3::new(raw_mean.x, raw_mean.y, raw_mean.z - 9.80665);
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

    pub fn is_ready(&self) -> bool {
        self.ready
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::cell::{Cell, RefCell};
    use std::collections::BTreeMap;
    use std::vec::Vec;

    /* ---------- Mock I2C: 按 (bank, reg) 寻址, 写 0x7F 切 bank — 模拟真实芯片 ---------- */

    #[derive(Default)]
    struct MockI2c {
        bank: Cell<u8>,
        regs: RefCell<BTreeMap<(u8, u8), u8>>,
        log: RefCell<Vec<(u8, u8, u8)>>, // (bank, reg, val)
    }

    impl embedded_hal::i2c::ErrorType for MockI2c {
        type Error = core::convert::Infallible;
    }

    impl I2c for MockI2c {
        fn read(&mut self, _addr: u8, buf: &mut [u8]) -> Result<(), Self::Error> {
            for b in buf.iter_mut() {
                *b = 0;
            }
            Ok(())
        }
        fn write(&mut self, _addr: u8, bytes: &[u8]) -> Result<(), Self::Error> {
            if bytes.len() == 2 {
                let (reg, val) = (bytes[0], bytes[1]);
                if reg == R0_BANK_SEL {
                    self.bank.set((val >> 4) & 0x0F);
                }
                self.log.borrow_mut().push((self.bank.get(), reg, val));
                self.regs.borrow_mut().insert((self.bank.get(), reg), val);
            }
            Ok(())
        }
        fn write_read(
            &mut self,
            _addr: u8,
            bytes: &[u8],
            buf: &mut [u8],
        ) -> Result<(), Self::Error> {
            let bank = self.bank.get();
            let reg = bytes[0];
            let regs = self.regs.borrow();
            for (i, b) in buf.iter_mut().enumerate() {
                *b = regs.get(&(bank, reg.wrapping_add(i as u8))).copied().unwrap_or(0);
            }
            Ok(())
        }
        fn transaction(
            &mut self,
            _addr: u8,
            _ops: &mut [embedded_hal::i2c::Operation<'_>],
        ) -> Result<(), Self::Error> {
            Ok(())
        }
    }

    struct NoDelay;
    impl DelayUs for NoDelay {
        fn delay_us(&mut self, _us: u32) {}
    }

    fn mock_with_id() -> MockI2c {
        let m = MockI2c::default();
        m.regs.borrow_mut().insert((0, R0_WHO_AM_I), ICM20948_ID);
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
        let mut icm = Icm20948::new(mock_with_id(), 0x68);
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
        assert_eq!(find(0, R0_USER_CTRL), Some(0x20));
        assert_eq!(find(3, R3_I2C_MST_CTRL), Some(0x17));
        assert_eq!(find(3, R3_SLV0_ADDR), Some(AK_ADDR | 0x80));
        assert_eq!(find(3, R3_SLV0_REG), Some(AK_ST1));
        assert_eq!(find(3, R3_SLV0_CTRL), Some(0x89));
        assert_eq!(find(3, R3_SLV1_ADDR), Some(AK_ADDR));
        assert_eq!(find(3, R3_SLV1_REG), Some(AK_CNTL2));
        assert_eq!(find(3, R3_SLV0_DO), Some(0x02));
        assert_eq!(find(3, R3_SLV1_CTRL), Some(0x81));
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
        let mut icm = Icm20948::new(m, 0x68);
        assert_eq!(
            icm.init(&mut NoDelay, 400, 8, 1000),
            Err(IcmError::BadId(0x00))
        );
    }

    #[test]
    fn read_scales_and_bias() {
        let mock = mock_with_id();
        let mut icm = Icm20948::new(mock, 0x68);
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
        let mut icm = Icm20948::new(mock, 0x68);
        icm.init(&mut NoDelay, 400, 8, 1000).unwrap();

        // 恒定 gyro x = 1638 (offset 6,7) → 49.99 dps
        inject_data(&icm.i2c, 6, 0x06, 0x66);

        icm.calibrate_gyro(10, &mut NoDelay).unwrap();
        assert!((icm.gyro_bias().x - 49.9878).abs() < 0.01);

        // 之后的 read 应减去 bias
        let mut s = ImuSample::default();
        icm.read(&mut s).unwrap();
        assert!(s.gyro.x.abs() < 1e-3, "gyro.x={}", s.gyro.x);
    }

    #[test]
    fn accel_calibration() {
        let mock = mock_with_id();
        let mut icm = Icm20948::new(mock, 0x68);
        icm.init(&mut NoDelay, 400, 8, 1000).unwrap();

        // 水平静置: ax=ay=0, az = 16384 → 16384*(8*9.80665/32768) = 39.227 m/s² (4g)
        inject_data(&icm.i2c, 4, 0x40, 0x00);

        icm.calibrate_accel(10, &mut NoDelay).unwrap();
        // bias.z = 4.903 - 9.80665 = -4.903
        // bias.z = 39.227 - 9.80665 = 29.42
        assert!((icm.accel_bias().z - 29.4199).abs() < 0.01);

        // 之后的 read: z ≈ 9.80665 (校准后归一化到 1g)
        let mut s = ImuSample::default();
        icm.read(&mut s).unwrap();
        assert!((s.accel.z - 9.80665).abs() < 1e-2, "az={}", s.accel.z);
    }

    #[test]
    fn not_ready() {
        let mut icm = Icm20948::new(MockI2c::default(), 0x68);
        let mut s = ImuSample::default();
        assert_eq!(icm.read(&mut s), Err(IcmError::NotReady));
    }

    #[test]
    fn self_test_ok() {
        let mut icm = Icm20948::new(mock_with_id(), 0x68);
        icm.init(&mut NoDelay, 400, 8, 1000).unwrap();
        assert!(icm.self_test().is_ok());
    }

    #[test]
    fn scale_formulas() {
        assert!((accel_scale_for_range(8) - 8.0 * 9.80665 / 32768.0).abs() < 1e-6);
        assert!((gyro_scale_for_range(1000) - 1000.0 / 32768.0).abs() < 1e-6);
    }

    #[test]
    fn mag_little_endian() {
        let mock = mock_with_id();
        let mut icm = Icm20948::new(mock, 0x68);
        icm.init(&mut NoDelay, 400, 8, 1000).unwrap();

        // EXT_SENS_DATA (0x3B) AK09916 HXL/HXH 小端: x = 0x01FF = 511
        {
            let mut regs = icm.i2c.regs.borrow_mut();
            regs.insert((0, R3_EXT_SENS_DATA), 0xFF);
            regs.insert((0, R3_EXT_SENS_DATA + 1), 0x01);
        }
        let mut s = ImuSample::default();
        icm.read(&mut s).unwrap();
        assert_eq!(s.mag.x, 511.0);
    }
}
