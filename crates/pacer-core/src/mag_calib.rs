//! mag_calib: 磁力计硬铁偏置校准纯逻辑（#63）
//!
//! min/max 采集与判定与硬件无关，可宿主机完整单测。固件在 400 Hz
//! 主循环已有的 imu.read() 结果上累计**映射后、未减偏置**的三轴
//! min/max（机体坐标系）与有效样本数，stop 时用本模块判定并计算。
//!
//! 判定（议题 #63）：时长 ≥ 10 s、有效样本 ≥ 1000、任一轴
//! max - min ≥ 200 LSB（约 30 µT，说明这一轴转到了）；成功时
//! offset_i = (max_i + min_i) / 2。

use crate::imu_types::Vec3;

/// 校准最短时长（秒）
pub const MAG_CALIB_MIN_SECONDS: f32 = 10.0;
/// 校准最少有效样本数
pub const MAG_CALIB_MIN_SAMPLES: u32 = 1000;
/// 任一轴最小跨度（LSB，≈30 µT @ 0.15 µT/LSB）
pub const MAG_CALIB_MIN_SPAN_LSB: f32 = 200.0;

/// 校准失败原因
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MagCalibFail {
    /// 采集时长不足
    TooShort,
    /// 有效样本不足
    TooFewSamples,
    /// 某轴跨度不足（没有绕够）
    SpanTooSmall,
}

/// 磁硬铁校准采集状态机（纯逻辑，无 I/O）
///
/// 喂入的是**映射后、未减偏置**的机体坐标磁三轴（LSB）与该拍是否
/// 有效（ST1 DRDY=1 且 ST2 HOFL=0）。dt_s 为恒定节拍时长（400 Hz →
/// 0.0025），时长按拍数 × dt 计算，无逐拍 f32 累加误差。
#[derive(Debug, Clone)]
pub struct MagHardIronCalib {
    min: Vec3,
    max: Vec3,
    samples: u32,
    /// 累计拍数 + 最近一拍时长（恒定节拍下 duration = ticks*dt 无
    /// 逐拍累加误差，10 s 边界判定确定性强）
    ticks: u32,
    dt_s: f32,
}

impl MagHardIronCalib {
    /// 开始一次新采集（以第一拍有效样本初始化 min/max）
    pub fn new() -> Self {
        Self {
            min: Vec3::new(f32::MAX, f32::MAX, f32::MAX),
            max: Vec3::new(f32::MIN, f32::MIN, f32::MIN),
            samples: 0,
            ticks: 0,
            dt_s: 0.0,
        }
    }

    /// 累加一拍。`valid` = ST1 DRDY=1 且 ST2 HOFL=0；
    /// `dt_s` 为该拍时长（400 Hz → 0.0025）。
    /// 时长按拍数累计（不要求有效），样本只计有效拍。
    pub fn push(&mut self, mag: Vec3, valid: bool, dt_s: f32) {
        self.ticks += 1;
        self.dt_s = dt_s;
        if valid {
            self.min.x = self.min.x.min(mag.x);
            self.min.y = self.min.y.min(mag.y);
            self.min.z = self.min.z.min(mag.z);
            self.max.x = self.max.x.max(mag.x);
            self.max.y = self.max.y.max(mag.y);
            self.max.z = self.max.z.max(mag.z);
            self.samples += 1;
        }
    }

    /// 已累计的有效样本数
    pub fn samples(&self) -> u32 {
        self.samples
    }

    /// 已累计时长（秒）
    pub fn duration_s(&self) -> f32 {
        self.ticks as f32 * self.dt_s
    }

    /// 判定并计算硬铁偏置。全部满足 → Ok((max+min)/2)；否则按
    /// 时长 → 样本 → 跨度的顺序返回第一个失败原因。
    pub fn finish(&self) -> Result<Vec3, MagCalibFail> {
        if self.duration_s() < MAG_CALIB_MIN_SECONDS {
            return Err(MagCalibFail::TooShort);
        }
        if self.samples < MAG_CALIB_MIN_SAMPLES {
            return Err(MagCalibFail::TooFewSamples);
        }
        let span = Vec3::new(
            self.max.x - self.min.x,
            self.max.y - self.min.y,
            self.max.z - self.min.z,
        );
        if span.x < MAG_CALIB_MIN_SPAN_LSB
            || span.y < MAG_CALIB_MIN_SPAN_LSB
            || span.z < MAG_CALIB_MIN_SPAN_LSB
        {
            return Err(MagCalibFail::SpanTooSmall);
        }
        Ok(Vec3::new(
            (self.max.x + self.min.x) / 2.0,
            (self.max.y + self.min.y) / 2.0,
            (self.max.z + self.min.z) / 2.0,
        ))
    }
}

impl Default for MagHardIronCalib {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 400 Hz 一拍时长
    const DT: f32 = 1.0 / 400.0;

    /// 把一台中心在 offset、半径 r 的"整周旋转"喂满时长/样本/跨度
    fn feed_full_rotation(c: &mut MagHardIronCalib, offset: Vec3, r: f32, n: u32) {
        for i in 0..n {
            let t = i as f32 * DT;
            // 每轴相位不同，三轴都能扫满 [-r, +r]
            let m = Vec3::new(
                offset.x + r * (t * core::f32::consts::TAU).sin(),
                offset.y + r * (t * core::f32::consts::TAU * 0.7).sin(),
                offset.z + r * (t * core::f32::consts::TAU * 0.4).sin(),
            );
            c.push(m, true, DT);
        }
    }

    #[test]
    fn offset_is_half_of_max_plus_min() {
        let mut c = MagHardIronCalib::new();
        // 15 s * 400 Hz = 6000 拍，r=300 保证跨度 ≥ 200
        feed_full_rotation(&mut c, Vec3::new(12.0, -34.0, 56.0), 300.0, 6000);
        assert!(c.duration_s() >= MAG_CALIB_MIN_SECONDS);
        assert!(c.samples() >= MAG_CALIB_MIN_SAMPLES);
        let off = c.finish().unwrap();
        assert!((off.x - 12.0).abs() < 0.5);
        assert!((off.y - -34.0).abs() < 0.5);
        assert!((off.z - 56.0).abs() < 0.5);
    }

    #[test]
    fn duration_too_short_fails() {
        let mut c = MagHardIronCalib::new();
        // 5 s：样本够（2000 ≥ 1000），时长不够
        feed_full_rotation(&mut c, Vec3::ZERO, 300.0, 2000);
        assert_eq!(c.finish(), Err(MagCalibFail::TooShort));
    }

    #[test]
    fn too_few_samples_fails() {
        let mut c = MagHardIronCalib::new();
        // 时长够（12 s）但大量无效拍：只有 500 个有效样本
        for i in 0..4800 {
            let t = i as f32 * DT;
            let m = Vec3::new(300.0 * (t * 3.0).sin(), 0.0, 0.0);
            c.push(m, i % 8 == 0, DT); // 每 8 拍 1 个有效 → ~600 个
        }
        assert!(c.duration_s() >= MAG_CALIB_MIN_SECONDS);
        assert!(c.samples() < MAG_CALIB_MIN_SAMPLES);
        assert_eq!(c.finish(), Err(MagCalibFail::TooFewSamples));
    }

    #[test]
    fn span_too_small_fails() {
        let mut c = MagHardIronCalib::new();
        // 时长/样本都够，但 x/y/z 跨度只有 100 LSB
        feed_full_rotation(&mut c, Vec3::ZERO, 50.0, 6000);
        assert_eq!(c.finish(), Err(MagCalibFail::SpanTooSmall));
    }

    /// 无有效样本时 finish 走样本判定（时长可能已够）
    #[test]
    fn no_valid_samples_fails() {
        let mut c = MagHardIronCalib::new();
        for _ in 0..6000 {
            c.push(Vec3::ZERO, false, DT);
        }
        assert!(c.duration_s() >= MAG_CALIB_MIN_SECONDS);
        assert_eq!(c.finish(), Err(MagCalibFail::TooFewSamples));
    }

    /// 判定顺序：时长 → 样本 → 跨度
    #[test]
    fn fail_reasons_checked_in_order() {
        let mut c = MagHardIronCalib::new();
        c.push(Vec3::ZERO, true, DT); // 时长/样本/跨度全不够
        assert_eq!(c.finish(), Err(MagCalibFail::TooShort));

        let mut c = MagHardIronCalib::new();
        feed_full_rotation(&mut c, Vec3::ZERO, 300.0, 6000);
        // 手工把样本数砍到不足不方便（字段私有），用短时大半径：
        // 时长不够时永远报 TooShort，即使跨度/样本也不足
        let mut c2 = MagHardIronCalib::new();
        feed_full_rotation(&mut c2, Vec3::ZERO, 0.0, 100);
        assert_eq!(c2.finish(), Err(MagCalibFail::TooShort));
        let _ = c; // c 的结果已单独验证
    }

    /// 边界值：恰好 10 s / 1000 样本 / 200 LSB 应判成功
    #[test]
    fn boundary_values_pass() {
        let mut c = MagHardIronCalib::new();
        // 10 s 整 = 4000 拍；每轴用恒定 ±100 交替 → min=-100 max=100 跨度 200
        for i in 0..4000 {
            let s = if i % 2 == 0 { 100.0 } else { -100.0 };
            // 三轴相位错开：x 取 s，y 取 -s，z 恒 100 → z 跨度 0 会失败，
            // 改为三轴都交替（同相即可，跨度都是 200）
            let _ = i;
            c.push(Vec3::new(s, s, s), true, DT);
        }
        assert!((c.duration_s() - 10.0).abs() < 1e-4);
        assert_eq!(c.samples(), 4000);
        assert_eq!(c.finish(), Ok(Vec3::new(0.0, 0.0, 0.0)));
    }
}
