//! 电池电压检测 — 纯逻辑移植自 C 版 `src/hal/battery.c`
//!
//! ADC1 通道 5 (PA5), 12-bit, VREF 3.3V。
//! 分压网络: R1=33kΩ (上臂), R2=10kΩ (下臂) → 分压比 0.2326。
//!   ADC_value = V_bat × 0.2326 / 3.3 × 4095
//!   V_bat    = ADC_value × 3.3 / 4095 / 0.2326
//! 滤波: 8 点滑动平均。

#![allow(dead_code)]

use crate::config::{CFG_BATTERY_CRITICAL_V, CFG_BATTERY_WARNING_V};

pub const VREF: f32 = 3.3;
pub const ADC_RESOLUTION: f32 = 4095.0;
pub const DIVIDER_RATIO: f32 = 0.2326; // R2/(R1+R2) = 10/(33+10)
pub const BAT_FILTER_SIZE: usize = 8;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BatteryStatus {
    Ok,
    Warning,
    Critical,
}

/// 原始 ADC → 电压 (对应 C `raw_to_voltage`)
pub fn raw_to_voltage(raw: u16) -> f32 {
    raw as f32 * VREF / ADC_RESOLUTION / DIVIDER_RATIO
}

/// 电压 → 状态 (对应 C `battery_get_status`)
pub fn voltage_to_status(v: f32) -> BatteryStatus {
    if v < CFG_BATTERY_CRITICAL_V {
        BatteryStatus::Critical
    } else if v < CFG_BATTERY_WARNING_V {
        BatteryStatus::Warning
    } else {
        BatteryStatus::Ok
    }
}

/// 滑动平均滤波器 (对应 C battery_update 里的 filter_buf 逻辑)
#[derive(Debug, Clone)]
pub struct BatteryFilter {
    buf: [u16; BAT_FILTER_SIZE],
    idx: usize,
    filled: bool,
}

impl Default for BatteryFilter {
    fn default() -> Self {
        Self::new()
    }
}

impl BatteryFilter {
    pub fn new() -> Self {
        BatteryFilter {
            buf: [0; BAT_FILTER_SIZE],
            idx: 0,
            filled: false,
        }
    }

    /// 推入一个采样，返回滤波后的电压
    /// (C 版在缓冲填满前也做平均 — 数值偏低；这里与 C 一致地全缓冲平均)
    pub fn push(&mut self, raw: u16) -> f32 {
        self.buf[self.idx] = raw;
        self.idx = (self.idx + 1) % BAT_FILTER_SIZE;
        if self.idx == 0 {
            self.filled = true;
        }
        let sum: u32 = self.buf.iter().map(|&v| v as u32).sum();
        raw_to_voltage((sum / BAT_FILTER_SIZE as u32) as u16)
    }

    pub fn is_filled(&self) -> bool {
        self.filled
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn raw_conversion() {
        // C 版注释: ADC=0 → 0V; 满量程 4095 → 4095*3.3/4095/0.2326 = 14.19V
        assert_eq!(raw_to_voltage(0), 0.0);
        let full = raw_to_voltage(4095);
        assert!((full - 14.19).abs() < 0.01, "full={}", full);
        // 12.6V (3S 满电) → raw = 12.6*0.2326/3.3*4095 ≈ 3632
        let v = raw_to_voltage(3632);
        assert!((v - 12.6).abs() < 0.05, "v={}", v);
    }

    #[test]
    fn status_thresholds() {
        // 3S LiPo: warning 10.5V, critical 9.6V
        assert_eq!(voltage_to_status(12.6), BatteryStatus::Ok);
        assert_eq!(voltage_to_status(10.6), BatteryStatus::Ok);
        assert_eq!(voltage_to_status(10.4), BatteryStatus::Warning);
        assert_eq!(voltage_to_status(9.7), BatteryStatus::Warning);
        assert_eq!(voltage_to_status(9.5), BatteryStatus::Critical);
    }

    #[test]
    fn moving_average() {
        let mut f = BatteryFilter::new();
        // 全部同一值 → 即为该值
        let mut v = 0.0;
        for _ in 0..BAT_FILTER_SIZE {
            v = f.push(3632);
        }
        assert!((v - 12.6).abs() < 0.05);
        assert!(f.is_filled());
    }

    #[test]
    fn filter_converges() {
        let mut f = BatteryFilter::new();
        for _ in 0..BAT_FILTER_SIZE {
            f.push(0);
        }
        // 之后切换到 12.6V, 8 个采样后收敛
        let mut v = 0.0;
        for _ in 0..BAT_FILTER_SIZE {
            v = f.push(3632);
        }
        assert!((v - 12.6).abs() < 0.05, "v={}", v);
    }
}
