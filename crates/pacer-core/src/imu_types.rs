//! IMU 数据类型 — 移植自 C 版 `include/sensor/imu.h`

#![allow(dead_code)]

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Vec3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

impl Vec3 {
    pub const ZERO: Vec3 = Vec3 { x: 0.0, y: 0.0, z: 0.0 };

    pub fn new(x: f32, y: f32, z: f32) -> Self {
        Vec3 { x, y, z }
    }
}

/// 姿态角 (度)
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Attitude {
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
}

/// 一帧 IMU 采样 (移植自 C `imu_sample_t`)
#[derive(Debug, Clone, Copy, Default)]
pub struct ImuSample {
    pub accel: Vec3,   // m/s² (含 -1g 重力, 已校准)
    pub gyro: Vec3,    // 度/s (已去零偏)
    pub mag: Vec3,     // 原始磁通
    pub temperature: f32,
    pub timestamp_us: u64,
}

#[derive(Debug, Clone, Copy)]
pub struct ImuConfig {
    pub i2c_addr: u8,
    pub sample_rate_hz: u16,
    pub accel_range_g: i32,
    pub gyro_range_dps: i32,
}

impl Default for ImuConfig {
    fn default() -> Self {
        ImuConfig {
            i2c_addr: crate::config::CFG_IMU_I2C_ADDR,
            sample_rate_hz: crate::config::CFG_IMU_SAMPLE_HZ,
            accel_range_g: crate::config::CFG_IMU_ACCEL_RANGE_G,
            gyro_range_dps: crate::config::CFG_IMU_GYRO_RANGE_DPS,
        }
    }
}
