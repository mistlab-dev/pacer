//! IMU 数据类型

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

/// 一帧 IMU 采样
#[derive(Debug, Clone, Copy, Default)]
pub struct ImuSample {
    pub accel: Vec3,   // m/s² (含 -1g 重力, 已校准)
    pub gyro: Vec3,    // 度/s (已去零偏)
    pub mag: Vec3,     // 原始磁通
    pub temperature: f32,
    pub timestamp_us: u64,
}

