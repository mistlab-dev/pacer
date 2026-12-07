//! pacer-sim —— PACER 宿主机仿真器
//!
//! 把固件 400Hz 每拍的输入输出搬到 PC 上：刚体模型 + IMU 合成 + 场景脚本，
//! 让 `pacer-core::control::ControlLoop` 在无硬件条件下跑真闭环。

pub mod plant;
pub mod scenario;

pub use plant::{synth_sample, Noise, Plant};
pub use scenario::{all, Report, Rig};