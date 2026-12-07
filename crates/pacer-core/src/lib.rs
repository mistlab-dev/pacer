//! pacer-core: PACER 飞控核心算法库
//!
//! 从 C 版固件逐行移植：pid / filter / attitude / quad_mixer / remote_fsm / telemetry / config
//! 无硬件依赖，可在宿主机完整单测，embedded 目标 (thumbv7em-none-eabihf) 下使用 libm。

#![no_std]

#[cfg(test)]
extern crate std;

pub mod attitude;
pub mod altitude;
pub mod battery;
pub mod cmd_frame;
pub mod cli;
pub mod config;
pub mod filter;
pub mod flight;
pub mod icm20948;
pub mod imu_types;
pub mod math_util;
pub mod motor;
pub mod pid;
pub mod quad_mixer;
pub mod remote_fsm;
pub mod telemetry;

pub use attitude::{AttMode, AttitudeCtrl};
pub use filter::{Filter, FilterConfig, FilterType};
pub use imu_types::{Attitude, ImuSample, Vec3};
pub use pid::Pid;
pub use quad_mixer::{MixerConfig, QuadMixer};
pub use remote_fsm::{RemoteCmd, RemoteFsm};
pub use telemetry::{TelemetryData, TELEM_FRAME_SIZE};
