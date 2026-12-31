//! pacer-core: PACER 飞控核心算法库
//!
//! 纯逻辑模块：pid / filter / attitude / altitude / quad_mixer / remote_fsm / telemetry / config
//! 无硬件依赖，可在宿主机完整单测，embedded 目标 (thumbv7em-none-eabihf) 下使用 libm。

#![no_std]

#[cfg(test)]
extern crate std;

pub mod altitude;
pub mod attitude;
pub mod baro_boundary;
pub mod battery;
pub mod bias_store;
pub mod bootlog;
pub mod cmd_frame;
pub mod cli;
pub mod config;
pub mod control;
pub mod dbg_frame;
pub mod filter;
pub mod flight;
pub mod flight_log;
pub mod flow_gps_arbiter;
pub mod gps;
pub mod gps_boundary;
pub mod icm20948;
pub mod imu_types;
pub mod math_util;
pub mod mavlink;
pub mod mag_quality;
pub mod mag_calib;
pub mod mixer;
pub mod motor;
pub mod optical_flow;
pub mod params;
pub mod pid;
pub mod pmw3901;
pub mod pos_boundary;
pub mod position;
pub mod quad_mixer;
pub mod remote_fsm;
pub mod rst_store;
pub mod sensor_input;
pub mod telemetry;
pub mod vl53l1x;

pub use altitude::{AltitudeEstimator, AltitudeHold};
pub use attitude::{AttMode, AttitudeCtrl};
pub use control::{ControlLoop, TickInput, TickOutput};
pub use filter::{Filter, FilterConfig, FilterType};
pub use flight_log::{FlightLog, LogEntry, RawImuCapture, RawImuStop, RAW_IMU_CAP, FLIGHT_LOG_CAP};
pub use flow_gps_arbiter::{
    FlowGpsArbiter, FlowGpsArbiterConfig, PosSourceKind, FLOW_POS_JUMP_LIMIT_M,
};
pub use gps::{Gps, GpsFix, GpsQualityConfig, HomePoint, LocalPos, local_pos_from_fix};
pub use gps_boundary::{GpsBoundary, GpsStatus};
pub use mixer::{FaultAction, Mixer, MotorMix, MOTOR_CH_MAX, QUAD_MOTOR_CH};
pub use mag_quality::{MagQuality, MagQualityConfig, MagStatus};
pub use mag_calib::{
    MagCalibFail, MagHardIronCalib, MAG_CALIB_MIN_SAMPLES, MAG_CALIB_MIN_SECONDS,
    MAG_CALIB_MIN_SPAN_LSB,
};
pub use imu_types::{Attitude, ImuSample, Vec3};
pub use params::{ParamError, Params, PARAM_COUNT, PARAM_TABLE};
pub use pid::Pid;
pub use pmw3901::{MotionFrame, Poll as PmwPoll, Pmw3901, PmwError, SpiDev, CHIP_ID, CHIP_ID_INVERSE};
pub use pos_boundary::{PosBoundary, PosHealthConfig, PosStatus};
pub use optical_flow::{
    FlowFrame, FlowReject, FlowVelocity, OpticalFlowConfig, OpticalFlowIntegrator,
    flow_velocity, frame_is_fresh,
};
pub use quad_mixer::{MixerConfig, QuadMixer};
pub use remote_fsm::{RemoteCmd, RemoteFsm, RemoteFreshness};
pub use sensor_input::{SampleStatus, TofBoundary, TofHealthConfig};
pub use telemetry::{TelemetryData, TELEM_FRAME_SIZE};