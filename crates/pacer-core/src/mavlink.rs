//! MAVLink v2 编码 — common dialect 遥测映射
//!
//! 纯逻辑、无硬件依赖。固件侧用法：
//! ```ignore
//! let mut raw = MAVLinkV2MessageRaw::new();
//! raw.serialize_message_data(header, &data);
//! uart.write_all(raw.raw_bytes());
//! ```
//!
//! 映射（v2, common dialect, system_id=1, component_id=MAV_COMP_ID_AUTOPILOT1）：
//! - HEARTBEAT  @1Hz：机型/模式/状态
//! - ATTITUDE   @telem_hz：roll/pitch/yaw(rad) + 油门
//! - SYS_STATUS @telem_hz：电压(mV)/电流(0=不支持)/负载(0) + 传感器健康位
//!
//! 依赖 mavlink 0.21 `embedded,dialect-common`（no_std 兼容）。

#![allow(dead_code)]

use crate::telemetry::TelemetryData;

/// MAVLink 地址约定（飞控侧固定）
pub const PACER_SYSTEM_ID: u8 = 1;
/// MAV_COMP_ID_AUTOPILOT1
pub const PACER_COMPONENT_ID: u8 = 1;

/// 上位机/地面站地址约定（CLI MAVLink 回帧的目标）
pub const GCS_SYSTEM_ID: u8 = 255;
/// MAV_COMP_ID_GROUNDSTATION / -1 全站广播用 0
pub const GCS_COMPONENT_ID: u8 = 0;

/// 状态→MAV_STATE 映射
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MavAutopilotState {
    Standby,
    Active,
    Critical,
    Emergency,
}

/// HEARTBEAT 消息内容
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HeartbeatFields {
    /// CUSTOM_MODE：0=Disarmed/Standby, 1=Armed/Flying
    pub custom_mode: u32,
    /// MAV_MODE_FLAG：CUSTOM_MODE_ENABLED 常置，SAFETY_ARMED 随 armed
    pub base_mode: u8,
    /// MAV_STATE
    pub system_status: u8,
}

pub const MAV_MODE_FLAG_CUSTOM_MODE_ENABLED: u8 = 1;
pub const MAV_MODE_FLAG_SAFETY_ARMED: u8 = 128;

pub const MAV_TYPE_QUADROTOR: u32 = 2;
pub const MAV_AUTOPILOT_GENERIC: u32 = 12;

pub const MAV_STATE_STANDBY: u8 = 3;
pub const MAV_STATE_ACTIVE: u8 = 4;
pub const MAV_STATE_CRITICAL: u8 = 5;
pub const MAV_STATE_EMERGENCY: u8 = 6;

pub const MAV_SYS_STATUS_SENSOR_3D_GYRO: u32 = 1 << 1;
pub const MAV_SYS_STATUS_SENSOR_3D_ACCEL: u32 = 1 << 2;
pub const MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS: u32 = 1 << 13;
pub const MAV_SYS_STATUS_SENSOR_BATTERY: u32 = 1 << 25;

impl HeartbeatFields {
    pub fn from_state(
        armed: bool,
        flying: bool,
        _emergency: bool,
        autopilot_state: MavAutopilotState,
    ) -> Self {
        let mut base_mode = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
        if armed {
            base_mode |= MAV_MODE_FLAG_SAFETY_ARMED;
        }
        let system_status = match autopilot_state {
            MavAutopilotState::Standby => MAV_STATE_STANDBY,
            MavAutopilotState::Active => MAV_STATE_ACTIVE,
            MavAutopilotState::Critical => MAV_STATE_CRITICAL,
            MavAutopilotState::Emergency => MAV_STATE_EMERGENCY,
        };
        let custom_mode = if flying { 1 } else { 0 };
        Self { custom_mode, base_mode, system_status }
    }
}

/// ATTITUDE 消息内容（MAVLink 角度单位是 rad）
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct AttitudeFields {
    pub roll_rad: f32,
    pub pitch_rad: f32,
    pub yaw_rad: f32,
    /// roll speed rad/s（当前无 rate 遥测，置 0）
    pub rollspeed: f32,
    pub pitchspeed: f32,
    pub yawspeed: f32,
    /// 油门 -1~1（MAVLink 约定）
    pub throttle: f32,
}

impl AttitudeFields {
    pub fn from_telemetry(t: &TelemetryData) -> Self {
        Self {
            roll_rad: t.roll_deg.to_radians(),
            pitch_rad: t.pitch_deg.to_radians(),
            yaw_rad: t.yaw_deg.to_radians(),
            rollspeed: 0.0,
            pitchspeed: 0.0,
            yawspeed: 0.0,
            throttle: t.throttle.clamp(0.0, 1.0),
        }
    }
}

/// SYS_STATUS 消息内容
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SysStatusFields {
    /// 传感器健康位（MAV_SYS_STATUS_SENSOR_*）
    pub onboard_control_sensors_present: u32,
    pub onboard_control_sensors_enabled: u32,
    pub onboard_control_sensors_health: u32,
    /// mV
    pub voltage_battery: u16,
    /// mA（不支持置 -1）
    pub current_battery: i16,
    /// 剩余电量 0~100%，-1=未知（MAVLink i8）
    pub battery_remaining: i8,
}

pub const BAT_UNAVAILABLE: i16 = -1;

impl SysStatusFields {
    pub fn from_telemetry(t: &TelemetryData) -> Self {
        // gyro/accel/motor_outputs/battery 常置 present+enabled；健康位随 imu_ok（battery 除外，恒健康）
        let sensors = MAV_SYS_STATUS_SENSOR_3D_GYRO
            | MAV_SYS_STATUS_SENSOR_3D_ACCEL
            | MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS
            | MAV_SYS_STATUS_SENSOR_BATTERY;
        let healthy = if t.imu_ok { sensors } else { MAV_SYS_STATUS_SENSOR_BATTERY };
        Self {
            onboard_control_sensors_present: sensors,
            onboard_control_sensors_enabled: sensors,
            onboard_control_sensors_health: healthy,
            voltage_battery: (t.voltage * 1000.0).clamp(0.0, 65535.0) as u16,
            current_battery: BAT_UNAVAILABLE,
            battery_remaining: -1, // 未知
        }
    }
}

/// 遥测流调度：按 hz 决定本拍发哪些消息
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TelemSchedule {
    pub heartbeat_enabled: bool,
    pub attitude_enabled: bool,
    pub sys_status_enabled: bool,
}

/// hz 档位：心跳恒 1Hz；attitude/sys_status 随 telem_hz
/// 返回 (schedule, heartbeat_due, att_due)
/// `ticks_since_last`: 距上次遥测节拍经过的控制拍数
pub fn schedule(telem_hz: u8, control_hz: u32, elapsed_ticks: u32) -> (TelemSchedule, bool, bool) {
    // 心跳 1Hz
    let hb_due = elapsed_ticks >= control_hz;
    // attitude/sys_status 节拍
    let interval = (control_hz / (telem_hz as u32).max(1)).max(1);
    let att_due = elapsed_ticks >= interval;
    (
        TelemSchedule {
            heartbeat_enabled: true,
            attitude_enabled: true,
            sys_status_enabled: true,
        },
        hb_due,
        att_due,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tel(armed: bool, flying: bool, emergency: bool, imu_ok: bool, v: f32, thr: f32) -> TelemetryData {
        TelemetryData {
            roll_deg: 90.0,
            pitch_deg: -45.0,
            yaw_deg: 180.0,
            throttle: thr,
            voltage: v,
            armed,
            flying,
            emergency,
            imu_ok,
        }
    }

    #[test]
    fn heartbeat_disarmed_standby() {
        let h = HeartbeatFields::from_state(false, false, false, MavAutopilotState::Standby);
        assert_eq!(h.custom_mode, 0);
        assert_eq!(h.base_mode, MAV_MODE_FLAG_CUSTOM_MODE_ENABLED);
        assert_eq!(h.system_status, MAV_STATE_STANDBY);
    }

    #[test]
    fn heartbeat_armed_flying_active() {
        let h = HeartbeatFields::from_state(true, true, false, MavAutopilotState::Active);
        assert_eq!(h.custom_mode, 1);
        assert_eq!(h.base_mode, MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | MAV_MODE_FLAG_SAFETY_ARMED);
        assert_eq!(h.system_status, MAV_STATE_ACTIVE);
    }

    #[test]
    fn heartbeat_emergency() {
        let h = HeartbeatFields::from_state(true, true, true, MavAutopilotState::Emergency);
        assert_eq!(h.system_status, MAV_STATE_EMERGENCY);
    }

    #[test]
    fn attitude_deg_to_rad() {
        let t = tel(true, true, false, true, 7.4, 0.5);
        let a = AttitudeFields::from_telemetry(&t);
        assert!((a.roll_rad - core::f32::consts::FRAC_PI_2).abs() < 1e-5);
        assert!((a.pitch_rad + core::f32::consts::FRAC_PI_4).abs() < 1e-5);
        assert!((a.yaw_rad - core::f32::consts::PI).abs() < 1e-5);
        assert!((a.throttle - 0.5).abs() < 1e-6);
    }

    #[test]
    fn attitude_throttle_clamped() {
        let t = tel(false, false, false, true, 7.4, 1.5);
        let a = AttitudeFields::from_telemetry(&t);
        assert!((a.throttle - 1.0).abs() < 1e-6);
    }

    #[test]
    fn sys_status_healthy() {
        let t = tel(true, true, false, true, 7.4, 0.5);
        let s = SysStatusFields::from_telemetry(&t);
        assert_eq!(
            s.onboard_control_sensors_health & MAV_SYS_STATUS_SENSOR_3D_GYRO,
            MAV_SYS_STATUS_SENSOR_3D_GYRO
        );
        assert_eq!(
            s.onboard_control_sensors_health & MAV_SYS_STATUS_SENSOR_3D_ACCEL,
            MAV_SYS_STATUS_SENSOR_3D_ACCEL
        );
        assert_eq!(s.voltage_battery, 7400);
        assert_eq!(s.current_battery, -1);
        assert_eq!(s.battery_remaining, -1);
    }

    #[test]
    fn sys_status_imu_down() {
        let t = tel(false, false, false, false, 3.0, 0.0);
        let s = SysStatusFields::from_telemetry(&t);
        // gyro/accel 不健康，battery 常健康
        assert_eq!(s.onboard_control_sensors_health & MAV_SYS_STATUS_SENSOR_3D_GYRO, 0);
        assert_eq!(s.onboard_control_sensors_health & MAV_SYS_STATUS_SENSOR_3D_ACCEL, 0);
        assert_ne!(
            s.onboard_control_sensors_health & MAV_SYS_STATUS_SENSOR_BATTERY, 0
        );
        assert_eq!(s.voltage_battery, 3000);
    }

    #[test]
    fn sys_status_voltage_clamp() {
        let mut t = tel(false, false, false, true, 0.0, 0.0);
        t.voltage = -1.0;
        let s = SysStatusFields::from_telemetry(&t);
        assert_eq!(s.voltage_battery, 0);
        t.voltage = 100.0;
        let s = SysStatusFields::from_telemetry(&t);
        assert_eq!(s.voltage_battery, 65535);
    }

    #[test]
    fn schedule_1hz() {
        let (_, hb_due, att_due) = schedule(1, 400, 0);
        assert!(!hb_due && !att_due);
        let (_, hb_due, att_due) = schedule(1, 400, 399);
        assert!(!hb_due && !att_due);
        let (_, hb_due, att_due) = schedule(1, 400, 400);
        assert!(hb_due && att_due);
    }

    #[test]
    fn schedule_10hz() {
        // att 40 拍一次，hb 400 拍一次
        let (_, hb_due, att_due) = schedule(10, 400, 40);
        assert!(!hb_due && att_due);
        let (_, hb_due, att_due) = schedule(10, 400, 400);
        assert!(hb_due && att_due);
    }

    #[test]
    fn schedule_zero_hz_guard() {
        // hz=0 不 panic（除零防护），退化为 1Hz
        let (_, hb_due, att_due) = schedule(0, 400, 400);
        assert!(hb_due && att_due);
    }
}
