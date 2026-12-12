//! 四旋翼姿态控制器 — 串级 PID（rate / angle 双模式）
//!
//! 角速度环 (内环): error = target_rate - gyro_rate → PID → 混控校正量
//! 角度环 (外环, 自稳): error = target_angle - angle → PID → 目标角速度

use crate::config::*;
use crate::imu_types::{Attitude, ImuSample};
use crate::math_util::clampf;
use crate::pid::Pid;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AttMode {
    Rate,
    Angle,
}

#[derive(Debug, Clone, Default)]
pub struct AttitudeDebug {
    pub roll: f32,
    pub pitch: f32,
    pub roll_rate: f32,
    pub pitch_rate: f32,
    pub yaw_rate: f32,
    pub roll_target: f32,
    pub pitch_target: f32,
    pub yaw_target: f32,
}

#[derive(Debug, Clone, Default)]
pub struct AttitudeOutput {
    pub throttle: f32,
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
}

/// 对应 C `attitude_ctrl_t`
#[derive(Debug, Clone)]
pub struct AttitudeCtrl {
    pub pid_roll_rate: Pid,
    pub pid_pitch_rate: Pid,
    pub pid_yaw_rate: Pid,
    pub pid_roll_angle: Pid,
    pub pid_pitch_angle: Pid,

    mode: AttMode,
    enabled: bool,

    target_throttle: f32,
    target_roll: f32,
    target_pitch: f32,
    target_yaw_rate: f32,

    /// 陀螺一阶低通时间常数（s），默认约 40Hz
    pub gyro_tau: f32,
    /// 陀螺低通状态
    gyro_lp: [f32; 3],
    pub output: AttitudeOutput,
    pub debug: AttitudeDebug,
}

impl Default for AttitudeCtrl {
    fn default() -> Self {
        Self::new()
    }
}

impl AttitudeCtrl {
    /// 对应 C `attitude_init`
    pub fn new() -> Self {
        AttitudeCtrl {
            pid_roll_rate: Pid::new(
                CFG_QUAD_ROLL_RATE_KP,
                CFG_QUAD_ROLL_RATE_KI,
                CFG_QUAD_ROLL_RATE_KD,
                0.5, // 积分限幅
                1.0, // 输出限幅 -1~+1
            ),
            pid_pitch_rate: Pid::new(
                CFG_QUAD_PITCH_RATE_KP,
                CFG_QUAD_PITCH_RATE_KI,
                CFG_QUAD_PITCH_RATE_KD,
                0.5,
                1.0,
            ),
            pid_yaw_rate: Pid::new(
                CFG_QUAD_YAW_RATE_KP,
                CFG_QUAD_YAW_RATE_KI,
                CFG_QUAD_YAW_RATE_KD,
                0.3,
                1.0,
            ),
            pid_roll_angle: Pid::new(
                CFG_QUAD_ROLL_ANGLE_KP,
                CFG_QUAD_ROLL_ANGLE_KI,
                CFG_QUAD_ROLL_ANGLE_KD,
                10.0,
                CFG_QUAD_MAX_ROLL_RATE,
            ),
            pid_pitch_angle: Pid::new(
                CFG_QUAD_PITCH_ANGLE_KP,
                CFG_QUAD_PITCH_ANGLE_KI,
                CFG_QUAD_PITCH_ANGLE_KD,
                10.0,
                CFG_QUAD_MAX_PITCH_RATE,
            ),
            mode: AttMode::Rate,
            enabled: false,
            target_throttle: 0.0,
            target_roll: 0.0,
            target_pitch: 0.0,
            target_yaw_rate: 0.0,
            gyro_tau: 0.004,
            gyro_lp: [0.0; 3],
            output: AttitudeOutput::default(),
            debug: AttitudeDebug::default(),
        }
    }

    pub fn mode(&self) -> AttMode {
        self.mode
    }

    pub fn is_enabled(&self) -> bool {
        self.enabled
    }

    /// 对应 C `attitude_update`
    pub fn update(&mut self, att: &Attitude, sample: &ImuSample, dt: f32) -> &AttitudeOutput {
        if !self.enabled {
            self.output = AttitudeOutput::default();
            return &self.output;
        }

        /* 陀螺先低通再进速率环 */
        //
        // 速率环是 P + D，D 又是差分：400Hz 原始陀螺噪声经差分放大后会把 D 项顶到限幅，
        // 四路电机每拍在 0/1 之间抖振（仿真第一版就是这样，平均推力比指令高 0.3）。
        // 先在 40Hz 压一遍噪声，D 项才有意义。
        let alpha = if self.gyro_tau > 1e-6 { dt / (self.gyro_tau + dt) } else { 1.0 };
        let raw = [sample.gyro.x, sample.gyro.y, sample.gyro.z];
        for i in 0..3 {
            self.gyro_lp[i] += (raw[i] - self.gyro_lp[i]) * alpha;
        }

        let roll_rate = self.gyro_lp[0];
        let pitch_rate = self.gyro_lp[1];
        let yaw_rate = self.gyro_lp[2];

        let mut target_roll_rate = self.target_roll;
        let mut target_pitch_rate = self.target_pitch;
        let target_yaw_rate = self.target_yaw_rate;

        if self.mode == AttMode::Angle {
            /* 外环: 角度 PID → 目标角速度 */
            let roll_angle_error = self.target_roll - att.roll;
            let pitch_angle_error = self.target_pitch - att.pitch;
            target_roll_rate = self.pid_roll_angle.compute(roll_angle_error, dt);
            target_pitch_rate = self.pid_pitch_angle.compute(pitch_angle_error, dt);
        }

        /* 内环: 角速度 PID → 混控校正量 */
        let roll_error = target_roll_rate - roll_rate;
        let pitch_error = target_pitch_rate - pitch_rate;
        let yaw_error = target_yaw_rate - yaw_rate;

        let roll_out = self.pid_roll_rate.compute(roll_error, dt);
        let pitch_out = self.pid_pitch_rate.compute(pitch_error, dt);
        let yaw_out = self.pid_yaw_rate.compute(yaw_error, dt);

        self.output = AttitudeOutput {
            throttle: self.target_throttle,
            roll: clampf(roll_out, -1.0, 1.0),
            pitch: clampf(pitch_out, -1.0, 1.0),
            yaw: clampf(yaw_out, -1.0, 1.0),
        };

        self.debug = AttitudeDebug {
            roll: att.roll,
            pitch: att.pitch,
            roll_rate,
            pitch_rate,
            yaw_rate,
            roll_target: self.target_roll,
            pitch_target: self.target_pitch,
            yaw_target: target_yaw_rate,
        };

        &self.output
    }

    /// 对应 C `attitude_set_input`
    pub fn set_input(&mut self, throttle: f32, roll_stick: f32, pitch_stick: f32, yaw_stick: f32) {
        self.target_throttle = clampf(throttle, 0.0, 1.0);
        self.target_yaw_rate = yaw_stick * CFG_QUAD_MAX_YAW_RATE;

        if self.mode == AttMode::Angle {
            /* 遥控杆 → 目标角度 */
            self.target_roll = roll_stick * CFG_QUAD_MAX_ANGLE;
            self.target_pitch = pitch_stick * CFG_QUAD_MAX_ANGLE;
        } else {
            /* 遥控杆 → 目标角速度 */
            self.target_roll = roll_stick * CFG_QUAD_MAX_ROLL_RATE;
            self.target_pitch = pitch_stick * CFG_QUAD_MAX_PITCH_RATE;
        }
    }

    /// 当前目标油门（最近一次 set_input 的值，降落切入时作起始油门参考）
    pub fn throttle(&self) -> f32 {
        self.target_throttle
    }

    /// 对应 C `attitude_set_mode`
    pub fn set_mode(&mut self, mode: AttMode) {
        if self.mode != mode {
            self.pid_roll_angle.reset();
            self.pid_pitch_angle.reset();
            self.pid_roll_rate.reset();
            self.pid_pitch_rate.reset();
            self.pid_yaw_rate.reset();
            self.mode = mode;
        }
    }

    /// 对应 C `attitude_enable`
    pub fn set_enabled(&mut self, on: bool) {
        if on && !self.enabled {
            self.pid_roll_rate.reset();
            self.pid_pitch_rate.reset();
            self.pid_yaw_rate.reset();
            self.pid_roll_angle.reset();
            self.pid_pitch_angle.reset();
            self.output = AttitudeOutput::default();
        } else if !on && self.enabled {
            self.output = AttitudeOutput::default();
        }
        self.enabled = on;
    }

    /// 对应 C `attitude_set_rate_gains`
    pub fn set_rate_gains(
        &mut self,
        roll: (f32, f32, f32),
        pitch: (f32, f32, f32),
        yaw: (f32, f32, f32),
    ) {
        self.pid_roll_rate.set_gains(roll.0, roll.1, roll.2);
        self.pid_pitch_rate.set_gains(pitch.0, pitch.1, pitch.2);
        self.pid_yaw_rate.set_gains(yaw.0, yaw.1, yaw.2);
    }

    /// 单轴单参数读取 (CLI set/pid 查询用)。返回 Some((kp, ki, kd))。
    /// 注意: yaw 无角度环, (Yaw, angle) 返回 None。
    pub fn rate_gains(
        &self,
        axis: crate::cli::Axis,
        rate_mode: bool,
    ) -> Option<(f32, f32, f32)> {
        let pid = match (axis, rate_mode) {
            (crate::cli::Axis::Roll, true) => &self.pid_roll_rate,
            (crate::cli::Axis::Pitch, true) => &self.pid_pitch_rate,
            (crate::cli::Axis::Yaw, true) => &self.pid_yaw_rate,
            (crate::cli::Axis::Roll, false) => &self.pid_roll_angle,
            (crate::cli::Axis::Pitch, false) => &self.pid_pitch_angle,
            (crate::cli::Axis::Yaw, false) => return None,
        };
        Some((pid.kp, pid.ki, pid.kd))
    }

    /// 单轴单参数设置 (CLI set 用)。yaw+angle 组合无效返回 false。
    pub fn set_rate_gain(
        &mut self,
        axis: crate::cli::Axis,
        rate_mode: bool,
        param: crate::cli::PidParam,
        value: f32,
    ) -> bool {
        let pid = match (axis, rate_mode) {
            (crate::cli::Axis::Roll, true) => &mut self.pid_roll_rate,
            (crate::cli::Axis::Pitch, true) => &mut self.pid_pitch_rate,
            (crate::cli::Axis::Yaw, true) => &mut self.pid_yaw_rate,
            (crate::cli::Axis::Roll, false) => &mut self.pid_roll_angle,
            (crate::cli::Axis::Pitch, false) => &mut self.pid_pitch_angle,
            (crate::cli::Axis::Yaw, false) => return false,
        };
        let (kp, ki, kd) = (pid.kp, pid.ki, pid.kd);
        pid.set_gains(
            if param == crate::cli::PidParam::Kp { value } else { kp },
            if param == crate::cli::PidParam::Ki { value } else { ki },
            if param == crate::cli::PidParam::Kd { value } else { kd },
        );
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::imu_types::Vec3;

    fn level_sample() -> ImuSample {
        ImuSample {
            accel: Vec3::new(0.0, 0.0, 9.80665),
            gyro: Vec3::ZERO,
            mag: Vec3::ZERO,
            temperature: 25.0,
            timestamp_us: 0,
        }
    }

    #[test]
    fn single_axis_gain_get_set() {
        use crate::cli::{Axis, PidParam};
        let mut ac = AttitudeCtrl::new();
        // 默认 roll rate kp
        let (kp, _, _) = ac.rate_gains(Axis::Roll, true).unwrap();
        assert!((kp - crate::config::CFG_QUAD_ROLL_RATE_KP).abs() < 1e-6);
        // set + readback
        assert!(ac.set_rate_gain(Axis::Roll, true, PidParam::Kp, 0.77));
        assert_eq!(ac.rate_gains(Axis::Roll, true).unwrap().0, 0.77);
        // 其他参数不被波及
        assert_eq!(
            ac.rate_gains(Axis::Roll, true).unwrap().1,
            crate::config::CFG_QUAD_ROLL_RATE_KI
        );
        // yaw angle 无效
        assert!(ac.rate_gains(Axis::Yaw, false).is_none());
        assert!(!ac.set_rate_gain(Axis::Yaw, false, PidParam::Kp, 1.0));
        // angle 环有效
        assert!(ac.set_rate_gain(Axis::Pitch, false, PidParam::Kd, 0.02));
        assert_eq!(ac.rate_gains(Axis::Pitch, false).unwrap().2, 0.02);
    }

    #[test]
    fn disabled_outputs_zero() {
        let mut ac = AttitudeCtrl::new();
        let att = Attitude::default();
        let out = ac.update(&att, &level_sample(), 1.0 / 400.0);
        assert_eq!(out.throttle, 0.0);
        assert_eq!(out.roll, 0.0);
    }

    #[test]
    fn rate_mode_level_hover() {
        let mut ac = AttitudeCtrl::new();
        ac.set_enabled(true);
        ac.set_input(0.5, 0.0, 0.0, 0.0);
        let att = Attitude::default();
        let out = ac.update(&att, &level_sample(), 1.0 / 400.0);
        // 水平静止: 无误差 → 输出 ≈ 油门
        assert!((out.throttle - 0.5).abs() < 1e-6);
        assert!(out.roll.abs() < 1e-3);
        assert!(out.pitch.abs() < 1e-3);
        assert!(out.yaw.abs() < 1e-3);
    }

    #[test]
    fn rate_mode_tracks_gyro_error() {
        let mut ac = AttitudeCtrl::new();
        ac.set_enabled(true);
        // 满杆 roll → 目标 360°/s, 实测 0 → 正输出 (限幅 1.0)
        ac.set_input(0.5, 1.0, 0.0, 0.0);
        let att = Attitude::default();
        let out = ac.update(&att, &level_sample(), 1.0 / 400.0);
        assert!(out.roll > 0.0);
        // 输出限幅 1.0 (P=0.4*360=144 → 钳位)
        assert_eq!(out.roll, 1.0);
    }

    #[test]
    fn stick_maps_to_limits() {
        let mut ac = AttitudeCtrl::new();
        ac.set_input(1.0, 1.0, -1.0, 1.0);
        assert_eq!(ac.target_roll, CFG_QUAD_MAX_ROLL_RATE);
        assert_eq!(ac.target_pitch, -CFG_QUAD_MAX_PITCH_RATE);
        assert_eq!(ac.target_yaw_rate, CFG_QUAD_MAX_YAW_RATE);
        assert_eq!(ac.target_throttle, 1.0);
    }
}
