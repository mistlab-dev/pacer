//! 飞行状态机 + 安全链
//!
//! 状态: Disarmed → Armed → Flying → (Landing|Emergency)
//! 安全链 (ctrl/rx 双层):
//!   1. 倾斜保护: tilt > max_tilt_emergency → EMERGENCY 停机
//!   2. 电池低压: CRITICAL → 自动降落; WARNING → LED 快闪
//!   3. 信号丢失: > no_signal_timeout → 自动降落
//!   4. 自动降落: 油门按 CFG_LANDING_DESCENT_RATE 递减 → 触地停机
//!   5. 摇杆解锁: 油门低位+yaw左满 持续 CFG_ARM_STICK_TIMEOUT_SEC (含 IMU/水平检查)
//!   6. 上锁: 油门低位+yaw右满
//!   7. 紧急恢复: 油门低位+yaw左满+pitch前推 保持 CFG_STICK_EMG_CLEAR_MS

#![allow(dead_code)]

use crate::config::*;
use crate::math_util::sqrtf;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlightState {
    /// 未解锁
    Disarmed,
    /// 已解锁未起飞
    Armed,
    /// 飞行中
    Flying,
    /// 自动降落中
    Landing,
    /// 紧急停机
    Emergency,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct RemoteCmd {
    pub throttle: f32,
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
}

/// 飞行管理器 (对应 C app.c 的 g 状态 + rx_task 摇杆逻辑 + check_safety)
#[derive(Debug, Clone)]
pub struct FlightManager {
    pub state: FlightState,
    pub land_throttle: f32,
    pub takeoff_throttle: f32,
    /// 当前摇杆输入 (rx 任务更新)
    pub rc: RemoteCmd,
    /// IMU 是否正常
    pub imu_ok: bool,
    /// 遥控是否已连接 (信号新鲜)
    pub remote_connected: bool,
}

impl Default for FlightManager {
    fn default() -> Self {
        Self::new()
    }
}

/// 降落起始油门下限：见 FlightManager::land_start_throttle
pub const LAND_START_THROTTLE_MIN: f32 = 0.30;

impl FlightManager {
    pub fn new() -> Self {
        FlightManager {
            state: FlightState::Disarmed,
            land_throttle: 0.0,
            takeoff_throttle: 0.0,
            rc: RemoteCmd::default(),
            imu_ok: false,
            remote_connected: false,
        }
    }

    pub fn tilt(&self, roll: f32, pitch: f32) -> f32 {
        sqrtf(roll * roll + pitch * pitch)
    }

    /// 安全检查 (对应 C check_safety) — 在控制环 400Hz 调用
    /// 返回 Some(事件) 供日志/LED
    pub fn check_safety(
        &mut self,
        roll: f32,
        pitch: f32,
        battery: crate::battery::BatteryStatus,
        max_tilt: f32,
    ) -> Option<SafetyEvent> {
        /* 1. 倾斜保护 */
        if self.state == FlightState::Flying && self.tilt(roll, pitch) > max_tilt {
            self.state = FlightState::Emergency;
            return Some(SafetyEvent::TiltEmergency);
        }
        /* 2. 电池 */
        if battery == crate::battery::BatteryStatus::Critical && self.state == FlightState::Flying
        {
            self.state = FlightState::Landing;
            self.land_throttle = self.land_start_throttle();
            return Some(SafetyEvent::BatteryCriticalLand);
        }
        /* 3. 信号丢失 */
        if !self.remote_connected && self.state == FlightState::Flying {
            self.state = FlightState::Landing;
            self.land_throttle = self.land_start_throttle();
            return Some(SafetyEvent::SignalLostLand);
        }
        None
    }

    /// 降落起始油门：夹在 [0.3, 悬停] 区间。
    ///
    /// 原来（C 版继承）固定从 CFG_HOVER_THROTTLE 起步：飞行油门 0.6 时已有
    /// 爬升速度，切入 0.5 = 悬停推力 = 零减速度，速度原样保持，再叠加
    /// 0.15/s 的油门斜坡，实测仿真从 19m 触发会冲高 14m（冲出 ToF 量程）。
    /// 低油门飞行时更糟：油门会被"顶回"悬停点，凭空注入能量。
    ///
    /// 上限悬停：切入瞬间不注入向上推力；下限 0.3：保证切入后有
    /// ~2.9m/s² 净减速度压住既有爬升，且到触地板（0.05）前有 ~1.7s
    /// 受控下降，不会空中直接断电。
    fn land_start_throttle(&self) -> f32 {
        self.rc.throttle.clamp(LAND_START_THROTTLE_MIN, CFG_HOVER_THROTTLE)
    }

    /// 自动降落油门递减 (对应 C update_landing) — 返回当前降落油门
    pub fn landing_step(&mut self, dt: f32) -> f32 {
        if self.state != FlightState::Landing {
            return 0.0;
        }
        self.land_throttle -= CFG_LANDING_DESCENT_RATE * dt;
        if self.land_throttle < 0.0 {
            self.land_throttle = 0.0;
        }
        /* 触地: 油门降到最低 → 停机 */
        if self.land_throttle <= CFG_LANDING_THROTTLE_MIN {
            self.state = FlightState::Disarmed;
            return 0.0;
        }
        self.land_throttle
    }

    /// 起飞油门渐变 (对应 C ctrl_task takeoff ramp) — 返回有效油门
    pub fn takeoff_ramp(&mut self, user_throttle: f32, dt: f32) -> f32 {
        if self.takeoff_throttle < CFG_TAKEOFF_THROTTLE {
            self.takeoff_throttle += CFG_TAKEOFF_RAMP_RATE * dt;
            if self.takeoff_throttle > CFG_TAKEOFF_THROTTLE {
                self.takeoff_throttle = CFG_TAKEOFF_THROTTLE;
            }
        }
        user_throttle.max(self.takeoff_throttle)
    }

    /// 摇杆解锁/上锁/起飞/降落逻辑 (对应 C rx_task, 200Hz 调用)
    /// stick_hold_ms: 当前摇杆姿势已持续毫秒数 (由调用方计时)
    pub fn handle_sticks(
        &mut self,
        stick_hold_ms: u32,
        tilt_deg: f32,
        battery: crate::battery::BatteryStatus,
    ) -> Option<FlightEvent> {
        let rc = self.rc;

        /* 解锁: 油门低位 + yaw 左满 + 持续 + IMU 正常 + 遥控已连接 */
        if self.state == FlightState::Disarmed
            && rc.throttle < CFG_STICK_THROTTLE_LOW
            && rc.yaw < CFG_STICK_YAW_LEFT
            && self.imu_ok
            && self.remote_connected
            && battery != crate::battery::BatteryStatus::Critical
            && stick_hold_ms >= (CFG_ARM_STICK_TIMEOUT_SEC * 1000.0) as u32
        {
            if tilt_deg > CFG_PREFLIGHT_LEVEL_DEG {
                return Some(FlightEvent::ArmRejectedTilt);
            }
            self.state = FlightState::Armed;
            self.takeoff_throttle = 0.0;
            return Some(FlightEvent::Armed);
        }

        /* 上锁: 油门低位 + yaw 右满 (Armed 且未起飞) */
        if self.state == FlightState::Armed
            && rc.throttle < CFG_STICK_THROTTLE_LOW
            && rc.yaw > CFG_STICK_YAW_RIGHT
        {
            self.state = FlightState::Disarmed;
            return Some(FlightEvent::Disarmed);
        }

        /* 起飞: 油门高位且已解锁 */
        if self.state == FlightState::Armed && rc.throttle > CFG_STICK_THROTTLE_HIGH {
            self.state = FlightState::Flying;
            self.takeoff_throttle = 0.0;
            return Some(FlightEvent::Takeoff);
        }

        /* 降落: 油门空闲且飞行中 */
        if self.state == FlightState::Flying && rc.throttle < CFG_STICK_THROTTLE_IDLE {
            self.state = FlightState::Landing;
            self.land_throttle = self.land_start_throttle();
            return Some(FlightEvent::Landing);
        }

        None
    }

    /// 紧急恢复 (对应 C emergency clear: 油门低位+yaw左满+pitch前推 保持)
    pub fn handle_emergency_clear(&mut self, stick_hold_ms: u32) -> bool {
        let rc = self.rc;
        if self.state == FlightState::Emergency
            && rc.throttle < CFG_STICK_THROTTLE_LOW
            && rc.yaw < CFG_STICK_YAW_LEFT
            && rc.pitch > CFG_STICK_PITCH_HALF
            && stick_hold_ms >= CFG_STICK_EMG_CLEAR_MS
        {
            self.state = FlightState::Disarmed;
            return true;
        }
        false
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SafetyEvent {
    TiltEmergency,
    BatteryCriticalLand,
    SignalLostLand,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlightEvent {
    Armed,
    Disarmed,
    Takeoff,
    Landing,
    ArmRejectedTilt,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::battery::BatteryStatus;

    fn flying() -> FlightManager {
        let mut f = FlightManager::new();
        f.state = FlightState::Flying;
        f.imu_ok = true;
        f.remote_connected = true;
        f
    }

    #[test]
    fn tilt_emergency() {
        let mut f = flying();
        // tilt = sqrt(55² + 35²) ≈ 65.2 > 60
        let ev = f.check_safety(55.0, 35.0, BatteryStatus::Ok, CFG_QUAD_MAX_TILT_EMERGENCY);
        assert_eq!(ev, Some(SafetyEvent::TiltEmergency));
        assert_eq!(f.state, FlightState::Emergency);
    }

    #[test]
    fn battery_critical_auto_land() {
        let mut f = flying();
        let ev = f.check_safety(0.0, 0.0, BatteryStatus::Critical, CFG_QUAD_MAX_TILT_EMERGENCY);
        assert_eq!(ev, Some(SafetyEvent::BatteryCriticalLand));
        assert_eq!(f.state, FlightState::Landing);
        // 起始油门 = min(当前杆量, 悬停)：flying() 杆量 0 → 直接从 0 起降
        assert!(f.land_throttle <= CFG_HOVER_THROTTLE);
    }

    /// 回归：降落起始油门必须 ≤ 悬停（不注入向上能量）且 ≥ 0.3（不空中断电）
    #[test]
    fn land_start_clamped_between_floor_and_hover() {
        // 高油门 0.8 丢信号：从悬停起步
        let mut f = flying();
        f.rc.throttle = 0.8;
        f.remote_connected = false;
        let _ = f.check_safety(0.0, 0.0, BatteryStatus::Ok, CFG_QUAD_MAX_TILT_EMERGENCY);
        assert!((f.land_throttle - CFG_HOVER_THROTTLE).abs() < 1e-6);

        // 低油门 0.3 丢信号：从 0.3 起步，不跳回悬停、也不瞬间停机
        let mut f2 = flying();
        f2.rc.throttle = 0.3;
        f2.remote_connected = false;
        let _ = f2.check_safety(0.0, 0.0, BatteryStatus::Ok, CFG_QUAD_MAX_TILT_EMERGENCY);
        assert!((f2.land_throttle - 0.3).abs() < 1e-6);

        // 油门 0（收杆）触发降落：≥ 0.3 地板，电机不会直停
        let mut f3 = flying();
        f3.rc.throttle = 0.0;
        f3.state = FlightState::Landing;
        f3.land_throttle = f3.land_start_throttle();
        assert!((f3.land_throttle - LAND_START_THROTTLE_MIN).abs() < 1e-6);
    }

    #[test]
    fn signal_lost_auto_land() {
        let mut f = flying();
        f.remote_connected = false;
        let ev = f.check_safety(0.0, 0.0, BatteryStatus::Ok, CFG_QUAD_MAX_TILT_EMERGENCY);
        assert_eq!(ev, Some(SafetyEvent::SignalLostLand));
        assert_eq!(f.state, FlightState::Landing);
    }

    #[test]
    fn normal_battery_no_event() {
        let mut f = flying();
        let ev = f.check_safety(5.0, 5.0, BatteryStatus::Warning, CFG_QUAD_MAX_TILT_EMERGENCY);
        assert_eq!(ev, None);
        assert_eq!(f.state, FlightState::Flying);
    }

    #[test]
    fn landing_descends_to_touchdown() {
        let mut f = flying();
        f.state = FlightState::Landing;
        f.land_throttle = CFG_HOVER_THROTTLE;
        let dt = CFG_CONTROL_DT;
        let mut landed = false;
        /* 0.5 / 0.15 ≈ 3.3s @400Hz ≈ 1333 帧 */
        for _ in 0..5000 {
            let _thr = f.landing_step(dt);
            if f.state == FlightState::Disarmed {
                landed = true;
                break;
            }
        }
        assert!(landed);
        assert!(f.land_throttle <= CFG_LANDING_THROTTLE_MIN);
    }

    #[test]
    fn takeoff_ramp() {
        let mut f = flying();
        f.takeoff_throttle = 0.0;
        let dt = CFG_CONTROL_DT;
        let mut eff = 0.0;
        let frames = (CFG_TAKEOFF_THROTTLE / (CFG_TAKEOFF_RAMP_RATE * dt)) as usize + 10;
        for _ in 0..frames {
            eff = f.takeoff_ramp(0.3, dt);
        }
        /* ramp 达到 0.55 后取 max(user=0.3, 0.55) = 0.55 */
        assert!((eff - CFG_TAKEOFF_THROTTLE).abs() < 1e-4);
    }

    #[test]
    fn arm_takeoff_land_sequence() {
        let mut f = FlightManager::new();
        f.imu_ok = true;
        f.remote_connected = true;
        f.rc = RemoteCmd { throttle: 0.0, roll: 0.0, pitch: 0.0, yaw: -1.0 };
        /* 未满时间不解锁 */
        assert_eq!(f.handle_sticks(1000, 2.0, BatteryStatus::Ok), None);
        assert_eq!(f.state, FlightState::Disarmed);
        /* 满 3s 解锁 */
        assert_eq!(
            f.handle_sticks(3100, 2.0, BatteryStatus::Ok),
            Some(FlightEvent::Armed)
        );
        assert_eq!(f.state, FlightState::Armed);
        /* 油门高位起飞 */
        f.rc.throttle = 0.5;
        assert_eq!(
            f.handle_sticks(0, 2.0, BatteryStatus::Ok),
            Some(FlightEvent::Takeoff)
        );
        assert_eq!(f.state, FlightState::Flying);
        /* 油门空闲降落 */
        f.rc.throttle = 0.05;
        assert_eq!(
            f.handle_sticks(0, 2.0, BatteryStatus::Ok),
            Some(FlightEvent::Landing)
        );
        assert_eq!(f.state, FlightState::Landing);
    }

    #[test]
    fn arm_rejected_tilt() {
        let mut f = FlightManager::new();
        f.imu_ok = true;
        f.remote_connected = true;
        f.rc = RemoteCmd { throttle: 0.0, roll: 0.0, pitch: 0.0, yaw: -1.0 };
        assert_eq!(
            f.handle_sticks(3100, 15.0, BatteryStatus::Ok),
            Some(FlightEvent::ArmRejectedTilt)
        );
        assert_eq!(f.state, FlightState::Disarmed);
    }

    #[test]
    fn arm_rejected_battery_critical() {
        let mut f = FlightManager::new();
        f.imu_ok = true;
        f.remote_connected = true;
        f.rc = RemoteCmd { throttle: 0.0, roll: 0.0, pitch: 0.0, yaw: -1.0 };
        assert_eq!(f.handle_sticks(3100, 2.0, BatteryStatus::Critical), None);
        assert_eq!(f.state, FlightState::Disarmed);
    }

    #[test]
    fn disarm_stick() {
        let mut f = FlightManager::new();
        f.imu_ok = true;
        f.remote_connected = true;
        f.state = FlightState::Armed;
        f.rc = RemoteCmd { throttle: 0.0, roll: 0.0, pitch: 0.0, yaw: 1.0 };
        assert_eq!(
            f.handle_sticks(0, 2.0, BatteryStatus::Ok),
            Some(FlightEvent::Disarmed)
        );
        assert_eq!(f.state, FlightState::Disarmed);
    }

    #[test]
    fn emergency_clear() {
        let mut f = FlightManager::new();
        f.state = FlightState::Emergency;
        f.rc = RemoteCmd { throttle: 0.0, roll: 0.0, pitch: 1.0, yaw: -1.0 };
        /* 未满 2s 不恢复 */
        assert!(!f.handle_emergency_clear(1000));
        assert_eq!(f.state, FlightState::Emergency);
        /* 满 2s 恢复 */
        assert!(f.handle_emergency_clear(2100));
        assert_eq!(f.state, FlightState::Disarmed);
    }
}
