//! 场景脚本：把固件每拍要做的事在 PC 上跑一遍
//!
//! 每个场景 = 一架刚体 + 一个 `ControlLoop` + 一段遥控/电池脚本，
//! 跑完给出 PASS / FAIL 和一句人话结论。

use crate::plant::{synth_sample, Noise, Plant};
use pacer_core::battery::raw_to_voltage;
use pacer_core::config::*;
use pacer_core::control::{ControlLoop, TickInput, TickOutput};
use pacer_core::attitude::AttMode;
use pacer_core::flight::{FlightEvent, FlightState, RemoteCmd, SafetyEvent};

pub const DT: f32 = CFG_CONTROL_DT;
/// 采样记录间隔（拍）
const RECORD_EVERY: u32 = 40;

/// 满电 4S（12.6V）
pub fn bat_ok() -> f32 {
    12.6
}

/// 电压 → ADC 原始值
pub fn volts_to_raw(v: f32) -> u16 {
    ((v / raw_to_voltage(4095)) * 4095.0) as u16
}

#[derive(Debug, Clone, Copy)]
pub struct Frame {
    pub t: f32,
    pub state: FlightState,
    /// 滤波器估计的滚转
    pub roll: f32,
    /// 刚体真实滚转（评判收敛看这个，不看估计值）
    pub plant_roll: f32,
    pub thrust: f32,
    pub altitude: f32,
}

/// 仿真台架
pub struct Rig {
    pub ctrl: ControlLoop,
    pub plant: Plant,
    pub noise: Noise,
    pub t: f32,
    pub frames: Vec<Frame>,
    /// 本场景跑过的状态与事件集合
    pub seen: Vec<FlightState>,
    pub last: TickOutput,
}

impl Rig {
    pub fn new() -> Self {
        let mut ctrl = ControlLoop::new();
        ctrl.set_imu_ok(true);
        let first = ctrl.step(TickInput::default(), DT);
        Rig {
            ctrl,
            plant: Plant::new(),
            noise: Noise::new(0x5EED),
            t: 0.0,
            frames: Vec::new(),
            seen: Vec::new(),
            last: first,
        }
    }

    /// 跑一拍：采样 → 控制 → 刚体积分
    pub fn tick(&mut self, rc: RemoteCmd, remote_valid: bool, battery_v: f32) -> TickOutput {
        let sample = synth_sample(&self.plant, (self.t * 1e6) as u64, &mut self.noise);
        let out = self.ctrl.step(
            TickInput {
                sample: Some(sample),
                rc,
                remote_valid,
                battery_raw: Some(volts_to_raw(battery_v)),
            },
            DT,
        );
        // 闭环：控制输出推动刚体
        self.plant.step(&out.motors, DT);
        self.t += DT;
        if !self.seen.contains(&out.state) {
            self.seen.push(out.state);
        }
        let thrust = out.motors.iter().sum::<f32>() / 4.0;
        if (self.ctrl.ticks % RECORD_EVERY) == 0 {
            self.frames.push(Frame {
                t: self.t,
                state: out.state,
                roll: out.attitude.roll,
                plant_roll: self.plant.roll,
                thrust,
                altitude: self.plant.altitude,
            });
        }
        self.last = out;
        out
    }

    /// 跑一段固定脚本
    pub fn run(&mut self, secs: f32, rc: RemoteCmd, remote_valid: bool, battery_v: f32) -> TickOutput {
        let n = ((secs / DT).round() as u32).max(1);
        for _ in 0..n {
            self.tick(rc, remote_valid, battery_v);
        }
        self.last
    }

    /// 完整起飞动作：摇杆解锁 → 推油门
    pub fn arm_and_takeoff(&mut self) {
        self.run(3.1, arm_pose(), true, bat_ok());
        self.run(0.5, fly_pose(), true, bat_ok());
    }
}

pub fn arm_pose() -> RemoteCmd {
    RemoteCmd { throttle: 0.0, roll: 0.0, pitch: 0.0, yaw: -1.0 }
}

pub fn fly_pose() -> RemoteCmd {
    RemoteCmd { throttle: 0.6, roll: 0.0, pitch: 0.0, yaw: 0.0 }
}

pub fn idle_pose() -> RemoteCmd {
    RemoteCmd::default()
}

pub struct Report {
    pub name: &'static str,
    pub ok: bool,
    pub detail: String,
    pub frames: Vec<Frame>,
}

impl Report {
    pub fn line(&self) -> String {
        format!(
            "[{}] {:<10} {}",
            if self.ok { "PASS" } else { "FAIL" },
            self.name,
            self.detail
        )
    }
}

fn saw(rig: &Rig, s: FlightState) -> bool {
    rig.seen.contains(&s)
}

/// 标称全程：解锁 → 起飞 → 悬停 → 收油门自动降落 → 停机
pub fn nominal() -> Report {
    let mut r = Rig::new();
    r.arm_and_takeoff();
    let took_off = r.last.state == FlightState::Flying;
    r.run(2.0, fly_pose(), true, bat_ok());
    let peak = r.plant.altitude;
    r.run(8.0, idle_pose(), true, bat_ok());

    let ok = took_off
        && saw(&r, FlightState::Armed)
        && saw(&r, FlightState::Flying)
        && saw(&r, FlightState::Landing)
        && r.last.state == FlightState::Disarmed
        && r.last.motors.iter().all(|m| *m == 0.0);
    Report {
        name: "nominal",
        ok,
        detail: format!(
            "解锁→起飞→降落→停机, 峰值高度 {:.2}m, 落地后电机 {}",
            peak,
            if r.last.motors.iter().all(|m| *m == 0.0) { "全停" } else { "仍在转" }
        ),
        frames: r.frames,
    }
}

/// 姿态闭环：滚转自稳。必须开 Angle 模式——Rate 模式只稳角速度，不扶平。
pub fn balance() -> Report {
    let mut r = Rig::new();
    r.ctrl.att_ctrl.set_mode(AttMode::Angle);
    r.arm_and_takeoff();
    r.run(1.0, fly_pose(), true, bat_ok());

    // 扰动：机体被推到 15°，同时让滤波器以该姿态为初值（相当于它已经跟上了）
    r.plant.set_attitude(15.0, 0.0);
    let mut n = Noise::new(7);
    let s = synth_sample(&r.plant, 0, &mut n);
    r.ctrl.filter.init_with_accel(&s);

    r.run(4.0, fly_pose(), true, bat_ok());
    let final_roll = r.plant.roll;
    let est = r.last.attitude.roll;
    let ok = final_roll.abs() < 3.0 && r.last.state == FlightState::Flying;
    Report {
        name: "balance",
        ok,
        detail: format!(
            "15° 扰动后 4s 刚体 {:.2}° (估计 {:.2}°), 状态 {:?}",
            final_roll, est, r.last.state
        ),
        frames: r.frames,
    }
}

/// Rate（手动）模式不扶平：同样的 15° 扰动，飞机会保持倾斜并侧飘
pub fn rate_mode_no_level() -> Report {
    let mut r = Rig::new();
    r.arm_and_takeoff();
    r.run(1.0, fly_pose(), true, bat_ok());
    r.plant.set_attitude(15.0, 0.0);
    let mut n = Noise::new(7);
    let s = synth_sample(&r.plant, 0, &mut n);
    r.ctrl.filter.init_with_accel(&s);
    r.run(3.0, fly_pose(), true, bat_ok());
    let roll = r.plant.roll;
    Report {
        name: "rate_mode",
        ok: roll.abs() > 8.0, // 就是要它保持倾斜，若自己回平了说明模式搞错了
        detail: format!("Rate 模式下 15° 扰动 3s 后仍为 {:.1}°（符合预期：不会自稳）", roll),
        frames: r.frames,
    }
}

/// 倾斜保护：外力把机子掀翻，必须进 Emergency 且电机停转
pub fn tilt_shutdown() -> Report {
    let mut r = Rig::new();
    r.arm_and_takeoff();
    r.run(0.5, fly_pose(), true, bat_ok());

    // 模拟被外力掀翻：机体瞬间到 75°，滤波器以该姿态为初值
    r.plant.set_attitude(75.0, 0.0);
    let mut n = Noise::new(11);
    let s = synth_sample(&r.plant, 0, &mut n);
    r.ctrl.filter.init_with_accel(&s);
    let out = r.tick(fly_pose(), true, bat_ok());
    r.run(1.0, fly_pose(), true, bat_ok());
    let tilt = r.last.attitude.roll.abs();
    let motors_dead = r.last.motors.iter().all(|m| *m == 0.0);
    let ok = saw(&r, FlightState::Emergency)
        && out.safety_ev == Some(SafetyEvent::TiltEmergency)
        && motors_dead;
    Report {
        name: "tilt",
        ok,
        detail: format!(
            "倾角 {:.1}° → {:?}, 电机 {}",
            tilt,
            r.last.state,
            if motors_dead { "全停" } else { "未停" }
        ),
        frames: r.frames,
    }
}

/// 电池保护：飞行中电压跌到 9.3V，必须自动降落并最终停机
pub fn battery_low() -> Report {
    let mut r = Rig::new();
    r.arm_and_takeoff();
    r.run(1.0, fly_pose(), true, bat_ok());
    r.run(3.0, fly_pose(), true, 9.3);
    let hit_landing = saw(&r, FlightState::Landing);
    r.run(8.0, idle_pose(), true, 9.3);
    let ok = hit_landing && r.last.state == FlightState::Disarmed;
    Report {
        name: "battery",
        ok,
        detail: format!(
            "9.3V 触发自动降落={}, 最终 {:?}",
            hit_landing, r.last.state
        ),
        frames: r.frames,
    }
}

/// 信号丢失：遥控帧断了，必须自动降落
pub fn signal_lost() -> Report {
    let mut r = Rig::new();
    r.arm_and_takeoff();
    r.run(1.0, fly_pose(), true, bat_ok());
    let out = r.tick(fly_pose(), false, bat_ok());
    let ok = out.state == FlightState::Landing
        && out.safety_ev == Some(SafetyEvent::SignalLostLand);
    let _ = r.run(6.0, idle_pose(), false, bat_ok());
    Report {
        name: "signal",
        ok,
        detail: format!("丢帧后 {:?} → 最终 {:?}", FlightState::Landing, r.last.state),
        frames: r.frames,
    }
}

/// 上电自检：IMU 一帧都没读到，绝不能解锁
pub fn no_imu() -> Report {
    let mut ctrl = ControlLoop::new();
    ctrl.set_imu_ok(true);
    let mut out = ctrl.step(TickInput::default(), DT);
    for _ in 0..400 {
        out = ctrl.step(
            TickInput {
                rc: arm_pose(),
                remote_valid: true,
                battery_raw: Some(volts_to_raw(bat_ok())),
                ..Default::default()
            },
            DT,
        );
    }
    let ok = out.state == FlightState::Disarmed && !ctrl.flight.imu_ok;
    Report {
        name: "no_imu",
        ok,
        detail: format!("丢帧判 IMU 失效={}, 状态 {:?}", !ctrl.flight.imu_ok, out.state),
        frames: Vec::new(),
    }
}

/// 全部场景
pub fn all() -> Vec<fn() -> Report> {
    vec![
        nominal,
        balance,
        rate_mode_no_level,
        tilt_shutdown,
        battery_low,
        signal_lost,
        no_imu,
    ]
}

/// 事件名（给日志用）
pub fn event_name(e: FlightEvent) -> &'static str {
    match e {
        FlightEvent::Armed => "ARMED",
        FlightEvent::Disarmed => "DISARMED",
        FlightEvent::Takeoff => "TAKEOFF",
        FlightEvent::Landing => "LANDING",
        FlightEvent::ArmRejectedTilt => "ARM-REJECTED-TILT",
    }
}