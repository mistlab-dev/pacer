//! 电机/ESC 控制 — 纯逻辑移植自 C 版 `src/motor/motor.c`
//!
//! ESC: 50Hz, 脉宽 1000~2000μs; power 0~1 → 脉宽线性映射。
//! arm 状态门控在硬件输出层之下 (对应 C esc_armed)。

#![allow(dead_code)]

use crate::config::{CFG_ESC_PULSE_ARM, CFG_ESC_PULSE_MAX, CFG_ESC_PULSE_MIN};

pub const ESC_CH_COUNT: usize = 4;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(usize)]
pub enum Motor {
    Fl = 0,
    Fr = 1,
    Rl = 2,
    Rr = 3,
}

/// power 0~1 → 脉宽 1000~2000μs (对应 C motor_set 的钳位 + 映射)
pub fn power_to_pulse(power: f32) -> u16 {
    let power = power.clamp(0.0, 1.0);
    CFG_ESC_PULSE_MIN + (power * (CFG_ESC_PULSE_MAX - CFG_ESC_PULSE_MIN) as f32) as u16
}

/// ESC 状态机 (对应 C esc_armed + motor_set/stop_all/arm/disarm 的门控逻辑)
/// 硬件输出由调用方实现（闭包或 trait），保持可单测。
#[derive(Debug, Clone)]
pub struct MotorDriver {
    armed: bool,
    pulses: [u16; ESC_CH_COUNT],
}

impl Default for MotorDriver {
    fn default() -> Self {
        Self::new()
    }
}

impl MotorDriver {
    /// 对应 C motor_init — 所有通道最低油门, 未解锁
    pub fn new() -> Self {
        MotorDriver {
            armed: false,
            pulses: [CFG_ESC_PULSE_MIN; ESC_CH_COUNT],
        }
    }

    /// 对应 C motor_set — 未解锁时忽略
    pub fn set(&mut self, ch: usize, power: f32) {
        if !self.armed {
            return;
        }
        if ch >= ESC_CH_COUNT {
            return;
        }
        self.pulses[ch] = power_to_pulse(power);
    }

    pub fn set_all(&mut self, power: f32) {
        for ch in 0..ESC_CH_COUNT {
            self.set(ch, power);
        }
    }

    /// 对应 C motor_stop_all — 输出最低脉宽（保持解锁状态，由调用方决定）
    pub fn stop_all(&mut self) {
        for p in self.pulses.iter_mut() {
            *p = CFG_ESC_PULSE_MIN;
        }
    }

    /// 对应 C motor_arm — 全通道输出解锁脉冲
    pub fn arm(&mut self) {
        if self.armed {
            return;
        }
        for p in self.pulses.iter_mut() {
            *p = CFG_ESC_PULSE_ARM;
        }
        self.armed = true;
    }

    /// 对应 C motor_disarm — 停机 + 上锁
    pub fn disarm(&mut self) {
        self.stop_all();
        self.armed = false;
    }

    pub fn is_armed(&self) -> bool {
        self.armed
    }

    pub fn pulses(&self) -> [u16; ESC_CH_COUNT] {
        self.pulses
    }

    pub fn pulse(&self, ch: usize) -> u16 {
        self.pulses[ch]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pulse_mapping() {
        assert_eq!(power_to_pulse(0.0), 1000);
        assert_eq!(power_to_pulse(1.0), 2000);
        assert_eq!(power_to_pulse(0.5), 1500);
        // 钳位
        assert_eq!(power_to_pulse(-0.5), 1000);
        assert_eq!(power_to_pulse(1.5), 2000);
    }

    #[test]
    fn arm_gates_output() {
        let mut m = MotorDriver::new();
        m.set(0, 1.0);
        // 未解锁: 忽略
        assert_eq!(m.pulse(0), 1000);

        m.arm();
        assert!(m.is_armed());
        m.set(0, 0.5);
        assert_eq!(m.pulse(0), 1500);
        m.set(1, 1.0);
        assert_eq!(m.pulse(1), 2000);
    }

    #[test]
    fn stop_and_disarm() {
        let mut m = MotorDriver::new();
        m.arm();
        m.set(0, 1.0);
        m.stop_all();
        assert_eq!(m.pulse(0), 1000);
        assert!(m.is_armed()); // stop 不解除解锁 (同 C 版语义)

        m.set(0, 1.0);
        m.disarm();
        assert!(!m.is_armed());
        assert_eq!(m.pulse(0), 1000);
        // disarm 后 set 被忽略
        m.set(0, 1.0);
        assert_eq!(m.pulse(0), 1000);
    }

    #[test]
    fn arm_outputs_arm_pulse() {
        let mut m = MotorDriver::new();
        m.arm();
        for ch in 0..ESC_CH_COUNT {
            assert_eq!(m.pulse(ch), CFG_ESC_PULSE_ARM);
        }
    }
}
