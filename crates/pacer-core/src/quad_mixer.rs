//! 四旋翼混控器 — 逐行移植自 C 版 `src/ctrl/quad_mixer.c`
//!
//! "X" 型混控:
//!   FL = throttle - pitch + roll - yaw
//!   FR = throttle - pitch - roll + yaw
//!   RL = throttle + pitch + roll + yaw
//!   RR = throttle + pitch - roll - yaw

use crate::config::*;
use crate::math_util::clampf;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Motor {
    Fl = 0,
    Fr = 1,
    Rl = 2,
    Rr = 3,
}

pub const QUAD_NUM_MOTORS: usize = 4;

#[derive(Debug, Clone, Copy)]
pub struct MixerConfig {
    pub throttle_min: f32,
    pub throttle_max: f32,
    pub throttle_hover: f32,
    pub max_roll_rate: f32,
    pub max_pitch_rate: f32,
    pub max_yaw_rate: f32,
}

impl Default for MixerConfig {
    fn default() -> Self {
        // C: MIXER_CONFIG_DEFAULT
        MixerConfig {
            throttle_min: CFG_MIXER_THROTTLE_MIN,
            throttle_max: CFG_MIXER_THROTTLE_MAX,
            throttle_hover: CFG_MIXER_HOVER,
            max_roll_rate: 1.0,
            max_pitch_rate: 1.0,
            max_yaw_rate: 1.0,
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct MixerOutput {
    /// [FL, FR, RL, RR]
    pub motor: [f32; QUAD_NUM_MOTORS],
}

/// 对应 C `quad_mixer_t`
#[derive(Debug, Clone)]
pub struct QuadMixer {
    pub cfg: MixerConfig,
    armed: bool,
    enabled: bool,
}

impl Default for QuadMixer {
    fn default() -> Self {
        Self::new(MixerConfig::default())
    }
}

impl QuadMixer {
    /// 对应 C `quad_mixer_init`
    pub fn new(cfg: MixerConfig) -> Self {
        QuadMixer {
            cfg,
            armed: false,
            enabled: false,
        }
    }

    pub fn arm(&mut self) {
        self.armed = true;
        self.enabled = true;
    }

    pub fn disarm(&mut self) {
        self.armed = false;
        self.enabled = false;
    }

    pub fn stop(&mut self) {
        self.enabled = false;
    }

    pub fn is_armed(&self) -> bool {
        self.armed
    }

    pub fn is_enabled(&self) -> bool {
        self.enabled
    }

    /// 对应 C `quad_mixer_update`
    pub fn update(&self, throttle: f32, roll: f32, pitch: f32, yaw: f32) -> MixerOutput {
        let mut out = MixerOutput::default();

        if !self.armed || !self.enabled {
            return out;
        }

        /* 限幅姿态校正量 */
        let roll = clampf(roll, -self.cfg.max_roll_rate, self.cfg.max_roll_rate);
        let pitch = clampf(pitch, -self.cfg.max_pitch_rate, self.cfg.max_pitch_rate);
        let yaw = clampf(yaw, -self.cfg.max_yaw_rate, self.cfg.max_yaw_rate);

        /* 油门范围 */
        let throttle = clampf(throttle, 0.0, 1.0);

        /* "X" 型混控 */
        out.motor[Motor::Fl as usize] = throttle - pitch + roll - yaw;
        out.motor[Motor::Fr as usize] = throttle - pitch - roll + yaw;
        out.motor[Motor::Rl as usize] = throttle + pitch + roll + yaw;
        out.motor[Motor::Rr as usize] = throttle + pitch - roll - yaw;

        /* 限幅到 throttle_min~max (不能有负油门) */
        for m in out.motor.iter_mut() {
            *m = clampf(*m, self.cfg.throttle_min, self.cfg.throttle_max);
        }

        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn not_armed_zero() {
        let m = QuadMixer::default();
        let out = m.update(0.5, 0.0, 0.0, 0.0);
        for v in out.motor {
            assert_eq!(v, 0.0);
        }
    }

    #[test]
    fn hover_equal_throttle() {
        let mut m = QuadMixer::default();
        m.arm();
        let out = m.update(0.5, 0.0, 0.0, 0.0);
        for v in out.motor {
            assert!((v - 0.5).abs() < 1e-6);
        }
    }

    #[test]
    fn x_mixer_signs() {
        let mut m = QuadMixer::default();
        m.arm();
        // pitch=+0.1 (前倾): FL/FR 减, RL/RR 加
        let out = m.update(0.5, 0.0, 0.1, 0.0);
        assert!((out.motor[0] - 0.4).abs() < 1e-6); // FL
        assert!((out.motor[1] - 0.4).abs() < 1e-6); // FR
        assert!((out.motor[2] - 0.6).abs() < 1e-6); // RL
        assert!((out.motor[3] - 0.6).abs() < 1e-6); // RR

        // roll=+0.1 (右滚): FL/RR 加, FR/RL 减
        let out = m.update(0.5, 0.1, 0.0, 0.0);
        assert!((out.motor[0] - 0.6).abs() < 1e-6); // FL
        assert!((out.motor[1] - 0.4).abs() < 1e-6); // FR
        assert!((out.motor[2] - 0.6).abs() < 1e-6); // RL
        assert!((out.motor[3] - 0.4).abs() < 1e-6); // RR

        // yaw=+0.1 (左偏航): FL/RR 减, FR/RL 加
        let out = m.update(0.5, 0.0, 0.0, 0.1);
        assert!((out.motor[0] - 0.4).abs() < 1e-6); // FL -yaw
        assert!((out.motor[1] - 0.6).abs() < 1e-6); // FR +yaw
        assert!((out.motor[2] - 0.6).abs() < 1e-6); // RL +yaw
        assert!((out.motor[3] - 0.4).abs() < 1e-6); // RR -yaw
    }

    #[test]
    fn throttle_clamped_to_min() {
        let mut m = QuadMixer::default();
        m.arm();
        let out = m.update(0.0, 0.0, 0.0, 0.0);
        for v in out.motor {
            // throttle_min 0.05
            assert!((v - CFG_MIXER_THROTTLE_MIN).abs() < 1e-6);
        }
    }
}
