//! 机体指令分配层（#35）— 控制与机型分配的边界
//!
//! 控制层（姿态/高度/位置环）输出的是**机体指令**：总推力 + 滚转/俯仰/
//! 偏航三个力矩修正量（归一化杆量语义，与 C 版 quad_mixer_update 的输入
//! 完全一致）。分配层把机体指令变成电机输出。四旋翼 X 型矩阵只是分配
//! 实现之一（`QuadMixer`），换机型（如六旋翼）时替换分配实现即可，控制
//! 律与姿态/高度控制不动。
//!
//! 电机数量不写死为 4：`MOTOR_CH_MAX = 6` 定长数组 + `num_channels`
//! 实际通道数。当前四旋翼只用 4 路；固件仍只初始化现有 TIM1 四路。
//!
//! 饱和处理属于分配层。某一路超出范围时，QuadMixer 按 #65 的三步
//! 脱饱和缩放策略处理（保住 Roll/Pitch 力矩，再削 yaw，最后整体平移
//! 油门），不放进控制律；换机型时新分配实现可给出各自策略。

/// 电机输出通道上限（本批不实现六旋翼矩阵，只把接口放开到 6）
pub const MOTOR_CH_MAX: usize = 6;

/// 四旋翼实际通道数（当前唯一机型实现）
pub const QUAD_MOTOR_CH: usize = 4;

/// 机体指令 → 电机输出
#[derive(Debug, Clone, Copy)]
pub struct MotorMix {
    /// 各通道归一化推力 0.0~1.0；未使用的通道为 0
    pub motor: [f32; MOTOR_CH_MAX],
    /// 实际有效通道数（≤ MOTOR_CH_MAX）。四旋翼 = 4。
    pub num_channels: usize,
}

impl Default for MotorMix {
    fn default() -> Self {
        MotorMix { motor: [0.0; MOTOR_CH_MAX], num_channels: QUAD_MOTOR_CH }
    }
}

impl MotorMix {
    pub fn iter(&self) -> impl Iterator<Item = &f32> {
        self.motor[..self.num_channels].iter()
    }
}

/// 分配层接口：机型无关。控制层只认这个 trait，不认任何具体机型类型。
/// 新机型（如六旋翼）实现 Mixer 即可接入，不改控制律。
pub trait Mixer {
    /// 机体指令（总推力 + roll/pitch/yaw 修正量）→ 电机输出
    fn mix(&self, throttle: f32, roll: f32, pitch: f32, yaw: f32) -> MotorMix;
    fn arm(&mut self);
    fn disarm(&mut self);
    fn stop(&mut self);
    fn is_armed(&self) -> bool;
    fn is_enabled(&self) -> bool;
    fn num_channels(&self) -> usize;
    /// 悬停油门参考（分配层饱和/总推力基准，CLI 可调）
    fn hover_throttle(&self) -> f32;
    fn set_hover_throttle(&mut self, v: f32);
    /// #38：机型故障策略——倾斜超限 / 飞行中 IMU 失效时状态机进入
    /// Emergency，具体动作（当前四旋翼 = 全部停桨）由机型决定，
    /// 控制层不再写死"进 Emergency 必停全部电机"。
    fn fault_action(&self) -> FaultAction;
}

/// #38：机型故障动作。当前小四旋翼只有 StopAllMotors（保持现有行为）；
/// 大六旋翼空中全停通常不是合适兜底，六旋翼单桨失效后的动作由
/// 六旋翼分配实现给出（本批不实现）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FaultAction {
    /// 停全部电机（当前四旋翼行为）
    StopAllMotors,
}

/* #65：饱和策略已实现于 QuadMixer::update()——某一路触顶/触底时，
 * ①不饱和原样输出；②若 Roll/Pitch 差动跨度 ≤ throttle_max−min，保住
 * Roll/Pitch，二分最大 k∈[0,1] 削 yaw 使跨度落入区间，再整体平移油门；
 * ③若 Roll/Pitch 跨度本身超区间，令 yaw=0 并以中点为中心同比例缩放
 * Roll/Pitch（力矩方向/比例不变），再整体平移油门。对照 ArduPilot /
 * PX4 混控缩放思路；不属于控制律，换六旋翼时由新分配实现给出策略。 */

#[cfg(test)]
mod tests {
    use super::*;
    use crate::quad_mixer::{MixerConfig, QuadMixer};

    /// 分配可替换：任意 Mixer 实现都能被控制层以同一入口调用
    struct PassthroughMixer {
        armed: bool,
    }

    impl Mixer for PassthroughMixer {
        fn mix(&self, throttle: f32, _roll: f32, _pitch: f32, _yaw: f32) -> MotorMix {
            let mut out = MotorMix { num_channels: 6, ..Default::default() };
            if self.armed {
                for i in 0..6 {
                    out.motor[i] = clamp01(throttle);
                }
            }
            out
        }
        fn arm(&mut self) {
            self.armed = true;
        }
        fn disarm(&mut self) {
            self.armed = false;
        }
        fn stop(&mut self) {
            self.armed = false;
        }
        fn is_armed(&self) -> bool {
            self.armed
        }
        fn is_enabled(&self) -> bool {
            self.armed
        }
        fn num_channels(&self) -> usize {
            6
        }
        fn hover_throttle(&self) -> f32 {
            0.5
        }
        fn set_hover_throttle(&mut self, _v: f32) {}
        fn fault_action(&self) -> FaultAction {
            FaultAction::StopAllMotors
        }
    }

    fn clamp01(v: f32) -> f32 {
        if v < 0.0 {
            0.0
        } else if v > 1.0 {
            1.0
        } else {
            v
        }
    }

    #[test]
    fn motor_mix_bounds_and_channels() {
        let m = MotorMix::default();
        assert_eq!(m.num_channels, QUAD_MOTOR_CH);
        assert_eq!(m.motor.len(), MOTOR_CH_MAX);
        assert_eq!(m.iter().count(), 4);
    }

    #[test]
    fn alternate_mixer_same_entry_point() {
        let mut alt = PassthroughMixer { armed: false };
        assert_eq!(alt.num_channels(), 6);
        let out = alt.mix(0.6, 0.0, 0.0, 0.0);
        assert_eq!(out.iter().count(), 6);
        for v in out.iter() {
            assert_eq!(*v, 0.0); // 未 arm 全零
        }
        alt.arm();
        let out = alt.mix(0.6, 0.0, 0.0, 0.0);
        for v in out.iter() {
            assert!((*v - 0.6).abs() < 1e-6);
        }
        // QuadMixer 走同一 trait 入口
        let quad = QuadMixer::new(MixerConfig::default());
        let q = Mixer::mix(&quad, 0.6, 0.0, 0.0, 0.0);
        assert_eq!(q.num_channels, 4);
    }
}
