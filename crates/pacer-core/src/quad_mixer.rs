//! 四旋翼混控器 — X 型布局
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

        /* "X" 型混控（未限幅的原始四路值） */
        let mut m = [
            throttle - pitch + roll - yaw,
            throttle - pitch - roll + yaw,
            throttle + pitch + roll + yaw,
            throttle + pitch - roll - yaw,
        ];

        /* #65 脱饱和缩放策略：某一路超 [throttle_min, throttle_max] 时不再
         * 逐路 clamp（逐路截断会改变四路差动，削弱/畸变 Roll/Pitch 力矩），
         * 而是按三步处理：
         *   第 0 步：四路都在 [lo, hi] 内 → 原样输出；
         *   第 1 步：Roll/Pitch 差动跨度 ≤ R → 保住 Roll/Pitch，二分最大
         *            k∈[0,1] 削 yaw 使跨度 ≤ R，再整体平移油门；
         *   第 2 步：Roll/Pitch 跨度 > R → 令 yaw=0，以 rp 中点为中心同
         *            比例缩放 Roll/Pitch（方向不变），再整体平移油门。
         *
         * 三轮整改（复验 8065101346）：删除低端上抬额度限幅器
         * （desat_lift_credit / DESAT_LIFT_BUDGET / DESAT_LIFT_RECOVER_PER_TICK）。
         * X 型混控下四路均值恒等于油门，保住 Roll/Pitch 差动时低端整体
         * 上抬量 d = lo − thr + span/2 是每拍固定的量——任何「额度随拍数
         * 耗尽后只部分上抬、再把触底路截到 lo」的机制都必然把差动削回
         * 逐路 clamp（复验实测：连续调用第 2~6 拍起差动就掉到 0.366/
         * 0.466）。复验允许的约束（不按校正量区分、不随拍数耗尽、限制
         * 后差动仍完整）在分配层内与「四路均值 ≡ 油门」物理上不可同时
         * 成立，故按复验第 2 条的替代路径：每一拍只要有一路超 [lo, hi]
         * 都完整执行三步脱饱和，低端饱和也不例外；lostlink 场景的实测
         * 数值在 PR 描述中如实对照 master 报告。 */
        let lo = self.cfg.throttle_min;
        let hi = self.cfg.throttle_max;
        let range = hi - lo;

        let span_of = |v: &[f32; QUAD_NUM_MOTORS]| -> f32 {
            let mut mn = v[0];
            let mut mx = v[0];
            for &x in &v[1..] {
                if x < mn {
                    mn = x;
                }
                if x > mx {
                    mx = x;
                }
            }
            mx - mn
        };
        let build = |yaw_eff: f32| -> [f32; QUAD_NUM_MOTORS] {
            [
                throttle - pitch + roll - yaw_eff,
                throttle - pitch - roll + yaw_eff,
                throttle + pitch + roll + yaw_eff,
                throttle + pitch - roll - yaw_eff,
            ]
        };

        if m.iter().any(|&v| v < lo || v > hi) {
            let rp = build(0.0);
            let span_rp = span_of(&rp);
            if span_rp <= range {
                /* 第 1 步：Roll/Pitch 完全保留；span(k) 随 k 增大不减，
                 * 二分最大可行 k（k=1 已满足则直接取 1）。 */
                let k = if span_of(&m) <= range {
                    1.0
                } else {
                    let mut a = 0.0f32;
                    let mut b = 1.0f32;
                    for _ in 0..12 {
                        let mid = 0.5 * (a + b);
                        if span_of(&build(mid * yaw)) <= range {
                            a = mid;
                        } else {
                            b = mid;
                        }
                    }
                    a
                };
                m = build(k * yaw);
            } else {
                /* 第 2 步：yaw 完全放弃，Roll/Pitch 同比例缩放（力矩比不变）。
                 * 缩放后跨度恰为 R，均值回到 thr；整体平移由下方统一处理。 */
                let rp_min = rp.iter().copied().fold(f32::INFINITY, f32::min);
                let rp_max = rp.iter().copied().fold(f32::NEG_INFINITY, f32::max);
                let c = 0.5 * (rp_max + rp_min);
                let s = range / span_rp;
                for i in 0..QUAD_NUM_MOTORS {
                    m[i] = c + (rp[i] - c) * s;
                }
            }
            /* 整体平移油门入 [lo, hi]：跨度已 ≤ R，一次平移即可。
             * 低端上抬与高端下移均完整执行（不部分上抬、不截断触底路，
             * Roll/Pitch 差动完整保留）。 */
            let mn = m.iter().copied().fold(f32::INFINITY, f32::min);
            let mx = m.iter().copied().fold(f32::NEG_INFINITY, f32::max);
            if mn < lo {
                let d = lo - mn;
                for v in m.iter_mut() {
                    *v += d;
                }
            } else if mx > hi {
                let d = mx - hi;
                for v in m.iter_mut() {
                    *v -= d;
                }
            }
        }

        /* 仅消除极小浮点误差，不代替上面的脱饱和算法 */
        for v in m.iter_mut() {
            *v = clampf(*v, lo, hi);
        }
        out.motor = m;

        out
    }
}

/* ---- #35：四旋翼分配实现接入机型无关的分配层接口 ----
 * 控制层经 crate::mixer::Mixer trait 调用，不再直接依赖 QuadMixer。
 * mix() 与 update() 数学完全一致，行为不变。 */
impl crate::mixer::Mixer for QuadMixer {
    fn mix(&self, throttle: f32, roll: f32, pitch: f32, yaw: f32) -> crate::mixer::MotorMix {
        let q = self.update(throttle, roll, pitch, yaw);
        let mut out = crate::mixer::MotorMix {
            motor: [0.0; crate::mixer::MOTOR_CH_MAX],
            num_channels: crate::mixer::QUAD_MOTOR_CH,
        };
        out.motor[..crate::mixer::QUAD_MOTOR_CH].copy_from_slice(&q.motor);
        out
    }
    fn arm(&mut self) {
        QuadMixer::arm(self)
    }
    fn disarm(&mut self) {
        QuadMixer::disarm(self)
    }
    fn stop(&mut self) {
        QuadMixer::stop(self)
    }
    fn is_armed(&self) -> bool {
        QuadMixer::is_armed(self)
    }
    fn is_enabled(&self) -> bool {
        QuadMixer::is_enabled(self)
    }
    fn num_channels(&self) -> usize {
        QUAD_NUM_MOTORS
    }
    fn hover_throttle(&self) -> f32 {
        self.cfg.throttle_hover
    }
    fn set_hover_throttle(&mut self, v: f32) {
        self.cfg.throttle_hover = v;
    }
    /// #38：当前四旋翼故障动作 = 全部停桨（行为不变）
    fn fault_action(&self) -> crate::mixer::FaultAction {
        crate::mixer::FaultAction::StopAllMotors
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

        // roll=+0.1 (右滚): FL/RL 加, FR/RR 减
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

    /// #65-1：不饱和时与原始 X 型公式逐路相等（算法不改变既有行为）
    #[test]
    fn desat_unsaturated_unchanged() {
        let mut m = QuadMixer::default();
        m.arm();
        for (thr, r, p, y) in [
            (0.5, 0.1, 0.1, 0.1),
            (0.35, -0.2, 0.15, -0.05),
            (0.6, 0.0, 0.0, 0.0),
        ] {
            let out = m.update(thr, r, p, y);
            let raw = [
                thr - p + r - y,
                thr - p - r + y,
                thr + p + r + y,
                thr + p - r - y,
            ];
            for i in 0..4 {
                assert!(
                    (out.motor[i] - raw[i]).abs() < 1e-6,
                    "不饱和输入 ({thr},{r},{p},{y}) 第 {i} 路被改写: {} vs {}",
                    out.motor[i],
                    raw[i]
                );
            }
        }
    }

    /// 四路差动口径（与 plant 力矩一致）
    fn diffs(m: &[f32; 4]) -> (f32, f32, f32) {
        let roll = (m[0] + m[2]) - (m[1] + m[3]);
        let pitch = (m[2] + m[3]) - (m[0] + m[1]);
        let yaw = (m[1] + m[2]) - (m[0] + m[3]);
        (roll, pitch, yaw)
    }

    #[test]
    fn desat_high_throttle_preserves_roll_pitch() {
        let mut m = QuadMixer::default();
        m.arm();
        let out = m.update(0.95, 0.2, 0.0, 0.0);
        let lo = CFG_MIXER_THROTTLE_MIN;
        let hi = CFG_MIXER_THROTTLE_MAX;
        for v in out.motor {
            assert!((lo..=hi).contains(&v), "越界输出 {v}");
        }
        let (roll, _, _) = diffs(&out.motor);
        assert!((roll - 4.0 * 0.2).abs() < 1e-4, "高油门 Roll 差动被削: {roll}");
    }

    #[test]
    fn desat_low_throttle_preserves_roll_pitch() {
        let mut m = QuadMixer::default();
        m.arm();
        let out = m.update(0.08, 0.2, 0.0, 0.0);
        for v in out.motor {
            assert!(v >= CFG_MIXER_THROTTLE_MIN - 1e-6, "低于下限 {v}");
        }
        let (roll, _, _) = diffs(&out.motor);
        assert!((roll - 4.0 * 0.2).abs() < 1e-4, "低油门 Roll 差动被削: {roll}");
    }

    #[test]
    fn desat_trims_yaw_keeps_roll_pitch() {
        let mut m = QuadMixer::default();
        m.arm();
        // span_rp=0.6 <= R=0.95，但加入 yaw=0.3 后 span=1.2 > R
        let out = m.update(0.9, 0.3, 0.0, 0.3);
        let (roll, _, yaw_diff) = diffs(&out.motor);
        assert!((roll - 4.0 * 0.3).abs() < 1e-4, "Roll 差动被削: {roll}");
        assert!(yaw_diff > 0.0 && yaw_diff < 4.0 * 0.3, "yaw 未同向缩小: {yaw_diff}");
        for v in out.motor {
            assert!((CFG_MIXER_THROTTLE_MIN..=CFG_MIXER_THROTTLE_MAX).contains(&v));
        }
    }

    #[test]
    fn desat_rp_span_over_range_keeps_ratio_and_drops_yaw() {
        let mut m = QuadMixer::default();
        m.arm();
        let out = m.update(0.5, 0.8, 0.6, 0.3);
        let (roll, pitch, yaw_diff) = diffs(&out.motor);
        assert!(yaw_diff.abs() < 1e-5, "跨度超区间时 yaw 未归零: {yaw_diff}");
        assert!((roll / pitch - 0.8 / 0.6).abs() < 1e-3, "R/P 力矩方向畸变: {roll}/{pitch}");
        for v in out.motor {
            assert!((CFG_MIXER_THROTTLE_MIN..=CFG_MIXER_THROTTLE_MAX).contains(&v));
        }
    }

    /// #65 小校正量同样走三步脱饱和（复验 8061596911：不允许按校正量
    /// 大小绕过三步策略退回逐路 clamp）。
    #[test]
    fn desat_small_correction_still_desaturates() {
        let mut m = QuadMixer::default();
        m.arm();
        // 小校正量同样走三步脱饱和（复验 8061596911：不允许按校正量大小
        // 绕过三步策略）：四路触底 0.03 → 上抬 0.02 → Roll 差动完整保留
        let out = m.update(0.05, 0.02, 0.02, 0.02);
        assert!((out.motor[0] - 0.05).abs() < 1e-6);
        assert!((out.motor[1] - 0.05).abs() < 1e-6);
        assert!((out.motor[2] - 0.13).abs() < 1e-6);
        assert!((out.motor[3] - 0.05).abs() < 1e-6);
        let (roll, _, _) = diffs(&out.motor);
        assert!((roll - 4.0 * 0.02).abs() < 1e-4, "小校正量 Roll 差动被削: {roll}");
    }

    #[test]
    fn desat_medium_correction_full_diff() {
        // 复验 8061596911 的 6 组输入：校正量 ≤ 0.18 的正常饱和工况，
        // 差动都必须回到未限幅期望值（额度制下瞬时触底完整上抬不受限）。
        // 每组独立 mixer（与评审复现口径一致：额度满）。
        let mk = || {
            let mut m = QuadMixer::default();
            m.arm();
            m
        };
        let (roll, _, _) = diffs(&mk().update(0.95, 0.15, 0.0, 0.0).motor);
        assert!((roll - 0.6).abs() < 1e-4, "高油门中校正 Roll 差动: {roll}");
        let (roll, _, _) = diffs(&mk().update(0.08, 0.15, 0.0, 0.0).motor);
        assert!((roll - 0.6).abs() < 1e-4, "低油门中校正 Roll 差动: {roll}");
        let (roll, pitch, yaw_diff) = diffs(&mk().update(0.98, 0.12, 0.08, 0.0).motor);
        assert!((roll - 0.48).abs() < 1e-4, "双轴 Roll 差动: {roll}");
        assert!((pitch - 0.32).abs() < 1e-4, "双轴 Pitch 差动: {pitch}");
        assert!(yaw_diff.abs() < 1e-4, "双轴 Yaw 差动: {yaw_diff}");
        let (roll, pitch, _) = diffs(&mk().update(0.90, 0.15, 0.10, 0.0).motor);
        assert!((roll - 0.6).abs() < 1e-4 && (pitch - 0.4).abs() < 1e-4);
        let (roll, _, _) = diffs(&mk().update(0.95, 0.18, 0.0, 0.0).motor);
        assert!((roll - 0.72).abs() < 1e-4);
        let (roll, pitch, _) = diffs(&mk().update(0.05, 0.12, 0.05, 0.0).motor);
        assert!((roll - 0.48).abs() < 1e-4 && (pitch - 0.2).abs() < 1e-4);
    }

    /// #65 三轮整改：持续调用单测（复验 8065101346）——同一已解锁 mixer
    /// 连续 400 拍（1s@400Hz）逐拍断言差动完整，低端饱和不随拍数退回
    /// 逐路 clamp（额度限幅已删除，每拍完整三步脱饱和）。
    #[test]
    fn desat_sustained_low_throttle_full_diff() {
        let cases: [(&str, (f32, f32, f32, f32), f32, f32, f32); 3] = [
            ("roll0.20", (0.08, 0.20, 0.0, 0.0), 0.80, 0.0, 0.0),
            ("roll0.15", (0.08, 0.15, 0.0, 0.0), 0.60, 0.0, 0.0),
            ("dualaxis", (0.05, 0.12, 0.05, 0.0), 0.48, 0.20, 0.0),
        ];
        for (name, input, er, ep, ey) in cases {
            let mut m = QuadMixer::default();
            m.arm();
            for tick in 0..400 {
                let (roll, pitch, yaw_diff) = diffs(&m.update(input.0, input.1, input.2, input.3).motor);
                assert!(
                    (roll - er).abs() < 1e-4,
                    "{name} 第 {tick} 拍 Roll 差动被削: {roll} (期望 {er})"
                );
                assert!(
                    (pitch - ep).abs() < 1e-4,
                    "{name} 第 {tick} 拍 Pitch 差动被削: {pitch} (期望 {ep})"
                );
                assert!(
                    (yaw_diff - ey).abs() < 1e-4,
                    "{name} 第 {tick} 拍 Yaw 差动非零: {yaw_diff}"
                );
            }
        }
    }

    #[test]
    fn desat_boundary_and_random_scan() {
        let mut m = QuadMixer::default();
        m.arm();
        let lo = CFG_MIXER_THROTTLE_MIN;
        let hi = CFG_MIXER_THROTTLE_MAX;
        // thr=0 且无修正 → 全为 throttle_min（既有断言）
        for v in m.update(0.0, 0.0, 0.0, 0.0).motor {
            assert!((v - lo).abs() < 1e-6);
        }
        // 固定种子 1000 组伪随机扫描：恒在 [lo, hi]；不饱和输入逐路不变
        let mut state: u32 = 0x1234_5678;
        let mut next = || {
            state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (state as f32 / u32::MAX as f32) * 2.0 - 1.0
        };
        for _ in 0..1000 {
            let (thr, r, p, y) = (next(), next(), next(), next());
            let out = m.update(thr, r, p, y);
            let r = clampf(r, -1.0, 1.0);
            let p = clampf(p, -1.0, 1.0);
            let y = clampf(y, -1.0, 1.0);
            let raw = [
                thr - p + r - y,
                thr - p - r + y,
                thr + p + r + y,
                thr + p - r - y,
            ];
            let saturated = raw.iter().any(|&v| v < lo || v > hi);
            for i in 0..4 {
                assert!(
                    (lo..=hi).contains(&out.motor[i]),
                    "输出越界: ({thr},{r},{p},{y}) -> {:?}",
                    out.motor
                );
                if !saturated {
                    assert!(
                        (out.motor[i] - raw[i]).abs() < 1e-6,
                        "不饱和输入被改写: ({thr},{r},{p},{y}) -> {:?} vs {:?}",
                        out.motor,
                        raw
                    );
                }
            }
        }
    }
}
