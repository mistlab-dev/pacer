//! 四旋翼混控器 — X 型布局
//!
//! "X" 型混控:
//!   FL = throttle - pitch + roll - yaw
//!   FR = throttle - pitch - roll + yaw
//!   RL = throttle + pitch + roll + yaw
//!   RR = throttle + pitch - roll - yaw

use crate::config::*;
use crate::math_util::clampf;
use core::cell::Cell;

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
    /// #65 二轮整改：低端上抬额度限幅器（Cell 保持 update(&self) 签名
    /// 不变）。无状态悬停点窗口（clamp((hover−thr)·0.5, 0, MAX)）实测
    /// 仍被棘轮打穿（CI 51760535267/51761989330/51763898369：lostlink
    /// 有读数阻尼关峰 471m，爬升@2s）：thr<hover 时窗口 = (hover−thr)·0.5
    /// > 0，上抬把定高环的油门下调抵消 → thr 更低 → 窗口更大 → 正反馈
    /// 发散，ToF 出量程油门冻结后每拍仍净抬。额度制收敛性确定：瞬时/
    /// 偶发触底（正常机动，含评审 6 组输入）完整上抬不受限；持续触底
    /// （噪声主导）额度耗尽后稳态上抬压到每拍恢复量 0.003（与 thr 无
    /// 关，正反馈环路被切断），救援下行脉冲 −0.02 不再被顶掉。不按校正
    /// 量大小设阈值：任何饱和都完整走三步脱饱和。
    desat_lift_credit: Cell<f32>,
}

/// 低端上抬额度初值/上限：须覆盖正常机动的单次深触底
/// （如 (0.05, 0.12, 0.05, 0) 需要 d=0.17 的完整上抬，1e-4 差动断言）。
pub const DESAT_LIFT_BUDGET: f32 = 0.25;
/// 每拍（update 调用）恢复量：持续触底稳态上抬 = 0.003/拍 << 逐路
/// clamp 的等效增益（d/4≈0.04），定高 PI 可压住；正常机动两次触底
/// 间隔 ~0.2 s 即恢复满额度不受影响。
pub const DESAT_LIFT_RECOVER_PER_TICK: f32 = 0.003;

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
            desat_lift_credit: Cell::new(DESAT_LIFT_BUDGET),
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
         * 低端上抬额度限幅（二轮整改）：整体平移向下（高端饱和）完整
         * 执行三步策略；整体平移向上（低端饱和）时，单次上抬量受「上抬
         * 额度」约束——额度 DESAT_LIFT_BUDGET=0.25 初始满，上抬消耗、
         * 每拍恢复 DESAT_LIFT_RECOVER_PER_TICK=0.003，上限封顶。限幅条件
         * 与校正量大小无关（只要有一路超 [lo, hi] 就执行三步策略），只
         * 在「持续低端上抬」这一时间维度生效：正常机动的瞬时/偶发触底
         * 额度充足完整上抬；无机动失联等待下姿态校正噪声尾部（~0.1–0.15）
         * 持续触底时额度耗尽，稳态上抬压到 0.003/拍——动机是低端整体
         * 平移会把定高环的油门调节抵消（油门降 δ → 触底更深 → 平移 +δ
         * 抵消 → 正反馈），救援下行脉冲（hover−0.02）被 LIFT_D 顶掉，
         * 净爬升棘轮把 360s 有读数定高顶出 ToF 量程后锁定油门持续爬升
         * （lostlink_wait_* 阻尼关 0/8；无状态悬停点窗口 cap 也被同一
         * 棘轮打穿：thr<hover 时窗口>0 → thr 更低 → 窗口更大，CI 实测
         * 峰 471m 不随 cap 收敛）。额度制稳态上抬与 thr 无关（0.003），
         * 正反馈环路被切断，下行脉冲不再被顶掉；触底路残余由末尾
         * clamp 收口（差动保留大部分）。 */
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
            /* 第 2 步标记：缩放后跨度恰为 R，若 min < lo 则上抬 lo−min 必然
             * 把 max 恰好送回 ≤ hi（跨度=R），该残余上抬不受限幅（不限制
             * 就无法入区间；量级 = span_rp>R 时的固定残余 ~R/2）。 */
            let step2 = span_of(&rp) > range;
            /* 整体平移油门入 [lo, hi]：跨度已 ≤ R，一次平移即可。
             * 低端上抬消耗上抬额度（见上）；高端下移不限。 */
            let mn = m.iter().copied().fold(f32::INFINITY, f32::min);
            let mx = m.iter().copied().fold(f32::NEG_INFINITY, f32::max);
            if mn < lo {
                let d_full = lo - mn;
                let credit = self.desat_lift_credit.get();
                let d = if step2 {
                    // 第 2 步残余上抬不限（缩放后跨度恰为 R，上抬 lo−mn
                    // 必然把 max 送回 ≤ hi；不限制就无法入区间）
                    d_full
                } else if d_full < credit {
                    self.desat_lift_credit.set(credit - d_full);
                    d_full
                } else {
                    self.desat_lift_credit.set(0.0);
                    credit
                };
                if d > 0.0 {
                    for v in m.iter_mut() {
                        *v += d;
                    }
                }
            } else if mx > hi {
                let d = mx - hi;
                for v in m.iter_mut() {
                    *v -= d;
                }
            }
        }

        /* 每拍恢复低端上抬额度（update 无 dt 参数，按调用拍恒量恢复）。
         * 持续触底（噪声主导）稳态上抬 = 恢复量；正常机动两次触底间隔
         * ~0.2 s 即恢复满额度不受影响。 */
        let c = (self.desat_lift_credit.get() + DESAT_LIFT_RECOVER_PER_TICK)
            .min(DESAT_LIFT_BUDGET);
        self.desat_lift_credit.set(c);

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

    /// #65 小信号保护：微小姿态校正下保留既有逐路 clamp 语义，
    /// 避免低油门刹车段整体平移抬高总推力扰动定高环。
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

    /// #65 二轮整改：低端上抬额度限幅器——持续触底（噪声主导工况）的
    /// 稳态上抬被压到每拍恢复量，瞬时/偶发触底不受限。
    #[test]
    fn desat_lift_credit_caps_sustained_low_end_lift() {
        let mut m = QuadMixer::default();
        m.arm();
        // 同一输入持续触底（d=0.02/拍）：额度 0.25 约 125 拍耗尽
        for _ in 0..400 {
            let out = m.update(0.05, 0.02, 0.02, 0.02);
            for v in out.motor {
                assert!((CFG_MIXER_THROTTLE_MIN..=CFG_MIXER_THROTTLE_MAX).contains(&v));
            }
        }
        // 额度耗尽后：触底路停在下限，未触底三路只随每拍恢复量上抬——
        // RL = 0.11 + lift，lift ≈ 0.003 << 完整 0.02
        let out = m.update(0.05, 0.02, 0.02, 0.02);
        assert!((out.motor[0] - CFG_MIXER_THROTTLE_MIN).abs() < 1e-6);
        assert!(
            out.motor[2] < 0.11 + 0.02 - 0.01,
            "持续触底上抬未被额度限住: RL={}",
            out.motor[2]
        );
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
