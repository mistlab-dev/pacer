//! params: 运行时参数表（可调参数唯一真源）+ 掉电持久化记录
//!
//! 背景：原来所有可调量都是 `config::CFG_*` 编译期常量，`set pid` 只改内存里的
//! 控制器增益，一掉电就回默认，调参必须重新烧固件。本模块把需要现场整定的量
//! 收进一张定长表：默认值取自 `CFG_*`，每项带上下限，改值必须过界检查，
//! 并能整体序列化成带 magic/version/CRC32 的记录写进片上 flash。
//!
//! 与硬件无关，宿主可完整单测。

use crate::bias_store::crc32;
use crate::config;

/// 记录 magic ("PCPA")
pub const PARAM_MAGIC: u32 = u32::from_le_bytes(*b"PCPA");
/// 格式版本：参数增删改语义时递增，旧记录自动失效回默认值
pub const PARAM_VERSION: u8 = 1;

/// 参数项个数
pub const PARAM_COUNT: usize = 24;

/// 序列化后总长度：magic(4) + version(1) + count(1) + reserved(2) + 24×f32(96) + crc32(4) = 108
pub const PARAM_RECORD_SIZE: usize = 108;

// ---- 参数索引（顺序必须与 PARAM_TABLE 一致）----
pub const IDX_RATE_ROLL_KP: usize = 0;
pub const IDX_RATE_ROLL_KI: usize = 1;
pub const IDX_RATE_ROLL_KD: usize = 2;
pub const IDX_RATE_PITCH_KP: usize = 3;
pub const IDX_RATE_PITCH_KI: usize = 4;
pub const IDX_RATE_PITCH_KD: usize = 5;
pub const IDX_RATE_YAW_KP: usize = 6;
pub const IDX_RATE_YAW_KI: usize = 7;
pub const IDX_RATE_YAW_KD: usize = 8;
pub const IDX_ANGLE_ROLL_KP: usize = 9;
pub const IDX_ANGLE_ROLL_KI: usize = 10;
pub const IDX_ANGLE_ROLL_KD: usize = 11;
pub const IDX_ANGLE_PITCH_KP: usize = 12;
pub const IDX_ANGLE_PITCH_KI: usize = 13;
pub const IDX_ANGLE_PITCH_KD: usize = 14;
pub const IDX_MAX_ANGLE: usize = 15;
pub const IDX_MAX_ROLL_RATE: usize = 16;
pub const IDX_MAX_PITCH_RATE: usize = 17;
pub const IDX_MAX_YAW_RATE: usize = 18;
pub const IDX_HOVER_THROTTLE: usize = 19;
pub const IDX_TAKEOFF_THROTTLE: usize = 20;
pub const IDX_TAKEOFF_RAMP_RATE: usize = 21;
pub const IDX_LAND_RATE: usize = 22;
pub const IDX_LAND_TIMEOUT: usize = 23;

/// 一项参数的定义：名字（CLI 用）+ 允许区间
#[derive(Debug, Clone, Copy)]
pub struct ParamDef {
    pub name: &'static str,
    pub min: f32,
    pub max: f32,
}

/// 参数表：名字与上下限。上限刻意留余量，只拦明显写错的数量级
/// （例如把 kp 写成 40、把角度写成 300），不做飞行品质意义上的限制。
pub const PARAM_TABLE: [ParamDef; PARAM_COUNT] = [
    ParamDef { name: "rate.roll.kp", min: 0.0, max: 10.0 },
    ParamDef { name: "rate.roll.ki", min: 0.0, max: 5.0 },
    ParamDef { name: "rate.roll.kd", min: 0.0, max: 5.0 },
    ParamDef { name: "rate.pitch.kp", min: 0.0, max: 10.0 },
    ParamDef { name: "rate.pitch.ki", min: 0.0, max: 5.0 },
    ParamDef { name: "rate.pitch.kd", min: 0.0, max: 5.0 },
    ParamDef { name: "rate.yaw.kp", min: 0.0, max: 10.0 },
    ParamDef { name: "rate.yaw.ki", min: 0.0, max: 5.0 },
    ParamDef { name: "rate.yaw.kd", min: 0.0, max: 5.0 },
    ParamDef { name: "angle.roll.kp", min: 0.0, max: 20.0 },
    ParamDef { name: "angle.roll.ki", min: 0.0, max: 10.0 },
    ParamDef { name: "angle.roll.kd", min: 0.0, max: 10.0 },
    ParamDef { name: "angle.pitch.kp", min: 0.0, max: 20.0 },
    ParamDef { name: "angle.pitch.ki", min: 0.0, max: 10.0 },
    ParamDef { name: "angle.pitch.kd", min: 0.0, max: 10.0 },
    ParamDef { name: "angle.max_deg", min: 5.0, max: 60.0 },
    ParamDef { name: "rate.max_roll_dps", min: 30.0, max: 720.0 },
    ParamDef { name: "rate.max_pitch_dps", min: 30.0, max: 720.0 },
    ParamDef { name: "rate.max_yaw_dps", min: 30.0, max: 720.0 },
    ParamDef { name: "thr.hover", min: 0.20, max: 0.80 },
    ParamDef { name: "thr.takeoff", min: 0.10, max: 0.90 },
    ParamDef { name: "thr.takeoff_ramp", min: 0.05, max: 2.0 },
    ParamDef { name: "land.rate_mps", min: 0.10, max: 2.0 },
    ParamDef { name: "land.timeout_s", min: 3.0, max: 120.0 },
];

/// 增益项 → 姿态控制器里的 (轴, 是否速率环, kp/ki/kd) 映射。
/// yaw 没有角度环，所以只有 15 项：3 轴 × 速率环 + roll/pitch × 角度环。
pub const GAIN_MAP: [(usize, crate::cli::Axis, bool, crate::cli::PidParam); 15] = [
    (IDX_RATE_ROLL_KP, crate::cli::Axis::Roll, true, crate::cli::PidParam::Kp),
    (IDX_RATE_ROLL_KI, crate::cli::Axis::Roll, true, crate::cli::PidParam::Ki),
    (IDX_RATE_ROLL_KD, crate::cli::Axis::Roll, true, crate::cli::PidParam::Kd),
    (IDX_RATE_PITCH_KP, crate::cli::Axis::Pitch, true, crate::cli::PidParam::Kp),
    (IDX_RATE_PITCH_KI, crate::cli::Axis::Pitch, true, crate::cli::PidParam::Ki),
    (IDX_RATE_PITCH_KD, crate::cli::Axis::Pitch, true, crate::cli::PidParam::Kd),
    (IDX_RATE_YAW_KP, crate::cli::Axis::Yaw, true, crate::cli::PidParam::Kp),
    (IDX_RATE_YAW_KI, crate::cli::Axis::Yaw, true, crate::cli::PidParam::Ki),
    (IDX_RATE_YAW_KD, crate::cli::Axis::Yaw, true, crate::cli::PidParam::Kd),
    (IDX_ANGLE_ROLL_KP, crate::cli::Axis::Roll, false, crate::cli::PidParam::Kp),
    (IDX_ANGLE_ROLL_KI, crate::cli::Axis::Roll, false, crate::cli::PidParam::Ki),
    (IDX_ANGLE_ROLL_KD, crate::cli::Axis::Roll, false, crate::cli::PidParam::Kd),
    (IDX_ANGLE_PITCH_KP, crate::cli::Axis::Pitch, false, crate::cli::PidParam::Kp),
    (IDX_ANGLE_PITCH_KI, crate::cli::Axis::Pitch, false, crate::cli::PidParam::Ki),
    (IDX_ANGLE_PITCH_KD, crate::cli::Axis::Pitch, false, crate::cli::PidParam::Kd),
];

/// 设置参数失败的原因（CLI 直接把这些原因打给用户）
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParamError {
    /// 索引越界
    Index,
    /// 没有这个参数名
    UnknownName,
    /// 值不是有限数（NaN / ±inf）
    NotFinite,
    /// 值超出该参数允许区间
    OutOfRange,
}

/// 运行时参数表
#[derive(Debug, Clone, PartialEq)]
pub struct Params {
    values: [f32; PARAM_COUNT],
}

impl Params {
    /// 默认值：与 `config::CFG_*` 一致（掉电/记录失效时回到这里）
    pub const fn defaults() -> Self {
        Self {
            values: [
                config::CFG_QUAD_ROLL_RATE_KP,
                config::CFG_QUAD_ROLL_RATE_KI,
                config::CFG_QUAD_ROLL_RATE_KD,
                config::CFG_QUAD_PITCH_RATE_KP,
                config::CFG_QUAD_PITCH_RATE_KI,
                config::CFG_QUAD_PITCH_RATE_KD,
                config::CFG_QUAD_YAW_RATE_KP,
                config::CFG_QUAD_YAW_RATE_KI,
                config::CFG_QUAD_YAW_RATE_KD,
                config::CFG_QUAD_ROLL_ANGLE_KP,
                config::CFG_QUAD_ROLL_ANGLE_KI,
                config::CFG_QUAD_ROLL_ANGLE_KD,
                config::CFG_QUAD_PITCH_ANGLE_KP,
                config::CFG_QUAD_PITCH_ANGLE_KI,
                config::CFG_QUAD_PITCH_ANGLE_KD,
                config::CFG_QUAD_MAX_ANGLE,
                config::CFG_QUAD_MAX_ROLL_RATE,
                config::CFG_QUAD_MAX_PITCH_RATE,
                config::CFG_QUAD_MAX_YAW_RATE,
                config::CFG_HOVER_THROTTLE,
                config::CFG_TAKEOFF_THROTTLE,
                config::CFG_TAKEOFF_RAMP_RATE,
                config::CFG_LAND_RATE_MPS,
                config::CFG_LAND_TIMEOUT_SEC,
            ],
        }
    }

    /// 按索引读值
    pub fn get(&self, idx: usize) -> Option<f32> {
        self.values.get(idx).copied()
    }

    /// 按索引写值：越界索引 / 非有限数 / 超出区间都拒绝，不做静默截断
    pub fn set(&mut self, idx: usize, value: f32) -> Result<f32, ParamError> {
        let def = PARAM_TABLE.get(idx).ok_or(ParamError::Index)?;
        if !value.is_finite() {
            return Err(ParamError::NotFinite);
        }
        if value < def.min || value > def.max {
            return Err(ParamError::OutOfRange);
        }
        self.values[idx] = value;
        Ok(value)
    }

    /// 按名字查索引
    pub fn find(name: &str) -> Option<usize> {
        PARAM_TABLE.iter().position(|d| d.name == name)
    }

    /// 按名字查上下限
    pub fn bounds(name: &str) -> Option<(f32, f32)> {
        Self::find(name).map(|i| (PARAM_TABLE[i].min, PARAM_TABLE[i].max))
    }

    /// 按名字写值，返回该参数索引
    pub fn set_by_name(&mut self, name: &str, value: f32) -> Result<usize, ParamError> {
        let idx = Self::find(name).ok_or(ParamError::UnknownName)?;
        self.set(idx, value)?;
        Ok(idx)
    }

    /// 全部恢复默认值
    pub fn reset(&mut self) {
        *self = Self::defaults();
    }

    /// 把参数表里的 15 个增益写进姿态控制器。
    /// 上电载入持久化记录（或 `reset`）之后调用，保证控制器与表一致。
    pub fn apply_to_attitude(&self, ac: &mut crate::attitude::AttitudeCtrl) {
        for (idx, axis, rate_mode, param) in GAIN_MAP {
            if let Some(v) = self.get(idx) {
                ac.set_rate_gain(axis, rate_mode, param, v);
            }
        }
    }

    /// #25（c-wind 二审）：把 15 个增益项 set 成默认值（其余项不动）。
    /// `reset` 落盘时用——非增益项（hover_thr 等）保留已保存值。
    pub fn reset_gains_to_defaults(&mut self) {
        let d = Self::defaults();
        for (idx, ..) in GAIN_MAP {
            if let Some(v) = d.get(idx) {
                let _ = self.set(idx, v);
            }
        }
    }

    /// #25（c-wind 二审）：从控制器现值把 15 个增益项抄进表里
    /// （其余项不动）。`set pid` 落盘时用——增益=内存现值，
    /// 非增益项保留已保存值。
    pub fn copy_gains_from_attitude(&mut self, ac: &crate::attitude::AttitudeCtrl) {
        for (idx, axis, rate_mode, param) in GAIN_MAP {
            if let Some((kp, ki, kd)) = ac.rate_gains(axis, rate_mode) {
                let v = match param {
                    crate::cli::PidParam::Kp => kp,
                    crate::cli::PidParam::Ki => ki,
                    crate::cli::PidParam::Kd => kd,
                };
                let _ = self.set(idx, v); // 控制器现值必然在区间内
            }
        }
    }

    /// Flash 工作任务用：从另一张表把 15 个增益项抄进本表
    /// （其余项不动）。CLI 分支在 400Hz 中断里把控制器现值抄进
    /// 请求 payload（Params 表），worker 落盘时以已保存记录为基底、
    /// 覆盖这份增益快照——中断与 worker 解耦，worker 不需要碰控制器。
    pub fn copy_gains_from(&mut self, src: &Params) {
        for (idx, ..) in GAIN_MAP {
            if let Some(v) = src.get(idx) {
                let _ = self.set(idx, v); // 快照来自合法表，必然在区间内
            }
        }
    }

    /// #25/#43：把悬停油门（thr.hover）写进混控器。
    /// `config set hover_thr` 落盘与上电载入持久化记录后调用——
    /// 只改混控器不落盘（旧实现）会在下次上电回到默认值。
    pub fn apply_hover(&self, mixer: &mut impl crate::mixer::Mixer) {
        if let Some(v) = self.get(IDX_HOVER_THROTTLE) {
            mixer.set_hover_throttle(v);
        }
    }

    /// #25：(轴, 是否速率环, kp/ki/kd) → 参数表索引。
    /// yaw 没有角度环 → None。
    pub fn gain_index(
        axis: crate::cli::Axis,
        rate_mode: bool,
        param: crate::cli::PidParam,
    ) -> Option<usize> {
        GAIN_MAP
            .iter()
            .find(|(_, a, rm, p)| *a == axis && *rm == rate_mode && *p == param)
            .map(|(idx, _, _, _)| *idx)
    }

    /// #25：从当前控制器增益读回一份 Params（其余项取默认值），
    /// 使 `set pid` 走参数表时不会把别的轴意外改回默认。
    pub fn from_attitude(ac: &crate::attitude::AttitudeCtrl) -> Self {
        let mut p = Self::defaults();
        for (idx, axis, rate_mode, param) in GAIN_MAP {
            if let Some((kp, ki, kd)) = ac.rate_gains(axis, rate_mode) {
                let v = match param {
                    crate::cli::PidParam::Kp => kp,
                    crate::cli::PidParam::Ki => ki,
                    crate::cli::PidParam::Kd => kd,
                };
                let _ = p.set(idx, v); // 控制器现值必然在区间内
            }
        }
        p
    }

    /// 序列化：magic(4) + version(1) + count(1) + reserved(2) + 24×f32(96) + crc32(4)
    /// 全部小端。CRC 覆盖前 104 字节（CRC 自身除外）。
    pub fn encode(&self) -> [u8; PARAM_RECORD_SIZE] {
        let mut buf = [0u8; PARAM_RECORD_SIZE];
        buf[0..4].copy_from_slice(&PARAM_MAGIC.to_le_bytes());
        buf[4] = PARAM_VERSION;
        buf[5] = PARAM_COUNT as u8;
        // buf[6..8] reserved = 0
        let mut off = 8;
        for v in self.values.iter() {
            buf[off..off + 4].copy_from_slice(&v.to_le_bytes());
            off += 4;
        }
        let crc = crc32(&buf[0..PARAM_RECORD_SIZE - 4]);
        buf[PARAM_RECORD_SIZE - 4..].copy_from_slice(&crc.to_le_bytes());
        buf
    }

    /// 反序列化：magic / version / count / CRC 任一不符返回 None；
    /// 数值必须有限且落在当前区间内（flash 擦除态 0xFF、固件改了区间都会在此被拒，
    /// 调用方回退 `defaults()`）。
    pub fn decode(buf: &[u8; PARAM_RECORD_SIZE]) -> Option<Self> {
        if u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]) != PARAM_MAGIC {
            return None;
        }
        if buf[4] != PARAM_VERSION {
            return None;
        }
        if buf[5] as usize != PARAM_COUNT {
            return None;
        }
        let crc_stored = u32::from_le_bytes([
            buf[PARAM_RECORD_SIZE - 4],
            buf[PARAM_RECORD_SIZE - 3],
            buf[PARAM_RECORD_SIZE - 2],
            buf[PARAM_RECORD_SIZE - 1],
        ]);
        if crc32(&buf[0..PARAM_RECORD_SIZE - 4]) != crc_stored {
            return None;
        }
        let mut p = Self::defaults();
        let mut off = 8;
        for (idx, def) in PARAM_TABLE.iter().enumerate() {
            let v = f32::from_le_bytes([buf[off], buf[off + 1], buf[off + 2], buf[off + 3]]);
            if !v.is_finite() || v < def.min || v > def.max {
                return None;
            }
            p.values[idx] = v;
            off += 4;
        }
        Some(p)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults_match_config_and_are_in_bounds() {
        let p = Params::defaults();
        assert_eq!(p.get(IDX_RATE_ROLL_KP), Some(config::CFG_QUAD_ROLL_RATE_KP));
        assert_eq!(p.get(IDX_ANGLE_PITCH_KD), Some(config::CFG_QUAD_PITCH_ANGLE_KD));
        assert_eq!(p.get(IDX_HOVER_THROTTLE), Some(config::CFG_HOVER_THROTTLE));
        assert_eq!(p.get(IDX_LAND_TIMEOUT), Some(config::CFG_LAND_TIMEOUT_SEC));
        // 默认值必须自身合法，否则 reset 之后立刻 OutOfRange
        for i in 0..PARAM_COUNT {
            let v = p.get(i).expect("index in range");
            let d = PARAM_TABLE[i];
            assert!(v >= d.min && v <= d.max, "{} 默认值 {} 越界", d.name, v);
        }
        assert_eq!(p.get(PARAM_COUNT), None);
    }

    #[test]
    fn names_unique_and_findable() {
        for i in 0..PARAM_COUNT {
            let name = PARAM_TABLE[i].name;
            assert_eq!(Params::find(name), Some(i), "{} 查索引不对", name);
            assert!(
                PARAM_TABLE[..i].iter().all(|d| d.name != name),
                "{} 重名",
                name
            );
        }
        assert_eq!(Params::find("rate.roll.kp"), Some(IDX_RATE_ROLL_KP));
        assert_eq!(Params::find("no.such.param"), None);
        assert_eq!(Params::find(""), None);
    }

    #[test]
    fn set_rejects_bad_input_without_touching_value() {
        let mut p = Params::defaults();
        let before = p.get(IDX_RATE_ROLL_KP).unwrap();
        // 超上限 / 低于下限 / NaN / inf 全部拒绝，且原值不变
        assert_eq!(p.set(IDX_RATE_ROLL_KP, 40.0), Err(ParamError::OutOfRange));
        assert_eq!(p.set(IDX_RATE_ROLL_KP, -0.1), Err(ParamError::OutOfRange));
        assert_eq!(p.set(IDX_RATE_ROLL_KP, f32::NAN), Err(ParamError::NotFinite));
        assert_eq!(
            p.set(IDX_RATE_ROLL_KP, f32::INFINITY),
            Err(ParamError::NotFinite)
        );
        assert_eq!(p.get(IDX_RATE_ROLL_KP), Some(before));
        // 越界索引
        assert_eq!(p.set(PARAM_COUNT, 1.0), Err(ParamError::Index));
        // 边界值本身合法
        assert_eq!(p.set(IDX_RATE_ROLL_KP, 10.0), Ok(10.0));
        assert_eq!(p.set(IDX_RATE_ROLL_KP, 0.0), Ok(0.0));
    }

    #[test]
    fn set_by_name_works_and_unknown_rejected() {
        let mut p = Params::defaults();
        assert_eq!(p.set_by_name("angle.max_deg", 25.0), Ok(IDX_MAX_ANGLE));
        assert_eq!(p.get(IDX_MAX_ANGLE), Some(25.0));
        assert_eq!(Params::bounds("angle.max_deg"), Some((5.0, 60.0)));
        assert_eq!(
            p.set_by_name("angle.max_deg", 90.0),
            Err(ParamError::OutOfRange)
        );
        assert_eq!(
            p.set_by_name("angle.maxx_deg", 25.0),
            Err(ParamError::UnknownName)
        );
    }

    #[test]
    fn reset_restores_defaults() {
        let mut p = Params::defaults();
        p.set(IDX_TAKEOFF_THROTTLE, 0.70).unwrap();
        p.reset();
        assert_eq!(p, Params::defaults());
    }

    #[test]
    fn apply_to_attitude_matches_table() {
        use crate::attitude::{AttMode, AttitudeCtrl};
        use crate::cli::Axis;

        // 默认参数应用到控制器后，读回来的增益应与表里一致
        let p = Params::defaults();
        let mut ac = AttitudeCtrl::new();
        p.apply_to_attitude(&mut ac);
        assert_eq!(
            ac.rate_gains(Axis::Roll, true),
            Some((
                config::CFG_QUAD_ROLL_RATE_KP,
                config::CFG_QUAD_ROLL_RATE_KI,
                config::CFG_QUAD_ROLL_RATE_KD
            ))
        );
        assert_eq!(
            ac.rate_gains(Axis::Pitch, false),
            Some((
                config::CFG_QUAD_PITCH_ANGLE_KP,
                config::CFG_QUAD_PITCH_ANGLE_KI,
                config::CFG_QUAD_PITCH_ANGLE_KD
            ))
        );

        // 改表后应用，值应落到控制器对应环上，且不影响没改的轴
        let mut p = Params::defaults();
        p.set(IDX_RATE_YAW_KP, 0.42).unwrap();
        p.set(IDX_ANGLE_ROLL_KI, 0.07).unwrap();
        let mut ac = AttitudeCtrl::new();
        ac.set_mode(AttMode::Angle);
        p.apply_to_attitude(&mut ac);
        assert_eq!(ac.rate_gains(Axis::Yaw, true), Some((0.42, config::CFG_QUAD_YAW_RATE_KI, config::CFG_QUAD_YAW_RATE_KD)));
        assert_eq!(
            ac.rate_gains(Axis::Roll, false),
            Some((config::CFG_QUAD_ROLL_ANGLE_KP, 0.07, config::CFG_QUAD_ROLL_ANGLE_KD))
        );
        assert_eq!(ac.mode(), AttMode::Angle);
    }

    #[test]
    fn encode_decode_roundtrip() {
        let mut p = Params::defaults();
        p.set(IDX_RATE_PITCH_KP, 0.55).unwrap();
        p.set(IDX_HOVER_THROTTLE, 0.48).unwrap();
        let buf = p.encode();
        assert_eq!(buf.len(), PARAM_RECORD_SIZE);
        assert_eq!(Params::decode(&buf), Some(p));
        // 默认值也要能过一遍编解码
        assert_eq!(Params::decode(&Params::defaults().encode()), Some(Params::defaults()));
    }

    /// Flash 工作任务路径：以已保存记录为基底，copy_gains_from 覆盖增益
    /// 快照——非增益项（hover_thr）必须保留基底值，不被快照写回默认。
    #[test]
    fn copy_gains_from_keeps_non_gain_fields() {
        let mut base = Params::defaults();
        base.set(IDX_HOVER_THROTTLE, 0.43).unwrap();
        // 快照：改了一个增益 + hover_thr 变成别的值（快照不应携带
        // 非增益项——CLI 分支只抄增益）
        let mut snap = Params::defaults();
        snap.set(IDX_RATE_ROLL_KP, 0.77).unwrap();
        snap.set(IDX_HOVER_THROTTLE, 0.60).unwrap();
        base.copy_gains_from(&snap);
        assert_eq!(base.get(IDX_RATE_ROLL_KP), Some(0.77));
        // hover_thr 来自基底（0.43），不是快照的 0.60 也不是默认
        assert_eq!(base.get(IDX_HOVER_THROTTLE), Some(0.43));
        // 其余增益=快照默认值（快照是 defaults+一处改动）
        assert_eq!(base.get(IDX_RATE_PITCH_KP), Params::defaults().get(IDX_RATE_PITCH_KP));
    }

    #[test]
    fn decode_rejects_erased_flash() {
        let buf = [0xFFu8; PARAM_RECORD_SIZE];
        assert!(Params::decode(&buf).is_none());
    }

    #[test]
    fn decode_rejects_corrupt_or_stale_records() {
        let rec = Params::defaults().encode();
        let last = PARAM_RECORD_SIZE - 1;

        // 数据区一个 bit 翻错
        let mut b = rec;
        b[12] ^= 0x01;
        assert!(Params::decode(&b).is_none());

        // CRC 字段本身被改
        let mut b = rec;
        b[last] ^= 0x01;
        assert!(Params::decode(&b).is_none());

        // 版本号变了（固件升级后参数含义可能变）→ 失效回默认
        let mut b = rec;
        b[4] = PARAM_VERSION + 1;
        let crc = crc32(&b[0..PARAM_RECORD_SIZE - 4]);
        b[PARAM_RECORD_SIZE - 4..].copy_from_slice(&crc.to_le_bytes());
        assert!(Params::decode(&b).is_none());

        // 项数不符
        let mut b = rec;
        b[5] = PARAM_COUNT as u8 + 1;
        let crc = crc32(&b[0..PARAM_RECORD_SIZE - 4]);
        b[PARAM_RECORD_SIZE - 4..].copy_from_slice(&crc.to_le_bytes());
        assert!(Params::decode(&b).is_none());

        // CRC 正确但数值越界（比如换了固件、区间收紧）：也必须拒绝
        let mut b = rec;
        let bad = 999.0f32.to_le_bytes();
        let off = 8 + IDX_MAX_ANGLE * 4;
        b[off..off + 4].copy_from_slice(&bad);
        let crc = crc32(&b[0..PARAM_RECORD_SIZE - 4]);
        b[PARAM_RECORD_SIZE - 4..].copy_from_slice(&crc.to_le_bytes());
        assert!(Params::decode(&b).is_none());

        // NaN 也拒绝
        let mut b = rec;
        b[off..off + 4].copy_from_slice(&f32::NAN.to_le_bytes());
        let crc = crc32(&b[0..PARAM_RECORD_SIZE - 4]);
        b[PARAM_RECORD_SIZE - 4..].copy_from_slice(&crc.to_le_bytes());
        assert!(Params::decode(&b).is_none());
    }
}