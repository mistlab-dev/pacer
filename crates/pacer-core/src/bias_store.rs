//! bias_store: IMU 零偏持久化记录（纯逻辑，序列化 + CRC）
//!
//! 固件把本记录写入片上 flash 固定扇区；上电时读回校验后跳过静态标定。
//! 与硬件无关，可宿主机完整单测。
//!
//! #63：v2 起增加磁硬铁偏置（mag_offset）。
//! - v1（旧，36B）：magic(4) + version=1 + reserved(3) + gyro(12) + accel(12) + crc32(4)，
//!   CRC 覆盖前 32 字节；
//! - v2（新，48B）：magic(4) + version=2 + flags(1) + reserved(2) + gyro(12) +
//!   accel(12) + mag_offset(12) + crc32(4)，CRC 覆盖前 44 字节。
//!   flags bit0=1 表示 mag_offset 有效；bit0=0 时磁偏置按 0 处理。
//! 固件扇区里的旧 v1 记录只有 36 字节有效，后面是擦除态 0xFF，
//! v1 分支只看前 36 字节，不受影响。

use crate::imu_types::Vec3;

/// 记录 magic ("PIMU")
pub const BIAS_MAGIC: u32 = 0x5049_4D55;
/// 当前格式版本
pub const BIAS_VERSION: u8 = 2;

/// v2 序列化后总长度：magic(4) + version(1) + flags(1) + reserved(2)
/// + gyro(12) + accel(12) + mag(12) + crc32(4) = 48
pub const BIAS_RECORD_SIZE: usize = 48;
/// v1 记录长度（兼容解码用）
pub const BIAS_RECORD_SIZE_V1: usize = 36;

/// flags bit0 = mag_offset 有效
const BIAS_FLAG_MAG_VALID: u8 = 0x01;

/// IMU 零偏持久化记录
#[derive(Debug, Clone, PartialEq)]
pub struct BiasRecord {
    pub gyro: Vec3,
    pub accel: Vec3,
    /// #63：磁硬铁偏置（LSB，机体坐标系/映射后坐标系）
    pub mag_offset: Vec3,
    /// #63：磁偏置是否有效（已保存过磁校准）
    pub mag_valid: bool,
}

impl BiasRecord {
    /// 保留原签名：只有 gyro/accel，磁偏置默认 0 / 无效
    pub fn new(gyro: Vec3, accel: Vec3) -> Self {
        Self {
            gyro,
            accel,
            mag_offset: Vec3::ZERO,
            mag_valid: false,
        }
    }

    /// #63：带磁偏置构造
    pub fn with_mag(gyro: Vec3, accel: Vec3, mag_offset: Vec3) -> Self {
        Self {
            gyro,
            accel,
            mag_offset,
            mag_valid: true,
        }
    }

    /// 序列化：一律写 v2（48 字节，flags bit0 按 mag_valid 置位）。
    /// 全部小端。CRC 覆盖前 44 字节（CRC 自身除外）。
    pub fn encode(&self) -> [u8; BIAS_RECORD_SIZE] {
        let mut buf = [0u8; BIAS_RECORD_SIZE];
        buf[0..4].copy_from_slice(&BIAS_MAGIC.to_le_bytes());
        buf[4] = BIAS_VERSION;
        buf[5] = if self.mag_valid {
            BIAS_FLAG_MAG_VALID
        } else {
            0
        };
        // buf[6..8] reserved = 0
        let mut off = 8;
        for v in [
            self.gyro.x,
            self.gyro.y,
            self.gyro.z,
            self.accel.x,
            self.accel.y,
            self.accel.z,
            self.mag_offset.x,
            self.mag_offset.y,
            self.mag_offset.z,
        ] {
            buf[off..off + 4].copy_from_slice(&v.to_le_bytes());
            off += 4;
        }
        let crc = crc32(&buf[0..44]);
        buf[44..48].copy_from_slice(&crc.to_le_bytes());
        buf
    }

    /// 反序列化：magic/version/CRC 任一不符返回 None。
    /// 数值需有限才接受（0xFF 擦除态等非法数据在此被拒）。
    /// 长度 ≥ 36 即可尝试（v1 兼容：旧扇区 36 字节有效 + 后续 0xFF）。
    pub fn decode(buf: &[u8]) -> Option<Self> {
        if buf.len() < BIAS_RECORD_SIZE_V1 {
            return None;
        }
        let magic = u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]);
        if magic != BIAS_MAGIC {
            return None;
        }
        match buf[4] {
            1 => Self::decode_v1(buf),
            BIAS_VERSION => Self::decode_v2(buf),
            _ => None,
        }
    }

    /// v1：36 字节，CRC 在 32..36 覆盖前 32 字节；无磁偏置
    fn decode_v1(buf: &[u8]) -> Option<Self> {
        let crc_stored = u32::from_le_bytes([buf[32], buf[33], buf[34], buf[35]]);
        if crc32(&buf[0..32]) != crc_stored {
            return None;
        }
        let vals = Self::read_f32x6(&buf[8..32])?;
        Some(Self {
            gyro: Vec3::new(vals[0], vals[1], vals[2]),
            accel: Vec3::new(vals[3], vals[4], vals[5]),
            mag_offset: Vec3::ZERO,
            mag_valid: false,
        })
    }

    /// v2：48 字节，CRC 在 44..48 覆盖前 44 字节，32..44 为磁偏置
    fn decode_v2(buf: &[u8]) -> Option<Self> {
        if buf.len() < BIAS_RECORD_SIZE {
            return None;
        }
        let crc_stored = u32::from_le_bytes([buf[44], buf[45], buf[46], buf[47]]);
        if crc32(&buf[0..44]) != crc_stored {
            return None;
        }
        let vals = Self::read_f32x6(&buf[8..32])?;
        let mag = Self::read_f32x3(&buf[32..44])?;
        let mag_valid = buf[5] & BIAS_FLAG_MAG_VALID != 0;
        Some(Self {
            gyro: Vec3::new(vals[0], vals[1], vals[2]),
            accel: Vec3::new(vals[3], vals[4], vals[5]),
            // flags bit0=0 时磁偏置按 0 处理
            mag_offset: if mag_valid {
                Vec3::new(mag[0], mag[1], mag[2])
            } else {
                Vec3::ZERO
            },
            mag_valid,
        })
    }

    /// 读 3 个 f32（小端），任一非有限返回 None
    fn read_f32x3(bytes: &[u8]) -> Option<Vec3> {
        let mut v = [0f32; 3];
        for (i, x) in v.iter_mut().enumerate() {
            let raw = f32::from_le_bytes([
                bytes[i * 4],
                bytes[i * 4 + 1],
                bytes[i * 4 + 2],
                bytes[i * 4 + 3],
            ]);
            if !raw.is_finite() {
                return None;
            }
            *x = raw;
        }
        Some(Vec3::new(v[0], v[1], v[2]))
    }

    /// 读 6 个 f32（小端），任一非有限返回 None
    fn read_f32x6(bytes: &[u8]) -> Option<[f32; 6]> {
        let mut vals = [0f32; 6];
        for (i, v) in vals.iter_mut().enumerate() {
            let raw = f32::from_le_bytes([
                bytes[i * 4],
                bytes[i * 4 + 1],
                bytes[i * 4 + 2],
                bytes[i * 4 + 3],
            ]);
            if !raw.is_finite() {
                return None;
            }
            *v = raw;
        }
        Some(vals)
    }
}

/// CRC-32（IEEE 802.3，多项式 0xEDB88320，逐位实现，无查表）
/// params / reset-reason 记录的 CRC 也复用本实现，保证各种持久化
/// 记录的校验口径一致。
pub fn crc32(data: &[u8]) -> u32 {
    let mut crc: u32 = 0xFFFF_FFFF;
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::imu_types::Vec3;

    #[test]
    fn roundtrip() {
        let rec = BiasRecord::new(
            Vec3::new(0.012, -0.034, 0.5),
            Vec3::new(0.11, -0.22, 0.05),
        );
        let buf = rec.encode();
        assert_eq!(buf.len(), BIAS_RECORD_SIZE);
        let back = BiasRecord::decode(&buf).unwrap();
        assert_eq!(back, rec);
        // 无磁偏置记录：mag_valid=false，mag_offset=0
        assert!(!back.mag_valid);
        assert_eq!(back.mag_offset, Vec3::ZERO);
    }

    /// #63：v2 往返（含磁偏置）
    #[test]
    fn roundtrip_v2_with_mag() {
        let rec = BiasRecord::with_mag(
            Vec3::new(0.012, -0.034, 0.5),
            Vec3::new(0.11, -0.22, 0.05),
            Vec3::new(-12.0, 34.0, -56.5),
        );
        let buf = rec.encode();
        assert_eq!(buf.len(), BIAS_RECORD_SIZE);
        let back = BiasRecord::decode(&buf).unwrap();
        assert_eq!(back, rec);
        assert!(back.mag_valid);
        // flags bit0 已置位
        assert_eq!(buf[5] & 0x01, 1);
        // version=2
        assert_eq!(buf[4], 2);
    }

    #[test]
    fn decode_rejects_erased_flash() {
        let buf = [0xFFu8; BIAS_RECORD_SIZE];
        assert!(BiasRecord::decode(&buf).is_none());
    }

    #[test]
    fn decode_rejects_corrupt_byte() {
        let rec = BiasRecord::new(Vec3::ZERO, Vec3::ZERO);
        let mut buf = rec.encode();
        buf[12] ^= 0x01; // 破坏 gyro.y 一个字节
        assert!(BiasRecord::decode(&buf).is_none());
        // CRC 字段本身被破坏也应拒绝
        let mut buf2 = rec.encode();
        buf2[44] ^= 0x01;
        assert!(BiasRecord::decode(&buf2).is_none());
    }

    #[test]
    fn decode_rejects_nonfinite() {
        let rec = BiasRecord::with_mag(Vec3::ZERO, Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0));
        let mut buf = rec.encode();
        buf[8..12].copy_from_slice(&f32::NAN.to_le_bytes());
        let crc = crc32(&buf[0..44]);
        buf[44..48].copy_from_slice(&crc.to_le_bytes());
        assert!(BiasRecord::decode(&buf).is_none());
        // 磁偏置 NaN 同样拒绝
        let mut buf2 = rec.encode();
        buf2[32..36].copy_from_slice(&f32::NAN.to_le_bytes());
        let crc2 = crc32(&buf2[0..44]);
        buf2[44..48].copy_from_slice(&crc2.to_le_bytes());
        assert!(BiasRecord::decode(&buf2).is_none());
    }

    /// #63：version 升级后未知版本（如 3）拒绝
    #[test]
    fn decode_rejects_wrong_version() {
        let rec = BiasRecord::new(Vec3::ZERO, Vec3::ZERO);
        let mut buf = rec.encode();
        buf[4] = 3;
        let crc = crc32(&buf[0..44]);
        buf[44..48].copy_from_slice(&crc.to_le_bytes());
        assert!(BiasRecord::decode(&buf).is_none());
    }

    /// #63：手工构造 v1 记录（36 字节 + 后续 0xFF）能解码，
    /// gyro/accel 原样保留，磁偏置 0/无效
    #[test]
    fn decode_v1_compatible() {
        let mut buf = [0u8; BIAS_RECORD_SIZE + 8];
        buf[0..4].copy_from_slice(&BIAS_MAGIC.to_le_bytes());
        buf[4] = 1;
        let mut off = 8;
        for v in [0.1f32, -0.2, 0.3, 1.1, -2.2, 9.80665] {
            buf[off..off + 4].copy_from_slice(&v.to_le_bytes());
            off += 4;
        }
        let crc = crc32(&buf[0..32]);
        buf[32..36].copy_from_slice(&crc.to_le_bytes());
        // v1 记录在扇区里只有 36 字节有效，后面是擦除态 0xFF
        for b in buf[36..].iter_mut() {
            *b = 0xFF;
        }
        let rec = BiasRecord::decode(&buf).unwrap();
        assert_eq!(rec.gyro, Vec3::new(0.1, -0.2, 0.3));
        assert_eq!(rec.accel, Vec3::new(1.1, -2.2, 9.80665));
        assert!(!rec.mag_valid);
        assert_eq!(rec.mag_offset, Vec3::ZERO);
    }

    /// #63：v2 记录 flags bit0=0 时磁偏置按 0 处理（但 CRC 有效）
    #[test]
    fn decode_v2_flags_without_mag() {
        let rec = BiasRecord::new(Vec3::ZERO, Vec3::ZERO);
        let mut buf = rec.encode();
        // 手工把 flags 清 0 但在 32..44 写入非零磁偏置
        buf[5] = 0;
        buf[32..36].copy_from_slice(&99.0f32.to_le_bytes());
        let crc = crc32(&buf[0..44]);
        buf[44..48].copy_from_slice(&crc.to_le_bytes());
        let back = BiasRecord::decode(&buf).unwrap();
        assert!(!back.mag_valid);
        assert_eq!(back.mag_offset, Vec3::ZERO);
    }

    /// #63：长度不足拒绝
    #[test]
    fn decode_rejects_short_buffer() {
        assert!(BiasRecord::decode(&[0u8; 4]).is_none());
        let mut buf = [0u8; 40];
        buf[0..4].copy_from_slice(&BIAS_MAGIC.to_le_bytes());
        buf[4] = BIAS_VERSION;
        // v2 但长度 < 48
        assert!(BiasRecord::decode(&buf).is_none());
    }

    /// #63：magic 错误拒绝
    #[test]
    fn decode_rejects_bad_magic() {
        let rec = BiasRecord::new(Vec3::ZERO, Vec3::ZERO);
        let mut buf = rec.encode();
        buf[0] ^= 0x01;
        assert!(BiasRecord::decode(&buf).is_none());
    }

    #[test]
    fn crc32_known_vector() {
        // CRC-32/IEEE 标准测试向量："123456789" → 0xCBF43926
        let crc = crc32(b"123456789");
        assert_eq!(crc, 0xCBF4_3926);
    }
}
