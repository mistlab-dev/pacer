//! bias_store: IMU 零偏持久化记录（纯逻辑，序列化 + CRC）
//!
//! 固件把本记录写入片上 flash 固定扇区；上电时读回校验后跳过静态标定。
//! 与硬件无关，可宿主机完整单测。

use crate::imu_types::Vec3;

/// 记录 magic ("PIMU")
pub const BIAS_MAGIC: u32 = 0x5049_4D55;
/// 格式版本
pub const BIAS_VERSION: u8 = 1;

/// 序列化后总长度：magic(4) + version(1) + reserved(3) + gyro(12) + accel(12) + crc32(4) = 36
pub const BIAS_RECORD_SIZE: usize = 36;

/// IMU 零偏持久化记录
#[derive(Debug, Clone, PartialEq)]
pub struct BiasRecord {
    pub gyro: Vec3,
    pub accel: Vec3,
}

impl BiasRecord {
    pub fn new(gyro: Vec3, accel: Vec3) -> Self {
        Self { gyro, accel }
    }

    /// 序列化：magic(4) + version(1) + reserved(3) + gyro(12) + accel(12) + crc32(4)
    /// 全部小端。CRC 覆盖前 32 字节（CRC 自身除外）。
    pub fn encode(&self) -> [u8; BIAS_RECORD_SIZE] {
        let mut buf = [0u8; BIAS_RECORD_SIZE];
        buf[0..4].copy_from_slice(&BIAS_MAGIC.to_le_bytes());
        buf[4] = BIAS_VERSION;
        // buf[5..8] reserved = 0
        let mut off = 8;
        for v in [
            self.gyro.x,
            self.gyro.y,
            self.gyro.z,
            self.accel.x,
            self.accel.y,
            self.accel.z,
        ] {
            buf[off..off + 4].copy_from_slice(&v.to_le_bytes());
            off += 4;
        }
        let crc = crc32(&buf[0..32]);
        buf[32..36].copy_from_slice(&crc.to_le_bytes());
        buf
    }

    /// 反序列化：magic/version/CRC 任一不符返回 None。
    /// 数值需有限才接受（0xFF 擦除态等非法数据在此被拒）。
    pub fn decode(buf: &[u8; BIAS_RECORD_SIZE]) -> Option<Self> {
        let magic = u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]);
        if magic != BIAS_MAGIC {
            return None;
        }
        if buf[4] != BIAS_VERSION {
            return None;
        }
        let crc_stored = u32::from_le_bytes([buf[32], buf[33], buf[34], buf[35]]);
        if crc32(&buf[0..32]) != crc_stored {
            return None;
        }
        let mut vals = [0f32; 6];
        let mut off = 8;
        for v in vals.iter_mut() {
            let raw = f32::from_le_bytes([
                buf[off],
                buf[off + 1],
                buf[off + 2],
                buf[off + 3],
            ]);
            if !raw.is_finite() {
                return None;
            }
            *v = raw;
            off += 4;
        }
        Some(Self {
            gyro: Vec3::new(vals[0], vals[1], vals[2]),
            accel: Vec3::new(vals[3], vals[4], vals[5]),
        })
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
        let back = BiasRecord::decode(&buf).unwrap();
        assert_eq!(back, rec);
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
        buf2[32] ^= 0x01;
        assert!(BiasRecord::decode(&buf2).is_none());
    }

    #[test]
    fn decode_rejects_nonfinite() {
        let mut buf = [0u8; BIAS_RECORD_SIZE];
        buf[0..4].copy_from_slice(&BIAS_MAGIC.to_le_bytes());
        buf[4] = BIAS_VERSION;
        let nan = f32::NAN.to_le_bytes();
        buf[8..12].copy_from_slice(&nan);
        let crc = crc32(&buf[0..32]);
        buf[32..36].copy_from_slice(&crc.to_le_bytes());
        assert!(BiasRecord::decode(&buf).is_none());
    }

    #[test]
    fn decode_rejects_wrong_version() {
        let rec = BiasRecord::new(Vec3::ZERO, Vec3::ZERO);
        let mut buf = rec.encode();
        buf[4] = 2;
        let crc = crc32(&buf[0..32]);
        buf[32..36].copy_from_slice(&crc.to_le_bytes());
        assert!(BiasRecord::decode(&buf).is_none());
    }

    #[test]
    fn crc32_known_vector() {
        // CRC-32/IEEE 标准测试向量："123456789" → 0xCBF43926
        let crc = crc32(b"123456789");
        assert_eq!(crc, 0xCBF4_3926);
    }
}
