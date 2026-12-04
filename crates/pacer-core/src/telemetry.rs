//! 遥测编解码 — 逐行移植自 C 版 `src/telemetry/telemetry.c`
//!
//! 纯逻辑、无硬件依赖。编码在飞控发送，解码可在地面站/上位机使用。
//!
//! 20 字节帧:
//!   [0]=0xAA [1]=0xA5 [2]=状态位 [3..15] roll/pitch/yaw f32 LE
//!   [15..17] 电压 (10mV 单位, LE u16) [17] 油门 0~255 [18] 保留 [19] CRC(XOR 前 19 字节)

#![allow(dead_code)]

pub const TELEM_FRAME_HDR0: u8 = 0xAA;
pub const TELEM_FRAME_HDR1: u8 = 0xA5;
pub const TELEM_FRAME_SIZE: usize = 20;

pub const TELEM_STATE_ARMED: u8 = 1 << 0;
pub const TELEM_STATE_FLYING: u8 = 1 << 1;
pub const TELEM_STATE_EMERGENCY: u8 = 1 << 2;
pub const TELEM_STATE_IMU_OK: u8 = 1 << 3;
pub const TELEM_STATE_BAT_CRITICAL: u8 = 1 << 4;

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct TelemetryData {
    pub roll_deg: f32,
    pub pitch_deg: f32,
    pub yaw_deg: f32,
    pub throttle: f32,
    pub voltage: f32,
    pub armed: bool,
    pub flying: bool,
    pub emergency: bool,
    pub imu_ok: bool,
}

/// 对应 C `telemetry_crc` — 前 19 字节 XOR
pub fn telemetry_crc(frame: &[u8]) -> u8 {
    let mut crc = 0u8;
    for &b in &frame[..TELEM_FRAME_SIZE - 1] {
        crc ^= b;
    }
    crc
}

/// 对应 C `telemetry_encode`
pub fn telemetry_encode(out: &mut [u8; TELEM_FRAME_SIZE], data: &TelemetryData) {
    out[0] = TELEM_FRAME_HDR0;
    out[1] = TELEM_FRAME_HDR1;

    /* 状态位 */
    let mut st = 0u8;
    if data.armed {
        st |= TELEM_STATE_ARMED;
    }
    if data.flying {
        st |= TELEM_STATE_FLYING;
    }
    if data.emergency {
        st |= TELEM_STATE_EMERGENCY;
    }
    if data.imu_ok {
        st |= TELEM_STATE_IMU_OK;
    }
    if data.voltage < 3.3 {
        st |= TELEM_STATE_BAT_CRITICAL;
    }
    out[2] = st;

    /* 姿态 (度) */
    out[3..7].copy_from_slice(&data.roll_deg.to_le_bytes());
    out[7..11].copy_from_slice(&data.pitch_deg.to_le_bytes());
    out[11..15].copy_from_slice(&data.yaw_deg.to_le_bytes());

    /* 电压 10mV 单位, 钳位 0~655.35V */
    let mv_f = (data.voltage * 100.0).clamp(0.0, 65535.0);
    let mv = mv_f as u16;
    out[15] = (mv & 0xFF) as u8;
    out[16] = (mv >> 8) as u8;

    /* 油门 0~255 */
    let thr = data.throttle.clamp(0.0, 1.0);
    out[17] = (thr * 255.0) as u8;

    out[18] = 0x00; /* 保留 */

    out[19] = telemetry_crc(out);
}

/// 对应 C `telemetry_decode` — None 表示帧头/校验错误
pub fn telemetry_decode(frame: &[u8; TELEM_FRAME_SIZE]) -> Option<TelemetryData> {
    if frame[0] != TELEM_FRAME_HDR0 || frame[1] != TELEM_FRAME_HDR1 {
        return None;
    }
    if frame[TELEM_FRAME_SIZE - 1] != telemetry_crc(frame) {
        return None;
    }

    let f32le = |b: &[u8]| f32::from_le_bytes([b[0], b[1], b[2], b[3]]);
    let st = frame[2];
    let mv = u16::from_le_bytes([frame[15], frame[16]]);

    Some(TelemetryData {
        roll_deg: f32le(&frame[3..]),
        pitch_deg: f32le(&frame[7..]),
        yaw_deg: f32le(&frame[11..]),
        voltage: mv as f32 / 100.0,
        throttle: frame[17] as f32 / 255.0,
        armed: (st & TELEM_STATE_ARMED) != 0,
        flying: (st & TELEM_STATE_FLYING) != 0,
        emergency: (st & TELEM_STATE_EMERGENCY) != 0,
        imu_ok: (st & TELEM_STATE_IMU_OK) != 0,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn encode_decode_roundtrip() {
        let data = TelemetryData {
            roll_deg: 12.5,
            pitch_deg: -3.25,
            yaw_deg: 179.0,
            throttle: 0.6,
            voltage: 11.1,
            armed: true,
            flying: true,
            emergency: false,
            imu_ok: true,
        };
        let mut buf = [0u8; TELEM_FRAME_SIZE];
        telemetry_encode(&mut buf, &data);
        let dec = telemetry_decode(&buf).unwrap();
        assert!((dec.roll_deg - 12.5).abs() < 1e-4);
        assert!((dec.pitch_deg - (-3.25)).abs() < 1e-4);
        assert!((dec.yaw_deg - 179.0).abs() < 1e-4);
        assert!((dec.voltage - 11.1).abs() < 0.01);
        assert!((dec.throttle - 0.6).abs() < 0.01);
        assert!(dec.armed && dec.flying && !dec.emergency && dec.imu_ok);
    }

    #[test]
    fn bad_crc_rejected() {
        let data = TelemetryData {
            voltage: 12.0,
            ..Default::default()
        };
        let mut buf = [0u8; TELEM_FRAME_SIZE];
        telemetry_encode(&mut buf, &data);
        buf[19] ^= 0xFF;
        assert!(telemetry_decode(&buf).is_none());
    }

    #[test]
    fn bat_critical_flag() {
        let data = TelemetryData {
            voltage: 3.0,
            ..Default::default()
        };
        let mut buf = [0u8; TELEM_FRAME_SIZE];
        telemetry_encode(&mut buf, &data);
        assert_eq!(buf[2] & TELEM_STATE_BAT_CRITICAL, TELEM_STATE_BAT_CRITICAL);
    }
}
