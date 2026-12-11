//! MAVLink 遥测编码开放数据验证 — 生成端
//!
//! 读 PX4 真机日志导出的 attitude.csv（vehicle_attitude 四元数真值），
//! 转成 TelemetryData 序列，按固件同一条编码路径
//! （pacer-core mavlink.rs 映射 + mavlink crate MAVLinkV2MessageRaw）
//! 产出 MAVLink v2 字节流文件 + CSV 对照表，供 pymavlink 独立校验。
//!
//! 用法: mavgen <attitude.csv> <out.bin> <out.csv> [telem_hz]

use mavlink::dialects::common::{
    ATTITUDE_DATA, HEARTBEAT_DATA, MavAutopilot, MavModeFlag, MavState, MavSysStatusSensor,
    MavType, SYS_STATUS_DATA,
};
use mavlink::{MavHeader, MAVLinkV2MessageRaw};
use pacer_core::mavlink::{
    AttitudeFields, HeartbeatFields, MavAutopilotState, SysStatusFields, PACER_COMPONENT_ID,
    PACER_SYSTEM_ID,
};
use pacer_core::telemetry::TelemetryData;
use std::env;
use std::fs::File;
use std::io::{BufRead, BufReader, BufWriter, Write};

fn quat_to_rpy(qw: f64, qx: f64, qy: f64, qz: f64) -> (f64, f64, f64) {
    let roll = (2.0 * (qw * qx + qy * qz)).atan2(1.0 - 2.0 * (qx * qx + qy * qy));
    let sinp = (2.0 * (qw * qy - qz * qx)).clamp(-1.0, 1.0);
    let pitch = sinp.asin();
    let yaw = (2.0 * (qw * qz + qx * qy)).atan2(1.0 - 2.0 * (qy * qy + qz * qz));
    (roll, pitch, yaw)
}

fn header(seq: u8) -> MavHeader {
    MavHeader {
        system_id: PACER_SYSTEM_ID as u32,
        component_id: PACER_COMPONENT_ID,
        sequence: seq,
    }
}

fn main() {
    let args: Vec<String> = env::args().skip(1).collect();
    if args.len() < 3 {
        eprintln!("用法: mavgen <attitude.csv> <out.bin> <out.csv> [telem_hz]");
        std::process::exit(1);
    }
    let att_path = &args[0];
    let out_bin = &args[1];
    let out_csv = &args[2];
    let telem_hz: u32 = args.get(3).and_then(|s| s.parse().ok()).unwrap_or(10);

    let f = File::open(att_path).expect("打不开 attitude.csv");
    let mut seq: u8 = 0;
    let mut bin = BufWriter::new(File::create(out_bin).expect("建不了 out.bin"));
    let mut csv = BufWriter::new(File::create(out_csv).expect("建不了 out.csv"));
    writeln!(csv, "seq,t_us,roll_deg,pitch_deg,yaw_deg,voltage,throttle").unwrap();

    // 模拟真机工况：3S 锂电电压缓降、油门 0→0.55±0.1、按回放基准 1.8s 起飞 / 79.1s 落地
    let mut last_hb_t = -1e18f64;
    let mut last_att_t = -1e18f64;
    let mut t0: Option<f64> = None;
    let mut frame = MAVLinkV2MessageRaw::new();
    let mut n_hb = 0u32;
    let mut n_att = 0u32;
    let mut n_ss = 0u32;

    for line in BufReader::new(f).lines() {
        let line = line.unwrap();
        let c: Vec<&str> = line.split(',').collect();
        if c.len() < 5 || c[0] == "t_us" {
            continue;
        }
        let t_us: f64 = c[0].parse().unwrap();
        let qw: f64 = c[1].parse().unwrap();
        let qx: f64 = c[2].parse().unwrap();
        let qy: f64 = c[3].parse().unwrap();
        let qz: f64 = c[4].parse().unwrap();
        let t0 = match t0 {
            Some(v) => v,
            None => {
                t0 = Some(t_us);
                t_us
            }
        };
        let t_s = (t_us - t0) / 1e6;

        let (roll, pitch, yaw) = quat_to_rpy(qw, qx, qy, qz);
        let roll = roll.to_degrees();
        let pitch = pitch.to_degrees();
        let yaw = yaw.to_degrees();

        let armed = t_s >= 1.0;
        let flying = t_s >= 1.8 && t_s < 79.1;
        let voltage = 12.6 - 0.05 * t_s; // 3S 缓降
        let throttle = if flying { 0.55 + 0.1 * (t_s / 10.0).sin().abs() } else { 0.0 };

        let tel = TelemetryData {
            roll_deg: roll as f32,
            pitch_deg: pitch as f32,
            yaw_deg: yaw as f32,
            throttle: throttle as f32,
            voltage: voltage as f32,
            armed,
            flying,
            emergency: false,
            imu_ok: !env::args().any(|a| a == "--imu-bad"),
        };

        // 与固件相同调度：HEARTBEAT 1Hz、ATTITUDE+SYS_STATUS @telem_hz
        let hb_due = t_s - last_hb_t >= 1.0;
        let att_due = t_s - last_att_t >= 1.0 / telem_hz as f64;
        if hb_due {
            last_hb_t = t_s;
            n_hb += 1;
            let h = HeartbeatFields::from_state(
                armed,
                flying,
                false,
                if armed { MavAutopilotState::Active } else { MavAutopilotState::Standby },
            );
            let data = HEARTBEAT_DATA {
                custom_mode: h.custom_mode,
                mavtype: MavType::MAV_TYPE_QUADROTOR,
                autopilot: MavAutopilot::MAV_AUTOPILOT_GENERIC,
                base_mode: MavModeFlag::from_bits_truncate(h.base_mode),
                system_status: match h.system_status {
                    pacer_core::mavlink::MAV_STATE_STANDBY => MavState::MAV_STATE_STANDBY,
                    pacer_core::mavlink::MAV_STATE_ACTIVE => MavState::MAV_STATE_ACTIVE,
                    pacer_core::mavlink::MAV_STATE_CRITICAL => MavState::MAV_STATE_CRITICAL,
                    _ => MavState::MAV_STATE_EMERGENCY,
                },
                mavlink_version: 3,
            };
            let hdr = header(seq);
            frame.serialize_message_data(hdr, &data);
            bin.write_all(frame.raw_bytes()).unwrap();
            seq = seq.wrapping_add(1);
        }
        if att_due {
            last_att_t = t_s;
            n_att += 1;
            let a = AttitudeFields::from_telemetry(&tel);
            let data = ATTITUDE_DATA {
                time_boot_ms: (t_s * 1000.0) as u32,
                roll: a.roll_rad,
                pitch: a.pitch_rad,
                yaw: a.yaw_rad,
                rollspeed: a.rollspeed,
                pitchspeed: a.pitchspeed,
                yawspeed: a.yawspeed,
            };
            let hdr = header(seq);
            frame.serialize_message_data(hdr, &data);
            bin.write_all(frame.raw_bytes()).unwrap();
            seq = seq.wrapping_add(1);

            n_ss += 1;
            let s = SysStatusFields::from_telemetry(&tel);
            let data = SYS_STATUS_DATA {
                onboard_control_sensors_present: MavSysStatusSensor::from_bits_truncate(
                    s.onboard_control_sensors_present,
                ),
                onboard_control_sensors_enabled: MavSysStatusSensor::from_bits_truncate(
                    s.onboard_control_sensors_enabled,
                ),
                onboard_control_sensors_health: MavSysStatusSensor::from_bits_truncate(
                    s.onboard_control_sensors_health,
                ),
                load: 0,
                voltage_battery: s.voltage_battery,
                current_battery: s.current_battery,
                battery_remaining: s.battery_remaining,
                drop_rate_comm: 0,
                errors_comm: 0,
                errors_count1: 0,
                errors_count2: 0,
                errors_count3: 0,
                errors_count4: 0,
            };
            let hdr = header(seq);
            frame.serialize_message_data(hdr, &data);
            bin.write_all(frame.raw_bytes()).unwrap();
            seq = seq.wrapping_add(1);

            writeln!(
                csv,
                "{},{},{:.6},{:.6},{:.6},{:.4},{:.4}",
                seq.wrapping_sub(1),
                t_us,
                roll,
                pitch,
                yaw,
                voltage,
                throttle
            )
            .unwrap();
        }
    }
    bin.flush().unwrap();
    csv.flush().unwrap();
    println!(
        "HB: {} ATT: {} SS: {}, 末 seq: {}, 已写 {} + {}",
        n_hb, n_att, n_ss, seq, out_bin, out_csv
    );
}
