//! 仿真注入 GPS 位置：把 NMEA 字节流喂入 pacer_core::gps::Gps，
//! 验证解析、有效性判定与 home 记录逻辑（与固件同路径，无硬件）。
//! #79：GGA 补质量字段（卫星数/HDOP）、RMC 补速度/航向；home 只在
//! 解锁沿按质量规则显式记录（record_home_now），解析器不自动记。

use pacer_core::gps::{Gps, HomePoint};

/// 构造一条带校验和的 GGA 语句（含 \r\n；sats=8、hdop=0.9 合格）
fn gga_sentence(lat: &str, ns: &str, lon: &str, ew: &str, quality: u8) -> String {
    let body = format!(
        "GPGGA,123519,{},{},{},{},{},8,0.9,545.4,M,47.0,M,,",
        lat, ns, lon, ew, quality
    );
    let mut x: u8 = 0;
    for b in body.bytes() {
        x ^= b;
    }
    format!("${}*{:02X}\r\n", body, x)
}

/// #79：带质量字段的 GGA（自定义卫星数与 HDOP）
fn gga_sentence_q(lat: &str, ns: &str, lon: &str, ew: &str, quality: u8, sats: u8, hdop: &str) -> String {
    let body = format!(
        "GPGGA,123519,{},{},{},{},{},{},{},545.4,M,47.0,M,,",
        lat, ns, lon, ew, quality, sats, hdop
    );
    let mut x: u8 = 0;
    for b in body.bytes() {
        x ^= b;
    }
    format!("${}*{:02X}\r\n", body, x)
}

/// #79：RMC 语句（速度 022.4 节、航向 084.4 度）
fn rmc_sentence(lat: &str, ns: &str, lon: &str, ew: &str, status: char) -> String {
    let body = format!(
        "GPRMC,123519,{}, {},{},{},{},022.4,084.4,230394,003.1,W",
        status, lat, ns, lon, ew
    );
    let mut x: u8 = 0;
    for b in body.bytes() {
        x ^= b;
    }
    format!("${}*{:02X}\r\n", body, x)
}

#[test]
fn sim_inject_valid_fix_sets_home_on_arm() {
    let mut gps = Gps::new();
    let s = gga_sentence("4807.038", "N", "01131.000", "E", 1);
    gps.feed_bytes(s.as_bytes());
    // 先拷出坐标再调 record_home_now()（fix() 借用与 &mut 方法冲突 E0502）
    let (lat, lon) = (gps.fix().lat_deg, gps.fix().lon_deg);
    assert!(gps.fix().valid);
    assert!((lat - 48.11730).abs() < 1e-5);
    assert!((lon - 11.516667).abs() < 1e-5);
    // #79：解析器不自动记 home——解锁沿显式记录
    assert!(gps.home().is_none(), "解析器不得自动记 home");
    assert!(gps.record_home_now(), "质量合格（sats=8, hdop=0.9）应记录");
    assert_eq!(
        gps.home(),
        Some(HomePoint {
            lat_deg: lat,
            lon_deg: lon
        })
    );
}

#[test]
fn sim_inject_sequence_home_stays_first() {
    let mut gps = Gps::new();
    // 解锁沿（起飞点）
    gps.feed_bytes(gga_sentence("4807.038", "N", "01131.000", "E", 1).as_bytes());
    assert!(gps.record_home_now());
    let home = gps.home().unwrap();
    // 飞行途中定位漂移 + 一次无效语句混合喂入
    gps.feed_bytes(gga_sentence("4808.500", "N", "01132.500", "E", 1).as_bytes());
    gps.feed_bytes("$GPGGA,bad sentence*00\r\n".as_bytes());
    gps.feed_bytes(gga_sentence("4809.900", "N", "01134.000", "E", 1).as_bytes());
    // home 仍是解锁点（解析不覆盖；record_home_now 只在解锁沿调用）
    assert_eq!(gps.home(), Some(home));
    // 最新 fix 是最后一条有效语句
    assert!(gps.fix().valid);
    assert!((gps.fix().lat_deg - 48.165).abs() < 1e-3);
}

#[test]
fn sim_inject_invalid_only_never_sets_home() {
    let mut gps = Gps::new();
    // quality=0（无定位）与坏校验混合
    gps.feed_bytes(gga_sentence("4807.038", "N", "01131.000", "E", 0).as_bytes());
    gps.feed_bytes("$GPRMC,123519,V,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*XX\r\n".as_bytes());
    assert!(!gps.fix().valid);
    assert!(gps.home().is_none());
    assert!(gps.checksum_errors() >= 1);
}

/* ---- #79：质量字段解析与拒绝逻辑 ---- */

#[test]
fn sim_inject_low_sats_rejected_at_arm() {
    let mut gps = Gps::new();
    // sats=5 < 6：定位有效但质量不合格
    gps.feed_bytes(gga_sentence_q("4807.038", "N", "01131.000", "E", 1, 5, "0.9").as_bytes());
    assert!(gps.fix().valid);
    assert_eq!(gps.fix().sats, 5);
    assert!(!gps.fix_quality_ok());
    assert!(!gps.record_home_now());
    assert!(gps.home().is_none());
}

#[test]
fn sim_inject_high_hdop_rejected_at_arm() {
    let mut gps = Gps::new();
    // hdop=2.5 > 2.0：定位有效但质量不合格
    gps.feed_bytes(gga_sentence_q("4807.038", "N", "01131.000", "E", 1, 10, "2.5").as_bytes());
    assert!(gps.fix().valid);
    assert_eq!(gps.fix().hdop, Some(2.5));
    assert!(!gps.fix_quality_ok());
    assert!(!gps.record_home_now());
    assert!(gps.home().is_none());
}

#[test]
fn sim_inject_boundary_sats6_hdop2_ok() {
    let mut gps = Gps::new();
    // 边界：sats=6（等于阈值）且 hdop=2.0（等于阈值）→ 合格
    gps.feed_bytes(gga_sentence_q("4807.038", "N", "01131.000", "E", 1, 6, "2.0").as_bytes());
    assert!(gps.fix().valid);
    assert_eq!(gps.fix().sats, 6);
    assert_eq!(gps.fix().hdop, Some(2.0));
    assert!(gps.fix_quality_ok(), "sats=6 与 hdop=2.0 都在合格边界内");
    assert!(gps.record_home_now());
    assert!(gps.home().is_some());
}

#[test]
fn sim_inject_missing_quality_fields_rejected() {
    let mut gps = Gps::new();
    // 短句（只有 quality，无 sats/hdop）：字段缺失 → 质量不合格
    let body = "GPGGA,123519,4807.038,N,01131.000,E,1";
    let mut x: u8 = 0;
    for b in body.bytes() {
        x ^= b;
    }
    let s = format!("${}*{:02X}\r\n", body, x);
    gps.feed_bytes(s.as_bytes());
    assert!(gps.fix().valid, "定位坐标仍有效");
    assert_eq!(gps.fix().sats, 0);
    assert_eq!(gps.fix().hdop, None);
    assert!(!gps.fix_quality_ok(), "字段缺失视为质量不合格");
    assert!(!gps.record_home_now());
    assert!(gps.home().is_none());
}

#[test]
fn sim_inject_rmc_speed_course_units() {
    let mut gps = Gps::new();
    gps.feed_bytes(rmc_sentence("4807.038", "N", "01131.000", "E", 'A').as_bytes());
    let f = gps.fix();
    assert!(f.valid);
    // 速度：22.4 节 × 0.514444 = 11.5235 m/s
    let speed = f.speed_mps.expect("RMC 速度应被解析");
    assert!((speed - 22.4f32 * 0.514_444).abs() < 1e-4);
    assert!(speed > 11.0 && speed < 12.0, "单位换算：节→m/s");
    // 航向：84.4 度（真北参考）
    let course = f.course_deg.expect("RMC 航向应被解析");
    assert!((course - 84.4).abs() < 1e-4);
    // RMC 无 sats/hdop：质量不合格（GGA 才带质量字段）
    assert!(!gps.fix_quality_ok());
}

#[test]
fn sim_inject_rmc_warning_status_invalid() {
    let mut gps = Gps::new();
    gps.feed_bytes(rmc_sentence("4807.038", "N", "01131.000", "E", 'V').as_bytes());
    assert!(!gps.fix().valid);
    assert!(gps.home().is_none());
}

/* ---- #79 复验：GGA/RMC 交替输入字段保留 + 二次解锁清旧 home ---- */

#[test]
fn sim_inject_alternating_gga_rmc_keeps_all_fields() {
    // 标准 NMEA 流每周期连发 $GNGGA + $GNRMC：交替输入后 sats/hdop
    // 与 speed/course 必须同时保留，质量判定不得误拒。
    let mut gps = Gps::new();
    for _ in 0..3 {
        gps.feed_bytes(gga_sentence("4807.038", "N", "01131.000", "E", 1).as_bytes());
        gps.feed_bytes(rmc_sentence("4807.038", "N", "01131.000", "E", 'A').as_bytes());
    }
    // 先拷出字段再调 record_home_now()（fix() 借用与 &mut 方法冲突 E0502）
    let (sats, hdop, has_speed, has_course) = (
        gps.fix().sats,
        gps.fix().hdop,
        gps.fix().speed_mps.is_some(),
        gps.fix().course_deg.is_some(),
    );
    assert!(gps.fix().valid);
    assert_eq!(sats, 8, "GGA 卫星数必须在 RMC 之后保留");
    assert_eq!(hdop, Some(0.9), "GGA HDOP 必须在 RMC 之后保留");
    assert!(has_speed, "RMC 速度必须在 GGA 之后保留");
    assert!(has_course, "RMC 航向必须在 GGA 之后保留");
    assert!(gps.fix_quality_ok(), "交替流下质量判定不得误拒");
    assert!(gps.record_home_now());
    assert!(gps.home().is_some());
}

#[test]
fn sim_inject_second_arm_degraded_clears_old_home() {
    // 首飞合格解锁记 A → 降级（sats=5）二次解锁 → home 变 None
    let mut gps = Gps::new();
    gps.feed_bytes(gga_sentence("4807.038", "N", "01131.000", "E", 1).as_bytes());
    assert!(gps.record_home_now());
    assert!(gps.home().is_some(), "首飞解锁应记录 home=A");
    gps.feed_bytes(
        gga_sentence_q("4808.500", "N", "01133.000", "E", 1, 5, "0.9").as_bytes(),
    );
    assert!(gps.fix().valid, "降级只是质量不合格，定位仍有效");
    assert!(!gps.record_home_now());
    assert!(gps.home().is_none(), "二次解锁不合格必须清空旧 home");
}
