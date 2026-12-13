//! 仿真注入 GPS 位置：把 NMEA 字节流喂入 pacer_core::gps::Gps，
//! 验证解析、有效性判定与 home 记录逻辑（与固件同路径，无硬件）。

use pacer_core::gps::{Gps, HomePoint};

/// 构造一条带校验和的 GGA 语句（含 \r\n）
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

#[test]
fn sim_inject_valid_fix_sets_home() {
    let mut gps = Gps::new();
    let s = gga_sentence("4807.038", "N", "01131.000", "E", 1);
    gps.feed_bytes(s.as_bytes());
    let f = gps.fix();
    assert!(f.valid);
    assert!((f.lat_deg - 48.11730).abs() < 1e-5);
    assert!((f.lon_deg - 11.516667).abs() < 1e-5);
    assert_eq!(
        gps.home(),
        Some(HomePoint {
            lat_deg: f.lat_deg,
            lon_deg: f.lon_deg
        })
    );
}

#[test]
fn sim_inject_sequence_home_stays_first() {
    let mut gps = Gps::new();
    // 起飞点
    gps.feed_bytes(gga_sentence("4807.038", "N", "01131.000", "E", 1).as_bytes());
    let home = gps.home().unwrap();
    // 飞行途中定位漂移 + 一次无效语句混合喂入
    gps.feed_bytes(gga_sentence("4808.500", "N", "01132.500", "E", 1).as_bytes());
    gps.feed_bytes("$GPGGA,bad sentence*00\r\n".as_bytes());
    gps.feed_bytes(gga_sentence("4809.900", "N", "01134.000", "E", 1).as_bytes());
    // home 仍是起飞点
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
