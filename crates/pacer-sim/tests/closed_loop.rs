//! 闭环集成测试：每个场景都用真实的 `ControlLoop` + 刚体模型跑一遍
//!
//! 这些用例覆盖的是"整套控制链"而不是单个函数——固件里跑的就是同一条链。

use pacer_sim::scenario::{
    alt_hold, balance, battery_low, nominal, no_imu, signal_lost, tilt_shutdown, tof_dropout,
};

#[test]
fn nominal_takeoff_and_land() {
    let r = nominal();
    assert!(r.ok, "{}", r.detail);
    // 高度确实起来了
    let peak = r.frames.iter().map(|f| f.altitude).fold(0.0f32, f32::max);
    assert!(peak > 0.5, "峰值高度 {peak}");
}

#[test]
fn attitude_returns_to_level_after_disturbance() {
    let r = balance();
    assert!(r.ok, "{}", r.detail);
    let last = r.frames.last().expect("有采样");
    // 判刚体真实姿态，不判滤波器估计
    assert!(last.plant_roll.abs() < 3.0, "末态滚转 {}", last.plant_roll);
}

#[test]
fn tilt_beyond_limit_shuts_motors_down() {
    let r = tilt_shutdown();
    assert!(r.ok, "{}", r.detail);
    let last: &pacer_sim::scenario::Frame = r.frames.last().unwrap();
    assert_eq!(last.thrust, 0.0, "急停后不应有推力");
}

#[test]
fn low_battery_lands_automatically() {
    let r = battery_low();
    assert!(r.ok, "{}", r.detail);
}

#[test]
fn remote_loss_triggers_landing_current_behavior() {
    let r = signal_lost();
    assert!(r.ok, "{}", r.detail);
}

#[test]
fn missing_imu_never_arms() {
    let r = no_imu();
    assert!(r.ok, "{}", r.detail);
}

#[test]
fn altitude_hold_rejects_gust() {
    let r = alt_hold();
    assert!(r.ok, "{}", r.detail);
    // 定高接管的那一段：估计高度必须贴着刚体真值，不能自己飘
    let holding: Vec<_> = r.frames.iter().filter(|f| f.hold).collect();
    assert!(holding.len() > 20, "定高只接管了 {} 帧", holding.len());
    for f in holding {
        assert!(
            (f.alt_est - f.altitude).abs() < 0.15,
            "t={:.2} 估计 {:.2} vs 真值 {:.2}",
            f.t,
            f.alt_est,
            f.altitude
        );
    }
}

#[test]
fn tof_loss_hands_throttle_back() {
    let r = tof_dropout();
    assert!(r.ok, "{}", r.detail);
    // 掉线后最后一帧必须已经交回手动
    let last = r.frames.last().expect("有采样");
    assert!(!last.hold, "ToF 掉线后定高应已释放");
}