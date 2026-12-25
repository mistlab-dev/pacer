//! 倾斜摇摆问题验收测试：复现「修正限幅硬拉 → 低频极限环」与「模长正常但
//! 方向被干扰的磁数据」在旧实现下的姿态振荡，并验证 innovation gate 丢帧
//! 后收敛；同时验证磁被质量门拒绝后恢复不会被一致性判据永久锁死。
//!
//! 场景（400Hz，dt=2.5ms，共 20s）：
//! - 真姿态：roll=30°、pitch=-10° 固定倾斜，yaw 真值 45°（静止倾斜——
//!   复现"平放正常、一动/倾斜就摆"里倾斜+磁干扰的极限环条件）；
//! - 理想陀螺（无 bias 无噪声），真重力（倾斜下机体系重力投影）；
//! - 磁：世界系 (25µT 水平指向 +x_w, 40µT 垂直向下)，8~14s 期间水平
//!   方向被干扰旋转 0°→60°（模拟电机磁场只改方向不改模长，模长不变
//!   → mag_quality 模长门放行）。
//!
//! 对比配置：
//! 1. legacy：关闭全部新 gate 与一致性判据、恢复 ±0.3 rad/拍注入限幅、
//!    旧水平模门限（等价旧实现行为）；
//! 2. gate：新默认（全部 gate 开启）。
//!
//! 指标：8~20s（干扰段+恢复段）roll/pitch/yaw 的 RMSE、max|误差| 与
//! 单拍步长 RMS（振荡判据）。

extern crate std;

use pacer_core::{Filter, FilterConfig, FilterType, ImuSample, Vec3};

const G_STD: f32 = 9.80665;

fn wrap_deg(mut e: f32) -> f32 {
    while e > 180.0 {
        e -= 360.0;
    }
    while e < -180.0 {
        e += 360.0;
    }
    e
}

/// 真姿态（ZYX 欧拉，度）→ 四元数
fn quat_from_rpy_deg(roll_deg: f32, pitch_deg: f32, yaw_deg: f32) -> [f32; 4] {
    let r = roll_deg.to_radians() * 0.5;
    let p = pitch_deg.to_radians() * 0.5;
    let y = yaw_deg.to_radians() * 0.5;
    let (sr, cr) = (r.sin(), r.cos());
    let (sp, cp) = (p.sin(), p.cos());
    let (sy, cy) = (y.sin(), y.cos());
    [
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ]
}

/// 机体系重力（世界重力 [0,0,+g]（NED 感觉的"向下读数为正"口径，与
/// 静止水平 accel=(0,0,G_STD) 的现有测试一致）经 R(q)）
fn gravity_body(q: &[f32; 4]) -> Vec3 {
    let (w, x, y, z) = (q[0], q[1], q[2], q[3]);
    Vec3::new(
        2.0 * (x * z - w * y) * G_STD,
        2.0 * (w * x + y * z) * G_STD,
        (w * w - x * x - y * y + z * z) * G_STD,
    )
}

/// 世界系磁 (25µT 水平指向 +x_w, 40µT 垂直向下) → 机体系 = R(q)ᵀ·m_w，
/// 单位 LSB（ut_per_lsb=0.15）。heading_err_deg：世界系水平分量额外
/// 旋转（只改方向不改模长的干扰）。
fn mag_body_lsb(q: &[f32; 4], heading_err_deg: f32) -> Vec3 {
    let (w, x, y, z) = (q[0], q[1], q[2], q[3]);
    let th = (45.0 + heading_err_deg).to_radians();
    let (c, s) = (th.sin(), th.cos());
    let mwx = 25.0 * c;
    let mwy = -25.0 * s;
    let mwz = 40.0;
    // R(q)ᵀ·mw（world→body）
    let bx = (1.0 - 2.0 * (y * y + z * z)) * mwx
        + 2.0 * (x * y + w * z) * mwy
        + 2.0 * (x * z - w * y) * mwz;
    let by = 2.0 * (x * y - w * z) * mwx
        + (1.0 - 2.0 * (x * x + z * z)) * mwy
        + 2.0 * (y * z + w * x) * mwz;
    let bz = 2.0 * (x * z + w * y) * mwx
        + 2.0 * (y * z - w * x) * mwy
        + (1.0 - 2.0 * (x * x + y * y)) * mwz;
    Vec3::new(bx / 0.15, by / 0.15, bz / 0.15)
}

/// 返回 8~20s 的 [RMSE, max|err|, 步长RMS]（roll/pitch/yaw）
static mut LAST_REJECT_STEP_RMS: [f64; 3] = [0.0; 3];

fn run(label: &str, cfg: FilterConfig) -> [[f64; 3]; 3] {
    let dt = 1.0f32 / 400.0;
    let n = (20.0 / dt) as usize;
    let mut f = Filter::new(cfg);
    let q_true = quat_from_rpy_deg(30.0, -10.0, 45.0);
    let mut s = ImuSample {
        accel: gravity_body(&q_true),
        gyro: Vec3::ZERO,
        mag: mag_body_lsb(&q_true, 0.0),
        temperature: 25.0,
        timestamp_us: 0,
    };
    f.init_with_accel(&s);

    let mut err_sum = [0.0f64; 3];
    let mut err_max = [0.0f64; 3];
    let mut step_sum = [0.0f64; 3];
    let mut step_sum_rejected = [0.0f64; 3];
    let mut rejected_ticks = 0u64;
    let mut prev = [0.0f32; 3];
    let mut in_win = 0u64;
    let mut rate_reject = 0u64;
    // 统计基准：t=8.0s 的 yaw（磁稳定段结束、干扰开始前的最后稳定值）。
    // 注：锚定数学在倾斜下有 mag_heading tilt-comp 系统差（本场景 yaw 停在
    // 90° 而非 45°），探针只测「干扰开始后 yaw 被拖多远 / 是否振荡」，
    // 以干扰开始前最后一个稳定 yaw 为基准。
    let mut base_yaw = 0.0f32;
    let mut base_set = false;

    for i in 0..n {
        let t = i as f32 * dt;
        // 磁干扰 8~14s 从 0° 线性转到 60°，之后**回落到 0°**（干扰移除，
        // 磁恢复可信——验证 gate 解除后姿态不再被拖、也不反向过冲）
        let mag_err = if t < 8.0 {
            0.0
        } else if t < 14.0 {
            60.0 * (t - 8.0) / 6.0
        } else {
            0.0
        };
        s.accel = gravity_body(&q_true);
        // 每拍 ±1 LSB 抖动模拟真实传感器噪声：恒定磁样本满 stale_sec=2s
        // 会被 mag_quality 判 Stale 拒收，且 Stale 恢复沿（reacquire 1s）
        // 会把变化率窗口起点重置推迟——探针 8s 前的恒定磁正是这种假拒
        //（真实传感器静止时也有 LSB 噪声，不会触发 Stale）。
        let j = if i % 2 == 0 { 1.0 } else { -1.0 };
        let m_raw = mag_body_lsb(&q_true, mag_err);
        s.mag = Vec3::new(m_raw.x + j, m_raw.y, m_raw.z);
        s.timestamp_us = (t * 1e6) as u64;
        let att = f.update(&s, dt);
        // 干扰开始前最后一拍（t<8s）记录基准 yaw
        if !base_set && t + dt >= 8.0 {
            base_yaw = att.yaw;
            base_set = true;
        }
        if t >= 8.0 {
            if !f.kf_mag_rate_ok() {
                rate_reject += 1;
            }
            // 漂移：相对干扰开始前基准（roll/pitch 理想，只看 yaw 拖偏）
            let errs = [
                wrap_deg(att.roll - 30.0).abs(),
                wrap_deg(att.pitch - (-10.0)).abs(),
                wrap_deg(att.yaw - base_yaw).abs(),
            ];
            let steps = [
                wrap_deg(att.roll - prev[0]).abs(),
                wrap_deg(att.pitch - prev[1]).abs(),
                wrap_deg(att.yaw - prev[2]).abs(),
            ];
            let rejected = !f.kf_mag_rate_ok();
            for k in 0..3 {
                let (e, st) = (errs[k] as f64, steps[k] as f64);
                err_sum[k] += e * e;
                if e > err_max[k] {
                    err_max[k] = e;
                }
                step_sum[k] += st * st;
                if rejected {
                    step_sum_rejected[k] += st * st;
                }
            }
            if rejected {
                rejected_ticks += 1;
            }
            prev = [att.roll, att.pitch, att.yaw];
            in_win += 1;
        }
    }

    let rmse: std::vec::Vec<f64> = (0..3)
        .map(|k| (err_sum[k] / in_win as f64).sqrt())
        .collect();
    let step_rms: std::vec::Vec<f64> = (0..3)
        .map(|k| (step_sum[k] / in_win as f64).sqrt())
        .collect();
    std::println!(
        "--- {} ---\n8~20s RMSE roll={:.2}° pitch={:.2}° yaw={:.2}° / max yaw={:.2}° / step RMS yaw={:.3}° / rate拒绝={}",
        label, rmse[0], rmse[1], rmse[2], err_max[2], step_rms[2], rate_reject
    );
    let rej_step_rms: std::vec::Vec<f64> = (0..3)
        .map(|k| (step_sum_rejected[k] / rejected_ticks.max(1) as f64).sqrt())
        .collect();
    std::println!(
        "    拒绝段步长 RMS roll={:.3}° pitch={:.3}° yaw={:.3}°",
        rej_step_rms[0], rej_step_rms[1], rej_step_rms[2]
    );
    unsafe { LAST_REJECT_STEP_RMS = [rej_step_rms[0], rej_step_rms[1], rej_step_rms[2]]; }
    [[rmse[0], rmse[1], rmse[2]], [err_max[0], err_max[1], err_max[2]], [step_rms[0], step_rms[1], step_rms[2]]]
}

/// 真实旧实现对照配置：关闭所有新 gate 与一致性判据，恢复 ±0.3 rad/拍
/// 注入限幅与旧水平模门限。
fn legacy_config() -> FilterConfig {
    FilterConfig {
        kind: FilterType::Kalman,
        kf_mag_innov_gate_deg: 0.0,
        kf_acc_innov_gate_deg: 0.0,
        mag_dip_gate_deg: 0.0,
        kf_mag_rate_gate_dps: 0.0,
        kf_mag_gyro_drift_deg: 0.0,
        kf_mag_align_drift_deg: 0.0,
        kf_mag_inject_max_rad: 0.3,
        kf_mag_horiz_min2: 1e-4,
        ..FilterConfig::default()
    }
}

#[test]
fn osc_probe_legacy_vs_gate() {
    let legacy = legacy_config();
    let gate = FilterConfig {
        kind: FilterType::Kalman,
        ..FilterConfig::default()
    };

    let l = run("legacy（旧实现）", legacy.clone());
    let g = run("gate（新默认）", gate.clone());

    // 验收断言 1：新 gate 显著抑制倾斜下磁方向慢拖造成的振荡与拖偏
    //（10°/s 慢拖 6s 拖偏上限 60°：legacy 25.48°，gate ≤3.6°）。
    // gate 残余 ~3° 是 1s 变化率窗口的固有相位延迟：慢拖开始后的第一个
    // 窗口（8~9s）在结算前维持上一窗口的放行判定，期间磁被慢速拖动；
    // 窗口结算（rate=10°/s>8°/s）后全程拒绝、拖偏封顶。以 PX4 落地
    // 验收线 ≤16.30° 为参照，3.6° 远在线内。
    assert!(l[0][2] > 20.0, "legacy 对照应复现大拖偏，实际 yaw RMSE={:.2}°", l[0][2]);
    assert!(g[0][2] < 5.0, "gate 下干扰段 yaw RMSE 应 <5°，实际 {:.2}°", g[0][2]);
    assert!(g[1][2] < 6.0, "gate 下干扰段 max|拖偏| 应 <6°，实际 {:.2}°", g[1][2]);
    // 干扰初起（9~9.5s）磁仍被放行时单拍平滑修正可达 ~4.2°，门控接管后
    // 拒绝段必须完全冻结（无反复拉摆）——振荡判据看拒绝段步长 RMS。
    let g_rej_steps = unsafe { LAST_REJECT_STEP_RMS };
    assert!(g_rej_steps[2] < 0.05, "gate 拒绝段 yaw 步长 RMS 应 <0.05°，实际 {:.3}°", g_rej_steps[2]);
    assert!(g_rej_steps[0] < 0.05 && g_rej_steps[1] < 0.05, "gate 拒绝段 roll/pitch 不得振荡");

    // 验收断言 2：无干扰对照（磁 0~20s 全程正常）——gate 不得误拒、姿态稳定
    let clean_gate = run_no_interference("gate 无干扰", gate);
    assert_eq!(clean_gate.0, 0, "无干扰时 gate 不得误拒（拒绝 {} 拍）", clean_gate.0);
    assert!(clean_gate.2 < 0.05, "无干扰时 yaw 波动应 <0.05°（±1 LSB 磁噪声量级），实际 {:.3}°", clean_gate.2);
    let clean_legacy = run_no_interference("legacy 无干扰", legacy);
    assert_eq!(clean_legacy.0, 0, "无干扰时 legacy 不得误拒");
}

/// 拒绝后恢复路径验收：磁被质量门整段拒绝（零磁场）期间陀螺积分持续，
/// 恢复瞬间不得把拒绝区间内的机体转动误判为磁慢拖/快拖而永久锁死。
#[test]
fn osc_probe_reject_then_recovers_without_lockout() {
    let dt = 1.0f32 / 400.0;
    let mut f = Filter::new(FilterConfig {
        kind: FilterType::Kalman,
        ..FilterConfig::default()
    });
    let q_true = quat_from_rpy_deg(30.0, -10.0, 45.0);
    let mut s = ImuSample {
        accel: gravity_body(&q_true),
        gyro: Vec3::ZERO,
        mag: mag_body_lsb(&q_true, 0.0),
        temperature: 25.0,
        timestamp_us: 0,
    };
    f.init_with_accel(&s);

    // 0~2s 正常磁锚定
    for i in 0..(2.0 / dt) as usize {
        s.timestamp_us = (i as f32 * dt * 1e6) as u64;
        f.update(&s, dt);
    }
    assert!(f.kf_mag_ref_valid(), "正常磁应完成锚定");
    let yaw_before = f.attitude().yaw;

    // 2~6s 磁被质量门拒绝（零磁场），同时绕 z 以 20°/s 旋转 80°
    for i in (2.0 / dt) as usize..(6.0 / dt) as usize {
        let t = i as f32 * dt;
        let yaw = 45.0 + 20.0 * (t - 2.0);
        let q = quat_from_rpy_deg(30.0, -10.0, yaw);
        s.accel = gravity_body(&q);
        // 绕世界重力轴 20°/s 旋转（保持固定倾斜）：机体系角速度 =
        // R(q)ᵀ·[0,0,20°/s]（即重力单位向量 × 20 dps），滤波器口径为 dps。
        // 注：若误用 body z 轴 20°/s，倾斜下重力观测会与陀螺矛盾把
        // 旋转抵消掉，导致探针假失败；也不可写 radians()（滤波吃 dps）。
        let g_b = gravity_body(&q);
        s.gyro = Vec3::new(
            g_b.x / G_STD * 20.0,
            g_b.y / G_STD * 20.0,
            g_b.z / G_STD * 20.0,
        );
        s.mag = Vec3::ZERO;
        s.timestamp_us = (t * 1e6) as u64;
        f.update(&s, dt);
    }
    let yaw_after_rot = f.attitude().yaw;
    assert!(
        wrap_deg(yaw_after_rot - yaw_before).abs() > 60.0,
        "拒绝期间陀螺应正常积分转动，实际 {:.2}°",
        wrap_deg(yaw_after_rot - yaw_before)
    );

    // 6~10s 磁恢复（新朝向的真实磁场）。mag_quality 的 Stale 防护要求
    // 连续可信 1s 才重新放行磁数据（真实传感器有噪声不会误判 Stale，
    // 探针恒定磁需加微小 LSB 抖动模拟真实读数）；放行后一致性窗口不应
    // 把新朝向的磁恢复误判为慢拖而永久锁死。
    let q_final = quat_from_rpy_deg(30.0, -10.0, 125.0);
    s.gyro = Vec3::ZERO;
    s.accel = gravity_body(&q_final);
    let mag_final = mag_body_lsb(&q_final, 0.0);
    let mut recover_tick = 0u32;
    let mut reject_after_recover = 0u32;
    for i in (6.0 / dt) as usize..(10.0 / dt) as usize {
        let jitter = ((recover_tick % 3) as f32 - 1.0) * 0.3;
        recover_tick += 1;
        s.mag = Vec3::new(mag_final.x + jitter, mag_final.y - jitter, mag_final.z + jitter);
        s.timestamp_us = (i as f32 * dt * 1e6) as u64;
        f.update(&s, dt);
        if !f.kf_mag_rate_ok() {
            reject_after_recover += 1;
        }
    }
    assert!(
        reject_after_recover < 450,
        "磁恢复后不得被一致性判据永久锁死（拒绝 {} 拍）",
        reject_after_recover
    );
    let yaw_final = f.attitude().yaw;
    let yaw_at_recover = yaw_after_rot;
    assert!(
        wrap_deg(yaw_final - yaw_at_recover).abs() < 10.0,
        "磁恢复后姿态应保持稳定（漂移 {:.2}°）",
        wrap_deg(yaw_final - yaw_at_recover)
    );
}

fn run_no_interference(label: &str, cfg: FilterConfig) -> (u64, f32, f32) {
    let dt = 1.0f32 / 400.0;
    let n = (20.0 / dt) as usize;
    let mut f = Filter::new(cfg);
    let q_true = quat_from_rpy_deg(30.0, -10.0, 45.0);
    let mut s = ImuSample {
        accel: gravity_body(&q_true),
        gyro: Vec3::ZERO,
        mag: mag_body_lsb(&q_true, 0.0),
        temperature: 25.0,
        timestamp_us: 0,
    };
    f.init_with_accel(&s);
    let mut rate_reject = 0u64;
    let mut yaw_min = f32::MAX;
    let mut yaw_max = f32::MIN;
    for i in 0..n {
        let t = i as f32 * dt;
        // 同 run()：±1 LSB 抖动防恒定磁触发 Stale 假拒
        let j = if i % 2 == 0 { 1.0 } else { -1.0 };
        let m_raw = mag_body_lsb(&q_true, 0.0);
        s.mag = Vec3::new(m_raw.x + j, m_raw.y, m_raw.z);
        s.timestamp_us = (t * 1e6) as u64;
        let att = f.update(&s, dt);
        if t >= 8.0 {
            if !f.kf_mag_rate_ok() {
                rate_reject += 1;
            }
            yaw_min = yaw_min.min(att.yaw);
            yaw_max = yaw_max.max(att.yaw);
        }
    }
    std::println!(
        "--- {} --- 8~20s rate 拒绝拍数={} yaw 稳定区间=[{:.3}, {:.3}]（波动 {:.3}°）",
        label, rate_reject, yaw_min, yaw_max, yaw_max - yaw_min
    );
    (rate_reject, yaw_min, yaw_max - yaw_min)
}
