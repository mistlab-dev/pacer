//! 倾斜摇摆问题探针：复现「修正限幅硬拉 → 低频极限环」与「模长正常但
//! 方向被干扰的磁数据」在旧实现下的姿态振荡，并验证 innovation gate 丢帧
//! 后收敛。开源参照：PX4 EKF2 MAG_INNOV_GATE / ACC_INNOV_GATE、ArduPilot
//! mag dip 一致性检查。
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
//! 1. legacy：全部门限关闭 + 旧水平模门限（等价旧实现行为）
//! 2. gate：新默认（mag gate 30°、acc gate 20°、dip gate 20°、horiz 0.02）
//!
//! 指标：8~20s（干扰段+恢复段）roll/pitch/yaw 的 RMSE、max|误差| 与
//! 单拍步长 RMS（振荡判据）。
//!
//! 运行：cargo run --release -p pacer-core --example osc_probe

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

fn run(label: &str, cfg: FilterConfig) {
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
    let mut prev = [0.0f32; 3];
    let mut in_win = 0u64;
    let mut rate_reject = 0u64;
    let mut diag = std::string::String::new();
    // 统计基准：t=9.0s 的 yaw（磁稳定段结束、干扰已开始前的最后稳定值）。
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
        s.mag = mag_body_lsb(&q_true, mag_err);
        s.timestamp_us = (t * 1e6) as u64;
        let att = f.update(&s, dt);
        // 诊断：0.5s 间隔记录 yaw 轨迹（0~10s）
        if (t / 0.5).fract() < dt && t <= 10.0 {
            diag.push_str(&format!(
                "t={:5.2}s yaw={:8.3} dgyro={:7.3} rdiff={:7.3} rate_ok={} refv={} magq={:?}\n",
                t, att.yaw, f.kf_mag_dgyro_deg(), f.kf_mag_rate_diff_dps(), f.kf_mag_rate_ok(), f.kf_mag_ref_valid(), f.mag_status()
            ));
        }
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
            for k in 0..3 {
                let (e, st) = (errs[k] as f64, steps[k] as f64);
                err_sum[k] += e * e;
                if e > err_max[k] {
                    err_max[k] = e;
                }
                step_sum[k] += st * st;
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
    // 测试框架会吞 stdout，写文件供外部读取
    let mut out = std::string::String::new();
    std::fmt::Write::write_fmt(
        &mut out,
        format_args!(
            "--- {} ---\n8~20s RMSE      roll={:6.2}°  pitch={:6.2}°  yaw={:6.2}°\n8~20s max|err|  roll={:6.2}°  pitch={:6.2}°  yaw={:6.2}°\n8~20s 步长RMS   roll={:6.3}°  pitch={:6.3}°  yaw={:6.3}°\nrate_ok 拒绝拍数(8~20s)={}\n",
            label, rmse[0], rmse[1], rmse[2], err_max[0], err_max[1], err_max[2], step_rms[0], step_rms[1], step_rms[2], rate_reject
        ),
    )
    .ok();
    append_out(&out);
    std::fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open("/tmp/osc_probe_diag.txt")
        .and_then(|mut f| {
            std::io::Write::write_all(&mut f, format!("==== {} ====\n{}\n", label, diag).as_bytes())
        })
        .ok();
}
#[test]
fn osc_probe_legacy_vs_gate() {
    // 每次运行清空输出文件（rm 可能被环境拦，用 create+truncate）
    if let Ok(f) = std::fs::OpenOptions::new().create(true).write(true).truncate(true).open("/tmp/osc_probe_out.txt") {
        drop(f);
    }
    if let Ok(f) = std::fs::OpenOptions::new().create(true).write(true).truncate(true).open("/tmp/osc_probe_diag.txt") {
        drop(f);
    }
    std::println!("倾斜 30°/-10° 静止 + 磁方向干扰 8~14s（模长不变，模长门放行）\n");

    // 1. legacy：全部 gate 关闭 + 旧水平模门限（等价旧实现）
    let legacy = FilterConfig {
        kind: FilterType::Kalman,
        kf_mag_innov_gate_deg: 0.0,
        kf_acc_innov_gate_deg: 0.0,
        mag_dip_gate_deg: 0.0,
        kf_mag_rate_gate_dps: 0.0,
        kf_mag_horiz_min2: 1e-4,
        ..FilterConfig::default()
    };
    run("legacy（无 gate，旧实现）", legacy);

    // 2. 新默认：三个 gate 全开
    let gate = FilterConfig {
        kind: FilterType::Kalman,
        ..FilterConfig::default()
    };
    run("gate（新默认 mag30/acc20/dip20/rate8）", gate);

    // 3. 对照：无干扰（磁一直正常）——gate 不得误拒、姿态稳定
    std::println!("\n=== 对照：无干扰（磁 0~20s 全程正常）===");
    run_no_interference("gate 无干扰", gate);
    run_no_interference("legacy 无干扰", legacy);
}

fn run_no_interference(label: &str, cfg: FilterConfig) {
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
    let mut out = std::string::String::new();
    std::fmt::Write::write_fmt(
        &mut out,
        format_args!(
            "--- {} ---\n8~20s rate 拒绝拍数={} yaw 稳定区间=[{:.3}, {:.3}]（波动 {:.3}°）\n",
            label, rate_reject, yaw_min, yaw_max, yaw_max - yaw_min
        ),
    )
    .ok();
    append_out(&out);
}

fn append_out(out: &str) {
    std::fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open("/tmp/osc_probe_out.txt")
        .and_then(|mut f| std::io::Write::write_all(&mut f, out.as_bytes()))
        .ok();
}
