//! PX4 真实飞行日志回放验证
//!
//! 输入：pyulog 从 ulog 导出的 CSV（sensor_combined IMU + vehicle_attitude 真值
//! + estimator_sensor_bias 官方 bias 参考）。
//!
//! PX4 与本机约定差异：
//! - PX4 sensor_combined 的 accel 是 FRD 比力（静止 az ≈ -1g），
//!   pacer 滤波器约定"重力指示向量"（静止 az ≈ +1g）→ accel 三轴取反。
//! - PX4 gyro 单位 rad/s → pacer 要 deg/s。
//! - pacer roll/pitch 定义与 FRD ZYX Euler 一致，真值四元数直接转欧拉角对比。
//!
//! 用法：
//!   cargo run -p pacer-replay -- <imu.csv> [attitude.csv] [bias.csv] [--csv out.csv]

use pacer_core::imu_types::{ImuSample, Vec3};
use pacer_core::filter::{Filter, FilterConfig};
use std::env;
use std::fs::File;
use std::io::{BufRead, BufReader, BufWriter, Write};
use std::process::ExitCode;

/// 解析一行 IMU CSV: t_us,ax,ay,az,gx,gy,gz
fn parse_imu_line(line: &str) -> Option<(f64, [f64; 3], [f64; 3])> {
    let f: Vec<&str> = line.split(',').collect();
    if f.len() < 7 || f[0] == "t_us" {
        return None;
    }
    let t = f[0].parse().ok()?;
    let a = [f[1].parse().ok()?, f[2].parse().ok()?, f[3].parse().ok()?];
    let g = [f[4].parse().ok()?, f[5].parse().ok()?, f[6].parse().ok()?];
    Some((t, a, g))
}

/// 四元数 (w,x,y,z) → roll/pitch（deg），FRD ZYX Euler
fn quat_to_roll_pitch(qw: f64, qx: f64, qy: f64, qz: f64) -> (f64, f64) {
    let roll = (2.0 * (qw * qx + qy * qz)).atan2(1.0 - 2.0 * (qx * qx + qy * qy));
    let sinp = (2.0 * (qw * qy - qz * qx)).clamp(-1.0, 1.0);
    let pitch = sinp.asin();
    (roll.to_degrees(), pitch.to_degrees())
}

struct ImuFrame {
    t_us: f64,
    accel: Vec3, // 已转到 pacer 约定（m/s²）
    gyro_dps: Vec3,
}

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    if args.is_empty() {
        eprintln!("用法: pacer-replay <imu.csv> [attitude.csv] [bias.csv] [--csv out.csv]");
        return ExitCode::FAILURE;
    }
    let imu_path = &args[0];
    let att_path = args.get(1).filter(|a| !a.starts_with('-'));
    let bias_path = args.get(2).filter(|a| !a.starts_with('-'));
    let csv_out = args
        .iter()
        .position(|a| a == "--csv")
        .and_then(|i| args.get(i + 1));

    // ---- 读 IMU ----
    let file = File::open(imu_path).expect("打不开 imu.csv");
    let mut frames: Vec<ImuFrame> = Vec::new();
    for line in BufReader::new(file).lines() {
        let line = line.unwrap();
        if let Some((t, a, g)) = parse_imu_line(&line) {
            frames.push(ImuFrame {
                t_us: t,
                // PX4 FRD 比力 → pacer 重力指示向量：三轴取反
                accel: Vec3::new(-a[0] as f32, -a[1] as f32, -a[2] as f32),
                gyro_dps: Vec3::new(
                    (g[0] as f32).to_degrees(),
                    (g[1] as f32).to_degrees(),
                    (g[2] as f32).to_degrees(),
                ),
            });
        }
    }
    if frames.len() < 100 {
        eprintln!("IMU 帧太少: {}", frames.len());
        return ExitCode::FAILURE;
    }
    println!("IMU 帧: {}, 时长 {:.1}s", frames.len(), (frames.last().unwrap().t_us - frames[0].t_us) / 1e6);

    // ---- 读真值（可选）----
    let truth: Vec<(f64, f64, f64)> = att_path.map(|p| {
        let f = File::open(p).expect("打不开 attitude.csv");
        BufReader::new(f)
            .lines()
            .map_while(Result::ok)
            .filter_map(|line| {
                let c: Vec<&str> = line.split(',').collect();
                if c.len() < 5 || c[0] == "t_us" {
                    return None;
                }
                let t = c[0].parse::<f64>().ok()?;
                let (r, p) = quat_to_roll_pitch(c[1].parse().ok()?, c[2].parse().ok()?, c[3].parse().ok()?, c[4].parse().ok()?);
                Some((t, r, p))
            })
            .collect()
    }).unwrap_or_default();
    if !truth.is_empty() {
        println!("真值帧: {}", truth.len());
    }

    // ---- 读 PX4 bias 参考（可选）----
    let bias_ref: Vec<(f64, [f64; 3])> = bias_path.map(|p| {
        let f = File::open(p).expect("打不开 bias.csv");
        BufReader::new(f)
            .lines()
            .map_while(Result::ok)
            .filter_map(|line| {
                let c: Vec<&str> = line.split(',').collect();
                if c.len() < 4 || c[0] == "t_us" {
                    return None;
                }
                Some((
                    c[0].parse::<f64>().ok()?,
                    [c[1].parse().ok()?, c[2].parse().ok()?, c[3].parse().ok()?],
                ))
            })
            .collect()
    }).unwrap_or_default();

    // ---- 回放：默认配置（adaptive_beta + bias_adapt + accel LPF 25Hz）----
    let mut seed = Vec3::ZERO;
    let mut filt = Filter::new({
        let mut cfg = FilterConfig::default();
        for arg in &env::args().collect::<Vec<_>>() {
            match arg.as_str() {
                "--no-adaptive-beta" => cfg.adaptive_beta = false,
                "--no-bias-adapt" => cfg.gyro_bias_adapt = false,
                "--no-lpf" => cfg.accel_lpf_hz = 0.0,
                "--bias-init" => {
                    // 模拟"上电 flash bias"：deg/s 三轴，逗号分隔
                    let i = args.iter().position(|a| a == "--bias-init").unwrap();
                    let v: Vec<f32> = args[i + 1].split(',').map(|s| s.parse().expect("--bias-init bx,by,bz")).collect();
                    seed = Vec3::new(v[0], v[1], v[2]);
                }
                "--beta-base" => {
                    let i = args.iter().position(|a| a == "--beta-base").unwrap();
                    cfg.beta = args[i + 1].parse().expect("--beta-base <float>");
                }
                _ => {}
            }
        }
        cfg
    });
    if seed != Vec3::ZERO {
        filt.set_gyro_bias_seed(seed);
    }
    let first = &frames[0];
    filt.init_with_accel(&ImuSample {
        accel: first.accel,
        gyro: first.gyro_dps,
        mag: Vec3::ZERO,
        temperature: 25.0,
        timestamp_us: first.t_us as u64,
    });

    // 误差累计（跳过首 2s 收敛期）
    let warmup_us = 2_000_000.0;
    let mut sum_sq = [0.0f64; 4]; // roll, pitch, roll+pitch, n
    let mut bias_err_max = 0.0f64; // 与 PX4 bias 参考的最大偏差（有参考时）
    let mut out = csv_out.map(|p| {
        let f = File::create(p).expect("建不了输出文件");
        let mut w = BufWriter::new(f);
        writeln!(w, "t_us,roll_est,pitch_est,yaw_est,roll_ref,pitch_ref,bx,by,bz").unwrap();
        w
    });

    let mut prev_t = first.t_us;
    let mut fi = 0usize; // truth index
    let mut bi = 0usize; // bias index
    for (k, fr) in frames.iter().enumerate() {
        let dt = ((fr.t_us - prev_t) / 1e6) as f32;
        prev_t = fr.t_us;
        let s = ImuSample {
            accel: fr.accel,
            gyro: fr.gyro_dps,
            mag: Vec3::ZERO,
            temperature: 25.0,
            timestamp_us: fr.t_us as u64,
        };
        let att = filt.update(&s, dt);

        // bias 参考：取 <= 当前时刻的最新参考
        while bi + 1 < bias_ref.len() && bias_ref[bi + 1].0 <= fr.t_us {
            bi += 1;
        }
        let b = filt.gyro_bias_estimate();
        if !bias_ref.is_empty() {
            let d0 = (b.x as f64 - bias_ref[bi].1[0] * 180.0 / std::f64::consts::PI).abs();
            let d1 = (b.y as f64 - bias_ref[bi].1[1] * 180.0 / std::f64::consts::PI).abs();
            let d2 = (b.z as f64 - bias_ref[bi].1[2] * 180.0 / std::f64::consts::PI).abs();
            bias_err_max = bias_err_max.max(d0).max(d1).max(d2);
        }

        // 真值插值取最近一帧
        let mut rr = f64::NAN;
        let mut pp = f64::NAN;
        if !truth.is_empty() {
            while fi + 1 < truth.len() && truth[fi + 1].0 <= fr.t_us {
                fi += 1;
            }
            let (tref, tr, tp) = truth[fi];
            if (fr.t_us - tref).abs() < 50_000.0 {
                rr = tr;
                pp = tp;
            }
        }

        if fr.t_us > warmup_us && !rr.is_nan() {
            let er = (att.roll as f64 - rr) as f64;
            let ep = (att.pitch as f64 - pp) as f64;
            sum_sq[0] += er * er;
            sum_sq[1] += ep * ep;
            sum_sq[2] += er * er + ep * ep;
            sum_sq[3] += 1.0;
        }

        if let Some(w) = out.as_mut() {
            writeln!(
                w,
                "{:.0},{:.3},{:.3},{:.3},{:.3},{:.3},{:.4},{:.4},{:.4}",
                fr.t_us, att.roll, att.pitch, att.yaw, rr, pp, b.x, b.y, b.z
            )
            .unwrap();
        }
        let _ = k;
    }

    // ---- 汇总 ----
    println!();
    if sum_sq[3] > 0.0 {
        let n = sum_sq[3];
        let rmse_roll = (sum_sq[0] / n).sqrt();
        let rmse_pitch = (sum_sq[1] / n).sqrt();
        let rmse_all = (sum_sq[2] / n).sqrt();
        println!("回放结果（跳过首 2s 收敛期，对 PX4 EKF 真值）:");
        println!("  对比帧数   : {}", n as u64);
        println!("  roll  RMSE : {:.2} deg", rmse_roll);
        println!("  pitch RMSE : {:.2} deg", rmse_pitch);
        println!("  综合 RMSE  : {:.2} deg", rmse_all);
        if !bias_ref.is_empty() {
            println!("  bias 估计与 PX4 estimator_sensor_bias 最大偏差: {:.3} deg/s", bias_err_max);
        }
        // 结论线
        let ok = rmse_all < 5.0;
        println!();
        println!("{}", if ok { "PASS (综合 RMSE < 5 deg)" } else { "FAIL (综合 RMSE >= 5 deg)" });
    }

    let _ = bias_err_max;
    ExitCode::SUCCESS
}
