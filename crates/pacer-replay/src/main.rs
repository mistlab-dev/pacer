//! PX4 真实飞行日志回放验证
//!
//! 输入：pyulog 从 ulog 导出的 CSV（sensor_combined IMU + vehicle_attitude 真值
//! + estimator_sensor_bias 官方 bias 参考），或产品侧合并 13 列 CSV
//! （t_us,ax,ay,az,gx,gy,gz,mx,my,mz,px4_roll,px4_pitch,px4_yaw）。
//!
//! PX4 与本机约定差异（--input px4，默认）：
//! - PX4 sensor_combined 的 accel 是 FRD 比力（静止 az ≈ -1g），
//!   pacer 滤波器约定"重力指示向量"（静止 az ≈ +1g）→ accel 三轴取反。
//! - PX4 gyro 单位 rad/s → pacer 要 deg/s。
//! --input pacer：数据已是 pacer 约定（accel m/s² 重力指示向量、gyro deg/s、
//! mag LSB、真值度），不做取反和单位换算。
//!
//! 默认 --filter eskf（FilterType::Kalman，与固件 control.rs 一致）；
//! madgwick / both 可选对比。
//!
//! 用法：
//!   pacer-replay <imu.csv> [attitude.csv] [bias.csv]
//!       [--mag <mag.csv>] [--input px4|pacer] [--filter eskf|madgwick|both]
//!       [--csv out.csv] [--pdbg out.log] [--pdbg-hz N]
//!       [--segments a-b,c-d,...] [--warmup S]

use pacer_core::filter::{Filter, FilterConfig, FilterType};
use pacer_core::imu_types::Vec3;
use pacer_replay::{
    align_mag, align_truth, compute_stats, make_sample, parse_imu_line, parse_mag_line,
    parse_merged_line, parse_opts, parse_segments, quat_to_rpy, FilterSel, ImuFrame, Opts,
    PdbgExporter, ReplaySnapshot, SegStats, TruthFrame,
};
use std::env;
use std::fs::File;
use std::io::{BufRead, BufReader, BufWriter, Write};
use std::process::ExitCode;

/// 读 IMU（px4 / pacer 两种约定；pacer 允许 13 列合并 CSV 带磁与真值）
fn read_frames(o: &Opts) -> (Vec<ImuFrame>, Vec<TruthFrame>) {
    let file = File::open(&o.imu_path).expect("打不开 imu.csv");
    let mut frames: Vec<ImuFrame> = Vec::new();
    let mut truth: Vec<TruthFrame> = Vec::new();
    for line in BufReader::new(file).lines() {
        let line = line.unwrap();
        if o.input_pacer {
            if let Some((t, a, g, m, rpy)) = parse_merged_line(&line) {
                frames.push(ImuFrame {
                    t_us: t,
                    accel: Vec3::new(a[0] as f32, a[1] as f32, a[2] as f32),
                    gyro_dps: Vec3::new(g[0] as f32, g[1] as f32, g[2] as f32),
                    mag: Some(Vec3::new(m[0] as f32, m[1] as f32, m[2] as f32)),
                });
                truth.push(TruthFrame { t_us: t, roll: rpy[0], pitch: rpy[1], yaw: rpy[2] });
            } else if let Some((t, a, g)) = parse_imu_line(&line) {
                frames.push(ImuFrame {
                    t_us: t,
                    accel: Vec3::new(a[0] as f32, a[1] as f32, a[2] as f32),
                    gyro_dps: Vec3::new(g[0] as f32, g[1] as f32, g[2] as f32),
                    mag: None,
                });
            }
        } else if let Some((t, a, g)) = parse_imu_line(&line) {
            frames.push(ImuFrame {
                t_us: t,
                // PX4 FRD 比力 → pacer 重力指示向量：三轴取反
                accel: Vec3::new(-a[0] as f32, -a[1] as f32, -a[2] as f32),
                gyro_dps: Vec3::new(
                    (g[0] as f32).to_degrees(),
                    (g[1] as f32).to_degrees(),
                    (g[2] as f32).to_degrees(),
                ),
                mag: None,
            });
        }
    }
    (frames, truth)
}

/// 读 --mag 文件（LSB）
fn read_mag(path: &str) -> Vec<(f64, [f64; 3])> {
    let f = File::open(path).expect("打不开 mag.csv");
    BufReader::new(f)
        .lines()
        .map_while(Result::ok)
        .filter_map(|line| parse_mag_line(&line))
        .collect()
}

/// 读真值 attitude.csv：t_us,qw,qx,qy,qz（px4 模式）
fn read_truth_quat(path: &str) -> Vec<TruthFrame> {
    let f = File::open(path).expect("打不开 attitude.csv");
    BufReader::new(f)
        .lines()
        .map_while(Result::ok)
        .filter_map(|line| {
            let c: Vec<&str> = line.split(',').collect();
            if c.len() < 5 || c[0] == "t_us" {
                return None;
            }
            let t = c[0].parse::<f64>().ok()?;
            let (r, p, y) = quat_to_rpy(
                c[1].parse().ok()?,
                c[2].parse().ok()?,
                c[3].parse().ok()?,
                c[4].parse().ok()?,
            );
            Some(TruthFrame { t_us: t, roll: r, pitch: p, yaw: y })
        })
        .collect()
}

/// 用同一输入跑一个滤波器，输出每拍快照
fn run_one(frames: &[ImuFrame], kind: FilterType, o: &Opts) -> Vec<(f64, ReplaySnapshot, Vec3)> {
    let mut filt = Filter::new({
        let mut cfg = FilterConfig::default();
        cfg.kind = kind;
        if o.no_adaptive_beta {
            cfg.adaptive_beta = false;
        }
        if o.no_bias_adapt {
            cfg.gyro_bias_adapt = false;
        }
        if o.no_lpf {
            cfg.accel_lpf_hz = 0.0;
        }
        if let Some(b) = o.beta_base {
            cfg.beta = b;
        }
        cfg
    });
    if let Some(seed) = o.bias_init {
        filt.set_gyro_bias_seed(seed);
    }
    let mut out: Vec<(f64, ReplaySnapshot, Vec3)> = Vec::with_capacity(frames.len());
    let first = &frames[0];
    filt.init_with_accel(&make_sample(first, first.t_us));
    let mut prev_t = first.t_us;
    for fr in frames {
        let dt = ((fr.t_us - prev_t) / 1e6) as f32;
        prev_t = fr.t_us;
        let s = make_sample(fr, fr.t_us);
        let att = filt.update(&s, dt);
        out.push((
            fr.t_us,
            ReplaySnapshot {
                roll: att.roll,
                pitch: att.pitch,
                yaw: att.yaw,
                mag_fused: filt.mag_fused(),
            },
            filt.gyro_bias_estimate(),
        ));
    }
    out
}

fn print_stats(name: &str, st: &SegStats, out_of_range: bool) {
    println!("  [{}]", name);
    if st.n == 0 {
        if out_of_range {
            println!("    超出日志时长，跳过");
        } else {
            println!("    无对比帧（真值缺失或该段无对齐样本）");
        }
        return;
    }
    let axes = ["roll", "pitch", "yaw"];
    for (i, axis) in axes.iter().enumerate() {
        println!(
            "    {:<5} 均值(est/ref/err) {:8.2}/{:8.2}/{:+7.2}  RMSE {:6.2}  最大 |{:6.2}|",
            axis,
            st.mean_est(i),
            st.mean_ref(i),
            st.mean_err(i),
            st.rmse(i),
            st.max_abs[i],
        );
    }
    println!(
        "    对比帧数 {}，磁融合占比 {:.1}%",
        st.n,
        100.0 * st.mag_fused as f64 / st.n as f64
    );
}

fn main() -> ExitCode {
    let o = match parse_opts(env::args().skip(1)) {
        Ok(v) => v,
        Err(e) => {
            eprintln!("{}", e);
            return ExitCode::FAILURE;
        }
    };

    let (mut frames, mut truth) = read_frames(&o);
    if frames.len() < 100 {
        eprintln!("IMU 帧太少: {}", frames.len());
        return ExitCode::FAILURE;
    }
    let t0_us = frames[0].t_us;
    println!(
        "IMU 帧: {}, 时长 {:.1}s",
        frames.len(),
        (frames.last().unwrap().t_us - t0_us) / 1e6
    );

    // 非阻塞建议：px4 模式给 13 列合并 CSV 时大概率是忘了 --input pacer，
    // gyro 按 px4 口径把 deg/s 当 rad/s 换算会得出无意义结果，提前提示。
    if !o.input_pacer {
        let n_cols = std::fs::read_to_string(&o.imu_path)
            .ok()
            .and_then(|s| {
                s.lines()
                    .find(|l| !l.trim().is_empty())
                    .map(|l| l.split(',').count())
            })
            .unwrap_or(0);
        if n_cols >= 13 {
            eprintln!(
                "提示: 输入首行有 {} 列，看起来是合并 CSV——px4 模式会按 rad/s 换算 gyro，\
                 若列序是 t_us,ax..gz,mx,my,mz,px4_rpy 请加 --input pacer",
                n_cols
            );
        }
    }

    // 磁力计：合并 CSV 已带；否则读 --mag 并按拍对齐
    let mag_ext = o.mag_path.as_deref().map(read_mag);
    if let Some(mag) = &mag_ext {
        println!("磁力计帧: {}", mag.len());
        for fr in frames.iter_mut() {
            fr.mag = align_mag(mag, fr.t_us);
        }
    }
    // 真值：合并 CSV 已带；否则读 attitude.csv 四元数
    if truth.is_empty() {
        if let Some(p) = &o.att_path {
            truth = read_truth_quat(p);
            println!("真值帧: {}", truth.len());
        }
    } else {
        println!("真值帧(合并CSV): {}", truth.len());
    }

    // bias 参考（可选）：只读入，供人查；误差统计维持原口径
    let bias_ref: Vec<(f64, [f64; 3])> = o
        .bias_path
        .as_deref()
        .map(|p| {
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
        })
        .unwrap_or_default();

    let segments = match parse_segments(&o.segments) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("--segments: {}", e);
            return ExitCode::FAILURE;
        }
    };
    let warmup_us = o.warmup_s * 1e6;

    // 跑滤波器
    let eskf = run_one(&frames, FilterType::Kalman, &o);
    let mad = match o.filter {
        FilterSel::Madgwick | FilterSel::Both => Some(run_one(&frames, FilterType::Madgwick, &o)),
        _ => None,
    };

    let (g_eskf, s_eskf) = compute_stats(&eskf, &truth, t0_us, warmup_us, &segments);

    // ---- CSV 输出 ----
    if let Some(path) = &o.csv_out {
        let f = File::create(path).expect("建不了输出文件");
        let mut w = BufWriter::new(f);
        write!(
            w,
            "t_us,roll_est,pitch_est,yaw_est,roll_ref,pitch_ref,yaw_ref,bx,by,bz,mx,my,mz,mag_fused"
        )
        .unwrap();
        if mad.is_some() {
            write!(w, ",mad_roll,mad_pitch,mad_yaw").unwrap();
        }
        writeln!(w).unwrap();
        for (k, &(t, snap, b)) in eskf.iter().enumerate() {
            let mag = frames[k].mag;
            let (rr, pp, yy) = match align_truth(&truth, t) {
                Some(v) => (v.roll, v.pitch, v.yaw),
                None => (f64::NAN, f64::NAN, f64::NAN),
            };
            write!(
                w,
                "{:.0},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.4},{:.4},{:.4},{:.1},{:.1},{:.1},{}",
                t,
                snap.roll,
                snap.pitch,
                snap.yaw,
                rr,
                pp,
                yy,
                b.x,
                b.y,
                b.z,
                mag.map(|m| m.x).unwrap_or(f32::NAN),
                mag.map(|m| m.y).unwrap_or(f32::NAN),
                mag.map(|m| m.z).unwrap_or(f32::NAN),
                snap.mag_fused,
            )
            .unwrap();
            if let Some(md) = &mad {
                let (_, ms, _) = md[k];
                write!(w, ",{:.3},{:.3},{:.3}", ms.roll, ms.pitch, ms.yaw).unwrap();
            }
            writeln!(w).unwrap();
        }
        println!("CSV 已写出: {}", path);
    }

    // ---- $PDBG 导出（eskf 口径）----
    if let Some(path) = &o.pdbg_out {
        let f = File::create(path).expect("建不了 pdbg 输出文件");
        let mut w = BufWriter::new(f);
        let mut ex = PdbgExporter::new(o.pdbg_hz);
        for &(t, snap, _) in eskf.iter() {
            if let Some(line) = ex.make_line(t, snap.roll, snap.pitch, snap.yaw) {
                writeln!(w, "{}", line).unwrap();
            }
        }
        println!(
            "PDBG 已写出: {}（{} Hz，viewer --replay 可直接回放）",
            path, o.pdbg_hz
        );
    }

    // ---- 汇总 ----
    println!();
    println!("回放结果（跳过首 {:.1}s 收敛期，对 PX4 EKF 真值）:", o.warmup_s);
    print_stats("eskf", &g_eskf, false);
    if let Some(md) = &mad {
        let (g_mad, _) = compute_stats(md, &truth, t0_us, warmup_us, &segments);
        print_stats("madgwick", &g_mad, false);
    }

    println!("  分段统计（相对首帧，{}）:", o.segments);
    let dur_s = (frames.last().unwrap().t_us - t0_us) / 1e6;
    for (range, st) in &s_eskf {
        print_stats(&format!("{:.1}-{:.1}s", range.0, range.1), st, range.0 > dur_s);
    }

    // 结论线：roll/pitch 综合 RMSE < 5（eskf 口径）
    println!();
    let rp = g_eskf.rmse_rollpitch();
    let ok = !rp.is_nan() && rp < 5.0;
    println!(
        "  eskf Roll/Pitch 综合 RMSE: {:.2} deg",
        if rp.is_nan() { f64::NAN } else { rp }
    );
    println!(
        "  eskf Yaw RMSE (对照，不作 PASS 条件): {:.2} deg",
        g_eskf.rmse(2)
    );
    if !bias_ref.is_empty() {
        println!("  bias 参考帧: {}（参考换算 rad/s→deg/s 由人查对照）", bias_ref.len());
    }
    println!(
        "{}",
        if ok {
            "PASS (综合 RMSE < 5 deg)"
        } else {
            "FAIL (综合 RMSE >= 5 deg 或无对比帧)"
        }
    );

    ExitCode::SUCCESS
}
