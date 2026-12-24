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
    align_mag, align_truth, make_sample, parse_imu_line, parse_mag_line, parse_merged_line,
    parse_segments, quat_to_rpy, ImuFrame, PdbgExporter, ReplaySnapshot, SegStats, TruthFrame,
};
use std::env;
use std::fs::File;
use std::io::{BufRead, BufReader, BufWriter, Write};
use std::process::ExitCode;

const DEFAULT_SEGMENTS: &str = "0.5-2,4-37,40.5-42.1";

struct Opts {
    imu_path: String,
    att_path: Option<String>,
    bias_path: Option<String>,
    mag_path: Option<String>,
    input_pacer: bool,
    filter: FilterSel,
    csv_out: Option<String>,
    pdbg_out: Option<String>,
    pdbg_hz: f64,
    segments: String,
    warmup_s: f64,
    // 旧开关（透传 FilterConfig）
    no_adaptive_beta: bool,
    no_bias_adapt: bool,
    no_lpf: bool,
    bias_init: Option<Vec3>,
    beta_base: Option<f32>,
}

#[derive(Clone, Copy, PartialEq)]
enum FilterSel {
    Eskf,
    Madgwick,
    Both,
}

fn usage() -> String {
    "用法: pacer-replay <imu.csv> [attitude.csv] [bias.csv] [--mag <mag.csv>] \
     [--input px4|pacer] [--filter eskf|madgwick|both] [--csv out.csv] \
     [--pdbg out.log] [--pdbg-hz N] [--segments a-b,c-d,...] [--warmup S]"
        .into()
}

fn parse_opts() -> Result<Opts, String> {
    let args: Vec<String> = env::args().skip(1).collect();
    if args.is_empty() {
        return Err(usage());
    }
    let mut pos: Vec<String> = Vec::new();
    let mut mag_path = None;
    let mut input_pacer = false;
    let mut filter = FilterSel::Eskf;
    let mut csv_out = None;
    let mut pdbg_out = None;
    let mut pdbg_hz = 20.0;
    let mut segments = DEFAULT_SEGMENTS.to_string();
    let mut warmup_s = 2.0;
    let mut no_adaptive_beta = false;
    let mut no_bias_adapt = false;
    let mut no_lpf = false;
    let mut bias_init = None;
    let mut beta_base = None;

    let mut i = 0usize;
    while i < args.len() {
        match args[i].as_str() {
            "--mag" => {
                i += 1;
                mag_path = Some(args.get(i).cloned().ok_or("--mag 缺参数")?);
            }
            "--input" => {
                i += 1;
                let v = args.get(i).cloned().ok_or("--input 缺参数")?;
                match v.as_str() {
                    "px4" => input_pacer = false,
                    "pacer" => input_pacer = true,
                    _ => return Err(format!("--input 只支持 px4|pacer，得到 {}", v)),
                }
            }
            "--filter" => {
                i += 1;
                let v = args.get(i).cloned().ok_or("--filter 缺参数")?;
                filter = match v.as_str() {
                    "eskf" => FilterSel::Eskf,
                    "madgwick" => FilterSel::Madgwick,
                    "both" => FilterSel::Both,
                    _ => return Err(format!("--filter 只支持 eskf|madgwick|both，得到 {}", v)),
                };
            }
            "--csv" => {
                i += 1;
                csv_out = Some(args.get(i).cloned().ok_or("--csv 缺参数")?);
            }
            "--pdbg" => {
                i += 1;
                pdbg_out = Some(args.get(i).cloned().ok_or("--pdbg 缺参数")?);
            }
            "--pdbg-hz" => {
                i += 1;
                pdbg_hz = args
                    .get(i)
                    .cloned()
                    .ok_or("--pdbg-hz 缺参数")?
                    .parse()
                    .map_err(|_| "--pdbg-hz 非法")?;
            }
            "--segments" => {
                i += 1;
                segments = args.get(i).cloned().ok_or("--segments 缺参数")?;
            }
            "--warmup" => {
                i += 1;
                warmup_s = args
                    .get(i)
                    .cloned()
                    .ok_or("--warmup 缺参数")?
                    .parse()
                    .map_err(|_| "--warmup 非法")?;
            }
            "--no-adaptive-beta" => no_adaptive_beta = true,
            "--no-bias-adapt" => no_bias_adapt = true,
            "--no-lpf" => no_lpf = true,
            "--bias-init" => {
                i += 1;
                let v = args.get(i).cloned().ok_or("--bias-init 缺参数")?;
                let p: Vec<f32> = v.split(',').map(|s| s.parse().expect("--bias-init bx,by,bz")).collect();
                if p.len() != 3 {
                    return Err("--bias-init 要 bx,by,bz 三个值".into());
                }
                bias_init = Some(Vec3::new(p[0], p[1], p[2]));
            }
            "--beta-base" => {
                i += 1;
                beta_base = Some(
                    args.get(i)
                        .cloned()
                        .ok_or("--beta-base 缺参数")?
                        .parse()
                        .map_err(|_| "--beta-base 非法")?,
                );
            }
            other => {
                if other.starts_with('-') && other.len() > 1 {
                    return Err(format!("未知参数 {}", other));
                }
                pos.push(other.to_string());
            }
        }
        i += 1;
    }
    if pos.is_empty() {
        return Err(usage());
    }
    Ok(Opts {
        imu_path: pos[0].clone(),
        att_path: pos.get(1).cloned(),
        bias_path: pos.get(2).cloned(),
        mag_path,
        input_pacer,
        filter,
        csv_out,
        pdbg_out,
        pdbg_hz,
        segments,
        warmup_s,
        no_adaptive_beta,
        no_bias_adapt,
        no_lpf,
        bias_init,
        beta_base,
    })
}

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

/// 统计：全局 + 分段
fn compute_stats(
    snaps: &[(f64, ReplaySnapshot, Vec3)],
    truth: &[TruthFrame],
    warmup_us: f64,
    segments: &[(f64, f64)],
) -> (SegStats, Vec<((f64, f64), SegStats)>) {
    let mut global = SegStats::default();
    let mut segs: Vec<((f64, f64), SegStats)> = segments
        .iter()
        .map(|s| ((*s), SegStats::default()))
        .collect();
    for &(t, snap, _) in snaps {
        let Some(tf) = align_truth(truth, t) else { continue };
        if t < warmup_us {
            continue;
        }
        let est = [snap.roll, snap.pitch, snap.yaw];
        let ref_ = [tf.roll as f32, tf.pitch as f32, tf.yaw as f32];
        global.push(est, ref_, snap.mag_fused);
        for (range, st) in segs.iter_mut() {
            if t / 1e6 >= range.0 && t / 1e6 <= range.1 {
                st.push(est, ref_, snap.mag_fused);
            }
        }
    }
    (global, segs)
}

fn print_stats(name: &str, st: &SegStats) {
    println!("  [{}]", name);
    if st.n == 0 {
        println!("    无对比帧（真值缺失或全部落在 warmup 内）");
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
    let o = match parse_opts() {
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
    println!(
        "IMU 帧: {}, 时长 {:.1}s",
        frames.len(),
        (frames.last().unwrap().t_us - frames[0].t_us) / 1e6
    );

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

    let (g_eskf, s_eskf) = compute_stats(&eskf, &truth, warmup_us, &segments);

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
    print_stats("eskf", &g_eskf);
    if let Some(md) = &mad {
        let (g_mad, _) = compute_stats(md, &truth, warmup_us, &segments);
        print_stats("madgwick", &g_mad);
    }

    println!("  分段统计（{}）:", o.segments);
    for (range, st) in &s_eskf {
        print_stats(&format!("{:.1}-{:.1}s", range.0, range.1), st);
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
