//! #64：pacer-replay 库层——解析、真值对齐、统计与 `$PDBG` 导出。
//!
//! 拆出纯函数便于宿主单测；`main.rs` 只负责参数与打印。
//! 行号基准 `86fdd69`（issue #64 修改方案）。

use pacer_core::dbg_frame::{preview_mix, PdbgFrame};
use pacer_core::imu_types::{ImuSample, Vec3};
use pacer_core::mixer::Mixer;
use pacer_core::quad_mixer::QuadMixer;

pub const DEFAULT_SEGMENTS: &str = "0.5-2,4-37,40.5-42.1";

pub fn usage() -> String {
    "用法: pacer-replay <imu.csv> [attitude.csv] [bias.csv] [--mag <mag.csv>] \
     [--input px4|pacer] [--filter eskf|madgwick|both] [--csv out.csv] \
     [--pdbg out.log] [--pdbg-hz N] [--segments a-b,c-d,...] [--warmup S]"
        .into()
}

pub struct Opts {
    pub imu_path: String,
    pub att_path: Option<String>,
    pub bias_path: Option<String>,
    pub mag_path: Option<String>,
    pub input_pacer: bool,
    pub filter: FilterSel,
    pub csv_out: Option<String>,
    pub pdbg_out: Option<String>,
    pub pdbg_hz: f64,
    pub segments: String,
    pub warmup_s: f64,
    // 旧开关（透传 FilterConfig）
    pub no_adaptive_beta: bool,
    pub no_bias_adapt: bool,
    pub no_lpf: bool,
    pub bias_init: Option<Vec3>,
    pub beta_base: Option<f32>,
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum FilterSel {
    Eskf,
    Madgwick,
    Both,
}

/// 参数解析（接收程序名之后的参数，便于宿主单测覆盖默认/各取值/旧位置参数）
pub fn parse_opts<I: IntoIterator<Item = String>>(args: I) -> Result<Opts, String> {
    let args: Vec<String> = args.into_iter().collect();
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

/// IMU 一帧（已换算到 pacer 约定：accel m/s² 重力指示向量、gyro deg/s）
#[derive(Debug, Clone, Copy)]
pub struct ImuFrame {
    pub t_us: f64,
    pub accel: Vec3,
    pub gyro_dps: Vec3,
    /// 磁力计（LSB）；None = 该拍无有效磁数据
    pub mag: Option<Vec3>,
}

/// 真值一帧（度）
#[derive(Debug, Clone, Copy)]
pub struct TruthFrame {
    pub t_us: f64,
    pub roll: f64,
    pub pitch: f64,
    pub yaw: f64,
}

/// 解析一行 IMU CSV: t_us,ax,ay,az,gx,gy,gz
/// px4 模式返回原始（FRD 比力 + rad/s）；pacer 模式已经是 pacer 约定。
pub fn parse_imu_line(line: &str) -> Option<(f64, [f64; 3], [f64; 3])> {
    let f: Vec<&str> = line.split(',').collect();
    if f.len() < 7 || f[0] == "t_us" {
        return None;
    }
    let t = f[0].parse().ok()?;
    let a = [f[1].parse().ok()?, f[2].parse().ok()?, f[3].parse().ok()?];
    let g = [f[4].parse().ok()?, f[5].parse().ok()?, f[6].parse().ok()?];
    Some((t, a, g))
}

/// 解析 13 列合并 CSV 行：t_us,ax..gz,mx,my,mz,px4_roll,px4_pitch,px4_yaw
/// pacer 约定（accel m/s² 重力指示向量、gyro deg/s、mag LSB、真值度）。
pub fn parse_merged_line(line: &str) -> Option<(f64, [f64; 3], [f64; 3], [f64; 3], [f64; 3])> {
    let f: Vec<&str> = line.split(',').collect();
    if f.len() < 13 || f[0] == "t_us" {
        return None;
    }
    let t = f[0].parse().ok()?;
    let a = [f[1].parse().ok()?, f[2].parse().ok()?, f[3].parse().ok()?];
    let g = [f[4].parse().ok()?, f[5].parse().ok()?, f[6].parse().ok()?];
    let m = [f[7].parse().ok()?, f[8].parse().ok()?, f[9].parse().ok()?];
    let rpy = [f[10].parse().ok()?, f[11].parse().ok()?, f[12].parse().ok()?];
    Some((t, a, g, m, rpy))
}

/// 解析磁力计 CSV 行：t_us,mx,my,mz（LSB）
pub fn parse_mag_line(line: &str) -> Option<(f64, [f64; 3])> {
    let f: Vec<&str> = line.split(',').collect();
    if f.len() < 4 || f[0] == "t_us" {
        return None;
    }
    Some((
        f[0].parse().ok()?,
        [f[1].parse().ok()?, f[2].parse().ok()?, f[3].parse().ok()?],
    ))
}

/// 四元数 (w,x,y,z) → roll/pitch/yaw（deg），FRD ZYX Euler
pub fn quat_to_rpy(qw: f64, qx: f64, qy: f64, qz: f64) -> (f64, f64, f64) {
    let roll = (2.0 * (qw * qx + qy * qz)).atan2(1.0 - 2.0 * (qx * qx + qy * qy));
    let sinp = (2.0 * (qw * qy - qz * qx)).clamp(-1.0, 1.0);
    let pitch = sinp.asin();
    let yaw = (2.0 * (qw * qz + qx * qy)).atan2(1.0 - 2.0 * (qy * qy + qz * qz));
    (roll.to_degrees(), pitch.to_degrees(), yaw.to_degrees())
}

/// 误差归一到 (−180°, 180°]——Yaw 的 ±180° 跨越必须处理
pub fn wrap_deg(d: f64) -> f64 {
    let mut d = d % 360.0;
    if d <= -180.0 {
        d += 360.0;
    } else if d > 180.0 {
        d -= 360.0;
    }
    d
}

/// 磁对齐：取 `t_us <= 当前时刻` 的最新一条；尚无记录 → None
/// 不做过期置零：PX4 vehicle_magnetometer 中位间隔约 128ms，20ms 门限会把磁全部丢掉，
/// 与产品侧 `export_px4.py` 合并 CSV 的取法保持一致。
pub fn align_mag(mag: &[(f64, [f64; 3])], t_us: f64) -> Option<Vec3> {
    // mag 按 t_us 升序；找最后一个 <= t_us
    let idx = mag.partition_point(|(t, _)| *t <= t_us);
    if idx == 0 {
        return None;
    }
    let (_, m) = &mag[idx - 1];
    Some(Vec3::new(m[0] as f32, m[1] as f32, m[2] as f32))
}

/// 真值对齐：取 `t_us <= 当前时刻` 的最新一条，时间差 >= 50ms 不计入统计（返回 None）
pub fn align_truth(truth: &[TruthFrame], t_us: f64) -> Option<TruthFrame> {
    let idx = truth.partition_point(|f| f.t_us <= t_us);
    if idx == 0 {
        return None;
    }
    let f = truth[idx - 1];
    if (t_us - f.t_us).abs() >= 50_000.0 {
        return None;
    }
    Some(f)
}

/// 单个统计段的累计器
#[derive(Debug, Default, Clone)]
pub struct SegStats {
    pub n: u64,
    /// 误差平方和：roll / pitch / yaw
    pub sq: [f64; 3],
    /// 误差绝对值最大：roll / pitch / yaw
    pub max_abs: [f64; 3],
    /// 误差和（均值用）：roll / pitch / yaw
    pub sum: [f64; 3],
    /// 估计值和：roll / pitch / yaw
    pub sum_est: [f64; 3],
    /// 真值和：roll / pitch / yaw
    pub sum_ref: [f64; 3],
    /// 磁融合为真的帧数 / 对比帧数（占比分母与 n 相同）
    pub mag_fused: u64,
}

impl SegStats {
    pub fn push(&mut self, est: [f32; 3], ref_: [f32; 3], fused: bool) {
        let e = [
            wrap_deg(est[0] as f64 - ref_[0] as f64),
            wrap_deg(est[1] as f64 - ref_[1] as f64),
            wrap_deg(est[2] as f64 - ref_[2] as f64),
        ];
        for i in 0..3 {
            self.sq[i] += e[i] * e[i];
            self.max_abs[i] = self.max_abs[i].max(e[i].abs());
            self.sum[i] += e[i];
            self.sum_est[i] += est[i] as f64;
            self.sum_ref[i] += ref_[i] as f64;
        }
        if fused {
            self.mag_fused += 1;
        }
        self.n += 1;
    }

    pub fn rmse(&self, axis: usize) -> f64 {
        if self.n == 0 {
            return f64::NAN;
        }
        (self.sq[axis] / self.n as f64).sqrt()
    }

    pub fn mean_err(&self, axis: usize) -> f64 {
        if self.n == 0 {
            return f64::NAN;
        }
        self.sum[axis] / self.n as f64
    }

    pub fn mean_est(&self, axis: usize) -> f64 {
        if self.n == 0 {
            return f64::NAN;
        }
        self.sum_est[axis] / self.n as f64
    }

    pub fn mean_ref(&self, axis: usize) -> f64 {
        if self.n == 0 {
            return f64::NAN;
        }
        self.sum_ref[axis] / self.n as f64
    }

    /// roll/pitch 综合 RMSE（PASS 判定口径）
    pub fn rmse_rollpitch(&self) -> f64 {
        if self.n == 0 {
            return f64::NAN;
        }
        ((self.sq[0] + self.sq[1]) / self.n as f64).sqrt()
    }
}

/// `--segments a-b,c-d` 解析；非法段报错文本
pub fn parse_segments(s: &str) -> Result<Vec<(f64, f64)>, String> {
    let mut out = Vec::new();
    for part in s.split(',') {
        let part = part.trim();
        if part.is_empty() {
            continue;
        }
        let (a, b) = part.split_once('-').ok_or_else(|| format!("段格式错（要 a-b）: {}", part))?;
        let a: f64 = a.trim().parse().map_err(|_| format!("段起点非法: {}", a))?;
        let b: f64 = b.trim().parse().map_err(|_| format!("段终点非法: {}", b))?;
        if b < a {
            return Err(format!("段终点小于起点: {}", part));
        }
        out.push((a, b));
    }
    if out.is_empty() {
        return Err("至少要一个段".into());
    }
    Ok(out)
}

/// `--pdbg` 导出器：按 `--pdbg-hz`（默认 20）节流，seq 连续，t_ms 相对首帧
pub struct PdbgExporter {
    hover_throttle: f32,
    period_us: f64,
    last_t_us: Option<f64>,
    seq: u32,
    t0_us: Option<f64>,
}

impl PdbgExporter {
    pub fn new(hz: f64) -> Self {
        Self {
            hover_throttle: QuadMixer::default().hover_throttle(),
            period_us: 1e6 / hz,
            last_t_us: None,
            seq: 0,
            t0_us: None,
        }
    }

    /// 生成一行 `$PDBG`（若未到帧间隔则返回 None）。
    /// `state = 0`（Disarmed），out=[0;4]，mix=preview_mix（未解锁安全预览）。
    pub fn make_line(&mut self, t_us: f64, roll: f32, pitch: f32, yaw: f32) -> Option<String> {
        if let Some(last) = self.last_t_us {
            if t_us - last < self.period_us {
                return None;
            }
        }
        self.last_t_us = Some(t_us);
        let t0 = *self.t0_us.get_or_insert(t_us);
        let t_ms = ((t_us - t0) / 1e3) as u32;
        let frame = PdbgFrame {
            seq: self.seq,
            t_ms,
            state: 0,
            roll,
            pitch,
            yaw,
            out: [0.0; 4],
            mix: preview_mix(self.hover_throttle, roll.to_radians(), pitch.to_radians(), 0.0),
        };
        self.seq += 1;
        // format_line 含首尾 \r\n（串口语义）；文件导出按干净行写，
        // 每行可直接过 parse_pdbg_line，viewer 回放也兼容。
        let line = frame.format_line();
        Some(
            String::from(line.as_str())
                .trim_matches(|c| c == '\r' || c == '\n')
                .to_string(),
        )
    }
}

/// 回放一帧的输出快照（统计与导出共用）
#[derive(Debug, Clone, Copy)]
pub struct ReplaySnapshot {
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
    pub mag_fused: bool,
}

/// 统计：全局（跳过 warmup）+ 分段（相对首帧时间，不受 warmup 过滤）
///
/// `t0_us` 为输入首帧时间戳：CSV 可能是绝对时间戳（如 pyulog 原始 µs），
/// 分段与 warmup 一律按相对首帧时间计算；`$PDBG` 的 t_ms 同样相对首帧。
pub fn compute_stats(
    snaps: &[(f64, ReplaySnapshot, Vec3)],
    truth: &[TruthFrame],
    t0_us: f64,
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
        let rel_s = (t - t0_us) / 1e6;
        if t - t0_us >= warmup_us {
            let est = [snap.roll, snap.pitch, snap.yaw];
            let ref_ = [tf.roll as f32, tf.pitch as f32, tf.yaw as f32];
            global.push(est, ref_, snap.mag_fused);
        }
        for (range, st) in segs.iter_mut() {
            if rel_s >= range.0 && rel_s <= range.1 {
                st.push(
                    [snap.roll, snap.pitch, snap.yaw],
                    [tf.roll as f32, tf.pitch as f32, tf.yaw as f32],
                    snap.mag_fused,
                );
            }
        }
    }
    (global, segs)
}

/// 组装一帧 ImuSample（供 init_with_accel / update 用）
pub fn make_sample(fr: &ImuFrame, t_us: f64) -> ImuSample {
    ImuSample {
        accel: fr.accel,
        gyro: fr.gyro_dps,
        mag: fr.mag.unwrap_or(Vec3::ZERO),
        temperature: 25.0,
        timestamp_us: t_us as u64,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn v(x: f32, y: f32, z: f32) -> Vec3 {
        Vec3::new(x, y, z)
    }

    fn args(items: &[&str]) -> Vec<String> {
        items.iter().map(|s| s.to_string()).collect()
    }

    #[test]
    fn parse_opts_default_eskf_and_positional() {
        let o = parse_opts(args(&["imu.csv"])).unwrap();
        assert_eq!(o.filter, FilterSel::Eskf);
        assert_eq!(o.imu_path, "imu.csv");
        assert_eq!(o.att_path, None);
        assert_eq!(o.bias_path, None);
        assert!(!o.input_pacer);
        assert_eq!(o.warmup_s, 2.0);
        assert_eq!(o.segments, DEFAULT_SEGMENTS);
        assert_eq!(o.pdbg_hz, 20.0);
        // 旧位置参数 + --csv 保持兼容
        let o = parse_opts(args(&[
            "imu.csv", "att.csv", "bias.csv", "--csv", "out.csv",
            "--no-adaptive-beta", "--no-bias-adapt", "--no-lpf",
            "--bias-init", "0.1,0.2,0.3", "--beta-base", "0.5",
        ]))
        .unwrap();
        assert_eq!(o.imu_path, "imu.csv");
        assert_eq!(o.att_path.as_deref(), Some("att.csv"));
        assert_eq!(o.bias_path.as_deref(), Some("bias.csv"));
        assert_eq!(o.csv_out.as_deref(), Some("out.csv"));
        assert!(o.no_adaptive_beta && o.no_bias_adapt && o.no_lpf);
        assert_eq!(o.bias_init, Some(v(0.1, 0.2, 0.3)));
        assert_eq!(o.beta_base, Some(0.5));
    }

    #[test]
    fn parse_opts_filter_variants_and_unknown() {
        for (name, want) in [
            ("eskf", FilterSel::Eskf),
            ("madgwick", FilterSel::Madgwick),
            ("both", FilterSel::Both),
        ] {
            let o = parse_opts(args(&["imu.csv", "--filter", name])).unwrap();
            assert_eq!(o.filter, want);
        }
        assert!(parse_opts(args(&["imu.csv", "--filter", "unknown"])).is_err());
        assert!(parse_opts(args(&["--filter", "eskf"])).is_err());
        assert!(parse_opts(args(&[])).is_err());
        assert!(parse_opts(args(&["imu.csv", "--unknown-flag"])).is_err());
    }

    #[test]
    fn compute_stats_relative_time_and_warmup_scope() {
        // 模拟绝对时间戳首帧 t0 = 350202（产品侧合并 CSV），warmup=2s，
        // 分段 0.5-2 / 4-37 / 40.5-42.1。
        let t0 = 350_202.0;
        let snaps: Vec<(f64, ReplaySnapshot, Vec3)> = [0.0, 1.0, 3.0, 5.0, 41.0]
            .iter()
            .map(|&rel| {
                (
                    t0 + rel * 1e6,
                    ReplaySnapshot { roll: 1.0, pitch: 2.0, yaw: 3.0, mag_fused: true },
                    Vec3::ZERO,
                )
            })
            .collect();
        let truth = snaps
            .iter()
            .map(|&(t, _, _)| TruthFrame { t_us: t, roll: 1.0, pitch: 2.0, yaw: 3.0 })
            .collect::<Vec<_>>();
        let segs = [(0.5, 2.0), (4.0, 37.0), (40.5, 42.1)];
        let (g, s) = compute_stats(&snaps, &truth, t0, 2.0 * 1e6, &segs);
        // 全局跳过前 2s：只剩 3.0 / 5.0 / 41.0
        assert_eq!(g.n, 3);
        // 分段不受 warmup 过滤，按相对首帧时间
        assert_eq!(s[0].1.n, 1); // 1.0s 落在 0.5-2（warmup 不排除分段）
        assert_eq!(s[1].1.n, 1); // 5.0s 落在 4-37
        assert_eq!(s[2].1.n, 1); // 41.0s 落在 40.5-42.1
        assert_eq!(s[2].1.mag_fused, 1);
    }

    #[test]
    fn parse_imu_and_header_skip() {
        assert!(parse_imu_line("t_us,ax,ay,az,gx,gy,gz").is_none());
        let (t, a, g) = parse_imu_line("1000,1,2,3,0.1,0.2,0.3").unwrap();
        assert_eq!(t, 1000.0);
        assert_eq!(a, [1.0, 2.0, 3.0]);
        assert_eq!(g, [0.1, 0.2, 0.3]);
        // 列数不足
        assert!(parse_imu_line("1000,1,2,3").is_none());
    }

    #[test]
    fn parse_merged_line_13_cols() {
        let line = "100,0,0,9.81,0,0,0,30,20,10,1.5,-2.5,90";
        let (t, a, g, m, rpy) = parse_merged_line(line).unwrap();
        assert_eq!(t, 100.0);
        assert_eq!(a, [0.0, 0.0, 9.81]);
        assert_eq!(g, [0.0, 0.0, 0.0]);
        assert_eq!(m, [30.0, 20.0, 10.0]);
        assert_eq!(rpy, [1.5, -2.5, 90.0]);
        // 表头与缺列跳过
        assert!(parse_merged_line("t_us,ax,ay,az,gx,gy,gz,mx,my,mz,r,p,y").is_none());
        assert!(parse_merged_line("100,0,0,9.81,0,0,0,30,20,10,1.5,-2.5").is_none());
    }

    #[test]
    fn quat_yaw_90deg() {
        // 绕 Z 转 90°：q = (cos45, 0, 0, sin45)
        let s = (std::f64::consts::PI / 4.0).sqrt() / std::f64::consts::SQRT_2 * 2.0f64.sqrt();
        let _ = s;
        let (r, p, y) = quat_to_rpy(
            (std::f64::consts::FRAC_PI_4).cos(),
            0.0,
            0.0,
            (std::f64::consts::FRAC_PI_4).sin(),
        );
        assert!((r - 0.0).abs() < 1e-9);
        assert!((p - 0.0).abs() < 1e-9);
        assert!((y - 90.0).abs() < 1e-9);
    }

    #[test]
    fn wrap_deg_crosses_180() {
        // 估计 179°、真值 −179° → 误差 −2°（不是 358°）
        assert!((wrap_deg(179.0 - (-179.0)) - (-2.0)).abs() < 1e-9);
        assert!((wrap_deg(-179.0 - 179.0) - 2.0).abs() < 1e-9);
        assert!((wrap_deg(1.0 - 1.0)).abs() < 1e-9);
        assert!((wrap_deg(181.0) - (-179.0)).abs() < 1e-9);
        assert!((wrap_deg(-181.0) - 179.0).abs() < 1e-9);
    }

    #[test]
    fn align_mag_latest_no_expiry() {
        let mag = vec![
            (0.0, [10.0, 20.0, 30.0]),
            (100_000.0, [40.0, 50.0, 60.0]),
        ];
        // 尚无记录
        assert!(align_mag(&mag, 50_000.0 - 1.0).is_none());
        // 取 <= 当前时刻的最新一条
        let m = align_mag(&mag, 100_000.0).unwrap();
        assert_eq!(m, v(40.0, 50.0, 60.0));
        // 99_999 时最新 <=t 的是 t=0 那条（100ms 前），仍保持最新值不做 20ms 过期置零
        assert_eq!(align_mag(&mag, 99_999.0).unwrap(), v(10.0, 20.0, 30.0));
        // 130ms 后仍保持最新磁记录（PX4 磁力计间隔 ~128ms）
        assert_eq!(align_mag(&mag, 230_000.0).unwrap(), v(40.0, 50.0, 60.0));
    }

    #[test]
    fn align_truth_50ms_gate() {
        let truth = vec![TruthFrame { t_us: 100_000.0, roll: 1.0, pitch: 2.0, yaw: 3.0 }];
        assert!(align_truth(&truth, 100_000.0 - 1.0).is_none());
        assert!(align_truth(&truth, 150_000.0).is_none()); // >= 50ms 不计
        let f = align_truth(&truth, 149_999.0).unwrap();
        assert_eq!(f.yaw, 3.0);
    }

    #[test]
    fn parse_segments_ok_and_errors() {
        let segs = parse_segments("0.5-2,4-37,40.5-42.1").unwrap();
        assert_eq!(segs, vec![(0.5, 2.0), (4.0, 37.0), (40.5, 42.1)]);
        assert!(parse_segments("").is_err());
        assert!(parse_segments("4-2").is_err());
        assert!(parse_segments("abc").is_err());
        assert!(parse_segments("1-x").is_err());
    }

    #[test]
    fn segstats_rmse_and_wrap() {
        let mut st = SegStats::default();
        // est 179, ref -179 → 误差 -2
        st.push([179.0, 0.0, 0.0], [-179.0, 0.0, 0.0], true);
        st.push([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], false);
        assert_eq!(st.n, 2);
        assert_eq!(st.mag_fused, 1);
        // roll: |−2| 与 0 → RMSE = sqrt((4+0)/2)=1.414
        assert!((st.rmse(0) - (2.0f64).sqrt()).abs() < 1e-9);
        // roll 误差 -2、pitch 0 → 综合 RMSE = sqrt((4+0)/2)=1.414
        assert!((st.rmse_rollpitch() - (2.0f64).sqrt()).abs() < 1e-9);
        assert!((st.mean_est(0) - 89.5).abs() < 1e-9);
    }

    #[test]
    fn pdbg_exporter_rate_seq_and_checksum() {
        let mut ex = PdbgExporter::new(20.0); // 50ms 周期
        // 第一帧立即出
        let l0 = ex.make_line(0.0, 1.0, -2.0, 90.0).unwrap();
        assert!(l0.contains("$PDBG,0,0,0,1.0,-2.0,90.0,"));
        // 49ms 后不出（< 50ms）
        assert!(ex.make_line(49_000.0, 0.0, 0.0, 0.0).is_none());
        // 50ms 到了，seq=1
        let l1 = ex.make_line(50_000.0, 0.0, 0.0, 0.0).unwrap();
        assert!(l1.contains("$PDBG,1,50,0,"));
        // 每行经 parse_pdbg_line 校验通过
        for line in [l0, l1] {
            let (body, ok) = pacer_core::dbg_frame::parse_pdbg_line(&line).expect("行应可解析");
            assert!(ok, "校验和应通过: {}", body);
        }
    }

    #[test]
    fn pdbg_exporter_t_ms_relative_to_first_frame() {
        let mut ex = PdbgExporter::new(20.0);
        let _ = ex.make_line(1_000_000.0, 0.0, 0.0, 0.0).unwrap();
        let line = ex.make_line(1_050_000.0, 0.0, 0.0, 0.0).unwrap();
        // t_ms 相对首帧 = 50
        assert!(line.contains("$PDBG,1,50,0,"), "line={}", line);
    }

    #[test]
    fn end_to_end_static_yaw_converges_eskf() {
        // 合成 9 轴：静止、航向 90°。机体磁样本 = R(q)ᵀ·ref，
        // 世界参考取地磁（北向 30µT + 下倾 40µT）→ 机体系 my = -30（NEU/前右下…按 pacer 约定
        // 实测校准：给 mag=(0,-30,40) 应解出 yaw≈90°（倾斜补偿罗盘 atan2(-my,mx)）。
        use pacer_core::filter::{Filter, FilterConfig};
        let mut filt = Filter::new({
            let mut cfg = FilterConfig::default();
            cfg.kind = pacer_core::filter::FilterType::Kalman;
            cfg
        });
        // 磁质量门输入是 LSB（ut_per_lsb=0.15）：50µT 模长 → ~333LSB。
        // 方向 = 世界 (0,-0.6,0.8)（北向水平分量 -0.6、垂直 0.8），
        // 机体静止时倾斜补偿罗盘 atan2(-my,mx) = atan2(0.6k,0) = 90°。
        let base = [0.0f32, -200.0, 266.7];
        let first = ImuSample {
            accel: v(0.0, 0.0, 9.81),
            gyro: v(0.0, 0.0, 0.0),
            mag: v(base[0], base[1], base[2]),
            temperature: 25.0,
            timestamp_us: 0,
        };
        filt.init_with_accel(&first);
        let dt = 0.0025f32; // 400Hz
        let mut last_yaw = 0.0f32;
        let mut fused_any = false;
        for k in 0..20_000u32 {
            // 10s；小抖动防 Stuck 防护
            let j = ((k % 17) as f32 - 8.0) * 0.1;
            let s = ImuSample {
                accel: v(0.0, 0.0, 9.81),
                gyro: v(0.0, 0.0, 0.0),
                mag: v(base[0] + j, base[1] + j * 0.5, base[2]),
                temperature: 25.0,
                timestamp_us: (k as u64 + 1) * 2500,
            };
            let att = filt.update(&s, dt);
            last_yaw = att.yaw;
            fused_any |= filt.mag_fused();
        }
        assert!(fused_any, "磁应参与融合");
        // 收敛到 90° ±2°
        let err = wrap_deg(last_yaw as f64 - 90.0).abs();
        assert!(err < 2.0, "yaw={} err={}", last_yaw, err);
    }
}
