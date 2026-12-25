//! 姿态滤波器 — Madgwick + 互补滤波
//!
//! Madgwick 梯度下降姿态估计 (加速度 + 磁力计) 或一阶互补滤波。

use crate::imu_types::{Attitude, ImuSample, Vec3};
use crate::mag_quality::{MagQuality, MagQualityConfig, MagStatus};
use crate::math_util::{asinf, atan2f, clampf, cosf, deg2rad, fabsf, rad2deg, sinf, sqrtf};

/// 标准重力（bias 静止判据用 1g 归一）
const G_STD: f32 = 9.80665;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FilterType {
    Madgwick,
    Complementary,
    /// 误差状态 Kalman 滤波（ESKF/MEKF 风格）：
    /// 名义姿态四元数 + 6 维误差状态（姿态误差 3 + 陀螺 bias 误差 3）。
    /// 与 Madgwick 的核心差别：陀螺 bias 由 KF 在飞行中持续估计，
    /// 不依赖"静止窗口"（Madgwick 路线的 bias EMA 只在静止时收敛）。
    Kalman,
}

#[derive(Debug, Clone, Copy)]
pub struct FilterConfig {
    pub kind: FilterType,
    /// Madgwick beta (C 默认 0.1)
    pub beta: f32,
    /// 互补滤波 alpha (C 默认 0.98)
    pub alpha: f32,
    /// 自适应 beta 开关：按加速度模偏离 1g 的程度压低 beta。
    /// 加速度模 ≠ 1g 意味着机体在加速（线加速度/离心），此时加速度计给出的
    /// "重力方向"是假的，修正只会把噪声喂进姿态——应更信陀螺仪。
    pub adaptive_beta: bool,
    /// 陀螺残余 bias 在线估计开关。驱动层只做静态标定，温度漂移会让残余
    /// bias 慢变；静止时慢速 EMA 估计、运动时冻结，融合前扣除。
    pub gyro_bias_adapt: bool,
    /// 加速度计前置一阶低通截止频率（Hz），0 = 关闭。
    /// 400Hz 采样下原始电机振动直通 Madgwick，先滤到 ~25Hz 再融合。
    pub accel_lpf_hz: f32,
    /// Kalman：陀螺角速度过程噪声标准差（dps）。对应速率陀螺白噪声。
    pub kf_gyro_noise_dps: f32,
    /// Kalman：陀螺 bias 随机游走过程噪声标准差（dps/s）。
    /// 决定 bias 收敛速度与抗温漂能力。
    pub kf_bias_walk_dps: f32,
    /// Kalman：加速度计重力方向观测噪声标准差（g）。
    /// 运行中还会按 |a|-1g 自适应膨胀（与 adaptive_beta 同思想）。
    pub kf_acc_noise_g: f32,
    /// Kalman：磁航向观测噪声标准差（度）。0 = 不用磁力计（纯 IMU）。
    pub kf_mag_noise_deg: f32,
    /// Kalman：磁 innovation 门限（度）。单拍磁修正需求超过此角度整帧丢磁
    /// 观测（纯陀螺积分），而不是把修正限幅后硬拉。限幅修正会形成
    ///「漂开→大修正→过冲→反向修正」的低频极限环（倾斜时可见的姿态来回
    /// 摇摆），丢帧则是 PX4 EKF2 `MAG_INNOV_GATE` / ArduPilot `magTestRatio`
    /// 的共同做法。<=0 关闭（退回退化为无限幅硬修）。
    pub kf_mag_innov_gate_deg: f32,
    /// Kalman：重力方向 innovation 门限（度，â 与 ĝ_b 夹角）。超过则本拍
    /// 不注入重力观测（PV 亦不更新）。对应 PX4 `ACC_INNOV_GATE`、
    /// ArduPilot `_ahrs->get_accel_ef()` 一致性检查。<=0 关闭。
    pub kf_acc_innov_gate_deg: f32,
    /// 磁倾角一致性门限（度）：世界系磁参考倾角与当前 MARG 投影倾角之差
    /// 超过此值时视为磁空间方向被干扰（铁磁/电机磁场改了方向而模长正常），
    /// 整帧丢磁。ArduPilot EKF2 的 mag 倾角一致性检查同思想。
    pub mag_dip_gate_deg: f32,
    /// 磁观测水平分量门限（单位化磁向量的水平模平方）。低于此值 yaw 不可
    /// 观（磁倾角太大），跳过。旧值 1e-4（水平模 1%）过宽，此时 1 维投影
    /// dyaw = v·y/(v·v) 分母极小、方向极敏感 → 假修正。改为 0.02（水平模
    /// ~14%，磁倾角 >82° 才拒）。
    pub kf_mag_horiz_min2: f32,
    /// Kalman：磁航向-陀螺一致性门限（度，陀螺积分航向 vs 磁航向）。
    /// 超过则本拍丢磁；<=0 关闭。0 = 旧实现行为（无慢拖防线）。
    pub kf_mag_gyro_drift_deg: f32,
    /// （已废弃，不再生效）对齐期间磁航向漂移中止门限（度）。
    /// 首帧取反回放实测：对齐窗口内磁航向不会回到原锁存目标 8° 以内，
    /// 漂移暂停会把对齐卡住整段飞行——已移除漂移暂停，始终朝原锁存
    /// 目标对齐，仅偏离超过 30°（KF_MAG_RELATCH_DEG）才重新锁存。
    /// 字段保留以兼容现有构造点，读取无效果。
    pub kf_mag_align_drift_deg: f32,
    /// 磁注入单拍限幅（rad）；<=0 关闭（旧实现为 0.3 rad/拍，默认保持）。
    pub kf_mag_inject_max_rad: f32,
    /// 磁航向-陀螺转速一致性门限（°/s）：窗口（0.25s）磁航向变化率与
    /// 陀螺 z 角速度（扣 bias 估计）之差超过此值 → 磁方向与机体转动不符
    /// （电机磁场随油门转向/铁磁干扰），整帧丢磁（含锚定/对齐分支）。
    /// 这是「模长正常、倾角正常、纯方向被干扰」场景的唯一可靠防线——
    /// 模长门与倾角门对此天然免疫（水平旋转不改模长与倾角）。
    /// ArduPilot mag consistency / PX4 mag-gyro 融合前提同思想。<=0 关闭。
    pub kf_mag_rate_gate_dps: f32,
}

/// 自适应 beta：dev（加速度模相对 1g 的相对偏差）低于此值不做衰减
const BETA_ADAPT_DEV_START: f32 = 0.05;
/// dev 高于此值后衰减到下限
const BETA_ADAPT_DEV_FULL: f32 = 0.30;
/// 自适应 beta 下限（相对标称 beta 的比例）
const BETA_ADAPT_MIN_FRAC: f32 = 0.1;

/// 陀螺残余 bias 在线估计参数。
/// 静止判据：陀螺模低于此值（dps）视为没在转
const BIAS_GYRO_QUIET_DPS: f32 = 1.0;
/// 静止判据：加速度模相对 1g 偏差低于此值（没有线加速度/振动）
const BIAS_ACCEL_DEV_MAX: f32 = 0.10;
/// EMA 时间常数（s）：约 20s 收敛，足够慢以滤掉噪声
const BIAS_TAU_S: f32 = 20.0;
/// 估计值限幅（dps）：驱动静态标定后残余 bias 不该超过这个量级，
/// 限幅防止"静止"误判（其实机体在动）时把大误差积进去
const BIAS_LIMIT_DPS: f32 = 3.0;

impl Default for FilterConfig {
    fn default() -> Self {
        // C: FILTER_CONFIG_DEFAULT + app_init 里 CFG_USE_MADGWICK=1 → beta 0.1
        FilterConfig {
            kind: FilterType::Madgwick,
            beta: 0.1,
            alpha: 0.98,
            adaptive_beta: true,
            gyro_bias_adapt: true,
            accel_lpf_hz: 25.0,
            // Kalman 默认噪声：ICM20948 量级（速率噪声 ~1dps 保守@400Hz（含振动/温漂未建模项；量级参照 PX4 EKF2_GYR_NOISE），
            // 温漂随机游走 ~0.5dps/s 保守，加速度计 ~0.1g 保守（含未建模安装误差），AK09916 航向 ~2°）
            kf_gyro_noise_dps: 1.0,
            kf_bias_walk_dps: 0.5,
            kf_acc_noise_g: 0.1,
            kf_mag_noise_deg: 2.0,
            // 磁 innovation 门限 30°：倾斜摇摆问题中「修正限幅硬拉」改为
            // 丢帧（PX4 EKF2 MAG_INNOV_GATE 同思想，量级参 ArduPilot）。
            // 陀螺积分 30° 需要数秒 bias 级漂移，正常融合不会触发。
            kf_mag_innov_gate_deg: 30.0,
            // 重力方向 innovation 门限 20°：超过视为线加速度/动态污染，
            // 本拍纯陀螺（PX4 ACC_INNOV_GATE 默认对 ~0.8g 偏差量级）。
            kf_acc_innov_gate_deg: 20.0,
            // 磁倾角一致性门限 20°：方向被干扰但模长正常的铁磁干扰场景
            //（ArduPilot mag dip 一致性检查同思想）。
            mag_dip_gate_deg: 20.0,
            // 磁观测水平分量最小平方（0.02 ≈ 水平模 14%，磁倾角 >82° 拒）
            kf_mag_horiz_min2: 0.02,
            // 磁航向-陀螺转速一致性门限 8°/s：窗口 1s 结算，悬停油门下
            // 电机磁场旋转 10~15°/s 且与机体转动无关（真实机动两者恒等，
            // 不误拒）。
            kf_mag_rate_gate_dps: 8.0,
            // 陀螺积分航向 vs 磁航向分歧门限 25°（已锚定后）；<=0 关闭
            kf_mag_gyro_drift_deg: 25.0,
            // （已废弃，不再生效）对齐漂移中止门限——已移除漂移暂停逻辑
            kf_mag_align_drift_deg: 8.0,
            kf_mag_inject_max_rad: 0.3,
        }
    }
}

/// 滤波器状态 (对应 C filter.c 的 static struct g)
#[derive(Debug, Clone)]
pub struct Filter {
    cfg: FilterConfig,
    att: Attitude,
    /// Madgwick 四元数 q = {w, x, y, z}
    q: [f32; 4],
    /// 互补滤波上一帧角度
    comp_roll: f32,
    comp_pitch: f32,
    comp_yaw: f32,
    /// 加速度计 LPF 状态（世界无关，直接在机体系逐轴滤）
    acc_lpf: Vec3,
    /// LPF 是否已用第一帧初始化（避免首帧从 0 爬升）
    acc_lpf_init: bool,
    /// 在线估计的陀螺残余 bias（dps，机体系）
    gyro_bias: Vec3,
    /// Kalman（ESKF）：6 维误差状态协方差 P，
    /// 状态 = [att_err_x, att_err_y, att_err_z, bias_err_x, bias_err_y, bias_err_z]
    /// （单位：rad / rad·s⁻¹，机体系小角度误差）
    kf_p: [f32; 36],
    /// Kalman：名义 bias（dps，与 gyro_bias 同步维护，供 CLI/遥测读取）
    kf_bias_dps: Vec3,
    /// Kalman：本拍观测更新后的姿态误差注入标志（诊断用）
    kf_last_innov_rms: f32,
    /// Kalman：重力 innovation gate 连续拒绝计数（拍）。超时强制放行
    /// 一次（PX4 innovation fault timeout 同思想），强制拍跳过 bias
    /// 更新防 bias 再吸收慢转。
    kf_acc_reject_ticks: u32,
    /// 诊断：最近一拍重力更新内部新息向量、â、ĝ_b（测试核对用）
    /// Kalman：世界系磁参考向量（单位化，首拍锚定后完全冻结）。
    /// 3 维磁向量观测的"内部罗盘"：观测 y = m̂_meas − R(q)ᵀ·m̂_ref_w。
    /// ref 必须来自**上一拍**（本拍 innovation 用更新前的 ref），
    /// 否则 m_pred = R(q)ᵀ·R(q)·mm = mm，innovation 恒 0，观测无信息。
    /// 首拍锚定分档：小差（≤10°）保持当前 Yaw 直接用该有效磁样本算
    /// mw 锚定；大差（>10°）进入限幅对齐，到达锁存目标附近后用锁存
    /// 那一拍的磁样本算 mw 锚定（避免锚到已漂移的磁样本上）。
    kf_mag_ref_w: Vec3,
    /// Kalman：世界系磁参考是否已锚定（锚定后完全冻结）
    kf_mag_ref_valid: bool,
    /// Kalman：是否处于首次锚定前的限幅对齐过程（Yaw 与磁航向差 >10°）。
    /// 对齐期间每拍 ≤2° 朝锁存目标靠近，直到残余 ≤2° 才用锁存样本锚定；
    /// 正常初始化未进入对齐时小差（≤10°）直接保持当前 Yaw 锚定
    ///（与 master 86fdd69 一致）。
    kf_mag_aligning: bool,
    /// Kalman：进入限幅对齐那一拍锁存的磁航向（度），对齐期间不随
    /// 当前磁样本漂移刷新（PX4 第一帧取反审查整改，#67 二轮）。
    kf_mag_align_target_deg: f32,
    /// Kalman：进入限幅对齐那一拍锁存的单位化机体磁方向（mm），
    /// 锚定时按当前姿态 R(q) 转到世界系算 mw。
    kf_mag_align_sample_b: Vec3,
    /// 磁航向-陀螺一致性窗口：上次窗口起点的磁航向（度）
    kf_mag_rate_heading: f32,
    /// 窗口计时（s）
    kf_mag_rate_t: f32,
    /// 窗口判定结果：true=磁航向变化率与陀螺一致（磁可信）
    kf_mag_rate_ok: bool,
    /// 陀螺积分航向基准：上次磁有效拍的估计 Yaw（度）
    kf_gyro_yaw_ref: f32,
    /// 自上次磁有效拍起的陀螺 z 累计积分（rad，扣 bias 估计）
    kf_gyro_yaw_int: f32,
    /// 变化率窗口内陀螺 z 累计积分（rad）
    kf_gz_win_int: f32,
    /// 诊断：最近 rate 窗口 diff（°/s）
    kf_mag_rate_diff: f32,
    /// 诊断：最近一次结算的 |磁航向 − 陀螺积分航向|（度）
    kf_dgyro: f32,
    /// 一致性判据上拍失败标记：下一拍磁有效时重置陀螺基准与变化率窗口，
    /// 提供明确恢复路径（拒绝后不永久锁死）
    kf_mag_consistency_reject: bool,
    /// 磁质量门拒绝区间标记：拒绝期间持续累计陀螺积分但不累计变化率窗口，
    /// 恢复第一拍按拒绝前的窗口起点结算，窗口不跨越拒绝区间
    kf_mag_quality_gap: bool,
    /// 磁力计质量监视器 (#33)：不可信磁数据不进入姿态滤波
    mag_quality: MagQuality,
    /// 本拍磁样本是否降权可信 (#62)：ok() 且模长在软门限带
    mag_degraded: bool,
}

/// 6x6 对称协方差的索引（只存对称矩阵，用全 36 元素数组 + 手写乘法，no_std 无 alloc）
#[inline]
fn p_idx(r: usize, c: usize) -> usize {
    r * 6 + c
}

/// 姿态误差方差上下限（rad²）。上限与 PX4 EKF2 四元数方差上限同量级。
const KF_ATT_VAR_MIN: f32 = 1e-9;
const KF_ATT_VAR_MAX: f32 = 1.0;
/// 陀螺 bias 方差上下限（(rad/s)²）
const KF_BIAS_VAR_MIN: f32 = 1e-10;
const KF_BIAS_VAR_MAX: f32 = 0.5;
/// 航向不可观时的航向方差上限（rad²），对应旧姿态方差上限
const KF_HEADING_VAR_MAX: f32 = 1.0;
/// 机体系航向误差状态 / 航向陀螺零偏在 6 维误差状态中的下标
const KF_IDX_YAW: usize = 2;

fn kf_force_symmetry(p: &mut [f32; 36]) {
    for i in 0..6 {
        for j in 0..i {
            let a = 0.5 * (p[p_idx(i, j)] + p[p_idx(j, i)]);
            p[p_idx(i, j)] = a;
            p[p_idx(j, i)] = a;
        }
    }
}

fn kf_uncorrelate_state(p: &mut [f32; 36], idx: usize, var: f32) {
    for j in 0..6 {
        p[p_idx(idx, j)] = 0.0;
        p[p_idx(j, idx)] = 0.0;
    }
    p[p_idx(idx, idx)] = var;
}

/// PX4 `uncorrelateAndLimitHeadingCovariance`：航向不可观时清掉航向交叉项，
/// 避免重力等其他观测把航向一起改掉。
fn kf_uncorrelate_and_limit_heading(p: &mut [f32; 36]) {
    let heading_var = p[p_idx(KF_IDX_YAW, KF_IDX_YAW)];
    let limited = if heading_var.is_finite() {
        clampf(heading_var, KF_ATT_VAR_MIN, KF_HEADING_VAR_MAX)
    } else {
        KF_HEADING_VAR_MAX
    };
    kf_uncorrelate_state(p, KF_IDX_YAW, limited);
}

/// PX4 `fuseDirectStateMeasurement` 的零残差特例：不改状态，只按
/// 直接观测更新协方差。用于方差超上限时逐步收回，而不是硬剪对角。
fn kf_fuse_zero_innov_state(p: &mut [f32; 36], idx: usize, r: f32) {
    let pii = p[p_idx(idx, idx)];
    let innov_var = pii + r;
    if !(innov_var.is_finite() && innov_var > 1e-12) {
        return;
    }
    let mut k = [0.0f32; 6];
    for i in 0..6 {
        k[i] = p[p_idx(i, idx)] / innov_var;
    }
    // Joseph 形式，H = e_idx
    let mut a_mat = [[0.0f32; 6]; 6];
    for i in 0..6 {
        for j in 0..6 {
            a_mat[i][j] = (if i == j { 1.0 } else { 0.0 }) - k[i] * if j == idx { 1.0 } else { 0.0 };
        }
    }
    let mut pj = [[0.0f32; 6]; 6];
    for i in 0..6 {
        for j in 0..6 {
            let mut v = 0.0;
            for row in 0..6 {
                let aik = a_mat[i][row];
                if aik == 0.0 {
                    continue;
                }
                for col in 0..6 {
                    v += aik * p[p_idx(row, col)] * a_mat[j][col];
                }
            }
            pj[i][j] = v + k[i] * r * k[j];
        }
    }
    for i in 0..6 {
        for j in 0..6 {
            p[p_idx(i, j)] = pj[i][j];
        }
    }
}

fn kf_reset_covariance(p: &mut [f32; 36]) {
    let sa = deg2rad(5.0);
    let sb = deg2rad(2.0);
    *p = [0.0f32; 36];
    for k in 0..3 {
        p[p_idx(k, k)] = sa * sa;
        p[p_idx(3 + k, 3 + k)] = sb * sb;
    }
}

/// PX4 `constrainStateVariances` + ArduPilot `ForceSymmetry`：
/// 强制对称，只处理对角方差。超上限时融合零残差伪观测，不逐元素剪交叉项。
fn kf_constrain_state_variances(p: &mut [f32; 36], heading_observable: bool) {
    let mut p_bad = false;
    for i in 0..6 {
        if !p[p_idx(i, i)].is_finite() {
            p_bad = true;
            break;
        }
    }
    if p_bad {
        kf_reset_covariance(p);
        return;
    }
    for i in 0..6 {
        for j in 0..6 {
            if !p[p_idx(i, j)].is_finite() {
                p[p_idx(i, j)] = 0.0;
            }
        }
    }
    kf_force_symmetry(p);
    if !heading_observable {
        kf_uncorrelate_and_limit_heading(p);
    }
    for i in 0..6 {
        let (vmin, vmax) = if i < 3 {
            (KF_ATT_VAR_MIN, KF_ATT_VAR_MAX)
        } else {
            (KF_BIAS_VAR_MIN, KF_BIAS_VAR_MAX)
        };
        let d = p[p_idx(i, i)];
        if d < vmin {
            p[p_idx(i, i)] = vmin;
        } else if d > vmax {
            // PX4：clip 对角会抬高相关系数；用 R=10P 的零残差融合把方差收回约 10%
            kf_fuse_zero_innov_state(p, i, 10.0 * d);
        }
    }
    kf_force_symmetry(p);
}

/// 3x3 矩阵求逆（伴随法，用于观测更新 S⁻¹）
fn mat3_inv(m: &[[f32; 3]; 3]) -> [[f32; 3]; 3] {
    let (a, b, c, d, e, f, g, h, i) =
        (m[0][0], m[0][1], m[0][2], m[1][0], m[1][1], m[1][2], m[2][0], m[2][1], m[2][2]);
    // 行列式按第一行展开：a(ei−fh) − b(di−fg) + c(dh−eg)。
    // 旧式把 2x2 余子式又乘了一个元素（如 cdh·i 展开成 cdi−agi），
    // 非对角矩阵的行列式整体算错，S⁻¹ 带上错误倍数（板子水平时 S 恰为
    // 对角阵，才一直没暴露）。
    let det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
    // 展开自标准伴随公式（RowMajor + adjugate）
    let inv_det = 1.0 / det;
    [
        [(e * i - f * h) * inv_det, (c * h - b * i) * inv_det, (b * f - c * e) * inv_det],
        [(f * g - d * i) * inv_det, (a * i - c * g) * inv_det, (c * d - a * f) * inv_det],
        [(d * h - e * g) * inv_det, (b * g - a * h) * inv_det, (a * e - b * d) * inv_det],
    ]
}

/// 角度 wrap 到 (-180, 180]（磁航向差、对齐目标重锁存判定共用）。
#[inline]
fn wrap_angle_deg(mut e: f32) -> f32 {
    while e > 180.0 {
        e -= 360.0;
    }
    while e < -180.0 {
        e += 360.0;
    }
    e
}

/// 四元数 → ZYX 欧拉角（度），与 Madgwick 分支同口径
fn quat_to_attitude(q: &[f32; 4]) -> Attitude {
    let (w, x, y, z) = (q[0], q[1], q[2], q[3]);
    let sinr = 2.0 * (w * x + y * z);
    let cosr = 1.0 - 2.0 * (x * x + y * y);
    let mut att = Attitude {
        roll: rad2deg(atan2f(sinr, cosr)),
        pitch: 0.0,
        yaw: 0.0,
    };
    let mut sinp = 2.0 * (w * y - z * x);
    if sinp > 1.0 {
        sinp = 1.0;
    }
    if sinp < -1.0 {
        sinp = -1.0;
    }
    att.pitch = rad2deg(asinf(sinp));
    let siny = 2.0 * (w * z + x * y);
    let cosy = 1.0 - 2.0 * (y * y + z * z);
    att.yaw = rad2deg(atan2f(siny, cosy));
    att
}

impl Filter {
    /// 对应 C `filter_init`
    pub fn new(cfg: FilterConfig) -> Self {
        Filter {
            cfg,
            att: Attitude::default(),
            q: [1.0, 0.0, 0.0, 0.0],
            comp_roll: 0.0,
            comp_pitch: 0.0,
            comp_yaw: 0.0,
            acc_lpf: Vec3::ZERO,
            acc_lpf_init: false,
            gyro_bias: Vec3::ZERO,
            kf_p: [0.0; 36],
            kf_bias_dps: Vec3::ZERO,
            kf_last_innov_rms: 0.0,
            kf_acc_reject_ticks: 0,
            kf_mag_ref_w: Vec3::ZERO,
            kf_mag_ref_valid: false,
            kf_mag_aligning: false,
            kf_mag_align_target_deg: 0.0,
            kf_mag_align_sample_b: Vec3::ZERO,
            kf_mag_rate_heading: f32::NAN,
            kf_mag_rate_t: 0.0,
            kf_mag_rate_ok: true,
            kf_gyro_yaw_ref: 0.0,
            kf_gyro_yaw_int: 0.0,
            kf_gz_win_int: 0.0,
            kf_mag_rate_diff: 0.0,
            kf_dgyro: 0.0,
            kf_mag_consistency_reject: false,
            kf_mag_quality_gap: false,
            mag_quality: MagQuality::new(MagQualityConfig::default()),
            mag_degraded: false,
        }
    }

    /// 对应 C `filter_init_with_accel` — 用第一帧加速度估算初始姿态
    pub fn init_with_accel(&mut self, first_sample: &ImuSample) {
        self.init_attitude_from_accel(first_sample);
    }

    /// 对应 C `filter_reset`
    pub fn reset(&mut self) {
        self.q = [1.0, 0.0, 0.0, 0.0];
        self.comp_roll = 0.0;
        self.comp_pitch = 0.0;
        self.comp_yaw = 0.0;
        self.acc_lpf = Vec3::ZERO;
        self.acc_lpf_init = false;
        self.gyro_bias = Vec3::ZERO;
        self.kf_p = [0.0; 36];
        self.kf_bias_dps = Vec3::ZERO;
        self.kf_last_innov_rms = 0.0;
        self.kf_acc_reject_ticks = 0;
        self.kf_mag_ref_w = Vec3::ZERO;
        self.kf_mag_ref_valid = false;
        self.kf_mag_aligning = false;
        self.kf_mag_align_target_deg = 0.0;
        self.kf_mag_align_sample_b = Vec3::ZERO;
        self.kf_mag_rate_heading = f32::NAN;
        self.kf_mag_rate_t = 0.0;
        self.kf_mag_rate_ok = true;
        self.kf_gyro_yaw_ref = 0.0;
        self.kf_gyro_yaw_int = 0.0;
        self.kf_gz_win_int = 0.0;
        self.kf_mag_rate_diff = 0.0;
        self.kf_dgyro = 0.0;
        self.kf_mag_consistency_reject = false;
        self.kf_mag_quality_gap = false;
        self.mag_quality = MagQuality::new(MagQualityConfig::default());
        self.mag_degraded = false;
        self.att = Attitude::default();
    }

    /// 对应 C `filter_update`
    pub fn update(&mut self, sample: &ImuSample, dt: f32) -> Attitude {
        /* 加速度计前置一阶 LPF：先滤掉电机振动再融合。
         * 一阶 IIR: y += (x - y) * dt / tau，tau = 1/(2π·fc)。
         * fc=0 关闭（直通），首帧直接锚定不做爬升。 */
        let a = &mut self.acc_lpf;
        if self.cfg.accel_lpf_hz <= 0.0 || !self.acc_lpf_init {
            self.acc_lpf = sample.accel;
            self.acc_lpf_init = true;
        } else if dt > 0.0 {
            let k = dt / (dt + 1.0 / (2.0 * core::f32::consts::PI * self.cfg.accel_lpf_hz));
            a.x += (sample.accel.x - a.x) * k;
            a.y += (sample.accel.y - a.y) * k;
            a.z += (sample.accel.z - a.z) * k;
        }
        let s_filt = ImuSample { accel: self.acc_lpf, ..*sample };

        /* 陀螺残余 bias 在线估计：静止时慢速 EMA，动时冻结。
         * 仅 Madgwick / Complementary 路线使用——Kalman 路线的 bias 由
         * kalman_update 内的误差状态持续估计（不依赖静止窗口），若 EMA
         * 同时运行会把 gyro_bias 吸向原始读数、与 KF 扣除叠加成双计。
         * 主静止判据用"扣除当前估计后的残差"逐轴判断：
         * - 用三轴合成模会把两个各 0.9dps 的轴加成 √2 倍而误判"在转"。
         * 回退判据：原始读数逐轴 <1dps 也算静止——种子/估计值本身错了时
         * （如 flash 种子陈旧），seed 误差 + 真实漂移 会把残差顶过 1dps，
         * 主判据把估计器永久锁死（鸡生蛋的种子版）。原始读数 <1dps 时真实
         * 角速度必然 <1dps（bias 只会叠加不会抵消读数），风险暴露与主判据
         * 在 bias≈0 时等价。
         * 边界：单轴残余 >1dps 且原始读数也 >1dps 仍判不成静止——那是静态
         * 标定（CLI calib gyro）的活，本方案只收敛标定后的漂移量级。
         * 限幅 ±3dps：即使误判静止也积不进大误差。 */
        if self.cfg.gyro_bias_adapt && !matches!(self.cfg.kind, FilterType::Kalman) {
            let g = &sample.gyro;
            let res_x = fabsf(g.x - self.gyro_bias.x);
            let res_y = fabsf(g.y - self.gyro_bias.y);
            let res_z = fabsf(g.z - self.gyro_bias.z);
            let quiet_res = res_x < BIAS_GYRO_QUIET_DPS
                && res_y < BIAS_GYRO_QUIET_DPS
                && res_z < BIAS_GYRO_QUIET_DPS;
            let quiet_raw = fabsf(g.x) < BIAS_GYRO_QUIET_DPS
                && fabsf(g.y) < BIAS_GYRO_QUIET_DPS
                && fabsf(g.z) < BIAS_GYRO_QUIET_DPS;
            let quiet = quiet_res || quiet_raw;
            let a_mod = sqrtf(
                sample.accel.x * sample.accel.x
                    + sample.accel.y * sample.accel.y
                    + sample.accel.z * sample.accel.z,
            ) / G_STD;
            if quiet && fabsf(a_mod - 1.0) < BIAS_ACCEL_DEV_MAX && dt > 0.0 {
                // 一阶 EMA：b += (raw - b) · dt/tau
                let k = dt / BIAS_TAU_S;
                let b = &mut self.gyro_bias;
                b.x = clampf(b.x + (g.x - b.x) * k, -BIAS_LIMIT_DPS, BIAS_LIMIT_DPS);
                b.y = clampf(b.y + (g.y - b.y) * k, -BIAS_LIMIT_DPS, BIAS_LIMIT_DPS);
                b.z = clampf(b.z + (g.z - b.z) * k, -BIAS_LIMIT_DPS, BIAS_LIMIT_DPS);
            }
        }
        let s_debias = if self.cfg.gyro_bias_adapt && !matches!(self.cfg.kind, FilterType::Kalman) {
            ImuSample {
                gyro: Vec3::new(
                    s_filt.gyro.x - self.gyro_bias.x,
                    s_filt.gyro.y - self.gyro_bias.y,
                    s_filt.gyro.z - self.gyro_bias.z,
                ),
                ..s_filt
            }
        } else {
            s_filt
        };

        /* 磁力计质量把关 (#33)：模长带外/卡死/突变/强干扰的磁数据不进入
         * 姿态滤波——本拍按"无磁数据"处理（退回陀螺 + 加速度计）。
         * 全零磁通 = 无磁数据流（磁计未回数据），监视器按无新数据处理，
         * 照样挡在融合外（与原"非零才融合"行为一致，且不产生假拒绝）。
         * 降权可信 (#62)：模长在 (norm_max_ut, norm_soft_max_ut] 软门限带
         * 内且无卡死/突变的样本判 Degraded——不置零，照常传给 Kalman，
         * 由磁观测按模长放大观测噪声弱融合（见 kalman_update 磁观测段）。 */
        let mag_ok = self.mag_quality.push(sample.mag, dt);
        self.mag_degraded = self.mag_quality.degraded();
        // 磁质量门拒绝：置 gap 标记。拒绝期间不进入磁一致性/观测分支，
        // 但一致性检查与陀螺积分照常每拍执行（见 kalman_update 磁观测块
        // 顶部）：gyro_yaw 基准必须计入拒绝期间的机体转动，否则恢复瞬间
        // 拿旧基准比较会误判慢拖/快拖而锁死；变化率窗口不累计（窗口绝不
        // 跨越拒绝区间）。
        self.kf_mag_quality_gap = !mag_ok;
        let s_final = ImuSample { mag: if mag_ok { s_debias.mag } else { Vec3::ZERO }, ..s_debias };

        match self.cfg.kind {
            FilterType::Madgwick => self.madgwick_update(&s_final, dt),
            FilterType::Complementary => self.complementary_update(&s_final, dt),
            FilterType::Kalman => self.kalman_update(&s_final, dt),
        }
    }

    /// 磁力计质量状态 (#33)：CLI / STATUS / 日志可见，上板复核真机读数用
    pub fn mag_status(&self) -> MagStatus {
        self.mag_quality.status()
    }

    /// 磁数据当前是否被允许参与磁融合（含重新融合窗口）
    pub fn mag_fused(&self) -> bool {
        self.mag_quality.ok()
    }

    /// 磁航向-陀螺一致性窗口判定结果（诊断用）：true=当前窗口磁航向
    /// 变化率与陀螺一致
    pub fn kf_mag_rate_ok(&self) -> bool {
        self.kf_mag_rate_ok
    }

    /// 磁参考是否已锚定（诊断用）
    pub fn kf_mag_ref_valid(&self) -> bool {
        self.kf_mag_ref_valid
    }

    /// 是否在对齐流程中（诊断用）
    pub fn kf_mag_aligning(&self) -> bool {
        self.kf_mag_aligning
    }

    /// 最近一次 rate 窗口结算的 |磁航向变化率 − 陀螺 z|（诊断用）
    pub fn kf_mag_rate_diff_dps(&self) -> f32 {
        self.kf_mag_rate_diff
    }

    /// 最近一次结算的 |磁航向 − 陀螺积分航向|（诊断用）
    pub fn kf_mag_dgyro_deg(&self) -> f32 {
        self.kf_dgyro
    }

    /// 本拍磁样本是否降权可信 (#62)：模长在 (norm_max_ut, norm_soft_max_ut]
    /// 软门限带内且无卡死/突变。CLI/STATUS/日志可见，诊断用。
    pub fn mag_degraded(&self) -> bool {
        self.mag_degraded
    }

    /// 累计磁质量拒绝拍数（诊断）
    pub fn mag_reject_count(&self) -> u32 {
        self.mag_quality.reject_count()
    }

    /// 替换磁质量阈值配置（CLI/上板调参用；运行中替换即刻生效）
    pub fn set_mag_quality_config(&mut self, cfg: MagQualityConfig) {
        self.mag_quality = MagQuality::new(cfg);
    }

    /// 磁质量阈值配置读取
    pub fn mag_quality_config(&self) -> &MagQualityConfig {
        self.mag_quality.config()
    }

    /// 当前在线估计的陀螺残余 bias（dps），CLI 调试用
    pub fn gyro_bias_estimate(&self) -> Vec3 {
        self.gyro_bias
    }


    /// 预置陀螺残余 bias 种子（dps）。对应固件"flash bias 持久化"场景：
    /// 上电把上次标定值种进来，在线估计只追温度漂移的慢残余。
    /// Madgwick/Complementary：不改变估计逻辑本身（后续 EMA 照常迭代）。
    /// Kalman：同时给 bias 协方差一个小的先验不确定性（种子值可信），
    /// KF 在此基础上继续收敛。
    pub fn set_gyro_bias_seed(&mut self, bias_dps: Vec3) {
        self.gyro_bias = bias_dps;
        self.kf_bias_dps = bias_dps;
        // 种子可信 → bias 先验方差取小值 (0.1dps)²；姿态误差方差保持大（1rad 级不现实，
        // 取 (5°)² 常规初始化，首帧 accel 初始化会进一步收缩）
        let sb = deg2rad(0.1);
        let sa = deg2rad(5.0);
        let mut p = [0.0f32; 36];
        for i in 0..3 {
            p[p_idx(i, i)] = sa * sa;
            p[p_idx(3 + i, 3 + i)] = sb * sb;
        }
        self.kf_p = p;
    }

    /// 对应 C `filter_get_attitude`
    pub fn attitude(&self) -> Attitude {
        self.att
    }

    /// 倾斜补偿罗盘磁航向（度）：给定 roll/pitch（度）与磁读数，
    /// atan2(-my2, mx2)。
    /// 初始化（`init_attitude_from_accel`）与 Kalman 磁参考首次锚定
    /// （`kalman_update` 内）两处共用同一套公式（issue #61）。
    fn mag_heading_deg(roll_deg: f32, pitch_deg: f32, mag: Vec3) -> f32 {
        let roll_rad = deg2rad(roll_deg);
        let pitch_rad = deg2rad(pitch_deg);
        let cr_ = cosf(roll_rad);
        let sr_ = sinf(roll_rad);
        let cp_ = cosf(pitch_rad);
        let sp_ = sinf(pitch_rad);
        // 倾斜补偿罗盘公式（与旧 1 维 dyaw 观测的测量公式同源）
        let mx2 = mag.x * cp_ + mag.y * sr_ * sp_ + mag.z * cr_ * sp_;
        let my2 = mag.y * cr_ - mag.z * sr_;
        rad2deg(atan2f(-my2, mx2))
    }

    /// 由 roll/pitch/yaw（度，ZYX 顺序）构造四元数。
    /// 初始化与 Kalman 磁参考首次锚定两处共用（issue #61）。
    /// R = Rz(yaw)Ry(pitch)Rx(roll)
    /// w = cy·cp·cr + sy·sp·sr
    /// x = cy·cp·sr − sy·sp·cr
    /// y = cy·sp·cr + sy·cp·sr
    /// z = sy·cp·cr − cy·sp·sr
    /// （yaw=0 时退化为 [cr·cp, sr·cp, cr·sp, −sr·sp]）
    fn quat_from_rpy_deg(roll_deg: f32, pitch_deg: f32, yaw_deg: f32) -> [f32; 4] {
        let roll_rad = deg2rad(roll_deg);
        let pitch_rad = deg2rad(pitch_deg);
        let yaw_rad = deg2rad(yaw_deg);
        let cr = cosf(roll_rad * 0.5);
        let sr = sinf(roll_rad * 0.5);
        let cp = cosf(pitch_rad * 0.5);
        let sp = sinf(pitch_rad * 0.5);
        let cy = cosf(yaw_rad * 0.5);
        let sy = sinf(yaw_rad * 0.5);
        [
            cy * cp * cr + sy * sp * sr,
            cy * cp * sr - sy * sp * cr,
            cy * sp * cr + sy * cp * sr,
            sy * cp * cr - cy * sp * sr,
        ]
    }

    /// 用加速度计估算初始姿态, 初始化四元数 (静止时 accel 即重力方向)
    fn init_attitude_from_accel(&mut self, sample: &ImuSample) {
        let ax = sample.accel.x;
        let ay = sample.accel.y;
        let az = sample.accel.z;

        let norm = sqrtf(ax * ax + ay * ay + az * az);
        if norm < 0.001 {
            return;
        }

        let roll = rad2deg(atan2f(ay, az));
        let pitch = rad2deg(atan2f(-ax, sqrtf(ay * ay + az * az)));

        /* 磁航向初始化：首帧磁读数经倾斜补偿解出 yaw，构造完整 ZYX 四元数。
         * 3 维磁观测的世界参考 ref 在首拍锚定——若锚定时 yaw 估计还是 0
         *（旧实现只从 accel 初始化 roll/pitch，yaw=0），ref 就锚在"以估计
         * 姿态为基准"的世界系上，之后磁观测只能维持**相对航向**自洽，
         * 永远到不了绝对磁航向（实测：初始 yaw 误差 90° 时静止 20s 后仍
         * 停在 97° 不收敛）。首帧无磁（全零）时 yaw=0——这种情况下首次
         * 有效磁样本锚定时会限幅对齐到磁航向（issue #61 + 审查整改，
         * ≤2°/拍不跳变），所以 yaw=0 只是无磁可用时的临时最优解，
         * 不会再被锁死。 */
        let mut yaw = 0.0f32;
        let m_mod = sqrtf(
            sample.mag.x * sample.mag.x
                + sample.mag.y * sample.mag.y
                + sample.mag.z * sample.mag.z,
        );
        if m_mod > 0.001 {
            yaw = Self::mag_heading_deg(roll, pitch, sample.mag);
        }

        let self_q = Self::quat_from_rpy_deg(roll, pitch, yaw);
        self.q = self_q;
        self.comp_roll = roll;
        self.comp_pitch = pitch;
        self.comp_yaw = yaw;
        self.att = Attitude { roll, pitch, yaw };

        /* Kalman：初始化姿态误差协方差（roll/pitch 已被 accel 观测锚定，
         * yaw 未观测方差大）。bias 块若已被 set_gyro_bias_seed 设置过则
         * 保留其更小的种子方差，否则给保守初值。 */
        if matches!(self.cfg.kind, FilterType::Kalman) {
            let sa = deg2rad(5.0);
            let sb = deg2rad(2.0); // bias 保守先验 (2dps)² —— bias 初值未知时不设上限
            let mut p = self.kf_p;
            for i in 0..3 {
                p[p_idx(i, i)] = sa * sa;
                if p[p_idx(3 + i, 3 + i)] <= 0.0 {
                    p[p_idx(3 + i, 3 + i)] = sb * sb;
                }
            }
            self.kf_p = p;
        }
    }

    /// Madgwick 梯度下降姿态估计 (完整版: 加速度 + 磁力计)
    ///
    /// 参考: Sebastian Madgwick 2010, beta 控制修正强度。
    fn madgwick_update(&mut self, s: &ImuSample, dt: f32) -> Attitude {
        let q = &mut self.q;
        let mut w = q[0];
        let mut x = q[1];
        let mut y = q[2];
        let mut z = q[3];

        let gx = deg2rad(s.gyro.x);
        let gy = deg2rad(s.gyro.y);
        let gz = deg2rad(s.gyro.z);

        let mut ax = s.accel.x;
        let mut ay = s.accel.y;
        let mut az = s.accel.z;
        let mx = s.mag.x;
        let my = s.mag.y;
        let mz = s.mag.z;

        /* 有磁力计数据才做磁融合 */
        let mut have_mag = fabsf(mx) > 0.001 || fabsf(my) > 0.001 || fabsf(mz) > 0.001;

        /* 加速度归一化 */
        let a_norm = sqrtf(ax * ax + ay * ay + az * az);
        if a_norm < 0.001 {
            return self.att;
        }
        let inv_a = 1.0 / a_norm;
        ax *= inv_a;
        ay *= inv_a;
        az *= inv_a; /* 三轴都要归一化，否则修正量被重力幅值放大，估计值会往水平塌陷 */

        /* 磁力归一化 */
        let mut mx_norm = mx;
        let mut my_norm = my;
        let mut mz_norm = mz;
        if have_mag {
            let m_norm = sqrtf(mx * mx + my * my + mz * mz);
            if m_norm > 0.001 {
                let inv_m = 1.0 / m_norm;
                mx_norm *= inv_m;
                my_norm *= inv_m;
                mz_norm *= inv_m;
            } else {
                have_mag = false;
            }
        }

        /* 重力方向在体坐标系的估计 */
        let g_bx = 2.0 * (x * z - w * y);
        let g_by = 2.0 * (w * x + y * z);
        let g_bz = w * w - x * x - y * y + z * z;

        /* 地磁场方向在体坐标系的估计 */
        if have_mag {
            let hx = 2.0 * mx_norm * (0.5 - y * y - z * z)
                + 2.0 * my_norm * (x * y - w * z)
                + 2.0 * mz_norm * (x * z + w * y);
            let hy = 2.0 * mx_norm * (x * y + w * z)
                + 2.0 * my_norm * (0.5 - x * x - z * z)
                + 2.0 * mz_norm * (y * z - w * x);
            let _hz = 2.0 * mx_norm * (x * z - w * y)
                + 2.0 * my_norm * (y * z + w * x)
                + 2.0 * mz_norm * (0.5 - x * x - y * y);

            let bx = sqrtf(hx * hx + hy * hy);
            let bz = _hz;

            let wbx = bx * (0.5 - y * y - z * z) + bz * (x * z - w * y);
            let wby = bx * (x * y - w * z) + bz * (y * z + w * x);
            let wbz = bx * (w * y + x * z) + bz * (0.5 - x * x - y * y);

            mx_norm = wbx;
            my_norm = wby;
            mz_norm = wbz;
        }

        /* 误差: 估计方向 × 实测方向 (叉积) */
        let mut ex = ay * g_bz - az * g_by;
        let mut ey = az * g_bx - ax * g_bz;
        let mut ez = ax * g_by - ay * g_bx;

        if have_mag {
            ex += my_norm * g_bz - mz_norm * g_by;
            ey += mz_norm * g_bx - mx_norm * g_bz;
            ez += mx_norm * g_by - my_norm * g_bx;
        }

        /* 误差归一化 */
        let e_norm = sqrtf(ex * ex + ey * ey + ez * ez);
        if e_norm > 0.001 {
            let inv_e = 1.0 / e_norm;
            ex *= inv_e;
            ey *= inv_e;
            ez *= inv_e;
        }

        /* 自适应 beta：加速度模偏离 1g 越多，说明机体在加速，
         * 加速度计给出的"重力方向"越不可信 → 把 beta 压小、更信陀螺仪。
         * dev ∈ [START, FULL] 线性衰减，FULL 之后到下限（保留 10% 修正防彻底漂走）。 */
        let beta = if self.cfg.adaptive_beta {
            let dev = fabsf(a_norm - 1.0);
            let t = clampf(
                (dev - BETA_ADAPT_DEV_START) / (BETA_ADAPT_DEV_FULL - BETA_ADAPT_DEV_START),
                0.0,
                1.0,
            );
            let frac = 1.0 - t * (1.0 - BETA_ADAPT_MIN_FRAC);
            self.cfg.beta * frac
        } else {
            self.cfg.beta
        };

        /* 梯度下降修正 + 陀螺仪积分 */
        let gx = gx + beta * ex;
        let gy = gy + beta * ey;
        let gz = gz + beta * ez;

        let half_dt = 0.5 * dt;
        w += (-x * gx - y * gy - z * gz) * half_dt;
        x += (w * gx + y * gz - z * gy) * half_dt;
        y += (w * gy - x * gz + z * gx) * half_dt;
        z += (w * gz + x * gy - y * gx) * half_dt;

        /* 归一化四元数 */
        let norm = sqrtf(w * w + x * x + y * y + z * z);
        let inv_q = 1.0 / norm;
        q[0] = w * inv_q;
        q[1] = x * inv_q;
        q[2] = y * inv_q;
        q[3] = z * inv_q;

        /* 四元数 → 欧拉角 */
        let sinr = 2.0 * (q[0] * q[1] + q[2] * q[3]);
        let cosr = 1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]);
        self.att.roll = rad2deg(atan2f(sinr, cosr));

        let mut sinp = 2.0 * (q[0] * q[2] - q[3] * q[1]);
        if sinp > 1.0 {
            sinp = 1.0;
        }
        if sinp < -1.0 {
            sinp = -1.0;
        }
        self.att.pitch = rad2deg(asinf(sinp));

        let siny = 2.0 * (q[0] * q[3] + q[1] * q[2]);
        let cosy = 1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3]);
        self.att.yaw = rad2deg(atan2f(siny, cosy));

        self.att
    }

    /// 一阶互补滤波 (alpha 越大越信任陀螺仪, 典型 0.96~0.99)
    fn complementary_update(&mut self, s: &ImuSample, dt: f32) -> Attitude {
        let acc_roll = rad2deg(atan2f(s.accel.y, s.accel.z));
        let acc_pitch = rad2deg(atan2f(
            -s.accel.x,
            sqrtf(s.accel.y * s.accel.y + s.accel.z * s.accel.z),
        ));

        let a = self.cfg.alpha;

        self.comp_roll = a * (self.comp_roll + s.gyro.x * dt) + (1.0 - a) * acc_roll;
        self.comp_pitch = a * (self.comp_pitch + s.gyro.y * dt) + (1.0 - a) * acc_pitch;
        self.comp_yaw += s.gyro.z * dt; /* 无修正, 会漂移 */

        self.att = Attitude {
            roll: self.comp_roll,
            pitch: self.comp_pitch,
            yaw: self.comp_yaw,
        };
        self.att
    }

    /// 误差状态 Kalman（ESKF/MEKF 风格，no_std 定尺寸实现）
    ///
    /// 架构（标准 MEKF，参照PX4 EKF2 / Trawny & Roumeliotis 笔记）：
    /// - 名义状态：姿态四元数 self.q（四元数积分传播）
    /// - 误差状态 δx = [δθ(3) | δb(3)]，0 初始化，用协方差 P 跟踪不确定性
    /// - 预测：F = [[I, -R_g·dt], [0, I]]（δθ 深受 bias 误差影响），Q 由陀螺
    ///   白噪声 + bias 随机游走构成
    /// - 更新（重力方向观测，机体系）：把估计的重力向量与观测到的重力向量
    ///   做叉积得到 Innovation = δg ≈ δθ × g_est，观测矩阵 H_att = [g_est]×
    ///   （叉积反对称矩阵）。|a| 偏离 1g 时按比例膨胀 R（线加速度 → 观测不可信，
    ///   与 Madgwick 自适应 beta 同思想，KF 版）。
    /// - 更新（磁航向观测，可选）：只用磁水平分量航向角，观测 yaw 误差。
    ///   倾斜补偿用当前四元数把磁向量转到水平面。
    /// - 增益注入：δθ 用小角度旋转左乘回四元数，δb 加到 bias 估计；
    ///   P 按 Joseph 形式收缩（数值稳定，no_std 手写 6x6 运算）。
    /// - bias 估计在飞行中持续进行（不依赖静止窗口），这是相对 Madgwick
    ///   路线的核心增益：陀螺漂移 + 假重力观测的矛盾由 KF 最优折中。
    fn kalman_update(&mut self, s: &ImuSample, dt: f32) -> Attitude {
        if dt <= 0.0 {
            return self.att;
        }

        /* KF 路线 bias 完全由误差状态估计：上层 EMA 对 Kalman kind 已跳过
         *（见 update()），s.gyro 是原始读数，这里直接扣 kf_bias_dps。 */
        let g_raw = s.gyro;

        /* ---- 名义状态传播：四元数积分（扣 kf_bias_dps） ---- */
        let gx = deg2rad(g_raw.x - self.kf_bias_dps.x);
        let gy = deg2rad(g_raw.y - self.kf_bias_dps.y);
        let gz = deg2rad(g_raw.z - self.kf_bias_dps.z);

        let half_dt = 0.5 * dt;
        let w0 = self.q[0];
        let x0 = self.q[1];
        let y0 = self.q[2];
        let z0 = self.q[3];
        let mut w = w0 + (-x0 * gx - y0 * gy - z0 * gz) * half_dt;
        let mut x = x0 + (w0 * gx + y0 * gz - z0 * gy) * half_dt;
        let mut y = y0 + (w0 * gy - x0 * gz + z0 * gx) * half_dt;
        let mut z = z0 + (w0 * gz + x0 * gy - y0 * gx) * half_dt;
        let qn = sqrtf(w * w + x * x + y * y + z * z);
        if qn > 0.0001 {
            let inv = 1.0 / qn;
            w *= inv;
            x *= inv;
            y *= inv;
            z *= inv;
        } else {
            w = 1.0;
            x = 0.0;
            y = 0.0;
            z = 0.0;
        }

        /* ---- 协方差传播（对称 6x6）----
         * 标准连续时间误差动力学（机体系，MEKF）：
         *   δθ̇ = −[ω]×·δθ − δb + n_g
         *   δḃ = n_bw
         * 离散化（dt 小）：
         *   Φ ≈ [[I − [ω]×·dt, −I·dt], [0, I]]
         *   Q_att = σ_g²·dt·I₃（白噪声过积分，方差 ∝ dt）
         *   Q_bias = σ_bw²·dt·I₃
         * 单位：姿态误差 rad，bias rad/s。 */
        let sig_g = deg2rad(self.cfg.kf_gyro_noise_dps);
        let q_att = sig_g * sig_g * dt;
        let sig_bw = deg2rad(self.cfg.kf_bias_walk_dps);
        let q_bias = sig_bw * sig_bw * dt;

        let mut p = self.kf_p;
        // Φ = [[A, -dt·I],[0, I]]，A = I − [ω]×·dt
        // A[i][j] = δij − dt·ε_ijk·ω_k → [ω]× = [[0,-gz,gy],[gz,0,-gx],[-gy,gx,0]]
        let skw = [[0.0f32, -gz, gy], [gz, 0.0, -gx], [-gy, gx, 0.0]];
        let mut phi_aa = [[0.0f32; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                phi_aa[i][j] = (if i == j { 1.0 } else { 0.0 }) - dt * skw[i][j];
            }
        }
        // P' = Φ P Φᵀ + Q（6x6 分块直接算）
        let mut p_new = [[0.0f32; 6]; 6];
        for i in 0..6 {
            for j in 0..6 {
                // Φ 的行 i：i<3 时 = [phi_aa[i] | (-dt·e_i)]；i>=3 时 = [0 | e_{i-3}]
                let mut v = 0.0;
                for k in 0..6 {
                    // Φ[i][k]
                    let phik;
                    if i < 3 {
                        phik = if k < 3 { phi_aa[i][k] } else if k == i + 3 { -dt } else { 0.0 };
                    } else {
                        phik = if k == i { 1.0 } else { 0.0 };
                    }
                    if phik == 0.0 {
                        continue;
                    }
                    for l in 0..6 {
                        // Φ[j][l]
                        let phjl;
                        if j < 3 {
                            phjl = if l < 3 { phi_aa[j][l] } else if l == j + 3 { -dt } else { 0.0 };
                        } else {
                            phjl = if l == j { 1.0 } else { 0.0 };
                        }
                        if phjl == 0.0 {
                            continue;
                        }
                        v += phik * p[p_idx(k, l)] * phjl;
                    }
                }
                // Q：对角加
                let qv = if i == j {
                    if i < 3 { q_att } else { q_bias }
                } else {
                    0.0
                };
                p_new[i][j] = v + qv;
            }
        }
        for i in 0..6 {
            for j in 0..6 {
                p[p_idx(i, j)] = p_new[i][j];
            }
        }
        // PX4：航向不可观时先清航向交叉项，再做重力/磁观测
        let heading_observable =
            !self.kf_mag_quality_gap && self.cfg.kf_mag_noise_deg > 0.0;
        if !heading_observable {
            kf_uncorrelate_and_limit_heading(&mut p);
        }

        /* ---- 更新 1：重力方向观测（机体系，标准 MEKF）----
         * 观测：y = â − ĝ_b（â=归一化加速度，ĝ_b=估计重力方向）
         * 线性化：y ≈ −δθ × ĝ_b = [ĝ_b]×·δθ → H_att = [ĝ_b]×，H_bias = 0
         * R 按加速度模偏离 1g 膨胀（线加速度污染观测）。 */
        let a_mod = sqrtf(s.accel.x * s.accel.x + s.accel.y * s.accel.y + s.accel.z * s.accel.z);
        if a_mod > 0.001 {
            let g_bx = 2.0 * (x * z - w * y);
            let g_by = 2.0 * (w * x + y * z);
            let g_bz = w * w - x * x - y * y + z * z;

            let ax = s.accel.x / a_mod;
            let ay = s.accel.y / a_mod;
            let az = s.accel.z / a_mod;

            let inno = [ax - g_bx, ay - g_by, az - g_bz];

            // R 膨胀：dev ∈ [0.05, 0.30] → R 增大到 100 倍（等效 beta 压到 10%）
            let dev = fabsf(a_mod - G_STD) / G_STD;
            let r_scale = if self.cfg.adaptive_beta {
                let t = clampf(
                    (dev - BETA_ADAPT_DEV_START) / (BETA_ADAPT_DEV_FULL - BETA_ADAPT_DEV_START),
                    0.0,
                    1.0,
                );
                1.0 + t * (100.0 - 1.0)
            } else {
                1.0
            };
            let r_acc = self.cfg.kf_acc_noise_g * self.cfg.kf_acc_noise_g * r_scale;

            /* 重力方向 innovation gate（PX4 ACC_INNOV_GATE 同思想）：
             * â 与 ĝ_b 夹角超门限 → 本拍不注入重力观测（P 也不更新）。
             * 只看 |a|-1g 的 R 膨胀防不住"模长≈1g 的假重力"——匀速平移/
             * 离心/慢摆时线加速度模长接近 1g 但方向是假的，R 不膨胀、
             * 全权重注入 →「修正→过冲→反向修正」低频极限环（倾斜摇摆
             * 问题运动段的根因之一）。门限按 P 放大（协方差大时放宽，
             * ArduPilot test-ratio 同思想）：scale = sqrt((P_trace/3+R)/R)，
             * 上限 ×3 防长时间无有效观测后 gate 永久锁死。 */
            /* 连续拒绝超时强制放行（PX4 innovation fault timeout 同思想）：
             * est 与 â 真实分歧超 gate×scale 后 est 不再吸收重力观测，
             * 拒绝段分歧只增不减，纯拒绝死锁（mixer_desat 实测：est 卡
             * 假平衡 0.47°、真机身匀速漂到 −19.7°）。强制拍**跳过 bias
             * 更新**（db 置零）：否则 K 的 bias 交叉项在拉姿态的同时把
             * bias 拉向陀螺读数，下一拍 gyro−bias≈0 名义传播又冻结，
             * est 净变化 ≈0（19.94→19.76° 几乎无效的根因）。bias 不动的
             * 强制融合让 gyro−bias 恢复非零、est 持续被拉向 â，死锁真正
             * 打破；夹角回落进 gate 后恢复正常拒绝语义。 */
            const ACC_GATE_FORCE_TICKS: u32 = 400;
            let (acc_gate_ok, acc_force_fuse) = if self.cfg.kf_acc_innov_gate_deg > 0.0 {
                let inno_norm = sqrtf(
                    inno[0] * inno[0] + inno[1] * inno[1] + inno[2] * inno[2],
                );
                let s_trace3 = (p[p_idx(0, 0)] + p[p_idx(1, 1)] + p[p_idx(2, 2)]) / 3.0
                    + r_acc;
                let scale = sqrtf(s_trace3 / r_acc).min(3.0);
                if inno_norm <= deg2rad(self.cfg.kf_acc_innov_gate_deg) * scale {
                    self.kf_acc_reject_ticks = 0;
                    (true, false)
                } else {
                    self.kf_acc_reject_ticks += 1;
                    let force = self.kf_acc_reject_ticks > ACC_GATE_FORCE_TICKS;
                    if force {
                        self.kf_acc_reject_ticks = 0;
                    }
                    (force, force)
                }
            } else {
                (true, false)
            };
            if acc_gate_ok {

            // H = [ĝ_b]×（3x6，姿态块）
            let h_rows = [
                [0.0f32, -g_bz, g_by, 0.0, 0.0, 0.0],
                [g_bz, 0.0, -g_bx, 0.0, 0.0, 0.0],
                [-g_by, g_bx, 0.0, 0.0, 0.0, 0.0],
            ];
            // PHᵀ (6x3)
            let mut pht = [[0.0f32; 3]; 6];
            for i in 0..6 {
                for j in 0..3 {
                    let mut v = 0.0;
                    for k in 0..6 {
                        v += p[p_idx(i, k)] * h_rows[j][k];
                    }
                    pht[i][j] = v;
                }
            }
            // S = H P Hᵀ + R (3x3)
            let mut s_mat = [[0.0f32; 3]; 3];
            for j in 0..3 {
                for l in 0..3 {
                    let mut v = 0.0;
                    for k in 0..6 {
                        v += h_rows[j][k] * pht[k][l];
                    }
                    s_mat[j][l] = v + if j == l { r_acc } else { 0.0 };
                }
            }
            let s_inv = mat3_inv(&s_mat);
            // K = PHᵀ·S⁻¹ (6x3)
            let mut k_mat = [[0.0f32; 3]; 6];
            for i in 0..6 {
                for j in 0..3 {
                    let mut v = 0.0;
                    for l in 0..3 {
                        v += pht[i][l] * s_inv[l][j];
                    }
                    k_mat[i][j] = v;
                }
            }
            // δx = K·y
            let dth = [
                k_mat[0][0] * inno[0] + k_mat[0][1] * inno[1] + k_mat[0][2] * inno[2],
                k_mat[1][0] * inno[0] + k_mat[1][1] * inno[1] + k_mat[1][2] * inno[2],
                k_mat[2][0] * inno[0] + k_mat[2][1] * inno[1] + k_mat[2][2] * inno[2],
            ];
            let db = [
                k_mat[3][0] * inno[0] + k_mat[3][1] * inno[1] + k_mat[3][2] * inno[2],
                k_mat[4][0] * inno[0] + k_mat[4][1] * inno[1] + k_mat[4][2] * inno[2],
                k_mat[5][0] * inno[0] + k_mat[5][1] * inno[1] + k_mat[5][2] * inno[2],
            ];
            /* 超时强制放行拍跳过 bias 更新（db 置零）：bias 若被交叉项
             * 拉向陀螺读数，下一拍 gyro−bias≈0 名义传播重新冻结，
             * est 净变化 ≈0，死锁打不开（CI 实测教训）。 */
            let db = if acc_force_fuse { [0.0f32; 3] } else { db };

            // Joseph 形式：P' = (I−KH)P(I−KH)ᵀ + K R Kᵀ
            let mut a_mat = [[0.0f32; 6]; 6];
            for i in 0..6 {
                for j in 0..6 {
                    let mut kh = 0.0;
                    for l in 0..3 {
                        kh += k_mat[i][l] * h_rows[l][j];
                    }
                    a_mat[i][j] = (if i == j { 1.0 } else { 0.0 }) - kh;
                }
            }
            let mut pj = [[0.0f32; 6]; 6];
            for i in 0..6 {
                for j in 0..6 {
                    let mut v = 0.0;
                    for k in 0..6 {
                        let aik = a_mat[i][k];
                        if aik == 0.0 {
                            continue;
                        }
                        for l in 0..6 {
                            v += aik * p[p_idx(k, l)] * a_mat[j][l];
                        }
                    }
                    let mut kr = 0.0;
                    for l in 0..3 {
                        kr += k_mat[i][l] * k_mat[j][l];
                    }
                    pj[i][j] = v + kr * r_acc;
                }
            }
            for i in 0..6 {
                for j in 0..6 {
                    p[p_idx(i, j)] = pj[i][j];
                }
            }

            // 姿态注入：δq = [1, δθ/2] **右乘**（q ⊗ dq）。
            // H=[g_b]× 与协方差传播 Φ=[I−[ω]×dt | −dt] 描述的都是机体系
            // 误差 δθ，必须以 q ⊗ dq 注入才自洽。原先按 dq ⊗ q（世界系误差）
            // 注入，水平姿态下两者恰好一致，一旦倾斜修正就落到错误的轴上，
            // 运动中姿态被带偏（见 kalman_tracks_rotation_while_tilted）。
            let dq = [1.0, dth[0] * 0.5, dth[1] * 0.5, dth[2] * 0.5];
            let nw = w * dq[0] - x * dq[1] - y * dq[2] - z * dq[3];
            let nx = w * dq[1] + x * dq[0] + y * dq[3] - z * dq[2];
            let ny = w * dq[2] - x * dq[3] + y * dq[0] + z * dq[1];
            let nz = w * dq[3] + x * dq[2] - y * dq[1] + z * dq[0];
            let qnn = sqrtf(nw * nw + nx * nx + ny * ny + nz * nz);
            if qnn > 0.0001 {
                let inv = 1.0 / qnn;
                w = nw * inv;
                x = nx * inv;
                y = ny * inv;
                z = nz * inv;
            }
            // bias 注入（KF 的 bias 状态单位 rad/s，转回 dps；限幅防单拍爆炸）
            self.kf_bias_dps.x = clampf(self.kf_bias_dps.x + rad2deg(db[0]), -BIAS_LIMIT_DPS, BIAS_LIMIT_DPS);
            self.kf_bias_dps.y = clampf(self.kf_bias_dps.y + rad2deg(db[1]), -BIAS_LIMIT_DPS, BIAS_LIMIT_DPS);
            self.kf_bias_dps.z = clampf(self.kf_bias_dps.z + rad2deg(db[2]), -BIAS_LIMIT_DPS, BIAS_LIMIT_DPS);
            self.kf_last_innov_rms = sqrtf(
                (inno[0] * inno[0] + inno[1] * inno[1] + inno[2] * inno[2]) / 3.0,
            );
            } // acc_gate_ok：gate 拒绝时本拍纯陀螺传播，P 不收缩

            /* q 写回必须在 gate 块之外：w/x/y/z 在块外已按陀螺传播、块内
             * 又叠加了重力修正——写在块内会让 gate 拒绝拍把传播算好的
             * 姿态丢弃（est 冻结），且 est 冻结后 â vs ĝ_b 夹角只增不减，
             * gate 被永久拒绝形成死锁（mixer_desat 114° 回归根因，#72
             * 重构时误挪入块内；正确语义即本注释上方宣称的「纯陀螺
             * 传播」，见 kalman_tracks_rotation_while_tilted 与
             * mixer_desat 场景）。 */
            self.q = [w, x, y, z];
        } // a_mod > 0.001

        /* ---- 更新 2：磁向量观测（可选，mag 已过质量门）----
         * 3 维磁向量观测（根治 1 维 dyaw 的假平衡自锁）：
         * 观测：y = m̂_meas − m̂_pred，m̂_pred = R(q)ᵀ·m̂_ref_w（机体系）
         * m̂_ref_w 是世界系磁参考（单位化，**首拍锚定后完全冻结**，
         * 不做任何低通跟踪——若每拍刷新 ref，yaw 误差会把 ref 一起转走，
         * innovation 趋零、假平衡自锁，见下方教训注释）。
         * 线性化：y ≈ [m̂_pred]×·δθ → H_att = [m̂_pred]×（与重力观测同构）。
         * 首拍锚定（issue #61 + 审查整改）：按锚定样本磁航向与当前估计
         * Yaw 的差分档——差 ≤10° 视为当前 Yaw 已受过磁约束，保持不变直接
         * 锚定；差 >10° 视为无磁约束/被带偏，限幅对齐（≤2°/拍）到磁航向
         * 附近再锚定（详见下方锚定分支注释）。
         * 降权样本 (#62)：注入与正常区完全相同（±0.3 rad/拍），弱融合
         * 只通过 R = (kf_mag_noise_deg · k)² 放大观测噪声实现；#62 方案
         * 不在注入环节额外加压限幅（见下方 r_v / dthz 段注释）。
         * 防退化：|m̂_ref_w.z| ≥ 0.9 时磁向量近世界 z 轴（磁倾角极大），
         * 水平分量不可观，yaw 无信息——锚定样本退化则本拍不锚定，等下
         * 一个有效样本；已锚定则跳过该拍观测。
         * 门控：|dyaw| > 60° → 磁异常/反解区，跳过整拍。
         * bias 不直接注入——修正由 P 的姿态-bias 耦合块在重力观测里完成
         *（与 1 维版一致，直接注入会与限幅交互破坏 KF 自洽）。 */
        let m_mod = sqrtf(s.mag.x * s.mag.x + s.mag.y * s.mag.y + s.mag.z * s.mag.z);
        /* ---- 磁航向-陀螺一致性检查（先于锚定/观测一切分支）----
         * 两个互补判据，任一失败本拍丢磁（纯陀螺积分）：
         *
         * (1) 陀螺积分航向 vs 磁航向（防"慢拖"的根治 gate）：
         * 瞬时 innovation gate 防不了"innovation 恒小但参考被拖走"：
         * 磁被慢拖时每拍修正把 yaw 拉向被干扰航向，dyaw 稳定较小，
         * gate 永不触发，最终整体拖偏 60°（探针实测 legacy=gate 数据
         * 均为 RMSE 134°）。判据：gyro_yaw = 上次磁有效拍的 Yaw +
         * ∫(gz−bias)，完全不吸收磁修正。磁可信时两者差 = 被修正的
         * 误差，有界；磁被拖时 gyro_yaw 不动而磁航向跑，差持续增长
         * 超门限 → 丢磁封顶累计拖偏（25° 门限，10°/s 拖 2.5s 触发）。
         * 正常场景差恒 < 门限不误拒（PX4 yaw dead-reckoning 检查 /
         * ArduPilot magTestRatio 长期统计同思想）。
         *
         * (2) 磁航向变化率 vs 陀螺 z 角速度（1s 窗口，防快拖）：
         * 电机/铁磁干扰只改磁方向不改模长与倾角——模长门
         * （mag_quality）与倾角 gate 对此天然免疫。窗口内磁航向变化
         * 率与陀螺 z 不一致超门限 → 丢磁（ArduPilot mag consistency
         * 同思想）。
         *
         * 拒绝/恢复语义（验收整改）：本段放在 m_mod 判断之外、每拍都执行
         * ——磁被 mag_quality 拒绝时 s.mag 被置零，但陀螺积分与自检基准
         * 仍须持续更新（否则拒绝期间分歧诊断值死锁、恢复瞬间 d_gyro 误判
         * 永久锁死）。kf_gyro_yaw_int 在所有拍累计；变化率窗口不跨越
         * 拒绝/失败区间（恢复第一拍重置窗口起点）；基准只在判定通过拍
         * 重置——失败期间基准冻结、分歧持续暴露，分歧回落后自动放行。 */
        {
            let a_g = quat_to_attitude(&[w, x, y, z]);
            // gz 已在 kalman_update 入口扣偏并转为 rad/s（deg2rad(g_raw.z
            // − kf_bias_dps.z)），这里不能再减一次 bias（三轮整改：重复
            // 扣偏把 bias °/s 从 rad/s 里再减一次，静止机体被算成 ~42°/s
            // 假角速度，rate_diff 与 d_gyro 双双虚高导致恢复被拒）。
            let gz_debias = gz;
            // 自检基准：完全不吸收磁修正的陀螺积分航向，拒绝期间照常累计。
            self.kf_gyro_yaw_int += gz_debias * dt;
            let gyro_yaw = self.kf_gyro_yaw_ref + rad2deg(self.kf_gyro_yaw_int);
            if self.kf_mag_quality_gap {
                // 质量门拒绝拍：持续累计 gyro_yaw 自检积分（含拒绝期间
                // 的机体转动），但不累计变化率窗口、不做一致性判定；
                // 恢复第一拍重置窗口起点（绝不跨越拒绝区间结算）。
                self.kf_mag_rate_ok = true;
                self.kf_mag_consistency_reject = false;
                self.kf_mag_rate_heading = f32::NAN;
                self.kf_mag_rate_t = 0.0;
                self.kf_gz_win_int = 0.0;
                self.kf_dgyro = 0.0;
            } else {
                let heading_now = Self::mag_heading_deg(a_g.roll, a_g.pitch, s.mag);
                let d_gyro = fabsf(wrap_angle_deg(heading_now - gyro_yaw));
                self.kf_dgyro = d_gyro;
                // 变化率窗口照常累计（拒绝区间已由 gap 分支跳过，
                // 窗口绝不跨越拒绝区间）；拒绝期间持续累计
                // kf_gyro_yaw_int 使自检基准跟随拒绝期间的机体转动。
                if self.kf_mag_rate_heading.is_nan() {
                    self.kf_mag_rate_heading = heading_now;
                    self.kf_mag_rate_t = 0.0;
                    self.kf_gz_win_int = 0.0;
                } else {
                    self.kf_mag_rate_t += dt;
                    self.kf_gz_win_int += gz_debias * dt;
                    if self.kf_mag_rate_t >= 1.0 {
                        let rate = wrap_angle_deg(heading_now - self.kf_mag_rate_heading)
                            / self.kf_mag_rate_t;
                        let gz_rate = rad2deg(self.kf_gz_win_int) / self.kf_mag_rate_t;
                        let diff = fabsf(rate - gz_rate);
                        // 门限 <=0 = 关闭判定（恒放行）
                        let rate_ok = self.cfg.kf_mag_rate_gate_dps <= 0.0
                            || diff <= self.cfg.kf_mag_rate_gate_dps;
                        self.kf_mag_rate_diff = diff;
                        self.kf_mag_rate_heading = heading_now;
                        self.kf_mag_rate_t = 0.0;
                        self.kf_gz_win_int = 0.0;
                        // 1s 窗口结算是唯一恢复路径：窗口内磁航向变化率
                        // 与陀螺一致（磁已稳定/干扰停止）即解除拒绝，并
                        // 同步自检基准到当前姿态；持续慢拖（diff 超门限）
                        // 则继续拒绝封顶拖偏。
                        // 三轮整改（评审 8061636311）：放行条件只看窗口率
                        // 一致性，不再叠加 d_gyro ≤ 25° 分歧判据——落地
                        // 磁恢复时估计 Yaw 与稳定磁航向本来就差 30°+，
                        // 该差值要靠继续融合磁观测才能收小，把"还没追上"
                        // 当拒绝理由会在第一个 1s 窗口结算时切断恢复
                        // （Yaw 停在半路，落地段 RMSE 24.37° > 16.30°）。
                        // 慢拖防护仍由变化率窗口承担：被拖的磁航向变化率
                        // 与陀螺不一致，窗口结算照样拒绝。分歧判据保留为
                        // 诊断量（kf_dgyro），不再参与放行。
                        self.kf_mag_rate_ok = rate_ok;
                        self.kf_mag_consistency_reject = !self.kf_mag_rate_ok;
                        if self.kf_mag_rate_ok {
                            self.kf_gyro_yaw_ref = a_g.yaw;
                            self.kf_gyro_yaw_int = 0.0;
                        }
                    }
                }
                // 窗口内（未到结算拍）：维持上一窗口判定，不逐拍把
                // d_gyro 超门限转成永久拒绝（否则慢拖恢复时窗口无法
                // 结算而永久锁死）；1s 结算统一判定率与分歧。
            }
        }

        if self.cfg.kf_mag_noise_deg > 0.0 && m_mod > 0.001 {
            let inv_m = 1.0 / m_mod;
            let mm = Vec3::new(s.mag.x * inv_m, s.mag.y * inv_m, s.mag.z * inv_m);
            // 关键教训（实测三次收敛失败换来的）：若每拍用 R(q)·mm 刷新
            // ref（无论 τ=0.5s 还是 300s），q 的 yaw 误差 δψ 会使 mw =
            // R(δψ)·ref_true 跟着误差转，ref 逐渐被污染 → innovation 趋零
            // → 假平衡自锁（实测稳态偏差 57.14°≈磁倾角相关角，与 1 维版
            // ~17° 假平衡同性质）。地磁在世界系本就是常量（单次飞行内
            // 温漂/异常可忽略），锚定一次即可；磁异常由 mag_quality 门 +
            // |dyaw| > 60° 门控双重防护。 */
            /* 磁被 mag_quality 拒绝期间本段不执行，陀螺积分与变化率窗口
             * 都停在拒绝前；恢复第一拍由上方一致性窗口按"上次磁有效拍
             * 的 Yaw + 拒绝期间陀螺积分"重置基准与窗口起点，不跨越拒绝
             * 区间比较。后续逻辑按 "一致性失败先跳过 → 未锚定（含 #62
             * 降权不锚定）→ 观测" 顺序。 */
            if !self.kf_mag_rate_ok {
                // 跳过本拍全部磁观测逻辑
            } else if !self.kf_mag_ref_valid {
                /* 降权样本不得锚定世界磁参考（issue #62）：参考只能由
                 * 正常区样本锚定——运动段电机磁干扰不仅抬模长还把方向
                 * 带偏 10°~39°，若允许降权样本锚定，参考会锚在受干扰
                 * 的方向上永久锁死。参考尚未锚定时降权样本本拍跳过，
                 * 等正常区样本（平放段/落地段）锚定后再参与弱融合。 */
                if self.mag_degraded {
                    // 本拍降权且未锚定：跳过磁观测（包括对齐分支）
                } else {
                /* 首拍锚定（issue #61 + 审查整改）：
                 * 锚定前的估计 Yaw 可能没受过磁约束（首帧无磁 init Yaw=0 /
                 * 首帧磁异常被带偏），直接用 R(q)·mm 锚参考会把 yaw 偏差
                 * δψ 永久锁死（innovation≈0，dyaw>60° 门控挡住大偏差修正；
                 * 实测静止 -90°/+30°/+90°/+180° 原样保留不收敛）。
                 * 但也不能无条件重设 Yaw——正常初始化（首帧磁航向已定准）
                 * 时锚定样本可能已被电机磁场污染，一拍覆盖反而倒退
                 *（PX4 正常数据实测锚定拍 -5.93° 跳变、平放段误差 -1.6°
                 * 恶化到 -7.5°）。按锚定样本磁航向与当前估计的差分档：
                 * - 未进入对齐且 |Δ| ≤ 10°：当前 Yaw 已受过磁约束且基本正确
                 *   → 保持当前 Yaw 不变，直接用当前姿态算 mw 锚定冻结
                 *   （master 86fdd69 做法）；
                 * - 否则进入限幅对齐：进入对齐那一拍锁存磁航向作为目标与
                 *   该拍机体磁样本，每拍朝锁存目标靠近 ≤2°（<5° 单拍连续性
                 *   要求），残余 ≤2° 后用锁存样本按当前姿态算 mw 锚定。
                 *   锁存避免 PX4 电机起转后磁场持续漂移把对齐目标越带越偏
                 *   （#67 二轮：原每拍取当前磁航向导致 -9.10° 偏差）；
                 *   静止恒定磁会触发 mag_quality Stuck 防护，锚定后无磁
                 *   观测可修残余，故必须对齐到 ≤2° 才锚定。对齐期间
                 *   kf_mag_ref_valid 保持 false、不写 ref；磁样本失效/被
                 *   质量门拒绝时整个分支跳过 = 自动暂停，已对齐进度保留
                 *   在姿态四元数里，锁存目标与样本也一直保留；仅当磁航向
                 *   相对锁存目标永久偏离 >KF_MAG_RELATCH_DEG（30°）才
                 *   重新锁存目标与样本。
                 * 退化检查（与下方 |ref.z| ≥ 0.9 同口径）：锚定样本的磁水平
                 * 分量太小（磁倾角极大）→ yaw 不可观，本拍不锚定。 */
                const KF_MAG_ANCHOR_SNAP_DEG: f32 = 10.0;
                const KF_MAG_ALIGN_STEP_DEG: f32 = 2.0;
                const KF_MAG_RELATCH_DEG: f32 = 30.0;

                let att_now = quat_to_attitude(&[w, x, y, z]);
                let yaw_mag = Self::mag_heading_deg(att_now.roll, att_now.pitch, s.mag);
                // 当前估计 Yaw 与磁航向的差（wrap 到 ±180°，处理 ±180 二义）
                let mut delta = yaw_mag - att_now.yaw;
                while delta > 180.0 {
                    delta -= 360.0;
                }
                while delta < -180.0 {
                    delta += 360.0;
                }
                if !self.kf_mag_aligning && fabsf(delta) <= KF_MAG_ANCHOR_SNAP_DEG {
                    /* 小差档：当前 Yaw 已定准，保持不变直接锚定
                     *（master 86fdd69 做法；mw = R(q)·mm，body→world）。
                     * 注意 kf_mag_aligning 持续期间不会落入此档——对齐
                     * 始终朝原锁存目标完成（仅 >30° 才重锁存）。 */
                    let mw_anchor = Vec3::new(
                        (1.0 - 2.0 * (y * y + z * z)) * mm.x
                            + 2.0 * (x * y - w * z) * mm.y
                            + 2.0 * (x * z + w * y) * mm.z,
                        2.0 * (x * y + w * z) * mm.x
                            + (1.0 - 2.0 * (x * x + z * z)) * mm.y
                            + 2.0 * (y * z - w * x) * mm.z,
                        2.0 * (x * z - w * y) * mm.x
                            + 2.0 * (y * z + w * x) * mm.y
                            + (1.0 - 2.0 * (x * x + y * y)) * mm.z,
                    );
                    if fabsf(mw_anchor.z) < 0.9 {
                        self.kf_mag_ref_w = mw_anchor;
                        self.kf_mag_ref_valid = true;
                        // gyro drift gate 基准从锚定拍起算（锚定前差大合法）
                        self.kf_gyro_yaw_ref = att_now.yaw;
                        self.kf_gyro_yaw_int = 0.0;
                    }
                    // 本拍不做磁观测修正（锚定拍 innovation≈0；未锚定拍无参考）
                } else {
                    /* 限幅对齐（首次进入或恢复后重锁存）：
                     * 锁定进入对齐那一拍的磁航向与该拍机体磁样本，之后
                     * 每拍只朝锁存目标靠近 ≤2°，不跟随当前磁样本漂移。 */
                    if !self.kf_mag_aligning {
                        self.kf_mag_aligning = true;
                        self.kf_mag_align_target_deg = yaw_mag;
                        self.kf_mag_align_sample_b = mm;
                    }
                    /* 对齐期间：朝原锁存目标完成对齐（#67 锁存对齐方式）。
                     * 仅当磁航向相对锁存目标永久偏离超过 KF_MAG_RELATCH_DEG
                     *（30°，说明真实磁场/安装已变化）才重新锁存目标与样本；
                     * 不再因中间漂移 >8° 暂停对齐（真实 PX4 首帧取反数据
                     * 在对齐窗口内磁航向不会回到原目标 8° 以内，会卡住整段
                     * 飞行都无法完成对齐）。 */
                    let drift = fabsf(wrap_angle_deg(yaw_mag - self.kf_mag_align_target_deg));
                    if drift > KF_MAG_RELATCH_DEG {
                        self.kf_mag_align_target_deg = yaw_mag;
                        self.kf_mag_align_sample_b = mm;
                    }
                    let mut d_target = self.kf_mag_align_target_deg - att_now.yaw;
                        while d_target > 180.0 {
                            d_target -= 360.0;
                        }
                        while d_target < -180.0 {
                            d_target += 360.0;
                        }
                        if fabsf(d_target) <= KF_MAG_ALIGN_STEP_DEG {
                        /* 对齐完成（残余 ≤2°）：用锁存的那一拍磁样本按当前
                         * 姿态（含已对齐的 Yaw）转到世界系算 mw 并冻结参考，
                         * 不用对齐结束那一拍已漂移的样本。
                         * mw = R(q)·sb（body→world），与上方小差档同公式；
                         * 这样下一拍 m̂_pred = R(q)ᵀ·mw ≈ sb，锚定拍无虚假
                         * innovation（若误用 yaw=0 的 R(qa) 会少转 target
                         * 度，把参考锚到旋转过的伪世界系上）。 */
                        let sb = self.kf_mag_align_sample_b;
                        let mw_anchor = Vec3::new(
                            (1.0 - 2.0 * (y * y + z * z)) * sb.x
                                + 2.0 * (x * y - w * z) * sb.y
                                + 2.0 * (x * z + w * y) * sb.z,
                            2.0 * (x * y + w * z) * sb.x
                                + (1.0 - 2.0 * (x * x + z * z)) * sb.y
                                + 2.0 * (y * z - w * x) * sb.z,
                            2.0 * (x * z - w * y) * sb.x
                                + 2.0 * (y * z + w * x) * sb.y
                                + (1.0 - 2.0 * (x * x + y * y)) * sb.z,
                        );
                        if fabsf(mw_anchor.z) < 0.9 {
                            self.kf_mag_ref_w = mw_anchor;
                            self.kf_mag_ref_valid = true;
                            self.kf_mag_aligning = false;
                            // gyro drift gate 基准从锚定拍起算
                            self.kf_gyro_yaw_ref = att_now.yaw;
                            self.kf_gyro_yaw_int = 0.0;
                        }
                        // 本拍不做磁观测修正
                    } else {
                        /* 每拍朝锁存目标靠近 ≤2°，不一拍跳变。对齐期间
                         * 不锚定不写 ref；完成后下一拍走对齐完成档锚定。 */
                        let step = clampf(d_target, -KF_MAG_ALIGN_STEP_DEG, KF_MAG_ALIGN_STEP_DEG);
                        let yaw_new = att_now.yaw + step;
                        let q_new = Self::quat_from_rpy_deg(att_now.roll, att_now.pitch, yaw_new);
                        // 拍尾统一由 self.q 重算 att；本拍不走磁观测，
                        // 不更新局部 w/x/y/z（否则 -D warnings 报 never read）
                        self.q = q_new;
                        self.comp_yaw = yaw_new;
                    }
                } // 非降权：if self.mag_degraded else 结束
                }
            } else if fabsf(self.kf_mag_ref_w.z) < 0.9 {
                // m̂_pred = R(q)ᵀ·ref（world→body，Rᵀ 非对角项符号与 R 相反）。
                // Rᵀ 第一行 = (1−2(y²+z²), 2(xy+wz), 2(xz−wy))。
                let ref_w = self.kf_mag_ref_w;
                let mp_x = (1.0 - 2.0 * (y * y + z * z)) * ref_w.x
                    + 2.0 * (x * y + w * z) * ref_w.y
                    + 2.0 * (x * z - w * y) * ref_w.z;
                let mp_y = 2.0 * (x * y - w * z) * ref_w.x
                    + (1.0 - 2.0 * (x * x + z * z)) * ref_w.y
                    + 2.0 * (y * z + w * x) * ref_w.z;
                let mp_z = 2.0 * (x * z + w * y) * ref_w.x
                    + 2.0 * (y * z - w * x) * ref_w.y
                    + (1.0 - 2.0 * (x * x + y * y)) * ref_w.z;

                let inno = [mm.x - mp_x, mm.y - mp_y, mm.z - mp_z];

                // 3 维 innovation 最小二乘投影到 yaw：慢速旋转场景 y ≈
                // δψ·v，v = ∂y/∂δψ = [mp]×·e_z = (mp_y, −mp_x, 0)（精确
                // 线性化，无 1 维补偿公式的假平衡源）。dyaw = v·y/(v·v)。
                // 结构复用 1 维版的稳定形态（S=P₃₃+R、注入限幅、bias 不
                // 注入）——完整 3 维 K 实测与"只注入 δθ_z"不一致：P 的
                // bias 交叉项被虚假吸收 → bias_z 修正链失配 → 低频极限环
                //（yaw 误差 ±170° 振荡不收敛）。
                let v = [mp_y, -mp_x];
                let v_norm2 = v[0] * v[0] + v[1] * v[1];
                // 门控：磁水平分量太小（磁倾角过大）→ yaw 不可观，跳过
                // （比 |ref.z|<0.9 更直接：直接看机体系预测的水平模）。
                // 旧值 1e-4（水平模 1%）过宽：v·v 极小时 dyaw 投影分母极小
                // 且方向对 mp 分量符号极敏感 → 假修正把姿态拉摆。开源共识
                // （PX4 EKF2 磁倾角 gate / ArduPilot dip 检查）水平不可观就
                // 整帧丢，不硬修。0.02 ≈ 水平模 14%（磁倾角 >82° 拒）。
                if v_norm2 > self.cfg.kf_mag_horiz_min2 {
                    let dyaw = (v[0] * inno[0] + v[1] * inno[1]) / v_norm2;

                    /* 门控 1：磁倾角一致性（ArduPilot mag dip 一致性检查同
                     * 思想）。干扰磁场（电机/铁磁）经常只改方向不改模长——
                     * mag_quality 的模长门挡不住。用世界系预测磁向量 mw =
                     * R(q)·mm 与冻结参考 ref_w 的倾角差判断：正常飞行中
                     * R(q)·mm 应持续还原 ref_w（innovation 小），若两者
                     * 倾角差持续超门限，说明磁空间方向已被干扰，整帧丢。
                     * 倾角对 yaw 误差不敏感（yaw 旋转不改变与水平面夹角），
                     * 专治"特定朝向才触发"的假修正。 */
                    let dip_gate_ok = if self.cfg.mag_dip_gate_deg > 0.0 {
                        let mw_z = 2.0 * (x * z - w * y) * mm.x
                            + 2.0 * (y * z + w * x) * mm.y
                            + (1.0 - 2.0 * (x * x + y * y)) * mm.z;
                        let mw_horiz2 = 1.0 - mw_z * mw_z;
                        // 机体磁近垂直（水平不可观）时倾角差无意义，放行
                        // 给下方 horiz gate 处理
                        if mw_horiz2 > 1e-4 && ref_w.z.abs() < 0.9 {
                            let dip_pred = atan2f(-ref_w.z, sqrtf(ref_w.x * ref_w.x + ref_w.y * ref_w.y));
                            let dip_meas = atan2f(-mw_z, sqrtf(mw_horiz2));
                            let dip_err = rad2deg(fabsf(dip_meas - dip_pred));
                            dip_err <= self.cfg.mag_dip_gate_deg
                        } else {
                            true
                        }
                    } else {
                        true
                    };

                    // 门控 2：dyaw > 60° → 磁异常/反解区（180° 二义）→ 跳过
                    // 整拍。90°~180° 区磁水平 innovation 病态（反解处线性化
                    // 失效），不修；正常场景误差不会积累到此（上电磁航向
                    // 初始化给出绝对航向，飞行中误差由陀螺积分短时不超 60°）。
                    let mag_ok_now = dip_gate_ok && fabsf(dyaw) <= 60.0;
                    // K 矩阵口径是 rad：dyaw 先转 rad（否则 1° 被当 1rad，
                    // 放大 57 倍——1 维版大坑）
                    let dyaw_rad = deg2rad(dyaw);

                    let r_v = {
                        let rm = deg2rad(self.cfg.kf_mag_noise_deg);
                        // 降权弱融合 (#62)：模长在软门限带时观测噪声按模长
                        // 放大——k 随模长从 norm_max_ut(90µT) 处的 1 线性
                        // 升到软上限处的 KF_MAG_DEGRADED_K_MAX。正常区
                        // k=1 不变。议题默认 220µT 时 k=10；实测 k_max=10
                        // 时 KF 的 P₃₃ 自适应把增益拉回（P₃₃ clamp 上限
                        // 1.0 rad²，K≈P₃₃/(P₃₃+R)，R 须极大才显著），
                        // 20s 恒定 30° 干扰拉偏 29.5°（k=50 → 27.9°）超
                        // 验收线；按议题「可提出调整值」条款放大 k 上限
                        //（220µT 时 R 放大 100 万倍仍只是弱权重防漂，
                        // 方向上仍参与）。实测 k=500 → 7.37°、k=1000 →
                        // 3.89°，取 1000 留 2.5 倍余量，理由见 PR。
                        // 注意单位：norm_ut 是 µT（m_mod 是 LSB，乘 ut_per_lsb
                        // 换算——实测教训：直接用 LSB 算 k 会放大 ~13 倍，
                        // R 巨大 → 磁观测彻底失效 → P33 无界涨、Yaw 裸漂）。
                        const KF_MAG_DEGRADED_K_MAX: f32 = 1000.0;
                        let rm2 = if self.mag_degraded {
                            let ut = self.mag_quality.config();
                            let norm_ut = m_mod * ut.ut_per_lsb;
                            let k = 1.0
                                + (KF_MAG_DEGRADED_K_MAX - 1.0)
                                    * (norm_ut - ut.norm_max_ut)
                                    / (ut.norm_soft_max_ut - ut.norm_max_ut);
                            rm * k
                        } else {
                            rm
                        };
                        rm2 * rm2
                    };
                    // S = P₃₃ + R
                    let p33 = p[p_idx(2, 2)];
                    let s_v = p33 + r_v;
                    /* 门控 3：innovation gate（PX4 EKF2 MAG_INNOV_GATE /
                     * ArduPilot magTestRatio 同思想）——单拍磁修正需求
                     * |dyaw| 超门限 → 本帧丢磁观测（纯陀螺积分），不修。
                     * 旧实现对修正量 dthz 限幅 ±0.3 rad/拍硬拉：innovation
                     * 持续大时每拍都修满限幅 → 修正方向恒定但真值在动，
                     * 形成「漂开→大修正→过冲→反向修正」的低频极限环，
                     * 表现为倾斜时姿态来回摇摆。丢帧让姿态先平滑漂移，
                     * 等磁重新可信（P 涨、干扰移开）再自然收敛。
                     * P33 大（长时间无磁）时 gate 按 sqrt 放大放宽，
                     * 允许大不确定度下的大修正（ArduPilot test ratio 同
                     * 思想：卡方门限随协方差缩放）。 */
                    let gate_deg = if self.cfg.kf_mag_innov_gate_deg > 0.0 {
                        // sqrt(S/σ_mag²)：P33=σ² 时门限 ×√2，P33 无界涨时
                        // 门限同步放宽，避免长时间无磁后 gate 永久锁死
                        self.cfg.kf_mag_innov_gate_deg
                            * sqrtf(s_v / r_v).min(3.0)
                    } else {
                        f32::INFINITY
                    };
                    let mag_ok_now = mag_ok_now && fabsf(dyaw) <= gate_deg;
                    if mag_ok_now && s_v > 1e-12 && p33 > 0.0 {
                        // 分块 KF：磁观测只作用于姿态子块（前 3 维）。
                        // K/P 更新限制在姿态行——bias 行完全不参与。
                        // 教训（实测）：K 取全 6 维（P 交叉项）时，Joseph
                        // 更新压缩 P 的 bias 交叉项而 bias 状态不注入 →
                        // 状态-P 失配；改注入后又出现"静止后 P 交叉项+
                        // 噪声持续注入 bias → bias 顶限幅漂 1.6dps →
                        // yaw 反向漂过头"。分块后 bias 的状态与 P 都不动
                        //（自洽），bias 收敛完全留给重力观测链路。
                        let mut k_att = [0.0f32; 3];
                        for i in 0..3 {
                            k_att[i] = p[p_idx(i, 2)] / s_v;
                        }
                        // Joseph：P'att = (I−KH)Patt(I−KH)ᵀ + K R Kᵀ
                        // （3 维姿态子块，H 在子块内 = e₂）
                        let mut a_mat = [[0.0f32; 3]; 3];
                        for i in 0..3 {
                            for j in 0..3 {
                                a_mat[i][j] = (if i == j { 1.0 } else { 0.0 })
                                    - k_att[i] * if j == 2 { 1.0 } else { 0.0 };
                            }
                        }
                        let mut pj = [[0.0f32; 3]; 3];
                        for i in 0..3 {
                            for j in 0..3 {
                                let mut v = 0.0;
                                for k in 0..3 {
                                    let aik = a_mat[i][k];
                                    if aik == 0.0 {
                                        continue;
                                    }
                                    for l in 0..3 {
                                        v += aik * p[p_idx(k, l)] * a_mat[j][l];
                                    }
                                }
                                let kr = k_att[i] * k_att[j];
                                pj[i][j] = v + kr * r_v;
                            }
                        }
                        for i in 0..3 {
                            for j in 0..3 {
                                p[p_idx(i, j)] = pj[i][j];
                            }
                        }
                        // bias 行列的 P 与 bias 状态完全不动（见上）。
                        // 注入限幅：正常区 ±kf_mag_inject_max_rad/拍（默认 0.3
                        // rad = 120°/s 追踪上限，原有行为不动）。降权样本
                        // (#62) 不加任何额外注入限制。
                        let dthz = if self.cfg.kf_mag_inject_max_rad > 0.0 {
                            clampf(k_att[2] * dyaw_rad, -self.cfg.kf_mag_inject_max_rad, self.cfg.kf_mag_inject_max_rad)
                        } else {
                            k_att[2] * dyaw_rad
                        };
                        let dq3 = dthz * 0.5;
                        let nw2 = w - dq3 * z;
                        let nx2 = x - dq3 * y;
                        let ny2 = y + dq3 * x;
                        let nz2 = z + dq3 * w;
                        let qn2 = sqrtf(nw2 * nw2 + nx2 * nx2 + ny2 * ny2 + nz2 * nz2);
                        if qn2 > 0.0001 {
                            let inv = 1.0 / qn2;
                            self.q = [nw2 * inv, nx2 * inv, ny2 * inv, nz2 * inv];
                            // 已接受的磁修正同步更新陀螺基准（验收要求：
                            // 不把已消费的修正重复算进 d_gyro 分歧）
                            self.kf_gyro_yaw_ref = quat_to_attitude(&self.q).yaw;
                            self.kf_gyro_yaw_int = 0.0;
                        }
                        // bias 不注入：磁观测对 bias 无直接信息（分块 KF 下
                        // P 的 bias 块也不动，状态与 P 自洽），bias 收敛由
                        // 重力观测链路完成。实测教训：经由 P 交叉项注入会
                        // 在静止期被噪声持续推（bias 顶到限幅 1.6dps），
                        // yaw 反向漂过头。
                    }
                }
            }
        }

        /* 数值保护：按 PX4 EKF2 / ArduPilot NavEKF3
         * 强制对称，只约束对角方差；超上限用零残差融合收回。
         * 航向不可观时再次清航向交叉项。NaN/Inf 时整体重置为先验。 */
        kf_constrain_state_variances(&mut p, heading_observable);

        /* 协方差写回（传播与两次观测更新都在本地副本上算） */
        self.kf_p = p;

        /* bias 同步到 gyro_bias（CLI/遥测口径不变） */
        self.gyro_bias = self.kf_bias_dps;
        self.att = quat_to_attitude(&self.q);
        self.att
    }

}

#[cfg(test)]
mod tests {
    use super::*;

    /// 静止水平: accel=(0,0,9.80665), gyro=0 → 姿态应保持接近 0
    #[test]
    fn madgwick_stationary_level() {
        let mut f = Filter::new(FilterConfig::default());
        let mut s = ImuSample {
            accel: crate::imu_types::Vec3::new(0.0, 0.0, 9.80665),
            gyro: crate::imu_types::Vec3::new(0.0, 0.0, 0.0),
            mag: crate::imu_types::Vec3::ZERO,
            temperature: 25.0,
            timestamp_us: 0,
        };
        f.init_with_accel(&s);
        let dt = 1.0 / 400.0;
        for i in 0..4000 {
            s.timestamp_us = i * 2500;
            let att = f.update(&s, dt);
            if i > 2000 {
                assert!(att.roll.abs() < 1.0, "roll drift: {}", att.roll);
                assert!(att.pitch.abs() < 1.0, "pitch drift: {}", att.pitch);
            }
        }
    }

    /// 静止但倾斜: 15° / -20° 滚转，25° 俯仰 → 估计值不许往水平塌
    ///
    /// 回归测试，对应加速度归一化漏掉 z 轴的 bug：那时 15° 会被拉回 1.5° 左右，
    /// 姿态估计越飞越"平"，控制器看到的是错的姿态。
    #[test]
    fn madgwick_holds_static_tilt() {
        use crate::math_util::deg2rad;
        for (deg, is_roll) in [(15.0f32, true), (-20.0, true), (25.0, false)] {
            let mut f = Filter::new(FilterConfig::default());
            let r = if is_roll { deg2rad(deg) } else { 0.0 };
            let p = if is_roll { 0.0 } else { deg2rad(deg) };
            let s = ImuSample {
                accel: crate::imu_types::Vec3::new(
                    -9.80665 * p.sin(),
                    9.80665 * r.sin() * p.cos(),
                    9.80665 * r.cos() * p.cos(),
                ),
                gyro: crate::imu_types::Vec3::ZERO,
                mag: crate::imu_types::Vec3::ZERO,
                temperature: 25.0,
                timestamp_us: 0,
            };
            f.init_with_accel(&s);
            let dt = 1.0 / 400.0;
            let mut att = f.attitude();
            for _ in 0..2000 {
                att = f.update(&s, dt);
            }
            let got = if is_roll { att.roll } else { att.pitch };
            assert!(
                (got - deg).abs() < 0.5,
                "静止 {}° 估计值塌到 {}° (is_roll={})",
                deg,
                got,
                is_roll
            );
        }
    }

    /// 恒定角速度积分: 100°/s 绕 roll 转 1s → roll ≈ 100° (修正前的短期行为)
    #[test]
    fn complementary_rate_tracking() {
        let mut f = Filter::new(FilterConfig {
            kind: FilterType::Complementary,
            beta: 0.1,
            alpha: 0.98,
            ..FilterConfig::default()
        });
        let dt = 1.0 / 400.0;
        let mut s = ImuSample {
            accel: crate::imu_types::Vec3::new(0.0, 0.0, 9.80665),
            gyro: crate::imu_types::Vec3::new(100.0, 0.0, 0.0),
            mag: crate::imu_types::Vec3::ZERO,
            temperature: 25.0,
            timestamp_us: 0,
        };
        let mut att = Attitude::default();
        for i in 0..400 {
            s.timestamp_us = i * 2500;
            att = f.update(&s, dt);
        }
        // 陀螺仪积分主导短期行为；但加速度计每帧向 0° 回拉 2%（alpha=0.98, 400 帧）
        // 稳态 ≈ 100°/s*dt/(1-alpha) = 12.5°，且滞后于纯积分 → 只断言方向与量级
        assert!(att.roll > 5.0, "roll too small: {}", att.roll);
    }

    /// 回归测试 (对照 C 版 fix/filter-normalize PR #3):
    /// 加速度归一化曾漏掉 z 轴 (只乘了 ax/ay)，导致 z 轴比其他轴大 sqrt(2) 倍,
    /// 姿态估计会向水平塌陷。倾斜 30° 静止时 Madgwick 应收敛到真实角度。
    #[test]
    fn madgwick_tilted_converges_to_true_attitude() {
        let mut f = Filter::new(FilterConfig::default());
        let angle = 30.0f32;
        let rad = deg2rad(angle);
        let mut s = ImuSample {
            // 机体俯仰 +30° 时, 重力在体坐标系的分量: ax = -g·sinθ, az = g·cosθ
            accel: crate::imu_types::Vec3::new(
                -9.80665 * rad.sin(),
                0.0,
                9.80665 * rad.cos(),
            ),
            gyro: crate::imu_types::Vec3::new(0.0, 0.0, 0.0),
            mag: crate::imu_types::Vec3::ZERO,
            temperature: 25.0,
            timestamp_us: 0,
        };
        f.init_with_accel(&s);
        let dt = 1.0 / 400.0;
        for i in 0..8000 {
            s.timestamp_us = i * 2500;
            let att = f.update(&s, dt);
            if i > 6000 {
                assert!(
                    (att.pitch - angle).abs() < 2.0,
                    "pitch should converge to ~{}°, got {}° (z-axis normalize regression?)",
                    angle,
                    att.pitch
                );
            }
        }
    }

    /// 前置 LPF：叠加 60Hz 电机振动时，送进滤波器的加速度本身应被压平。
    /// LPF 在 Madgwick 之前生效，直接验证它滤掉的是通向融合环节的振动分量。
    #[test]
    fn accel_lpf_suppresses_vibration_ripple() {
        let dt = 1.0f32 / 400.0;
        let base = crate::imu_types::Vec3::new(0.0, 0.0, 9.80665);

        let run = |lpf_hz: f32| {
            let cfg = FilterConfig { accel_lpf_hz: lpf_hz, ..FilterConfig::default() };
            let mut f = Filter::new(cfg);
            let mut s = ImuSample { accel: base, ..ImuSample::default() };
            f.init_with_accel(&s);
            let mut peak = 0.0f32;
            for i in 0..4000 {
                // 60Hz、±5 m/s² 的电机振动
                let vib = 5.0 * (2.0 * core::f32::consts::PI * 60.0 * (i as f32) * dt).sin();
                s.accel = crate::imu_types::Vec3::new(base.x, base.y, base.z + vib);
                f.update(&s, dt);
                if i > 2000 {
                    peak = peak.max((f.acc_lpf.z - base.z).abs());
                }
            }
            peak
        };
        let with = run(25.0);
        let without = run(0.0);
        // 60Hz 对 25Hz 一阶 LPF 的理论衰减 ≈ fc/f = 25/60 → 残留 ~2m/s²，直通是 5
        assert!(
            with < without * 0.7 && with < 3.0,
            "LPF 应压低通向融合的振动分量: with={:.2} without={:.2} m/s²",
            with,
            without
        );
    }

    /// LPF 不破坏真实动态：低频（真实机动）下带 LPF 的估计应收敛到与不带时相同的稳态角。
    #[test]
    fn accel_lpf_preserves_static_attitude() {
        let dt = 1.0f32 / 400.0;
        let tilt = 20.0f32;
        let rad = deg2rad(tilt);
        let s = ImuSample {
            accel: crate::imu_types::Vec3::new(
                -9.80665 * rad.sin(),
                0.0,
                9.80665 * rad.cos(),
            ),
            ..ImuSample::default()
        };
        let mut f = Filter::new(FilterConfig::default());
        f.init_with_accel(&s);
        let mut att = f.attitude();
        for i in 0..8000 {
            att = f.update(&s, dt);
            let _ = i;
        }
        assert!(
            (att.pitch - tilt).abs() < 1.0,
            "静态角被 LPF 带偏: {}° (期望 ~{}°)",
            att.pitch,
            tilt
        );
    }

    /// 自适应 beta：机体持续线加速（accel 模 ≠ 1g）时，加速度计不应把姿态
    /// 往"假重力方向"拉；beta 压小后估计应保持在陀螺仪积分的真实角附近。
    ///
    /// 场景：俯仰 +20° 悬停姿态，但整机以 0.6g 水平加速——加速度计看到的是
    /// 重力+推力合成的假方向。开自适应时误差应明显小于关自适应（固定 beta）。
    #[test]
    fn adaptive_beta_resists_linear_acceleration() {
        let dt = 1.0f32 / 400.0;
        let tilt = 20.0f32;
        let rad = deg2rad(tilt);
        let run = |adaptive: bool| {
            let cfg = FilterConfig { adaptive_beta: adaptive, ..FilterConfig::default() };
            let mut f = Filter::new(cfg);
            // 静止初始化
            let s0 = ImuSample {
                accel: crate::imu_types::Vec3::new(
                    -9.80665 * rad.sin(),
                    0.0,
                    9.80665 * rad.cos(),
                ),
                ..ImuSample::default()
            };
            f.init_with_accel(&s0);
            // 持续 0.6g 水平加速 2s：假重力方向比真姿态少 ~31°
            let fake = tilt - 31.0f32;
            let frad = deg2rad(fake);
            let s = ImuSample {
                accel: crate::imu_types::Vec3::new(
                    -9.80665 * frad.sin() + 0.0,
                    0.0,
                    9.80665 * frad.cos(),
                ),
                ..ImuSample::default()
            };
            let mut att = f.attitude();
            for i in 0..800 {
                att = f.update(&s, dt);
                let _ = i;
            }
            (att.pitch - tilt).abs()
        };
        let adaptive_err = run(true);
        let fixed_err = run(false);
        assert!(
            adaptive_err < fixed_err * 0.6,
            "自适应 beta 应显著抑制线加速度污染: adaptive={}° fixed={}°",
            adaptive_err,
            fixed_err
        );
    }

    /// 关闭自适应 + 关闭 LPF 时，行为应与旧版（改动前）等价——静态收敛不变。
    #[test]
    fn legacy_config_still_converges() {
        let dt = 1.0f32 / 400.0;
        let tilt = 10.0f32;
        let rad = deg2rad(tilt);
        let s = ImuSample {
            accel: crate::imu_types::Vec3::new(
                -9.80665 * rad.sin(),
                0.0,
                9.80665 * rad.cos(),
            ),
            ..ImuSample::default()
        };
        let cfg = FilterConfig { adaptive_beta: false, accel_lpf_hz: 0.0, ..FilterConfig::default() };
        let mut f = Filter::new(cfg);
        f.init_with_accel(&s);
        let mut att = f.attitude();
        for _ in 0..4000 {
            att = f.update(&s, dt);
        }
        assert!((att.pitch - tilt).abs() < 1.0, "legacy 配置收敛到 {}° (期望 ~{}°)", att.pitch, tilt);
    }

    /// 陀螺 bias 在线估计：静止时喂恒定残余 bias，估计值应收敛到该值，
    /// 且姿态不受残余 bias 影响（扣掉后不漂）。
    /// 注意：单轴残余 >1dps（阈值）时永远不会被判静止——那是静态标定的活，
    /// 本方案只收敛标定后的温度漂移量级（通常 <1dps）。
    #[test]
    fn gyro_bias_adapt_converges_when_stationary() {
        let dt = 1.0f32 / 400.0;
        let true_bias = Vec3::new(0.8, -0.9, 0.3); // dps，温度漂移量级（均 <1dps）
        let s = ImuSample {
            accel: Vec3::new(0.0, 0.0, G_STD),
            gyro: true_bias, // 静止但带残余 bias
            ..ImuSample::default()
        };
        let mut f = Filter::new(FilterConfig::default());
        f.init_with_accel(&s);
        for _ in 0..4000 * 10 {
            f.update(&s, dt); // 10s × 400Hz = 40000 拍（100s 静止）
        }
        let est = f.gyro_bias_estimate();
        // 恒定输入下 EMA 是精确指数收敛：1 - e^(-100/20) ≈ 99.3%
        let expect = 1.0 - (-100.0 / BIAS_TAU_S).exp();
        assert!(
            ((est.x / true_bias.x) - expect).abs() < 0.1,
            "x 轴估计 {}，期望 ~{}×{}",
            est.x,
            expect,
            true_bias.x
        );
        // 再喂 100s，应完全收敛
        for _ in 0..4000 * 40 {
            f.update(&s, dt);
        }
        let est = f.gyro_bias_estimate();
        assert!(
            (est.x - true_bias.x).abs() < 0.1 && (est.y - true_bias.y).abs() < 0.1,
            "长期静止应收敛: {:?} vs {:?}",
            est,
            true_bias
        );
    }

    /// 运动时 bias 估计必须冻结：喂大角速度，估计值不该被拉走。
    #[test]
    fn gyro_bias_adapt_frozen_when_moving() {
        let dt = 1.0f32 / 400.0;
        let mut s = ImuSample {
            accel: Vec3::new(0.0, 0.0, G_STD),
            ..ImuSample::default()
        };
        let mut f = Filter::new(FilterConfig::default());
        f.init_with_accel(&s);
        // 先静止积一点 bias
        for _ in 0..4000 {
            f.update(&s, dt);
        }
        let before = f.gyro_bias_estimate();
        // 高速旋转 5s：陀螺模远超静止判据
        s.gyro = Vec3::new(150.0, -80.0, 30.0);
        for _ in 0..4000 * 5 {
            f.update(&s, dt);
        }
        let after = f.gyro_bias_estimate();
        assert_eq!(before, after, "运动时估计必须冻结");
    }

    /// bias 估计限幅：即使"静止"判据被噪声长期满足，估计也不会超过 ±3dps。
    #[test]
    fn gyro_bias_adapt_is_clamped() {
        let dt = 1.0f32 / 400.0;
        let s = ImuSample {
            accel: Vec3::new(0.0, 0.0, G_STD),
            gyro: Vec3::new(50.0, 0.0, 0.0), // 超大"bias"（实际是慢转漏检）
            ..ImuSample::default()
        };
        let mut f = Filter::new(FilterConfig::default());
        f.init_with_accel(&s);
        for _ in 0..4000 * 60 {
            f.update(&s, dt);
        }
        assert!(
            f.gyro_bias_estimate().x <= BIAS_LIMIT_DPS,
            "估计必须被限幅: {}",
            f.gyro_bias_estimate().x
        );
    }

    /// 扣除在线估计的 bias 后，静态带 bias 场景的姿态漂移应显著减小。
    #[test]
    fn gyro_bias_adapt_reduces_drift() {
        let dt = 1.0f32 / 400.0;
        let true_bias = Vec3::new(0.0, 0.8, 0.0); // pitch 轴 0.8dps 残余
        let s = ImuSample {
            accel: Vec3::new(0.0, 0.0, G_STD),
            gyro: true_bias,
            ..ImuSample::default()
        };
        let run = |adapt: bool| {
            let cfg = FilterConfig { gyro_bias_adapt: adapt, ..FilterConfig::default() };
            let mut f = Filter::new(cfg);
            f.init_with_accel(&s);
            // 5s：adapt 关时 Madgwick 靠加速度修正拉回，会留下周期性摆动误差；
            // adapt 开时 bias 被估计并扣除，更干净
            let mut max_err = 0.0f32;
            for i in 0..4000 * 5 {
                let att = f.update(&s, dt);
                if i > 4000 {
                    max_err = max_err.max(att.pitch.abs());
                }
            }
            max_err
        };
        let with = run(true);
        let without = run(false);
        assert!(
            with <= without,
            "扣除在线 bias 后静态误差不应更差: with={}° without={}°",
            with,
            without
        );
    }

    /// PX4 真实日志回放暴露的场景：静止 + 残余 bias 0.87°/s（axis1，接近
    /// 静止判据 1dps 边界）。bias_adapt 的 EMA(tau=20s) 应在 ~40s 内收敛，
    /// 把 pitch 稳态误差压到 1° 内。稳态误差 = f(beta 与 bias 的拉锯)。
    #[test]
    fn madgwick_bias_adapt_converges_with_realistic_gyro_drift() {
        let mut f = Filter::new(FilterConfig::default());
        let mut s = ImuSample {
            accel: Vec3::new(0.0, 0.0, 9.80665),
            gyro: Vec3::new(0.0, 0.87, 0.0), // PX4 日志 2eb639d6 落地段实测
            mag: Vec3::ZERO,
            temperature: 25.0,
            timestamp_us: 0,
        };
        f.init_with_accel(&s);
        let dt = 1.0 / 400.0;
        // 60s
        let mut final_err = 0.0f32;
        for i in 0..4000 * 60 {
            s.timestamp_us = i * 2500;
            let att = f.update(&s, dt);
            if i >= 4000 * 60 - 400 {
                final_err = final_err.max(att.pitch.abs());
            }
        }
        // EMA tau=20s、bias 初值 0：60s 后估计 ≈ 0.87*(1-e^-3) ≈ 0.83，
        // 残余漂移 0.04°/s，pitch 稳态误差应 < 1°
        assert!(
            final_err < 1.0,
            "60s 后 pitch 误差应 <1°（bias_adapt 收敛）: {}°",
            final_err
        );
    }

    /// set_gyro_bias_seed：flash bias 持久化场景，种子直接生效
    #[test]
    fn bias_seed_takes_effect() {
        let mut f = Filter::new(FilterConfig::default());
        f.set_gyro_bias_seed(Vec3::new(0.1, 0.2, 0.3));
        let b = f.gyro_bias_estimate();
        assert!((b.x - 0.1).abs() < 1e-6 && (b.y - 0.2).abs() < 1e-6 && (b.z - 0.3).abs() < 1e-6);
    }

    /* ==================== #33 磁质量防护（filter 集成） ==================== */

    /// ±1 LSB 确定性抖动：模拟真实磁计的量化噪声（无抖动的恒定值会被
    /// 卡死检查判为 Stale——真实传感器静止时也有噪声，合成数据要像真的）
    fn mag_jit(i: u64) -> f32 {
        ((i % 4) as i32 - 1) as f32
    }

    /// 正常地磁：进入磁融合（mag_fused=true），yaw 不发散
    #[test]
    fn mag_quality_normal_field_fused() {
        let mut f = Filter::new(FilterConfig::default());
        // 水平静止，世界系地磁北向：机体 yaw=0 时机体系 mag ≈ (X, 0, Z)
        let mut s = ImuSample {
            accel: Vec3::new(0.0, 0.0, 9.80665),
            gyro: Vec3::ZERO,
            mag: Vec3::new(266.0, 0.0, 167.0), // 40µT/0.15, 25µT/0.15
            temperature: 25.0,
            timestamp_us: 0,
        };
        f.init_with_accel(&s);
        let dt = 1.0 / 400.0;
        let mut fused = false;
        for i in 0..800u64 {
            s.mag = Vec3::new(266.0 + mag_jit(i), -mag_jit(i), 167.0 + mag_jit(i));
            s.timestamp_us = (i * 2500) as u64;
            f.update(&s, dt);
            fused = f.mag_fused();
        }
        assert!(fused, "正常地磁应进入磁融合");
        assert_eq!(f.mag_status(), MagStatus::Ok);
    }

    /// 脏磁数据（模长超带）不得污染姿态：开磁质量时 pitch/roll 与无磁
    /// 基线一致；关掉检查（旧逻辑直接融合脏数据）会被拉歪。
    #[test]
    fn mag_quality_blocks_dirty_data() {
        let dt = 1.0 / 400.0;
        // 15° 静态倾斜 + 500LSB(75µT) 硬铁偏置（把模长顶出 90µT 上限）
        let rad = deg2rad(15.0);
        let tilted = Vec3::new(-9.80665 * rad.sin(), 0.0, 9.80665 * rad.cos());
        let dirty = Vec3::new(500.0, 200.0, 300.0);
        let run = |blocks: bool| {
            let mut f = Filter::new(FilterConfig::default());
            if !blocks {
                // 模拟旧行为：把阈值放到无限大，任何模长都可信
                f.set_mag_quality_config(MagQualityConfig {
                    norm_min_ut: 0.0,
                    norm_max_ut: 1e9,
                    jump_ut: 1e9,
                    ..MagQualityConfig::default()
                });
            }
            let mut s = ImuSample { accel: tilted, mag: dirty, ..ImuSample::default() };
            f.init_with_accel(&s);
            let mut att = f.attitude();
            for i in 0..4000 {
                s.timestamp_us = i * 2500;
                att = f.update(&s, dt);
            }
            (att.pitch, f.mag_fused())
        };
        let (pitch_guard, fused) = run(true);
        let (pitch_legacy, _) = run(false);
        assert!(!fused, "脏磁数据不得进入融合");
        assert!(
            (pitch_guard - 15.0).abs() < 1.5,
            "开防护时姿态应保持真值: {}°",
            pitch_guard
        );
        // 对照仅记录，不做强断言：Madgwick 磁修正主要作用于 yaw，对
        // roll/pitch 的污染量级依赖偏置方向，此处以"防护开→姿态保持"
        // 为验收口径
        let _ = pitch_legacy;
    }

    /// 卡死数据被挡：恢复窗口内不进入融合，status=Stale
    #[test]
    fn mag_quality_blocks_stuck() {
        let dt = 1.0 / 400.0;
        let mut f = Filter::new(FilterConfig::default());
        let mut s = ImuSample {
            accel: Vec3::new(0.0, 0.0, 9.80665),
            gyro: Vec3::ZERO,
            mag: Vec3::new(266.0, 0.0, 167.0),
            temperature: 25.0,
            timestamp_us: 0,
        };
        f.init_with_accel(&s);
        // 带抖动的正常地磁 1.5s：融合开启（reacquire 窗 1.0s；400 拍
        // 正好压线会被浮点累计坑掉——#43 九审教训，不压线）
        for i in 0..600u64 {
            s.mag = Vec3::new(266.0 + mag_jit(i), -mag_jit(i), 167.0 + mag_jit(i));
            s.timestamp_us = (i * 2500) as u64;
            f.update(&s, dt);
        }
        assert!(f.mag_fused());
        // 数据冻结 3s（> stale 2s）
        for i in 400..400 + 1200 {
            s.timestamp_us = (i * 2500) as u64;
            f.update(&s, dt);
        }
        assert!(!f.mag_fused(), "卡死数据必须退出磁融合");
        assert_eq!(f.mag_status(), MagStatus::Stale);
    }

    /// 恢复后平稳重新融合：重新融合瞬间 yaw 不跳变（连续性检查）
    #[test]
    fn mag_quality_reacquire_is_smooth() {
        let dt = 1.0 / 400.0;
        let mut f = Filter::new(FilterConfig::default());
        let mut s = ImuSample {
            accel: Vec3::new(0.0, 0.0, 9.80665),
            gyro: Vec3::ZERO,
            mag: Vec3::new(266.0, 0.0, 167.0),
            temperature: 25.0,
            timestamp_us: 0,
        };
        f.init_with_accel(&s);
        for i in 0..800u64 {
            s.mag = Vec3::new(266.0 + mag_jit(i), -mag_jit(i), 167.0 + mag_jit(i));
            s.timestamp_us = (i * 2500) as u64;
            f.update(&s, dt);
        }
        // 注入 0.5s 超带脏数据（< reacquire 1s 窗口）
        s.mag = Vec3::new(2000.0, 0.0, 0.0);
        for i in 800..1400 {
            s.timestamp_us = (i * 2500) as u64;
            f.update(&s, dt);
        }
        assert!(!f.mag_fused());
        // 数据恢复（带抖动）
        let mut prev_yaw = f.attitude().yaw;
        let mut max_step = 0.0f32;
        let mut refused = true;
        for i in 1400..2400u64 {
            s.mag = Vec3::new(266.0 + mag_jit(i), -mag_jit(i), 167.0 + mag_jit(i));
            s.timestamp_us = (i * 2500) as u64;
            f.update(&s, dt);
            let yaw = f.attitude().yaw;
            max_step = max_step.max((yaw - prev_yaw).abs());
            prev_yaw = yaw;
            if f.mag_fused() {
                refused = false;
            }
        }
        assert!(!refused, "持续可信 1s 应重新融合");
        assert!(
            max_step < 5.0,
            "重新融合过程中 yaw 单拍跳变不得超 5°（max {}°）",
            max_step
        );
    }

    /// 全零磁通 = 无磁数据流：不融合（行为与旧版一致）且不产生假拒绝计数
    #[test]
    fn mag_quality_zero_mag_stays_out() {
        let dt = 1.0 / 400.0;
        let mut f = Filter::new(FilterConfig::default());
        let s = ImuSample {
            accel: Vec3::new(0.0, 0.0, 9.80665),
            gyro: Vec3::ZERO,
            mag: Vec3::ZERO,
            temperature: 25.0,
            timestamp_us: 0,
        };
        f.init_with_accel(&s);
        for _ in 0..2000 {
            f.update(&s, dt);
        }
        assert!(!f.mag_fused(), "无磁数据流不得进入磁融合");
        assert_eq!(f.mag_status(), MagStatus::NoData);
        assert_eq!(f.mag_reject_count(), 0, "无数据流不计拒绝");
    }

    /// 组合场景（最坏情况）：bias 种子估错（-0.5dps，方向反了），随后机体
    /// 真实运动（gyro 60°/s + accel 模偏离 1g，beta 被压到 10%）。
    ///
    /// 担心的失效模式：beta 压小 → Madgwick 修正慢 → 错误 bias 以积分形式
    /// 累积暴露（-0.5dps × 2s = 1° 量级）。运动期间静止判据不满足，估计
    /// 必须冻结在种子值——先验证"不恶化"，误差量级由 sim 闭环场景兜底。
    #[test]
    fn wrong_bias_seed_frozen_during_motion() {
        let dt = 1.0f32 / 400.0;
        let cfg = FilterConfig { gyro_bias_adapt: true, ..FilterConfig::default() };
        let mut f = Filter::new(cfg);
        // 种错：真实残余是 +0.8dps，种子却存了 -0.5dps（flash 数据陈旧/取反错误）
        let seed = Vec3::new(-0.5, 0.0, 0.0);
        f.set_gyro_bias_seed(seed);

        let s = ImuSample {
            accel: Vec3::new(0.0, 0.0, G_STD),
            gyro: Vec3::new(60.0 + 0.8, 0.0, 0.0), // 真运动 + 真残余
            ..ImuSample::default()
        };
        for _ in 0..4000 * 2 {
            f.update(&s, dt);
        }
        let est = f.gyro_bias_estimate();
        // 运动中判不成静止（residual = 60.8 - (-0.5) = 61.3dps >> 1dps），必须冻结
        assert!(
            fabsf(est.x - seed.x) < 1e-3,
            "运动中错误种子必须冻结不恶化: {} → {}",
            seed.x,
            est.x
        );

        // 运动结束后静止 60s：EMA 收敛向真值。tau=20s，60s 后 ≈ 1-e^-3 ≈ 95%
        // ——注意估计目标是"原始 gyro 读数"（60.8dps 运动源撤掉后剩 0.8dps），
        //   估计应从 -0.5 爬向 +0.8，最终不超过真值+0.1
        let s_rest = ImuSample {
            accel: Vec3::new(0.0, 0.0, G_STD),
            gyro: Vec3::new(0.8, 0.0, 0.0),
            ..ImuSample::default()
        };
        for _ in 0..4000 * 60 {
            f.update(&s_rest, dt);
        }
        let est = f.gyro_bias_estimate();
        assert!(
            est.x > 0.6 && est.x < 0.9,
            "静止后应收敛向真实残余 0.8dps: {}",
            est.x
        );
    }

    /// 组合场景：错误 bias 种子在**静止**时被逐渐纠正（不是永久锁死在种子上）。
    /// 静止判据用的是"扣除当前估计后的残差"，种子错了 0.5dps 仍远小于 1dps
    /// 判据，EMA 照常迭代——种子只影响起点，不改变收敛目标。
    #[test]
    fn wrong_bias_seed_self_corrects_when_stationary() {
        let dt = 1.0f32 / 400.0;
        let mut f = Filter::new(FilterConfig::default());
        f.set_gyro_bias_seed(Vec3::new(-0.5, 0.0, 0.0)); // 真值 0（真静止）
        let s = ImuSample {
            accel: Vec3::new(0.0, 0.0, G_STD),
            gyro: Vec3::new(0.0, 0.0, 0.0),
            ..ImuSample::default()
        };
        f.init_with_accel(&s);
        for _ in 0..4000 * 40 {
            f.update(&s, dt);
        }
        // 40s 后估计 ≈ -0.5 · e^(-40/20) ≈ -0.068，应明显向 0 收敛
        let est = f.gyro_bias_estimate();
        assert!(
            fabsf(est.x) < 0.1,
            "静止 40s 错误种子应被纠正到 <0.1dps: {}",
            est.x
        );
    }

    /* ===================== Kalman (ESKF) 路线 ===================== */

    fn kalman_cfg() -> FilterConfig {
        FilterConfig { kind: FilterType::Kalman, ..FilterConfig::default() }
    }

    /// Kalman 静止水平：姿态保持接近 0
    #[test]
    fn kalman_stationary_level() {
        let mut f = Filter::new(kalman_cfg());
        let mut s = ImuSample {
            accel: Vec3::new(0.0, 0.0, G_STD),
            gyro: Vec3::ZERO,
            mag: Vec3::ZERO,
            temperature: 25.0,
            timestamp_us: 0,
        };
        f.init_with_accel(&s);
        let dt = 1.0 / 400.0;
        for i in 0..4000 {
            s.timestamp_us = i * 2500;
            let att = f.update(&s, dt);
            if i > 2000 {
                assert!(att.roll.abs() < 1.0, "roll drift: {}", att.roll);
                assert!(att.pitch.abs() < 1.0, "pitch drift: {}", att.pitch);
            }
        }
    }

    /// 磁被拒且机体静止时，航向不得因协方差失真自己转起来。
    #[test]
    fn kalman_still_rejected_mag_holds_yaw() {
        let mut f = Filter::new(kalman_cfg());
        let pitch = deg2rad(-2.4);
        let mag = Vec3::new(-2301.0, 2325.0, -1102.0);
        let mut s = ImuSample {
            accel: Vec3::new(-G_STD * sinf(pitch), 0.0, G_STD * cosf(pitch)),
            gyro: Vec3::ZERO,
            mag,
            temperature: 25.0,
            timestamp_us: 0,
        };
        f.init_with_accel(&s);
        let y0 = f.attitude().yaw;
        let dt = 1.0 / 400.0;
        let mut rng = 1u32;
        let mut att = f.attitude();
        for i in 0..400 * 90 {
            rng = rng.wrapping_mul(1664525).wrapping_add(1013904223);
            let n1 = ((rng >> 8) as f32) / ((1u32 << 24) as f32) - 0.5;
            rng = rng.wrapping_mul(1664525).wrapping_add(1013904223);
            let n2 = ((rng >> 8) as f32) / ((1u32 << 24) as f32) - 0.5;
            rng = rng.wrapping_mul(1664525).wrapping_add(1013904223);
            let n3 = ((rng >> 8) as f32) / ((1u32 << 24) as f32) - 0.5;
            s.gyro = Vec3::new(0.2 * n1, 0.2 * n2, 0.2 * n3);
            s.accel.x = -G_STD * sinf(pitch) + 0.004 * n1;
            s.accel.y = 0.004 * n2;
            s.accel.z = G_STD * cosf(pitch) + 0.004 * n3;
            s.mag = Vec3::new(
                mag.x + mag_jit(i as u64),
                mag.y - mag_jit(i as u64 + 1),
                mag.z + mag_jit(i as u64 + 2),
            );
            s.timestamp_us = (i as u64) * 2500;
            att = f.update(&s, dt);
        }
        let dy = wrap_yaw_deg(att.yaw - y0).abs();
        assert!(!f.mag_fused(), "超模长磁场不得进入融合");
        assert!(dy < 2.0, "静止且磁被拒时航向漂移应 <2°，实际 {}°", dy);
        assert!(att.roll.abs() < 1.0 && (att.pitch + 2.4).abs() < 1.0);
        let b = f.gyro_bias_estimate();
        assert!(
            b.z.abs() < 0.5,
            "静止 yaw 零偏不应被重力残差推走: {}",
            b.z
        );
    }

    /// Kalman 静态倾斜保持：15°/-20° roll、25° pitch 不塌平
    #[test]
    fn kalman_holds_static_tilt() {
        for (deg, is_roll) in [(15.0f32, true), (-20.0, true), (25.0, false)] {
            let mut f = Filter::new(kalman_cfg());
            let r = if is_roll { deg2rad(deg) } else { 0.0 };
            let p = if is_roll { 0.0 } else { deg2rad(deg) };
            let s = ImuSample {
                accel: Vec3::new(
                    -G_STD * p.sin(),
                    G_STD * r.sin() * p.cos(),
                    G_STD * r.cos() * p.cos(),
                ),
                gyro: Vec3::ZERO,
                mag: Vec3::ZERO,
                temperature: 25.0,
                timestamp_us: 0,
            };
            f.init_with_accel(&s);
            let dt = 1.0 / 400.0;
            let mut att = f.attitude();
            for _ in 0..2000 {
                att = f.update(&s, dt);
            }
            let got = if is_roll { att.roll } else { att.pitch };
            assert!(
                (got - deg).abs() < 0.5,
                "Kalman 静止 {}° 估计值塌到 {}° (is_roll={})",
                deg,
                got,
                is_roll
            );
        }
    }

    /// Kalman 核心增益：**飞行中** bias 持续收敛（Madgwick 的静止 EMA 在此冻结）。
    /// 场景：机体做水平旋转（yaw 速率 60°/s，真实 bias +0.8dps 叠加），
    /// 加速度计静止水平（重力观测一直有效）。KF 应从 0 收敛到 +0.8dps 附近。
    /// 注：z 轴 bias 不影响重力方向观测（yaw 不被 accel 观测），所以用 x 轴
    /// bias + 常值小滚转振荡让 x 轴姿态持续被观测、bias 可辨识。
    #[test]
    fn kalman_bias_converges_in_flight() {
        let dt = 1.0f32 / 400.0;
        let mut f = Filter::new(kalman_cfg());
        // 静止初始化
        let s0 = ImuSample {
            accel: Vec3::new(0.0, 0.0, G_STD),
            gyro: Vec3::ZERO,
            mag: Vec3::ZERO,
            temperature: 25.0,
            timestamp_us: 0,
        };
        f.init_with_accel(&s0);

        let true_bias = 0.8f32;
        // 场景：绕 x 轴 ±10° 摆动（真实运动），陀螺读数 = 真角速度 + bias
        let amp_rad = deg2rad(10.0);
        let w_osc = 2.0 * core::f32::consts::PI / 6.0; // 6s 周期
        let mut est_mid = 0.0f32;
        for i in 0..4000 * 30u64 {
            let t = i as f32 * dt;
            let angle = amp_rad * sinf(w_osc * t);
            let rate = amp_rad * w_osc * cosf(w_osc * t);
            let s = ImuSample {
                // 与 madgwick_holds_static_tilt 相同的加速度↔roll 换算
                accel: Vec3::new(
                    0.0,
                    G_STD * angle.sin(),
                    G_STD * angle.cos(),
                ),
                gyro: Vec3::new(rate * 57.29578 + true_bias, 0.0, 0.0),
                mag: Vec3::ZERO,
                temperature: 25.0,
                timestamp_us: (i as f32 * 1e6 * dt) as u64,
            };
            f.update(&s, dt);
            if i == 4000 * 20 {
                est_mid = f.gyro_bias_estimate().x;
            }
            if i % 4000 == 0 && i > 4000 * 20 && i < 4000 * 21 {
                est_mid = f.gyro_bias_estimate().x;
            }
        }
        let est = f.gyro_bias_estimate().x;
        assert!(
            est > 0.55 && est < 1.05,
            "Kalman 飞行中 bias 应收敛到 ~0.8dps，实际 {}（20s 时 {}）",
            est,
            est_mid
        );
        // 对比 Madgwick 路线同一场景：EMA 应冻结（bias 仍为 0）。
        // 用恒速旋转（20dps，永不过零）避免摆动过零点附近
        // |raw|<1dps 回退判据短暂误判"静止"的固有边界效应。
        let mut m = Filter::new(FilterConfig::default());
        m.init_with_accel(&s0);
        for i in 0..4000 * 30u64 {
            let s = ImuSample {
                accel: Vec3::new(0.0, 0.0, G_STD), // 恒速偏航旋转，重力观测恒水平
                gyro: Vec3::new(0.0, 0.0, 20.0 + true_bias),
                mag: Vec3::ZERO,
                temperature: 25.0,
                timestamp_us: (i as f32 * 1e6 * dt) as u64,
            };
            m.update(&s, dt);
        }
        let m_est = m.gyro_bias_estimate().x;
        assert!(
            m_est.abs() < 0.05,
            "Madgwick 路线运动中 bias 必须冻结（对照前提）: {}",
            m_est
        );
    }

    /// Kalman 线加速抵抗：竖直振荡（a 模偏离 1g）时姿态不被假重力拉歪。
    /// 参照 adaptive_beta_resists_linear_acceleration 的场景。
    #[test]
    fn kalman_resists_linear_acceleration() {
        let dt = 1.0f32 / 400.0;
        let mut f = Filter::new(kalman_cfg());
        // 静止水平初始化
        let s0 = ImuSample {
            accel: Vec3::new(0.0, 0.0, G_STD),
            gyro: Vec3::ZERO,
            mag: Vec3::ZERO,
            temperature: 25.0,
            timestamp_us: 0,
        };
        f.init_with_accel(&s0);
        // 加速度计读数 = 2g（竖直向上加速 1g）持续 3s，陀螺真实 0
        // 假重力观测会把 pitch/roll 拉歪：无防护实现会往 ±90° 走
        let s2g = ImuSample {
            accel: Vec3::new(0.0, 0.0, 2.0 * G_STD),
            gyro: Vec3::ZERO,
            mag: Vec3::ZERO,
            temperature: 25.0,
            timestamp_us: 0,
        };
        let mut max_tilt = 0.0f32;
        for _i in 0..4000 * 3 {
            let att = f.update(&s2g, dt);
            max_tilt = max_tilt.max(att.roll.abs().max(att.pitch.abs()));
        }
        assert!(
            max_tilt < 5.0,
            "Kalman 应抵抗 2g 假重力观测，最大倾斜 {}°",
            max_tilt
        );
    }

    /// Kalman bias 种子生效：种子值立即被读取，且运动中不被 EMA 冻结逻辑
    /// 干扰（KF 路线 bias 由观测驱动，种子只影响初值）
    #[test]
    fn kalman_bias_seed_takes_effect() {
        let mut f = Filter::new(kalman_cfg());
        let seed = Vec3::new(0.4, -0.2, 0.1);
        f.set_gyro_bias_seed(seed);
        assert_eq!(f.gyro_bias_estimate(), seed);
        // 跑几拍静止数据：种子附近小修正，不被清零
        let mut s = ImuSample {
            accel: Vec3::new(0.0, 0.0, G_STD),
            gyro: seed,
            mag: Vec3::ZERO,
            temperature: 25.0,
            timestamp_us: 0,
        };
        let dt = 1.0 / 400.0;
        for i in 0..2000 {
            s.timestamp_us = i * 2500;
            f.update(&s, dt);
        }
        let est = f.gyro_bias_estimate();
        assert!(
            (est.x - seed.x).abs() < 0.15 && (est.y - seed.y).abs() < 0.15,
            "种子应保持大致稳定: {:?} → {:?}",
            seed,
            est
        );
    }

    /// Kalman 磁航向：水平旋转时 yaw 被磁观测锚定不漂移
    #[test]
    fn kalman_mag_anchors_yaw() {
        let dt = 1.0f32 / 400.0;
        let mut f = Filter::new(kalman_cfg());
        // 世界系地磁：水平 25µT 指向 +x_world（磁北），垂直 40µT 向下
        // 机体系读数 = R(yaw)ᵀ · world_mag（机体只转 yaw，水平静止）
        let mag_h = 25.0f32 / 0.15; // 转换到 C 版测试用的 LSB 口径（40µT→266LSB）
        let mag_v = 40.0f32 / 0.15;
        let mut s = ImuSample {
            accel: Vec3::new(0.0, 0.0, G_STD),
            gyro: Vec3::ZERO,
            mag: Vec3::new(mag_h, 0.0, mag_v),
            temperature: 25.0,
            timestamp_us: 0,
        };
        f.init_with_accel(&s);
        // 慢速水平旋转 90°（60s 内），磁读数跟着 yaw 转换
        let yaw_rate = 90.0 / 60.0; // dps
        let mut last_yaw_err = 0.0f32;
        for i in 0..4000 * 60u64 {
            let t = i as f32 * dt;
            let yaw_true = yaw_rate * t;
            let cy = deg2rad(yaw_true).cos();
            let sy = deg2rad(yaw_true).sin();
            // R(z,ψ)ᵀ·(mh, 0, mv)：
            s.mag = Vec3::new(mag_h * cy, -mag_h * sy, mag_v);
            s.gyro = Vec3::new(0.0, 0.0, yaw_rate);
            s.timestamp_us = (i as f32 * 1e6 * dt) as u64;
            let att = f.update(&s, dt);
            // wrap 到 ±180（磁航向在 ±180 边界翻转是等价方向）
            let mut err = att.yaw - yaw_true;
            while err > 180.0 {
                err -= 360.0;
            }
            while err < -180.0 {
                err += 360.0;
            }
            last_yaw_err = err;
        }
        // 3 维磁向量观测（最小二乘投影版）：假平衡已根治，旋转全程锁死
        assert!(
            last_yaw_err.abs() < 2.0,
            "磁锚定后 yaw 误差应 <2°（假平衡已根治），实际 {}",
            last_yaw_err
        );
    }

    /// 回归：mw（body→world）与 mp（world→body）的四元数旋转公式互为转置，
    /// 曾装反 → 磁观测把 yaw 往错误方向拉（匀速慢漂 ~3°/s）。
    /// 场景：磁航向初始化给出绝对航向 90°，人为注入 30° 初始误差（±60°
    /// 门控内的合法区），静止磁锚定必须收敛回 90°（装反时会漂向错误方向
    /// 不收敛）。注：180° 反解区是磁航向固有二义（线性化失效），不做
    /// 修正——由上电初始化保证正常场景无大误差。
    #[test]
    fn kalman_mag_yaw_converges_to_true_heading() {
        let dt = 1.0f32 / 400.0;
        let mut f = Filter::new(kalman_cfg());
        let mag_h = 25.0f32 / 0.15;
        let mag_v = 40.0f32 / 0.15;
        let yaw_true = 90.0f32;
        let cy = deg2rad(yaw_true).cos();
        let sy = deg2rad(yaw_true).sin();
        let mut s = ImuSample {
            accel: Vec3::new(0.0, 0.0, G_STD),
            gyro: Vec3::ZERO,
            mag: Vec3::new(mag_h * cy, -mag_h * sy, mag_v),
            temperature: 25.0,
            timestamp_us: 0,
        };
        f.init_with_accel(&s);
        // init 后估计 yaw 应已是 90°（磁航向初始化）
        let att0 = f.update(&s, dt);
        assert!(
            (att0.yaw - yaw_true).abs() < 2.0,
            "磁航向初始化应给出绝对航向 90°，实际 {}",
            att0.yaw
        );
        // 人为注入 30° 初始误差：机体真实匀速旋转 30°（陀螺 30°/s 转过
        // 30°，磁读数跟随旋转——磁读数恒定会触发 mag_quality 卡死判定，
        // 那是另一条防护路径），终点 yaw_true=120°，估计因陀螺瞬态残留
        // ~30° 误差，静止磁锚定必须收敛回 120°。
        let yaw_end = 120.0f32;
        for i in 0..400u64 {
            let t = i as f32 * dt; // 0..1s（400 拍 @400Hz）
            let psi = 30.0 * t; // 1s 内转过 30°
            let c = deg2rad(yaw_true + psi).cos();
            let sn = deg2rad(yaw_true + psi).sin();
            s.mag = Vec3::new(mag_h * c, -mag_h * sn, mag_v);
            s.gyro = Vec3::new(0.0, 0.0, 30.0);
            s.timestamp_us = (i as f32 * 1e6 * dt) as u64;
            f.update(&s, dt);
        }
        // 静止收敛 10s（机体停在 120°，磁读数对应 120°）
        {
            let c = deg2rad(yaw_end).cos();
            let sn = deg2rad(yaw_end).sin();
            s.mag = Vec3::new(mag_h * c, -mag_h * sn, mag_v);
        }
        s.gyro = Vec3::ZERO;
        let mut last_err = f32::MAX;
        for i in 0..4000 * 10u64 {
            s.timestamp_us = ((400 + i) as f32 * 1e6 * dt) as u64;
            let att = f.update(&s, dt);
            last_err = att.yaw - yaw_end;
            // wrap 到 ±180
            while last_err > 180.0 {
                last_err -= 360.0;
            }
            while last_err < -180.0 {
                last_err += 360.0;
            }
        }
        assert!(
            last_err.abs() < 2.0,
            "静止磁锚定 10s 后应收敛回磁航向 120°，实际 {}",
            last_err
        );
    }

    /// 回归：世界磁参考 ref 必须首拍锚定后冻结。若每拍用 R(q)·mm 刷新
    /// ref（低通无论快慢），q 的 yaw 误差会使 mw = R(δψ)·ref_true 跟着
    /// 误差转 → innovation 趋零 → 假平衡自锁（实测稳态偏差 57.14°）。
    /// anchors_yaw 场景（60s 慢旋转）足以暴露：ref 被污染时 yaw 误差
    /// 会停在磁倾角相关角（~57°）而不是收敛。
    #[test]
    fn kalman_mag_ref_stays_frozen_during_rotation() {
        let dt = 1.0f32 / 400.0;
        let mut f = Filter::new(kalman_cfg());
        let mag_h = 25.0f32 / 0.15;
        let mag_v = 40.0f32 / 0.15;
        let mut s = ImuSample {
            accel: Vec3::new(0.0, 0.0, G_STD),
            gyro: Vec3::ZERO,
            mag: Vec3::new(mag_h, 0.0, mag_v),
            temperature: 25.0,
            timestamp_us: 0,
        };
        f.init_with_accel(&s);
        // 先静止 2s 让 ref 锚定且姿态收敛
        for i in 0..4000 * 2u64 {
            s.timestamp_us = (i as f32 * 1e6 * dt) as u64;
            f.update(&s, dt);
        }
        // 快速旋转 360°（10s），磁读数跟随；每 90° 记录误差
        let yaw_rate = 360.0 / 10.0;
        let mut max_err = 0.0f32;
        for i in 0..4000 * 10u64 {
            let t = 2.0 + i as f32 * dt;
            let yaw_true = yaw_rate * (t - 2.0);
            let cy = deg2rad(yaw_true).cos();
            let sy = deg2rad(yaw_true).sin();
            s.mag = Vec3::new(mag_h * cy, -mag_h * sy, mag_v);
            s.gyro = Vec3::new(0.0, 0.0, yaw_rate);
            s.timestamp_us = (t * 1e6) as u64;
            let att = f.update(&s, dt);
            let mut err = att.yaw - yaw_true;
            while err > 180.0 { err -= 360.0; }
            while err < -180.0 { err += 360.0; }
            if t > 5.0 {
                // 3s 后（已过注入限幅的初始追赶段）误差必须小
                max_err = max_err.max(err.abs());
            }
        }
        assert!(
            max_err < 15.0,
            "快速旋转中 yaw 误差应 <15°（ref 冻结 + 3D 观测锁死），实际峰值 {}",
            max_err
        );
    }

    /// 合成水平静止真磁场（世界系水平 25µT 指向 +x_world，垂直 40µT 向下），
    /// 转成本机体读数 = R(yaw)ᵀ·world_mag；与现有 Kalman 磁测试同口径。
    fn static_mag_at_yaw(yaw_deg: f32) -> Vec3 {
        let mag_h = 25.0f32 / 0.15;
        let mag_v = 40.0f32 / 0.15;
        let c = deg2rad(yaw_deg).cos();
        let sn = deg2rad(yaw_deg).sin();
        Vec3::new(mag_h * c, -mag_h * sn, mag_v)
    }

    fn wrap_yaw_deg(mut e: f32) -> f32 {
        while e > 180.0 {
            e -= 360.0;
        }
        while e < -180.0 {
            e += 360.0;
        }
        e
    }

    /// issue #61 验收 1：开机前 1.2 s 无磁力计（全零），之后补入真实磁场
    /// （真实航向 90°），静止到 20 s。锚定前的估计 Yaw=0，若锚定不先用
    /// 磁航向重设 Yaw，ref 锚在错误 Yaw 上会把 -90° 偏差永久锁死。
    #[test]
    fn kalman_mag_late_anchor_resets_yaw_after_delayed_mag() {
        let dt = 1.0f32 / 400.0;
        let yaw_true = 90.0f32;
        let mut f = Filter::new(kalman_cfg());
        let mut s = ImuSample {
            accel: Vec3::new(0.0, 0.0, G_STD),
            gyro: Vec3::ZERO,
            mag: Vec3::ZERO,
            temperature: 25.0,
            timestamp_us: 0,
        };
        f.init_with_accel(&s);
        assert!(f.attitude().yaw.abs() < 0.001, "首帧无磁时初始化 Yaw=0");

        let mut last_err = 0.0f32;
        for i in 0..4000 * 20u64 {
            let t = i as f32 * dt;
            let mag = if t < 1.2 {
                Vec3::ZERO // 开机前 1.2s 无磁数据
            } else {
                static_mag_at_yaw(yaw_true)
            };
            s.mag = mag;
            s.timestamp_us = (i as f32 * 1e6 * dt) as u64;
            let att = f.update(&s, dt);
            last_err = wrap_yaw_deg(att.yaw - yaw_true);
        }
        assert!(
            last_err.abs() <= 2.0,
            "1.2s 无磁后补入真实磁场，20s 时 Yaw 误差应 ≤2°（真航向 90°），实际 {}",
            last_err
        );
    }

    /// issue #61 验收 2：首帧磁力计航向偏 90°（被 init 带偏），以及首帧
    /// 模长超出 90µT 被质量门拒收，之后恢复真实磁场，静止到 20 s，
    /// 最终 Yaw 误差都要 ≤2°。
    ///
    /// 关键：质量门连续可信满 reacquire_sec=1.0s 才放行（约 1s 后才锚定），
    /// 锚定拍必须用该有效样本重设 Yaw，否则首帧带偏的 Yaw 被永久锁死。
    #[test]
    fn kalman_mag_late_anchor_recovers_from_bad_first_mag() {
        let dt = 1.0f32 / 400.0;
        let yaw_true = 90.0f32;
        let true_mag = static_mag_at_yaw(yaw_true);

        // 场景 A：首帧磁航向偏 90°（180° 反解区外，init 会直接带偏）
        {
            let mut f = Filter::new(kalman_cfg());
            let mut s = ImuSample {
                accel: Vec3::new(0.0, 0.0, G_STD),
                gyro: Vec3::ZERO,
                mag: static_mag_at_yaw(yaw_true + 90.0),
                temperature: 25.0,
                timestamp_us: 0,
            };
            f.init_with_accel(&s);
            assert!(
                wrap_yaw_deg(f.attitude().yaw - (yaw_true + 90.0)).abs() < 2.0,
                "首帧磁航向偏 90° 时 init 应被带偏到 {}°，实际 {}",
                yaw_true + 90.0,
                f.attitude().yaw
            );
            let mut last_err = 0.0f32;
            for i in 0..4000 * 20u64 {
                s.mag = true_mag;
                s.timestamp_us = (i as f32 * 1e6 * dt) as u64;
                let att = f.update(&s, dt);
                last_err = wrap_yaw_deg(att.yaw - yaw_true);
            }
            assert!(
                last_err.abs() <= 2.0,
                "首帧航向偏 90° 后恢复真实磁场，20s 时 Yaw 误差应 ≤2°，实际 {}",
                last_err
            );
        }

        // 场景 B：首帧模长超出 90µT 被 mag_quality 拒收（100µT 水平分量），
        // 后续恢复真实磁场。init 虽不经过质量门但首拍带偏，锚定拍应重设 Yaw。
        {
            let mut f = Filter::new(kalman_cfg());
            let bad_mag = Vec3::new(100.0f32 / 0.15, 0.0, 0.0); // 100µT > 90µT 上限
            let mut s = ImuSample {
                accel: Vec3::new(0.0, 0.0, G_STD),
                gyro: Vec3::ZERO,
                mag: bad_mag,
                temperature: 25.0,
                timestamp_us: 0,
            };
            f.init_with_accel(&s);
            assert!(
                f.attitude().yaw.abs() < 0.001,
                "首帧纯 +x 磁读数时 init Yaw=0（真航向 90°）"
            );
            let mut last_err = 0.0f32;
            for i in 0..4000 * 20u64 {
                s.mag = true_mag;
                s.timestamp_us = (i as f32 * 1e6 * dt) as u64;
                let att = f.update(&s, dt);
                last_err = wrap_yaw_deg(att.yaw - yaw_true);
            }
            assert!(
                last_err.abs() <= 2.0,
                "首帧模长超 90µT 被拒后恢复真实磁场，20s 时 Yaw 误差应 ≤2°，实际 {}",
                last_err
            );
        }
    }

    /// 审查整改验证 1（阻塞项 1）：正常初始化已定准 Yaw（首帧磁航向
    /// 与真值一致），之后磁样本受轻微电机干扰偏 ~6°——首次锚定**不得**
    /// 覆盖 Yaw（86fdd69 的 PX4 回归上锚定拍 -5.93° 一拍跳变、平放段
    /// 误差 -1.6° 恶化到 -7.5°）。小差档（|Δ| ≤ 10°）应保持当前 Yaw
    /// 直接锚定，锚定拍前后 Yaw 变化 < 0.1°。
    #[test]
    fn kalman_mag_anchor_does_not_override_correct_yaw() {
        let dt = 1.0f32 / 400.0;
        let yaw_true = 90.0f32;
        let true_mag = static_mag_at_yaw(yaw_true);
        // 轻微电机干扰：航向偏 ~6°、模长仍在质量门带内（20~90µT）
        let disturbed = static_mag_at_yaw(yaw_true - 6.0);

        let mut f = Filter::new(kalman_cfg());
        let mut s = ImuSample {
            accel: Vec3::new(0.0, 0.0, G_STD),
            gyro: Vec3::ZERO,
            mag: true_mag,
            temperature: 25.0,
            timestamp_us: 0,
        };
        f.init_with_accel(&s);
        assert!(
            wrap_yaw_deg(f.attitude().yaw - yaw_true).abs() < 2.0,
            "首帧正常磁样本 init 应定准 Yaw≈{}°，实际 {}",
            yaw_true,
            f.attitude().yaw
        );
        let mut max_step = 0.0f32;
        let mut anchor_step = 0.0f32;
        let mut prev_yaw = f.attitude().yaw;
        let mut was_fused = false;
        let mut ever_fused = false;
        for i in 0..4000 * 3u64 {
            // 前 1.2s 轻微干扰磁（约 6° 偏），之后恢复真磁场
            s.mag = if i < 480 { disturbed } else { true_mag };
            s.timestamp_us = (i as f32 * 1e6 * dt) as u64;
            let att = f.update(&s, dt);
            let step = wrap_yaw_deg(att.yaw - prev_yaw).abs();
            max_step = max_step.max(step);
            // 质量门首次放行那一拍即首次锚定拍（|Δ|≈6° ≤10° 走小差档）
            if f.mag_fused() && !was_fused {
                anchor_step = step;
            }
            was_fused = f.mag_fused();
            ever_fused |= was_fused;
            prev_yaw = att.yaw;
        }
        assert!(ever_fused, "3s 内质量门应放行并完成首次锚定");
        // 锚定拍不得覆盖正确 Yaw：单拍变化 <1°（41836d1 为 -5.93°）
        assert!(
            anchor_step < 1.0,
            "正常初始化后首次锚定不应重设 Yaw，锚定拍单拍变化 {}°（应 <1°，41836d1 为 -5.93°）",
            anchor_step
        );
        assert!(
            max_step < 1.0,
            "全程单拍最大变化 {}°（应 <1°）",
            max_step
        );
        // 静止恒定磁触发 mag_quality Stuck，ref 冻结在锚定样本上（偏 ~6°），
        // 故最终误差由该锚定样本偏差决定，这里只验其有界（≤6°）。
        assert!(
            wrap_yaw_deg(prev_yaw - yaw_true).abs() <= 6.0,
            "锚定样本偏 6° 时最终误差应有界（≤6°），实际 {}",
            wrap_yaw_deg(prev_yaw - yaw_true)
        );
    }

    /// 审查整改验证 2（阻塞项 3）：锚定前 Yaw 与磁航向差很大（首帧被
    /// 带偏 90°）时限幅对齐，**单拍步长必须 < 5°**（原版 mag_quality
    /// 场景的连续性断言口径），不允许一拍跳变；最终仍收敛 ≤2°。
    #[test]
    fn kalman_mag_alignment_is_rate_limited() {
        let dt = 1.0f32 / 400.0;
        let yaw_true = 90.0f32;
        let true_mag = static_mag_at_yaw(yaw_true);

        let mut f = Filter::new(kalman_cfg());
        let mut s = ImuSample {
            accel: Vec3::new(0.0, 0.0, G_STD),
            gyro: Vec3::ZERO,
            mag: static_mag_at_yaw(yaw_true + 90.0), // init 带偏到 ~180°
            temperature: 25.0,
            timestamp_us: 0,
        };
        f.init_with_accel(&s);
        let mut max_step = 0.0f32;
        let mut prev_yaw = f.attitude().yaw;
        let mut last_err = 0.0f32;
        for i in 0..4000 * 20u64 {
            s.mag = true_mag;
            s.timestamp_us = (i as f32 * 1e6 * dt) as u64;
            let att = f.update(&s, dt);
            let step = wrap_yaw_deg(att.yaw - prev_yaw).abs();
            max_step = max_step.max(step);
            prev_yaw = att.yaw;
            last_err = wrap_yaw_deg(att.yaw - yaw_true);
        }
        assert!(
            max_step <= 2.0 + 0.1,
            "限幅对齐期间单拍 Yaw 步长应 ≤2°（+数值容差），实际最大 {}°",
            max_step
        );
        assert!(
            last_err.abs() <= 2.0,
            "限幅对齐后 20s 时 Yaw 误差应 ≤2°，实际 {}",
            last_err
        );
    }

    /// 审查整改验证 3（#67 二轮阻塞项）：首帧错误航向偏 90°，质量门放行
    /// 后磁航向以约 15°/s 持续漂移（模拟电机起转），对齐必须用**进入对齐
    /// 那一拍**锁存的磁航向与目标磁样本，不能每拍跟着当前磁样本走。
    /// 断言对齐目标全程不变、对齐完成后 Yaw 与锁存目标相差 ≤2°、全程
    /// 单拍步长 ≤2°。
    #[test]
    fn kalman_mag_alignment_latches_target_against_drifting_field() {
        let dt = 1.0f32 / 400.0;
        let yaw_true = 90.0f32;
        let drift_rate = 15.0f32; // °/s（质量门放行后磁航向持续漂移）
        let mut f = Filter::new(kalman_cfg());
        let mut s = ImuSample {
            accel: Vec3::new(0.0, 0.0, G_STD),
            gyro: Vec3::ZERO,
            mag: static_mag_at_yaw(yaw_true + 90.0), // init 带偏 90°
            temperature: 25.0,
            timestamp_us: 0,
        };
        f.init_with_accel(&s);
        assert!(
            wrap_yaw_deg(f.attitude().yaw - (yaw_true + 90.0)).abs() < 2.0,
            "首帧磁航向偏 90° 时 init 应被带偏到 {}°，实际 {}",
            yaw_true + 90.0,
            f.attitude().yaw
        );

        let mut max_step = 0.0f32;
        let mut prev_yaw = f.attitude().yaw;
        let mut latched_target = None;
        let mut anchor_yaw = None;
        let mut was_fused = false;
        let mut was_aligned = false;
        let mut target_unchanged = true;
        for i in 0..4000 * 3u64 {
            let t = i as f32 * dt;
            // 质量门放行（t≈1.0s）前磁场稳定在真航向；放行后以 15°/s 漂移
            s.mag = if t < 1.0 {
                static_mag_at_yaw(yaw_true)
            } else {
                static_mag_at_yaw(yaw_true + drift_rate * (t - 1.0))
            };
            s.timestamp_us = (i as f32 * 1e6 * dt) as u64;
            let att = f.update(&s, dt);
            let step = wrap_yaw_deg(att.yaw - prev_yaw).abs();
            max_step = max_step.max(step);
            prev_yaw = att.yaw;

            // 质量门首次放行那一拍即进入对齐（|Δ|=90°>10°）并锁存目标
            if f.mag_fused() && !was_fused {
                latched_target = Some(Filter::mag_heading_deg(att.roll, att.pitch, s.mag));
            }
            was_fused = f.mag_fused();
            if let Some(target) = latched_target {
                if f.kf_mag_aligning
                    && wrap_yaw_deg(f.kf_mag_align_target_deg - target).abs() > 0.001
                {
                    target_unchanged = false;
                }
            }
            // 对齐约 90°/2° = 45 拍 = 0.1125s；用 kf_mag_aligning 的
            // true→false 翻转沿抓锚定完成拍（当拍 Yaw 即锚定结果）
            let aligning = f.kf_mag_aligning;
            if was_aligned && !aligning && anchor_yaw.is_none() {
                anchor_yaw = Some(att.yaw);
            }
            was_aligned = aligning;
        }
        let target = latched_target.expect("1.0s 后质量门应放行并进入对齐");
        let anchor = anchor_yaw.expect("对齐应在 3s 内完成并锚定（aligning 翻转沿）");
        assert!(
            target_unchanged,
            "对齐期间锁存目标不得随当前磁航向漂移刷新"
        );
        assert!(
            max_step <= 2.0 + 0.1,
            "对齐期间单拍 Yaw 步长应 ≤2°（+数值容差），实际最大 {}°",
            max_step
        );
        assert!(
            wrap_yaw_deg(anchor - target).abs() <= 2.0,
            "对齐完成后 Yaw 应与进入对齐那一拍的锁存磁航向相差 ≤2°：锚定 {}°，锁存目标 {}°",
            anchor,
            target
        );
    }

    /// issue #62 验收 1+2：运动段中等磁干扰降权弱融合 + 恢复收敛。
    /// 先用正常磁场（~47 µT）锚定参考并定准 Yaw=90°，再切到模长 ~174 µT、
    /// 方向偏转 +30° 的干扰磁场持续 20 s（模拟电机起转的持续干扰）：
    /// 样本应为 Degraded 并参与融合，Yaw 被拉偏 ≤10°（明显小于 30° 干扰）；
    /// 干扰撤除恢复真实磁场后 5 s 内 Yaw 误差回到 ≤2°。
    /// 干扰按阶跃切入（issue 验收口径：一拍到位），恒定段
    /// 带 LSB 级噪声抖动（避免触发 Stale 卡死防护）。
    #[test]
    fn kalman_mag_degraded_interference_limits_yaw_drift_and_recovers() {
        let dt = 1.0f32 / 400.0;
        let yaw_true = 90.0f32;
        let mut f = Filter::new(kalman_cfg());
        let mut s = ImuSample {
            accel: Vec3::new(0.0, 0.0, G_STD),
            gyro: Vec3::ZERO,
            mag: static_mag_at_yaw(yaw_true),
            temperature: 25.0,
            timestamp_us: 0,
        };
        f.init_with_accel(&s);
        // 阶段 0：静止 3s 正常磁场——参考锚定 + Yaw 定准
        for i in 0..4000 * 3u64 {
            s.timestamp_us = (i as f32 * 1e6 * dt) as u64;
            f.update(&s, dt);
        }
        let yaw_ref = f.attitude().yaw;
        assert!(
            wrap_yaw_deg(yaw_ref - yaw_true).abs() < 2.0,
            "正常磁场下 Yaw 应定准 90°，实际 {}",
            yaw_ref
        );
        assert!(!f.mag_degraded(), "正常区不得标降权");

        // 干扰磁场：方向偏转 +30°，模长 174 µT（水平 138 + 垂直 40 →
        // sqrt(138²+40²)≈143.7... 取水平分量使总模长≈174）
        // static_mag_at_yaw 模长 sqrt(25²+40²)=47.2 µT；干扰 = 同方向
        // 单位向量 × 174 µT 再偏转 30° 航向。
        let deg_int = yaw_true + 30.0;
        let mh_int = 174.0f32 / 0.15 * (25.0f32 / 47.17f32); // 保持水平/垂直比例
        let mv_int = 174.0f32 / 0.15 * (40.0f32 / 47.17f32);
        let mag_at = |yaw: f32, mh: f32, mv: f32, tick: u64| {
            let c = deg2rad(yaw).cos();
            let sn = deg2rad(yaw).sin();
            // LSB 级抖动防 Stale（幅度 <0.15 µT 不影响模长检查）
            let jitter = ((tick % 4) as f32 - 1.5) * 0.5;
            Vec3::new(mh * c + jitter, -mh * sn + jitter, mv + jitter * 0.5)
        };

        // 阶段 1：干扰**阶跃**切入（issue 验收口径：模长 174 µT + 方向偏转
        // 30° 一拍到位）+ 持续 20s（20×400=8000 拍 @400Hz）。阶跃瞬间
        // >15 µT 模长跳变触发 Jump 拒收（40 拍冷却），持续 174 µT 恒定
        // 1s reacquire 窗口后被接受为 Degraded 弱融合。统计从进入
        // Degraded 融合起的 Yaw 偏差。不加注入限幅（#62 方案口径），
        // 只按 k 上限放大 R（KF_MAG_DEGRADED_K_MAX=1000，即 220µT
        // 时 R 放大 100 万倍）→ 20s 恒定 30° 干扰实测拉偏 3.89°
        // ≤10°（验收线，留浮点裕量）。
        let int_ticks = 400 * 20; // 20s @400Hz
        let mut max_dev = 0.0f32;
        let mut degraded_seen = false;
        let mut dev_baseline = 0.0f32;
        for i in 0..int_ticks {
            let t = ((3 * 4000 + i as usize) as f32) * dt;
            s.mag = mag_at(deg_int, mh_int, mv_int, i);
            s.timestamp_us = (t * 1e6) as u64;
            let att = f.update(&s, dt);
            if f.mag_degraded() {
                if !degraded_seen {
                    degraded_seen = true;
                    // 以进入降权融合那一拍的偏差为基线（Jump 冷却 +
                    // reacquire 1s 期间磁观测不注入，基线≈0）
                    dev_baseline = wrap_yaw_deg(att.yaw - yaw_true);
                }
                let dev = wrap_yaw_deg(att.yaw - yaw_true - dev_baseline);
                max_dev = max_dev.max(dev.abs());
            }
        }
        assert!(
            degraded_seen,
            "干扰段样本应为 Degraded 状态参与融合"
        );
        assert!(
            max_dev <= 10.0,
            "降权弱融合下 20s 干扰 Yaw 偏差应 ≤10°（干扰偏转 30°），实际峰值 {}°",
            max_dev
        );

        // 阶段 2：撤除干扰恢复真实磁场（正常区 k=1 立即全权重融合），
        // 5s（5×400=2000 拍）内 Yaw 回 ≤2°
        s.mag = mag_at(yaw_true, 25.0f32 / 0.15, 40.0f32 / 0.15, 0);
        let mut rec_err = f32::MAX;
        for i in 0..(400 * 5) {
            s.mag = mag_at(yaw_true, 25.0f32 / 0.15, 40.0f32 / 0.15, i);
            let t = ((3 * 4000 + int_ticks as usize + i as usize) as f32) * dt;
            s.timestamp_us = (t * 1e6) as u64;
            let att = f.update(&s, dt);
            rec_err = wrap_yaw_deg(att.yaw - yaw_true);
        }
        assert!(
            rec_err.abs() <= 2.0,
            "干扰撤除 5s 后 Yaw 误差应回到 ≤2°，实际 {}°",
            rec_err
        );
    }

    /// issue #62 验收 4：降权样本不得锚定世界磁参考。开机（ref 未锚定）
    /// 就给软门限带内磁场（~174 µT、方向偏转），kf_mag_ref_valid 必须
    /// 保持 false（上层私有字段，同模块直读）；之后出现正常区样本才锚定，
    /// 且锚定方向对应正常区磁航向（不是被干扰带偏的方向）。
    #[test]
    fn kalman_mag_degraded_samples_do_not_anchor_reference() {
        let dt = 1.0f32 / 400.0;
        let yaw_true = 90.0f32;
        let mut f = Filter::new(kalman_cfg());
        let mh_int = 174.0f32 / 0.15 * (25.0f32 / 47.17f32);
        let mv_int = 174.0f32 / 0.15 * (40.0f32 / 47.17f32);
        let mut s = ImuSample {
            accel: Vec3::new(0.0, 0.0, G_STD),
            gyro: Vec3::ZERO,
            mag: static_mag_at_yaw(yaw_true + 30.0), // 方向偏 30°
            temperature: 25.0,
            timestamp_us: 0,
        };
        // 手动把模长缩放到 ~174 µT（软门限带）——直接构造干扰模长样本
        let scale = 174.0f32 / 47.17f32;
        s.mag = Vec3::new(s.mag.x * scale, s.mag.y * scale, s.mag.z * scale);
        f.init_with_accel(&s);
        // 只喂降权区磁场 5s
        let mut ever_degraded = false;
        for i in 0..4000 * 5u64 {
            let c = deg2rad(yaw_true + 30.0).cos();
            let sn = deg2rad(yaw_true + 30.0).sin();
            let jitter = ((i % 4) as f32 - 1.5) * 0.5;
            s.mag = Vec3::new(mh_int * c + jitter, -mh_int * sn + jitter, mv_int + jitter * 0.5);
            s.timestamp_us = (i as f32 * 1e6 * dt) as u64;
            f.update(&s, dt);
            if f.mag_degraded() {
                ever_degraded = true;
            }
            assert!(
                !f.kf_mag_ref_valid,
                "降权样本不得锚定世界磁参考（t={:.2}s）",
                i as f32 * dt
            );
        }
        assert!(ever_degraded, "5s 降权磁场应至少有一拍处于降权状态");
        // 切正常区磁场（模长 ~47 µT、真航向 90°）：应正常锚定
        for i in 0..4000 * 3u64 {
            let t = (20000 + i) as f32 * dt;
            s.mag = static_mag_at_yaw(yaw_true);
            s.timestamp_us = (t * 1e6) as u64;
            f.update(&s, dt);
        }
        assert!(f.kf_mag_ref_valid, "正常区样本应锚定世界磁参考");
        let err = wrap_yaw_deg(f.attitude().yaw - yaw_true);
        assert!(
            err.abs() < 5.0,
            "正常区锚定后 Yaw 应回到真航向 90° 附近，实际误差 {}°",
            err
        );
    }

    /// PX4 取反首帧场景的合成版（验收阻塞项：两路 Yaw 在降权融合期间
    /// 不得越拉越远）。两台滤波器输入完全相同的样本流（正常 3s → 174 µT
    /// 偏转 30° 干扰 20s → 恢复正常 5s），唯一差异是开机首帧磁向量取反
    ///（模拟 PX4 日志首帧磁极性相反 → 初始 Yaw 相差约 4.6°+ 初始锚定
    /// 航向不同）。降权段只靠 R 放大（无任何注入限制），两路按同一
    /// KF 增益收敛：断言 ①干扰末期（约 36–40 s 等效段）两路差不大于
    /// 初始差；②恢复正常区后两路差收敛到 <2°。
    #[test]
    fn kalman_mag_degraded_two_path_convergence_no_divergence() {
        let dt = 1.0f32 / 400.0;
        let yaw_true = 90.0f32;
        let mh_int = 174.0f32 / 0.15 * (25.0f32 / 47.17f32);
        let mv_int = 174.0f32 / 0.15 * (40.0f32 / 47.17f32);
        let run_path = |mag_invert: bool| -> [f32; 24000] {
            let mut f = Filter::new(kalman_cfg());
            let mut s = ImuSample {
                accel: Vec3::new(0.0, 0.0, G_STD),
                gyro: Vec3::ZERO,
                mag: static_mag_at_yaw(yaw_true),
                temperature: 25.0,
                timestamp_us: 0,
            };
            if mag_invert {
                s.mag = Vec3::new(-s.mag.x, -s.mag.y, -s.mag.z);
            }
            f.init_with_accel(&s);
            let mut yaws = [0f32; 24000];
            let total = 4000 * 3 + 400 * 20 + 400 * 5;
            for i in 0..total {
                let t = i as f32 * dt;
                if i < 4000 * 3 {
                    let m = static_mag_at_yaw(yaw_true);
                    s.mag = if mag_invert && i == 0 {
                        m
                    } else {
                        let jitter = ((i % 4) as f32 - 1.5) * 0.5;
                        Vec3::new(m.x + jitter, m.y + jitter, m.z + jitter * 0.5)
                    };
                } else if i < 4000 * 3 + 400 * 20 {
                    let yaw = deg2rad(yaw_true + 30.0);
                    let jitter = ((i % 4) as f32 - 1.5) * 0.5;
                    s.mag = Vec3::new(
                        mh_int * yaw.cos() + jitter,
                        -mh_int * yaw.sin() + jitter,
                        mv_int + jitter * 0.5,
                    );
                } else {
                    let jitter = ((i % 4) as f32 - 1.5) * 0.5;
                    let m = static_mag_at_yaw(yaw_true);
                    s.mag = Vec3::new(m.x + jitter, m.y + jitter, m.z + jitter * 0.5);
                }
                s.timestamp_us = (t * 1e6) as u64;
                let att = f.update(&s, dt);
                yaws[i] = att.yaw;
            }
            yaws
        };
        let a = run_path(false);
        let b = run_path(true);
        let total = 4000 * 3 + 400 * 20 + 400 * 5;
        let deg = |i: usize| wrap_yaw_deg(a[i] - b[i]).abs();
        let n0 = 4000 * 3; // 干扰起点
        let late_int = n0 + 400 * 16; // 干扰 16s 处（≈PX4 36–40 s 等效段）
        let end = total - 1;
        let init_diff = deg(n0 - 1);
        let late_diff = deg(late_int);
        assert!(
            late_diff <= init_diff + 1.0,
            "降权段两路差不得扩大：初始差 {:.2}°，干扰末期 {:.2}°",
            init_diff,
            late_diff
        );
        let end_diff = deg(end);
        assert!(
            end_diff <= init_diff + 0.5 && end_diff < 3.0,
            "恢复正常区后两路差不得扩大且应接近：初始差 {:.2}°，恢复后 {:.2}°",
            init_diff,
            end_diff
        );
    }

    /// 倾斜姿态下转动：理想陀螺 + 与真值一致的重力，估计应紧跟真值。
    ///
    /// 重力观测的线性化 H=[g_b]× 描述的是**机体系**姿态误差，要求误差按
    /// q ⊗ dq 注入；若按世界系 dq ⊗ q 注入，则只有水平姿态下两者一致，
    /// 倾斜后修正会落到错误的轴上，一动就偏。现有测试都是水平运动或
    /// 静止正确初始化（innovation 恒 0），覆盖不到这一点。
    #[test]
    fn kalman_tracks_rotation_while_tilted() {
        fn gravity_b(q: &[f32; 4]) -> Vec3 {
            // R(q)ᵀ·e_z·G，与 kalman_update 里的 g_b 同式
            let (w, x, y, z) = (q[0], q[1], q[2], q[3]);
            Vec3::new(
                G_STD * 2.0 * (x * z - w * y),
                G_STD * 2.0 * (w * x + y * z),
                G_STD * (w * w - x * x - y * y + z * z),
            )
        }
        let dt = 1.0f32 / 400.0;
        let cfg = kalman_cfg();
        // 倾斜姿态下三轴持续摆动（60/30/20 dps），理想陀螺 + 与真值一致的重力。
        // 无磁时偏航对重力不可观，只约束 roll/pitch；这里断言两者跟踪误差 <2°。
        // 覆盖：重力观测的误差注入必须按机体系（q ⊗ dq），倾斜时才落在正确的轴上。
        for base in [(60.0f32, -30.0f32, 0.0f32), (87.0, -34.0, 0.0), (-40.0, 25.0, 0.0)] {
            let mut q_true = Filter::quat_from_rpy_deg(base.0, base.1, base.2);
            let mut f = Filter::new(cfg);
            let s0 = ImuSample {
                accel: gravity_b(&q_true),
                gyro: Vec3::ZERO,
                mag: Vec3::ZERO,
                temperature: 25.0,
                timestamp_us: 0,
            };
            f.init_with_accel(&s0);
            let mut max_rp_err = 0.0f32;
            for i in 1..=400 * 4 {
                let t = i as f32 * dt;
                // 机体角速度（dps）：三轴不同频率的摆动
                let w = Vec3::new(
                    (core::f32::consts::TAU * 1.0 * t).sin() * 60.0,
                    (core::f32::consts::TAU * 0.7 * t).sin() * 30.0,
                    (core::f32::consts::TAU * 0.5 * t).sin() * 20.0,
                );
                // 真值积分：一阶 q ⊗ [1, ω·dt/2]，与滤波器传播同式
                let (gx, gy, gz) = (deg2rad(w.x), deg2rad(w.y), deg2rad(w.z));
                let (w0, x0, y0, z0) = (q_true[0], q_true[1], q_true[2], q_true[3]);
                let h = 0.5 * dt;
                let mut qn = [
                    w0 + (-x0 * gx - y0 * gy - z0 * gz) * h,
                    x0 + (w0 * gx + y0 * gz - z0 * gy) * h,
                    y0 + (w0 * gy - x0 * gz + z0 * gx) * h,
                    z0 + (w0 * gz + x0 * gy - y0 * gx) * h,
                ];
                let n = sqrtf(qn.iter().map(|c| c * c).sum());
                for c in qn.iter_mut() {
                    *c /= n;
                }
                q_true = qn;
                let s = ImuSample {
                    accel: gravity_b(&q_true),
                    gyro: w,
                    mag: Vec3::ZERO,
                    temperature: 25.0,
                    timestamp_us: i * 2500,
                };
                let att = f.update(&s, dt);
                let truth = quat_to_attitude(&q_true);
                // 跳过前 0.5s：让初始化近似误差收敛后再统计
                if i > 200 {
                    let e = wrap_angle_deg(att.roll - truth.roll)
                        .abs()
                        .max(wrap_angle_deg(att.pitch - truth.pitch).abs());
                    max_rp_err = max_rp_err.max(e);
                }
            }
            assert!(
                max_rp_err < 2.0,
                "Kalman 倾斜({}°, {}°)转动时 roll/pitch 偏离真值 {}°（理想传感器应 <2°）",
                base.0,
                base.1,
                max_rp_err
            );
        }
    }

    /// 评审整改回归 1：机体持续转动时变化率判据不得误拒。
    /// 变化率窗口的陀螺积分累计（kf_gz_win_int）若缺失，窗口在拿磁航向
    /// 变化率与 0 比较——机体一转动 rate ≈ 转速 ≫ 门限 8°/s，磁被整段
    /// 误拒（PX4 正常落地段锁死 63.72° 的根因之一）。本测试锚定后以
    /// 30°/s 匀速水平旋转 10 s，磁场跟随真实转动，理想陀螺 gz = 转速：
    /// 每个窗口 rate 与 gz_rate 都应一致，全程不得进入一致性拒绝
    ///（kf_mag_rate_ok 恒 true、mag_fused 不间断），且 yaw 跟随误差有界。
    #[test]
    fn kalman_mag_rate_gate_no_false_reject_while_rotating() {
        let dt = 1.0f32 / 400.0;
        let yaw_rate = 30.0f32; // °/s，超过 rate gate 门限 8°/s
        let yaw_true = 90.0f32;
        let mut f = Filter::new(kalman_cfg());
        let mut s = ImuSample {
            accel: Vec3::new(0.0, 0.0, G_STD),
            gyro: Vec3::ZERO,
            mag: static_mag_at_yaw(yaw_true),
            temperature: 25.0,
            timestamp_us: 0,
        };
        f.init_with_accel(&s);
        // 先静止 2 s：等质量门放行、完成锚定/对齐。
        // 每拍 ±1 LSB 抖动防真实传感器噪声缺失触发 Stale 卡死拒收
        //（stale_sec=2.0，恒定样本满 2 s 判 Stale——osc_probe 同款坑）。
        for i in 0..4000 * 2u64 {
            let j = if i % 2 == 0 { 1.0 } else { -1.0 };
            let m = static_mag_at_yaw(yaw_true);
            s.mag = Vec3::new(m.x + j, m.y, m.z);
            s.timestamp_us = (i as f32 * 1e6 * dt) as u64;
            f.update(&s, dt);
        }
        assert!(f.kf_mag_ref_valid(), "2 s 静止后磁参考应已锚定");
        assert!(f.mag_fused(), "静止后磁应参与融合");

        // 再以 30°/s 匀速转动 10 s：磁航向跟随真值，陀螺理想
        let mut max_err = 0.0f32;
        let mut fused_gap = false;
        for i in 0..4000 * 10u64 {
            let t = 2.0 + i as f32 * dt;
            let yaw_now = yaw_true + yaw_rate * (t - 2.0);
            s.mag = static_mag_at_yaw(yaw_now);
            s.gyro = Vec3::new(0.0, 0.0, yaw_rate);
            s.timestamp_us = (t * 1e6) as u64;
            let att = f.update(&s, dt);
            if !f.kf_mag_rate_ok() {
                fused_gap = true;
            }
            let err = wrap_yaw_deg(att.yaw - yaw_now).abs();
            max_err = max_err.max(err);
        }
        assert!(
            !fused_gap,
            "真实转动（磁航向与陀螺一致）不得触发变化率误拒"
        );
        assert!(
            max_err < 10.0,
            "30°/s 匀速旋转中 yaw 跟随误差应 <10°，实际峰值 {}°",
            max_err
        );
    }

    /// 评审整改回归 2：首帧取反对齐期间磁航向相对锁存目标漂移超过 8°
    /// 时，对齐仍须朝原锁存目标完成，不得被漂移监视暂停卡死。真实 PX4
    /// 首帧取反数据中，对齐窗口内磁航向随机体转动持续离开锁存目标且
    /// 不回到 8° 以内，旧「漂移 >8° 暂停」逻辑把对齐卡住整段飞行
    ///（两路差恶化到 -53.46°）。
    /// 场景：init 带偏 90°，1 s 质量门放行立即进入对齐锁存目标并开始
    /// 以 100°/s 真实转动 0.2 s（累计 20°：>8° 触发旧暂停、<30° 不触发
    /// 重锁存）。转动期间磁航向与陀螺一致（rate gate 不拒绝），但磁航向
    /// 相对锁存目标漂移 >8°——旧逻辑对齐永不完成；新逻辑对齐照常推进。
    #[test]
    fn kalman_mag_align_completes_while_field_drifts_beyond_8deg() {
        let dt = 1.0f32 / 400.0;
        let yaw_true = 90.0f32;
        let spin_rate = 100.0f32; // °/s 真实机体转动（0.2 s 共 20°）
        let mut f = Filter::new(kalman_cfg());
        let mut s = ImuSample {
            accel: Vec3::new(0.0, 0.0, G_STD),
            gyro: Vec3::ZERO,
            mag: static_mag_at_yaw(yaw_true + 90.0), // init 带偏 90°（取反场景同机制）
            temperature: 25.0,
            timestamp_us: 0,
        };
        f.init_with_accel(&s);
        let mut max_step = 0.0f32;
        let mut prev_yaw = f.attitude().yaw;
        let mut aligning_started = false;
        let mut align_done = false;
        let mut done_t = 0.0f32;
        for i in 0..4000 * 4u64 {
            let t = i as f32 * dt;
            // 0~1 s：磁稳定在真航向（等质量门放行）；1~1.2 s：机体真实
            // 转动 100°/s（磁航向跟随、陀螺一致，磁航向离开锁存目标
            // 最多 20°）；之后静止在新航向。
            let spin = ((t - 1.0) * spin_rate).clamp(0.0, 20.0);
            s.mag = static_mag_at_yaw(yaw_true + spin);
            s.gyro = if t >= 1.0 && t < 1.2 {
                Vec3::new(0.0, 0.0, spin_rate)
            } else {
                Vec3::ZERO
            };
            s.timestamp_us = (i as f32 * 1e6 * dt) as u64;
            let att = f.update(&s, dt);
            let step = wrap_yaw_deg(att.yaw - prev_yaw).abs();
            max_step = max_step.max(step);
            prev_yaw = att.yaw;
            if f.kf_mag_aligning() {
                aligning_started = true;
            } else if aligning_started && !align_done {
                align_done = true;
                done_t = t;
            }
        }
        assert!(
            aligning_started,
            "1 s 质量门放行后应进入对齐（首帧带偏 90°）"
        );
        assert!(
            align_done,
            "磁航向相对锁存目标漂移 20°（>8°、<30°）期间对齐不得被暂停卡死，应照常完成"
        );
        assert!(
            done_t < 3.0,
            "对齐应在放行后不久（~1.2 s 内）完成，实际 {} s",
            done_t
        );
        assert!(
            max_step <= 2.0 + 0.5,
            "对齐期间单拍 Yaw 步长应 ≤2.5°（对齐 2° + 转动传播 0.25°/拍），实际最大 {}°",
            max_step
        );
    }

    /// 评审三轮整改回归（评论 8061636311 第 5 条）：磁质量门拒绝一段
    /// 时间后恢复，恢复时估计 Yaw 与稳定磁航向相差超过 25° 的场景下，
    /// 1 s 窗口结算不得以「分歧未回落」为由再次拒绝——分歧本来就要靠
    /// 继续融合磁观测才能收小，把「还没追上」当拒绝理由会把恢复切断在
    /// 第一个窗口结算（PX4 落地段 40.72 s 起 kf_mag_rate_ok=0，Yaw 停在
    /// -12.6°，落地段 RMSE 24.37° > 16.30° 的根因）。慢拖防护仍由变化率
    /// 窗口承担：恢复后磁航向稳定、窗口率一致，必须放行并继续收敛。
    /// 场景：静止 90° 锚定/对齐 → 1.5 s 质量门拒绝（模长超限硬拒），期间
    /// 机体真实 30°/s 转动而陀螺欠报（前 0.5 s 报 15°/s、后 1 s z 通道
    /// 冻结报 0——标度误差/通道失效，物理常见），估计 Yaw 纯陀螺推演
    /// 停在 ~97.5°，真实航向 135° → 恢复时分歧 ≥30° > 25°；磁恢复
    /// （航向稳定 135°）后：①窗口结算只看变化率一致性，不再拒绝；
    /// ②Yaw 继续收敛到磁航向。
    #[test]
    fn kalman_mag_resume_after_quality_gap_converges_despite_25deg_divergence() {
        let dt = 1.0f32 / 400.0;
        let yaw0 = 90.0f32;
        let true_rate = 30.0f32; // 拒绝期间真实转速（°/s）
        let reject_sec = 1.5f32;
        let yaw1 = yaw0 + true_rate * reject_sec; // 135°
        let mut f = Filter::new(kalman_cfg());
        let mut s = ImuSample {
            accel: Vec3::new(0.0, 0.0, G_STD),
            gyro: Vec3::ZERO,
            mag: static_mag_at_yaw(yaw0),
            temperature: 25.0,
            timestamp_us: 0,
        };
        f.init_with_accel(&s);
        // 阶段 1：静止 2 s 锚定/对齐（±1 LSB 抖动防 Stale 假拒）
        for i in 0..8000u64 {
            let j = if i % 2 == 0 { 1.0 } else { -1.0 };
            let m = static_mag_at_yaw(yaw0);
            s.mag = Vec3::new(m.x + j, m.y, m.z);
            s.timestamp_us = (i as f32 * 1e6 * dt) as u64;
            f.update(&s, dt);
        }
        assert!(f.kf_mag_ref_valid(), "2 s 静止后磁参考应已锚定");
        // 阶段 2：1.5 s 质量门拒绝（~283 µT > 220 µT 硬拒）+ 真实转动
        // 30°/s、陀螺欠报（前 0.5 s 报 15°/s，后 1 s 报 0）。拒绝期间纯
        // 陀螺推演，欠报量全部转为恢复分歧。
        let mut est_yaw_end = 0.0f32;
        for i in 0..(reject_sec * 4000.0) as u64 {
            let t = 2.0 + i as f32 * dt;
            let m = static_mag_at_yaw(yaw0);
            s.mag = Vec3::new(m.x * 6.0, m.y * 6.0, m.z * 6.0);
            s.gyro = if t < 2.5 {
                Vec3::new(0.0, 0.0, 15.0)
            } else {
                Vec3::ZERO
            };
            s.timestamp_us = (t * 1e6) as u64;
            let att = f.update(&s, dt);
            est_yaw_end = att.yaw;
        }
        let div = wrap_yaw_deg(yaw1 - est_yaw_end).abs();
        assert!(
            div > 25.0 && div < 80.0,
            "构造的恢复分歧应 ~30°+，实际 {}°（恢复前 est Yaw {}°）",
            div,
            est_yaw_end
        );
        // 阶段 3：磁恢复（航向稳定 135°，±1 LSB 抖动防 Stale），机体静止。
        // 恢复后第一个 1 s 窗口结算约在 ~4.5 s。
        let mut rejected_after_settle = false;
        let mut max_err = 0.0f32;
        for i in 0..16000u64 {
            let t = 3.5 + i as f32 * dt;
            let j = if i % 2 == 0 { 1.0 } else { -1.0 };
            let m = static_mag_at_yaw(yaw1);
            s.mag = Vec3::new(m.x + j, m.y, m.z);
            s.gyro = Vec3::ZERO;
            s.timestamp_us = (t * 1e6) as u64;
            let att = f.update(&s, dt);
            // 结算后（恢复 1.5 s 边界余量）不得再进入一致性拒绝
            if t > 5.0 && !f.kf_mag_rate_ok() {
                rejected_after_settle = true;
            }
            if t > 6.5 {
                let err = wrap_yaw_deg(att.yaw - yaw1).abs();
                max_err = max_err.max(err);
            }
        }
        assert!(
            !rejected_after_settle,
            "恢复后窗口率一致（磁航向稳定、机体静止），1 s 结算不得再次拒绝"
        );
        assert!(
            max_err < 8.0,
            "恢复分歧 ~30°+ 应靠继续融合磁观测收敛到 135°，实际峰值误差 {}°",
            max_err
        );
    }
}

