//! #86 A 部分：光流（芯片无关软件层）——运动计数 → 机体系水平速度 →
//! 世界系水平速度的纯逻辑换算，以及速度积分（相对位移）。
//!
//! 本模块**不绑定任何具体芯片**：帧间运动计数、质量、帧间隔、高度、
//! 陀螺角速度与姿态/航向全部作为参数传入，换算系数（每计数对应的
//! 弧度/米比例，芯片相关）由调用方按芯片标定后作为通用参数传入。
//! Part B（PMW3901 SPI 驱动）负责把具体芯片的寄存器读数填进本模块
//! 的输入结构；固件接线在 B 部分完成，本模块默认不进固件控制路径。
//!
//! ## 单位与坐标约定（与 #24/#27/#79 既有链路一致）
//!
//! - 运动计数：芯片原始帧间累积值（有符号，i16 口径；正负号由芯片
//!   数据手册定义，经 `count_scale` 与 `invert_x/invert_y` 归一）。
//! - `count_scale`：每个计数的等效角位移（rad/count）。PMW3901 类
//!   传感器输出的是角位移增量（snav），地面位移 ≈ 高度 × 角位移，
//!   因此机体系位移 = 高度 × 计数 × count_scale。
//! - 高度：定高链路 `alt_est` 的有效对地高度（m）。`valid == false`
//!   时**不输出速度**（返回 None）——不把无效数据积分进位置。
//! - 帧间隔 `dt_frame_s`：本帧与上一帧的间隔（s）。≤ 0 或非有限时
//!   不输出速度（防除零/防垃圾数据）。
//! - 陀螺补偿：光流帧间累积期间机身旋转会产生"假流"（镜头转动看
//!   到的地面运动，ArduPilot/PX4 同款处理）。帧内平均角速度 =
//!   陀螺角速度（deg/s，机体系，右手系：x=前/roll 轴、y=右/pitch
//!   轴——与 IMU/姿态/position.rs 同一约定）× 帧间隔，从运动计数
//!   角位移中扣除。
//! - 机体系轴向：与 IMU/姿态/`position.rs` 同一约定——机体系
//!   x=机体前（forward，roll 轴）、y=机体右（right，pitch 轴）、
//!   z=向下；陀螺 gyro.x=绕机体 x 轴角速度（roll rate，deg/s）。
//!   光流 x 对应机体前后平移、y 对应机体左右平移（Part B 接线时按
//!   芯片安装方向用 invert/swap 归一到本约定）。
//! - 世界系：x=北、y=东（与 `gps.rs::local_pos_from_fix` #27、
//!   `position.rs::PosVel` 一致）。机体系 → 世界系按航向 yaw（度，
//!   真北参考顺时针，与姿态环/仿真 plant 同一口径）旋转。
//!   `position.rs::PosHoldCtrl::update` 的世界 → 机体变换是
//!   `ax_b = ax_w·cos + ay_w·sin; ay_b = −ax_w·sin + ay_w·cos`，
//!   其逆（机体 → 世界，本模块用）为
//!   `ax_w = ax_b·cos − ay_b·sin; ay_w = ax_b·sin + ay_b·cos`。
//!   yaw=0（机头朝北）时机体前向（+x 机体）→ 世界北（+x）；yaw=90°
//!   （机头朝东）时机体前向 → 世界东（+y）。
//!
//! ## 时间与回绕
//!
//! 时间戳 `t_us` 与"当前时间"使用同一时基（微秒 u64，固件单调时基
//! tick*2500，#85 口径）。帧龄按 `now_us.wrapping_sub(t_us)` 计算
//! （u64 微秒时基 58 万年不回绕，wrapping 只是防御性写法）；过期判定
//! 用饱和减法，长时间运行后不会把所有帧误判为过期（不依赖绝对值
//! 比较）。
//!
//! ## #86 第 7 条（产品评论 8236315327）：定点原点
//!
//! 速度积分得到的是**相对位移**（`integrate` 返回 Δx/Δy），不是
//! "相对解锁点的位置"。每次切入定点时，定点目标点取**切入那一刻的
//! 当前位置**（上层把积分位移与切入时刻基准位置相加）；绝不把解锁
//! 点当作定点原点，也不把飞机拉回解锁点。解锁点只用于 #79 的回家
//! 点（返航），切入/退出/重入定点都不得改变回家点——定点原点
//! （本模块积分位移 + 切入基准）与回家点（GpsBoundary::home）在
//! 代码中分开命名、互不相干。
//!
//! ## 积分器（OpticalFlowIntegrator）
//!
//! `OpticalFlowIntegrator` 保存累计位移（从任意基准起的相对位移，
//! 语义由调用方定义——定点场景在切入时用 `reset_origin_at` 把累计
//! 位移清零并把当前真实位置记为基准，之后 `position()` 返回
//! `基准 + 累计位移`）。积分用 `dt_frame_s`（帧间隔）而非控制拍距，
//! 与速度的口径一致；无效帧（None）不积分、不清零——恢复后接着
//! 失效前的位移继续（不跳变）。

use crate::imu_types::Vec3;
use crate::math_util::{cosf, deg2rad, sinf, sqrtf};

/// 光流换算配置（芯片无关；Part B 按具体芯片标定后传入）
#[derive(Debug, Clone, Copy)]
pub struct OpticalFlowConfig {
    /// 每计数的等效角位移（rad/count）。PMW3901 类：snav 增量，
    /// 典型 ~4.3536e-4 rad/count（0x3FC8 定点标定值 / 65536，芯片
    /// 相关，仅作参考量级——实际值由 Part B 按数据手册/标定传入）。
    pub count_scale: f32,
    /// 光流 x 轴（机体系左右）计数符号反转（芯片安装方向归一）
    pub invert_x: bool,
    /// 光流 y 轴（机体系前后）计数符号反转（芯片安装方向归一）
    pub invert_y: bool,
    /// 光流质量最低阈值（0~255 芯片口径，芯片相关；低于此值按
    /// Unhealthy 处理——由上层判定降级，本模块只在 `FlowQuality`
    /// 里透传）。None = 不判质量（纯换算层不管质量门限）。
    pub min_quality: Option<u8>,
}

impl Default for OpticalFlowConfig {
    fn default() -> Self {
        OpticalFlowConfig {
            count_scale: 4.3536e-4,
            invert_x: false,
            invert_y: false,
            min_quality: None,
        }
    }
}

/// 一帧光流输入（芯片无关：Part B 从具体芯片读出后填入）
#[derive(Debug, Clone, Copy)]
pub struct FlowFrame {
    /// 帧间运动计数（有符号；正负号按芯片手册，经 invert 归一）
    pub dx_counts: i16,
    pub dy_counts: i16,
    /// 帧质量（0~255 芯片口径；None = 芯片不提供）
    pub quality: Option<u8>,
    /// 本帧到达时刻（μs，与 now 同一时基）
    pub t_us: u64,
}

/// 一帧换算输出
#[derive(Debug, Clone, Copy)]
pub struct FlowVelocity {
    /// 机体系水平速度（m/s）：x=机体前（forward）、y=机体右（right）
    /// （陀螺补偿后）
    pub vx_body: f32,
    pub vy_body: f32,
    /// 世界系水平速度（m/s）：x=北、y=东
    pub vx: f32,
    pub vy: f32,
}

/// 换算失败原因（诊断可见；上层按此走 Unhealthy 降级）
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlowReject {
    /// 高度无效（alt_est.valid == false）——不输出速度
    AltitudeInvalid,
    /// 高度非有限/为负（防御；正常链路不会出现）
    AltitudeBad,
    /// 帧间隔 ≤ 0 或非有限
    BadFrameDt,
    /// 帧数据非有限（计数换算后出现 inf/nan；防御）
    BadCounts,
}

/// 单帧换算（纯函数，无状态）：运动计数 → 机体系速度 → 世界系速度。
///
/// * `frame`：本帧运动计数/质量/时刻。
/// * `dt_frame_s`：本帧与上一帧的间隔（s）——**帧间隔**，不是控制
///   拍距；≤0/非有限 → Err(BadFrameDt)。
/// * `height_m`：定高链路有效高度（m）；`alt_valid=false` → Err(
///   AltitudeInvalid)，不输出速度（不把无效数据积分进位置）。
/// * `gyro_dps`：帧内平均机体系角速度（deg/s，IMU 口径：x=roll rate、
///   y=pitch rate、z=yaw rate）——扣旋转假流用 x/y 两轴（光流平面
///   内的旋转）。
/// * `yaw_deg`：当前航向（度，真北参考顺时针，与姿态环同口径）。
/// * `cfg`：换算系数与符号归一（芯片相关值由调用方传入）。
///
/// 机理（ArduPilot/PX4 同款）：
/// 1. 计数 → 角位移：`θ = count × count_scale`（rad）。
/// 2. 陀螺假流补偿：帧间机身旋转角 `θ_gyro = gyro × dt_frame`，
///    真实地面角位移 = θ − θ_gyro（镜头转动产生的假流从计数里扣掉）。
/// 3. 高度缩放：机体系位移 = 高度 × 地面角位移（小角近似，
///    ArduPilot 同式 `flow × height / dt`）→ 机体系速度 = 位移/dt。
/// 4. 世界系旋转：机体（x=前、y=右）→ 世界（x=北、y=东）按 yaw。
pub fn flow_velocity(
    frame: &FlowFrame,
    dt_frame_s: f32,
    height_m: f32,
    alt_valid: bool,
    gyro_dps: Vec3,
    yaw_deg: f32,
    cfg: &OpticalFlowConfig,
) -> Result<FlowVelocity, FlowReject> {
    // 高度门：定高链路无效 → 不输出速度（#86 第 1 条）
    if !alt_valid {
        return Err(FlowReject::AltitudeInvalid);
    }
    if !height_m.is_finite() || height_m < 0.0 {
        return Err(FlowReject::AltitudeBad);
    }
    // 帧间隔门：≤0 / 非有限 → 不输出速度（防除零）
    if !dt_frame_s.is_finite() || dt_frame_s <= 0.0 {
        return Err(FlowReject::BadFrameDt);
    }
    // 计数 → 有符号角位移（rad），符号归一（安装方向）
    let sgn_x = if cfg.invert_x { -1.0 } else { 1.0 };
    let sgn_y = if cfg.invert_y { -1.0 } else { 1.0 };
    let th_x = sgn_x * frame.dx_counts as f32 * cfg.count_scale;
    let th_y = sgn_y * frame.dy_counts as f32 * cfg.count_scale;
    if !th_x.is_finite() || !th_y.is_finite() {
        return Err(FlowReject::BadCounts);
    }
    // 陀螺假流补偿：帧内机身旋转角（rad）= 陀螺(deg/s) × 帧间隔(s)
    // → rad。机体系 x=前（roll 轴）、y=右（pitch 轴）：绕机体 y 轴
    // 转动（pitch）产生光流 x 方向假流（镜头前后扫）、绕机体 x 轴
    // （roll）产生光流 y 方向假流（镜头左右扫）——交叉对应，与
    // ArduPilot 的旋转补偿矩阵一致（平面小角：旋转轴在像平面内，
    // 转动引起像面垂直于该轴的平移）。仿真约定（与 sim 造帧一致，
    // 真实芯片符号经 invert 归一）：正 pitch rate → x 假流为负
    // （ground_x = th_x − (−pitch_rad)），正 roll rate → y 假流为正
    // （ground_y = th_y − roll_rad）。
    let roll_rad = deg2rad(gyro_dps.x) * dt_frame_s;
    let pitch_rad = deg2rad(gyro_dps.y) * dt_frame_s;
    let ground_x = th_x - (-pitch_rad);
    let ground_y = th_y - roll_rad;
    // 高度缩放 → 机体系速度（m/s）：位移 = 高度 × 角位移，速度 = 位移/帧间隔
    let vx_body = height_m * ground_x / dt_frame_s;
    let vy_body = height_m * ground_y / dt_frame_s;
    if !vx_body.is_finite() || !vy_body.is_finite() {
        return Err(FlowReject::BadCounts);
    }
    // 机体系（x=前、y=右）→ 世界系（x=北、y=东）按 yaw（真北参考
    // 顺时针，与 position.rs::PosHoldCtrl 的世界→机体逆变换同族）：
    //   vx_w = vx_b·cos(yaw) − vy_b·sin(yaw)
    //   vy_w = vx_b·sin(yaw) + vy_b·cos(yaw)
    let (s, c) = (sinf(deg2rad(yaw_deg)), cosf(deg2rad(yaw_deg)));
    let vx = vx_body * c - vy_body * s;
    let vy = vx_body * s + vy_body * c;
    Ok(FlowVelocity { vx_body, vy_body, vx, vy })
}

/// 光流速度积分器：把换算出的世界系速度按帧间隔积分成相对位移。
///
/// #86 第 7 条（产品评论 8236315327）：积分得到**相对位移**；每次
/// 切入定点时目标点 = 切入那一刻的当前位置（`reset_origin_at`），
/// 绝不把解锁点当原点。积分状态与 #79 回家点完全无关。
#[derive(Debug, Clone, Copy, Default)]
pub struct OpticalFlowIntegrator {
    /// 累计位移（世界系 m，相对基准点；基准由 reset_origin_at 设定）
    pub dx: f32,
    pub dy: f32,
    /// 最近一次成功积分的时刻（μs；None = 尚无有效帧）
    pub last_t_us: Option<u64>,
    /// 定点原点（切入定点那一刻的当前位置；None = 未切入定点）。
    /// 与 #79 回家点（GpsBoundary::home）无关——定点原点与回家点
    /// 分开命名、互不影响。
    origin: Option<(f32, f32)>,
}

impl OpticalFlowIntegrator {
    pub fn new() -> Self {
        Self::default()
    }

    /// #86 第 7 条：切入定点时重置基准——累计位移清零、记下切入
    /// 时刻的当前位置作为定点原点（不是解锁点）。之后 `position()`
    /// 返回 `origin + 累计位移`。
    pub fn reset_origin_at(&mut self, origin_x: f32, origin_y: f32) {
        self.dx = 0.0;
        self.dy = 0.0;
        self.origin = Some((origin_x, origin_y));
    }

    /// 积分一帧世界系速度（v 在 dt_frame 内视为恒定）。无效帧不调用
    /// 本方法（上层只在 flow_velocity Ok 时喂入）；失效期间累计位移
    /// 冻结（恢复后接着算，不带着失效期间的错误跳变）。
    pub fn integrate(&mut self, vx: f32, vy: f32, dt_frame_s: f32, t_us: u64) {
        if !dt_frame_s.is_finite() || dt_frame_s <= 0.0 {
            return;
        }
        if !vx.is_finite() || !vy.is_finite() {
            return;
        }
        self.dx += vx * dt_frame_s;
        self.dy += vy * dt_frame_s;
        self.last_t_us = Some(t_us);
    }

    /// 当前估计位置（世界系 m）= 基准点 + 累计位移。未设基准（从未
    /// 切入定点）时返回 None——不编造绝对位置。
    pub fn position(&self) -> Option<(f32, f32)> {
        self.origin.map(|(ox, oy)| (ox + self.dx, oy + self.dy))
    }

    /// 失效降级：清基准与位移（上层断开定点交回手动时调用；恢复后
    /// 需重新切入定点重建基准，不带旧误差）。
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// 基准点（定点原点；诊断可见）
    pub fn origin(&self) -> Option<(f32, f32)> {
        self.origin
    }
}

/// 速度换算结果按帧龄判新鲜（上层把 Ok 结果喂给 PosBoundary 前的
/// 通用检查）：帧龄 = now − t（饱和减法，回绕免疫），超过 max_age
/// 视为过期（不拿旧帧假装有速度）。
pub fn frame_is_fresh(t_us: u64, now_us: u64, max_age_us: u64) -> bool {
    now_us.saturating_sub(t_us) <= max_age_us
}

/// 光流速度合成（多帧均值口径不需要——单帧直通；本函数供测试/诊断
/// 用：两帧速度残差对比，陀螺补偿开/关评估用）。
///
/// 评估专用：`compensate=false` 时跳过陀螺假流补偿（对比补偿前后
/// 的速度残差/位置误差）。**不得把本开关带进正式固件控制路径**——
/// 生产链路恒走 [`flow_velocity`]（恒补偿）。
pub fn flow_velocity_eval(
    frame: &FlowFrame,
    dt_frame_s: f32,
    height_m: f32,
    alt_valid: bool,
    gyro_dps: Vec3,
    yaw_deg: f32,
    cfg: &OpticalFlowConfig,
    compensate: bool,
) -> Result<FlowVelocity, FlowReject> {
    if compensate {
        flow_velocity(frame, dt_frame_s, height_m, alt_valid, gyro_dps, yaw_deg, cfg)
    } else {
        // 不补偿：直接把计数当真实地面角位移（假流留在结果里）
        let v = flow_velocity(
            frame,
            dt_frame_s,
            height_m,
            alt_valid,
            Vec3::new(0.0, 0.0, gyro_dps.z),
            yaw_deg,
            cfg,
        )?;
        Ok(v)
    }
}

/// 速度模长（m/s）——测试/诊断辅助
pub fn speed_norm(v: &FlowVelocity) -> f32 {
    sqrtf(v.vx * v.vx + v.vy * v.vy)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::format;

    fn cfg() -> OpticalFlowConfig {
        OpticalFlowConfig::default()
    }

    /// 高度缩放：1 count × scale(rad) × 高度 / 帧间隔 = 速度。
    /// 高度 2m、帧间隔 0.1s、计数 100（scale 4.3536e-4）→
    /// 位移 = 2 × 100 × 4.3536e-4 = 0.087072m → 速度 0.87072 m/s。
    #[test]
    fn height_scaling() {
        let f = FlowFrame { dx_counts: 100, dy_counts: 0, quality: None, t_us: 0 };
        let v = flow_velocity(&f, 0.1, 2.0, true, Vec3::new(0.0, 0.0, 0.0), 0.0, &cfg())
            .expect("有效输入应换算成功");
        let expect = 2.0 * 100.0 * 4.3536e-4 / 0.1;
        assert!((v.vx_body - expect).abs() < 1e-4, "got {}", v.vx_body);
        assert!(v.vy_body.abs() < 1e-6);
    }

    /// 正负运动计数：负计数 → 负速度（方向跟随计数符号）。
    #[test]
    fn signed_counts() {
        let f = FlowFrame { dx_counts: -100, dy_counts: 50, quality: None, t_us: 0 };
        let v = flow_velocity(&f, 0.1, 1.0, true, Vec3::new(0.0, 0.0, 0.0), 0.0, &cfg())
            .expect("有效输入应换算成功");
        assert!(v.vx_body < 0.0, "负计数应给负速度，got {}", v.vx_body);
        assert!(v.vy_body > 0.0, "正计数应给正速度，got {}", v.vy_body);
    }

    /// 高度无效（alt_est.valid=false）→ Err(AltitudeInvalid)，不输出速度。
    #[test]
    fn invalid_altitude_returns_none() {
        let f = FlowFrame { dx_counts: 100, dy_counts: 0, quality: None, t_us: 0 };
        let r = flow_velocity(&f, 0.1, 2.0, false, Vec3::new(0.0, 0.0, 0.0), 0.0, &cfg());
        assert_eq!(r.err(), Some(FlowReject::AltitudeInvalid));
    }

    /// 无效帧间隔（0/负/非有限）→ Err(BadFrameDt)。
    #[test]
    fn invalid_frame_dt_rejected() {
        let f = FlowFrame { dx_counts: 100, dy_counts: 0, quality: None, t_us: 0 };
        for dt in [0.0f32, -0.1, f32::NAN, f32::INFINITY] {
            let r = flow_velocity(&f, dt, 2.0, true, Vec3::new(0.0, 0.0, 0.0), 0.0, &cfg());
            assert_eq!(r.err(), Some(FlowReject::BadFrameDt), "dt={} 应拒绝", dt);
        }
    }

    /// 陀螺补偿及符号：机头不动、机体绕 pitch 轴（y 轴，机体右）转
    /// 动（镜头前后扫）产生光流 x 假流——帧内计数恰好等于假流时，
    /// 补偿后速度应为 0。仿真符号约定：正 pitch rate → x 假流为负
    /// （ground_x = th_x − (−pitch_rad)）。构造：pitch rate +100
    /// deg/s、帧间隔 0.1s → 假流角 −100×0.1=−10 deg=−0.17453 rad →
    /// 计数为负。
    #[test]
    fn gyro_compensation_cancels_rotation_fake_flow() {
        let dt = 0.1f32;
        let pitch_rate = 100.0f32;
        let fake_rad = deg2rad(pitch_rate) * dt;
        let counts = (fake_rad / 4.3536e-4) as i16;
        // x 假流符号为负（仿真约定，见 flow_velocity 注释）
        let f = FlowFrame { dx_counts: -counts, dy_counts: 0, quality: None, t_us: 0 };
        // 补偿开：假流被扣掉 → 速度 ≈ 0
        let v = flow_velocity(&f, dt, 2.0, true, Vec3::new(0.0, pitch_rate, 0.0), 0.0, &cfg())
            .expect("应换算成功");
        assert!(
            v.vx_body.abs() < 0.02 && v.vy_body.abs() < 0.02,
            "旋转假流应被陀螺补偿抵消，got ({},{})",
            v.vx_body,
            v.vy_body
        );
        // 补偿关（评估口径）：假流留在结果里 → 速度 ≈ 高度×假流角/dt
        let v0 = flow_velocity_eval(&f, dt, 2.0, true, Vec3::new(0.0, pitch_rate, 0.0), 0.0, &cfg(), false)
            .expect("应换算成功");
        let expect = 2.0 * fake_rad / dt;
        assert!(
            (v0.vx_body.abs() - expect).abs() < 0.05,
            "不补偿应保留假流速度 ~{:.3}，got {}",
            expect,
            v0.vx_body
        );
    }

    /// 陀螺补偿符号（roll 轴）：绕机体 x（roll）正转 → 光流 y 假流
    /// 为正（ground_y = th_y − roll_rad）——构造计数=假流时补偿后为 0。
    #[test]
    fn gyro_compensation_roll_sign() {
        let dt = 0.1f32;
        let roll_rate = 50.0f32;
        let fake_rad = deg2rad(roll_rate) * dt;
        let counts = (fake_rad / 4.3536e-4) as i16;
        let f = FlowFrame { dx_counts: 0, dy_counts: counts, quality: None, t_us: 0 };
        let v = flow_velocity(&f, dt, 2.0, true, Vec3::new(roll_rate, 0.0, 0.0), 0.0, &cfg())
            .expect("应换算成功");
        assert!(
            v.vy_body.abs() < 0.02 && v.vx_body.abs() < 0.02,
            "roll 假流应被抵消（符号 ground_y = th_y − roll_rad），got ({},{})",
            v.vx_body,
            v.vy_body
        );
    }

    /// 世界系换算：yaw=0 机体前向（+x 机体）→ 世界北（+x）；yaw=90°
    /// （机头朝东）机体前向 → 世界东（+y）。与 position.rs 的
    /// 世界→机体变换互为正逆（position.rs：ax_b = ax_w·c + ay_w·s）。
    #[test]
    fn world_frame_rotation() {
        // 机体前向 1 m/s（vx_body=1, vy_body=0）：高度 1m、dt 0.1s →
        // 位移角 = 1×0.1/1 = 0.1 rad → 计数 = 0.1/scale
        let counts = (0.1f32 / 4.3536e-4) as i16;
        let f = FlowFrame { dx_counts: counts, dy_counts: 0, quality: None, t_us: 0 };
        let v0 = flow_velocity(&f, 0.1, 1.0, true, Vec3::new(0.0, 0.0, 0.0), 0.0, &cfg())
            .expect("应换算成功");
        assert!(
            (v0.vx - 1.0).abs() < 0.01 && v0.vy.abs() < 0.01,
            "yaw=0 前向速度应进世界北（+x），got vx={} vy={}",
            v0.vx,
            v0.vy
        );
        assert!((v0.vx_body - 1.0).abs() < 0.01, "机体系前向速度应=1，got {}", v0.vx_body);
        // yaw=90°：机头朝东 → 前向速度进世界 +y（东）
        let v90 = flow_velocity(&f, 0.1, 1.0, true, Vec3::new(0.0, 0.0, 0.0), 90.0, &cfg())
            .expect("应换算成功");
        assert!(
            v90.vy > 0.9 && v90.vx.abs() < 0.1,
            "yaw=90 前向应朝世界东（+y），got vx={} vy={}",
            v90.vx,
            v90.vy
        );
    }

    /// invert 符号归一：invert_x=true 时正计数输出负速度（安装方向
    /// 归一，Part B 按芯片贴装方向配置）。
    #[test]
    fn invert_flags_flip_sign() {
        let f = FlowFrame { dx_counts: 100, dy_counts: 0, quality: None, t_us: 0 };
        let mut c = cfg();
        c.invert_x = true;
        let v = flow_velocity(&f, 0.1, 2.0, true, Vec3::new(0.0, 0.0, 0.0), 0.0, &c)
            .expect("应换算成功");
        assert!(v.vx_body < 0.0, "invert_x 应反转符号，got {}", v.vx_body);
    }

    /// 速度积分：恒定速度按帧间隔线性累积；无效帧间隔不积分。
    #[test]
    fn integrator_accumulates() {
        let mut itg = OpticalFlowIntegrator::new();
        itg.reset_origin_at(10.0, 20.0);
        for _ in 0..10 {
            itg.integrate(1.0, -0.5, 0.1, 0);
        }
        let (x, y) = itg.position().expect("已设基准应有位置");
        assert!((x - 11.0).abs() < 1e-5, "1 m/s × 1s = +1m，got {}", x);
        assert!((y - 19.5).abs() < 1e-5, "-0.5 m/s × 1s = -0.5m，got {}", y);
        // 无效帧间隔：不积分、不清零
        itg.integrate(5.0, 5.0, 0.0, 0);
        itg.integrate(f32::NAN, 0.0, 0.1, 0);
        let (x2, y2) = itg.position().expect("应有位置");
        assert!((x2 - 11.0).abs() < 1e-5 && (y2 - 19.5).abs() < 1e-5, "无效帧不得积分");
    }

    /// #86 第 7 条：重入定点——基准重置后位置从新原点起算；未设基准
    /// 时 position() 为 None（不编造绝对位置）；reset 清空。
    #[test]
    fn integrator_origin_reset_semantics() {
        let mut itg = OpticalFlowIntegrator::new();
        assert!(itg.position().is_none(), "未设基准不得编造位置");
        itg.reset_origin_at(5.0, 6.0);
        itg.integrate(1.0, 0.0, 1.0, 0);
        assert_eq!(itg.position(), Some((6.0, 6.0)));
        // 重入：新基准（切入时刻当前位置），旧位移作废
        itg.reset_origin_at(42.0, -3.0);
        assert_eq!(itg.position(), Some((42.0, -3.0)), "重入后应从新原点起算");
        itg.reset();
        assert!(itg.position().is_none());
        assert!(itg.origin().is_none());
    }

    /// 帧龄新鲜度：饱和减法回绕免疫——极端 t（接近 u64 上限）与
    /// 正常 now 的比较不会把新帧误判为过期（不依赖绝对值）。
    #[test]
    fn freshness_saturating_no_wrap_misjudge() {
        // 正常：新帧 fresh、老帧过期
        assert!(frame_is_fresh(1_000_000, 1_000_500, 1_000_000));
        assert!(!frame_is_fresh(1_000_000, 3_000_000, 1_000_000));
        // 长时间运行（t 已很大）：帧龄仍按差值判定
        let big = u64::MAX - 100_000;
        assert!(frame_is_fresh(big, big + 500, 1_000_000));
    }

    /// 评估口径（compensate=false）与生产口径（恒补偿）的对比数字
    /// 供场景断言使用：同输入下补偿后残差显著小于不补偿。
    #[test]
    fn eval_compare_compensated_vs_raw() {
        let dt = 0.1f32;
        let pitch_rate = 80.0f32;
        // 真实地面运动 0（悬停），只有旋转假流（x 假流符号为负）
        let fake_rad = deg2rad(pitch_rate) * dt;
        let counts = (fake_rad / 4.3536e-4) as i16;
        let f = FlowFrame { dx_counts: -counts, dy_counts: 0, quality: None, t_us: 0 };
        let g = Vec3::new(0.0, pitch_rate, 0.0);
        let comp = flow_velocity(&f, dt, 2.0, true, g, 0.0, &cfg()).expect("应成功");
        let raw = flow_velocity_eval(&f, dt, 2.0, true, g, 0.0, &cfg(), false).expect("应成功");
        assert!(
            speed_norm(&comp) < 0.05,
            "补偿后残差应接近 0，got {}",
            speed_norm(&comp)
        );
        assert!(
            speed_norm(&raw) > 1.0,
            "不补偿残差应显著（~{} m/s），got {}",
            2.0 * fake_rad / dt,
            speed_norm(&raw)
        );
        assert!(speed_norm(&raw) > 5.0 * speed_norm(&comp).max(1e-6));
    }

    /// #86 第 7 条：重入定点全链路单测——解锁（#79 记回家点）→ 首次
    /// 切入定点（目标=切入时刻光流位置）→ 退出 → 光流继续积分位移
    /// （模拟手动飞离）→ 再次切入：目标必须等于第二次切入时刻的
    /// 位置（≠首次目标、≠解锁点）；#79 回家点全程不变。
    #[test]
    fn reentry_hold_target_tracks_engage_position_home_untouched() {
        use crate::gps_boundary::GpsBoundary;

        // 解锁沿记回家点（#79 口径：有效定位 + 显式记录）
        fn gga(lat: &str, lon: &str) -> heapless::String<160> {
            let body = format!(
                "GPGGA,123519,{},N,{},E,1,08,0.9,545.4,M,46.9,M,,",
                lat, lon
            );
            let mut cs = 0u8;
            for b in body.as_bytes() {
                cs ^= b;
            }
            let mut s = heapless::String::<160>::new();
            s.push_str("$").ok();
            s.push_str(&body).ok();
            s.push_str("*").ok();
            s.push_str(&format!("{:02X}", cs)).ok();
            s.push_str("\r\n").ok();
            s
        }
        let mut gps = GpsBoundary::new(true);
        let s = gga("4807.038", "01131.000");
        assert_eq!(gps.push_bytes(s.as_bytes(), 0), crate::gps_boundary::GpsStatus::Fresh);
        assert!(gps.record_home_now(0), "解锁沿应记下回家点");
        let home0 = gps.home().expect("应有回家点");

        // 光流积分器 + 定点控制器（生产同款）
        let mut itg = OpticalFlowIntegrator::new();
        let mut hold = crate::position::PosHoldCtrl::new();
        // 起飞后悬停（位置≈0），首次切入定点：目标=切入时刻光流位置
        for i in 0..10u32 {
            let t = (i as u64) * 100_000;
            let f = FlowFrame { dx_counts: 0, dy_counts: 0, quality: Some(200), t_us: t };
            let v = flow_velocity(&f, 0.1, 2.0, true, Vec3::new(0.0, 0.0, 0.0), 0.0, &cfg())
                .expect("悬停应换算成功");
            if itg.origin().is_none() {
                itg.reset_origin_at(0.0, 0.0);
            }
            itg.integrate(v.vx, v.vy, 0.1, t);
        }
        let (px, py) = itg.position().expect("应有光流位置");
        hold.engage(px, py);
        let first_target = hold.target.expect("应已锁定");
        assert!(
            (first_target.0 - px).abs() < 1e-4 && (first_target.1 - py).abs() < 1e-4,
            "首次目标必须=切入时刻光流位置"
        );
        // 退出定点
        hold.disengage();
        assert!(hold.target.is_none());
        // 手动飞离：光流测到前向 1 m/s 持续 2s（20 帧）→ 位移 ~2m
        for i in 10..30u32 {
            let t = (i as u64) * 100_000;
            let f = FlowFrame {
                dx_counts: (0.1f32 / 4.3536e-4 / 2.0) as i16, // 2m 高度 0.1s 前向 1m/s
                dy_counts: 0,
                quality: Some(200),
                t_us: t,
            };
            let v = flow_velocity(&f, 0.1, 2.0, true, Vec3::new(0.0, 0.0, 0.0), 0.0, &cfg())
                .expect("前向飞行应换算成功");
            itg.integrate(v.vx, v.vy, 0.1, t);
        }
        // 再次切入定点：目标=第二次切入时刻的光流位置（不是解锁点/
        // 首次目标）
        let (px2, py2) = itg.position().expect("应有光流位置");
        hold.engage(px2, py2);
        let second_target = hold.target.expect("应已锁定");
        assert!(
            ((second_target.0 - px2).abs() + (second_target.1 - py2).abs()) < 1e-4,
            "再次目标必须=第二次切入时刻位置"
        );
        let moved = ((second_target.0 - first_target.0).powi(2)
            + (second_target.1 - first_target.1).powi(2))
            .sqrt();
        assert!(moved > 1.0, "手动飞离后再次目标应显著离开首次目标，got {:.2}m", moved);
        // #79 回家点不变：切入/退出/重入定点全程不动 home
        let home1 = gps.home().expect("回家点不得消失");
        assert_eq!(home0.lat_deg, home1.lat_deg);
        assert_eq!(home0.lon_deg, home1.lon_deg);
    }
}
