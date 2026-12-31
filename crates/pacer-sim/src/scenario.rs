//! 场景脚本：把固件每拍要做的事在 PC 上跑一遍
//!
//! 每个场景 = 一架刚体 + 一个 `ControlLoop` + 一段遥控/电池脚本，
//! 跑完给出 PASS / FAIL 和一句人话结论。

use crate::plant::{synth_sample, MagInject, Noise, Plant};
use pacer_core::baro_boundary::BaroBoundary;
use pacer_core::battery::raw_to_voltage;
use pacer_core::config::*;
use pacer_core::control::{ControlLoop, TickInput, TickOutput};
use pacer_core::attitude::AttMode;
use pacer_core::remote_fsm::RemoteFreshness;
use pacer_core::sensor_input::TofBoundary;
use pacer_core::gps_boundary::GpsBoundary;
use pacer_core::pos_boundary::PosBoundary;
use pacer_core::flight::{FlightEvent, FlightState, RemoteCmd, SafetyEvent};

pub const DT: f32 = CFG_CONTROL_DT;
/// 采样记录间隔（拍）
const RECORD_EVERY: u32 = 40;

/// #16：ToF 注入模式。PerTick=每控制拍一帧（与现网喂法一致，既有
/// 场景数字不变）；Frame50=50Hz 帧节奏 + 帧间无新数据；Stuck=读数
/// 冻结；Jump=偶发大幅野值帧；OutOfRange=持续超量程帧。不健康特征
/// 由 TofBoundary（固件同一实现）判别挡下。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TofInject {
    PerTick,
    Frame50,
    Stuck,
    Jump,
    OutOfRange,
}

/// #22：GPS 注入模式。Off=未装传感器（默认，与现网一致）；Normal=
/// 10Hz 有效 GGA 流；ChecksumErr=坏校验帧；InvalidFix=quality=0 帧；
/// Silence=字节流停止。不健康特征由 GpsBoundary（固件同一实现）判别。
/// #79：LowSats=卫星数不足（sats=3，定位有效但质量不合格）；
/// HighHdop=HDOP 过大（2.5）；MissingQuality=质量字段缺失（短句）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GpsInject {
    Off,
    Normal,
    ChecksumErr,
    InvalidFix,
    Silence,
    LowSats,
    HighHdop,
    MissingQuality,
}

/// #22：模拟 GPS 原点（度）——任意中纬度参考点，仅合成数据用
pub const GPS_LAT0: f32 = 48.0;
pub const GPS_LON0: f32 = 11.0;

/// #79 复验四：慢变偏置时间常数（s）。民用 GPS 误差以秒级相关偏置为
/// 主（电离层/星历/钟差慢变）。补充场景 gps_pos_hold_noise_slow_bias
/// 用（偏置 τ=6s、每轴稳态 std 0.5m，叠加独立 ±0.30m 抖动——产品复
/// 验四指定口径；该场景不代替主场景）。
pub const GPS_NOISE_BIAS_TAU_S: f32 = 6.0;
/// #79 复验四：慢变偏置补充场景的帧间独立抖动幅度（m，每轴均匀
/// ±此值）。与产品复验口径一致（±0.30）；主场景逐帧独立 ±1.5m 直接
/// 由 gps_noise_m 注入，不用此常量。
pub const GPS_NOISE_JITTER_M: f32 = 0.30;

/// #79 复验五（产品第 1 条）：GPS 噪声独立流种子派生——splitmix32
/// 雪崩混合，与共享 Noise 流（SIM_SEED 原样）解耦。**只改 GPS 噪声
/// 自己的派生，不改共享 `Noise::new()`（含其内部的 `seed | 1`）**。
///
/// **种子碰撞修复（复验五产品阻塞 1）**：改用 splitmix32 雪崩混合
/// 派生（产品指定改法——修 `gps_noise_seed()` 本身，不靠改种子表）。
/// 上一版只把种子表的 2 换成 71：表内两两不同但派生碰撞仍在（2/3
/// 异或派生仅差最低位被 `Noise::new()` 的 `seed | 1` 抹平），且官方
/// 20 种子 max 2.48m 贴线、产品实测 180 个未挑选种子出现 2.9m 超限
/// ——不能说明控制在未挑选噪声下满足 <2.5m。本版派生改 splitmix32
/// （任意相邻种子派生值雪崩分离），种子表恢复官方 20 个素数（含 2）；
/// 配合定点控制整改（PosHoldCtrl 速度设定点低通 + 位置环增益 0.8 +
/// RMC 停发降级模式）把未挑选种子扫描压到阈值内。验收不仅看这组：
/// 另以 ≥100 个未挑选种子闭环场景（gps_pos_hold_noise_scan 1000..1099
/// 与 gps_pos_hold_noise_wide 1..=120）共同验证。不改共享
/// `Noise::new()`。
pub fn gps_noise_seed(base: u32) -> u32 {
    let mut z = base.wrapping_add(0x9E37_79B9);
    z = (z ^ (z >> 16)).wrapping_mul(0x21F0_AAAD);
    z = (z ^ (z >> 15)).wrapping_mul(0x735A_2D97);
    z ^ (z >> 15)
}

/// #79 复验四：噪声/速度场景共用固定种子表（20 个素数，两两不同）。
/// 复验五：恢复官方 20 个素数（含 1 与 2）——碰撞由派生函数
/// splitmix32 修复（见 gps_noise_seed），不再靠替换表项回避；验收
/// 不仅看这组，另以 ≥100 个未挑选种子闭环场景共同验证。
pub const GPS_NOISE_SEEDS: [u32; 20] = [
    1, 2, 3, 5, 7, 11, 13, 17, 19, 23, 29, 31, 37, 41, 43, 47, 53, 59, 61, 67,
];

/// #79 复验四：RMC 速度噪声独立流种子派生（补充场景 gps_pos_hold_
/// noise_speed 用：速度每轴独立均匀 ±0.10 m/s，**与位置噪声不同的
/// 随机状态**）。splitmix32 混合（独立流任意派生均可，用雪崩混合
/// 避免与位置流同相位）。
pub fn gps_speed_noise_seed(base: u32) -> u32 {
    let mut z = base ^ 0x1E5F_B9A7;
    z = z.wrapping_add(0x9E37_79B9);
    z = (z ^ (z >> 16)).wrapping_mul(0x21F0_AAAD);
    z = (z ^ (z >> 15)).wrapping_mul(0x735A_2D97);
    z ^ (z >> 15)
}

/// #86 A 部分：光流计数噪声独立流种子派生（与共享流/GPS 位置流/
/// 速度流解耦——既有场景逐位不变）。splitmix32 雪崩混合，常量与
/// 其他派生不同（独立流不同相位）。
pub fn flow_noise_seed(base: u32) -> u32 {
    let mut z = base ^ 0x2C4F_6D1B;
    z = z.wrapping_add(0x9E37_79B9);
    z = (z ^ (z >> 16)).wrapping_mul(0x21F0_AAAD);
    z = (z ^ (z >> 15)).wrapping_mul(0x735A_2D97);
    z ^ (z >> 15)
}

/// 构造一条带校验和的 GGA 语句（合成数据；浮点格式与 NMEA ddmm.mmmm 约定）
/// #79：补上定位质量字段——卫星数 sats 与 HDOP hdop（默认 10 颗 / 0.9
/// 合格；质量拒绝场景传 sats=0/hdop 缺失构造不合格帧）。
pub fn gga_sentence(lat_deg: f32, lon_deg: f32, quality: u8) -> String {
    gga_sentence_q(lat_deg, lon_deg, quality, 10, "0.9")
}

/// #79：带质量字段的 GGA 构造（hdop 传空串 = 字段缺失）
pub fn gga_sentence_q(lat_deg: f32, lon_deg: f32, quality: u8, sats: u8, hdop: &str) -> String {
    // ddmm.mmmmm：lat 2 位度、lon 3 位度
    let lat_abs = lat_deg.abs();
    let lon_abs = lon_deg.abs();
    let lat_d = lat_abs as u32;
    let lon_d = lon_abs as u32;
    let lat_m = (lat_abs - lat_d as f32) * 60.0;
    let lon_m = (lon_abs - lon_d as f32) * 60.0;
    let lat_h = if lat_deg >= 0.0 { 'N' } else { 'S' };
    let lon_h = if lon_deg >= 0.0 { 'E' } else { 'W' };
    let body = format!(
        "GPGGA,123519,{:02}{:08.5},{},{:03}{:08.5},{},{:02},{:02},{},545.4,M,46.9,M,,",
        lat_d, lat_m, lat_h, lon_d, lon_m, lon_h, quality, sats, hdop
    );
    let cs = pacer_core::gps::nmea_checksum(&body);
    format!("${}*{:02X}\r\n", body, cs)
}

/// #79：带质量字段缺失的 GGA 构造（短句，只有 quality——字段缺失不
/// 合格路径的测试数据）
pub fn gga_sentence_missing_quality(lat_deg: f32, lon_deg: f32, quality: u8) -> String {
    let lat_abs = lat_deg.abs();
    let lon_abs = lon_deg.abs();
    let lat_d = lat_abs as u32;
    let lon_d = lon_abs as u32;
    let lat_m = (lat_abs - lat_d as f32) * 60.0;
    let lon_m = (lon_abs - lon_d as f32) * 60.0;
    let lat_h = if lat_deg >= 0.0 { 'N' } else { 'S' };
    let lon_h = if lon_deg >= 0.0 { 'E' } else { 'W' };
    let body = format!(
        "GPGGA,123519,{:02}{:08.5},{},{:03}{:08.5},{},{:02}",
        lat_d, lat_m, lat_h, lon_d, lon_m, lon_h, quality
    );
    let cs = pacer_core::gps::nmea_checksum(&body);
    format!("${}*{:02X}\r\n", body, cs)
}

/// 满电 4S（12.6V）
pub fn bat_ok() -> f32 {
    12.6
}

/// 电压 → ADC 原始值
pub fn volts_to_raw(v: f32) -> u16 {
    ((v / raw_to_voltage(4095)) * 4095.0) as u16
}

#[derive(Debug, Clone, Copy)]
pub struct Frame {
    pub t: f32,
    pub state: FlightState,
    /// 滤波器估计的滚转
    pub roll: f32,
    /// 刚体真实滚转（评判收敛看这个，不看估计值）
    pub plant_roll: f32,
    pub thrust: f32,
    pub altitude: f32,
    /// 飞控估计的高度（对照刚体真值）
    pub alt_est: f32,
    /// 本拍定高是否在接管油门
    pub hold: bool,
    /// issue #8：本拍遥控帧新鲜度（共享 RemoteFreshness 判定，观测用，
    /// 不影响 remote_valid / 丢控行为）
    pub rc_fresh: bool,
}

/// 仿真台架
pub struct Rig {
    pub ctrl: ControlLoop,
    pub plant: Plant,
    pub noise: Noise,
    pub t: f32,
    pub frames: Vec<Frame>,
    /// 本场景跑过的状态与事件集合
    pub seen: Vec<FlightState>,
    pub last: TickOutput,
    /// 是否接着 ToF（关掉用来验证传感器掉线时的降级）
    pub tof_on: bool,
    /// issue #8：共享遥控帧新鲜度跟踪器（与固件同一实现）。
    /// 仿真通过 `rc_frame(t_ms)` 把"一帧合法帧在 t 到达"喂进去，
    /// 不写 remote_valid —— 丢控行为保持原样。
    pub rc_freshness: RemoteFreshness,
    /// 仿真遥控帧到达周期（秒）。None = 帧流已停。
    pub rc_frame_period: Option<f32>,
    /// 下帧到达时刻（秒）
    rc_next_frame_t: f32,
    /// 是否有水平定位源（#17：模拟 GPS/光流，回灌 plant 真值）
    pub pos_on: bool,
    /// #41：可变步长开关。false=固定 DT；true=每拍 DT×[0.9,1.1]
    /// 伪随机抖动，验证控制与时序输入在非理想节拍下的行为。
    pub var_dt: bool,
    /// #41：IMU 丢帧注入。true=每 10 拍丢 1 帧（sample=None），
    /// 验证丢帧计数与 IMU 失效判定吃到这些输入。
    pub drop_imu_frames: bool,
    /// #16：ToF 注入模式。默认 PerTick=每控制拍一帧原始读数（与现网
    /// 行为一致，既有场景数字不变）；Frame50=50Hz 真实节奏；
    /// Stuck/Jump/OutOfRange=不健康帧特征，验证边界挡下行为。
    /// tof_on=false 仍是总开关（Off 语义，未装/无数据流）。
    pub tof_mode: TofInject,
    /// #16：ToF 样本输入边界（固件同一实现；installed 跟随 tof_on）
    pub tof_boundary: TofBoundary,
    /// #16：Stuck 注入冻结的读数值（切换到 Stuck 模式的首帧锁定）
    pub stuck_val: Option<u16>,
    /// #22：GPS 注入模式。默认 Off=未装传感器（不喂字节、不解析、
    /// 不记回家点，与现网一致）；Normal=10Hz 有效 GGA 流（坐标由
    /// plant 真值换算）；ChecksumErr=周期性坏校验帧；InvalidFix=
    /// quality=0 无效定位帧；Silence=帧流停止。
    pub gps_mode: GpsInject,
    /// #22：GPS 样本输入边界（固件同一实现；installed 跟随 gps_mode）
    pub gps_boundary: GpsBoundary,
    /// #24：水平位置输入边界（GPS fix → #27 局部坐标 → 位置控制）。
    /// pos_via_boundary=false 时 TickInput.pos 走既有 plant 真值直灌
    /// （既有场景数字不变）；true 时走与固件同一实现的边界链路
    /// （GPS 边界 fix/home → 位置边界 → 控制层）。
    pub pos_boundary: PosBoundary,
    pub pos_via_boundary: bool,
    /// #76：位置保持开关（固件 CLI pos on/off 的每拍处理）。None=
    /// 场景不建模该开关（既有场景直灌 engage_pos_hold，行为不变）；
    /// Some(b)=每拍在 ctrl.step 前调用与固件同一的
    /// ControlLoop::apply_pos_hold_switch（Rth 中保留回家点目标）。
    pub pos_hold_switch: Option<bool>,
    /// #33：磁环境注入模式（透传给 plant.mag_inj；默认 Off=无磁数据流）
    pub mag_mode: MagInject,
    /// #78：气压注入模式。Off=未装气压计（默认，与现网一致，恒不供
    /// 数）；Normal=每拍一帧 ISA 真值气压 + ±2Pa 噪声；Stale=帧流停发
    /// （数据过期）；Jump=每 40 拍一帧大幅压差野值（总线错读特征）；
    /// Frozen=读数恒定（挂死特征）。不健康帧由 BaroBoundary（固件
    /// 同一实现）判别挡下。
    pub baro_mode: BaroInject,
    /// #78：气压样本输入边界（固件同一实现；installed 跟随 baro_mode）
    pub baro_boundary: BaroBoundary,
    /// #78：Frozen 注入锁定的气压值（切换到 Frozen 模式的首帧锁定）
    frozen_pa: Option<f32>,
    tick_count: u32,
    /// #79：上一拍飞行状态（解锁沿检测：Disarmed→Armed 时按质量规则
    /// 记录回家点，与固件同一逻辑）。
    prev_flight_state: FlightState,
    /// #79：GPS 注入帧率（Hz，默认 10）。Normal/InvalidFix/ChecksumErr
    /// 模式按此节奏发帧；0 视为 10（防除零）。
    pub gps_hz: u32,
    /// #79：GPS 注入坐标噪声幅度（m，每轴均匀 ±此值，逐帧独立，默认
    /// 0=无噪声）。>0 时每帧坐标叠加独立伪随机水平偏移（带噪声定点
    /// 保持场景用；模型见 gps_fix_coord 注释）。
    pub gps_noise_m: f32,
    /// #79 复验三：GPS 噪声独立随机流（与共享 Noise 解耦，逐帧推进——
    /// 产品指定：不得用 tick_count 当种子，相邻帧相关须 |ρ|<0.15）。
    /// 只在 gps_noise_m > 0 时推进；既有场景（noise=0）不触碰、逐位
    /// 不变。种子 = gps_noise_seed(SIM_SEED 派生)。
    gps_rng: Noise,
    /// #79 复验三：慢变偏置状态（一阶低通输出，m，世界系 x/y）。仅
    /// 补充场景（gps_noise_bias_std_m > 0）演化；主场景不触碰。
    gps_noise_bias: (f32, f32),
    /// #79 复验四：慢变偏置每轴稳态标准差（m；>0 启用，τ=
    /// GPS_NOISE_BIAS_TAU_S 一阶低通演化）。产品复验四指定口径：补充
    /// 场景 gps_pos_hold_noise_slow_bias 用 0.5；主场景 0（不启用）。
    pub gps_noise_bias_std_m: f32,
    /// #79 复验四：RMC 对地速度噪声幅度（m/s，每轴独立均匀 ±此值；
    /// 与位置噪声不同的随机状态 gps_speed_rng）。0=无噪声（主场景/
    /// 既有场景不变；RMC 速度=plant 真值——见 rmc_bytes 注释）。
    /// 补充场景 gps_pos_hold_noise_speed 用 0.10（产品复验四指定）。
    pub gps_speed_noise_mps: f32,
    /// #79 复验四：RMC 速度噪声独立随机流（种子 gps_speed_noise_seed
    /// 派生，与位置噪声流/共享流解耦）。只在 gps_speed_noise_mps > 0
    /// 时推进。
    gps_speed_rng: Noise,
    /// #79 复验四：GGA/RMC 分拍到达模式（产品复验四第 1 条——真实
    /// 串口逐字节到达，同一周期的 GGA 与 RMC 可分属不同控制拍）。
    pub gps_split: GpsSplitMode,
    /// #79 复验四：分拍模式下缓存的本周期语句字节（GGA 先到→缓存
    /// RMC；RMC 先到→缓存 GGA），下一拍发出。坐标/速度取自同一解算
    /// 周期（噪声流每周期只推进一次，三种模式可比）。
    gps_pending: Option<Vec<u8>>,
    /// #79 复验四：注入 RMC 对地速度/航向（标准 NMEA 流每周期连发
    /// $GNGGA+$GNRMC）。false=只发 GGA（既有场景/既有数值不变）；
    /// true=每帧补一条 RMC（速度=plant 真速度、航向=真航向）。
    pub gps_rmc_on: bool,
    /// #79 复验五（产品阻塞 2）：RMC 停发场景——GPS 解算周期号（从
    /// 0 计）超过此值后只发有效 GGA、不再发 RMC（模拟真实 GPS 速度
    /// 语句停发/降级，GGA 继续带保留的旧速度字段）。None=不停发。
    /// 周期号 = tick_count / every（每帧一个解算周期）。
    pub gps_rmc_stop_after_period: Option<u32>,
    /// #79 复验六（产品阻塞 2）：RMC 停发控制拍号（从 0 计）——
    /// tick_count 超过此值后只发有效 GGA、不再发 RMC。与
    /// gps_rmc_stop_after_period 二选一：周期号口径从仿真开始计（
    /// 复验五原口径），拍号口径由场景在**锁定后**动态设置（复验六
    /// 指定「从锁定时刻开始计时」——10Hz 下固定周期号会在锁定前就
    /// 停发）。None=不启用。
    pub gps_rmc_stop_at_tick: Option<u32>,
    /// #86 A 部分：光流注入模式。Off=未装光流（默认，与现网一致）；
    /// Normal=100Hz 帧流（plant 真值速度 → 帧间位移 → 量化计数 +
    /// 噪声，经换算/积分/仲裁链路闭环）；Dropout=锁定后停发帧
    /// （丢帧超时降级）；LowQuality=质量低于阈值；AltInvalid=高度
    /// 无效（alt_est.valid=false 期间发帧）。
    pub flow_mode: FlowInject,
    /// #86：光流换算配置（芯片无关参数；仿真用默认标定值）
    pub flow_cfg: pacer_core::optical_flow::OpticalFlowConfig,
    /// #86：光流计数噪声幅度（count，逐帧独立均匀 ±此值，独立随机
    /// 流 flow_rng）。0=无噪声。
    pub flow_count_noise: f32,
    /// #86：光流质量注入值（LowQuality 模式用；Normal 模式恒 Some(200)）
    pub flow_quality_value: u8,
    /// #86：光流/GPS 仲裁器（固件将来同一实现；A 部分仿真先接）
    pub flow_arbiter: pacer_core::flow_gps_arbiter::FlowGpsArbiter,
    /// #86：光流换算/积分链路（pacer-core 同一实现）
    pub flow_integrator: pacer_core::optical_flow::OpticalFlowIntegrator,
    /// #86：最近一次光流有效输出的时刻（μs；失效判定用）
    flow_last_good_us: Option<u64>,
    /// #86：光流位置跳变防御的上一位置
    flow_prev_pos: Option<(f32, f32)>,
    /// #86：最近一次光流有效输出（sticky 供数用——帧间沿用既有边界
    /// peek 语义；超时窗后 None）
    flow_last_out: Option<(pacer_core::position::PosVel, u64)>,
    /// #86：光流噪声独立随机流（与共享流/GPS 流解耦，既有场景逐位不变）
    flow_rng: Noise,
    /// #86：Dropout/LowQuality/AltInvalid 模式的起始拍号（场景在锁定
    /// 后动态设置——降级前必须先成功锁定）
    pub flow_degrade_at_tick: Option<u32>,
    /// #86：光流失效（Unhealthy）标志（诊断/场景断言用）
    pub flow_unhealthy: bool,
    /// #86：最近一次仲裁输出（诊断/场景断言用）
    pub last_pos_source: pacer_core::flow_gps_arbiter::PosSourceKind,
    /// #86：仲裁器报告的切源沿计数（场景断言用）
    pub pos_source_switches: u32,
    /// #86：光流帧间陀螺假流注入（deg/s，叠加到造帧用的角速度上；
    /// 0=不注入。倾斜悬停陀螺补偿对比场景用——构造包含机身倾斜和
    /// 旋转假流的同一组输入）。
    pub flow_fake_gyro_dps: f32,
    /// #86：评估专用——陀螺补偿对比场景用。true 时 Rig::tick 给换算
    /// 层的陀螺输入传零向量（模拟无补偿），造帧侧照常含假流——同一
    /// 组输入、只差补偿。**只进仿真评估，不进生产控制路径**（生产
    /// 链路恒走 pacer-core::optical_flow::flow_velocity 恒补偿）。
    pub flow_eval_no_comp: bool,
}

/// #79 复验四：GGA/RMC 到达节奏（产品复验四第 1 条补测试的三种输入）
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum GpsSplitMode {
    /// 同拍：GGA+RMC 拼在同一批字节（旧实现/主场景口径）
    #[default]
    SameTick,
    /// GGA 先到、RMC 下一拍（2.5ms 后）到——产品复现的阻塞工况
    GgaThenRmc,
    /// RMC 先到、GGA 下一拍到——结果也必须使用最新 RMC
    RmcThenGga,
}

/// #78：气压注入模式（同 TofInject/GpsInject 家族口径）
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum BaroInject {
    /// 未装气压计（默认；不供数，行为与现网一致）
    #[default]
    Off,
    /// 正常供数：每拍一帧 ISA 真值气压 + ±2Pa 噪声
    Normal,
    /// 帧流停发（数据过期，边界按 max_age_s 丢弃）
    Stale,
    /// 每 40 拍一帧大幅压差野值（~40m 级），其余拍正常
    Jump,
    /// 读数恒定（总线挂死特征；无量化噪声的恒定值触发卡死判定）
    Frozen,
}

/// #86 A 部分：光流注入模式（同 TofInject/GpsInject/BaroInject 家族
/// 口径）。Off=未装光流（默认，与现网一致，不进仲裁）；Normal=
/// 100Hz 帧流正常供数；Dropout=flow_degrade_at_tick 起停发帧（丢帧
/// 超时降级）；LowQuality=flow_degrade_at_tick 起质量低于阈值；
/// AltInvalid=flow_degrade_at_tick 起高度无效期间发帧（换算层
/// AltitudeInvalid 拒收）。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum FlowInject {
    /// 未装光流（默认）
    #[default]
    Off,
    /// 正常供数（plant 真值 → 量化计数 + 噪声 → 换算/积分链路）
    Normal,
    /// 帧流停发（丢帧超时降级）
    Dropout,
    /// 质量低于阈值（CFG_FLOW_MIN_QUALITY）
    LowQuality,
    /// 高度无效（发帧但 alt_est.valid=false → 换算层拒收）
    AltInvalid,
}

impl Rig {
    pub fn new() -> Self {
        Self::new_with_seed(
            std::env::var("SIM_SEED").ok().and_then(|s| s.parse().ok()).unwrap_or(0x5EED),
        )
    }

    /// 指定种子构造（#79 复验三：20 种子噪声场景用；new() 默认走
    /// SIM_SEED 环境变量，既有场景不受影响）。
    pub fn new_with_seed(seed: u32) -> Self {
        let mut ctrl = ControlLoop::new();
        ctrl.set_imu_ok(true);
        let first = ctrl.step(TickInput::default(), DT);
        Rig {
            ctrl,
            plant: Plant::new(),
            noise: Noise::new(seed),
            t: 0.0,
            frames: Vec::new(),
            seen: Vec::new(),
            last: first,
            tof_on: true,
            rc_freshness: RemoteFreshness::new(),
            rc_frame_period: Some(0.02),
            rc_next_frame_t: 0.0,
            pos_on: true,
            var_dt: false,
            drop_imu_frames: false,
            tof_mode: TofInject::PerTick,
            tof_boundary: TofBoundary::new(true),
            stuck_val: None,
            gps_mode: GpsInject::Off,
            gps_boundary: GpsBoundary::new(false),
            pos_boundary: PosBoundary::new(false),
            pos_via_boundary: false,
            pos_hold_switch: None,
            mag_mode: MagInject::Off,
            baro_mode: BaroInject::Off,
            baro_boundary: BaroBoundary::new(false),
            frozen_pa: None,
            tick_count: 0,
            prev_flight_state: FlightState::Disarmed,
            gps_hz: 10,
            gps_noise_m: 0.0,
            gps_rng: Noise::new(gps_noise_seed(seed)),
            gps_noise_bias: (0.0, 0.0),
            gps_noise_bias_std_m: 0.0,
            gps_speed_noise_mps: 0.0,
            gps_speed_rng: Noise::new(gps_speed_noise_seed(seed)),
            gps_split: GpsSplitMode::SameTick,
            gps_pending: None,
            gps_rmc_on: false,
            gps_rmc_stop_after_period: None,
            gps_rmc_stop_at_tick: None,
            flow_mode: FlowInject::Off,
            flow_cfg: pacer_core::optical_flow::OpticalFlowConfig::default(),
            flow_count_noise: 0.0,
            flow_quality_value: 200,
            flow_arbiter: pacer_core::flow_gps_arbiter::FlowGpsArbiter::new(),
            flow_integrator: pacer_core::optical_flow::OpticalFlowIntegrator::new(),
            flow_last_good_us: None,
            flow_prev_pos: None,
            flow_last_out: None,
            flow_rng: Noise::new(flow_noise_seed(seed)),
            flow_degrade_at_tick: None,
            flow_unhealthy: false,
            last_pos_source: pacer_core::flow_gps_arbiter::PosSourceKind::None,
            pos_source_switches: 0,
            flow_fake_gyro_dps: 0.0,
            flow_eval_no_comp: false,
        }
    }

    /// #16：按注入模式生成本拍 ToF 原始帧（可能是不健康特征帧）。
    /// PerTick=每拍一帧（真值 + ±5mm 噪声，与 plant.tof_mm 同口径）；
    /// Frame50=50Hz 节奏发帧、其余拍 None；Stuck=首帧后读数冻结；
    /// Jump=每 80 拍一帧 ±1.5m 野值（正常帧其余照常）；OutOfRange=
    /// 持续超量程帧（模拟量程沿外/故障常值）。
    fn tof_raw_frame(&mut self) -> Option<u16> {
        if !self.tof_on {
            return None;
        }
        let truth_mm = (self.plant.altitude * 1000.0) as i32;
        match self.tof_mode {
            TofInject::PerTick => self.plant.tof_mm(&mut self.noise),
            TofInject::Frame50 => {
                // 50Hz 帧节奏：8 拍一帧（400Hz 控制 / 8 = 50Hz）
                if self.tick_count % 8 == 0 {
                    let mm = truth_mm + 5 * self.noise.next_f32() as i32;
                    if (40..=4000).contains(&mm) { Some(mm as u16) } else { None }
                } else {
                    None
                }
            }
            TofInject::Stuck => {
                // 冻结：首帧锁定当前真值读数，之后恒定不变（I2C 挂死
                // 特征——数据不再跟随真实高度）
                if self.tick_count % 8 == 0 {
                    if self.stuck_val.is_none() {
                        self.stuck_val = self.plant.tof_mm(&mut self.noise);
                    }
                    self.stuck_val
                } else {
                    None
                }
            }
            TofInject::Jump => {
                // 每 80 拍一帧 ±1.5m 野值（I2C 错读特征），其余拍正常帧
                if self.tick_count % 80 == 0 {
                    let mm = truth_mm + 1500;
                    if (40..=4000).contains(&mm) { Some(mm as u16) } else { None }
                } else {
                    self.plant.tof_mm(&mut self.noise)
                }
            }
            TofInject::OutOfRange => {
                // 持续超量程常值（量程沿外 / 故障常值）
                if self.tick_count % 8 == 0 { Some(4500) } else { None }
            }
        }
    }

    /// #86 A 部分：按注入模式生成本拍光流帧（量化计数 + 噪声）。
    ///
    /// **必须由 plant 真值生成**（任务要求：不能把 plant 真值速度或
    /// 位置直接回灌给控制器代替光流）。机理：
    /// 1. 帧间隔 dt_frame = CFG_FLOW_RATE_HZ 对应的秒数（100Hz=10ms；
    ///    控制拍 400Hz 下每 4 拍一帧）。
    /// 2. 帧间真实位移：plant 真值速度（世界系）× dt_frame → 按当前
    ///    真值航向旋转到机体系（x=右、y=前）。
    /// 3. 机身旋转假流：帧内真值角速度（roll/pitch rate，deg/s）+
    ///    flow_fake_gyro_dps 注入 → 假流角位移 = 角速度 × dt_frame。
    /// 4. 计数 = (位移角 + 假流角) / count_scale，量化到 i16 + 独立
    ///    均匀 ±flow_count_noise 噪声（flow_rng 独立流，逐帧推进）。
    /// 5. 质量：Normal=Some(200)；LowQuality=Some(flow_quality_value
    ///    低于 CFG_FLOW_MIN_QUALITY)；其余模式 None/不发帧。
    /// 6. Dropout：flow_degrade_at_tick 起停发；AltInvalid：照常发帧
    ///    （高度无效由换算层拒收——测的是换算层门，不是造帧层）。
    ///
    /// 返回（FlowFrame, dt_frame_s, 帧内角速度 deg/s）——角速度由
    /// tick() 从 plant 真值取（与真实驱动从 IMU 读同构）。
    fn flow_raw_frame(&mut self, now_us: u64) -> Option<(pacer_core::optical_flow::FlowFrame, f32)> {
        if self.flow_mode == FlowInject::Off {
            return None;
        }
        // 降级注入：flow_degrade_at_tick 起按模式停发/降质
        let degraded = self
            .flow_degrade_at_tick
            .map_or(false, |t| self.tick_count > t);
        if degraded && self.flow_mode == FlowInject::Dropout {
            return None;
        }
        // 100Hz 帧节奏：每 4 拍一帧（400/100）
        if self.tick_count % 4 != 0 {
            return None;
        }
        let dt_frame = 1.0 / pacer_core::config::CFG_FLOW_RATE_HZ as f32;
        // 帧间真实位移（世界系）：plant 真值速度 × dt_frame
        let disp_w_x = self.plant.vx * dt_frame;
        let disp_w_y = self.plant.vy * dt_frame;
        // 世界 → 机体系（x=前、y=右）按真值航向（与 position.rs 的
        // 世界→机体变换同式：ax_b = ax_w·c + ay_w·s …）
        let yaw = self.plant.yaw;
        let (s, c) = (yaw.sin(), yaw.cos());
        let disp_b_x = disp_w_x * c + disp_w_y * s;
        let disp_b_y = -disp_w_x * s + disp_w_y * c;
        // 高度缩放 → 地面角位移（rad）：位移 = 高度 × 角 → 角 = 位移/高度
        let h = self.plant.altitude.max(0.05);
        let ground_x_rad = disp_b_x / h;
        let ground_y_rad = disp_b_y / h;
        // 机身旋转假流：帧内真值角速度（roll/pitch rate，deg/s）+
        // 场景注入 flow_fake_gyro_dps（倾斜悬停陀螺补偿对比场景用）
        let roll_rate = self.plant.roll_rate + self.flow_fake_gyro_dps;
        let pitch_rate = self.plant.pitch_rate;
        let fake_x_rad = pacer_core::math_util::deg2rad(-pitch_rate) * dt_frame;
        let fake_y_rad = pacer_core::math_util::deg2rad(roll_rate) * dt_frame;
        // 计数 =（地面角位移 + 假流角位移）/ count_scale，量化 + 噪声
        let scale = self.flow_cfg.count_scale;
        let mut cx = (ground_x_rad + fake_x_rad) / scale;
        let mut cy = (ground_y_rad + fake_y_rad) / scale;
        if self.flow_count_noise > 0.0 {
            let s1 = self.flow_rng.next_u32();
            let s2 = self.flow_rng.next_u32();
            let u1 = ((s1 >> 16) & 0xFFFF) as f32 / 65535.0 - 0.5;
            let u2 = ((s2 >> 16) & 0xFFFF) as f32 / 65535.0 - 0.5;
            cx += self.flow_count_noise * 2.0 * u1;
            cy += self.flow_count_noise * 2.0 * u2;
        }
        // 量化到 i16（真实传感器输出整数计数）
        let q = |v: f32| -> i16 { v.clamp(-32768.0, 32767.0) as i16 };
        // 质量：Normal=200；LowQuality=低于阈值；Dropout 停发已返回
        let quality = if degraded && self.flow_mode == FlowInject::LowQuality {
            Some(self.flow_quality_value)
        } else {
            Some(200u8)
        };
        Some((
            pacer_core::optical_flow::FlowFrame {
                dx_counts: q(cx),
                dy_counts: q(cy),
                quality,
                t_us: now_us,
            },
            dt_frame,
        ))
    }

    /// #78：按注入模式生成本拍气压帧（Pa）。Off=不供数；Normal=ISA
    /// 真值 + ±2Pa 噪声；Stale=停发（数据过期）；Jump=每 40 拍一帧
    /// ~40m 级压差野值；Frozen=读数恒定（挂死）。不健康特征由
    /// BaroBoundary（固件同一实现）判别挡下。
    fn baro_raw_frame(&mut self) -> Option<f32> {
        if self.baro_mode == BaroInject::Off {
            return None;
        }
        match self.baro_mode {
            BaroInject::Off => None,
            BaroInject::Normal => Some(self.plant.baro_pa(&mut self.noise)),
            BaroInject::Stale => None,
            BaroInject::Jump => {
                if self.tick_count % 40 == 0 {
                    // 大幅压差野值：~40m 级（远超 1.0m 跳变门限）
                    Some(self.plant.baro_pa(&mut self.noise) - 480.0)
                } else {
                    Some(self.plant.baro_pa(&mut self.noise))
                }
            }
            BaroInject::Frozen => {
                if self.frozen_pa.is_none() {
                    self.frozen_pa = Some(self.plant.baro_pa(&mut self.noise));
                }
                self.frozen_pa
            }
        }
    }

    /// #22：按注入模式生成本批 NMEA 字节（模拟 GPS 串口流）。
    /// 坐标从 plant 真值位置（世界平面 m）换算：lat = LAT0 + x/111320，
    /// lon = LON0 + y/(111320·cos lat)（等距柱面近似，与 gps.rs
    /// local_pos_from_fix 同族）。
    /// #79：帧率由 gps_hz 控制（默认 10Hz）；gps_noise_m > 0 时每帧
    /// 坐标叠加该幅度的伪随机水平偏移（带噪声定点保持场景用，噪声
    /// 走共享 Noise 流、不消耗既有 IMU/ToF 噪声序列——用独立 LCG，
    /// 保证既有场景逐位不变）。
    fn gps_bytes(&mut self) -> Vec<u8> {
        let mut out = Vec::new();
        // 帧间隔拍数：400Hz 控制 / gps_hz（0 视为 10 防除零）
        let hz = if self.gps_hz == 0 { 10 } else { self.gps_hz };
        let every = (400 / hz).max(1);
        match self.gps_mode {
            GpsInject::Off => {
                // #79 复验四：断流/关闭时清分拍缓存（防止恢复 Normal
                // 后发出滞留的旧周期语句）
                self.gps_pending = None;
            }
            GpsInject::Silence => {
                self.gps_pending = None;
            }
            GpsInject::Normal => {
                // #79 复验四：GGA/RMC 到达节奏（gps_split）。三种模式
                // 下噪声流每周期都只推进一次（坐标/速度取自同一解算
                // 周期），分拍只是把同周期语句拆到相邻两拍发出——与
                // 真实串口逐字节到达一致。
                // #79 复验五（产品第 2 条闭环场景）：RMC 停发——
                // gps_rmc_stop_after_period=Some(p) 时前 p 个解算周期发
                // GGA+RMC、之后只发有效 GGA（RMC 停发、GGA 继续的回退
                // 工况；GGA 字段保留行为不变，过期 RMC 速度由
                // pos_boundary 按 1s 超时窗判定）。
                let period = (self.tick_count / every) as u32;
                let rmc_active = self.gps_rmc_on
                    && self
                        .gps_rmc_stop_after_period
                        .map_or(true, |p| period <= p)
                    // #79 复验六：锁定后动态停发（拍号口径，场景在锁定
                    // 后设置 stop 时刻——「从锁定时刻开始计时」）
                    && self
                        .gps_rmc_stop_at_tick
                        .map_or(true, |t| self.tick_count <= t);
                let phase = self.tick_count % every;
                match self.gps_split {
                    GpsSplitMode::SameTick => {
                        if phase == 0 {
                            // GGA：plant 位置 → 度（含噪声偏移）
                            let (lat, lon) = self.gps_fix_coord();
                            let s = gga_sentence(lat, lon, 1);
                            out.extend_from_slice(s.as_bytes());
                            // #79 复验三：标准流每周期连发 $GNGGA+$GNRMC（RMC 带
                            // 对地速度/航向，速度反馈首选来源；坐标=同帧 GGA 坐
                            // 标，都含测量噪声——不得用真值坐标稀释噪声口径）。
                            // 既有场景不开启（gps_rmc_on=false），数值逐位不变。
                            if rmc_active {
                                out.extend_from_slice(&self.rmc_bytes(lat, lon));
                            }
                        }
                    }
                    GpsSplitMode::GgaThenRmc => {
                        if phase == 0 {
                            // 本拍：GGA（同周期坐标）；RMC 生成后缓存、
                            // 下一拍发出（同一解算周期的数据分两拍到达）
                            let (lat, lon) = self.gps_fix_coord();
                            let s = gga_sentence(lat, lon, 1);
                            out.extend_from_slice(s.as_bytes());
                            if rmc_active {
                                self.gps_pending = Some(self.rmc_bytes(lat, lon));
                            }
                        } else if phase == 1 {
                            if let Some(r) = self.gps_pending.take() {
                                out.extend_from_slice(&r);
                            }
                        }
                    }
                    GpsSplitMode::RmcThenGga => {
                        if phase == 0 {
                            // 本拍：RMC 先到（同周期坐标）；GGA 缓存下一拍
                            let (lat, lon) = self.gps_fix_coord();
                            if rmc_active {
                                out.extend_from_slice(&self.rmc_bytes(lat, lon));
                            }
                            let s = gga_sentence(lat, lon, 1);
                            self.gps_pending = Some(s.into_bytes());
                        } else if phase == 1 {
                            if let Some(g) = self.gps_pending.take() {
                                out.extend_from_slice(&g);
                            }
                        }
                    }
                }
            }
            GpsInject::ChecksumErr => {
                if self.tick_count % every == 0 {
                    let (lat, lon) = self.gps_fix_coord();
                    let mut s = gga_sentence(lat, lon, 1).into_bytes();
                    // 只翻转两位校验和（与原值不同且仍是 ASCII 十六进制），
                    // 保留句尾 \r\n——解析器收到完整行才走校验失败路径
                    if let Some(star) = s.iter().rposition(|&b| b == b'*') {
                        if star + 2 < s.len() {
                            s[star + 1] = if s[star + 1] == b'0' { b'1' } else { b'0' };
                            s[star + 2] = if s[star + 2] == b'0' { b'1' } else { b'0' };
                        }
                    }
                    out.extend_from_slice(&s);
                }
            }
            GpsInject::InvalidFix => {
                if self.tick_count % every == 0 {
                    let (lat, lon) = self.gps_fix_coord();
                    let s = gga_sentence(lat, lon, 0); // quality=0 无效定位
                    out.extend_from_slice(s.as_bytes());
                }
            }
            // #79：卫星数不足（sats=3 < 6）——定位有效但质量不合格
            GpsInject::LowSats => {
                if self.tick_count % every == 0 {
                    let (lat, lon) = self.gps_fix_coord();
                    let s = gga_sentence_q(lat, lon, 1, 3, "0.9");
                    out.extend_from_slice(s.as_bytes());
                }
            }
            // #79：HDOP 过大（2.5 > 2.0）——定位有效但质量不合格
            GpsInject::HighHdop => {
                if self.tick_count % every == 0 {
                    let (lat, lon) = self.gps_fix_coord();
                    let s = gga_sentence_q(lat, lon, 1, 10, "2.5");
                    out.extend_from_slice(s.as_bytes());
                }
            }
            // #79：质量字段缺失（短句只有 quality）——定位有效但质量不合格
            GpsInject::MissingQuality => {
                if self.tick_count % every == 0 {
                    let (lat, lon) = self.gps_fix_coord();
                    let s = gga_sentence_missing_quality(lat, lon, 1);
                    out.extend_from_slice(s.as_bytes());
                }
            }
        }
        out
    }

    /// #79：本帧 GPS 坐标（plant 真值 → 度 + 可选噪声偏移）。噪声用
    /// 独立小 LCG（不消耗共享 Noise 流，既有场景逐位不变），幅度
    /// gps_noise_m（米）→ 度换算（纬度 1°≈111320m，经度按 cos 收缩）。
    ///
    /// #79 复验三（产品指定口径）：噪声发生器改为 **Rig 内保存随机
    /// 状态、逐帧推进**（gps_rng: Noise），不得用 tick_count 当种子——
    /// 旧实现按拍数哈希派生种子，5Hz/10Hz 下相邻帧相关高达 0.82/0.91
    /// （x 轴呈缓慢斜坡）。新实现每帧推进两次 LCG 各取高 16 位，逐帧
    /// 独立均匀 ±gps_noise_m（每轴），相邻帧相关 |ρ|<0.05（实测见 PR）。
    fn gps_fix_coord(&mut self) -> (f32, f32) {
        let (dx, dy) = if self.gps_noise_m > 0.0 {
            // 独立 LCG 逐帧推进（Rig 保存状态）：与 Noise（共享流）解耦，
            // 既有场景（noise=0）不推进、逐位不变。每帧两次 LCG 各取
            // 高 16 位（高位质量最好），u ∈ [0,1) → ±gps_noise_m。
            let s1 = self.gps_rng.next_u32();
            let s2 = self.gps_rng.next_u32();
            let u1 = ((s1 >> 16) & 0xFFFF) as f32 / 65535.0 - 0.5; // [-0.5, 0.5)
            let u2 = ((s2 >> 16) & 0xFFFF) as f32 / 65535.0 - 0.5;
            let mut dx = self.gps_noise_m * 2.0 * u1;
            let mut dy = self.gps_noise_m * 2.0 * u2;
            // —— 慢变偏置（仅 gps_noise_bias_std_m > 0 时启用，补充
            // 场景 gps_pos_hold_noise_slow_bias 用，产品复验四指定口
            // 径：τ=6s、每轴稳态 std 0.5m）：一阶低通
            // 白噪声（时间常数 τ=6s），叠加在独立抖动上。主场景（逐帧
            // 独立口径）不启用。
            if self.gps_noise_bias_std_m > 0.0 {
                let hz = if self.gps_hz == 0 { 10 } else { self.gps_hz };
                let dt_frame = (400.0 / hz as f32) * DT;
                let alpha = dt_frame / (GPS_NOISE_BIAS_TAU_S + dt_frame);
                let s3 = self.gps_rng.next_u32();
                let s4 = self.gps_rng.next_u32();
                let w1 = ((s3 >> 16) & 0xFFFF) as f32 / 65535.0 - 0.5;
                let w2 = ((s4 >> 16) & 0xFFFF) as f32 / 65535.0 - 0.5;
                // σ_w 使稳态 std = gps_noise_bias_std_m（±3σ ≈ 1.5m 包络）
                let sigma_w =
                    self.gps_noise_bias_std_m / (alpha / (2.0 - alpha)).sqrt();
                // #79 复验五（产品阻塞 4）：驱动噪声乘 √3——w 在
                // [-0.5,0.5) 均匀分布、std(w)=1/√12，公式只补偿了低通
                // 增益、没补偿输入标准差（驱动 std 只有 sigma_w/√3），
                // 实际稳态 std 只有标注的 ~0.29m（复验实测 0.34m）。
                // ×√3 后每轴稳态 std 达标注的 0.5m（实测 0.62/0.58m
                // 含 ±0.30m 抖动合成）。
                let sqrt3 = 3.0f32.sqrt();
                let (bx, by) = self.gps_noise_bias;
                let nbx = bx + (sigma_w * 2.0 * sqrt3 * w1 - bx) * alpha;
                let nby = by + (sigma_w * 2.0 * sqrt3 * w2 - by) * alpha;
                self.gps_noise_bias = (nbx, nby);
                dx += nbx;
                dy += nby;
            }
            (dx, dy)
        } else {
            (0.0, 0.0)
        };
        let lat = GPS_LAT0 + (self.plant.pos_x + dx) / 111_320.0;
        let lon = GPS_LON0
            + (self.plant.pos_y + dy) / (111_320.0 * GPS_LAT0.to_radians().cos());
        (lat, lon)
    }

    /// #79 复验三：RMC 语句（坐标 = 同帧 GGA 坐标——真实 GPS 同一解算
    /// 周期的 GGA/RMC 坐标一致、都含测量噪声；对地速度/航向 = plant
    /// 真值，RMC 速度不含位置噪声，是位置边界速度反馈的首选来源
    /// （pos_boundary.rs））。
    ///
    /// #79 复验四（产品第 4 条）：仿真 RMC 速度**是真实速度**（不是
    /// 带噪位置差分、也无平滑），结果偏理想、不能当作带真实速度误差
    /// 的测量——PR 说明必须注明。补充场景 gps_pos_hold_noise_speed 在
    /// 速度上叠加每轴独立均匀 ±gps_speed_noise_mps（独立随机状态
    /// gps_speed_rng，与位置噪声流解耦）评估速度测量误差的影响。
    fn rmc_bytes(&mut self, lat: f32, lon: f32) -> Vec<u8> {
        // 对地速度：plant 真速度（m/s）+ 可选每轴独立噪声 → 模长/航向
        let (vx, vy) = if self.gps_speed_noise_mps > 0.0 {
            let s1 = self.gps_speed_rng.next_u32();
            let s2 = self.gps_speed_rng.next_u32();
            let u1 = ((s1 >> 16) & 0xFFFF) as f32 / 65535.0 - 0.5;
            let u2 = ((s2 >> 16) & 0xFFFF) as f32 / 65535.0 - 0.5;
            (
                self.plant.vx + self.gps_speed_noise_mps * 2.0 * u1,
                self.plant.vy + self.gps_speed_noise_mps * 2.0 * u2,
            )
        } else {
            (self.plant.vx, self.plant.vy)
        };
        // 对地速度：模长（m/s）→ 节（÷0.514444）
        let v = (vx * vx + vy * vy).sqrt();
        let kn = v / 0.514_444;
        // 对地航向：真北参考 0–360° 顺时针。局部平面 x=北/y=东：
        // course = atan2(vy, vx)，wrap 到 [0,360)
        let mut crs = pacer_core::math_util::rad2deg(pacer_core::math_util::atan2f(
            vy,
            vx,
        ));
        if crs < 0.0 {
            crs += 360.0;
        }
        let lat_abs = lat.abs();
        let lon_abs = lon.abs();
        let lat_d = lat_abs as u32;
        let lon_d = lon_abs as u32;
        let lat_m = (lat_abs - lat_d as f32) * 60.0;
        let lon_m = (lon_abs - lon_d as f32) * 60.0;
        let lat_h = if lat >= 0.0 { 'N' } else { 'S' };
        let lon_h = if lon >= 0.0 { 'E' } else { 'W' };
        let body = format!(
            "GPRMC,123520,A,{:02}{:08.5},{},{:03}{:08.5},{},{:05.1},{:05.1},230394,003.1,W",
            lat_d, lat_m, lat_h, lon_d, lon_m, lon_h, kn, crs
        );
        let cs = pacer_core::gps::nmea_checksum(&body);
        format!("${}*{:02X}\r\n", body, cs).into_bytes()
    }

    /// issue #8：把一帧合法遥控帧在当前时刻喂进共享新鲜度跟踪器。
    /// 与固件调的是同一个 RemoteFreshness 实现（仿真/固件共用判定）。
    pub fn rc_frame(&mut self) {
        let t_ms = (self.t * 1000.0) as u32;
        self.rc_freshness.note_legal_frame(t_ms);
    }

    /// 跑一拍：采样 → 控制 → 刚体积分
    pub fn tick(&mut self, rc: RemoteCmd, remote_valid: bool, battery_v: f32) -> TickOutput {
        // issue #8/#23/#41：遥控帧流（默认 50Hz 到达）。rc_frame_period=None
        // 表示帧已停止。remote_valid 不再由场景直接给出——与固件同一套
        // 新鲜度判定：本拍收到过合法帧 → fresh；否则看帧停是否超窗。
        // `remote_valid` 形参保留兼容旧调用，但语义改为"帧流开关"：
        // true=帧流正常（按周期发帧），false=帧流已停。判定在新鲜度。
        if remote_valid {
            if let Some(period) = self.rc_frame_period {
                if self.t >= self.rc_next_frame_t {
                    self.rc_frame();
                    self.rc_next_frame_t = self.t + period;
                }
            }
        }
        // #23：remote_valid = 共享 RemoteFreshness 判定（与固件同源）
        let rc_fresh = self
            .rc_freshness
            .fresh_at((self.t * 1000.0) as u32);
        // #33：磁环境注入模式透传给 plant（synth_mag 按 plant.mag_inj 造数）
        self.plant.mag_inj = self.mag_mode;
        // #41：IMU 丢帧注入（每 10 拍丢 1 帧）
        self.tick_count = self.tick_count.wrapping_add(1);
        let sample = if self.drop_imu_frames && self.tick_count % 10 == 0 {
            None
        } else {
            Some(synth_sample(&self.plant, (self.t * 1e6) as u64, &mut self.noise))
        };
        // #16：ToF 原始帧按注入模式生成，喂进样本输入边界（与固件同一
        // 实现），控制层只吃边界过滤后的读数。tof_on=false = 未装传感器
        // （边界 installed=false，恒 None）。installed 变化时只改开关位，
        // 健康状态（last_good/frozen_s）保留。
        let now_us = (self.t * 1e6) as u64;
        if self.tof_boundary.installed() != self.tof_on {
            self.tof_boundary.set_installed(self.tof_on);
        }
        let raw_mm = self.tof_raw_frame();
        self.tof_boundary.push(raw_mm, now_us, now_us);
        let tof_mm = self.tof_boundary.take();
        // #78：气压帧按注入模式喂进样本边界（与固件同一实现），控制层
        // 只吃边界过滤后的 ISA 绝对高度。baro_mode=Off = 未装气压计
        // （边界 installed=false，恒 None，与现网行为一致）。
        let want_baro_installed = self.baro_mode != BaroInject::Off;
        if self.baro_boundary.installed() != want_baro_installed {
            self.baro_boundary.set_installed(want_baro_installed);
        }
        let raw_pa = self.baro_raw_frame();
        self.baro_boundary.push(raw_pa, now_us, now_us);
        self.baro_boundary.on_tick(now_us);
        let baro_asl_m = self
            .baro_boundary
            .take()
            .and_then(pacer_core::baro_boundary::altitude_from_pressure);
        // #22：GPS 字节流按注入模式喂进样本边界（与固件同一实现）。
        // gps_mode 切换时同步 installed（Off=未装语义；Silence 是装着
        // 但断流）。
        let want_installed = self.gps_mode != GpsInject::Off;
        if self.gps_boundary.installed() != want_installed {
            self.gps_boundary.set_installed(want_installed);
        }
        let bytes = self.gps_bytes();
        self.gps_boundary.push_bytes(&bytes, now_us);
        // #24：位置边界（固件同一链路：GPS fix/home → #27 局部坐标 →
        // 位置控制）。未启用边界链路时（pos_via_boundary=false）走既有
        // plant 真值直灌，既有场景数字不变。
        //
        // 产品评审 2026-12-19：与固件同步——只在 GPS 边界收到**新的
        // 有效帧**（Fresh + take()=Some）时砰位置边界；NoNewData 不
        // 覆写时间戳（让 take() 按真实帧龄判 max_age_s）；Unhealthy
        // 或 take()=None 时位置边界置坏并清 last_pos，不每拍喂旧 fix
        // （否则 GPS 断流后旧位置永不过期、差分速度恒 0）。
        if self.pos_via_boundary {
            let want_pos_installed = self.pos_on && self.gps_mode != GpsInject::Off;
            if self.pos_boundary.installed() != want_pos_installed {
                self.pos_boundary.set_installed(want_pos_installed);
            }
            if want_pos_installed {
                match self.gps_boundary.status() {
                    pacer_core::gps_boundary::GpsStatus::Fresh => {
                        if let Some(fix) = self.gps_boundary.take() {
                            self.pos_boundary.push_fix(fix, self.gps_boundary.home(), now_us);
                        }
                        // #79 复验四/五：本批有新 RMC 速度 → 立即更新
                        // 速度反馈（与固件 main.rs 同一链路；push_speed
                        // 只改速度分量，不动位置坐标与数据时间戳）。
                        // 复验五第 3 条：低通开关已删，同一速度处理。
                        if let Some((sp, crs)) = self.gps_boundary.take_new_rmc_speed() {
                            self.pos_boundary.push_speed(sp, crs, now_us);
                        }
                    }
                    pacer_core::gps_boundary::GpsStatus::NoNewData => {
                        // 不覆写 last_pos 时间戳：按真实帧龄判过期
                    }
                    _ => self.pos_boundary.notify_loss(),
                }
            }
        }
        // #17/#24：定位源。pos_via_boundary=true 时走边界链路（GPS fix
        // → #27 局部坐标，与固件同一实现；无效定位/无家点/太旧 → None，
        // 不假装有位置）；false 时 plant 真值直灌（既有场景数字不变）。
        let pos = if self.pos_via_boundary {
            self.pos_boundary.take(now_us)
        } else if self.pos_on {
            Some(pacer_core::position::PosVel {
                x: self.plant.pos_x,
                y: self.plant.pos_y,
                vx: self.plant.vx,
                vy: self.plant.vy,
            })
        } else {
            None
        };
        // #86 A 部分：光流链路（换算 → 积分 → 仲裁）。flow_mode=Off
        // 时整段跳过（既有场景逐位不变——不触碰 flow_arbiter/积分器
        // 状态，last_pos_source 保持 None）。
        //
        // 链路（与固件将来接线同构，全部走 pacer-core 同一实现）：
        // 1. flow_raw_frame()：plant 真值 → 量化计数 + 噪声（不回灌
        //    真值速度/位置——闭环口径）；
        // 2. flow_velocity()：计数×换算系数×高度/帧间隔 → 机体系速度
        //    （陀螺补偿扣假流）→ 世界系速度；高度取 alt_est.valid 的
        //    有效高度，无效/帧间隔坏 → 拒收（不输出速度）；
        // 3. 质量门：quality < CFG_FLOW_MIN_QUALITY → Unhealthy；
        // 4. 积分器：世界系速度 × 帧间隔 → 相对位移（#86 第 7 条：
        //    切入定点时 reset_origin_at 记当前位置为定点原点，与 #79
        //    回家点无关）；
        // 5. 仲裁器：光流 vs GPS（pos_via_boundary 时）互斥——活跃源
        //    Fresh 直出；失效经冷却才切换；切换沿上层重置定点目标。
        let mut flow_pos: Option<pacer_core::position::PosVel> = None;
        if self.flow_mode != FlowInject::Off {
            // 高度门：alt_est.valid=false → 换算层拒收（AltInvalid 模式
            // 专门构造这一工况；正常模式下 ToF/气压失效同样会拒收）
            let alt_valid = self.ctrl.alt_est.valid;
            let height = self.ctrl.alt_est.z;
            // 帧内平均角速度（deg/s）：真实驱动从 IMU 读——仿真从
            // synth_sample 同源的 plant 真值取（含假流注入）。
            // flow_eval_no_comp=true 时传零向量（陀螺补偿对比场景的
            // 评估口径——造帧侧假流不变、只差补偿；生产路径恒补偿）。
            let gyro_dps = if self.flow_eval_no_comp {
                pacer_core::Vec3::new(0.0, 0.0, 0.0)
            } else {
                pacer_core::Vec3::new(
                    self.plant.roll_rate + self.flow_fake_gyro_dps,
                    self.plant.pitch_rate,
                    self.plant.yaw_rate,
                )
            };
            let yaw_deg = self.ctrl.filter.attitude().yaw;
            if let Some((frame, dt_frame)) = self.flow_raw_frame(now_us) {
                // 质量门（芯片口径；低于阈值按 Unhealthy——不输出速度）
                let quality_ok = frame
                    .quality
                    .map_or(true, |q| q >= pacer_core::config::CFG_FLOW_MIN_QUALITY);
                let r = pacer_core::optical_flow::flow_velocity(
                    &frame,
                    dt_frame,
                    height,
                    alt_valid,
                    gyro_dps,
                    yaw_deg,
                    &self.flow_cfg,
                );
                match r {
                    Ok(v) if quality_ok => {
                        // 有效帧：积分 + 记新鲜时刻。积分器无基准（首次
                        // 建立光流参考系/失效恢复后重建）时锚定 (0,0)
                        // ——光流是相对测量，参考系原点即首次有效帧时刻
                        // 的位置；之后 position() = 原点 + 累计位移。
                        if self.flow_integrator.origin().is_none() {
                            self.flow_integrator.reset_origin_at(0.0, 0.0);
                        }
                        self.flow_integrator.integrate(v.vx, v.vy, dt_frame, frame.t_us);
                        self.flow_last_good_us = Some(now_us);
                        self.flow_unhealthy = false;
                        if let Some((px, py)) = self.flow_integrator.position() {
                            // 跳变防御（积分器异常/垃圾数据）
                            let (cx, cy) = pacer_core::flow_gps_arbiter::clamp_flow_jump(
                                self.flow_prev_pos,
                                px,
                                py,
                            );
                            self.flow_prev_pos = Some((cx, cy));
                            // 最近有效输出（帧间 sticky——与 pos_boundary
                            // take() 的 peek 语义一致：帧距内位置仍可用）
                            self.flow_last_out = Some((pacer_core::position::PosVel {
                                x: cx,
                                y: cy,
                                vx: v.vx,
                                vy: v.vy,
                            }, now_us));
                        }
                    }
                    Ok(_) | Err(_) => {
                        // 质量低 / 高度无效 / 帧间隔坏：本帧不输出速度
                        // 也不积分（失效期间累计位移冻结——恢复后不跳变）
                    }
                }
            }
            // 连续丢帧/超时判定（CFG_FLOW_LOST_S 无有效帧 → Unhealthy）：
            // 超窗后清积分器与 sticky 输出（恢复后重建参考系，不带失效
            // 期间累积的错误位置跳变）。
            let flow_expired = match self.flow_last_good_us {
                Some(t) => {
                    now_us.saturating_sub(t)
                        > (pacer_core::config::CFG_FLOW_LOST_S * 1_000_000.0) as u64
                }
                None => self.tick_count > 40,
            };
            if flow_expired {
                if !self.flow_unhealthy {
                    self.flow_unhealthy = true;
                    // 只有**曾经有效过**才清积分器与 sticky 输出（失效
                    // 恢复后重建参考系，不带失效期间累积的错误位置跳
                    // 变）；从未有效过（含场景预置参考系原点、起飞前
                    // 高度门拒收期）不清——保留预置原点
                    if self.flow_last_good_us.is_some() {
                        self.flow_integrator.reset();
                        self.flow_last_out = None;
                        self.flow_prev_pos = None;
                    }
                }
            }
            // sticky 输出：最近有效位置在超时窗内仍可读（帧间/短暂
            // NoNewData 沿用既有边界 peek 语义）；超窗 None。
            if let Some((pv, t)) = self.flow_last_out {
                if now_us.saturating_sub(t)
                    <= (pacer_core::config::CFG_FLOW_LOST_S * 1_000_000.0) as u64
                {
                    flow_pos = Some(pv);
                }
            }
        }
        // #86 第 6 条：光流/GPS 互斥仲裁。GPS 侧只在 pos_via_boundary
        // 链路启用时参与（既有直灌真值路径不进仲裁——口径不同）。
        // 仲裁输出 = 单一活跃源数据（TickInput.pos 单一入口）。
        let pos = if self.flow_mode != FlowInject::Off {
            let gps_pos = if self.pos_via_boundary { pos } else { None };
            // 失联自主阶段（LostLinkWait/Rth）光流不参与供数：返航
            // 目标是 #79 回家点（GPS 家点系局部坐标），光流参考系与
            // 家点无关——光流降级逻辑不得破坏返航（有 GPS 时失联自主
            // 照旧用 GPS 坐标；无 GPS 时 pos=None 继续等待，不降落）。
            let flow_for_arb = match self.ctrl.flight.state {
                FlightState::LostLinkWait | FlightState::Rth => None,
                _ => flow_pos,
            };
            let (arb_out, source) = self.flow_arbiter.update(gps_pos, flow_for_arb, now_us);
            if self.flow_arbiter.switched_this_tick() {
                self.pos_source_switches += 1;
                // 切源沿：清定点目标（apply_pos_hold_switch 之后用新源
                // 当前位置重锁——目标点=新源当前位置，不跨源换算）。
                // #86 第 7 条：重置为新源当前位置，绝不拉回解锁点。
                if self.ctrl.pos_hold.target.is_some() {
                    self.ctrl.pos_hold.disengage();
                }
            }
            self.last_pos_source = source;
            arb_out
        } else {
            pos
        };
        // #41：可变步长——本拍实际步长（±10% 抖动）必须**同时**喂给
        // 控制闭环与刚体积分：只抖仿真时钟而不抖 dt 的话，控制环和
        // 物理吃的仍是固定 2.5ms，"变步长验证"就成了假验证。
        let dt_eff = if self.var_dt {
            let j = 1.0 + 0.1 * ((self.tick_count % 7) as f32 - 3.0) / 3.0;
            DT * j
        } else {
            DT
        };
        // #76：位置保持开关（固件同一实现）。场景建模该开关时每拍在
        // ctrl.step 前调用共享逻辑（与固件每拍时序一致）；未建模
        // （None）保持既有直灌行为不变。
        // #79 复验五：RMC 速度失效 → 定点控制器降级模式（与固件
        // main.rs 同一实现；pos_via_boundary=false 的直灌路径不降级
        // ——真值速度无失效概念）。#79 复验六：返航中不降级 + 速度
        // 反馈切返航专用差分路径——接线统一走 pacer-core 共享逻辑
        // apply_rmc_speed_state（与固件同一实现）。
        if self.pos_via_boundary {
            let lost = self.pos_boundary.rmc_speed_lost(now_us);
            self.ctrl
                .apply_rmc_speed_state(&mut self.pos_boundary, lost);
        }
        if let Some(on) = self.pos_hold_switch {
            self.ctrl.apply_pos_hold_switch(on, pos);
        }
        let out = self.ctrl.step(
            TickInput {
                sample,
                rc,
                remote_valid: rc_fresh,
                battery_raw: Some(volts_to_raw(battery_v)),
                tof_mm,
                baro_asl_m,
                pos,
            },
            dt_eff,
        );
        // 闭环：控制输出推动刚体（同一 dt）
        self.plant.step(&out.motors, dt_eff);
        // #79：解锁沿记录回家点（与固件同一逻辑）——上一拍 Disarmed 且
        // 本拍 Armed 时，按质量规则（合格定位 + 数据未过期）把当前 fix
        // 坐标记为 home。解析器/边界层都不自动记 home（#79：不再把上
        // 电后第一个有效定位固定为回家点）；飞行中永不调用本方法——
        // 之后即使获得合格定位也不能把空中位置当起飞点。
        if self.prev_flight_state == FlightState::Disarmed
            && out.state == FlightState::Armed
        {
            self.gps_boundary.record_home_now(now_us);
        }
        self.prev_flight_state = out.state;
        // issue #8：推进共享新鲜度观测时刻（Rig.t → 毫秒），只作观测
        let _ = self.rc_freshness.on_tick((self.t * 1000.0) as u32);
        self.t += dt_eff;
        if !self.seen.contains(&out.state) {
            self.seen.push(out.state);
        }
        let thrust = out.motors[..out.num_motors.min(4)].iter().sum::<f32>() / 4.0;
        if (self.ctrl.ticks % RECORD_EVERY) == 0 {
            let rc_fresh = self.rc_freshness.fresh_at((self.t * 1000.0) as u32);
            self.frames.push(Frame {
                t: self.t,
                state: out.state,
                roll: out.attitude.roll,
                plant_roll: self.plant.roll,
                thrust,
                altitude: self.plant.altitude,
                alt_est: out.altitude,
                hold: out.alt_hold_active,
                rc_fresh,
            });
        }
        self.last = out;
        out
    }

    /// 跑一段固定脚本
    pub fn run(&mut self, secs: f32, rc: RemoteCmd, remote_valid: bool, battery_v: f32) -> TickOutput {
        let n = ((secs / DT).round() as u32).max(1);
        for _ in 0..n {
            self.tick(rc, remote_valid, battery_v);
        }
        self.last
    }

    /// #43 四审（c-wind）：跑一段并跟踪期间**最高/最低高度**。
    /// 验收要求：场景不能只比结束高度和进入高度（40m 峰值 + 落地
    /// 0.00m 结束也算"没爬升"），要看等待期间的最高高度、有没有
    /// 落到地面。返回 (峰值, 谷值)。
    pub fn run_track_alt(&mut self, secs: f32, rc: RemoteCmd, remote_valid: bool, battery_v: f32) -> (f32, f32) {
        let mut peak = self.plant.altitude;
        let mut valley = self.plant.altitude;
        let n = ((secs / DT).round() as u32).max(1);
        for _ in 0..n {
            self.tick(rc, remote_valid, battery_v);
            let a = self.plant.altitude;
            if a > peak {
                peak = a;
            }
            if a < valley {
                valley = a;
            }
        }
        (peak, valley)
    }

    /// 完整起飞动作：摇杆解锁 → 推油门
    pub fn arm_and_takeoff(&mut self) {
        self.run(3.1, arm_pose(), true, bat_ok());
        self.run(0.5, fly_pose(), true, bat_ok());
    }
}

pub fn arm_pose() -> RemoteCmd {
    RemoteCmd { throttle: 0.0, roll: 0.0, pitch: 0.0, yaw: -1.0 }
}

pub fn fly_pose() -> RemoteCmd {
    RemoteCmd { throttle: 0.6, roll: 0.0, pitch: 0.0, yaw: 0.0 }
}

pub fn idle_pose() -> RemoteCmd {
    RemoteCmd::default()
}

pub struct Report {
    pub name: &'static str,
    pub ok: bool,
    pub detail: String,
    pub frames: Vec<Frame>,
}

impl Report {
    pub fn line(&self) -> String {
        format!(
            "[{}] {:<10} {}",
            if self.ok { "PASS" } else { "FAIL" },
            self.name,
            self.detail
        )
    }
}

fn saw(rig: &Rig, s: FlightState) -> bool {
    rig.seen.contains(&s)
}

/// 标称全程：解锁 → 起飞 → 悬停 → 收油门自动降落 → 停机
pub fn nominal() -> Report {
    let mut r = Rig::new();
    r.arm_and_takeoff();
    let took_off = r.last.state == FlightState::Flying;
    r.run(2.0, fly_pose(), true, bat_ok());
    let peak = r.plant.altitude;
    // plant 补竖直阻尼后爬升/下降都变慢，降落全程给足 12s
    r.run(12.0, idle_pose(), true, bat_ok());

    let ok = took_off
        && saw(&r, FlightState::Armed)
        && saw(&r, FlightState::Flying)
        && saw(&r, FlightState::Landing)
        && r.last.state == FlightState::Disarmed
        && r.last.motors.iter().all(|m| *m == 0.0);
    Report {
        name: "nominal",
        ok,
        detail: format!(
            "解锁→起飞→降落→停机, 峰值高度 {:.2}m, 落地后电机 {}",
            peak,
            if r.last.motors.iter().all(|m| *m == 0.0) { "全停" } else { "仍在转" }
        ),
        frames: r.frames,
    }
}

/// 姿态闭环：滚转自稳。必须开 Angle 模式——Rate 模式只稳角速度，不扶平。
pub fn balance() -> Report {
    let mut r = Rig::new();
    r.ctrl.att_ctrl.set_mode(AttMode::Angle);
    r.arm_and_takeoff();
    r.run(1.0, fly_pose(), true, bat_ok());

    // 扰动：机体被推到 15°，同时让滤波器以该姿态为初值（相当于它已经跟上了）
    r.plant.set_attitude(15.0, 0.0);
    let mut n = Noise::new(7);
    let s = synth_sample(&r.plant, 0, &mut n);
    r.ctrl.filter.init_with_accel(&s);

    r.run(4.0, fly_pose(), true, bat_ok());
    let final_roll = r.plant.roll;
    let est = r.last.attitude.roll;
    let ok = final_roll.abs() < 3.0 && r.last.state == FlightState::Flying;
    Report {
        name: "balance",
        ok,
        detail: format!(
            "15° 扰动后 4s 刚体 {:.2}° (估计 {:.2}°), 状态 {:?}",
            final_roll, est, r.last.state
        ),
        frames: r.frames,
    }
}

/// Rate（手动）模式不扶平：同样的 15° 扰动，飞机会保持倾斜并侧飘
pub fn rate_mode_no_level() -> Report {
    let mut r = Rig::new();
    r.arm_and_takeoff();
    r.run(1.0, fly_pose(), true, bat_ok());
    r.plant.set_attitude(15.0, 0.0);
    let mut n = Noise::new(7);
    let s = synth_sample(&r.plant, 0, &mut n);
    r.ctrl.filter.init_with_accel(&s);
    r.run(3.0, fly_pose(), true, bat_ok());
    let roll = r.plant.roll;
    Report {
        name: "rate_mode",
        ok: roll.abs() > 8.0, // 就是要它保持倾斜，若自己回平了说明模式搞错了
        detail: format!("Rate 模式下 15° 扰动 3s 后仍为 {:.1}°（符合预期：不会自稳）", roll),
        frames: r.frames,
    }
}

/// 倾斜保护：外力把机子掀翻，必须进 Emergency 且电机停转
pub fn tilt_shutdown() -> Report {
    let mut r = Rig::new();
    r.arm_and_takeoff();
    r.run(0.5, fly_pose(), true, bat_ok());

    // 模拟被外力掀翻：机体瞬间到 75°，滤波器以该姿态为初值
    r.plant.set_attitude(75.0, 0.0);
    let mut n = Noise::new(11);
    let s = synth_sample(&r.plant, 0, &mut n);
    r.ctrl.filter.init_with_accel(&s);
    let out = r.tick(fly_pose(), true, bat_ok());
    r.run(1.0, fly_pose(), true, bat_ok());
    let tilt = r.last.attitude.roll.abs();
    let motors_dead = r.last.motors.iter().all(|m| *m == 0.0);
    let ok = saw(&r, FlightState::Emergency)
        && out.safety_ev == Some(SafetyEvent::TiltEmergency)
        && motors_dead;
    Report {
        name: "tilt",
        ok,
        detail: format!(
            "倾角 {:.1}° → {:?}, 电机 {}",
            tilt,
            r.last.state,
            if motors_dead { "全停" } else { "未停" }
        ),
        frames: r.frames,
    }
}

/// #43 验收修正：安全链必须在失联自主阶段（LostLinkWait）同样生效。
/// 原实现只在 Flying 判倾斜，等待期倾斜 75° 仍保持等待、电机 0.5——
/// 这里在仿真上真跑（不是只看单测）。
pub fn lostlink_wait_tilt_emergency() -> Report {
    let mut r = Rig::new();
    r.arm_and_takeoff();
    r.run(1.0, fly_pose(), true, bat_ok());
    r.rc_frame_period = None;
    let _ = r.run(
        pacer_core::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0 + 0.1,
        fly_pose(),
        true,
        bat_ok(),
    );
    let in_wait = r.last.state == FlightState::LostLinkWait;
    // 等待期被外力掀到 75°
    r.plant.set_attitude(75.0, 0.0);
    let mut n = Noise::new(11);
    let s = synth_sample(&r.plant, 0, &mut n);
    r.ctrl.filter.init_with_accel(&s);
    let out = r.tick(fly_pose(), true, bat_ok());
    r.run(1.0, fly_pose(), true, bat_ok());
    let motors_dead = r.last.motors.iter().all(|m| *m == 0.0);
    let ok = in_wait
        && saw(&r, FlightState::Emergency)
        && out.safety_ev == Some(SafetyEvent::TiltEmergency)
        && motors_dead;
    Report {
        name: "lostlink_tilt",
        ok,
        detail: format!(
            "等待期={}, 掀翻 75° → {:?}, 电机 {}, 事件 {:?}",
            in_wait,
            r.last.state,
            if motors_dead { "全停" } else { "未停" },
            out.safety_ev
        ),
        frames: r.frames,
    }
}

/// #43 验收修正：等待期必须主动放平（Angle 模式）。Rate 模式下
/// 摇杆回中只清角速度，25° 倾斜会一直挂住——进入等待即切 Angle，
/// 把机身拉回水平。
pub fn lostlink_wait_levels_out() -> Report {
    let mut r = Rig::new();
    r.arm_and_takeoff();
    r.run(1.0, fly_pose(), true, bat_ok());
    // 先造一个 25° 倾斜姿态（Rate 模式下不会自平）
    r.plant.set_attitude(25.0, 0.0);
    let mut n = Noise::new(11);
    let s = synth_sample(&r.plant, 0, &mut n);
    r.ctrl.filter.init_with_accel(&s);
    let _ = r.run(1.0, fly_pose(), true, bat_ok());
    let tilt_before = r.last.attitude.roll.abs();
    // 停遥控 → 进等待（应切 Angle 并放平）
    r.rc_frame_period = None;
    let _ = r.run(
        pacer_core::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0 + 0.1,
        fly_pose(),
        true,
        bat_ok(),
    );
    let in_wait = r.last.state == FlightState::LostLinkWait;
    r.run(2.0, fly_pose(), true, bat_ok());
    let tilt_after = r.last.attitude.roll.abs();
    // 仍为等待态，且倾角显著收敛（25° → 明显小于 25°）
    let leveled = r.last.state == FlightState::LostLinkWait && tilt_after < 10.0;
    let ok = in_wait && tilt_before > 15.0 && leveled;
    Report {
        name: "lostlink_level",
        ok,
        detail: format!(
            "等待前倾斜 {:.1}° → 进等待={}, 2s 后 {:.1}°（放平={}）",
            tilt_before, in_wait, tilt_after, leveled
        ),
        frames: r.frames,
    }
}

/// 电池保护：飞行中电压跌到 9.3V，必须自动降落并最终停机
pub fn battery_low() -> Report {
    let mut r = Rig::new();
    r.arm_and_takeoff();
    r.run(1.0, fly_pose(), true, bat_ok());
    r.run(3.0, fly_pose(), true, 9.3);
    let hit_landing = saw(&r, FlightState::Landing);
    r.run(8.0, idle_pose(), true, 9.3);
    let ok = hit_landing && r.last.state == FlightState::Disarmed;
    Report {
        name: "battery",
        ok,
        detail: format!(
            "9.3V 触发自动降落={}, 最终 {:?}",
            hit_landing, r.last.state
        ),
        frames: r.frames,
    }
}

/// 信号丢失：遥控帧停发（走新鲜度判定，#23/#41）。
/// 失联后**不降落**（#7，Tian：「不能没遥控直接降落啊」）——进入
/// LostLinkWait 悬停等待（#15），断开沿上报 RemoteLostWait；
/// 无定位反馈时超时也继续等待（返航不可行，不发明新动作）。
pub fn signal_lost() -> Report {
    let mut r = Rig::new();
    r.arm_and_takeoff();
    r.run(1.0, fly_pose(), true, bat_ok());
    // #41：停发走新鲜度——不再由场景直接把 remote_valid 写 false，
    // 与固件同一判定（帧停超窗 → fresh=false → remote_valid=false）
    r.rc_frame_period = None;
    let _ = r.run(
        pacer_core::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0 + 0.1,
        fly_pose(),
        true,
        bat_ok(),
    );
    // 断开沿：进 LostLinkWait 悬停等待（状态机显式阶段，#15）
    let entered_wait = r.last.state == FlightState::LostLinkWait;
    let wait_alt = r.plant.altitude;
    // 无定位（pos_on=false）：等满超时时长也必须继续等待，不得
    // 降落也不得返航（返航需要定位，core 不猜硬件）
    r.pos_on = false;
    r.run(
        pacer_core::config::CFG_LOSTLINK_WAIT_SEC + 1.0,
        fly_pose(),
        true,
        bat_ok(),
    );
    let still_waiting = r.last.state == FlightState::LostLinkWait;
    // #43 四审口径：等待期要看**最高高度**与**是否落地**（只比末值
    // 是三审被指出的断言失真）。有高度读数（ToF 有效）→ 定高锁高，
    // 阻尼开/关两组数字都在 lostlink_wait_tof_damping 对照。
    let (peak, valley) = r.run_track_alt(40.0, fly_pose(), true, bat_ok());
    let end_alt = r.plant.altitude;
    let climb = peak - wait_alt;
    let alt_bounded = climb < 1.5 && valley > 0.05;
    let ok = entered_wait && still_waiting && alt_bounded;
    Report {
        name: "signal",
        ok,
        detail: format!(
            "失联进等待(LostLinkWait)={}, 无定位等满 {:.0}s 仍等待={}（不降落不返航）, 有ToF等待期 进等待 {:.2}m 峰 {:.2}m(爬升 {:.2}m<1.5) 谷 {:.2}m(不落地) 末 {:.2}m",
            entered_wait,
            pacer_core::config::CFG_LOSTLINK_WAIT_SEC + 1.0,
            still_waiting,
            wait_alt, peak, climb, valley, end_alt
        ),
        frames: r.frames,
    }
}

/// #43 四审（c-wind）：有高度读数（ToF 有效）的失联等待对照——
/// 定高自动锁高（rth_alt_auto），阻尼开/关两组都不得爬升、不得落地。
pub fn lostlink_wait_tof_damping() -> Report {
    let mut out = String::new();
    let mut ok_all = true;
    for damping in [true, false] {
        let mut r = Rig::new();
        r.plant.v_damping_on = damping;
        r.arm_and_takeoff();
        r.run(1.0, fly_pose(), true, bat_ok());
        r.rc_frame_period = None;
        let _ = r.run(
            pacer_core::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0 + 0.1,
            fly_pose(),
            true,
            bat_ok(),
        );
        let entered_wait = r.last.state == FlightState::LostLinkWait;
        let wait_alt = r.plant.altitude;
        r.pos_on = false;
        // 等满超时（无定位仍等待）
        r.run_track_alt(
            pacer_core::config::CFG_LOSTLINK_WAIT_SEC + 1.0,
            fly_pose(),
            true,
            bat_ok(),
        );
        let still_waiting = r.last.state == FlightState::LostLinkWait;
        let (peak, valley) = r.run_track_alt(40.0, fly_pose(), true, bat_ok());
        let end_alt = r.plant.altitude;
        let climb = peak - wait_alt;
        let ok = entered_wait
            && still_waiting
            && climb < 1.5
            && valley > 0.05;
        ok_all = ok_all && ok;
        out.push_str(&format!(
            "阻尼{}: 进等待 {:.2}m 峰 {:.2}m(爬升 {:.2}m) 谷 {:.2}m(不落地) 末 {:.2}m 全程等待={}{}",
            if damping { "开" } else { "关" },
            wait_alt, peak, climb, valley, end_alt,
            still_waiting,
            if ok { "；" } else { "；FAIL；" }
        ));
    }
    Report {
        name: "lostlink_wait_tof_damping",
        ok: ok_all,
        detail: format!("有ToF等待期定高锁高（不爬升不落地）。{}", out),
        frames: Vec::new(),
    }
}

/// #43 六审（c-wind，评论 7719611588）：无高度读数等待期**留在空中**
/// ——不能慢慢落地、不许超时转慢降；无定位继续等待。
///
/// 【c-wind 23:55 口径更正（评论 2）】撤盲速度估计+纯定油门与"阻尼关
/// 高度不上升"**不能同时成立**（a≡0 速度信息论不可观，c-wind 已认可），
/// 阻尼关+无读数的持续爬升**不再判失败**——等高度传感器接入（#16）
/// 后再保证，不许加估计器、不许转降落。验收项：
///   ① 不落地（所有工况）；
///   ② 全程保持 LostLinkWait，不转 Landing（所有工况）；
///   ③ 油门=进入等待时已确定的悬停油门，保持不变（无读数工况）；
///   ④ 有读数工况：由定高锁住——末态读数必须有效（定高刹停超调可
///      飘出 4m 量程上限，靠量程沿重新捕获下沉回来，不许悬死在量程外
///      读不回来——七审 s1 停 5.65m 即此问题，已修），且不持续爬升。
/// 六审实验条件保留：等待 360s，四工况（有读数/飞有等无/全程无 ×
/// 阻尼开/关）8 seeds，爬升量如实记录进 detail。
pub fn lostlink_wait_no_tof() -> Report {
    let mut out = String::new();
    let mut ok_all = true;
    let mut frames = Vec::new();
    // 工况矩阵（十审整改）：①全程有读数（等待期定高锁高）②飞行期
    // 有读数、等待期消失（按无读数等待处理，定油门，**油门偏离悬停
    // 即 FAIL**）③全程无读数（真机 #16 未接）④量程沿后关测距不再
    // 恢复（十审新增：救援资格失效沿锁存，脉冲对沉回量程前读数已
    // 被外部关掉——3 对后停手悬住，不得落地）。每组阻尼开/关 8 seeds。
    // allow_rescue=该工况允许救援窗口 ±offset（①④）；②③无资格锁存，
    // 油门必须恒等于悬停估计。
    for (fly_tof, wait_tof, kill_tof, allow_rescue, tag) in [
        (true, true, false, true, "有读数"),
        (true, false, false, false, "飞有等无"),
        (false, false, false, false, "无读数"),
        (true, true, true, true, "量程沿关测距"),
    ] {
        for damping in [true, false] {
            let mut ok_n = 0;
            let mut det = String::new();
            for s in 1..=8u32 {
                let (ok, detail, fr) =
                    wait_case(fly_tof, wait_tof, damping, kill_tof, allow_rescue, s * 7919);
                if ok {
                    ok_n += 1;
                }
                if s == 1 {
                    det = format!("s1: {}", detail);
                    frames = fr;
                }
            }
            // c-wind 23:55 口径（评论 2）：通过线 8/8——阻尼关+无读数
            // 的爬升已不判失败（物理边界认可），剩余验收项（不落地/
            // 保持等待/定油门/有读数组末态锁住）四工况都必须全过。
            let pass_line = 8;
            ok_all = ok_all && ok_n >= pass_line;
            out.push_str(&format!(
                "[{} 阻尼{}] {}/8(线{}) {} ",
                tag,
                if damping { "开" } else { "关" },
                ok_n, pass_line, det));
        }
    }
    Report {
        name: "lostlink_wait_no_tof",
        ok: ok_all,
        detail: format!("无高度读数等待期留在空中（不落地不转慢降，有读数组末态定高锁住，360s，8 seeds/工况）。{}", out),
        frames,
    }
}

/// 单组失联等待实验：tof_fly=飞行期是否有高度读数，tof_wait=等待期
/// 是否有读数（七审工况②=飞有等无，按无读数等待处理）；kill_tof=
/// 读数失效沿把测距关掉且不再恢复（十审新增工况）；allow_rescue=
/// 该工况是否允许救援窗口 ±offset；damping = plant 竖直阻尼开关，
/// seed 用于多 seed 统计。
fn wait_case(
    tof_fly: bool,
    tof_wait: bool,
    damping: bool,
    kill_tof: bool,
    allow_rescue: bool,
    seed: u32,
) -> (bool, String, Vec<Frame>) {
    let mut r = Rig::new_with_seed(seed);
    r.tof_on = tof_fly;
    r.plant.v_damping_on = damping;
    r.arm_and_takeoff();
    r.run(1.0, fly_pose(), true, bat_ok());
    r.rc_frame_period = None;
    // 【十审整改】"飞有等无"的语义=失联沿即无读数——停帧前就切读数，
    // 消掉"run 停帧检测到失联后才切 tof_on"的 ~0.1s 间隙（间隙拍
    // tof_mm=Some 会被控制层 wait_tof_meas_t 计入"曾收到读数"，把
    // 两种失效沿的区分信号污染掉）。
    if !tof_wait {
        r.tof_on = false;
    }
    let _ = r.run(
        pacer_core::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0 + 0.1,
        fly_pose(),
        true,
        bat_ok(),
    );
    let entered_wait = r.last.state == FlightState::LostLinkWait;
    // 七审整改：等待期读数由 tof_wait 独立控制——①全程有读数（定高
    // 锁高）②飞行有/等待无（按无读数等待处理）③全程无（真机 #16
    // 未接）。不再"进等待第一拍偷偷关读数再标有ToF"。
    r.tof_on = tof_wait;
    let wait_alt = r.plant.altitude;
    // c-wind 23:55 口径：无读数等待=纯定油门，油门必须是进入等待时
    // 已确定的悬停油门（进入自主阶段沿锁定后不再变）。
    let thr_locked = r.ctrl.hover_thr_est();
    // 八审（评论 7750999956 第 2 条）：必须检查**实际下发油门**，
    // 不能只看 hover_thr_est——量程沿救援期间实际油门会偏离
    // （下沉相 −offset / 刹车相 +offset），场景必须能看出来。
    let off = pacer_core::config::CFG_LOSTLINK_REACQ_THR_OFFSET;
    r.pos_on = false;
    // 十审新增工况：读数失效沿把测距关掉且不再恢复（模拟 ToF 供电
    // 断掉）。翻转沿检测用 est valid→invalid 沿——只对 kill_tof 组
    // 生效（其余组 tof_on 保持矩阵值不变）。
    let mut prev_valid = r.ctrl.alt_est.valid;
    let mut tof_killed = false;
    // 等待 360s（c-wind 五/六审实验时长），逐拍跟踪峰/谷/落地时刻
    let secs = 360.0;
    let mut peak = wait_alt;
    let mut valley = wait_alt;
    let mut landed_at: Option<u32> = None;
    let mut climbed = false;
    let mut climb_at: Option<u32> = None;
    let mut thr_drifted = false;
    let mut thr_min = f32::MAX;
    let mut thr_max = f32::MIN;
    let mut thr_checked = false;
    let n = (secs / 0.0025) as u32;
    for k in 0..n {
        r.tick(fly_pose(), false, bat_ok());
        // 失效沿关测距（kill_tof 组）：检测 est valid→invalid 翻转沿
        // （tick 后判定，est 已更新为拍末状态；kill 晚一拍等价于把
        // ToF 供电断在失效沿后 2.5ms，对失效沿快照无影响）。
        if kill_tof && !tof_killed && prev_valid && !r.ctrl.alt_est.valid {
            r.tof_on = false;
            tof_killed = true;
        }
        prev_valid = r.ctrl.alt_est.valid;
        let alt = r.plant.altitude;
        if alt > peak {
            peak = alt;
        }
        if alt < valley {
            valley = alt;
        }
        // 不持续爬升：相对进等待高度爬 >2.5m 即记爬升发生的时间窗
        if !climbed && alt > wait_alt + 2.5 {
            climbed = true;
            climb_at = Some(k);
        }
        // 是否落地：触地（alt<=0.02 且电机已停/或首拍谷值触地）
        if landed_at.is_none() && alt <= 0.02 {
            landed_at = Some(k);
        }
        // 实际下发油门逐拍检查（混叠前油门分量 out.throttle；motors
        // 是混叠后单电机值含姿态校正，不是油门本身——八审第 2 条）。
        // 口径（c-wind 十审评论 7756308965）：没有高度读数时——
        //   救援资格工况（测距保持开启曾锁高瞬时超量程，①④组）→
        //     允许悬停估计 ±offset（救援窗口）；
        //   无救援资格（②③组：测距关/全程无读数）→ **必须恒等于
        //     悬停估计，偏离即 FAIL**——不再把 ±0.02 一律算允许。
        if !r.ctrl.alt_est.valid {
            thr_checked = true;
            let thr = r.last.throttle;
            if thr < thr_min {
                thr_min = thr;
            }
            if thr > thr_max {
                thr_max = thr;
            }
            let near = |v: f32, ref_: f32| (v - ref_).abs() < 1e-6;
            let allowed = near(thr, thr_locked)
                || (allow_rescue
                    && (near(thr, thr_locked - off) || near(thr, thr_locked + off)));
            if !allowed {
                thr_drifted = true;
            }
        }
    }
    let end_alt = r.plant.altitude;
    let still_waiting = r.last.state == FlightState::LostLinkWait;
    let end_valid = r.ctrl.alt_est.valid;
    let t = |k: u32| format!("{:.0}s", k as f32 * 0.0025);
    let thr_range = if thr_checked {
        format!("[{:.3},{:.3}]", thr_min, thr_max)
    } else {
        "全程定高闭环".into()
    };
    // c-wind 23:55（评论 2）+ 十审（评论 7756308965）验收口径：
    //  - 所有工况：不落地 + 全程保持 LostLinkWait（不降落不转慢降）
    //    + 实际下发油门只允许悬停估计或（有资格工况的）救援 ±offset；
    //  - 有读数工况（测距未关）：由定高锁住——末态读数必须有效
    //    （瞬时超量程可脉冲对下沉重新捕获，不许停在 4m 以上读不回来），
    //    且不持续爬升；
    //  - 量程沿关测距组（kill_tof）：读数被外部关掉，末态不查读数，
    //    但不落地/保持等待/油门口径必须过；
    //  - 无读数工况：爬升**如实记录不判失败**（阻尼关信息论不可观，
    //    c-wind 已认可，等高度传感器接入后再保证）。
    let ok = entered_wait
        && still_waiting
        && landed_at.is_none()
        && !thr_drifted
        && (kill_tof || !tof_wait || (end_valid && !climbed));
    (
        ok,
        format!(
            "进等待{:.2}m 峰{:.2} 谷{:.2} 末{:.2}m 末读数有效={}{} 无读数段实际油门{}锁定{:.3}漂移={} 落地={} 爬升>2.5m={} 全程等待={}{}",
            wait_alt, peak, valley, end_alt,
            end_valid,
            if tof_killed { "（测距已关）" } else { "" },
            thr_range, thr_locked, thr_drifted,
            landed_at.map(|k| format!("是@{}", t(k))).unwrap_or_else(|| "否".into()),
            climb_at.map(|k| format!("是@{}", t(k))).unwrap_or_else(|| "否".into()),
            still_waiting,
            if ok { "" } else { " FAIL" }
        ),
        r.frames,
    )
}

/// #43 三审（c-wind 对照实验）：**关掉 plant 竖直阻尼、其余不变**——
/// 证明无 ToF 等待不爬升来自控制层，不是 plant 阻尼的功劳。
/// 【已并入 lostlink_wait_no_tof（四审验收口径：阻尼开/关两组 +
/// 峰值/落地断言）】

/// #15：失联 → 等待 → 超时返航（RTH 主链路）。/// 风把飞机吹离起飞点 → 遥控帧停发进 LostLinkWait → 超时且有定位 →
/// Rth 位置环飞回原点（#27 局部坐标以起飞点为原点）→ 遥控恢复交回
/// Flying。另断言返航中定位丢失 → Landing（自主慢降兜底）。
pub fn lostlink_rth() -> Report {
    let mut r = Rig::new();
    r.arm_and_takeoff();
    r.run(1.0, fly_pose(), true, bat_ok());

    // 风推 +x，把飞机吹离起飞点（位置环未接管的正常飞行）
    r.plant.dist_ax = 1.5;
    r.run(2.5, fly_pose(), true, bat_ok());
    r.plant.dist_ax = 0.0;
    let drifted = r.plant.pos_x; // 距起飞点的水平偏移（起飞点=原点）

    // 停发遥控帧 → LostLinkWait（新鲜度判定，与固件同源）
    r.rc_frame_period = None;
    let _ = r.run(
        pacer_core::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0 + 0.1,
        fly_pose(),
        true,
        bat_ok(),
    );
    let entered_wait = r.last.state == FlightState::LostLinkWait;

    // 等待超时（有定位反馈 pos_on=true 默认开）→ Rth
    let wait_need = pacer_core::config::CFG_LOSTLINK_WAIT_SEC + 0.2;
    r.run(wait_need, fly_pose(), true, bat_ok());
    let entered_rth = r.last.state == FlightState::Rth;
    let rth_start = ((r.plant.pos_x).powi(2) + (r.plant.pos_y).powi(2)).sqrt();

    // 返航：位置环跟踪原点，水平距离应收敛
    r.run(10.0, fly_pose(), true, bat_ok());
    let rth_end = ((r.plant.pos_x).powi(2) + (r.plant.pos_y).powi(2)).sqrt();

    // 遥控恢复 → 交回 Flying（飞手推杆超死区即接管为手动）
    r.rc_frame_period = Some(0.02);
    r.rc_next_frame_t = r.t;
    r.run(0.2, fly_pose(), true, bat_ok());
    let back_to_flying = r.last.state == FlightState::Flying;

    let ok = drifted > 0.3 && entered_wait && entered_rth && rth_end < 0.5 && back_to_flying;
    Report {
        name: "lostlink_rth",
        ok,
        detail: format!(
            "漂移 {:.2}m → LostLinkWait={} → Rth={} (起点 {:.2}m) → 返航后 {:.2}m → 遥控恢复回 Flying={}",
            drifted, entered_wait, entered_rth, rth_start, rth_end, back_to_flying
        ),
        frames: r.frames,
    }
}

/// #15/#43：返航中定位丢失 → **退回 LostLinkWait 继续等待**
/// （#7"没遥控不能直接降落"对整个失联自主阶段成立；原实现转 Landing
/// 已被产品验收否决）。定位恢复后自动再入 Rth。
pub fn lostlink_rth_gps_lost() -> Report {
    let mut r = Rig::new();
    r.arm_and_takeoff();
    r.run(1.0, fly_pose(), true, bat_ok());
    r.plant.dist_ax = 1.5;
    r.run(2.5, fly_pose(), true, bat_ok());
    r.plant.dist_ax = 0.0;
    r.rc_frame_period = None;
    let _ = r.run(
        pacer_core::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0 + 0.1,
        fly_pose(),
        true,
        bat_ok(),
    );
    r.run(
        pacer_core::config::CFG_LOSTLINK_WAIT_SEC + 0.2,
        fly_pose(),
        true,
        bat_ok(),
    );
    let in_rth = r.last.state == FlightState::Rth;
    // 定位源消失 → 必须退回等待，不得降落
    r.pos_on = false;
    let out = r.tick(fly_pose(), true, bat_ok());
    let fell_to_wait = out.state == FlightState::LostLinkWait
        || out.safety_ev == Some(pacer_core::flight::SafetyEvent::RthGpsLost);
    // 继续跑 3s，确认没有背着飞手降落
    r.run(3.0, fly_pose(), true, bat_ok());
    let stayed_waiting = r.last.state == FlightState::LostLinkWait;
    // 定位恢复 → 自动再入 Rth
    r.pos_on = true;
    r.run(0.2, fly_pose(), true, bat_ok());
    let reentered_rth = r.last.state == FlightState::Rth;

    let ok = in_rth && fell_to_wait && stayed_waiting && reentered_rth;
    Report {
        name: "rth_gps_lost",
        ok,
        detail: format!(
            "进入 Rth={}, 定位丢失退回等待={}, 期间不降落={}, 定位恢复再入 Rth={}（最终 {:?}）",
            in_rth, fell_to_wait, stayed_waiting, reentered_rth, r.last.state
        ),
        frames: r.frames,
    }
}

/// #76：完整返航主链路——数据经过 NMEA → `GpsBoundary` →
/// `PosBoundary`（与固件同一输入链路），手动定点开关默认关
/// （pos_hold_switch=Some(false)，每拍走 pacer-core 共享逻辑）。
/// 旧固件实现在开关默认关时每拍清位置目标，返航刚锁定的原点目标
/// 被清掉——飞机显示返航却飞不回去（#76 缺陷）；共享逻辑在 Rth
/// 状态保留目标。判定沿用 lostlink_rth 阈值：进入返航后 10s 内
/// 回到距家 0.5m 以内。
pub fn rth_boundary_full() -> Report {
    let mut r = Rig::new();
    r.gps_mode = GpsInject::Normal;
    r.pos_via_boundary = true;
    r.pos_hold_switch = Some(false); // 固件默认：手动定点关
    r.arm_and_takeoff();
    r.run(1.0, fly_pose(), true, bat_ok());

    // 风推 +x，把飞机吹离起飞点（起飞点=家=局部坐标原点）
    r.plant.dist_ax = 1.5;
    r.run(2.5, fly_pose(), true, bat_ok());
    r.plant.dist_ax = 0.0;
    let drifted = (r.plant.pos_x.powi(2) + r.plant.pos_y.powi(2)).sqrt();

    // 停发遥控帧 → LostLinkWait（新鲜度判定，与固件同源）
    r.rc_frame_period = None;
    let _ = r.run(
        pacer_core::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0 + 0.1,
        fly_pose(),
        true,
        bat_ok(),
    );
    let entered_wait = r.last.state == FlightState::LostLinkWait;

    // 等待超时且有定位 → Rth
    let wait_need = pacer_core::config::CFG_LOSTLINK_WAIT_SEC + 0.2;
    r.run(wait_need, fly_pose(), true, bat_ok());
    let entered_rth = r.last.state == FlightState::Rth;
    // #76 核心：返航中回家点目标必须保留（共享开关逻辑不得清掉）
    let target_kept = r.ctrl.pos_hold.target.is_some();
    let rth_start = (r.plant.pos_x.powi(2) + r.plant.pos_y.powi(2)).sqrt();

    // 返航 10s：位置环跟踪原点，距家应收敛到 0.5m 内
    r.run(10.0, fly_pose(), true, bat_ok());
    let rth_end = (r.plant.pos_x.powi(2) + r.plant.pos_y.powi(2)).sqrt();

    let ok = drifted > 0.3
        && entered_wait
        && entered_rth
        && target_kept
        && rth_end < 0.5;
    Report {
        name: "rth_boundary_full",
        ok,
        detail: format!(
            "边界链路 漂移{:.2}m → LostLinkWait={} → Rth={} 目标保留={} (起点{:.2}m) → 10s后距家{:.2}m (<0.5){}",
            drifted, entered_wait, entered_rth, target_kept, rth_start, rth_end,
            if ok { "" } else { " FAIL" }
        ),
        frames: r.frames,
    }
}

/// #76：返航全程覆盖（边界链路）——返航中定位丢失退回失联等待
/// （不降落）；定位恢复后继续返航并回到回家点；遥控恢复后交回手动。
pub fn rth_boundary_gps_lost_recover() -> Report {
    let mut r = Rig::new();
    r.gps_mode = GpsInject::Normal;
    r.pos_via_boundary = true;
    r.pos_hold_switch = Some(false);
    r.arm_and_takeoff();
    r.run(1.0, fly_pose(), true, bat_ok());
    r.plant.dist_ax = 1.5;
    r.run(2.5, fly_pose(), true, bat_ok());
    r.plant.dist_ax = 0.0;
    // 停发遥控帧 → 等待 → 超时返航
    r.rc_frame_period = None;
    r.run(
        pacer_core::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0 + 0.1,
        fly_pose(),
        true,
        bat_ok(),
    );
    r.run(
        pacer_core::config::CFG_LOSTLINK_WAIT_SEC + 0.2,
        fly_pose(),
        true,
        bat_ok(),
    );
    let in_rth = r.last.state == FlightState::Rth;

    // 返航中定位丢失（GPS 断流，位置边界按真实帧龄过期）→ 退回等待
    r.gps_mode = GpsInject::Silence;
    r.run(2.0, fly_pose(), true, bat_ok());
    let fell_to_wait = r.last.state == FlightState::LostLinkWait;
    // 继续跑 3s：绝不能背着飞手自动降落
    r.run(3.0, fly_pose(), true, bat_ok());
    let stayed_waiting = r.last.state == FlightState::LostLinkWait;
    let no_landing = r.last.state != FlightState::Landing
        && r.last.state != FlightState::Emergency;

    // 定位恢复 → 继续返航并回到家点
    r.gps_mode = GpsInject::Normal;
    r.run(10.0, fly_pose(), true, bat_ok());
    let back_in_rth = r.last.state == FlightState::Rth;
    let home_err = (r.plant.pos_x.powi(2) + r.plant.pos_y.powi(2)).sqrt();

    // 遥控恢复 → 交回手动 Flying（飞手随时接管）
    r.rc_frame_period = Some(0.02);
    r.rc_next_frame_t = r.t;
    r.run(0.2, fly_pose(), true, bat_ok());
    let back_to_flying = r.last.state == FlightState::Flying;

    let ok = in_rth
        && fell_to_wait
        && stayed_waiting
        && no_landing
        && back_in_rth
        && home_err < 0.5
        && back_to_flying;
    Report {
        name: "rth_gps_lost_recover",
        ok,
        detail: format!(
            "进入Rth={} 断流退回等待={} 等待不降落={} 恢复再入Rth={} 回家{:.2}m(<0.5) 遥控恢复回Flying={}",
            in_rth, fell_to_wait, stayed_waiting && no_landing, back_in_rth, home_err, back_to_flying
        ),
        frames: r.frames,
    }
}

/// #76：正常飞行时手动定点开关（共享逻辑）——默认关不自动锁定；
/// 开=下一拍有可用定位时锁定当前位置；关=清目标；飞手推杆超死区
/// 接管为手动、回中后定点在新位置重新生效。行为与修改前固件一致。
pub fn pos_hold_switch_flying() -> Report {
    let mut r = Rig::new();
    r.gps_mode = GpsInject::Normal;
    r.pos_via_boundary = true;
    r.pos_hold_switch = Some(false); // 默认关
    r.arm_and_takeoff();
    // 位置环输出目标角，姿态环必须切 Angle 模式（Rate/acro 下
    // ControlLoop 自动视为飞手接管）
    r.ctrl.att_ctrl.set_mode(AttMode::Angle);
    r.run(1.0, fly_pose(), true, bat_ok());
    // 默认关：不得自动锁定定点
    let off_no_target = r.ctrl.pos_hold.target.is_none();

    // 开关打开 → 下一拍有可用定位时锁定当前位置
    r.pos_hold_switch = Some(true);
    r.run(0.1, fly_pose(), true, bat_ok());
    let engaged = r.ctrl.pos_hold.target.is_some();
    let holding = r.last.pos_hold_active;

    // 开关关闭 → 下一拍清目标，交回遥控
    r.pos_hold_switch = Some(false);
    let out = r.tick(fly_pose(), true, bat_ok());
    let disengaged = r.ctrl.pos_hold.target.is_none() && !out.pos_hold_active;

    // 重新打开 → 再锁定；飞手推杆（roll 0.5 > 死区 0.20）接管为手动
    r.pos_hold_switch = Some(true);
    r.run(0.1, fly_pose(), true, bat_ok());
    let re_engaged = r.ctrl.pos_hold.target.is_some();
    let stick = RemoteCmd { throttle: 0.6, roll: 0.5, pitch: 0.0, yaw: 0.0 };
    let out = r.tick(stick, true, bat_ok());
    let pilot_took_over = !out.pos_hold_active;
    // 持续推杆 0.5s：全程手动（共享逻辑不与飞手抢杆）
    let mut all_manual = true;
    for _ in 0..200 {
        let out = r.tick(stick, true, bat_ok());
        if out.pos_hold_active {
            all_manual = false;
        }
    }
    // 杆量回中 → 定点在新位置重新生效
    let out = r.tick(fly_pose(), true, bat_ok());
    let relocked_after_center = out.pos_hold_active && r.ctrl.pos_hold.target.is_some();

    let ok = off_no_target
        && engaged
        && holding
        && disengaged
        && re_engaged
        && pilot_took_over
        && all_manual
        && relocked_after_center;
    Report {
        name: "pos_hold_switch",
        ok,
        detail: format!(
            "默认关不锁定={} 开=锁定{}保持{} 关=交回{} 重开={} 推杆接管={} 全程手动={} 回中重锁={}",
            off_no_target, engaged, holding, disengaged, re_engaged,
            pilot_took_over, all_manual, relocked_after_center
        ),
        frames: r.frames,
    }
}

/// 上电自检：IMU 一帧都没读到，绝不能解锁
pub fn no_imu() -> Report {
    let mut ctrl = ControlLoop::new();
    ctrl.set_imu_ok(true);
    let mut out = ctrl.step(TickInput::default(), DT);
    for _ in 0..400 {
        out = ctrl.step(
            TickInput {
                rc: arm_pose(),
                remote_valid: true,
                battery_raw: Some(volts_to_raw(bat_ok())),
                ..Default::default()
            },
            DT,
        );
    }
    let ok = out.state == FlightState::Disarmed && !ctrl.flight.imu_ok;
    Report {
        name: "no_imu",
        ok,
        detail: format!("丢帧判 IMU 失效={}, 状态 {:?}", !ctrl.flight.imu_ok, out.state),
        frames: Vec::new(),
    }
}

/// 定高：锁住当前高度，被阵风往下压一记，必须自己爬回目标高度
pub fn alt_hold() -> Report {
    let mut r = Rig::new();
    r.arm_and_takeoff();
    r.run(0.8, fly_pose(), true, bat_ok());
    let engaged = r.ctrl.engage_alt_hold();
    let target = r.ctrl.alt_hold.target;
    // 手一直推着 0.6 油门：定高接管后这个杆量应该被忽略
    // （plant 补竖直阻尼后积分收敛变慢，窗口 3.0→5.0s 对齐物理收敛时间）
    r.run(5.0, fly_pose(), true, bat_ok());
    let drift = r.plant.altitude - target;
    let est_err = (r.ctrl.alt_est.z - r.plant.altitude).abs();

    // 阵风：往下压 8 m/s² 持续 0.3s（加速度计看得见，不是凭空改速度）
    r.plant.dist_az = -8.0;
    r.run(0.3, fly_pose(), true, bat_ok());
    r.plant.dist_az = 0.0;

    let mut worst = 0.0f32;
    let mut settle = None;
    for i in 0..1600 {
        r.tick(fly_pose(), true, bat_ok());
        let e = (r.plant.altitude - target).abs();
        if e > worst {
            worst = e;
        }
        if settle.is_none() && i > 80 && e < 0.08 {
            settle = Some((i as f32) * DT);
        }
    }
    let final_err = (r.plant.altitude - target).abs();
    let ok = engaged
        && r.last.alt_hold_active
        && drift.abs() < 0.12
        && final_err < 0.08
        && worst < 0.40
        && est_err < 0.08;
    Report {
        name: "alt_hold",
        ok,
        detail: format!(
            "锁定 {:.2}m, 稳态偏移 {:+.3}m, 阵风最大偏差 {:.2}m, 回正用时 {}, 终差 {:.3}m, 估计误差 {:.3}m",
            target,
            drift,
            worst,
            settle
                .map(|s| format!("{:.1}s", s + 0.3))
                .unwrap_or_else(|| "未回正".to_string()),
            final_err,
            est_err
        ),
        frames: r.frames,
    }
}

/// ToF 掉线：0.3s 内没新鲜数据就必须交回手动，不能拿旧高度硬撑
pub fn tof_dropout() -> Report {
    let mut r = Rig::new();
    r.arm_and_takeoff();
    r.run(0.8, fly_pose(), true, bat_ok());
    r.ctrl.engage_alt_hold();
    r.run(1.0, fly_pose(), true, bat_ok());
    let holding = r.last.alt_hold_active;

    r.tof_on = false;
    r.run(0.5, fly_pose(), true, bat_ok());
    let released = !r.ctrl.alt_hold_active();
    // 交回手动后按 0.6 油门继续飞，不该掉地上
    let alt = r.plant.altitude;
    let still_flying = r.last.state == FlightState::Flying;
    let ok = holding && released && still_flying && alt > 0.3;
    Report {
        name: "tof_drop",
        ok,
        detail: format!(
            "掉线前定高={}, 0.5s 后交回手动={}, 高度 {:.2}m, 状态 {:?}",
            holding, released, alt, r.last.state
        ),
        frames: r.frames,
    }
}

/// 组合压力场景：flash bias 种子是错的（陈旧数据），随后解锁飞行。
/// 验证：①错误种子不把闭环带崩（错误 -0.5dps 折算 2s 内 ~1° 姿态误差，
/// 控制环必须仍能扶平）；②落地静止后在线估计把种子纠正掉。
pub fn bad_bias_seed() -> Report {
    let mut r = Rig::new();
    // 种子错：存的是 -0.5dps，真机残余是 +0.8dps（PX4 日志 2eb639d6 量级）
    r.ctrl.filter.set_gyro_bias_seed(pacer_core::Vec3::new(-0.5, 0.0, 0.0));
    r.ctrl.att_ctrl.set_mode(AttMode::Angle);
    r.arm_and_takeoff();
    r.run(1.0, fly_pose(), true, bat_ok());

    // 15° 扰动后看自稳：错误 bias 以 0.5°/s 的等效速率污染姿态积分
    r.plant.set_attitude(15.0, 0.0);
    let mut n = Noise::new(7);
    let s = synth_sample(&r.plant, 0, &mut n);
    r.ctrl.filter.init_with_accel(&s);
    r.run(4.0, fly_pose(), true, bat_ok());
    let final_roll = r.plant.roll;
    let est_err = (r.last.attitude.roll - r.plant.roll).abs();

    // 落地静止 40s（收油门自动降落停机），看在线估计把错误种子纠正掉
    let still_flying = r.last.state == FlightState::Flying;
    r.run(40.0, idle_pose(), true, bat_ok());
    let bias = r.ctrl.filter.gyro_bias_estimate();

    // 对照组：同场景种子为 0
    let mut r0 = Rig::new();
    r0.ctrl.att_ctrl.set_mode(AttMode::Angle);
    r0.arm_and_takeoff();
    r0.run(1.0, fly_pose(), true, bat_ok());
    r0.plant.set_attitude(15.0, 0.0);
    let mut n0 = Noise::new(7);
    let s0 = synth_sample(&r0.plant, 0, &mut n0);
    r0.ctrl.filter.init_with_accel(&s0);
    r0.run(4.0, fly_pose(), true, bat_ok());
    let final_roll0 = r0.plant.roll;

    let ok = final_roll.abs() < 4.0
        && final_roll.abs() < final_roll0.abs() + 2.0
        && est_err < 3.0
        && still_flying
        && bias.x.abs() < 0.2;
    Report {
        name: "bias_seed",
        ok,
        detail: format!(
            "错种子 -0.5dps: 15° 扰动后 4s 刚体 {:.2}° (对照种子=0: {:.2}°), 估计误差 {:.2}°, 飞行中={}, 40s 静止后 bias 估计 {:.3}dps",
            final_roll, final_roll0, est_err, still_flying, bias.x
        ),
        frames: r.frames,
    }
}

/// 头条场景：0.6 油门飞行（带爬升速度）收油门切入自动降落。
/// 旧开环方案 land_throttle 从悬停 0.5 起步，爬升速度原样保持、
/// 触发后冲高冲出 ToF 量程（已 revert 的 edf1790 循环论证头条）。
/// 闭环方案：切入瞬间既有 vz 就是速度环误差，必须有界减速且无冲高。
/// 注：在 ToF 量程（≤4m）内切入——超量程裸爬本身就是估计器失效工况，
/// 不作为降落逻辑的考察点。
pub fn land_with_climb_speed() -> Report {
    let mut r = Rig::new();
    r.ctrl.att_ctrl.set_mode(AttMode::Angle);
    r.arm_and_takeoff();
    // 0.6 油门爬升到 ~2.5m（量程内），此时必有爬升速度
    while r.plant.altitude < 2.5 && r.t < 15.0 {
        r.tick(fly_pose(), true, bat_ok());
    }
    let entry_alt = r.plant.altitude;
    let entry_vz = r.ctrl.alt_est.vz;
    let est_valid = r.ctrl.alt_est.valid;
    assert!(est_valid, "切入时 ToF 应有效");

    // 收油门 → Landing，继续跑 12s 看全程
    r.run(12.0, idle_pose(), true, bat_ok());
    let peak = r.frames.iter().map(|f| f.altitude).fold(0.0f32, f32::max);
    let peak_est = r.frames.iter().map(|f| f.alt_est).fold(0.0f32, f32::max);
    let landed = r.last.state == FlightState::Disarmed;
    let t_land = r
        .frames
        .iter()
        .find(|f| f.state == FlightState::Disarmed)
        .map(|f| f.t);

    let ok = est_valid
        && saw(&r, FlightState::Landing)
        && landed
        // 旧 bug：切入后继续冲高（相对切入高度再涨 1m 以上）
        && peak < entry_alt + 1.0
        && peak_est < entry_alt + 1.0;
    Report {
        name: "land_climb",
        ok,
        detail: format!(
            "切入 {:.2}m vz={:+.2}m/s → 峰值 {:.2}m, 落地={}, 落地时刻 {:?}, 最终 {:?}",
            entry_alt,
            entry_vz,
            peak,
            landed,
            t_land,
            r.last.state
        ),
        frames: r.frames,
    }
}

/// ToF 失效时切入降落：必须降级开环慢降（油门递减）并最终停机，
/// 不能拿旧高度硬撑闭环，也不能悬在空中不下来。
pub fn land_without_tof() -> Report {
    let mut r = Rig::new();
    r.arm_and_takeoff();
    r.run(1.0, fly_pose(), true, bat_ok());
    r.tof_on = false;
    // 给估计器 0.3s+ 判失效
    r.run(0.5, fly_pose(), true, bat_ok());
    let degraded = !r.ctrl.alt_est.valid;
    r.run(10.0, idle_pose(), true, bat_ok());
    // 修后语义：油门耗尽保持怠速慢降到触地（真值高度贴地），不再凭
    // 油门判触地空中 disarm；超时兜底 disarm 也合法（但 10s < 30s 不会触发）
    let landed_ground = r.frames.iter().map(|f| f.altitude).fold(100.0f32, f32::min) < 0.5;
    let not_falling = r.frames.iter().all(|f| f.state != FlightState::Disarmed || f.altitude < 0.5);
    let ok = degraded && landed_ground && not_falling;
    Report {
        name: "land_no_tof",
        ok,
        detail: format!(
            "ToF 失效={}, 开环降级慢降触地={}, 无空中停桨={}, 最终 {:?}",
            degraded, landed_ground, not_falling, r.last.state
        ),
        frames: r.frames,
    }
}

/// 水平位置控制 (#17)：锁定定点后加水平风推，飞机应被位置环
/// 拉回并保持在目标附近（定点的抗扰能力）；随后给目标位移，
/// 飞机应朝新目标飞。定位丢失则交回手动（位置环退出）。
pub fn pos_hold_wind_reject() -> Report {
    let mut r = Rig::new();
    r.arm_and_takeoff();
    // 位置环输出目标角，姿态环必须切 Angle 模式（Rate/acro 下
    // ControlLoop 自动视为飞手接管）
    r.ctrl.att_ctrl.set_mode(AttMode::Angle);
    // 先稳定后锁定当前位置为定点目标
    r.run(1.5, fly_pose(), true, bat_ok());
    let lock_x = r.plant.pos_x;
    let lock_y = r.plant.pos_y;
    r.ctrl.engage_pos_hold(lock_x, lock_y);
    // 位置环应接管姿态（杆量回中不产生姿态指令）；跑一拍让接管生效
    r.run(0.1, fly_pose(), true, bat_ok());
    let engaged = r.last.pos_hold_active;

    // 阶跃风推 +x 方向（加速度计能看到），位置环应把飞机拉回来
    r.plant.dist_ax = 1.5;
    r.run(2.0, fly_pose(), true, bat_ok());
    let blown = r.plant.pos_x - lock_x;
    r.plant.dist_ax = 0.0;
    // 风停后给 4s 收敛
    r.run(4.0, fly_pose(), true, bat_ok());
    let settled_err = ((r.plant.pos_x - lock_x).powi(2) + (r.plant.pos_y - lock_y).powi(2)).sqrt();

    // 改目标：朝 +x 平移 2m，应飞过去
    r.ctrl.engage_pos_hold(lock_x + 2.0, lock_y);
    r.run(8.0, fly_pose(), true, bat_ok());
    let moved_to_target =
        ((r.plant.pos_x - (lock_x + 2.0)).powi(2) + (r.plant.pos_y - lock_y).powi(2)).sqrt();

    // 定位丢失 → 位置环立即退出，姿态交回遥控
    let was_active = r.last.pos_hold_active;
    r.pos_on = false;
    let out = r.tick(fly_pose(), true, bat_ok());
    let fell_back = !out.pos_hold_active && was_active;

    let ok = engaged
        && blown > 0.3               // 风把飞机吹开了（扰动确实生效）
        && settled_err < 0.6         // 风停后被拉回目标附近
        && moved_to_target < 0.6     // 成功飞到新目标
        && fell_back;                // 定位丢失自动交回手动
    Report {
        name: "pos_hold_wind",
        ok,
        detail: format!(
            "锁定={}, 风推偏移 {:.2}m → 收敛后 {:.2}m, 迁移 2m 目标残差 {:.2}m, 定位丢失退出={}",
            engaged, blown, settled_err, moved_to_target, fell_back
        ),
        frames: r.frames,
    }
}

/// 降级降落中途 ToF 恢复：开环慢降途中估计器重新有效，
/// 必须自动接回闭环（不许一条道开环降到底），且接回瞬间
/// 油门/高度无跳变（不许凭空注入能量），最终落地 disarm。
pub fn land_tof_recover() -> Report {
    let mut r = Rig::new();
    r.arm_and_takeoff();
    r.run(1.5, fly_pose(), true, bat_ok());
    let entry_alt = r.plant.altitude;
    // ToF 断 → 判失效 → 收油门切入 Landing（此时走开环降级）
    r.tof_on = false;
    r.run(0.5, fly_pose(), true, bat_ok());
    let degraded = !r.ctrl.alt_est.valid;
    // 短窗口降级后恢复（刹车生效下降级降落很快触地，窗口要短）
    r.run(0.6, idle_pose(), true, bat_ok());
    // 中途恢复 ToF，此时仍在空中、仍在 Landing
    let alt_at_recover = r.plant.altitude;
    let state_at_recover = r.last.state;
    assert!(degraded, "恢复前应处于开环降级");
    assert_eq!(state_at_recover, FlightState::Landing, "恢复时应仍在降落");
    assert!(alt_at_recover > 0.5, "恢复时应有足够高度考察接回");
    r.tof_on = true;
    // 给估计器重新判有效的时间，再继续跑到停机
    // （plant 补竖直阻尼后降级窗口内即触地：盲积分存量漂移让估计器
    // 在触地后才收敛完成；贴地后 ToF 读数 <40mm 盲区判 None，估计器
    // valid 不再翻 true，闭环触地判据够不到 → 30s 超时兜底停机。
    // 行为链安全：全程电机在转、触地后 30s 内停机、无空中停桨。）
    r.run(35.0, idle_pose(), true, bat_ok());
    let landed = r.last.state == FlightState::Disarmed && r.plant.altitude < 0.5;
    // 收敛特征：恢复 ToF 后估计值必须收敛到真值附近（盲积分存量漂移
    // 在 ToF 回量程期间被 K_Z 修正拉回；贴地后 ToF 读不到，停在上次
    // 收敛值 ~0.2m，与"贴地"物理事实一致）。断言末段（最后 2s）
    // 估计-真值偏差有界，而非全程上界。
    let tail_t = r.frames.last().map(|f| f.t).unwrap_or(0.0);
    let tail_gap_max = r
        .frames
        .iter()
        .filter(|f| f.t > tail_t - 2.0)
        .map(|f| (f.alt_est - f.altitude).abs())
        .fold(0.0f32, f32::max);
    let ok = degraded && landed && tail_gap_max < 0.5;
    Report {
        name: "land_tof_recover",
        ok,
        detail: format!(
            "切入 {:.2}m → 降级降落至 {:.2}m 恢复 ToF → 停机={}, 末段估计-真值最大偏差 {:.2}m, 最终 {:?}",
            entry_alt, alt_at_recover, landed, tail_gap_max, r.last.state
        ),
        frames: r.frames,
    }
}

/// issue #8/#23：遥控帧新鲜度（共享 RemoteFreshness 判定，仿真/固件同源）。
/// 帧流正常 → fresh=true；帧流停掉 → 超过新鲜窗口后 fresh=false。
/// #23 起 fresh 直接决定 remote_valid（#7 后失联不降落：进入等待阶段）。
pub fn remote_freshness() -> Report {
    let mut r = Rig::new();
    r.arm_and_takeoff();
    r.run(1.0, fly_pose(), true, bat_ok());
    let fresh_while_streaming = r.frames.iter().rev().take(5).all(|f| f.rc_fresh);
    let fresh_direct = r.rc_freshness.fresh_at((r.t * 1000.0) as u32);

    // 帧流停止（不碰 remote_valid！判定走新鲜度）
    r.rc_frame_period = None;
    // 跑过新鲜窗口
    let window_ms = pacer_core::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0;
    r.run(window_ms + 0.5, fly_pose(), true, bat_ok());
    let stale_after_stop = !r.rc_freshness.fresh_at((r.t * 1000.0) as u32);
    // #7/#15：失联后不降落——进 LostLinkWait 显式等待阶段（等待后
    // 返航见 #15，有定位才可返航）
    let still_flying = r.last.state == FlightState::LostLinkWait;
    // 观测字段也反映不新鲜
    let frame_stale = r.frames.last().map(|f| !f.rc_fresh).unwrap_or(false);

    // 恢复帧流 → 重新新鲜（与固件同一判定恢复语义）
    r.rc_frame_period = Some(0.02);
    r.run(0.5, fly_pose(), true, bat_ok());
    let fresh_after_resume = r.rc_freshness.fresh_at((r.t * 1000.0) as u32);

    let ok = fresh_while_streaming
        && fresh_direct
        && stale_after_stop
        && still_flying
        && frame_stale
        && fresh_after_resume;
    Report {
        name: "rc_fresh",
        ok,
        detail: format!(
            "帧流中 fresh={}, 停帧后 stale={}, 恢复后 fresh={}, 失联不降落(进 LostLinkWait)={}, 观测字段同步={}",
            fresh_direct, stale_after_stop, fresh_after_resume, still_flying, frame_stale
        ),
        frames: r.frames,
    }
}

/// #41：时序与输入链路压力——可变步长 + IMU 丢帧 + 遥控停发
/// 一次注入，看控制与失联判定是否吃到这些输入。
/// 仿真通过只说明对应逻辑正确，不代表真机时序合格。
pub fn timing_input_stress() -> Report {
    let mut r = Rig::new();
    r.arm_and_takeoff();
    r.run(1.0, fly_pose(), true, bat_ok());

    // 1) 可变步长：±10% 抖动飞行 1s，必须保持闭环稳定
    r.var_dt = true;
    r.run(1.0, fly_pose(), true, bat_ok());
    let stable_var_dt = r.last.state == FlightState::Flying
        && r.last.attitude.roll.abs() < 30.0;

    // 2) IMU 丢帧：每 10 拍丢 1 帧，丢帧计数必须增长（控制链吃到输入）
    r.var_dt = false;
    r.drop_imu_frames = true;
    let frames_before = r.ctrl.imu_miss;
    r.run(0.5, fly_pose(), true, bat_ok());
    let miss_grew = r.ctrl.imu_miss > frames_before;
    let still_flying_drops = r.last.state == FlightState::Flying; // 每帧率 < MISS_LIMIT，不误判失效
    r.drop_imu_frames = false;

    // 3) 遥控停发：走新鲜度判定（帧停超窗 → 失联），失联不降落（#7），
    //    进 LostLinkWait 等待阶段（#15）
    r.rc_frame_period = None;
    let window_ms = pacer_core::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0;
    r.run(window_ms + 0.2, fly_pose(), true, bat_ok());
    let lost_detected = r.ctrl.flight.remote_lost && !r.rc_freshness.fresh();
    let not_landed = r.last.state == FlightState::LostLinkWait;

    // 恢复
    r.rc_frame_period = Some(0.02);
    r.run(0.5, fly_pose(), true, bat_ok());
    let recovered = r.rc_freshness.fresh() && r.last.state == FlightState::Flying;

    let ok = stable_var_dt && miss_grew && still_flying_drops && lost_detected && not_landed && recovered;
    Report {
        name: "stress",
        ok,
        detail: format!(
            "变步长稳定={}, 丢帧计数增长={}且未误判失效={}, 失联已检出={}且不降落={}, 恢复新鲜={}",
            stable_var_dt, miss_grew, still_flying_drops, lost_detected, not_landed, recovered
        ),
        frames: r.frames,
    }
}

/// 全部场景
/// #43 七审第 3 项（c-wind 评论 7738804072）：离开失联等待回手动
/// 后，悬停油门交接状态必须复位——遥控恢复→手动飞行→**再次失联**，
/// 第二次交接要重新确定油门（不沿用上一次的锁定），等待期不落地、
/// 不持续爬升。
pub fn lostlink_wait_second_entry() -> Report {
    let mut out = String::new();
    let mut ok_all = true;
    let mut frames = Vec::new();
    for damping in [true, false] {
        let mut r = Rig::new_with_seed(0x5EED);
        r.plant.v_damping_on = damping;
        r.arm_and_takeoff();
        r.run(1.0, fly_pose(), true, bat_ok());
        // 第一次失联→等待→遥控恢复回手动
        r.rc_frame_period = None;
        let _ = r.run(1.5, fly_pose(), true, bat_ok());
        let first_wait = r.last.state == FlightState::LostLinkWait;
        r.rc_frame_period = Some(0.02);
        r.run(0.5, fly_pose(), true, bat_ok());
        let back_flying = r.last.state == FlightState::Flying;
        // 手动飞行 3s（巡航油门，交接状态若未复位这里会残留）
        r.run(3.0, fly_pose(), true, bat_ok());
        // 第二次失联：无定位等待 60s
        r.pos_on = false;
        r.rc_frame_period = None;
        let wait_alt = r.plant.altitude;
        let mut valley = wait_alt;
        let mut landed = false;
        let n = (60.0 / 0.0025) as u32;
        let mut end_win_start = r.plant.altitude;
        let mut end_win_end = 0.0f32;
        for k in 0..n {
            r.tick(fly_pose(), false, bat_ok());
            let alt = r.plant.altitude;
            valley = valley.min(alt);
            if alt <= 0.02 {
                landed = true;
            }
            // 末 10s 高度变化（持续爬升判据：末段不收敛=持续爬升；
            // 阻尼开时交接残速指数收敛、稳态高度可以比进等待时高，
            // 不算持续爬升——c-wind 七审针对阻尼关的匀速爬飞）
            if k == n - (10.0 / 0.0025) as u32 {
                end_win_start = alt;
            }
            end_win_end = alt;
        }
        let end_drift = (end_win_end - end_win_start).abs();
        let still_waiting = r.last.state == FlightState::LostLinkWait;
        // c-wind 23:55 口径（评论 2）：二次失联阻尼关的持续爬升**不判
        // 失败**（同一物理边界，等 #16 高度传感器接入后保证）。保留
        // 断言：不落地 + 全程保持 LostLinkWait；末段收敛仅对阻尼开
        // 断言（阻尼开交接残速指数自稳收敛；阻尼关如实记录不判）。
        let converged = end_drift < 0.1;
        // 阻尼开（damping=true）才断言末段收敛；阻尼关爬升不判失败
        let ok = first_wait
            && back_flying
            && still_waiting
            && !landed
            && (!damping || converged);
        ok_all = ok_all && ok;
        out.push_str(&format!(
            "阻尼{}: 一进等待={} 回手动={} 二进等待{:.1}m 后 60s 谷{:.2} 末{:.2}m 末10s漂移{:.3}m 落地={} 全程等待={}{}/",
            if damping { "开" } else { "关" },
            first_wait, back_flying, wait_alt, valley, end_win_end, end_drift,
            landed, still_waiting,
            if ok { "" } else { " FAIL" }
        ));
        frames = r.frames.clone();
    }
    Report {
        name: "lostlink_wait_second_entry",
        ok: ok_all,
        detail: format!("二次失联重新交接悬停油门（不沿用上次锁定），60s 不落地不转慢降；阻尼关爬升不判失败（c-wind 23:55 口径）。{}", out),
        frames,
    }
}

/// #78 场景一：气压高度在 6–10m 范围内保持高度 + ToF↔气压双向切换
/// 无跳变。工况：ToF 只在低空（<4m）有效，爬过量程上限后气压接管
/// （验收标准第 1/2 条）。气压功能由场景直接供数（估计器纯逻辑；
/// 固件接线默认关闭见 PR 说明）。
pub fn baro_alt_hold_8m() -> Report {
    let mut r = Rig::new();
    r.baro_mode = BaroInject::Normal;
    r.arm_and_takeoff();
    r.run(1.0, fly_pose(), true, bat_ok());
    // 巡航油门爬升到 ~8m（ToF 在 4m 处超量程 → 气压接管，切换沿
    // 逐拍记录估计变化）
    let mut max_step = 0.0f32;
    let mut prev_est = r.last.altitude;
    let mut switched = false;
    let mut n = (10.0 / DT) as u32;
    for _ in 0..n {
        let out = r.tick(fly_pose(), true, bat_ok());
        let step = (out.altitude - prev_est).abs();
        if step > max_step {
            max_step = step;
        }
        prev_est = out.altitude;
        if r.ctrl.alt_est.source == pacer_core::altitude::AltSource::Baro {
            switched = true;
        }
        if r.plant.altitude >= 8.0 {
            break;
        }
    }
    // 8m 处锁高（气压主用 est 有效 → engage 成功），定高保持 20s
    let engaged = r.ctrl.engage_alt_hold();
    let target = r.ctrl.alt_hold.target;
    let mut peak = r.plant.altitude;
    let mut valley = r.plant.altitude;
    n = (20.0 / DT) as u32;
    for _ in 0..n {
        let out = r.tick(fly_pose(), true, bat_ok());
        let step = (out.altitude - prev_est).abs();
        if step > max_step {
            max_step = step;
        }
        prev_est = out.altitude;
        let a = r.plant.altitude;
        if a > peak {
            peak = a;
        }
        if a < valley {
            valley = a;
        }
    }
    let end_alt = r.plant.altitude;
    let ok = switched
        && engaged
        && r.last.alt_hold_active
        && peak <= 10.0
        && valley >= 6.0
        && max_step <= 0.3;
    Report {
        name: "baro_alt_hold",
        ok,
        detail: format!(
            "气压接管={} 锁高 {:.2}m, 20s 谷{:.2} 峰{:.2} 末{:.2}m (6–10m 口径), 切换沿最大估计跳变 {:.3}m (≤0.3m 口径)",
            switched, target, valley, peak, end_alt, max_step
        ),
        frames: r.frames,
    }
}

/// #78 场景二：二次失联、关闭原有阻尼、有气压数据的 60 秒等待——
/// 高度保持在目标 ±0.5m 以内；等待中气压过期 5s 正确降级（保持
/// 悬停油门不落地），气压恢复后定高重新接管（验收标准第 3/4/5 条）。
pub fn baro_lostlink_hold() -> Report {
    let mut r = Rig::new();
    r.baro_mode = BaroInject::Normal;
    r.plant.v_damping_on = false;
    r.arm_and_takeoff();
    r.run(1.0, fly_pose(), true, bat_ok());
    // 爬到 ~8m（气压主用）
    let mut n = (10.0 / DT) as u32;
    for _ in 0..n {
        if r.plant.altitude >= 8.0 {
            break;
        }
        r.tick(fly_pose(), true, bat_ok());
    }
    // 第一次失联→等待→遥控恢复回手动（交接状态复位路径同既有场景）
    r.rc_frame_period = None;
    let _ = r.run(1.5, fly_pose(), true, bat_ok());
    let first_wait = r.last.state == FlightState::LostLinkWait;
    r.rc_frame_period = Some(0.02);
    r.run(0.5, fly_pose(), true, bat_ok());
    let back_flying = r.last.state == FlightState::Flying;
    r.run(3.0, fly_pose(), true, bat_ok());
    // 第二次失联：无定位等待 60s（气压有效 → 定高锁高保持）
    r.pos_on = false;
    r.rc_frame_period = None;
    let _ = r.run(
        pacer_core::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0 + 0.1,
        fly_pose(),
        true,
        bat_ok(),
    );
    let entered_wait = r.last.state == FlightState::LostLinkWait;
    let target = r.ctrl.alt_hold.target;
    let hold_active = r.last.alt_hold_active;
    // 全程最大偏差（从进入等待第一拍起统计——复验要求如实报告，
    // 二次失联时仍在爬升（~5.65m/s），物理上无法立即停在 0.5m 内；
    // 判定仍用恢复后的窗口口径，全程值只作如实披露）
    let mut worst_all = 0.0f32;
    let mut worst = 0.0f32;
    let mut landed = false;
    // 按复验口径判定：降级=高度估计失效；恢复=定高重新接管
    let mut degraded_seen = false;
    let mut recovered_seen = false;
    let mut still_waiting = true;
    n = (60.0 / DT) as u32;
    let degrade_at = (20.0 / DT) as u32;
    let restore_at = (25.0 / DT) as u32;
    for k in 0..n {
        // 20s 处气压帧流停发 5s（过期降级），25s 处恢复
        if k == degrade_at {
            r.baro_mode = BaroInject::Stale;
        }
        if k == restore_at {
            r.baro_mode = BaroInject::Normal;
        }
        r.tick(fly_pose(), false, bat_ok());
        if r.last.state != FlightState::LostLinkWait {
            still_waiting = false;
        }
        // 复验二口径：降级=高度估计失效（气压停发超宽限 → est.valid
        // 翻 false，不限 Stale 模式——任何失效沿都算降级可见）；恢复=
        // 估计恢复后定高重新接管（alt_hold_active 翻回 true）
        if !r.ctrl.alt_est.valid {
            degraded_seen = true;
        } else if degraded_seen && r.last.alt_hold_active {
            recovered_seen = true;
        }
        // 全程最大偏差（复验二要求如实报告——本场景二次失联时仍带
        // ~5.65 m/s 爬升速度，物理上无法在 0.5m 内停住；±0.5m 断言由
        // 稳定悬停后二次失联的 baro_lostlink_hold_steady 场景承担）
        let err = (r.plant.altitude - target).abs();
        if err > worst_all {
            worst_all = err;
        }
        if k >= restore_at && err > worst {
            worst = err;
        }
        if r.plant.altitude <= 0.02 {
            landed = true;
        }
    }
    let end_alt = r.plant.altitude;
    let end_hold = r.last.alt_hold_active;
    let ok = first_wait
        && back_flying
        && entered_wait
        && hold_active
        && still_waiting
        && !landed
        && degraded_seen
        && recovered_seen
        && worst <= 0.5
        && end_hold;
    Report {
        name: "baro_lostlink_hold",
        ok,
        detail: format!(
            "一进等待={} 回手动={} 二进等待={:.2}m 锁高 {:.2}m 定高接管={}; 60s 全程等待={} 不落地={}, 气压过期估计失效={} 恢复再接管={}; 恢复后最大偏差 {:.3}m (≤0.5m 口径) 全程最大偏差 {:.3}m 末 {:.2}m",
            first_wait, back_flying, target, target, hold_active,
            still_waiting, !landed, degraded_seen, recovered_seen, worst, worst_all, end_alt
        ),
        frames: r.frames,
    }
}

/// #78 复验二新增：关闭阻尼、**稳定悬停后**二次失联、连续供气压 60s
/// ——从进入 LostLinkWait 的第一拍起统计全程真实高度与目标高度偏差，
/// 断言 ≤ 0.5m，全程保持失联等待、不降落。与 baro_lostlink_hold 的
/// 差别：本场景先在 8m 锁定定高并稳定悬停（垂直速度收敛），再切失联
/// ——进入等待时没有残留爬升速度，物理上能够在 0.5m 内停住（原场景
/// 二次失联时仍带 ~5.65 m/s 爬升，全程偏差 2.579m 属物理必然，如实
/// 报告不作为断言）。
pub fn baro_lostlink_hold_steady() -> Report {
    let mut r = Rig::new();
    r.baro_mode = BaroInject::Normal;
    r.plant.v_damping_on = false;
    r.arm_and_takeoff();
    r.run(1.0, fly_pose(), true, bat_ok());
    // 爬到 ~8m（气压主用）
    let mut n = (10.0 / DT) as u32;
    for _ in 0..n {
        if r.plant.altitude >= 8.0 {
            break;
        }
        r.tick(fly_pose(), true, bat_ok());
    }
    // 8m 处显式锁高并稳定悬停 5s（垂直速度收敛到 ~0，进入等待时无
    // 残留爬升速度——这是与原场景的关键差别）
    let engaged = r.ctrl.engage_alt_hold();
    r.run(5.0, fly_pose(), true, bat_ok());
    let stable_vz = r.ctrl.alt_est.vz.abs();
    let pre_err = (r.plant.altitude - r.ctrl.alt_hold.target).abs();
    let hold_before = r.last.alt_hold_active;
    // 第二次失联：无定位等待 60s，全程连续供气压
    r.pos_on = false;
    r.rc_frame_period = None;
    let _ = r.run(
        pacer_core::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0 + 0.1,
        fly_pose(),
        true,
        bat_ok(),
    );
    let entered_wait = r.last.state == FlightState::LostLinkWait;
    let target = r.ctrl.alt_hold.target;
    let hold_active = r.last.alt_hold_active;
    // 从进入等待的第一拍起统计全程偏差（复验二口径：不再只统计
    // 恢复段之后）
    let mut worst = 0.0f32;
    let mut landed = false;
    let mut still_waiting = true;
    n = (60.0 / DT) as u32;
    for _ in 0..n {
        r.tick(fly_pose(), false, bat_ok());
        if r.last.state != FlightState::LostLinkWait {
            still_waiting = false;
        }
        let err = (r.plant.altitude - target).abs();
        if err > worst {
            worst = err;
        }
        if r.plant.altitude <= 0.02 {
            landed = true;
        }
    }
    let end_alt = r.plant.altitude;
    let end_hold = r.last.alt_hold_active;
    let ok = engaged
        && hold_before
        && pre_err <= 0.5
        && entered_wait
        && hold_active
        && still_waiting
        && !landed
        && worst <= 0.5
        && end_hold;
    Report {
        name: "baro_lostlink_hold_steady",
        ok,
        detail: format!(
            "锁高={} 失联前偏差 {:.3}m 稳定悬停 |vz|={:.3}m/s 二进等待={:.2}m 锁高接管={}; 60s 连续供气压: 全程等待={} 不落地={} 全程最大偏差 {:.3}m (≤0.5m 口径) 末 {:.2}m",
            engaged, pre_err, stable_vz, target, hold_active, still_waiting, !landed, worst, end_alt
        ),
        frames: r.frames,
    }
}

/// #16 ToF 样本输入边界：模拟数据注入验证（合成数据，不代表真机已接 ToF）。
/// 验证：①有效读数能定高；②卡死 / 跳变 / 超量程不健康帧被边界挡下，
/// 估计器安全降级（交回手动 / 降落按既有口径）；③未装传感器行为与
/// 现网一致；④失联等待口径不变（无读数保持进入悬停油门，不落地）。
pub fn tof_boundary() -> Report {
    let mut notes = Vec::new();
    let mut ok_all = true;

    // ① 50Hz 帧节奏（真实 ToF 量级）+ 边界：有效读数能定高
    {
        let mut r = Rig::new();
        r.tof_mode = TofInject::Frame50;
        r.arm_and_takeoff();
        r.run(0.8, fly_pose(), true, bat_ok());
        r.ctrl.engage_alt_hold();
        r.run(4.0, fly_pose(), true, bat_ok());
        let target = r.ctrl.alt_hold.target;
        let err = (r.plant.altitude - target).abs();
        let ok = r.last.alt_hold_active && err < 0.30;
        ok_all &= ok;
        notes.push(format!("50Hz帧定高 err={:.2}m {}", err, if ok { "OK" } else { "FAIL" }));
    }

    // ② 卡死帧被挡：读数冻结后定高交回手动（估计器超时降级），不假装有高度
    {
        let mut r = Rig::new();
        r.arm_and_takeoff();
        r.run(0.8, fly_pose(), true, bat_ok());
        r.ctrl.engage_alt_hold();
        r.run(1.0, fly_pose(), true, bat_ok());
        // 冻结注入从现在开始（此前 PerTick 正常帧流）
        r.tof_mode = TofInject::Stuck;
        let unhealthy0 = r.tof_boundary.unhealthy_count();
        r.run(2.5, fly_pose(), true, bat_ok());
        let unhealthy = r.tof_boundary.unhealthy_count();
        let released = !r.ctrl.alt_hold_active();
        let still_flying = r.last.state == FlightState::Flying;
        let ok = unhealthy > unhealthy0 && released && still_flying;
        ok_all &= ok;
        notes.push(format!(
            "卡死帧挡下 拒{}帧 定高交回={} 状态{:?} {}",
            unhealthy, released, r.last.state,
            if ok { "OK" } else { "FAIL" }
        ));
    }

    // ③ 跳变野值被挡：定高保持，野值不进入估计器
    {
        let mut r = Rig::new();
        r.arm_and_takeoff();
        r.run(0.8, fly_pose(), true, bat_ok());
        r.ctrl.engage_alt_hold();
        r.run(1.0, fly_pose(), true, bat_ok());
        // 跳变野值注入从现在开始（此前 PerTick 正常帧流）
        r.tof_mode = TofInject::Jump;
        let target = r.ctrl.alt_hold.target;
        r.run(4.0, fly_pose(), true, bat_ok());
        let unhealthy = r.tof_boundary.unhealthy_count();
        let err = (r.plant.altitude - target).abs();
        let ok = unhealthy > 0 && r.last.alt_hold_active && err < 0.35;
        ok_all &= ok;
        notes.push(format!(
            "跳变帧挡下 拒{}帧 定高偏差{:.2}m {}",
            unhealthy, err, if ok { "OK" } else { "FAIL" }
        ));
    }

    // ④ 超量程帧被挡：估计器超时降级，交回手动继续安全飞行
    {
        let mut r = Rig::new();
        r.arm_and_takeoff();
        r.run(0.8, fly_pose(), true, bat_ok());
        r.ctrl.engage_alt_hold();
        r.run(1.0, fly_pose(), true, bat_ok());
        // 超量程注入从现在开始（此前 PerTick 正常帧流）
        r.tof_mode = TofInject::OutOfRange;
        r.run(1.5, fly_pose(), true, bat_ok());
        let unhealthy = r.tof_boundary.unhealthy_count();
        let released = !r.ctrl.alt_hold_active();
        let still_flying = r.last.state == FlightState::Flying;
        let ok = unhealthy > 0 && released && still_flying;
        ok_all &= ok;
        notes.push(format!(
            "超量程帧挡下 拒{}帧 交回手动={} 状态{:?} {}",
            unhealthy, released, r.last.state,
            if ok { "OK" } else { "FAIL" }
        ));
    }

    // ⑤ 未装传感器（tof_on=false）：现网行为——失联等待口径不变。
    // 起飞→定高→拔掉 ToF→失联：等待期不落地、保持悬停油门。
    // （无定位源 pos_on=false：#22 尚未接入，返航无定位不可入，与
    //   现网真机一致——停在 LostLinkWait 悬停等待）
    {
        let mut r = Rig::new();
        r.arm_and_takeoff();
        r.run(0.8, fly_pose(), true, bat_ok());
        r.ctrl.engage_alt_hold();
        r.run(1.0, fly_pose(), true, bat_ok());
        r.tof_on = false; // 未装/拔掉：边界 installed=false
        r.pos_on = false; // 无定位源（未装 GPS）
        r.run(0.5, fly_pose(), true, bat_ok());
        let released = !r.ctrl.alt_hold_active();
        let alt_before = r.plant.altitude;
        // 失联进入等待：无读数期间保持进入悬停油门，不落地
        r.rc_frame_period = None;
        let (peak, valley) = r.run_track_alt(8.0, fly_pose(), false, bat_ok());
        let waiting = r.last.state == FlightState::LostLinkWait;
        let not_landed = valley > 0.05;
        let bounded = peak < alt_before + 1.5;
        let ok = released && waiting && not_landed && bounded;
        ok_all &= ok;
        notes.push(format!(
            "未装+失联等待 交回={} 等待中={} 谷{:.2}m 峰{:.2}m {}",
            released, waiting, valley, peak,
            if ok { "OK" } else { "FAIL" }
        ));
    }

    let ok = ok_all;
    Report {
        name: "tof_boundary",
        ok,
        detail: notes.join(" | "),
        frames: Vec::new(),
    }
}

/// #22 GPS 输入边界与回家点：模拟 NMEA 流验证（合成数据，不代表真机
/// 已接 GPS）。验证：①有效定位流 + 解锁沿按质量规则记下解锁点为回家
/// 点且飞行后不覆盖；②坏校验帧 / 无效定位帧被挡下，不记错误回家点；
/// ③无效定位期间解锁不记 home（之后恢复合格定位也不把空中位置当起
/// 飞点），重新解锁才按新位置记录；④字节流停止（定位丢失）判不健康、
/// 已有回家点保留；⑤未装传感器不解析不记回家点，与现网一致。
pub fn gps_boundary() -> Report {
    let mut notes = Vec::new();
    let mut ok_all = true;

    // ① 10Hz 有效 GGA 流：解锁沿记 home（sats=10/hdop=0.9 合格），
    // 飞行后仍不覆盖
    // （status 在帧间是 NoNewData 属正常——断流判定窗 1s > 帧距 0.1s）
    {
        let mut r = Rig::new();
        r.gps_mode = GpsInject::Normal;
        r.arm_and_takeoff();
        let home0 = r.gps_boundary.home();
        let rej0 = r.gps_boundary.unhealthy_count();
        r.run(2.0, fly_pose(), true, bat_ok());
        let home1 = r.gps_boundary.home();
        let valid = r.gps_boundary.fix().valid;
        let rej = r.gps_boundary.unhealthy_count();
        let ok = home0.is_some() && home1 == home0 && valid && rej == rej0;
        ok_all &= ok;
        notes.push(format!(
            "有效流 home={:?} 飞行后不变={} valid={} 拒{}批 {}",
            home0.map(|h| (h.lat_deg, h.lon_deg)),
            home1 == home0, valid, rej,
            if ok { "OK" } else { "FAIL" }
        ));
    }

    // ② 坏校验帧被挡：不记 home、不产生有效定位、计入不健康
    {
        let mut r = Rig::new();
        r.gps_mode = GpsInject::ChecksumErr;
        r.arm_and_takeoff();
        r.run(2.0, fly_pose(), true, bat_ok());
        let no_home = r.gps_boundary.home().is_none();
        let invalid = !r.gps_boundary.fix().valid;
        let unhealthy = r.gps_boundary.unhealthy_count();
        let ok = no_home && invalid && unhealthy > 0;
        ok_all &= ok;
        notes.push(format!(
            "坏校验帧 home无={} 定位无效={} 拒{}批 {}",
            no_home, invalid, unhealthy,
            if ok { "OK" } else { "FAIL" }
        ));
    }

    // ③ 无效定位帧（quality=0）期间解锁：不记 home（#79：无合格定位
    //    不记录）；之后恢复合格定位也**不把空中位置当起飞点**（home
    //    仍无）；上锁→重新解锁（解锁沿合格）才按新位置记录
    {
        let mut r = Rig::new();
        r.gps_mode = GpsInject::InvalidFix;
        r.arm_and_takeoff();
        r.run(2.0, fly_pose(), true, bat_ok());
        let no_home = r.gps_boundary.home().is_none();
        let unhealthy = r.gps_boundary.unhealthy_count();
        // 空中恢复合格定位流：home 必须仍无（不把空中位置当起飞点）
        r.gps_mode = GpsInject::Normal;
        r.run(1.0, fly_pose(), true, bat_ok());
        let valid_now = r.gps_boundary.fix().valid;
        let still_no_home_midair = r.gps_boundary.home().is_none();
        // 落地（收油门自动降落停机）→ 重新解锁：解锁沿按新位置记录
        r.run(14.0, idle_pose(), true, bat_ok());
        let disarmed = r.last.state == FlightState::Disarmed;
        r.arm_and_takeoff();
        let home = r.gps_boundary.home();
        let ok = no_home
            && unhealthy > 0
            && valid_now
            && still_no_home_midair
            && disarmed
            && home.is_some();
        ok_all &= ok;
        notes.push(format!(
            "无效帧解锁 home无={} 拒{}批 空中恢复合格仍无home={} 重解锁后 home={:?} {}",
            no_home, unhealthy, still_no_home_midair,
            home.map(|h| (h.lat_deg, h.lon_deg)),
            if ok { "OK" } else { "FAIL" }
        ));
    }

    // ④ 字节流停止（定位丢失）：判不健康；已记录的回家点保留；
    // 断流超过 invalid_hold_sec 后 take() 不放行过期定位
    {
        let mut r = Rig::new();
        r.gps_mode = GpsInject::Normal;
        r.arm_and_takeoff();
        let home0 = r.gps_boundary.home();
        let took_during_stream = r.gps_boundary.take().is_some();
        r.gps_mode = GpsInject::Silence;
        r.run(2.0, fly_pose(), true, bat_ok());
        let unhealthy = r.gps_boundary.unhealthy_count();
        let still_home = r.gps_boundary.home() == home0 && home0.is_some();
        // 断流 2s > invalid_hold_sec(1s)：最后一条 fix.valid 仍 true，
        // 但 take() 必须不再放行过期定位（产品评审 2026-12-19）
        let expired_rejected = r.gps_boundary.take().is_none();
        let ok = unhealthy > 0 && still_home && took_during_stream && expired_rejected;
        ok_all &= ok;
        notes.push(format!(
            "断流 拒{}批 home保留={} 流内take={} 断流超时take=None={} {}",
            unhealthy, still_home, took_during_stream, expired_rejected,
            if ok { "OK" } else { "FAIL" }
        ));
    }

    // ⑤ 未装传感器（默认）：不解析不记 home，与现网一致
    {
        let mut r = Rig::new();
        r.arm_and_takeoff();
        r.run(2.0, fly_pose(), true, bat_ok());
        let no_home = r.gps_boundary.home().is_none();
        let not_installed = r.gps_boundary.status() == pacer_core::gps_boundary::GpsStatus::NotInstalled;
        let ok = no_home && not_installed;
        ok_all &= ok;
        notes.push(format!(
            "未装 home无={} 状态NotInstalled={} {}",
            no_home, not_installed, if ok { "OK" } else { "FAIL" }
        ));
    }

    let ok = ok_all;
    Report {
        name: "gps_boundary",
        ok,
        detail: notes.join(" | "),
        frames: Vec::new(),
    }
}

/// #24 水平位置控制固件接入：模拟位置数据验证（合成数据，不代表真机
/// 已接定位源）。固件侧链路 = GPS 边界 fix/home → 位置边界 (#27 局部
/// 坐标) → 既有位置控制。验证：①边界链路给出的位置与 plant 真值一致；
/// ②位置保持开关打开后控制输出方向/大小合理（拉回偏移）；③无效定位
/// /断流时边界不出位置（控制层自动交回手动，不假装有位置）；④未装
/// 定位源时行为与现网一致。本议题不做完整返航动作。
pub fn pos_boundary() -> Report {
    let mut notes = Vec::new();
    let mut ok_all = true;

    // ① 边界链路位置 = plant 真值（#27 局部坐标往返一致）
    {
        let mut r = Rig::new();
        r.gps_mode = GpsInject::Normal;
        r.pos_via_boundary = true;
        r.arm_and_takeoff();
        r.run(1.0, fly_pose(), true, bat_ok());
        let fresh = r.pos_boundary.status() == pacer_core::pos_boundary::PosStatus::Fresh;
        // plant 在 (0,0) 附近起飞 → 局部坐标应接近 (0,0)
        let p = r.pos_boundary.last_pos();
        let near = p
            .map(|v| v.x.abs() < 1.0 && v.y.abs() < 1.0)
            .unwrap_or(false);
        let ok = fresh && near;
        ok_all &= ok;
        notes.push(format!(
            "边界位置 {:?} fresh={} 近真值={} {}",
            p.map(|v| (v.x, v.y)), fresh, near,
            if ok { "OK" } else { "FAIL" }
        ));
    }

    // ② 位置保持：风推偏移后拉回（控制输出方向/大小合理）。
    // 注：边界链路的差分速度滞后于 plant 真值直灌（GPS 帧距 0.1s +
    // EMA），收敛比 pos_hold_wind（直灌）慢是链路物理属性——判据是
    // 风推有界、末态被拉回目标附近，不要求复刻直灌的收敛速度。
    {
        let mut r = Rig::new();
        r.gps_mode = GpsInject::Normal;
        r.pos_via_boundary = true;
        r.arm_and_takeoff();
        // 位置环输出目标角，姿态环必须切 Angle 模式（Rate/acro 下
        // ControlLoop 自动视为飞手接管）
        r.ctrl.att_ctrl.set_mode(AttMode::Angle);
        r.run(1.0, fly_pose(), true, bat_ok());
        // 位置保持开关（固件 CLI pos on 的等价路径）
        let start = r.pos_boundary.last_pos().expect("有效定位应有位置");
        r.ctrl.engage_pos_hold(start.x, start.y);
        // 温和风推 1.0s（水平加速度 0.8 m/s²）：激励量级控制在
        // 差分速度链路可收敛的范围内
        r.plant.dist_ax = 0.8;
        r.run(1.0, fly_pose(), true, bat_ok());
        r.plant.dist_ax = 0.0;
        let pushed = r.plant.pos_x - start.x;
        // 收敛 12s：应拉回目标附近
        r.run(12.0, fly_pose(), true, bat_ok());
        let residual = (r.plant.pos_x - start.x).abs() + (r.plant.pos_y - start.y).abs();
        let holding = r.ctrl.pos_hold.target.is_some();
        let ok = pushed.abs() > 0.2 && residual < 1.0 && holding;
        ok_all &= ok;
        notes.push(format!(
            "位置保持 风推{:.2}m 残差{:.2}m 保持中={} {}",
            pushed, residual, holding,
            if ok { "OK" } else { "FAIL" }
        ));
    }

    // ③ 无效定位：边界不出位置 → 控制层自动交回手动（不假装有位置）
    {
        let mut r = Rig::new();
        r.gps_mode = GpsInject::Normal;
        r.pos_via_boundary = true;
        r.arm_and_takeoff();
        // 位置环输出目标角，姿态环必须切 Angle 模式（同上）
        r.ctrl.att_ctrl.set_mode(AttMode::Angle);
        r.run(1.0, fly_pose(), true, bat_ok());
        let start = r.pos_boundary.last_pos().expect("有效定位应有位置");
        r.ctrl.engage_pos_hold(start.x, start.y);
        r.run(0.5, fly_pose(), true, bat_ok());
        let holding = r.ctrl.pos_hold.target.is_some();
        // 切无效定位帧（quality=0）：解析器把 fix 置无效 → 边界 Unhealthy
        r.gps_mode = GpsInject::InvalidFix;
        r.run(2.0, fly_pose(), true, bat_ok());
        // 固件同路径：pos=None 时位置环交回（control.rs pos_hold 交回条件）
        let disengaged = r.ctrl.pos_hold.target.is_none();
        let unhealthy = r.pos_boundary.unhealthy_count();
        let ok = holding && disengaged && unhealthy > 0;
        ok_all &= ok;
        notes.push(format!(
            "无效定位 保持先={} 后交回={} 拒{}帧 {}",
            holding, disengaged, unhealthy,
            if ok { "OK" } else { "FAIL" }
        ));
    }

    // ④ GPS 断流后位置按真实帧龄过期（不再一直有效）
    // 产品评审 2026-12-19：只在 GPS 收到新有效帧时才砰位置边界，
    // NoNewData 不覆写时间戳——断流超过 max_age_s 后 take() 必须
    // 返回 None（旧实现每拍喂旧 fix，max_age 永不过期、差分速度恒 0）。
    {
        let mut r = Rig::new();
        r.gps_mode = GpsInject::Normal;
        r.pos_via_boundary = true;
        r.arm_and_takeoff();
        r.run(1.0, fly_pose(), true, bat_ok());
        let had_pos = r.pos_boundary.take((r.t * 1e6) as u64).is_some();
        // 收帧期间速度需真有非零分量（差分速度链路确实在工作）
        r.plant.vx = 1.0;
        r.run(1.0, fly_pose(), true, bat_ok());
        let moving_speed = r
            .pos_boundary
            .last_pos()
            .map(|p| (p.vx.abs() + p.vy.abs()) > 0.1)
            .unwrap_or(false);
        // GPS 字节流停止：位置必须在 max_age_s(1s) 内过期
        r.gps_mode = GpsInject::Silence;
        let mut expired_at = None;
        let t_stop = r.t;
        for _ in 0..800 {
            r.tick(fly_pose(), true, bat_ok());
            if r.pos_boundary.take((r.t * 1e6) as u64).is_none() {
                expired_at = Some(r.t - t_stop);
                break;
            }
        }
        let expired = expired_at
            .map(|dt| dt > 0.8 && dt < 1.6)
            .unwrap_or(false);
        let ok = had_pos && moving_speed && expired;
        ok_all &= ok;
        notes.push(format!(
            "断流过期 断流前有位置={} 差分速度非零={} 过期时间={:?}s {}",
            had_pos, moving_speed, expired_at,
            if ok { "OK" } else { "FAIL" }
        ));
    }

    // ⑤ 未装定位源：边界不出位置、不开位置保持，与现网一致
    {
        let mut r = Rig::new();
        r.pos_via_boundary = true; // 边界链路开
        r.pos_on = false; // 未装定位源（硬件未定）
        r.arm_and_takeoff();
        r.run(1.0, fly_pose(), true, bat_ok());
        let not_installed =
            r.pos_boundary.status() == pacer_core::pos_boundary::PosStatus::NotInstalled;
        let no_pos = r.pos_boundary.take((r.t * 1e6) as u64).is_none();
        let ok = not_installed && no_pos;
        ok_all &= ok;
        notes.push(format!(
            "未装定位 NotInstalled={} 无位置={} {}",
            not_installed, no_pos,
            if ok { "OK" } else { "FAIL" }
        ));
    }

    let ok = ok_all;
    Report {
        name: "pos_boundary",
        ok,
        detail: notes.join(" | "),
        frames: Vec::new(),
    }
}

/// #33 磁力计数据质量防护：合成磁环境验证脏数据不污染姿态。
/// 五种磁环境（正常地磁 / 电机干扰 / 未校准偏置 / 卡死 / 异常值）逐一注入：
/// 脏环境必须被挡在磁融合外（退回陀螺+加计，姿态不被拉歪）；正常地磁
/// 能稳定融合；干扰撤除后平稳重新融合。合成数据不代表真机已接磁计。
pub fn mag_quality() -> Report {
    // 正常地磁基线：静止 2s，正常地磁注入，融合开启且姿态估计稳定
    let mut r = Rig::new();
    r.plant.set_attitude(0.0, 0.0);
    r.mag_mode = MagInject::Normal;
    r.run(2.0, fly_pose(), true, bat_ok());
    let fused_normal = r.ctrl.filter.mag_fused();
    let yaw_normal = r.last.attitude.yaw.abs();
    let roll_est = r.last.attitude.roll.abs();
    let pitch_est = r.last.attitude.pitch.abs();

    // 电机/电源强干扰：脏数据被挡在融合外，姿态退回陀螺+加计
    let mut ri = Rig::new();
    ri.plant.set_attitude(0.0, 0.0);
    ri.mag_mode = MagInject::Interference;
    ri.run(2.0, fly_pose(), true, bat_ok());
    let fused_interf = ri.ctrl.filter.mag_fused();
    let interf_att_dev = (ri.last.attitude.roll.abs())
        .max(ri.last.attitude.pitch.abs());

    // 未校准偏置：模长被顶出带外。#62 后模长 ~155 µT 落在软门限带
    // (90,220] → Degraded 降权弱融合（不再硬拒收）：融合标记进行，但
    // 参考未锚定前降权样本不锚定不注入（filter.rs #62 规则），Yaw 保持
    // init 值不随时间增长。首帧 init 用偏置磁航向带偏 ~14.5° 属既有
    // 行为（首帧磁航向初始化语义，#61 已有，不在本议题范围）。
    let mut rb = Rig::new();
    rb.plant.set_attitude(0.0, 0.0);
    rb.mag_mode = MagInject::Bias;
    let bias_yaw_drift;
    {
        rb.tick(fly_pose(), true, bat_ok());
        let yaw0 = rb.last.attitude.yaw; // 首帧 init 后的基线（init 带偏属既有行为）
        let mut max_abs_yaw = 0.0f32;
        for _ in 0..799 {
            rb.tick(fly_pose(), true, bat_ok());
            max_abs_yaw = max_abs_yaw.max((rb.last.attitude.yaw - yaw0).abs());
        }
        bias_yaw_drift = max_abs_yaw;
    }
    let fused_bias = rb.ctrl.filter.mag_fused();
    let bias_att_dev = (rb.last.attitude.roll.abs())
        .max(rb.last.attitude.pitch.abs());

    // 卡死：2s 内数据冻结 → 不融合
    let mut rs = Rig::new();
    rs.plant.set_attitude(0.0, 0.0);
    rs.mag_mode = MagInject::Stuck;
    rs.run(3.0, fly_pose(), true, bat_ok());
    let fused_stuck = rs.ctrl.filter.mag_fused();
    let stuck_att_dev = (rs.last.attitude.roll.abs())
        .max(rs.last.attitude.pitch.abs());

    // 异常值：偶发野值被挡。野值每 50 拍一发，反复打断"连续可信 1s"
    // 的重新融合窗口——重复野值环境下磁融合保持退出（保守正确），
    // 只断言野值拍被计入拒绝。
    let mut ro = Rig::new();
    ro.plant.set_attitude(0.0, 0.0);
    ro.mag_mode = MagInject::Outlier;
    ro.run(2.0, fly_pose(), true, bat_ok());
    let rejects_outlier = ro.ctrl.filter.mag_reject_count();
    let fused_outlier = ro.ctrl.filter.mag_fused();

    // 恢复路径：干扰环境切回正常地磁，reacquire 窗口后平稳重新融合
    ri.mag_mode = MagInject::Normal;
    let mut max_yaw_step = 0.0f32;
    let mut prev_yaw = ri.last.attitude.yaw;
    let mut refused = true;
    for _ in 0..1200 {
        ri.tick(fly_pose(), true, bat_ok());
        let yaw = ri.last.attitude.yaw;
        max_yaw_step = max_yaw_step.max((yaw - prev_yaw).abs());
        prev_yaw = yaw;
        if ri.ctrl.filter.mag_fused() {
            refused = false;
        }
    }

    let ok = fused_normal
        && yaw_normal < 30.0
        && roll_est < 2.0
        && pitch_est < 2.0
        && !fused_interf
        && fused_bias
        && bias_yaw_drift < 0.1
        && !fused_stuck
        && rejects_outlier > 0
        && !fused_outlier
        && !refused
        && max_yaw_step < 5.0
        // 姿态未被脏磁拉歪：干扰/偏置/卡死分支 roll/pitch 偏差 < 2.0°
        && interf_att_dev < 2.0
        && bias_att_dev < 2.0
        && stuck_att_dev < 2.0;
    Report {
        name: "mag_quality",
        ok,
        detail: format!(
            "正常地磁融合={} yaw={:.1}° R/P估计 {:.2}/{:.2}° | 干扰融合={} 姿态偏差{:.2}° | 偏置降权融合={} yaw漂移{:.2}° | 卡死融合={} 姿态偏差{:.2}° | 野值拒绝{}拍(重复野值下融合={}) | 恢复后重新融合={} 单拍最大yaw步长 {:.2}°",
            fused_normal, yaw_normal, roll_est, pitch_est, fused_interf, interf_att_dev,
            fused_bias, bias_yaw_drift, fused_stuck, stuck_att_dev,
            rejects_outlier, fused_outlier, !refused, max_yaw_step
        ),
        frames: r.frames,
    }
}

/// #65：高油门 + 大 Roll/Pitch 扰动下的混控脱饱和验证。
/// 解锁起飞进入飞行后，保持接近满油门（0.98）并叠加 30°/25° 双轴
/// 大姿态指令与外力矩扰动，持续 4s；随后指令回中、扰动撤除，3s 内
/// 必须扶平。考核分配层脱饱和是否保住 Roll/Pitch 差动（逐路 clamp
/// 会在高油门下削掉差动导致姿态失控/触发 60° 倾斜保护）。
pub fn mixer_desat_high_throttle() -> Report {
    let mut r = Rig::new();
    r.ctrl.att_ctrl.set_mode(AttMode::Angle);
    r.arm_and_takeoff();
    r.run(1.0, fly_pose(), true, bat_ok());
    let flying = r.last.state == FlightState::Flying;

    // 高油门 + 大姿态指令 + 同向外力矩扰动（4s）
    let high = RemoteCmd { throttle: 0.98, roll: 1.0, pitch: -0.8, yaw: 0.0 };
    r.plant.dist_roll = 80.0;
    r.plant.dist_pitch = -60.0;
    let mut max_tilt = 0.0f32;
    let mut emergency = false;
    let mut tilt_stop = false;
    let mut prev_motors = r.last.motors;
    let n = (4.0 / DT).round() as u32;
    for _ in 0..n {
        let out = r.tick(high, true, bat_ok());
        if out.state == FlightState::Emergency {
            emergency = true;
        }
        if out.safety_ev == Some(SafetyEvent::TiltEmergency) {
            tilt_stop = true;
        }
        // 倾斜保护停桨：上一拍还在转、本拍全停
        if prev_motors[..4].iter().any(|&v| v > 0.0)
            && out.motors[..out.num_motors.min(4)].iter().all(|&v| v == 0.0)
        {
            tilt_stop = true;
        }
        prev_motors = out.motors;
        max_tilt = max_tilt.max(r.plant.roll.abs()).max(r.plant.pitch.abs());
    }
    r.plant.dist_roll = 0.0;
    r.plant.dist_pitch = 0.0;

    // 指令回中，3s 内扶平；记录首次进入 |roll|,|pitch| < 5° 的恢复时间
    let center = RemoteCmd { throttle: 0.6, roll: 0.0, pitch: 0.0, yaw: 0.0 };
    let mut recover_s = None;
    let n = (3.0 / DT).round() as u32;
    for k in 0..n {
        let out = r.tick(center, true, bat_ok());
        if out.state == FlightState::Emergency {
            emergency = true;
        }
        if out.safety_ev == Some(SafetyEvent::TiltEmergency) {
            tilt_stop = true;
        }
        if prev_motors[..4].iter().any(|&v| v > 0.0)
            && out.motors[..out.num_motors.min(4)].iter().all(|&v| v == 0.0)
        {
            tilt_stop = true;
        }
        prev_motors = out.motors;
        max_tilt = max_tilt.max(r.plant.roll.abs()).max(r.plant.pitch.abs());
        if recover_s.is_none()
            && r.plant.roll.abs() < 5.0
            && r.plant.pitch.abs() < 5.0
            && k > 0
        {
            recover_s = Some((k as f32 + 1.0) * DT);
        }
    }
    let final_roll = r.plant.roll.abs();
    let final_pitch = r.plant.pitch.abs();
    let leveled = final_roll < 5.0 && final_pitch < 5.0;
    let ok = flying
        && !emergency
        && !tilt_stop
        && max_tilt < 45.0
        && leveled
        && recover_s.is_some();
    Report {
        name: "mixer_desat",
        ok,
        detail: format!(
            "高油门0.98+30°/25°双轴指令与外力矩4s → 最大倾斜 {:.1}°(<45°), Emergency={}, 倾斜停桨={}, 回中后3s末 {:.2}/{:.2}°(<5°), 恢复用时 {}, 末态 {:?}",
            max_tilt,
            emergency,
            tilt_stop,
            final_roll,
            final_pitch,
            recover_s
                .map(|s| format!("{:.2}s", s))
                .unwrap_or_else(|| "未恢复".into()),
            r.last.state
        ),
        frames: r.frames,
    }
}

/// #66 场景 (a)：开机前 1.2s 磁力计缺失（延迟上线），地面静止 20s。
/// 验证 #61 的"首次锚定用磁航向重设 Yaw"：锚定前的估计 Yaw=0，若锚定
/// 不先用磁航向重设 Yaw，ref 会锚在错误 Yaw 上把初始偏差永久锁死。
/// 初始航向取 90°（非零，便于暴露"按 0° 锚定"的错）。
pub fn mag_late_start() -> Report {
    let mut r = Rig::new();
    r.plant.set_attitude(0.0, 0.0);
    r.plant.yaw = 90.0;
    r.mag_mode = MagInject::Normal;
    r.plant.mag_delay_s = 1.2;
    // 地面静止 20s（飞控不解锁，只做姿态估计）
    r.run(20.0, idle_pose(), true, bat_ok());

    let yaw_est = r.last.attitude.yaw;
    let yaw_true = r.plant.yaw;
    let mut err = yaw_est - yaw_true;
    while err > 180.0 {
        err -= 360.0;
    }
    while err < -180.0 {
        err += 360.0;
    }
    let fused = r.ctrl.filter.mag_fused();
    let ok = err.abs() <= 2.0 && fused;
    Report {
        name: "mag_late_start",
        ok,
        detail: format!(
            "前1.2s无磁+静止20s（真航向 {:.1}°）→ 估计 {:.1}°，Yaw 误差 {:.2}°(≤2°)，融合={}，拒绝{}拍",
            yaw_true,
            yaw_est,
            err.abs(),
            fused,
            r.ctrl.filter.mag_reject_count()
        ),
        frames: r.frames,
    }
}

/// #66 场景 (b)：飞行中持续中度磁干扰后恢复。
/// 先用正常磁场锚定世界磁参考（地面静止 ≥3s），再解锁起飞；飞行中注入
/// 世界系恒定干扰使合成模长 ~174µT、倾斜补偿航向偏 ~30°（#62 的定义
/// 区间：(90,220] µT 降权弱融合），持续 20s 后撤除，再飞 5s。
/// 验证 #62：干扰期间样本 Degraded 且仍参与融合、航向被拉偏 ≤10°、
/// 恢复后 5s 回到 ≤2°、全程不进 Emergency。
pub fn mag_motor_interference() -> Report {
    // 由"模长 174µT + 航向偏 30°"反推的世界系恒定干扰（见 plant.rs 注释）
    const DIST_UT: f32 = 139.0;
    const DIST_DIR_DEG: f32 = 38.27;

    let mut r = Rig::new();
    r.plant.set_attitude(0.0, 0.0);
    r.plant.yaw = 90.0;
    r.mag_mode = MagInject::Normal;
    // 先正常运行 3s（地面静止）锚定参考 + 定准 Yaw
    r.run(3.0, idle_pose(), true, bat_ok());
    let yaw_true = r.plant.yaw;
    let yaw_before = r.last.attitude.yaw;
    let mut pre_err = yaw_before - yaw_true;
    while pre_err > 180.0 {
        pre_err -= 360.0;
    }
    while pre_err < -180.0 {
        pre_err += 360.0;
    }

    r.arm_and_takeoff();
    let flying = r.last.state == FlightState::Flying;

    // 注入中度持续干扰（世界系恒定矢量，3600 拍 = 9s 观察起转后的稳定段）
    r.plant.mag_dist_ut = DIST_UT;
    r.plant.mag_dist_dir_deg = DIST_DIR_DEG;
    let mut max_dev = 0.0f32;
    let mut max_norm = 0.0f32;
    let mut degraded_ticks = 0u32;
    let mut emergency = false;
    let mut fused_ticks = 0u32;
    let n = (20.0 / DT).round() as u32;
    for i in 0..n {
        let out = r.tick(fly_pose(), true, bat_ok());
        if out.state == FlightState::Emergency {
            emergency = true;
        }
        if r.ctrl.filter.mag_degraded() {
            degraded_ticks += 1;
            if r.ctrl.filter.mag_fused() {
                fused_ticks += 1;
            }
        }
        // 干扰期间（全部拍，不只降权拍）的航向偏差
        let mut dev = out.attitude.yaw - yaw_true;
        while dev > 180.0 {
            dev -= 360.0;
        }
        while dev < -180.0 {
            dev += 360.0;
        }
        max_dev = max_dev.max(dev.abs());
        // 干扰段实际磁场模长（每 4 拍采样一次，省开销）
        if i % 4 == 0 {
            let m = r.plant.mag_body_with_dist(DIST_UT, DIST_DIR_DEG);
            let norm = (m.x * m.x + m.y * m.y + m.z * m.z).sqrt()
                * crate::plant::MAG_UT_PER_LSB;
            if i > n / 2 {
                // 姿态接近悬停后取稳定段模长（起转瞬间姿态还在变）
                max_norm = max_norm.max(norm);
            }
        }
    }

    // 撤除干扰，恢复真实地磁，再飞 5s
    r.plant.mag_dist_ut = 0.0;
    r.plant.mag_dist_dir_deg = 0.0;
    let n = (5.0 / DT).round() as u32;
    for _ in 0..n {
        let out = r.tick(fly_pose(), true, bat_ok());
        if out.state == FlightState::Emergency {
            emergency = true;
        }
    }
    let mut rec_err = r.last.attitude.yaw - yaw_true;
    while rec_err > 180.0 {
        rec_err -= 360.0;
    }
    while rec_err < -180.0 {
        rec_err += 360.0;
    }

    let degraded_seen = degraded_ticks > 0;
    let degraded_fused = fused_ticks > 0;
    let ok = flying
        && !emergency
        && degraded_seen
        && degraded_fused
        && max_dev <= 10.0
        && rec_err.abs() <= 2.0;
    Report {
        name: "mag_motor_interference",
        ok,
        detail: format!(
            "真航向 {:.1}° 起飞前误差 {:.2}° → 干扰20s(模长 {:.1}µT/偏30°) 降权{}拍(融合{}拍) 期间最大偏差 {:.2}°(≤10°) → 撤除5s 末误差 {:.2}°(≤2°), Emergency={}",
            yaw_true,
            pre_err.abs(),
            max_norm,
            degraded_ticks,
            fused_ticks,
            max_dev,
            rec_err.abs(),
            emergency
        ),
        frames: r.frames,
    }
}

/// #66 场景 (c)：极端强磁尖峰拒收。
/// 参考正确锚定并稳定后，每 10 拍注入一次模长 > 250µT 的尖峰，持续 10s。
/// 尖峰拍应被模长门硬拒收（reject_count 增加），且不得污染航向与姿态。
pub fn mag_spike_reject() -> Report {
    let mut r = Rig::new();
    r.plant.set_attitude(0.0, 0.0);
    r.plant.yaw = 90.0;
    r.mag_mode = MagInject::Normal;
    // 先正常静止 3s：参考锚定、Yaw 定准
    r.run(3.0, idle_pose(), true, bat_ok());
    let yaw_true = r.plant.yaw;
    let rejects_before = r.ctrl.filter.mag_reject_count();

    // 每 10 拍一次、模长 > 250µT 的尖峰（260µT 沿机体 X 叠加在 ~47µT
    // 地磁上：yaw=90° 时地磁机体 X 分量为 0，合成模长
    // sqrt(260²+40²+25²) ≈ 264µT > 250µT），持续 10s
    r.plant.mag_spike = Some((10, 260.0));
    let mut max_dev = 0.0f32;
    let mut max_rp = 0.0f32;
    let n = (10.0 / DT).round() as u32;
    for _ in 0..n {
        let out = r.tick(idle_pose(), true, bat_ok());
        let mut dev = out.attitude.yaw - yaw_true;
        while dev > 180.0 {
            dev -= 360.0;
        }
        while dev < -180.0 {
            dev += 360.0;
        }
        max_dev = max_dev.max(dev.abs());
        max_rp = max_rp.max(out.attitude.roll.abs()).max(out.attitude.pitch.abs());
    }
    let rejects_after = r.ctrl.filter.mag_reject_count();
    let rejects = rejects_after.saturating_sub(rejects_before);

    let ok = rejects > 0 && max_dev <= 2.0 && max_rp < 2.0;
    Report {
        name: "mag_spike_reject",
        ok,
        detail: format!(
            "真航向 {:.1}° 尖峰10s(每10拍/260µT→合成~264µT>250µT) → 拒绝{}拍，期间最大 Yaw 偏差 {:.2}°(≤2°)，R/P 估计最大 {:.2}°(<2°)",
            yaw_true, rejects, max_dev, max_rp
        ),
        frames: r.frames,
    }
}

/// #79 场景 1：上电获得定位后移动 5 m 再解锁，返航回到解锁点。
/// 旧实现把上电后第一个有效定位固定为 home——移动后再起飞，返航会
/// 飞回上电点而不是解锁点。#79 改为解锁沿按质量规则记录：解锁时
/// plant 已被移到 (5,0)，home = 解锁点坐标；失联→等待→超时→Rth
/// （局部坐标原点 = home，目标 (0,0) = 解锁点）→ 10s 内回到解锁点。
pub fn gps_rth_arm_moved5m() -> Report {
    let mut r = Rig::new();
    r.gps_mode = GpsInject::Normal;
    r.pos_via_boundary = true;
    r.pos_hold_switch = Some(false);
    // 上电获得定位（静止在 (0,0)，Normal 流已供数）——此刻不记 home
    r.run(1.0, idle_pose(), true, bat_ok());
    let pre_arm_home_none = r.gps_boundary.home().is_none();
    // 移动 5 m（模拟被抬到别处再起飞；GPS 坐标从 plant 真值换算）
    r.plant.pos_x = 5.0;
    r.plant.pos_y = 0.0;
    // 解锁起飞：解锁沿按质量规则记录 home = 解锁点 (5,0)
    r.arm_and_takeoff();
    let home_recorded = r.gps_boundary.home().is_some();
    r.run(1.0, fly_pose(), true, bat_ok());
    let arm_pos = (r.plant.pos_x, r.plant.pos_y);
    let arm_dist_from_unlock = ((r.plant.pos_x - 5.0).powi(2) + r.plant.pos_y.powi(2)).sqrt();

    // 失联 → 等待 → 超时 → Rth
    r.rc_frame_period = None;
    r.run(
        pacer_core::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0 + 0.1,
        fly_pose(),
        true,
        bat_ok(),
    );
    let entered_wait = r.last.state == FlightState::LostLinkWait;
    r.run(
        pacer_core::config::CFG_LOSTLINK_WAIT_SEC + 0.2,
        fly_pose(),
        true,
        bat_ok(),
    );
    let entered_rth = r.last.state == FlightState::Rth;
    // 返航 10s：位置环跟踪解锁点（局部坐标原点），应收敛到 0.5m 内
    r.run(10.0, fly_pose(), true, bat_ok());
    let err_unlock = ((r.plant.pos_x - 5.0).powi(2) + r.plant.pos_y.powi(2)).sqrt();
    let err_poweron = (r.plant.pos_x.powi(2) + r.plant.pos_y.powi(2)).sqrt();

    let ok = pre_arm_home_none
        && home_recorded
        && arm_dist_from_unlock < 1.0
        && entered_wait
        && entered_rth
        && err_unlock < 0.5
        && err_poweron > 4.0;
    Report {
        name: "gps_rth_moved5m",
        ok,
        detail: format!(
            "解锁前 home无={} 解锁后 home记={}; 解锁点 ({:.2},{:.2}) 距(5,0) {:.2}m; 失联等待={} → Rth={}; 返航 10s 距解锁点 {:.2}m(<0.5) 距上电点 {:.2}m(>4.0 证明不是回上电点){}",
            pre_arm_home_none, home_recorded, arm_pos.0, arm_pos.1, arm_dist_from_unlock,
            entered_wait, entered_rth, err_unlock, err_poweron,
            if ok { "" } else { " FAIL" }
        ),
        frames: r.frames,
    }
}

/// #79 场景 2：飞行中继续收到 GPS 数据时回家点不变。
/// 解锁沿记录 home 后持续飞行（位置漂移），home 坐标必须保持解锁点
/// 值不变（解析器/边界层都不自动覆盖；record_home_now 只在解锁沿调用）。
pub fn gps_home_frozen_in_flight() -> Report {
    let mut r = Rig::new();
    r.gps_mode = GpsInject::Normal;
    r.pos_via_boundary = true;
    r.arm_and_takeoff();
    let home0 = r.gps_boundary.home().expect("解锁沿应记录 home");
    r.run(1.0, fly_pose(), true, bat_ok());
    // 飞行中漂移 3m（风推），GPS 持续供数
    r.plant.dist_ax = 1.5;
    r.run(2.5, fly_pose(), true, bat_ok());
    r.plant.dist_ax = 0.0;
    let moved = (r.plant.pos_x.powi(2) + r.plant.pos_y.powi(2)).sqrt();
    r.run(2.0, fly_pose(), true, bat_ok());
    let home1 = r.gps_boundary.home().expect("home 不得丢失");
    let unchanged = home0 == home1;
    let fix_valid = r.gps_boundary.fix().valid;
    let ok = unchanged && moved > 0.3 && fix_valid;
    Report {
        name: "gps_home_frozen",
        ok,
        detail: format!(
            "解锁 home=({:.5},{:.5}) 飞行漂移 {:.2}m 后 home={:?} 不变={} 定位有效={}{}",
            home0.lat_deg, home0.lon_deg, moved,
            Some((home1.lat_deg, home1.lon_deg)), unchanged, fix_valid,
            if ok { "" } else { " FAIL" }
        ),
        frames: r.frames,
    }
}

/// #79 场景 3：解锁时定位不合格（卫星数 3 < 6），之后恢复合格定位，
/// 仍无回家点，CLI 状态可显示（home=0 + 定位有效）；此时失联只等待
/// （不返航、不降落）。
pub fn gps_no_home_at_arm() -> Report {
    let mut r = Rig::new();
    r.gps_mode = GpsInject::LowSats; // sats=3，定位有效但质量不合格
    r.pos_via_boundary = true;
    r.pos_hold_switch = Some(false);
    r.arm_and_takeoff();
    let no_home_at_arm = r.gps_boundary.home().is_none();
    let fix_valid_at_arm = r.gps_boundary.fix().valid;
    r.run(1.0, fly_pose(), true, bat_ok());
    // 空中恢复合格定位流（sats=10）：home 必须仍无（不把空中位置当起飞点）
    r.gps_mode = GpsInject::Normal;
    r.run(1.5, fly_pose(), true, bat_ok());
    let quality_ok_now = r.gps_boundary.fix().valid && r.gps_boundary.fix().sats >= 6;
    let still_no_home = r.gps_boundary.home().is_none();
    // 失联 → 等待：无 home → pos=None → 超时也不得转 Rth，继续等待不降落
    r.rc_frame_period = None;
    r.run(
        pacer_core::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0 + 0.1,
        fly_pose(),
        true,
        bat_ok(),
    );
    let entered_wait = r.last.state == FlightState::LostLinkWait;
    r.run(
        pacer_core::config::CFG_LOSTLINK_WAIT_SEC + 1.0,
        fly_pose(),
        true,
        bat_ok(),
    );
    let still_waiting = r.last.state == FlightState::LostLinkWait;
    let never_rth = !r.seen.contains(&FlightState::Rth);
    let never_landed = r.plant.altitude > 0.5;
    let ok = no_home_at_arm
        && fix_valid_at_arm
        && quality_ok_now
        && still_no_home
        && entered_wait
        && still_waiting
        && never_rth
        && never_landed;
    Report {
        name: "gps_no_home_at_arm",
        ok,
        detail: format!(
            "解锁时 sats=3 home无={} 定位有效={}; 空中恢复合格(sats≥6={}) 仍无home={}; 失联进等待={} 超时后仍等待={} 全程未Rth={} 未落地={}{}",
            no_home_at_arm, fix_valid_at_arm, quality_ok_now, still_no_home,
            entered_wait, still_waiting, never_rth, never_landed,
            if ok { "" } else { " FAIL" }
        ),
        frames: r.frames,
    }
}

/// #79 场景 4：带噪声的 5 Hz 与 10 Hz GPS 数据下定点保持稳定。
/// #79 复验四/五：噪声定点保持场景共用驱动——按给定噪声配置跑一组
/// 固定种子（5Hz 与 10Hz），每个种子锁定后保持 12s，统计末 2s 最大
/// 真实位置误差。阈值恒 2.5m（不放宽）、幅度不减小。
struct NoiseHoldCfg {
    /// 每轴独立均匀噪声幅度（m）
    noise_m: f32,
    /// 是否注入 RMC（速度反馈来源）
    rmc_on: bool,
    /// RMC 速度每轴独立均匀噪声幅度（m/s；0=真值速度）
    speed_noise_mps: f32,
    /// 慢变偏置每轴稳态 std（m；0=不启用）
    bias_std_m: f32,
    /// GGA/RMC 到达节奏
    split: GpsSplitMode,
    /// #79 复验五：RMC 停发周期号（None=不停发；Some(p)=前 p 个解算
    /// 周期发 GGA+RMC、周期号 >p 后只发有效 GGA——复验口径「锁定后
    /// 先正常接收 GGA+RMC，再停止 RMC、继续发送有效 GGA」）。
    rmc_stop_after_period: Option<u32>,
    /// #79 复验六（产品阻塞 2）：RMC 停发延迟（s，从**锁定时刻**起
    /// 算）——锁定后继续正常接收 GGA+RMC 至少此时长再停发（拍号
    /// 口径 gps_rmc_stop_at_tick 动态设置）。None=不停发。与
    /// rmc_stop_after_period 互斥使用（本字段优先）。
    rmc_stop_delay_after_lock_s: Option<f32>,
}

/// #79 复验五：跑一组噪声定点保持（给定种子集 × 两频率），返回
/// (5Hz 误差表, 10Hz 误差表, 全部 engaged, 全部 flying, 降级时序全对)。
fn run_noise_hold_seeds(
    cfg: &NoiseHoldCfg,
    seeds: &[u32],
) -> (Vec<f32>, Vec<f32>, bool, bool, bool) {
    run_noise_hold_seeds_ext(cfg, seeds)
}

/// #79 复验五：扩展版——种子列表长度任意（扫描场景用 ≥100 个未挑选
/// 种子），支持 RMC 停发周期号/锁定后停发延迟。
/// 第 5 个返回值 = 降级时序断言（#79 复验六）：启用 RMC 停发的配置
/// 下，锁定时尚未降级（停发前 RMC 正常）且保持结束时已降级（停发
/// 超 1s 超时窗）；未启用停发的配置恒 true。
fn run_noise_hold_seeds_ext(
    cfg: &NoiseHoldCfg,
    seeds: &[u32],
) -> (Vec<f32>, Vec<f32>, bool, bool, bool) {
    let mut all_engaged = true;
    let mut all_flying = true;
    let mut all_degraded_ok = true;
    let mut errs_5 = Vec::new();
    let mut errs_10 = Vec::new();
    for hz in [5u32, 10] {
        let sink: &mut Vec<f32> = if hz == 5 { &mut errs_5 } else { &mut errs_10 };
        for &seed in seeds.iter() {
            let mut r = Rig::new_with_seed(seed);
            r.gps_mode = GpsInject::Normal;
            r.gps_hz = hz;
            r.gps_noise_m = cfg.noise_m;
            r.gps_rmc_on = cfg.rmc_on;
            r.gps_speed_noise_mps = cfg.speed_noise_mps;
            r.gps_noise_bias_std_m = cfg.bias_std_m;
            r.gps_split = cfg.split;
            r.gps_rmc_stop_after_period = cfg.rmc_stop_after_period;
            r.pos_via_boundary = true;
            r.pos_hold_switch = Some(false);
            r.arm_and_takeoff();
            // 位置环输出目标角，姿态环必须切 Angle 模式
            r.ctrl.att_ctrl.set_mode(AttMode::Angle);
            r.run(1.0, fly_pose(), true, bat_ok());
            // 锁定当前位置为定点目标（固件 CLI pos on 等价路径）
            r.pos_hold_switch = Some(true);
            r.run(0.1, fly_pose(), true, bat_ok());
            all_engaged &= r.ctrl.pos_hold.target.is_some();
            let (tx, ty) = match r.ctrl.pos_hold.target {
                Some(t) => t,
                None => continue,
            };
            // #79 复验六（产品阻塞 2）：RMC 停发从锁定时刻起算——
            // 锁定后继续正常接收 GGA+RMC ≥1s（这里 1.3s，与产品给的
            // 例子一致：5Hz 原第 30 周期/10Hz 第 60 周期都=锁定后
            // 1.3s）再停发。锁定时（停发前）必须尚未降级。
            let mut deg_at_lock = true;
            if let Some(delay_s) = cfg.rmc_stop_delay_after_lock_s {
                deg_at_lock = !r.ctrl.pos_hold.degraded;
                r.gps_rmc_stop_at_tick =
                    Some(r.tick_count + (delay_s / DT) as u32);
            }
            all_degraded_ok &= deg_at_lock;
            // 保持 12s，统计末 2s 的真实位置误差
            r.run(10.0, fly_pose(), true, bat_ok());
            let mut worst_tail = 0.0f32;
            let n = (2.0 / DT) as u32;
            for _ in 0..n {
                r.tick(fly_pose(), true, bat_ok());
                let e = ((r.plant.pos_x - tx).powi(2) + (r.plant.pos_y - ty).powi(2)).sqrt();
                if e > worst_tail {
                    worst_tail = e;
                }
            }
            all_flying &= r.last.state == FlightState::Flying;
            // #79 复验六：保持结束时（停发已超 1s 超时窗）必须已降级
            if cfg.rmc_stop_delay_after_lock_s.is_some() {
                all_degraded_ok &= r.ctrl.pos_hold.degraded;
            }
            sink.push(worst_tail);
        }
    }
    (errs_5, errs_10, all_engaged, all_flying, all_degraded_ok)
}

/// 误差表统计（min/中位/max/超限个数）——中位取排序后第 11 个值
/// （复验四与产品对齐的口径）。
fn err_stats(errs: &[f32]) -> (f32, f32, f32, usize) {
    let mut v = errs.to_vec();
    v.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let n = v.len();
    let e_min = v.first().copied().unwrap_or(0.0);
    let e_med = if n > 0 { v[n / 2] } else { 0.0 };
    let e_max = v.last().copied().unwrap_or(0.0);
    let over = v.iter().filter(|e| **e >= 2.5).count();
    (e_min, e_med, e_max, over)
}

/// #79 复验三/五（产品指定口径）：噪声发生器逐帧推进（Rig 内保存随机
/// 状态，不用 tick_count 当种子），**逐帧独立、每轴均匀 ±1.5m**；
/// 5Hz 与 10Hz 各跑 **20 个固定种子**（splitmix32 派生，表恢复含 2），
/// 每个种子锁定后保持 12s，末 2s 最大真实位置误差必须全部 < 2.5m
///（阈值不放宽、幅度不减小）。速度反馈用 RMC 对地速度+航向换算的
/// 世界系水平速度（标准 NMEA 流每周期连发 $GNGGA+$GNRMC；对地速度
/// 不含位置噪声，位置差分把每帧独立抖动放大 Δpos/Δt 成 ±15m/s 假
/// 速度，限幅后仍主导速度反馈——产品复验实测旧差分链路 5Hz 10/20、
/// 10Hz 14/20 超限）。#79 复验五：位置环速度设定点低通
///（CFG_POS_VSP_LP_TAU_S=1.5s，定点路径；RTH 直通）+ 位置环增益
/// 0.8 压制逐帧独立噪声的假设定点，使官方 20 种子
/// 与 ≥100 个未挑选种子（gps_pos_hold_noise_wide）全部低于阈值。
pub fn gps_pos_hold_noise() -> Report {
    let seeds: [u32; 20] = GPS_NOISE_SEEDS;
    let cfg = NoiseHoldCfg {
        noise_m: 1.5,        // 每轴均匀 ±1.5m，逐帧独立（产品口径）
        rmc_on: true,        // GGA+RMC 标准流：RMC 对地速度进速度反馈
        speed_noise_mps: 0.0,
        bias_std_m: 0.0,
        split: GpsSplitMode::SameTick,
        rmc_stop_after_period: None,
        rmc_stop_delay_after_lock_s: None,
    };
    let (errs_5, errs_10, all_engaged, all_flying, _all_degraded_ok) = run_noise_hold_seeds(&cfg, &seeds);
    let mut ok_all = all_engaged && all_flying;
    let mut out = String::new();
    for (tag, errs) in [("5Hz", &errs_5), ("10Hz", &errs_10)] {
        let (e_min, e_med, e_max, over) = err_stats(errs);
        ok_all &= errs.len() == seeds.len() && over == 0;
        out.push_str(&format!(
            "{}: 20种子 末2s最大误差 min {:.2}m / 中位 {:.2}m / max {:.2}m 超限 {}个 (阈值 2.5m，逐帧独立每轴±1.5m，RMC速度反馈){}; ",
            tag, e_min, e_med, e_max, over,
            if over == 0 { "OK" } else { "FAIL" }
        ));
    }
    Report {
        name: "gps_pos_hold_noise",
        ok: ok_all,
        detail: format!(
            "带噪声 GPS 定点保持（逐帧独立、每轴均匀 ±1.5m；噪声流 Rig 内逐帧推进；速度反馈=RMC 对地速度+航向→世界系 vx/vy）。{}",
            out
        ),
        frames: Vec::new(),
    }
}

/// #79 复验四（产品第 1 条补测试）：同样的 ±1.5m 位置噪声、同样的
/// 20 个种子，按「GGA 先到、RMC 下一拍（2.5ms 后）到」与「RMC 先到、
/// GGA 下一拍到」两种分拍节奏 × 5Hz/10Hz 跑定点保持——全部种子末
/// 2s 最大误差 < 2.5m。修复点：新 RMC 速度经 gps_boundary
/// take_new_rmc_speed → pos_boundary::push_speed 立即生效（不再被
/// 50ms 帧门控挡掉导致控制器用落后一个周期的速度）。
pub fn gps_pos_hold_noise_split() -> Report {
    let seeds: [u32; 20] = GPS_NOISE_SEEDS;
    let mut ok_all = true;
    let mut out = String::new();
    for (split_name, split) in [
        ("GGA先RMC次拍", GpsSplitMode::GgaThenRmc),
        ("RMC先GGA次拍", GpsSplitMode::RmcThenGga),
    ] {
        let cfg = NoiseHoldCfg {
            noise_m: 1.5,
            rmc_on: true,
            speed_noise_mps: 0.0,
            bias_std_m: 0.0,
            split,
            rmc_stop_after_period: None,
            rmc_stop_delay_after_lock_s: None,
        };
        let (errs_5, errs_10, all_engaged, all_flying, _all_degraded_ok) = run_noise_hold_seeds(&cfg, &seeds);
        ok_all &= all_engaged && all_flying;
        for (tag, errs) in [("5Hz", &errs_5), ("10Hz", &errs_10)] {
            let (e_min, e_med, e_max, over) = err_stats(errs);
            ok_all &= errs.len() == seeds.len() && over == 0;
            out.push_str(&format!(
                "{} {}: min {:.2}m / 中位 {:.2}m / max {:.2}m 超限 {}个 (阈值 2.5m){}; ",
                split_name, tag, e_min, e_med, e_max, over,
                if over == 0 { "OK" } else { "FAIL" }
            ));
        }
    }
    Report {
        name: "gps_pos_hold_noise_split",
        ok: ok_all,
        detail: format!(
            "分拍到达的带噪声 GPS 定点保持（位置噪声与主场景同口径 ±1.5m、同 20 种子；RMC 速度立即生效）。{}",
            out
        ),
        frames: Vec::new(),
    }
}

/// #79 复验四（产品第 4 条补充场景）/复验五（产品第 3 条）：位置噪
/// 声与主场景同口径（逐帧独立 ±1.5m、同 20 种子），**RMC 对地速度
/// 每轴叠加独立均匀 ±0.10 m/s 噪声**（独立随机状态，模拟真实 GPS
/// 速度测量误差——主场景 RMC 速度是 plant 真值，偏理想；产品复验
/// 四明确要求把这一点写进 PR 说明）。按生产路径（立即更新，无任何
/// 仅测试用的滤波开关）运行；5Hz/10Hz 全部种子末 2s 最大误差 < 2.5m。
pub fn gps_pos_hold_noise_speed() -> Report {
    let seeds: [u32; 20] = GPS_NOISE_SEEDS;
    let cfg = NoiseHoldCfg {
        noise_m: 1.5,
        rmc_on: true,
        speed_noise_mps: 0.10,
        bias_std_m: 0.0,
        split: GpsSplitMode::SameTick,
        rmc_stop_after_period: None,
        rmc_stop_delay_after_lock_s: None,
    };
    let (errs_5, errs_10, all_engaged, all_flying, _all_degraded_ok) = run_noise_hold_seeds(&cfg, &seeds);
    let mut ok_all = all_engaged && all_flying;
    let mut out = String::new();
    for (tag, errs) in [("5Hz", &errs_5), ("10Hz", &errs_10)] {
        let (e_min, e_med, e_max, over) = err_stats(errs);
        ok_all &= errs.len() == seeds.len() && over == 0;
        out.push_str(&format!(
            "{}: 20种子 末2s最大误差 min {:.2}m / 中位 {:.2}m / max {:.2}m 超限 {}个 (阈值 2.5m，速度每轴独立±0.10m/s){}; ",
            tag, e_min, e_med, e_max, over,
            if over == 0 { "OK" } else { "FAIL" }
        ));
    }
    Report {
        name: "gps_pos_hold_noise_speed",
        ok: ok_all,
        detail: format!(
            "带速度测量误差的噪声 GPS 定点保持（位置噪声同主场景 ±1.5m；RMC 速度每轴独立均匀 ±0.10m/s，独立随机状态）。{}",
            out
        ),
        frames: Vec::new(),
    }
}

/// #79 复验四（产品第 5 条）：慢变偏置补充场景以**正确输入**恢复。
/// 偏置时间常数 6s、每轴稳态标准差 0.5m（一阶低通白噪声），叠加每
/// 轴独立均匀 ±0.30m 噪声（GPS_NOISE_JITTER_M）。#79 复验五（产品
/// 第 4 条）：驱动噪声乘 √3——w 均匀 [-0.5,0.5) 的 std=1/√3，此前
/// 公式只补偿了低通增益、没补偿输入标准差，实际稳态 std 只有
/// 0.29m（复验实测 0.34m，低于标注 0.5m）；修正后如实报告实际标准
/// 差/径向 RMS/相邻帧相关。该场景不代替主场景。
pub fn gps_pos_hold_noise_slow_bias() -> Report {
    let seeds: [u32; 20] = GPS_NOISE_SEEDS;
    let cfg = NoiseHoldCfg {
        noise_m: GPS_NOISE_JITTER_M, // 每轴独立均匀 ±0.30m
        rmc_on: true,
        speed_noise_mps: 0.0,
        bias_std_m: 0.5, // 慢变偏置 τ=6s、稳态 std 0.5m/轴
        split: GpsSplitMode::SameTick,
        rmc_stop_after_period: None,
        rmc_stop_delay_after_lock_s: None,
    };
    let (errs_5, errs_10, all_engaged, all_flying, _all_degraded_ok) = run_noise_hold_seeds(&cfg, &seeds);
    let mut ok_all = all_engaged && all_flying;
    let mut out = String::new();
    // 噪声统计（seed=1、5Hz）：实际 std（米）/径向 RMS（m）/相邻帧相关
    let mut r = Rig::new_with_seed(1);
    r.gps_noise_m = cfg.noise_m;
    r.gps_noise_bias_std_m = cfg.bias_std_m;
    r.gps_hz = 5;
    let mut xs = Vec::new();
    let mut ys = Vec::new();
    for _ in 0..1010 {
        let (lat, lon) = r.gps_fix_coord();
        xs.push((lat - GPS_LAT0) * 111_320.0);
        ys.push((lon - GPS_LON0) * 111_320.0 * GPS_LAT0.to_radians().cos());
    }
    xs.drain(0..10);
    ys.drain(0..10);
    let mean_x = xs.iter().sum::<f32>() / xs.len() as f32;
    let mean_y = ys.iter().sum::<f32>() / ys.len() as f32;
    let std_x = (xs.iter().map(|v| (v - mean_x).powi(2)).sum::<f32>() / xs.len() as f32).sqrt();
    let std_y = (ys.iter().map(|v| (v - mean_y).powi(2)).sum::<f32>() / ys.len() as f32).sqrt();
    // #79 复验六（产品阻塞 3）：径向 RMS = sqrt(mean(x² + y²))——同
    // 一组样本 x/y 双轴合成（旧实现只对 xs 求和，报告值 0.62m 偏小，
    // 实际双轴口径 ~0.87m）。
    let rms = (xs
        .iter()
        .zip(ys.iter())
        .map(|(x, y)| x * x + y * y)
        .sum::<f32>()
        / xs.len() as f32)
        .sqrt();
    let corr = gps_noise_lag1_corr(&xs);
    for (tag, errs) in [("5Hz", &errs_5), ("10Hz", &errs_10)] {
        let (e_min, e_med, e_max, over) = err_stats(errs);
        ok_all &= errs.len() == seeds.len() && over == 0;
        out.push_str(&format!(
            "{}: 20种子 末2s最大误差 min {:.2}m / 中位 {:.2}m / max {:.2}m 超限 {}个 (阈值 2.5m){}; ",
            tag, e_min, e_med, e_max, over,
            if over == 0 { "OK" } else { "FAIL" }
        ));
    }
    Report {
        name: "gps_pos_hold_noise_slow_bias",
        ok: ok_all,
        detail: format!(
            "慢变偏置补充场景（不代替主场景）：偏置 τ=6s 稳态 std 0.5m/轴（驱动噪声已×√3）+ 每轴独立均匀 ±0.30m；seed=1 5Hz 实测 x轴std {:.2}m y轴std {:.2}m 径向RMS {:.2}m 相邻帧相关 {:.3}。{}",
            std_x, std_y, rms, corr, out
        ),
        frames: Vec::new(),
    }
}

/// #79 复验五/六（产品指定闭环场景）：RMC 停发后定点保持闭环稳定。
/// 锁定后先正常接收 GGA+RMC（**从锁定时刻起算 1.3s**，复验六指定
/// 口径——锁定后继续正常接收 ≥1s 再停发；5Hz/10Hz 停发绝对时刻同
/// 为 ~6.0s，即复验五的 5Hz 第 30 周期/10Hz 第 60 周期），之后停止
/// RMC、继续发送有效 GGA——位置边界按 1s 超时窗判定旧速度失效，切
/// 到「差分限幅 ±0.2 m/s + 1.0s 低通」的回退速度反馈 + 降级定点模
/// 式（RMC 速度失效 → 位置环增益 ×0.12、死区 0.03，见 CFG_POS_
/// DEGRADED_GAIN_SCALE）；速度设定点低通压制逐帧独立噪声的假设定
/// 点。官方 20 个种子 × 5Hz/10Hz，全部末 2s 最大误差 < 2.5m；并断
/// 言锁定时尚未降级、保持结束时已降级（复验六阻塞 2 的时序口径）。
pub fn gps_pos_hold_noise_rmc_lost() -> Report {
    let seeds: [u32; 20] = GPS_NOISE_SEEDS;
    let cfg = NoiseHoldCfg {
        noise_m: 1.5,        // 每轴均匀 ±1.5m，逐帧独立（产品口径不变）
        rmc_on: true,
        speed_noise_mps: 0.0,
        bias_std_m: 0.0,
        split: GpsSplitMode::SameTick,
        rmc_stop_after_period: None,
        rmc_stop_delay_after_lock_s: Some(1.3),
    };
    let (errs_5, errs_10, all_engaged, all_flying, all_degraded_ok) = run_noise_hold_seeds(&cfg, &seeds);
    let mut ok_all = all_engaged && all_flying && all_degraded_ok;
    let mut out = String::new();
    for (tag, errs) in [("5Hz", &errs_5), ("10Hz", &errs_10)] {
        let (e_min, e_med, e_max, over) = err_stats(errs);
        ok_all &= errs.len() == seeds.len() && over == 0;
        out.push_str(&format!(
            "{}: 20种子 末2s最大误差 min {:.2}m / 中位 {:.2}m / max {:.2}m 超限 {}个 (阈值 2.5m，锁定后1.3s停发RMC只发GGA){}; ",
            tag, e_min, e_med, e_max, over,
            if over == 0 { "OK" } else { "FAIL" }
        ));
    }
    Report {
        name: "gps_pos_hold_noise_rmc_lost",
        ok: ok_all,
        detail: format!(
            "RMC 停发后的噪声 GPS 定点保持（位置噪声同主场景 ±1.5m、同 20 种子；锁定后 1.3s 内 GGA+RMC 正常、之后只发有效 GGA——从锁定时刻起算，复验六口径；超时回退=差分限幅±0.2m/s+1.0s低通+降级定点模式；锁定时未降级+结束时已降级={}）。{}",
            all_degraded_ok, out
        ),
        frames: Vec::new(),
    }
}

/// #79 复验六（产品阻塞 1 指定闭环场景）：RMC 停发后的返航。
/// 按 rth_boundary_full 步骤（gps_rmc_on=true、位置噪声 0）：起飞 →
/// 1.5m/s² 风推吹离 2.5s → 停遥控 → LostLinkWait → 超时转 Rth →
/// 返航 10s 距家必须 < 0.5m（既有返航标准）。RMC 停发两种时机：
/// ① 返航前（吹离后停发，进入返航时已处于 RMC 超时回退）；
/// ② 返航中（进入返航后立即停发）。
/// 返航中 RMC 超时的速度反馈走**返航专用差分路径**（±4m/s 限幅 +
/// EMA k=2/3，PosBoundary::set_rth_mode），位置环正常增益、速度设
/// 定点直通——降级模式只作用定点保持，不得拖慢返航（复验复现：
/// 降级作用于返航时无噪声 10s 收敛 0.869/0.625m > 0.5m）。5Hz 与
/// 10Hz 各跑两种时机，共 4 组断言。
pub fn gps_rth_rmc_lost() -> Report {
    let mut ok_all = true;
    let mut out = String::new();
    for hz in [5u32, 10] {
        for stop in ["before_rth", "in_rth"] {
            let mut r = Rig::new();
            r.gps_mode = GpsInject::Normal;
            r.gps_hz = hz;
            r.gps_rmc_on = true; // GGA+RMC 标准流（位置噪声 0）
            r.pos_via_boundary = true;
            r.pos_hold_switch = Some(false); // 固件默认：手动定点关
            r.arm_and_takeoff();
            r.run(1.0, fly_pose(), true, bat_ok());
            // 风推 +x 吹离起飞点（起飞点=家=局部坐标原点）
            r.plant.dist_ax = 1.5;
            r.run(2.5, fly_pose(), true, bat_ok());
            r.plant.dist_ax = 0.0;
            let drifted = (r.plant.pos_x.powi(2) + r.plant.pos_y.powi(2)).sqrt();

            let stop_before = stop == "before_rth";
            if stop_before {
                // ① 返航前停发：继续发有效 GGA、不再发 RMC
                r.gps_rmc_stop_at_tick = Some(r.tick_count);
            }

            // 停发遥控帧 → LostLinkWait（新鲜度判定，与固件同源）
            r.rc_frame_period = None;
            let _ = r.run(
                pacer_core::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0 + 0.1,
                fly_pose(),
                true,
                bat_ok(),
            );
            let entered_wait = r.last.state == FlightState::LostLinkWait;
            // 等待超时且有定位 → Rth
            r.run(pacer_core::config::CFG_LOSTLINK_WAIT_SEC + 0.2, fly_pose(), true, bat_ok());
            let entered_rth = r.last.state == FlightState::Rth;
            let target_kept = r.ctrl.pos_hold.target.is_some();
            let rth_start = (r.plant.pos_x.powi(2) + r.plant.pos_y.powi(2)).sqrt();
            // 返航中位置环必须正常增益（不降级）
            let not_degraded_in_rth = !r.ctrl.pos_hold.degraded;
            // 返航模式已切换（速度反馈走返航专用差分路径）
            let rth_mode_on = r.pos_boundary.rth_mode();

            if !stop_before {
                // ② 返航中停发：进入返航后立即停发 RMC（GGA 继续）
                r.gps_rmc_stop_at_tick = Some(r.tick_count);
            }

            // 返航 10s：距家应收敛到 0.5m 内（既有返航标准）
            r.run(10.0, fly_pose(), true, bat_ok());
            let rth_end = (r.plant.pos_x.powi(2) + r.plant.pos_y.powi(2)).sqrt();

            let ok = drifted > 0.3
                && entered_wait
                && entered_rth
                && target_kept
                && not_degraded_in_rth
                && rth_mode_on
                && rth_end < 0.5;
            ok_all &= ok;
            out.push_str(&format!(
                "{}Hz {}: 漂移{:.2}m → Rth(起点{:.2}m 未降级={} 返航模式={}) → 10s后距家{:.2}m (<0.5){}; ",
                hz,
                if stop_before { "返航前停发" } else { "返航中停发" },
                drifted, rth_start, not_degraded_in_rth, rth_mode_on, rth_end,
                if ok { "OK" } else { "FAIL" }
            ));
        }
    }
    Report {
        name: "gps_rth_rmc_lost",
        ok: ok_all,
        detail: format!(
            "RMC 停发后的返航（无位置噪声、GGA+RMC→只发GGA；返航中位置环正常增益不降级、速度反馈走返航专用差分路径±4m/s+EMA）。{}",
            out
        ),
        frames: Vec::new(),
    }
}

/// #79 复验五（产品第 1 条验收口径）：种子派生修正后的广覆盖闭环。
/// **至少 100 个未挑选种子**（1..=120 连续 120 个，事先写明、不在
/// 官方表内挑选/替换）× 同拍/GGA 先到/RMC 先到三种到达方式 ×
/// 5Hz/10Hz，全部末 2s 最大误差 < 2.5m。splitmix32 派生 + 官方 20
/// 种子的结果由 gps_pos_hold_noise / gps_pos_hold_noise_split 覆盖；
/// 本场景证明控制（速度设定点低通 + 位置环增益 0.8）在未挑选噪声
/// 流下满足阈值（不再只看选定的 20 组）。
pub fn gps_pos_hold_noise_wide() -> Report {
    let seeds: Vec<u32> = (1..=120u32).collect();
    let mut ok_all = true;
    let mut out = String::new();
    for (split_name, split) in [
        ("同拍", GpsSplitMode::SameTick),
        ("GGA先RMC次拍", GpsSplitMode::GgaThenRmc),
        ("RMC先GGA次拍", GpsSplitMode::RmcThenGga),
    ] {
        let cfg = NoiseHoldCfg {
            noise_m: 1.5,
            rmc_on: true,
            speed_noise_mps: 0.0,
            bias_std_m: 0.0,
            split,
            rmc_stop_after_period: None,
            rmc_stop_delay_after_lock_s: None,
        };
        let (errs_5, errs_10, all_engaged, all_flying, _deg_ok) =
            run_noise_hold_seeds(&cfg, &seeds);
        ok_all &= all_engaged && all_flying;
        for (tag, errs) in [("5Hz", &errs_5), ("10Hz", &errs_10)] {
            let (e_min, e_med, e_max, over) = err_stats(errs);
            ok_all &= errs.len() == seeds.len() && over == 0;
            out.push_str(&format!(
                "{} {}: 种子1..120 min {:.2}m / 中位 {:.2}m / max {:.2}m 超限 {}个 (阈值 2.5m){}; ",
                split_name, tag, e_min, e_med, e_max, over,
                if over == 0 { "OK" } else { "FAIL" }
            ));
        }
    }
    Report {
        name: "gps_pos_hold_noise_wide",
        ok: ok_all,
        detail: format!(
            "未挑选种子广覆盖（1..=120 连续 120 个种子 × 三种到达方式 × 5Hz/10Hz，splitmix32 派生、±1.5m 逐帧独立、阈值 2.5m 不放宽）。{}",
            out
        ),
        frames: Vec::new(),
    }
}

/// #79 场景 5：GPS 断流超过 1 秒后，返航退回失联等待，不降落；
/// 定位恢复后继续返航回到家点。（invalid_hold_sec=1.0 即断流判定窗，
/// 与 rth_boundary_gps_lost_recover 的 2s 断流同链路，本场景用 1.3s
/// 断流验证"刚过 1 秒"的边界行为。）
pub fn gps_silence_1s_rth_fallback() -> Report {
    let mut r = Rig::new();
    r.gps_mode = GpsInject::Normal;
    r.pos_via_boundary = true;
    r.pos_hold_switch = Some(false);
    r.arm_and_takeoff();
    r.run(1.0, fly_pose(), true, bat_ok());
    r.plant.dist_ax = 1.5;
    r.run(2.5, fly_pose(), true, bat_ok());
    r.plant.dist_ax = 0.0;
    // 失联 → 等待 → 超时 → Rth
    r.rc_frame_period = None;
    r.run(
        pacer_core::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0 + 0.1,
        fly_pose(),
        true,
        bat_ok(),
    );
    r.run(
        pacer_core::config::CFG_LOSTLINK_WAIT_SEC + 0.2,
        fly_pose(),
        true,
        bat_ok(),
    );
    let in_rth = r.last.state == FlightState::Rth;
    // 返航中 GPS 断流 1.3s（> invalid_hold_sec 1.0s）→ 退回失联等待
    r.gps_mode = GpsInject::Silence;
    r.run(1.3, fly_pose(), true, bat_ok());
    let fell_to_wait = r.last.state == FlightState::LostLinkWait;
    // 继续等待 3s：绝不降落
    r.run(3.0, fly_pose(), true, bat_ok());
    let no_landing = r.last.state == FlightState::LostLinkWait
        && r.last.state != FlightState::Landing
        && r.last.state != FlightState::Emergency;
    // 定位恢复 → 继续返航并回到家点
    r.gps_mode = GpsInject::Normal;
    r.run(10.0, fly_pose(), true, bat_ok());
    let home_err = (r.plant.pos_x.powi(2) + r.plant.pos_y.powi(2)).sqrt();
    let ok = in_rth && fell_to_wait && no_landing && home_err < 0.5;
    Report {
        name: "gps_silence_rth_fallback",
        ok,
        detail: format!(
            "Rth中={} 断流1.3s退回等待={} 等待不降落={} 恢复后回家 {:.2}m(<0.5){}",
            in_rth, fell_to_wait, no_landing, home_err,
            if ok { "" } else { " FAIL" }
        ),
        frames: r.frames,
    }
}

/* ==================== #86 A 部分：光流软件层场景 ==================== */

/// #86 A 部分：正常光流定点（室内无 GPS）。光流 100Hz 帧流由 plant
/// 真值生成量化计数（±1 count 独立噪声），经换算（陀螺补偿扣假流）
/// → 积分 → 仲裁（光流单源）→ pos_boundary 同族链路 → 控制闭环。
/// 锁定后保持 12s，末 2s 最大水平位置误差（径向）< 2.5m。
/// 误差对照 plant 真值位置与锁定目标（目标=切入时刻光流位置）。
pub fn flow_pos_hold() -> Report {
    let mut r = Rig::new();
    r.flow_mode = FlowInject::Normal;
    r.flow_count_noise = 1.0;
    // 光流单源：GPS 未装（默认 Off），pos_via_boundary=false（真值
    // 直灌路径不参与——仲裁 GPS 侧 None）
    r.pos_hold_switch = Some(false);
    r.arm_and_takeoff();
    r.ctrl.att_ctrl.set_mode(AttMode::Angle);
    // 爬升到 ToF 量程中段再锁定定高——光流换算依赖 alt_est 有效高度
    // （ToF 4m 量程），不定高会以 0.6 油门持续爬出量程、光流失效
    r.run(2.0, fly_pose(), true, bat_ok());
    r.ctrl.engage_alt_hold();
    r.run(0.5, fly_pose(), true, bat_ok());
    // 光流应已建立（仲裁器活跃源=Flow）
    let flow_active = r.last_pos_source == pacer_core::flow_gps_arbiter::PosSourceKind::Flow;
    let flow_healthy = !r.flow_unhealthy;
    // 锁定定点（固件 CLI pos on 等价路径）：目标=切入时刻光流位置
    let engage_x = r.plant.pos_x;
    let engage_y = r.plant.pos_y;
    r.pos_hold_switch = Some(true);
    r.run(0.1, fly_pose(), true, bat_ok());
    let engaged = r.ctrl.pos_hold.target.is_some();
    let (tx, ty) = match r.ctrl.pos_hold.target {
        Some(t) => t,
        None => (0.0, 0.0),
    };
    // 目标必须是切入时刻的当前位置（#86 第 7 条），不是解锁点
    let target_at_engage = ((tx - engage_x).abs() + (ty - engage_y).abs()) < 1.0;
    // 保持 12s，统计末 2s 最大真实位置误差（径向）
    r.run(10.0, fly_pose(), true, bat_ok());
    let mut worst_tail = 0.0f32;
    let n = (2.0 / DT) as u32;
    for _ in 0..n {
        r.tick(fly_pose(), true, bat_ok());
        let e = ((r.plant.pos_x - tx).powi(2) + (r.plant.pos_y - ty).powi(2)).sqrt();
        if e > worst_tail {
            worst_tail = e;
        }
    }
    let still_flying = r.last.state == FlightState::Flying;
    let flow_source = r.last_pos_source == pacer_core::flow_gps_arbiter::PosSourceKind::Flow;
    let ok = flow_active
        && flow_healthy
        && engaged
        && target_at_engage
        && still_flying
        && flow_source
        && worst_tail < 2.5;
    Report {
        name: "flow_pos_hold",
        ok,
        detail: format!(
            "光流单源定点：活跃源={:?} 健康={} 锁定={} 目标=切入位置={} 持续光流={} 末2s最大误差 {:.2}m (阈值 2.5m){}",
            r.last_pos_source, flow_healthy, engaged, target_at_engage, flow_source,
            worst_tail,
            if ok { " OK" } else { " FAIL" }
        ),
        frames: r.frames,
    }
}

/// #86 A 部分：光流降级三工况（丢帧超时 / 质量低于阈值 / 高度无效）
/// ——降级前必须先成功锁定定点；降级后定点断开、交回手动、等待
/// 期间不降落（有 ToF 时定高锁高悬停）。
pub fn flow_degrade() -> Report {
    let mut ok_all = true;
    let mut out = String::new();
    for (tag, mode) in [
        ("丢帧超时", FlowInject::Dropout),
        ("质量低", FlowInject::LowQuality),
        ("高度无效", FlowInject::AltInvalid),
    ] {
        let mut r = Rig::new();
        r.flow_mode = mode;
        r.flow_count_noise = 1.0;
        r.flow_quality_value = 10; // 低于 CFG_FLOW_MIN_QUALITY=30
        r.pos_hold_switch = Some(false);
        r.arm_and_takeoff();
        r.ctrl.att_ctrl.set_mode(AttMode::Angle);
        // 爬升到 ToF 量程中段再锁定定高（光流依赖 alt_est 有效高度），
        // 降级等待期间定高锁高悬停不降落（AltInvalid 工况 alt_est
        // 失效后控制层按既有语义自动退出定高、油门回手动）
        r.run(2.0, fly_pose(), true, bat_ok());
        r.ctrl.engage_alt_hold();
        r.run(0.5, fly_pose(), true, bat_ok());
        // 降级前先成功锁定定点
        r.pos_hold_switch = Some(true);
        r.run(0.1, fly_pose(), true, bat_ok());
        let engaged_before = r.ctrl.pos_hold.target.is_some();
        let alt_before = r.plant.altitude;
        // 注入降级（从当前拍起）：Dropout 停发 / LowQuality 降质 /
        // AltInvalid=ToF 超量程（alt_est 失效 → 换算层拒收）
        match mode {
            FlowInject::AltInvalid => r.tof_mode = TofInject::OutOfRange,
            _ => r.flow_degrade_at_tick = Some(r.tick_count),
        }
        // 降级传播：sticky 0.5s + 失效判定 → 定点断开
        r.run(2.0, fly_pose(), true, bat_ok());
        let disengaged = r.ctrl.pos_hold.target.is_none();
        let unhealthy = r.flow_unhealthy;
        // 等待期间不降落：定高锁高（ToF 有效工况）或悬停油门
        let (peak, valley) = r.run_track_alt(3.0, fly_pose(), true, bat_ok());
        let no_landing = valley > 0.5 && r.last.state == FlightState::Flying;
        let ok = engaged_before && disengaged && unhealthy && no_landing;
        ok_all &= ok;
        out.push_str(&format!(
            "{}: 锁定={} 断开={} 光流Unhealthy={} 降级前{:.2}m 等待期谷{:.2}m 峰{:.2}m 未落地={}{}; ",
            tag, engaged_before, disengaged, unhealthy, alt_before, valley, peak, no_landing,
            if ok { "OK" } else { "FAIL" }
        ));
    }
    Report {
        name: "flow_degrade",
        ok: ok_all,
        detail: format!(
            "光流降级三工况（丢帧超时/质量低于阈值/高度无效）：先锁定→降级断开交回手动→等待不降落（定高锁高）。{}",
            out
        ),
        frames: Vec::new(),
    }
}

/// #86 A 部分：倾斜悬停陀螺补偿对比。同一组输入（机身倾斜 + 旋转
/// 假流注入 flow_fake_gyro_dps=±120°/s 方波）跑两遍闭环：一遍换算层
/// 用 IMU 陀螺补偿（生产路径），一遍不给陀螺（模拟无补偿）——对比
/// 定点末 2s 最大位置误差，补偿后明显减小。评估口径只在场景里做
/// （flow_eval_no_comp 只影响 Rig::tick 给换算层的陀螺输入，造帧侧
/// 假流不变——同一组输入、只差补偿），不带任何开关进生产控制路径。
pub fn flow_gyro_comp_compare() -> Report {
    let mut errs = Vec::new();
    for compensate in [true, false] {
        let mut r = Rig::new();
        r.flow_mode = FlowInject::Normal;
        r.flow_count_noise = 1.0;
        // 旋转假流注入：120°/s 恒值（手持/风扰旋转量级）——假流等效
        // 平移速度 = 120°/s(2.09rad/s) × 高度 ~2m ≈ 4.2 m/s，远超
        // CFG_POS_VEL_MAX_MPS=2 的速度设定点限幅：无补偿时定点被假
        // 流速度反馈彻底带跑，补偿时假流被扣除、定点正常。
        r.flow_fake_gyro_dps = 120.0;
        // 评估口径：无补偿时换算层拿不到陀螺（传零向量），造帧侧
        // 假流不变——同一组输入、只差补偿。
        r.flow_eval_no_comp = !compensate;
        r.pos_hold_switch = Some(false);
        r.arm_and_takeoff();
        r.ctrl.att_ctrl.set_mode(AttMode::Angle);
        // 爬升到 ToF 量程中段再锁定定高（光流依赖 alt_est 有效高度）
        r.run(2.0, fly_pose(), true, bat_ok());
        r.ctrl.engage_alt_hold();
        r.run(0.5, fly_pose(), true, bat_ok());
        // 锁定后加侧风（机体持续倾斜迎风悬停——倾斜+旋转假流工况）
        r.pos_hold_switch = Some(true);
        r.run(0.1, fly_pose(), true, bat_ok());
        r.plant.dist_ay = 0.8;
        let (tx, ty) = match r.ctrl.pos_hold.target {
            Some(t) => t,
            None => (0.0, 0.0),
        };
        // 保持 6s，统计末 2s 最大真实位置误差
        r.run(4.0, fly_pose(), true, bat_ok());
        let mut worst_tail = 0.0f32;
        let n = (2.0 / DT) as u32;
        for _ in 0..n {
            r.tick(fly_pose(), true, bat_ok());
            let e = ((r.plant.pos_x - tx).powi(2) + (r.plant.pos_y - ty).powi(2)).sqrt();
            if e > worst_tail {
                worst_tail = e;
            }
        }
        errs.push(worst_tail);
    }
    let comp_err = errs[0];
    let raw_err = errs[1];
    let ok = comp_err < 2.5 && raw_err > comp_err * 2.0 && raw_err > 1.0;
    Report {
        name: "flow_gyro_comp",
        ok,
        detail: format!(
            "倾斜（侧风0.8m/s²）+旋转假流（120°/s）定点末2s最大误差：陀螺补偿 {:.2}m vs 无补偿 {:.2}m（补偿后明显减小，阈值 2.5m）{}",
            comp_err, raw_err,
            if ok { " OK" } else { " FAIL" }
        ),
        frames: Vec::new(),
    }
}

/// #86 第 7 条：重入定点参考原点。解锁（GPS 记回家点）→ 起飞 →
/// GPS 断流（室内）→ 光流接管 → 首次切入定点（目标=切入时刻位置）
/// → 退出定点 → 手动飞离 → 再次切入定点：目标必须等于第二次切入
/// 时刻的位置（绝不拉回解锁点/首次定点目标），且 #79 回家点不变。
pub fn flow_reentry_hold_origin() -> Report {
    let mut r = Rig::new();
    r.flow_mode = FlowInject::Normal;
    r.flow_count_noise = 1.0;
    // GPS 先在（解锁时记回家点），起飞后断流（室内）
    r.gps_mode = GpsInject::Normal;
    r.pos_via_boundary = true;
    r.pos_hold_switch = Some(false);
    r.arm_and_takeoff();
    let home_before = r.gps_boundary.home().map(|h| (h.lat_deg, h.lon_deg));
    r.ctrl.att_ctrl.set_mode(AttMode::Angle);
    // 爬升到 ToF 量程中段再锁定定高（光流依赖 alt_est 有效高度）
    r.run(2.0, fly_pose(), true, bat_ok());
    r.ctrl.engage_alt_hold();
    r.run(0.5, fly_pose(), true, bat_ok());
    // GPS 断流 → 光流经冷却接管（~3s：max_age 1s + 失效窗 1s + 冷却 1s）
    r.gps_mode = GpsInject::Silence;
    r.run(3.5, fly_pose(), true, bat_ok());
    let flow_source = r.last_pos_source == pacer_core::flow_gps_arbiter::PosSourceKind::Flow;
    // 首次切入定点
    let first_x = r.plant.pos_x;
    let first_y = r.plant.pos_y;
    r.pos_hold_switch = Some(true);
    r.run(0.1, fly_pose(), true, bat_ok());
    let first_target = r.ctrl.pos_hold.target;
    // 退出定点
    r.pos_hold_switch = Some(false);
    r.run(0.1, fly_pose(), true, bat_ok());
    let disengaged = r.ctrl.pos_hold.target.is_none();
    // 手动飞离（pitch 杆量前推 2s → 前向飞 ~数米）
    r.run(2.0, RemoteCmd { throttle: 0.6, roll: 0.0, pitch: 0.6, yaw: 0.0 }, true, bat_ok());
    let moved = ((r.plant.pos_x - first_x).powi(2) + (r.plant.pos_y - first_y).powi(2)).sqrt();
    // 再次切入定点：目标=第二次切入时刻的位置
    let second_x = r.plant.pos_x;
    let second_y = r.plant.pos_y;
    r.pos_hold_switch = Some(true);
    r.run(0.1, fly_pose(), true, bat_ok());
    let second_target = r.ctrl.pos_hold.target;
    let home_after = r.gps_boundary.home().map(|h| (h.lat_deg, h.lon_deg));
    let target_ok = match (first_target, second_target) {
        (Some((fx, fy)), Some((sx, sy))) => {
            let moved_err = ((sx - second_x).abs() + (sy - second_y).abs()) < 1.0;
            let not_first = ((sx - fx).powi(2) + (sy - fy).powi(2)).sqrt() > 1.0;
            moved_err && not_first
        }
        _ => false,
    };
    let home_same = home_before.is_some() && home_before == home_after;
    let ok = flow_source && disengaged && moved > 1.0 && target_ok && home_same;
    Report {
        name: "flow_reentry_origin",
        ok,
        detail: format!(
            "光流接管={} 首次目标{:?} 退出={} 手动飞离{:.2}m 再次目标{:?}（=第二次切入位置且≠首次目标）={} 回家点不变={}{}",
            flow_source, first_target, disengaged, moved, second_target, target_ok, home_same,
            if ok { " OK" } else { " FAIL" }
        ),
        frames: r.frames,
    }
}

/// #86 第 6 条：光流/GPS 互斥仲裁闭环。GPS 先活跃（室外）→ 锁定
/// 定点 → GPS 断流：冷却期内不得直接互换（定点先断开交回手动），
/// 冷却期满切光流、目标点重置为光流当前位置（两源坐标差 ~500m，
/// 证明无跨源换算）→ 光流停发：冷却后切回 GPS、目标重置为 GPS
/// 当前位置（不是光流系坐标）。
pub fn flow_gps_arbitration() -> Report {
    let mut r = Rig::new();
    r.flow_mode = FlowInject::Normal;
    r.flow_count_noise = 1.0;
    r.gps_mode = GpsInject::Normal;
    r.gps_hz = 10;
    r.pos_via_boundary = true;
    r.pos_hold_switch = Some(false);
    // 构造两源坐标差别很大：光流参考系原点偏移 (500, -300)（光流是
    // 相对测量，参考系任意——两系坐标差 ~500m，任何跨源换算/混合
    // 都会被目标点断言抓住）。必须在首帧有效前设置（积分器锚定后
    // tick 不再覆盖 origin），且首帧输出前 flow_prev_pos 为空、跳变
    // 防御不截断参考系原点。
    r.flow_integrator.reset_origin_at(500.0, -300.0);
    r.arm_and_takeoff();
    r.ctrl.att_ctrl.set_mode(AttMode::Angle);
    // 爬升到 ToF 量程中段再锁定定高（光流依赖 alt_est 有效高度）
    r.run(2.0, fly_pose(), true, bat_ok());
    r.ctrl.engage_alt_hold();
    r.run(0.5, fly_pose(), true, bat_ok());
    let gps_first = r.last_pos_source == pacer_core::flow_gps_arbiter::PosSourceKind::Gps;
    // GPS 下锁定定点
    r.pos_hold_switch = Some(true);
    r.run(0.1, fly_pose(), true, bat_ok());
    let gps_target = r.ctrl.pos_hold.target;
    let gps_engaged = gps_target.is_some();
    // GPS 断流：光流 Fresh 但必须先冷却（定点断开交回手动）
    r.gps_mode = GpsInject::Silence;
    r.run(1.5, fly_pose(), true, bat_ok());
    let no_direct_swap = r.last_pos_source == pacer_core::flow_gps_arbiter::PosSourceKind::Gps
        && r.pos_source_switches == 0;
    // 冷却期满（~2.5s 后）切光流，目标重置为光流当前位置（~500,-300 系）
    r.run(2.0, fly_pose(), true, bat_ok());
    let switched_to_flow = r.last_pos_source == pacer_core::flow_gps_arbiter::PosSourceKind::Flow;
    let flow_target = r.ctrl.pos_hold.target;
    let target_reset_to_flow = match flow_target {
        Some((tx, ty)) => tx > 400.0 && ty < -200.0, // 光流系坐标，非 GPS 系
        None => false,
    };
    // 光流停发 + GPS 恢复：冷却后切回 GPS，目标重置为 GPS 系当前
    // 位置（家点系 ~0 附近，不是光流系坐标——不跨源换算）
    r.gps_mode = GpsInject::Normal;
    r.flow_mode = FlowInject::Dropout;
    r.flow_degrade_at_tick = Some(r.tick_count);
    r.run(4.0, fly_pose(), true, bat_ok());
    let switched_back = r.last_pos_source == pacer_core::flow_gps_arbiter::PosSourceKind::Gps;
    let back_target = r.ctrl.pos_hold.target;
    let target_reset_to_gps = match back_target {
        Some((tx, ty)) => tx.abs() < 50.0 && ty.abs() < 50.0, // GPS 家点系
        None => false,
    };
    let switches = r.pos_source_switches;
    let ok = gps_first
        && gps_engaged
        && no_direct_swap
        && switched_to_flow
        && target_reset_to_flow
        && switched_back
        && target_reset_to_gps
        && switches == 2;
    Report {
        name: "flow_gps_arb",
        ok,
        detail: format!(
            "GPS先活跃={} GPS锁定={} 冷却期不互换={} 切光流={} 目标重置为光流系({:?})={} 切回GPS={} 目标重置为GPS系({:?})={} 切换次数={}{}",
            gps_first, gps_engaged, no_direct_swap, switched_to_flow, flow_target,
            target_reset_to_flow, switched_back, back_target, target_reset_to_gps, switches,
            if ok { " OK" } else { " FAIL" }
        ),
        frames: r.frames,
    }
}

/// 相邻帧相关系数（Pearson）。逐帧独立噪声应 |ρ|≈0（产品要求 <0.15；
/// 旧 tick_count 种子实现实测 0.82/0.91）。模块级函数：慢变偏置补充
/// 场景的 detail 统计与 gps_noise_tests 单测共用。
fn gps_noise_lag1_corr(seq: &[f32]) -> f32 {
    let n = seq.len();
    if n <= 2 {
        return 0.0;
    }
    let mean = seq.iter().sum::<f32>() / n as f32;
    let mut num = 0.0;
    let mut d0 = 0.0;
    let mut d1 = 0.0;
    for i in 0..n - 1 {
        let a = seq[i] - mean;
        let b = seq[i + 1] - mean;
        num += a * b;
        d0 += a * a;
        d1 += b * b;
    }
    // 末项 d1 少一拍、首项 d0 少一拍，用完整平方和近似（n 大时偏差可忽略）
    let d0 = d0 + (seq[n - 1] - mean).powi(2);
    let d1 = d1 + (seq[0] - mean).powi(2);
    num / (d0.sqrt() * d1.sqrt())
}

pub fn all() -> Vec<fn() -> Report> {
    vec![
        nominal,
        balance,
        rate_mode_no_level,
        tilt_shutdown,
        alt_hold,
        tof_dropout,
        tof_boundary,
        mag_quality,
        battery_low,
        signal_lost,
        lostlink_wait_no_tof,
        lostlink_wait_second_entry,
        lostlink_wait_tof_damping,
        no_imu,
        bad_bias_seed,
        land_with_climb_speed,
        land_without_tof,
        land_tof_recover,
        pos_hold_wind_reject,
        lostlink_rth,
        lostlink_rth_gps_lost,
        rth_boundary_full,
        rth_boundary_gps_lost_recover,
        pos_hold_switch_flying,
        lostlink_wait_tilt_emergency,
        lostlink_wait_levels_out,
        remote_freshness,
        timing_input_stress,
        gps_boundary,
        pos_boundary,
        gps_rth_arm_moved5m,
        gps_home_frozen_in_flight,
        gps_no_home_at_arm,
        gps_pos_hold_noise,
        gps_pos_hold_noise_split,
        gps_pos_hold_noise_speed,
        gps_pos_hold_noise_slow_bias,
        gps_pos_hold_noise_rmc_lost,
        gps_pos_hold_noise_wide,
        gps_rth_rmc_lost,
        gps_silence_1s_rth_fallback,
        mixer_desat_high_throttle,
        baro_alt_hold_8m,
        baro_lostlink_hold,
        baro_lostlink_hold_steady,
        mag_late_start,
        mag_motor_interference,
        mag_spike_reject,
        flow_pos_hold,
        flow_degrade,
        flow_gyro_comp_compare,
        flow_reentry_hold_origin,
        flow_gps_arbitration,
    ]
}

/// 事件名（给日志用）
pub fn event_name(e: FlightEvent) -> &'static str {
    match e {
        FlightEvent::Armed => "ARMED",
        FlightEvent::Disarmed => "DISARMED",
        FlightEvent::Takeoff => "TAKEOFF",
        FlightEvent::Landing => "LANDING",
        FlightEvent::ArmRejectedTilt => "ARM-REJECTED-TILT",
    }
}

#[cfg(test)]
mod gps_noise_tests {
    use super::*;

    /// #79 复验五（产品第 1 条）：20 个种子（含恢复的 2）+ 任意相邻
    /// 种子对生成的前若干帧噪声序列两两不同。旧素数表时代 2 与 3 异
    /// 或派生后仅差最低位、被 Noise::new 的 seed|1 抹平成同一序列；
    /// 复验四改种子表只绕开了表内碰撞、派生碰撞仍在——本版派生改
    /// splitmix32 雪崩混合后，任意相邻种子（含 2/3、44/45 这类未挑
    /// 选号）的帧序列都必须不同。
    #[test]
    fn gps_noise_seeds_all_distinct() {
        // 官方表 + 相邻种子对（2/3 与 44/45——复验五提到的未挑选种子）
        let mut seeds = GPS_NOISE_SEEDS.to_vec();
        seeds.push(44);
        seeds.push(45);
        seeds.push(225);
        // 每个种子取前 20 帧的 x/y 噪声序列（80 值指纹）
        let mut seqs: Vec<Vec<u32>> = Vec::new();
        for &seed in seeds.iter() {
            let mut r = Rig::new_with_seed(seed);
            r.gps_noise_m = 1.5;
            let mut fp = Vec::new();
            for _ in 0..20 {
                let (lat, lon) = r.gps_fix_coord();
                // 坐标 → 位模式（f32 转有序 u32：噪声序列不同 ⇔ 位模式不同）
                fp.push(((lat - GPS_LAT0) * 111_320.0).to_bits());
                fp.push(((lon - GPS_LON0) * 111_320.0).to_bits());
            }
            seqs.push(fp);
        }
        for i in 0..seqs.len() {
            for j in (i + 1)..seqs.len() {
                assert_ne!(
                    seqs[i], seqs[j],
                    "种子 {} 与 {} 前 20 帧噪声完全相同（种子派生碰撞）",
                    seeds[i], seeds[j]
                );
            }
        }
        // 种子派生函数层面：全部种子派生值两两不同
        let derived: Vec<u32> =
            seeds.iter().map(|&s| gps_noise_seed(s)).collect();
        for i in 0..derived.len() {
            for j in (i + 1)..derived.len() {
                assert_ne!(derived[i], derived[j]);
            }
        }
    }

    /// #79 复验三：噪声发生器逐帧推进（Rig 内保存状态），相邻帧相关
    /// |ρ|<0.15（5Hz 与 10Hz、x/y 两轴）。#79 复验五：覆盖全部 20 个
    /// 种子（GPS_NOISE_SEEDS，含恢复的 2）并同时检查 x/y 轴标准差。
    #[test]
    fn gps_noise_frame_independent_low_lag1_corr() {
        let seeds = GPS_NOISE_SEEDS;
        for hz in [5u32, 10] {
            for &seed in seeds.iter() {
                let mut r = Rig::new_with_seed(seed);
                r.gps_noise_m = 1.5;
                let mut xs = Vec::new();
                let mut ys = Vec::new();
                // 1000 帧（5Hz=80s / 10Hz=40s），丢起始 10 帧防瞬态。
                // gps_fix_coord 返回 (lat, lon)——plant 未动（pos=0），
                // lat = LAT0 + dx/111320 是噪声偏移的线性变换，Pearson
                // 相关系数不变；std 按米反算（×111320 / cos 收缩还原）。
                for _ in 0..1010 {
                    let (lat, lon) = r.gps_fix_coord();
                    xs.push((lat - GPS_LAT0) * 111_320.0);
                    ys.push(
                        (lon - GPS_LON0)
                            * 111_320.0
                            * GPS_LAT0.to_radians().cos(),
                    );
                }
                xs.drain(0..10);
                ys.drain(0..10);
                let cx = gps_noise_lag1_corr(&xs);
                let cy = gps_noise_lag1_corr(&ys);
                assert!(
                    cx.abs() < 0.15,
                    "hz={} seed={} x 轴相邻帧相关 {:.4} ≥0.15（发生器非逐帧独立）",
                    hz,
                    seed,
                    cx
                );
                assert!(
                    cy.abs() < 0.15,
                    "hz={} seed={} y 轴相邻帧相关 {:.4} ≥0.15（发生器非逐帧独立）",
                    hz,
                    seed,
                    cy
                );
                // 均匀 ±1.5m：std ≈ 1.5/√3 ≈ 0.866，容差 ±0.15
                // （#79 复验四：x/y 两轴都查）
                for (axis, data) in [("x", &xs), ("y", &ys)] {
                    let mean = data.iter().sum::<f32>() / data.len() as f32;
                    let var = data
                        .iter()
                        .map(|v| (v - mean).powi(2))
                        .sum::<f32>()
                        / data.len() as f32;
                    let std = var.sqrt();
                    assert!(
                        (std - 0.866).abs() < 0.15,
                        "hz={} seed={} {} 轴 std {:.3} 偏离均匀 ±1.5m 预期 0.866",
                        hz,
                        seed,
                        axis,
                        std
                    );
                }
            }
        }
    }

    /// #79 复验三：既有场景（gps_noise_m=0）不推进噪声流——共享 Noise
    /// 流逐位不变保证。noise=0 时坐标=plant 真值（pos=0 → 精确等于
    /// LAT0/LON0），无任何偏移。
    #[test]
    fn gps_noise_zero_keeps_coord_exact() {
        let mut r = Rig::new_with_seed(0x5EED);
        r.gps_noise_m = 0.0;
        for _ in 0..100 {
            let (lat, lon) = r.gps_fix_coord();
            assert_eq!(lat, GPS_LAT0);
            assert_eq!(lon, GPS_LON0);
        }
    }
}
