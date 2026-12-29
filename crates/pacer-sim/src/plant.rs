//! 四旋翼刚体模型（简化版）
//!
//! 只保留验证飞控逻辑需要的那部分动力学：三轴角运动 + 一维高度。
//! 螺旋桨气动、电池电压跌落、机体弹性等留在真机上验证，这里刻意做轻。
//!
//! 姿态角与机载滤波器保持同一套约定：
//!   roll  = atan2(ay, az)   —— 机体绕 x 轴，右滚为正
//!   pitch = atan2(-ax, |ay,az|)
//! 电机通道顺序与混控一致：FL / FR / RL / RR。

/// 单位推力差产生的角加速度（deg/s²）
pub const TORQUE_GAIN: f32 = 150.0;
/// 偏航力矩增益（比滚转弱，避免小差速就把机头甩飞）
pub const YAW_GAIN: f32 = 60.0;
/// 角速度阻尼系数（1/s），模拟气动阻尼
pub const ANGULAR_DAMPING: f32 = 3.0;
/// 混控 0.5 油门对应悬停
pub const HOVER_THRUST: f32 = 0.5;
/// 悬停时每 1.0 油门偏差对应的竖直加速度（m/s²）
pub const THRUST_ACCEL: f32 = 2.0 * 9.81;

/* 竖直气动阻尼（1/s）：悬停附近平移诱导气动力近似 -k·vz。量级取
 * 1.0/s（Betaflight/ArduPilot 垂直速度环整定惯用阻尼同量级）——
 * 补 plant 保真度缺口（2026-12-11 revert 教训：系数要有来源、独立
 * 提交验证），竖直方向不再是"无阻尼任何初速度永不衰减"的非物理模型。 */
pub const VERTICAL_DAMPING: f32 = 1.0;

/// 水平平移气动阻尼（1/s）：倾斜产生水平加速度，空气阻力使
/// 水平稳态速度有限。四旋翼平移阻尼时间常数典型 1~2s 量级，
/// 取 0.5/s → 时间常数 2s。【保真度说明】系数未经真机标定，
/// 仅供仿真对照，勿据此调真机参数。
pub const LINEAR_DAMPING: f32 = 0.5;
/// 螺旋桨推力一阶滞后时间常数（s）：电调 + 电机转速建立的延迟
pub const MOTOR_TAU: f32 = 0.04;
/// 重力
pub const G: f32 = 9.81;

#[derive(Debug, Clone, Copy, Default)]
pub struct Plant {
    /// 姿态角（度）
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
    /// 机体角速度（deg/s）
    pub roll_rate: f32,
    pub pitch_rate: f32,
    pub yaw_rate: f32,
    /// 高度（m）与竖直速度（m/s）
    pub altitude: f32,
    pub vz: f32,
    /// 外部扰动力矩（deg/s²）—— 风、撞击、手推
    pub dist_roll: f32,
    pub dist_pitch: f32,
    /// 电机实际推力（一阶滞后后的值）。#35：按上限 6 定长，四旋翼
    /// 动力学只看前 4 路。
    pub motors: [f32; pacer_core::mixer::MOTOR_CH_MAX],
    /// 外部竖直加速度（m/s²）—— 阵风、被人托一把，靠加速度计能看见
    pub dist_az: f32,
    /// 临时诊断（跑完删）：置 true 时 IMU 噪声为零
    pub noise_zero: bool,
    /// 上一拍竖直方向线加速度（m/s²，向上为正），用来给加速度计回灌
    pub az_lin: f32,
    /// 水平位置（m，世界系 NED 平面）与水平速度（m/s）——#17
    pub pos_x: f32,
    pub pos_y: f32,
    pub vx: f32,
    pub vy: f32,
    /// 外部水平扰动力（m/s²，世界系）—— 风，靠加速度计能看见
    pub dist_ax: f32,
    pub dist_ay: f32,
    /// #43 三审（c-wind 对照实验）：竖直气动阻尼开关。false=竖直无
    /// 阻尼（旧物理模型），证明无 ToF 等待不爬升来自控制层而非阻尼。
    pub v_damping_on: bool,
    /// 上一拍世界系水平线加速度（m/s²），给加速度计回灌
    pub a_horiz_x: f32,
    pub a_horiz_y: f32,
    /// #33：磁环境注入模式（模拟数据，不代表真机已接磁计）
    pub mag_inj: MagInject,
    /// #66：磁力计延迟上线（s）——仿真时间小于该值时 synth_mag 输出
    /// 全零（磁计尚未上电/未回数据），默认 0 = 不给延迟。
    /// 用于 mag_late_start 验证 #61 的"首次锚定用磁航向重设 Yaw"。
    pub mag_delay_s: f32,
    /// #66：世界系水平面内的恒定磁干扰矢量（µT）与相对世界地磁水平
    /// 分量（北向 +X）的偏转角（度，逆时针/东偏为正）。默认 0 = 无干扰。
    /// 用于生成 #62 所说的中度持续干扰（合成机体系模长 ~174 µT、倾斜
    /// 补偿后磁航向偏 ~30°）：mag_dist_ut=139、mag_dist_dir_deg=38.27
    /// 由这两个目标反推（见场景 mag_motor_interference 的 detail）。
    pub mag_dist_ut: f32,
    pub mag_dist_dir_deg: f32,
    /// #66：强磁尖峰注入 (N 拍周期, 尖峰模长 µT)，默认 None。每 N 拍
    /// 在机体 X 轴方向叠加一次该模长的矢量（合成后总模长 > 250 µT），
    /// 用于 mag_spike_reject 验证模长超软门限的硬拒收。
    pub mag_spike: Option<(u32, f32)>,
}

/// #33：磁环境注入模式。Normal=正常地磁（世界系 ~45µT，北向水平 +
/// 垂直向下分量，随姿态投影到机体系）；Interference=电机/电源强干扰
/// （正常地磁上叠加快速涨落的干扰矢量）；Bias=未校准硬铁偏置（恒定
/// 偏移把读数拉离真地磁）；Stuck=卡死（数据冻结在注入时刻的读数）；
/// Outlier=异常值（偶发单拍大幅跳变）；Off=无磁数据流（全零，与现网
/// 行为一致）。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum MagInject {
    /// 正常地磁
    Normal,
    /// 电机/电源强干扰
    Interference,
    /// 未校准硬铁偏置
    Bias,
    /// 卡死（数据冻结）
    Stuck,
    /// 偶发异常值
    Outlier,
    /// 无磁数据流（全零 = 现网默认）
    #[default]
    Off,
}

/// 世界系地磁参考（NED 平面近似）：水平北向 40 µT + 垂直向下 25 µT，
/// 合成 ~47 µT，在中国中纬度典型范围内。合成数据用，系数上板后按
/// 真机读数再调。
pub const MAG_WORLD_X: f32 = 40.0;
pub const MAG_WORLD_Z: f32 = 25.0;
/// AK09916 灵敏度（µT/LSB）：µT → LSB 换算，与 pacer-core
/// MagQualityConfig::ut_per_lsb 同源（ICM-20948 内置磁计数据手册值）。
pub const MAG_UT_PER_LSB: f32 = 0.15;

impl Plant {
    /// 世界系地磁 → 机体系磁通（LSB）。
    /// 变换与 synth_sample 的重力投影同一族（world→body 被动旋转，
    /// ZYX 欧拉角）：重力特定力 (0,0,G)_world 读出 (−G·sin p,
    /// G·sin r·cos p, G·cos r·cos p)，据此 T = Rx(−r)·Ry(−p)·Rz(−y)。
    /// 地磁世界矢量：水平北向 MAG_WORLD_X + 垂直向下 MAG_WORLD_Z
    /// （本仿真 z 轴向上，向下 = −z，故世界矢量 (X, 0, −Z)）。
    pub fn mag_body(&self) -> pacer_core::Vec3 {
        self.mag_body_with_dist(0.0, 0.0)
    }

    /// #66：带世界系水平恒定干扰的机体磁通（LSB）。
    /// `dist_ut`/`dist_dir_deg` 为 0 时与 `mag_body()` 完全等价（既有场景
    /// 输出不变）。干扰在世界系叠加到地磁矢量上：世界磁 = (X + dx, dy, −Z)，
    /// 其中 (dx, dy) = dist_ut·(cos θ, sin θ)（θ 相对北向水平分量方向）。
    /// 同一合成矢量的模长与倾斜补偿航向对任意姿态一致，因此干扰下的
    /// "模长 ~174 µT + 航向偏 ~30°"是两个世界系参数就能描述的确定几何。
    pub fn mag_body_with_dist(&self, dist_ut: f32, dist_dir_deg: f32) -> pacer_core::Vec3 {
        if self.mag_inj == MagInject::Off {
            return pacer_core::Vec3::ZERO;
        }
        use pacer_core::math_util::deg2rad;
        let (dx, dy) = if dist_ut != 0.0 {
            let th = deg2rad(dist_dir_deg);
            (dist_ut * th.cos(), dist_ut * th.sin())
        } else {
            (0.0, 0.0)
        };
        let (r, p, y) = (
            deg2rad(self.roll),
            deg2rad(self.pitch),
            deg2rad(self.yaw),
        );
        let (sr, cr) = (r.sin(), r.cos());
        let (sp, cp) = (p.sin(), p.cos());
        let (sy, cy) = (y.sin(), y.cos());
        // Rx(−r)·Ry(−p)·Rz(−y)·(X + dx, dy, −Z)
        // 先绕 z 转（yaw），再绕 y（pitch），最后绕 x（roll）：
        // 与 synth_sample 的重力投影同一族（world→body 被动旋转）。
        let xw = MAG_WORLD_X + dx;
        let u1 = cy * xw + sy * dy;
        let u2 = -sy * xw + cy * dy;
        let c = -MAG_WORLD_Z;
        let a = cp * u1 - sp * c;
        let tt = sp * u1 + cp * c;
        let mx_b = a;
        let my_b = u2 * cr + tt * sr;
        let mz_b = -u2 * sr + tt * cr;
        // µT → LSB（AK09916 灵敏度，见 MAG_UT_PER_LSB 注释）
        pacer_core::Vec3::new(
            mx_b / MAG_UT_PER_LSB,
            my_b / MAG_UT_PER_LSB,
            mz_b / MAG_UT_PER_LSB,
        )
    }
}

impl Plant {
    pub fn new() -> Self {
        let mut p = Plant::default();
        // #43 三审：竖直气动阻尼默认开（对照场景可关，见字段注释）
        p.v_damping_on = true;
        p
    }

    /// 约定姿态（用于在对角处给模型一个初始倾斜）
    pub fn set_attitude(&mut self, roll: f32, pitch: f32) {
        self.roll = roll;
        self.pitch = pitch;
        self.roll_rate = 0.0;
        self.pitch_rate = 0.0;
    }

    /// 走一步：输入归一化推力（#35：切片式输入，四旋翼用前 4 路）
    pub fn step(&mut self, motors: &[f32; pacer_core::mixer::MOTOR_CH_MAX], dt: f32) {
        /* 电机推力一阶滞后：没有这一步，控制输出会变成继电器式抖振 */
        let k = (dt / MOTOR_TAU).min(1.0);
        for i in 0..4 {
            self.motors[i] += (motors[i] - self.motors[i]) * k;
        }
        let t = &self.motors;

        /* 力矩：左右差 → 滚转，前后差 → 俯仰，对角差 → 偏航 */
        let roll_tq = ((t[0] + t[2]) - (t[1] + t[3])) * TORQUE_GAIN;
        let pitch_tq = ((t[2] + t[3]) - (t[0] + t[1])) * TORQUE_GAIN;
        let yaw_tq = ((t[1] + t[2]) - (t[0] + t[3])) * YAW_GAIN;

        self.roll_rate += (roll_tq + self.dist_roll) * dt;
        self.pitch_rate += (pitch_tq + self.dist_pitch) * dt;
        self.yaw_rate += yaw_tq * dt;

        /* 气动阻尼 */
        let d = (1.0 - ANGULAR_DAMPING * dt).max(0.0);
        self.roll_rate *= d;
        self.pitch_rate *= d;
        self.yaw_rate *= d;

        self.roll += self.roll_rate * dt;
        self.pitch += self.pitch_rate * dt;
        self.yaw += self.yaw_rate * dt;

        /* 高度：平均推力越过悬停点才上升（四旋翼取前 4 路） */
        let avg: f32 = self.motors[..4].iter().sum::<f32>() / 4.0;
        let acc = (avg - HOVER_THRUST) * THRUST_ACCEL + self.dist_az;
        self.vz += acc * dt;
        /* 竖直气动阻尼（VERTICAL_DAMPING 注释）。
         * #43 三审：v_damping_on=false = c-wind 对照实验工况（关阻尼、
         * 其余不变），用于证明无 ToF 等待不爬升来自控制层。
         * #43 四审：阻尼必须并入 az_lin——IMU 造数（synth_sample）回灌
         * 的是 az_lin，阻尼是真实竖直加速度的一部分；漏掉则 accel 计
         * 系统性多报 VERTICAL_DAMPING·vz，盲 vz 高估（c-wind 关阻尼对
         * 照实验成立与否不受影响，但阻尼开时控制层收到假加速度）。 */
        if self.v_damping_on {
            self.vz -= self.vz * VERTICAL_DAMPING * dt;
        }
        self.az_lin = acc - if self.v_damping_on {
            self.vz * VERTICAL_DAMPING / (1.0 - VERTICAL_DAMPING * dt).max(1e-6)
        } else {
            0.0
        };
        self.altitude += self.vz * dt;
        if self.altitude <= 0.0 {
            self.altitude = 0.0;
            if self.vz < 0.0 {
                self.vz = 0.0;
            }
            self.az_lin = 0.0;
        }

        /* 水平动力学 (#17)：总推力沿机体"上"方向，倾斜时水平分量
         * 驱动平移。投影形式与 synth_sample 的重力投影同构：
         *   机体上方向的世界系水平分量 = (−sin p, sin r·cos p)
         * 再按 yaw 旋转到世界 x/y。水平气动阻尼使稳态速度有限
         * （稳态 ≈ G·tan(tilt) / LINEAR_DAMPING）。 */
        use pacer_core::math_util::deg2rad;
        let total_a = acc + G; // 机体上方向总推力加速度（悬停=1g）
        let (r, p) = (deg2rad(self.roll), deg2rad(self.pitch));
        let tilt_x = -p.sin();
        let tilt_y = r.sin() * p.cos();
        let (s_ps, c_ps) = (self.yaw.sin(), self.yaw.cos());
        let ax_w = total_a * (tilt_x * c_ps - tilt_y * s_ps) + self.dist_ax;
        let ay_w = total_a * (tilt_x * s_ps + tilt_y * c_ps) + self.dist_ay;
        let damp = (1.0 - LINEAR_DAMPING * dt).max(0.0);
        self.vx = (self.vx + ax_w * dt) * damp;
        self.vy = (self.vy + ay_w * dt) * damp;
        self.a_horiz_x = ax_w;
        self.a_horiz_y = ay_w;
        self.pos_x += self.vx * dt;
        self.pos_y += self.vy * dt;
    }

    /// 模拟 ToF 测距：盲区 / 超量程返回 `None`，其余带 ±5mm 噪声
    pub fn tof_mm(&self, noise: &mut Noise) -> Option<u16> {
        let mm = self.altitude * 1000.0 + 5.0 * noise.next_f32();
        if mm < 40.0 || mm > 4000.0 {
            return None;
        }
        Some(mm as u16)
    }

    /// #78：模拟气压读数（Pa）——ISA 压高公式按真值高度合成，叠加
    /// ±2 Pa 量化噪声（真实气压计低空 ~0.25m 分辨率量级）。与芯片
    /// 无关：只合成物理量，不模拟任何具体器件。
    /// h = T0/L·(1 − (p/p0)^(1/k)) → p = p0·(1 − L·h/T0)^k。
    pub fn baro_pa(&self, noise: &mut Noise) -> f32 {
        use pacer_core::baro_boundary::{ISA_EXPONENT_INV, ISA_LAPSE_K_PER_M, ISA_P0_PA, ISA_T0_K};
        let h = self.altitude;
        let p = ISA_P0_PA * (1.0 - ISA_LAPSE_K_PER_M * h / ISA_T0_K).powf(1.0 / ISA_EXPONENT_INV);
        p + 2.0 * noise.next_f32()
    }
}

/// 确定性伪随机噪声源（LCG），保证每次仿真结果完全一致
#[derive(Debug, Clone, Copy)]
pub struct Noise {
    state: u32,
}

impl Noise {
    pub fn new(seed: u32) -> Self {
        Noise { state: seed | 1 }
    }

    /// 原始 32 位状态推进（pub：#79 GPS 噪声独立流取高 16 位用）
    pub fn next_u32(&mut self) -> u32 {
        self.state = self.state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        self.state
    }

    /// 均匀分布 [-1, 1)
    pub fn next_f32(&mut self) -> f32 {
        (self.next_u32() >> 8) as f32 / 8_388_608.0 - 1.0
    }
}

/// 按机体当前姿态合成一帧 IMU 数据（加速度计 + 陀螺仪 + 磁力计）
pub fn synth_sample(plant: &Plant, t_us: u64, noise: &mut Noise) -> pacer_core::ImuSample {
    use pacer_core::math_util::deg2rad;

    let r = deg2rad(plant.roll);
    let p = deg2rad(plant.pitch);
    // 加速度计静止时读到的是"上"方向重力在机体系的分量
    let mut accel = pacer_core::Vec3::new(
        -G * p.sin(),
        G * r.sin() * p.cos(),
        G * r.cos() * p.cos(),
    );
    // 真竖直加速度也会被读到：把 az_lin 沿"上"方向投到机体系
    accel.x += plant.az_lin * -p.sin();
    accel.y += plant.az_lin * r.sin() * p.cos();
    accel.z += plant.az_lin * r.cos() * p.cos();
    // 水平线加速度也会被读到（#17）：世界系 → 逆 yaw 转回机体系，
    // 与竖直分量回灌同一思路
    let (c_s, s_s) = (plant.yaw.cos(), plant.yaw.sin());
    let ah_x_b = plant.a_horiz_x * c_s + plant.a_horiz_y * s_s;
    let ah_y_b = -plant.a_horiz_x * s_s + plant.a_horiz_y * c_s;
    accel.x += ah_x_b;
    accel.y += ah_y_b;
    let gyro = pacer_core::Vec3::new(
        plant.roll_rate + if plant.noise_zero { 0.0 } else { 0.1 * noise.next_f32() },
        plant.pitch_rate + if plant.noise_zero { 0.0 } else { 0.1 * noise.next_f32() },
        plant.yaw_rate + if plant.noise_zero { 0.0 } else { 0.1 * noise.next_f32() },
    );
    let accel = pacer_core::Vec3::new(
        accel.x + if plant.noise_zero { 0.0 } else { 0.05 * noise.next_f32() },
        accel.y + if plant.noise_zero { 0.0 } else { 0.05 * noise.next_f32() },
        accel.z + if plant.noise_zero { 0.0 } else { 0.05 * noise.next_f32() },
    );

    pacer_core::ImuSample {
        accel,
        gyro,
        mag: synth_mag(plant, t_us, noise),
        temperature: 25.0,
        timestamp_us: t_us,
    }
}

/// #33：按注入模式合成一帧磁通（LSB）。Off=全零（无磁数据流，与
/// 现网一致）；其余模式基于机体系地磁真值加故障特征。合成数据仅供
/// 软件验证，不代表真机已接磁计（上板复核见 PR 说明）。
/// 除 Stuck（冻结）外，所有模式都带 ±1 LSB 传感器噪声抖动——真实
/// 磁计静止时也有量化噪声，无抖动的恒定值会被卡死检查判为 Stale。
pub fn synth_mag(plant: &Plant, t_us: u64, noise: &mut Noise) -> pacer_core::Vec3 {
    let tick = t_us / 2500;
    // 确定性 ±1 LSB 抖动（-1,0,1,0 循环）：不消耗共享 Noise 流，
    // 磁注入的开启/关闭不影响其他场景的噪声轨迹
    let jit = ((tick % 4) as i32) - 1;
    // #66：磁力计延迟上线——仿真时间小于 mag_delay_s 时全零（磁计
    // 尚未回数据，与 Off 的无数据流语义一致，不计拒绝）。
    // 比较用 µs 整数（f32 在 4e7 µs 量级步长已到 4µs，整数更稳）。
    if plant.mag_delay_s > 0.0 {
        let delay_us = (plant.mag_delay_s * 1e6) as u64;
        if t_us < delay_us {
            return pacer_core::Vec3::ZERO;
        }
    }
    let base = plant.mag_body();
    match plant.mag_inj {
        MagInject::Off => pacer_core::Vec3::ZERO,
        // #66 处理顺序：mag_body → 叠加恒定干扰 → 叠加尖峰 → ±1 LSB 抖动
        MagInject::Normal => {
            let mut m = plant.mag_body_with_dist(plant.mag_dist_ut, plant.mag_dist_dir_deg);
            if let Some((period, spike_ut)) = plant.mag_spike {
                if period > 0 && tick % (period as u64) == 0 {
                    // 机体 X 轴方向的强尖峰（µT → LSB）。合成模长 =
                    // sqrt(地磁² + 尖峰² + 2·地磁·尖峰·cos) 远大于软门限
                    m.x += spike_ut / MAG_UT_PER_LSB;
                }
            }
            pacer_core::Vec3::new(m.x + jit as f32, m.y - jit as f32, m.z + jit as f32)
        }
        MagInject::Interference => {
            // 电机/电源干扰：快变随机矢量叠加在真地磁上（LSB 级 ~±45µT
            // 摆动 + 模长扰动），特征是相邻拍大幅跳变
            let jx = 300.0 * noise.next_f32();
            let jy = 300.0 * noise.next_f32();
            let jz = 300.0 * noise.next_f32();
            pacer_core::Vec3::new(base.x + jx, base.y + jy, base.z + jz)
        }
        MagInject::Bias => {
            // 未校准硬铁偏置：恒定偏移（+500 LSB ≈ 75 µT 硬铁，典型
            // 未校准量级），方向不变、每拍都在
            pacer_core::Vec3::new(
                base.x + 500.0 + jit as f32,
                base.y - 200.0 - jit as f32,
                base.z + 300.0 + jit as f32,
            )
        }
        MagInject::Stuck => {
            // 卡死：数据冻结——真地磁随姿态变化但读数不再跟随。
            // 用固定值（注入时刻的地磁近似：水平 0、垂直向下分量冻结）
            pacer_core::Vec3::new(100.0, 50.0, 150.0)
        }
        MagInject::Outlier => {
            // 偶发异常值：按拍号伪随机挑 1/50 拍给一个大幅野值
            // （I2C 读错/位翻转特征），其余拍正常地磁
            if tick % 50 == 0 {
                pacer_core::Vec3::new(2000.0, -1500.0, 800.0)
            } else {
                pacer_core::Vec3::new(
                    base.x + jit as f32,
                    base.y - jit as f32,
                    base.z + jit as f32,
                )
            }
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use pacer_core::math_util::deg2rad;

    /// 合成磁通模长（µT）
    fn norm_ut(m: pacer_core::Vec3) -> f32 {
        (m.x * m.x + m.y * m.y + m.z * m.z).sqrt() * MAG_UT_PER_LSB
    }

    /// 倾斜补偿罗盘航向（度），与 pacer-core filter::mag_heading_deg 同公式
    fn heading_deg(roll: f32, pitch: f32, m: pacer_core::Vec3) -> f32 {
        let (r, p) = (deg2rad(roll), deg2rad(pitch));
        let (sr, cr) = (r.sin(), r.cos());
        let (sp, cp) = (p.sin(), p.cos());
        let mx2 = m.x * cp + m.y * sr * sp + m.z * cr * sp;
        let my2 = m.y * cr - m.z * sr;
        (-my2).atan2(mx2).to_degrees()
    }

    /// #66：默认参数下六种模式输出与改动前逐位一致。
    /// "改动前" = 只用原有 mag_body()（无干扰/无尖峰）+ 原有抖动序列与
    /// 各自模式的噪声特征，因此用同种子 Noise 两条流对照。
    #[test]
    fn default_params_keep_legacy_output() {
        for mode in [
            MagInject::Off,
            MagInject::Normal,
            MagInject::Interference,
            MagInject::Bias,
            MagInject::Stuck,
            MagInject::Outlier,
        ] {
            for (yaw, roll, pitch) in [(0.0, 0.0, 0.0), (90.0, 0.0, 0.0), (135.0, 5.0, -4.0)] {
                let mut plant = Plant::new();
                plant.yaw = yaw;
                plant.roll = roll;
                plant.pitch = pitch;
                plant.mag_inj = mode;
                // 两条同种子噪声流：一条喂 synth_mag，一条算期望值
                let mut n_got = Noise::new(0x5EED);
                let mut n_exp = Noise::new(0x5EED);
                let mut legacy_ok = true;
                for tick in 0..400u64 {
                    let t_us = tick * 2500;
                    let got = synth_mag(&plant, t_us, &mut n_got);
                    let jit = ((tick % 4) as i32) - 1;
                    let base = plant.mag_body_with_dist(0.0, 0.0);
                    let expected = match mode {
                        MagInject::Off => pacer_core::Vec3::ZERO,
                        MagInject::Normal => pacer_core::Vec3::new(
                            base.x + jit as f32,
                            base.y - jit as f32,
                            base.z + jit as f32,
                        ),
                        MagInject::Interference => {
                            let (jx, jy, jz) = (
                                300.0 * n_exp.next_f32(),
                                300.0 * n_exp.next_f32(),
                                300.0 * n_exp.next_f32(),
                            );
                            pacer_core::Vec3::new(base.x + jx, base.y + jy, base.z + jz)
                        }
                        MagInject::Bias => pacer_core::Vec3::new(
                            base.x + 500.0 + jit as f32,
                            base.y - 200.0 - jit as f32,
                            base.z + 300.0 + jit as f32,
                        ),
                        MagInject::Stuck => pacer_core::Vec3::new(100.0, 50.0, 150.0),
                        MagInject::Outlier => {
                            if tick % 50 == 0 {
                                pacer_core::Vec3::new(2000.0, -1500.0, 800.0)
                            } else {
                                pacer_core::Vec3::new(
                                    base.x + jit as f32,
                                    base.y - jit as f32,
                                    base.z + jit as f32,
                                )
                            }
                        }
                    };
                    let eq =
                        got.x == expected.x && got.y == expected.y && got.z == expected.z;
                    legacy_ok &= eq;
                }
                assert!(
                    legacy_ok,
                    "默认参数下 {:?} 模式输出应与改动前一致（yaw={yaw} roll={roll} pitch={pitch}）",
                    mode
                );
            }
        }
    }

    /// #66：mag_delay_s 生效——延迟期内全零（与 Off 的无数据流语义一致），
    /// 延迟结束后恢复正常地磁。
    #[test]
    fn mag_delay_blanks_until_elapsed() {
        let mut plant = Plant::new();
        plant.yaw = 90.0;
        plant.mag_inj = MagInject::Normal;
        plant.mag_delay_s = 1.2;
        let mut n = Noise::new(7);
        // 延迟期内（0 ~ 1.199s）：全零
        for t_us in (0..1_200_000u64).step_by(2500) {
            let m = synth_mag(&plant, t_us, &mut n);
            assert_eq!(
                (m.x, m.y, m.z),
                (0.0, 0.0, 0.0),
                "mag_delay_s=1.2 时 t={} µs 应输出全零",
                t_us
            );
        }
        // 延迟结束（≥1.2s）：恢复真实地磁（模长 ~47 µT）
        let m = synth_mag(&plant, 1_200_000, &mut n);
        let norm = norm_ut(m);
        assert!(
            (norm - 47.17).abs() < 1.0,
            "延迟结束后应恢复正常地磁模长 ~47 µT，实际 {} µT",
            norm
        );
        assert!(
            heading_deg(0.0, 0.0, m) > 85.0 && heading_deg(0.0, 0.0, m) < 95.0,
            "延迟结束后航向应约 90°，实际 {}°",
            heading_deg(0.0, 0.0, m)
        );
    }

    /// #66：默认 mag_delay_s=0 不产生延迟（第一拍就有数据）。
    #[test]
    fn mag_delay_default_zero_no_blank() {
        let mut plant = Plant::new();
        plant.mag_inj = MagInject::Normal;
        let mut n = Noise::new(7);
        let m = synth_mag(&plant, 0, &mut n);
        assert!(norm_ut(m) > 40.0, "默认无延迟，首拍应有地磁数据");
    }

    /// #66：恒定干扰下模长与航向偏转落在设定范围（模长 ~174 µT、
    /// 航向偏 ~30°），且对任意初始航向与小幅倾斜一致（世界系叠加）。
    #[test]
    fn mag_dist_gives_174ut_and_30deg_heading_offset() {
        let mut plant = Plant::new();
        plant.mag_inj = MagInject::Normal;
        plant.mag_dist_ut = 139.0;
        plant.mag_dist_dir_deg = 38.27;
        let mut n = Noise::new(7);
        for yaw in [0.0f32, 45.0, 90.0, 135.0, 180.0, -60.0] {
            for (roll, pitch) in [(0.0f32, 0.0f32), (2.0, 0.0), (0.0, -2.0), (1.5, 1.0)] {
                plant.yaw = yaw;
                plant.roll = roll;
                plant.pitch = pitch;
                let m = synth_mag(&plant, 4000, &mut n);
                let norm = norm_ut(m);
                assert!(
                    norm >= 165.0 && norm <= 185.0,
                    "干扰段模长应在 165–185 µT（议题口径 174 µT），实际 {} µT",
                    norm
                );
                let mut off = heading_deg(roll, pitch, m) - yaw;
                while off > 180.0 {
                    off -= 360.0;
                }
                while off < -180.0 {
                    off += 360.0;
                }
                assert!(
                    off.abs() >= 27.0 && off.abs() <= 33.0,
                    "倾斜补偿航向偏转应约 30°，实际 {}°（yaw={yaw} roll={roll} pitch={pitch}）",
                    off.abs()
                );
            }
        }
    }

    /// #66：强磁尖峰按拍周期叠加，尖峰拍模长 > 250 µT，其余拍为正常地磁。
    #[test]
    fn mag_spike_only_on_period_ticks() {
        let mut plant = Plant::new();
        plant.yaw = 90.0;
        plant.mag_inj = MagInject::Normal;
        plant.mag_spike = Some((10, 260.0));
        let mut n = Noise::new(7);
        // tick = t_us/2500：tick%10==0 的拍为尖峰拍
        let spike = synth_mag(&plant, 10 * 2500, &mut n);
        assert!(
            norm_ut(spike) > 250.0,
            "尖峰拍模长应 > 250 µT，实际 {} µT",
            norm_ut(spike)
        );
        let normal = synth_mag(&plant, 11 * 2500, &mut n);
        assert!(
            (norm_ut(normal) - 47.17).abs() < 1.0,
            "非尖峰拍应为正常地磁 ~47 µT，实际 {} µT",
            norm_ut(normal)
        );
    }
}
