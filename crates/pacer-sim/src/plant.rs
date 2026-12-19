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
        if self.mag_inj == MagInject::Off {
            return pacer_core::Vec3::ZERO;
        }
        use pacer_core::math_util::deg2rad;
        let (r, p, y) = (
            deg2rad(self.roll),
            deg2rad(self.pitch),
            deg2rad(self.yaw),
        );
        let (sr, cr) = (r.sin(), r.cos());
        let (sp, cp) = (p.sin(), p.cos());
        let (sy, cy) = (y.sin(), y.cos());
        // Rx(−r)·Ry(−p)·Rz(−y)·(X, 0, −Z)
        let a = MAG_WORLD_X * cy * cp + MAG_WORLD_Z * sp;
        let b = -MAG_WORLD_X * sy;
        let c = MAG_WORLD_X * cy * sp - MAG_WORLD_Z * cp;
        let mx_b = a;
        let my_b = b * cr + c * sr;
        let mz_b = -b * sr + c * cr;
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

    fn next_u32(&mut self) -> u32 {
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
    let base = plant.mag_body();
    match plant.mag_inj {
        MagInject::Off => pacer_core::Vec3::ZERO,
        MagInject::Normal => pacer_core::Vec3::new(
            base.x + jit as f32,
            base.y - jit as f32,
            base.z + jit as f32,
        ),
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