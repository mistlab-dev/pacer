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
/// 螺旋桨推力一阶滞后时间常数（s）：电调 + 电机转速建立的延迟
pub const MOTOR_TAU: f32 = 0.04;
/// 竖直气动阻尼系数（1/s）：机体上下运动时的叶尖/机身气动阻力。
/// 没有它带初速度的垂直运动会永不衰减（降落切入时爬升速度原样保持）。
pub const VZ_DAMPING: f32 = 1.5;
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
    /// 电机实际推力（一阶滞后后的值）
    pub motors: [f32; 4],
    /// 外部竖直加速度（m/s²）—— 阵风、被人托一把，靠加速度计能看见
    pub dist_az: f32,
    /// 上一拍竖直方向线加速度（m/s²，向上为正），用来给加速度计回灌
    pub az_lin: f32,
}

impl Plant {
    pub fn new() -> Self {
        Plant::default()
    }

    /// 约定姿态（用于在对角处给模型一个初始倾斜）
    pub fn set_attitude(&mut self, roll: f32, pitch: f32) {
        self.roll = roll;
        self.pitch = pitch;
        self.roll_rate = 0.0;
        self.pitch_rate = 0.0;
    }

    /// 走一步：输入四路归一化推力
    pub fn step(&mut self, motors: &[f32; 4], dt: f32) {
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

        /* 高度：平均推力越过悬停点才上升 */
        let avg: f32 = self.motors.iter().sum::<f32>() / 4.0;
        let acc = (avg - HOVER_THRUST) * THRUST_ACCEL + self.dist_az
            /* 竖直气动阻尼：-k·vz，方向与速度相反（爬升削弱推力、下沉补一点） */
            - VZ_DAMPING * self.vz;
        self.az_lin = acc;
        self.vz += acc * dt;
        self.altitude += self.vz * dt;
        if self.altitude <= 0.0 {
            self.altitude = 0.0;
            if self.vz < 0.0 {
                self.vz = 0.0;
            }
            self.az_lin = 0.0;
        }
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

/// 按机体当前姿态合成一帧 IMU 数据（加速度计 + 陀螺仪）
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
    let gyro = pacer_core::Vec3::new(
        plant.roll_rate + 0.1 * noise.next_f32(),
        plant.pitch_rate + 0.1 * noise.next_f32(),
        plant.yaw_rate + 0.1 * noise.next_f32(),
    );
    let accel = pacer_core::Vec3::new(
        accel.x + 0.05 * noise.next_f32(),
        accel.y + 0.05 * noise.next_f32(),
        accel.z + 0.05 * noise.next_f32(),
    );

    pacer_core::ImuSample {
        accel,
        gyro,
        mag: pacer_core::Vec3::ZERO,
        temperature: 25.0,
        timestamp_us: t_us,
    }
}