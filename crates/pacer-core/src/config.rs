//! PACER 全局运行时配置 — 四旋翼无人机 (STM32H743)
//!
//! 数值与硬件实测对齐，不得随意改动。
//! 改动前确认对应引脚、时钟与器件手册。

#![allow(dead_code)]

/// SYS_CLOCK_HZ — HSI+PLL 256MHz, APB 64MHz
pub const SYS_CLOCK_HZ: u32 = 256_000_000;

/* ==================== IMU ==================== */

/// ICM20948 AD0=0
pub const CFG_IMU_I2C_ADDR: u8 = 0x68;
pub const CFG_IMU_SAMPLE_HZ: u16 = 400;
/// ±8g
pub const CFG_IMU_ACCEL_RANGE_G: i32 = 8;
/// ±1000°/s
pub const CFG_IMU_GYRO_RANGE_DPS: i32 = 1000;

/* ==================== 控制频率 ==================== */

pub const CFG_CONTROL_HZ: u32 = 400;
pub const CFG_CONTROL_DT: f32 = 1.0 / CFG_CONTROL_HZ as f32;
pub const CFG_CONTROL_INTERVAL_US: u32 = 1_000_000 / CFG_CONTROL_HZ;

/// 控制拍计数 → 毫秒（issue #8 新鲜度时间源，固件/仿真共用同一换算）。
///
/// 注意不能写 `tick * (CFG_CONTROL_INTERVAL_US / 1000)`：
/// 控制间隔 2500μs，整数预除 2500/1000=2 会把每拍截成 2ms（真值 2.5ms），
/// 新鲜度窗口 500ms 会被拉长成 625ms 实际时长。
/// 正确做法是先乘后除（tick*2500/1000 = tick*5/2），中间量放 u64：
/// u32 下 tick*2500 在 tick ≈ 1.7e6（约 71 分钟）就会溢出，
/// u64 覆盖到毫秒值本身回绕（u32 ms ≈ 49.7 天），与既有
/// last_rx_ms / time_boot_ms 的 u32 回绕语义一致。
pub fn ticks_to_ms(tick: u32) -> u32 {
    ((tick as u64 * CFG_CONTROL_INTERVAL_US as u64) / 1000) as u32
}

/* ==================== 电机 PWM (硬件 Timer) ==================== */

/// ESC 输出 50Hz, 1000~2000μs 脉宽
/// Timer 时钟 = 128MHz (PCLK2 64MHz × 2), 预分频 128-1 → 1MHz, ARR 20000-1 → 50Hz
pub const CFG_ESC_PWM_FREQ_HZ: u32 = 50;
pub const CFG_ESC_PWM_PRESCALER: u32 = 127;
pub const CFG_ESC_PWM_PERIOD: u32 = 20_000;
pub const CFG_ESC_PULSE_MIN: u16 = 1000;
pub const CFG_ESC_PULSE_MAX: u16 = 2000;
pub const CFG_ESC_PULSE_ARM: u16 = 1000;
pub const CFG_ESC_PULSE_NEUTRAL: u16 = 1500;

/// 通道分配: TIM1 CH1=FL(PA8), CH2=FR(PE11), CH3=RL(PE13), CH4=RR(PE14)

/* ==================== 姿态控制 PID ==================== */

pub const CFG_QUAD_ROLL_RATE_KP: f32 = 0.40;
pub const CFG_QUAD_ROLL_RATE_KI: f32 = 0.05;
pub const CFG_QUAD_ROLL_RATE_KD: f32 = 0.01;

pub const CFG_QUAD_PITCH_RATE_KP: f32 = 0.40;
pub const CFG_QUAD_PITCH_RATE_KI: f32 = 0.05;
pub const CFG_QUAD_PITCH_RATE_KD: f32 = 0.01;

pub const CFG_QUAD_YAW_RATE_KP: f32 = 0.30;
pub const CFG_QUAD_YAW_RATE_KI: f32 = 0.02;
pub const CFG_QUAD_YAW_RATE_KD: f32 = 0.00;

pub const CFG_QUAD_ROLL_ANGLE_KP: f32 = 4.0;
pub const CFG_QUAD_ROLL_ANGLE_KI: f32 = 0.0;
pub const CFG_QUAD_ROLL_ANGLE_KD: f32 = 0.0;

pub const CFG_QUAD_PITCH_ANGLE_KP: f32 = 4.0;
pub const CFG_QUAD_PITCH_ANGLE_KI: f32 = 0.0;
pub const CFG_QUAD_PITCH_ANGLE_KD: f32 = 0.0;

/* ==================== 运动限制 ==================== */

/// 自稳模式最大倾斜角 (度)
pub const CFG_QUAD_MAX_ANGLE: f32 = 30.0;
pub const CFG_QUAD_MAX_ROLL_RATE: f32 = 360.0;
pub const CFG_QUAD_MAX_PITCH_RATE: f32 = 360.0;
pub const CFG_QUAD_MAX_YAW_RATE: f32 = 200.0;
/// 超过此角度急停 (度)
pub const CFG_QUAD_MAX_TILT_EMERGENCY: f32 = 60.0;

/* ==================== 混控 ==================== */

pub const CFG_MIXER_THROTTLE_MIN: f32 = 0.05;
pub const CFG_MIXER_THROTTLE_MAX: f32 = 1.0;
pub const CFG_MIXER_HOVER: f32 = 0.50;

/* ==================== 遥控 (UART) ==================== */

/// USART3 (PD8 TX / PD9 RX), 19 字节帧 v2 协议, 115200
pub const CFG_REMOTE_UART_BAUD: u32 = 115_200;
pub const CFG_REMOTE_TIMEOUT_SEC: f32 = 0.5;

/* ==================== 调试串口 (CLI / printf) ==================== */

/// USART1 (PA9/PA10), 板载 CH347 UART0; 115200
pub const CFG_DEBUG_UART_BAUD: u32 = 115_200;

/* ==================== 功能开关 ==================== */

/// 1=Madgwick, 0=互补滤波
pub const CFG_USE_MADGWICK: bool = true;
/// 联调模式；IMU+遥控验证通过后改 false 启飞控
pub const CFG_UART_PLAIN_DEBUG: bool = true;
pub const CFG_IMU_DEBUG: bool = true;
pub const CFG_IMU_DEBUG_HZ: u32 = 10;
pub const CFG_REMOTE_DEBUG: bool = true;
pub const CFG_REMOTE_DEBUG_HZ: u32 = 10;

/* ==================== 飞行阶段 ==================== */

pub const CFG_TAKEOFF_THROTTLE: f32 = 0.55;
pub const CFG_HOVER_THROTTLE: f32 = 0.50;
/// 悬停油门可调范围：与参数表 `thr.hover`（PARAM_TABLE）区间一致。
/// #43 三审：`config set hover_thr` 的接受范围以此为准（原 0.0~1.0
/// 会接受参数表拒绝的值——内存已改、落盘失败、下次上电回退）。
pub const CFG_HOVER_THROTTLE_MIN: f32 = 0.20;
pub const CFG_HOVER_THROTTLE_MAX: f32 = 0.80;
/// 起飞油门爬升率 (/s)
pub const CFG_TAKEOFF_RAMP_RATE: f32 = 0.3;
/// 降落油门下降率 (/s) —— ToF 失效时开环降级路径的油门递减率
pub const CFG_LANDING_DESCENT_RATE: f32 = 0.15;
pub const CFG_LANDING_THROTTLE_MIN: f32 = 0.05;
/// 切入自动降落时的起始油门下限：低于此值第一拍可能空中断电误判触地
pub const CFG_LAND_START_THROTTLE_MIN: f32 = 0.30;
/// 降落超时兜底：Landing 持续超过此值强制 disarm（参照 BF failsafe
/// 超时强制 disarm 思路，防 ToF 永不恢复时怠速悬置耗电/桨持续转动）
pub const CFG_LAND_TIMEOUT_SEC: f32 = 30.0;
/// 开环降级降落的切入刹车偏置：起始油门在"当前油门 clamp [下限,悬停]"
/// 基础上再减此值，使切入瞬间产生有界向下加速度（对应 PX4 crash
/// landing 的恒减速思路），否则 plant 带爬升切入时悬停油门=零加速度、
/// 既有 vz 原样保持，冲高不可控。闭环路径无此问题（速度 PI 消化 vz）。
pub const CFG_LAND_BRAKE_OFFSET: f32 = 0.10;
/// 闭环降落的速度设定点（m/s）——对标 PX4 MPC_LAND_SPEED
pub const CFG_LAND_RATE_MPS: f32 = 0.5;
pub const CFG_HOVER_MAX_DRIFT_DEG: f32 = 15.0;
pub const CFG_PREFLIGHT_LEVEL_DEG: f32 = 10.0;

/* ==================== 安全 ==================== */

/// 摇杆解锁窗口
pub const CFG_ARM_STICK_TIMEOUT_SEC: f32 = 3.0;
/// 遥控新鲜度观察窗口（#8 观测用；#23 起也用于判定"遥控帧已停"）。
/// 注意：这不是失联后"等待多久再动作"的产品时长——该时长 Tian 尚未
/// 确定，不得把 0.5s 当作等待时长使用（见 #15）。
pub const CFG_NO_SIGNAL_TIMEOUT_SEC: f32 = 0.5;

/// #15：失联后先保持等待（悬停）的时长——**暂定值，Tian 尚未拍板**。
/// 语义：遥控帧停止（#23 新鲜度判定）进入 LostLinkWait 后，超过此时长
/// 仍联系不上才转入返航（RTH）。等待期内遥控恢复随时交回 Flying。
/// Tian 定了之后只改这一个常数。
pub const CFG_LOSTLINK_WAIT_SEC: f32 = 5.0;

/// #43 四审（c-wind）：无高度反馈的失联等待——**盲竖直速度伺服**。
/// 三审的"a_vert 阈值探索"被验收证伪：停止阈值意味着稳态恒定欠推力
/// （有阻尼时匀速掉高落地），下探限幅又消不掉巡航期积累的爬升速度
/// （关阻尼实测爬到 40.17m）。四审真解：起飞瞬间是可观测锚点
/// （地面 vz=0），从起飞起对 a_vert 低通积分得到盲竖直速度估计
/// （BlindVz，altitude.rs），等待期做**速度伺服**——油门 PI 驱动
/// 盲 vz → 0。匀速爬/匀速降在单拍 a 上不可观测，但盲 vz 把"历史
/// 加速度"都记着，匀速≠失忆。零偏导致的估计漂移由伺服积分项吸收
/// （油门修正改变真实 a → 盲 vz 跟随，闭环负反馈天然压住漂移）。
/// 阻尼开/关都收敛到悬停：不爬升也不持续掉高。
/// 不编造高度读数：只用 IMU 竖直加速度。
/// PI 增益（油门/(m/s)、油门/((m/s)·s)）：速度误差 1 m/s → 修正
/// 0.35 油门 + 积分渐进消稳态误差。时间常数 ~3s（0.35 油门 ≈
/// 0.7·2g=6.9 m/s² 加速度，刹车 1 m/s 爬升 <0.2s，伺服主导极点
/// K·THRUST_ACCEL≈6.9 1/s 偏快，积分防漂）。Ki 取 0.25：
/// 稳态（零偏漂移）由积分在 ~4s 内吃完，不快到振荡。
pub const CFG_NO_TOF_SERVO_KP: f32 = 0.35;
/// 伺服积分增益（见上）
pub const CFG_NO_TOF_SERVO_KI: f32 = 0.25;
/// #43 六审：无高度读数等待期刹停段时长（s）。此段盲 vz 仍有交接
/// 锚点、积分误差可忽略，用伺服把交接残余速度压到 0；超时后冻结
/// 油门转定油门开环（长积分不可用——噪声随机游走 σ∝√t）。
/// （已由 CFG_NO_TOF_BRAKE_MAX_SEC + SETTLED_TICKS 条件判据取代）
pub const CFG_NO_TOF_BRAKE_SEC: f32 = 2.0;
/// #43 六审：刹停收尾判据——盲 vz 连续这么多拍 |vz|<0.01 视为停稳
/// （400Hz 下 40 拍=0.1s）。固定时长刹车会在速度穿越零点附近随机
/// 冻结（实测关阻尼残速 −0.14m/s 被永久冻结 → 匀速吃掉高度）。
pub const CFG_NO_TOF_BRAKE_SETTLED_TICKS: u32 = 40;
/// #43 六审：刹停段最短时长（s）——交接时 vz≈0（已悬停）工况
/// settled 判据瞬间满足，I 项还没把油门误差修到位就冻结（实测
/// thr 偏 0.06 → a=+1.2m/s² 爬飞）。最短 3s 让 I 项完成油门微调。
pub const CFG_NO_TOF_BRAKE_MIN_SEC: f32 = 3.0;
/// #43 六审：settled 达成后的锁定确认窗（s）——等 I 项把油门误差
/// 收敛到位再冻结（过早冻结=带着未收敛 I 的中途值爬/坠）。
pub const CFG_NO_TOF_LOCK_CONFIRM_SEC: f32 = 1.0;
/// #43 六审：刹停段最长时长（s）兜底——初始残速大或盲估计失效时
/// 不无限刹（刹停失败也转定油门，至少不制造新的爬升）。
pub const CFG_NO_TOF_BRAKE_MAX_SEC: f32 = 15.0;

/// #15：返航水平位置控制的倾斜限角。返航是自动飞行，飞手不可见杆量，
/// 倾角上限比手动自稳更保守（与 CFG_POS_TILT_MAX_DEG 同级取小）。
pub const CFG_RTH_TILT_MAX_DEG: f32 = 20.0;

/* ==================== 摇杆姿势检测 ==================== */

pub const CFG_STICK_THROTTLE_LOW: f32 = 0.05;
pub const CFG_STICK_THROTTLE_HIGH: f32 = 0.30;
pub const CFG_STICK_THROTTLE_IDLE: f32 = 0.10;
pub const CFG_STICK_YAW_LEFT: f32 = -0.90;
pub const CFG_STICK_YAW_RIGHT: f32 = 0.90;
pub const CFG_STICK_PITCH_HALF: f32 = 0.70;
pub const CFG_STICK_EMG_CLEAR_MS: u32 = 2000;

/* ==================== 看门狗 ==================== */

/// IWDG 超时 500ms
pub const CFG_WATCHDOG_TIMEOUT_MS: u32 = 500;

/* ==================== 电池 ==================== */

/// 3S LiPo: 低压警告 (3.5V/cell), 严重低压 (3.2V/cell), 采样 10Hz
pub const CFG_BATTERY_WARNING_V: f32 = 10.5;
pub const CFG_BATTERY_CRITICAL_V: f32 = 9.6;
pub const CFG_BATTERY_SAMPLE_HZ: u32 = 10;

/* ==================== LED ==================== */

/// PE1 = 4*16+1
pub const CFG_LED_PIN: u8 = 65;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ticks_to_ms_is_real_milliseconds() {
        // 400Hz → 每拍 2.5ms：整数预除 (2500/1000=2) 会截成 2ms
        assert_eq!(ticks_to_ms(0), 0);
        assert_eq!(ticks_to_ms(1), 2); // 2.5ms 截断到 2ms（与 t*1000 取整一致）
        assert_eq!(ticks_to_ms(2), 5);
        assert_eq!(ticks_to_ms(100), 250); // 与仿真 Rig.t=0.25s 同值
        assert_eq!(ticks_to_ms(400), 1000);
    }

    #[test]
    fn ticks_to_ms_wraparound_safe() {
        // u32 中间量会在 tick≈1.7e6（约 71 分钟）溢出；u64 不应在此范围出错
        assert_eq!(ticks_to_ms(2_000_000), 5_000_000);
        // 毫秒计数在 u32 顶部回绕：tick*2500/1000 = tick*5/2
        // tick=1717986918 → 4294967295（u32::MAX），下一拍回绕
        let near = 1_717_986_918u32;
        assert_eq!(ticks_to_ms(near), u32::MAX);
        assert_eq!(ticks_to_ms(near + 1), 1); // 4294967297 截回 u32 → 1
        // 回绕附近差值比较（wrapping_sub）语义仍成立：相邻两拍差 2.5ms 截断
        let a = ticks_to_ms(near);
        let b = ticks_to_ms(near.wrapping_add(1));
        assert_eq!(b.wrapping_sub(a), 2);
    }
}
