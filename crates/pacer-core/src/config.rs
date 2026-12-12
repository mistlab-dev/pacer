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
/// 无信号超时自动降落
pub const CFG_NO_SIGNAL_TIMEOUT_SEC: f32 = 0.5;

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
