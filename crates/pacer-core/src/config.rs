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

/// #43 三审（c-wind）：无高度反馈的失联等待——**油门-加速度平衡探索**。
/// 纯 IMU 工况下匀速爬升（推力=重力）不可由加速度观测，唯一可测的
/// 物理量是 a_vert 的符号。等待期若 a_vert 持续为正（推力仍在把机体
/// 向上推），以 CFG_NO_TOF_THR_TRIM_RATE_S 的步长收油门，直到 a_vert
/// 降到该阈值以下（推力明确低于重力，任何气动阻尼假设下爬升速度都
/// 必然在衰减）；之后保持。阻尼越大收敛越快，阻尼为 0 时最坏退化为
/// 缓慢下降——"不爬升"在两种模型下都成立，不依赖 plant 阻尼。
/// 步长刻意小（每秒收 2% 油门）：悬停油门估计误差通常在几个百分点内，
/// 避免把等待期变成大幅掉高。
pub const CFG_NO_TOF_THR_TRIM_RATE_S: f32 = 0.02;
/// a_vert 触发收油门的阈值（m/s²）：负值=推力低于重力的裕度。
/// 取小（-0.15）：它决定停止点的欠推力程度 = 稳态掉高速率
/// （vz ≈ 阈值/气动阻尼），取 -0.15 → 稳态掉高 ~0.15m/s；
/// 而爬升工况 a_vert>0 远高于阈值，不影响收油门过程。
pub const CFG_NO_TOF_TRIM_A_THR: f32 = -0.15;
/// #43 三审：无高度反馈时油门下探的**限幅**（相对起步值）。纯 IMU
/// 无法区分"匀速下降/悬停/匀速爬"（a_vert 都是 0），探索环会在匀速
/// 下降工况继续收油门（匀速下降时推力=重力，a 回到 0>阈值）——
/// 不限幅就是无限掉高。限幅后：不爬升保证不变，掉高速率有界
/// （推力≥悬停-限幅，稳态掉高 vz ≈ 限幅×THRUST_ACCEL/阻尼）。
/// 0.06 覆盖"起步悬停估计偏差 + a 阈值裕度"的典型量级。
pub const CFG_NO_TOF_THR_TRIM_MAX: f32 = 0.06;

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
