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

/* ==================== ToF (VL53L1X, #77 选型) ==================== */

/// VL53L1X 默认 7 位地址 0x29（多颗同总线时 init 前 XSHUT 分时改址）
pub const CFG_TOF_I2C_ADDR: u8 = 0x29;
// #85 复验阻塞 2：XSHUT 引脚常量已删除——PB5 未确认（仓库/议题均无
// 确认记录，共同约束：不猜测尚未定型的引脚）。当前固件不用 XSHUT，
// 只靠 Vl53l1x::init() 内部软复位（SOFT_RESET 寄存器，不依赖 GPIO）。
// 引脚确认后把确认依据写进 PR，再以可配置常量接入硬复位。
/// timing budget 25ms（Crazyflie MEDIUM 档 + 裕量，#77 纪律；
/// #85 复验偏差项：50Hz 需周期 ≤20ms 即 budget ≤20ms，本版按
/// Crazyflie MEDIUM+裕量取 25ms ≈ 40Hz，理由见 PR 说明）
pub const CFG_TOF_TIMING_BUDGET_US: u32 = 25_000;
/// inter-measurement 25ms ≈ 40Hz（控制拍 400Hz 下每 10 拍一帧）
pub const CFG_TOF_PERIOD_MS: u32 = 25;

/* ==================== 光流（#86 A 部分，芯片无关软件层） ==================== */

/// #86：光流帧率（Hz）。仿真按 100Hz 造帧（控制拍 400Hz 下每 4 拍
/// 一帧，与 PMW3901 典型帧率同量级）；Part B 接入真实芯片后按芯片
/// 实际帧率供数。默认不进固件控制路径（A 部分无固件接线）。
pub const CFG_FLOW_RATE_HZ: u32 = 100;
/// #86：光流质量最低阈值（PMW3901 口径 0~255；低于此值按 Unhealthy
/// 降级——由上层判定，芯片相关值 Part B 可覆盖）。
pub const CFG_FLOW_MIN_QUALITY: u8 = 30;
/// #86：光流连续丢帧/无效判定窗（s）——超过此时长无有效帧按
/// Unhealthy 降级（断开光流定点交回手动）。
pub const CFG_FLOW_LOST_S: f32 = 0.5;
/// #86 第 6 条：光流/GPS 源切换冷却时长（s）——活跃源失效后至少
/// 等此时长才允许切到另一源（禁止两个 Fresh 源直接互换）。
pub const CFG_FLOW_GPS_SWITCH_COOLDOWN_S: f32 = 1.0;

/* ==================== 光流 PMW3901 SPI（#86 B 部分，feature flow_pmw3901） ==================== */
//
// 以下常量仅在固件 feature `flow_pmw3901`（默认关闭）下使用。
// **SPI 引脚未定，上板前确认**——引脚常量值只是占位（S13 启动段按
// 它们接线），不构成定型依据；引脚确认后把确认依据写进 PR 再更新。

/// #86 B：PMW3901 换算系数（rad/count）——Crazyflie 固件 Flow Deck
/// 同款 0.00043536（A 部分仿真默认值同源）。PX4 用 1/385≈2.597e-3、
/// ArduPilot 用 1.26e-3（flow_pixel_scaling），三家口径不同——真实
/// 值以真机标定为准，上板后按标定结果更新本常量。
pub const CFG_FLOW_COUNT_SCALE_RAD: f32 = 4.3536e-4;

/// #86 B：SPI1 时钟（Hz）。Bitcraze 用 4MHz——占位取保守 2MHz，
/// 上板按信号质量调整。
pub const CFG_FLOW_SPI_HZ: u32 = 2_000_000;

/// #86 B：SPI1 SCK 引脚占位（PB3，AF5）。**引脚未定，上板前确认。**
pub const CFG_FLOW_SPI_SCK_PIN: u8 = 3;
/// #86 B：SPI1 MISO 引脚占位（PB4，AF5）。**引脚未定，上板前确认。**
pub const CFG_FLOW_SPI_MISO_PIN: u8 = 4;
/// #86 B：SPI1 MOSI 引脚占位（PB5，AF5）。**引脚未定，上板前确认。**
pub const CFG_FLOW_SPI_MOSI_PIN: u8 = 5;
/// #86 B：光流片选（CS）GPIO 占位（PE2，软件控制）。**引脚未定，
/// 上板前确认。**
pub const CFG_FLOW_SPI_CS_PIN: u8 = 2;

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

/// #43 七审（c-wind，评论 7738804072）：无高度读数等待期**纯定油门**
/// ——油门=进入等待时已确定的悬停油门（定高 thr_ema 慢估计，无历史
/// 则标称 CFG_HOVER_THROTTLE），不再做加速度积分/速度伺服/软锚
/// （CFG_NO_TOF_SERVO_*/BRAKE_* 已随四~六审方案一并撤除）。物理边界
/// （c-wind 认可）：无高度观测不能保证高度长期不漂，属高度传感器
/// 接入（#16）范畴；在那之前无读数等待不得用降落收场。
///
/// 【量程沿重新捕获（本条不属于上述口径）】等待期内**曾由读数自动
/// 锁高**（rth_alt_auto=true）而后 est 瞬时失效——最常见是定高刹停
/// 超调飘出 ToF 量程上限（4m）：悬死在量程外永远读不回来。救援 =
/// **脉冲对**：首对启动前先锁悬停油门回稳（CFG_LOSTLINK_REACQ_
/// STABILIZE_SEC，失效沿常撞定高满刹车态，电机推力滞后不回稳会把
/// 净零对砸出 −0.28m/s 系统下沉——九审 6/8 落地根因），然后油门减
/// 该偏置 1s（下沉）+ 加该偏置 1.2s（刹车，CFG_LOSTLINK_REACQ_
/// BRAKE_SEC——刹车相比下沉相长 0.2s，末速设计性向上且方向不依赖
/// 推力增益标定：阻尼关+无速度观测时脉冲对末速只剩噪声随机游走，
/// 零均值必有一半种子向下缓降/落地，违反十审"不得缓降"口径）。
/// 每对净下沉 ≈0.31m。救援目标是**沉回
/// 量程内让读数恢复**——恢复后定高闭环接管（闭环折掉一切残速），
/// 这是脉冲对唯一许可形态（c-wind 十审：只留给测距保持开启、曾用
/// 读数锁高、瞬时超量程的工况）。资格在失效沿快照锁存，失效期不
/// 重判（见 CFG_LOSTLINK_REACQ_Z_MIN）；用完
/// CFG_LOSTLINK_REACQ_MAX_PULSES 对后停止救援，回纯定油门悬住。
/// 只在"曾有读数"时触发；全程无读数（rth_alt_auto=false）不受影响。
pub const CFG_LOSTLINK_REACQ_THR_OFFSET: f32 = 0.02;

/// 脉冲对的单相时长（s）：下沉相/刹车相各此时长。相时长决定每对
/// 净下沉深度 ≈ K·offset·T²（K≈2g 推力增益，T=1s → ≈0.39m）。
pub const CFG_LOSTLINK_REACQ_PULSE_SEC: f32 = 1.0;

/// 【十审整改】刹车相时长（s）：**比下沉相长 0.2s**——救援结束时
/// 故意留下净向上的速度。动机（c-wind 十审口径）：失联等待不得落地
/// 也不得缓慢下降，而阻尼关+无速度观测时脉冲对末速只剩 IMU 噪声
/// 随机游走（σ≈0.07m/s），零均值分布必有一半种子向下 → 缓降/落地。
/// 把刹车相加长 Δt 后，每对净加速度 = K·offset·(Δt) 方向**向上**，
/// 且**方向不依赖推力增益 K 的标定**（刹车相净推力高于悬停 → 净
/// 加速度向上，K 只缩放幅度；下沉/刹车时长相等时才是零均值随机）。
/// Δt=0.2s → 每对净速度 ≈ +0.078m/s（K=2g 时），3 对累计 +0.23m/s，
/// 加失效沿爬升速度 → 末速整体在正半轴，360s 缓慢爬升（容忍口径）
/// 而非下降。每对净下沉量从 0.39m 降至 ≈0.31m，3 对共 0.93m，仍
/// 足以从最大超调 4.5m 沉回量程内（<4.0m）让读数恢复。
pub const CFG_LOSTLINK_REACQ_BRAKE_SEC: f32 = 1.2;

/// 救援最多施加的脉冲对数：读数一直不恢复时最多下沉
/// MAX_PULSES·K·offset·T² ≈ 1.2m 后停手悬住（不落地不爬升）。
/// 覆盖定高刹停最大超调悬死深度（~0.6m→沉 2 对回量程，留 1 对余量）。
pub const CFG_LOSTLINK_REACQ_MAX_PULSES: u8 = 3;

/// 【十审整改】首对脉冲对启动前的回稳相时长（s）：失效沿常撞上定高
/// 满刹车态（速度环刹车油门贴怠速下限），失效拍油门指令跳回悬停
/// 附近但电机实际推力还在怠速，一阶滞后（MOTOR_TAU≈40ms）爬回期间
/// 平均推力低于悬停 → 净零动量假设被砸出 ≈−0.28m/s 的系统性下沉
/// 速度（九审 1 复现：8 种子 6 落地）。启动沿先锁悬停油门 0.5s
/// （纯时序不看 est，c-wind 十审评论 7756308965 认可），0.5s ≫
/// 10×MOTOR_TAU，电机推力物理回稳后再进下沉相，净零恢复成立
/// （零噪声对照末速 ≈0）。
pub const CFG_LOSTLINK_REACQ_STABILIZE_SEC: f32 = 0.5;

/* ==================== 失联等待定高刹车段的低油门姿态修正 ==================== */

/// #65 四轮整改（复验 8066354573 第 2 条 + 8066661128 第 3 条）：失联
/// 等待定高刹车段脱饱和后四路平均推力的目标上限。刹车段唯一把油门压
/// 进怠速区，分配层三步脱饱和保差动时低端上抬把均值抬到
/// lo + span/2——CI 实测刹车段均值 0.10–0.26（master 逐路 clamp
/// 0.06–0.08），刹车段末剩余爬升速度 0.62/1.3 m/s（阻尼关）消不掉，
/// 顶出 ToF 量程后持续爬升 36–502m。控制层把送进混控的 Roll/Pitch
/// 按同一比例缩小（方向不变），使 span_eff ≤ 2·(本值 − lo)、脱饱和
/// 上抬后均值 ≤ 本值 = master 刹车段水平。正常飞行/降落/返航不受影
/// 响；判断只看「等待期定高油门低于门限 + 本拍会低端饱和」，与修正
/// 量大小无关（混控层不再有任何按量绕过）。
pub const LOSTLINK_BRAKE_MEAN_MAX: f32 = 0.08;
/// 刹车段门限余量：只在等待期定高油门低于 `CFG_HOVER_THROTTLE − 本值`
/// 时才考虑缩放。救援脉冲下沉相（悬停估计 −0.02）与刹车相（+0.02）
/// 的油门都在悬停点附近，不进本门限——脉冲对的 Roll/Pitch 修正完整
/// 保留。
pub const LOSTLINK_BRAKE_GATE_MARGIN: f32 = 0.05;
/// 刹车段垂直速度判据：只有等待期定高油门低于门限**且 est.vz 高于
/// 本值（明显向上、正在刹车）**时才缩放姿态修正（五轮整改，复验
/// 8068535216）。动机：上一轮门限「thr < hover−0.05 且本拍会低端
/// 饱和」把等待放平（lostlink_level 切入时机体 25° 倾斜、放平期
/// est.vz ≈ 0 或下沉）的低油门拍也盖住，Roll/Pitch 修正被缩小，
/// 2 秒后倾角 8.0°（master 0.0°）。真正的定高刹车段特征 = 明确的
/// 向上速度被压回（lostlink_wait_no_tof 切入 est.vz ≈ 3.3 m/s），
/// 放平/悬停期 est.vz 在 0 附近摆动远低于本值——以状态量（vz）
/// 区分，与修正量大小无关，混控层三步脱饱和保持完整。
pub const LOSTLINK_BRAKE_VZ_MIN: f32 = 0.30;
/// 刹车段缩放的机身倾角门限（度）：等待放平期间（机身明显倾斜，
/// lostlink_level 切入 25°）**即使油门低于门限、est.vz 高于刹车判
/// 据、且本拍会低端饱和，也保留完整 Roll/Pitch 修正**（六轮整改，
/// 复验 8080678254）——est.vz > 0.30 的判据仍盖住放平期的短暂向上
/// 余速（等待拍里实际缩放 169 拍，2s 后估计倾角 0.4° vs master
/// 0.0°）。真正的定高刹车段发生在机身近水平的平飞切入后（两个
/// lostlink_wait 场景切入时机体 ~0°），姿态修正只是小量对抗扰动、
/// 允许为保刹车均值牺牲；而大倾角 + 大修正 = 放平中，牺牲修正等
/// 于放弃放平。以状态量（估计倾角）区分，与修正量大小无关，混控
/// 层三步脱饱和保持完整。门限须高于刹车段缩放单测注入的 12° pitch
/// （该单测验证缩放在倾斜扰动下仍生效），低于放平场景切入的 25°。
pub const LOSTLINK_BRAKE_TILT_MAX_DEG: f32 = 15.0;

/// 【十审整改】救援资格的"曾用读数锁高"最小累计收读数时长（s）：失效
/// 沿快照除 z 门限外，还要求自主阶段收到有效读数超过此时长。动机：
/// "飞有等无"工况（进等待即无读数）的失效沿发生在 TOF 超时窗
/// （TOF_TIMEOUT_S=0.3s）末尾，期间 est 尚未失效但**从未收到读数**
/// （累计=0）——交接爬升残速把 z_est 盲积分漂过量程上限（实测失效沿
/// z=4.42m），单看 z 无法与真正的量程沿工况（失效沿同为 4.4m 级）
/// 区分；est 有效时长也区分不了（两组都 ≈0.3s）。只有"是否收到过
/// 读数"可区分：量程沿工况进等待后读数一直有效直到超调跨出量程，
/// 实测累计 ~0.15s（等待沿 4.9s → 超调跨 4m 5.2s）；飞有等无恒为
/// 0。取 0.10s 留出判别间隔（0.15s 实测值压线不可用——边界拍差
/// 1e-7 就会漏判，九审教训：压线常数不可靠）。
pub const CFG_LOSTLINK_REACQ_MIN_MEAS_SEC: f32 = 0.10;

/// 量程沿重新捕获的失效沿高度门限（m）：救援资格在 est 有效→失效
/// 的翻转沿做**一次快照判定**（十审整改）——翻转沿估计高度在此之上
/// （即已飘出 ToF 量程上限——量程内读数不会消失，est invalid 且
/// z>量程上限几乎必然是刹停超调飘出量程沿）才允许救援脉冲对；
/// 低空/测距关的读数消失（飞有等无工况：失效沿 est 还在量程内）
/// 不触发——此时飞机还带着交接爬升速度，任何系统性油门偏置都会
/// 单向改变其动量。翻转沿之后失效期不重判（失效期 est 盲积分会
/// 从 3.87m 漂过 4.0m，按它重判会被骗开——九审 2 复现油门到过
/// 0.480/0.520）。直接引用 ToF 量程上限派生，避免两处常数漂移。
pub const CFG_LOSTLINK_REACQ_Z_MIN: f32 = crate::altitude::TOF_MAX_MM as f32 / 1000.0;

/* ==================== 气压高度（#78，与芯片无关） ==================== */
/* 不指定气压计型号与引脚、不实现芯片驱动：上层驱动存在时把原始
 * 气压样本（Pa + 采集时刻 μs）喂进 baro_boundary::BaroBoundary 即可。
 * 全部功能由 CFG_BARO_ENABLED 总开关控制，**默认 false = 与现网行为
 * 逐位一致**（不启用气压计时既有场景结果不变）。 */

/// #78：气压高度功能总开关。**默认关闭**——不接气压计时一切行为与
/// 现网一致（估计器/控制层/场景数字逐位不变）；硬件确定后（#77 另案）
/// 置 true 启用。芯片无关：换气压计只改上层驱动，本链路不动。
pub const CFG_BARO_ENABLED: bool = false;

/// #78：气压样本过期门限（s）：采集时刻距当前超过此值按"无新数据"
/// 处理（驱动停发但控制拍还在跑的场景，防止拿旧气压当新读数）。
/// 气压计典型数据率 25~100Hz，1s 覆盖所有常见节奏并留断流余量。
pub const CFG_BARO_MAX_AGE_S: f32 = 1.0;

/// #78：相邻气压样本相对高度跳变阈值（m）：气压计数据率 >20Hz，
/// 真实竖直动态下相邻样本变化远小于此（10m/s 也只有 0.5m），超出
/// 是总线错读/位翻转特征，本帧丢弃。
pub const CFG_BARO_JUMP_M: f32 = 1.0;

/// #78：气压样本卡死判定时长（s）：读数完全不变超过此时长判不健康
/// （总线挂死常见症状；静止时真实气压计有量化噪声不会误判）。
pub const CFG_BARO_STALE_SEC: f32 = 2.0;

/// #78：气压模式下的估计高度上限（m）。ToF 模式沿用既有 20m 截断
/// （行为不变）；气压接管后高度可以远超 ToF 量程，原 20m 截断会把
/// 正确的气压高度也截掉——改为本显式配置上限。默认 60m：覆盖 6–10m
/// 巡航场景 + 20m 以上验证余量，量级与小型四旋翼合规高度一致。
pub const CFG_BARO_ALT_MAX_M: f32 = 60.0;

/// #78：气压→ToF 切回沿的野值门限放宽值（m）：气压期间估计高度由
/// 气压锚定（对齐偏移在切换沿锁存），切回 ToF 时估计与 ToF 读数之
/// 差 = 气压累计漂移，可能超过既有 TOF_OUTLIER_M=1.0 被当野值拒收
/// ——悬死在量程外永远读不回来。气压模式启用时野值门限放宽到
/// TOF_OUTLIER_M + 本值；放宽不产生跳变（K_Z 有限增益收敛），双向
/// 切换跳变 ≤0.3m 由场景断言把关。
pub const CFG_BARO_TOF_OUTLIER_EXTRA_M: f32 = 2.0;

/// #78：基准气压锚定的竖直加速度判据（m/s²）：地面静止时 |a_vert|
/// 低于此值才允许（重新）锚定基准气压——起飞/机动中锚定会把基准
/// 钉在错误的气压上，相对高度整体偏移。
pub const CFG_BARO_REF_ANCHOR_A_MAX: f32 = 0.5;

/// #15：返航水平位置控制的倾斜限角。返航是自动飞行，飞手不可见杆量，
/// 倾角上限比手动自稳更保守（与 CFG_POS_TILT_MAX_DEG 同级取小）。
pub const CFG_RTH_TILT_MAX_DEG: f32 = 20.0;

/* ==================== RMC 对地速度反馈（#79 复验四） ==================== */

/// #79 复验四：RMC 对地速度的新鲜时长（s）。距最后一条**带速度的有效
/// RMC** 超过此时长后，速度反馈不再使用 fix 里保留的旧 RMC 速度
/// （GGA 会一直保留最后一条 RMC 的 speed/course——RMC 停发后控制
/// 器若继续用旧速度恒为 0 或过期值），改用滤波后的位置差分速度。
/// 1s：标准 NMEA 流 1–10Hz 每周期都带 RMC，正常流远到不了 1s 无新
/// RMC；取与 invalid_hold_sec 同量级。
pub const CFG_RMC_SPEED_TIMEOUT_S: f32 = 1.0;

/// #79 复验四：RMC 速度失效后回退位置差分时的低通时间常数（s）。
/// 产品指定 0.6s，复验五（阻塞 2）按产品授权「加强差分低通」提到
/// 1.0s：系数按实际帧距计算 alpha = dt / (τ + dt)——比既有「从未
/// 收到 RMC」路径的 EMA k=2/3（tau≈0.15s）强得多，压制逐帧独立位
/// 置噪声的差分假速度（±1.5m/帧距 → 限幅后 ±0.5m/s 随机符号），
/// 1.0s 时间常数下随机符号噪声在积分中大幅对消（5Hz 输出 std
/// ~0.087m/s、10Hz ~0.060m/s）。0.6s 版本产品复验五实测 5Hz 6/20、
/// 10Hz 8/20 超限（max 3.44/3.60m）。
pub const CFG_RMC_LOST_DIFF_TAU_S: f32 = 1.0;

/// #79 复验五（产品阻塞 2）：RMC 速度失效后回退位置差分时的差分
/// 速度限幅（m/s）。逐帧独立 ±1.5m 位置噪声的帧间差分折 ±15m/s 假
/// 速度，POS_DIFF_V_MAX_MPS=4 只削尖峰、仍留 ±4m/s 等幅随机符号进
/// 速度环（产品复验五：仅 0.6s 低通时 5Hz 6/20、10Hz 8/20 超限，max
/// 3.44/3.60m）。悬停定点真实速度 ≈0（被位置环压在 ~0.5m/s 内）：
/// 限幅 ±0.5m/s 保留真实漂移信息、把噪声主导的差分假速度压到低通
/// 后 std ~0.09m/s（速度环 10°/(m/s) → ~1° 随机倾角）。只作用于
/// 「曾收到 RMC 但超时」的回退分支；从未收到 RMC 的既有路径与
/// RMC 活跃路径不变。
pub const CFG_RMC_LOST_DIFF_V_MAX_MPS: f32 = 0.2;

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

/// PG7 = 6*16+7（#97：板载 LED 已从 PE1 改到 PG7，见 docs/pin-map.md）
pub const CFG_LED_PIN: u8 = 103;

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
