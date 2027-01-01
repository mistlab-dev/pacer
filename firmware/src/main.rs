//! PACER 飞控固件 — Rust + stm32h7xx-hal (embedded-hal)
//!
//! STM32H743, 256 MHz (HSI+PLL)。
//! 外设: USART3 (PD8/PD9 @115200) 遥控帧 (0xAA 0x55, 19B, XOR) + 无线命令帧
//!       (0xAA 0x5A) 双解析器; USART1 CLI (help/status/sysinfo/imu/scan);
//!       ICM20948 @I2C1 400kHz; TIM1 四路 ESC 50Hz; ADC1 电池; LED; IWDG。
//! 控制: 每拍把 IMU/遥控/电池交给 pacer-core::control::ControlLoop，拿回四路推力。
//!       安全链 (倾斜保护/低压降落/摇杆解锁) 就在这条链里。信号丢失不直接
//!       降落：先悬停等待（时长暂定 #15），超时且有定位自动返航，无定位
//!       继续等待。
//!
//! 验证: pacer-core 89 项宿主机单测 + pacer-sim 闭环场景 (不需要硬件)。

#![no_std]
#![no_main]

// 顶层 use 供 mod app 经 `use super::*` 转发 (rustc 对转发不计使用, 故允许 unused)
#[allow(unused_imports)]
use core::fmt::Write as _;
#[allow(unused_imports)]
use heapless::String;
#[allow(unused_imports)]
use pacer_core::cmd_frame::CmdFrameParser;
use nb::Error as NbError;
use pacer_core::config;
#[allow(unused_imports)]
use pacer_core::cli::{self, BiasSensor, CalibSensor, CliBuf, CliCmd, ImuLogAction};
#[allow(unused_imports)]
use pacer_core::control::{ControlLoop, TickInput};
#[allow(unused_imports)]
use pacer_core::flight::{status_led_on, ArmRejectReason, ArmResult, FlightState};
#[allow(unused_imports)]
use pacer_core::battery::{voltage_to_status, BatteryStatus};
use pacer_core::bias_store::{BiasRecord, BIAS_RECORD_SIZE};
use pacer_core::mag_calib::MagHardIronCalib;
// #80：飞行记录环形缓冲 + 未解锁短时原始 IMU 采集（pacer-core 纯逻辑）
use pacer_core::flight_log::{FlightLog, RawImuCapture};
// #40：最小飞行记录条目（10Hz 采样，RAM 环形缓冲）。
// #80：结构体与字段语义原样迁入 pacer-core `flight_log`（环形缓冲
// 改写入不搬移），固件引用 `pacer_core::flight_log::LogEntry`，
// `log` 命令输出格式逐字不变。
use pacer_core::flight_log::LogEntry;
use pacer_core::bootlog::{
    bootlog_encode, bootlog_full, bootlog_next_write_slot, bootlog_scan, fail_reason_name,
    hardfault_data, periph_name, stage_name, KIND_HARDFAULT, KIND_PANIC, KIND_PERIPH_FAIL,
    KIND_STAGE_ENTER, BOOTLOG_BASE_OFF, BOOTLOG_SECTOR, BOOTLOG_SIZE, FAIL_ACCEL_CAL,
    FAIL_ADC_CAL_TIMEOUT, FAIL_ADC_ENABLE_TIMEOUT, FAIL_BAD_ID, FAIL_BAD_MAG_ID,
    FAIL_CONFIG_MISMATCH, FAIL_FLASH_ERASE, FAIL_FLASH_PROGRAM, FAIL_GYRO_ACCEL_CAL,
    FAIL_GYRO_CAL, FAIL_I2C, FAIL_I2C_BUSY_TIMEOUT,
    FAIL_I2C_NACK, FAIL_IWDG_TIMEOUT, FAIL_SAMPLE_TIMEOUT,
    FAIL_INIT, PERIPH_BAT_ADC, PERIPH_FLASH, PERIPH_IWDG, PERIPH_IMU, PERIPH_IMU_CAL, PERIPH_MAG,
    PERIPH_TIM1_PWM, PERIPH_TIM2, PERIPH_USART1, PERIPH_USART3, STAGE_S1E_IWDG,
};
use pacer_core::rst_store::{
    rst_decode, rst_encode, rst_next_record, RST_CODE_BOR, RST_CODE_IWDG, RST_CODE_OTHER,
    RST_CODE_PIN, RST_CODE_POR, RST_CODE_SW, RST_CODE_WWDG, RSTREC_SIZE,
};
use pacer_core::params::Params;
use pacer_core::mixer::Mixer as MixerTrait;
#[allow(unused_imports)]
use pacer_core::icm20948::{DelayUs, I2cDev, IcmError, Icm20948};
#[allow(unused_imports)]
use pacer_core::motor::power_to_pulse;
#[allow(unused_imports)]
use pacer_core::remote_fsm::RemoteFsm;

// ---- MAVLink v2 遥测 (common dialect, 替代旧 20B 0xAA 0xA5 帧) ----
use mavlink::{MavHeader, MAVLinkV2MessageRaw, MessageData};
use mavlink::dialects::common::{
    ATTITUDE_DATA, HEARTBEAT_DATA, SYS_STATUS_DATA, MavAutopilot, MavModeFlag, MavState, MavSysStatusSensor, MavType,
};
use pacer_core::mavlink::{
    AttitudeFields, HeartbeatFields, SysStatusFields, PACER_COMPONENT_ID, PACER_SYSTEM_ID,
};
#[allow(unused_imports)]
use pacer_core::sensor_input::TofBoundary;
#[cfg(feature = "tof_vl53l1x")]
use pacer_core::vl53l1x::Vl53l1x;
// #86 B：PMW3901 光流驱动 + A 部分换算/积分/仲裁（默认关闭 feature）
#[cfg(feature = "flow_pmw3901")]
use pacer_core::flow_gps_arbiter::{clamp_flow_jump, FlowGpsArbiter, PosSourceKind};
#[cfg(feature = "flow_pmw3901")]
use pacer_core::optical_flow::{flow_velocity, FlowFrame, OpticalFlowConfig, OpticalFlowIntegrator};
#[cfg(feature = "flow_pmw3901")]
use pacer_core::pmw3901::{Pmw3901, Poll as PmwPoll, SpiDev as PmwSpiDev};
#[cfg(feature = "flow_pmw3901")]
use pacer_core::position::PosVel;
use pacer_core::gps_boundary::GpsBoundary;
use pacer_core::pos_boundary::PosBoundary;
use rtic::app;
#[allow(unused_imports)]
use embedded_hal::PwmPin; // PWM set_duty/get_duty（init 自检 + 控制拍/宏共用）
#[allow(unused_imports)]
use stm32h7xx_hal::{
    adc, gpio::*, pac, prelude::*, pwr::PwrExt, serial::Serial, time::Hertz,
};

const DEBUG_UART_BAUD: u32 = config::CFG_DEBUG_UART_BAUD;
const IMU_ADDR: u8 = config::CFG_IMU_I2C_ADDR;
const ESC_PWM_HZ: u32 = config::CFG_ESC_PWM_FREQ_HZ;
const CONTROL_DT: f32 = config::CFG_CONTROL_DT;
/// 主循环节拍 2.5ms (≈400Hz)
const LOOP_US: u32 = config::CFG_CONTROL_INTERVAL_US;
const STATUS_EVERY: u32 = 400; // ~1s @400Hz
const LED_TICK: u32 = config::CFG_CONTROL_HZ / 10; // 10Hz

/* ---- IMU 零偏持久化 ----
 * 记录格式见 pacer-core::bias_store (magic + version + flags + gyro/accel/mag
 * bias + CRC32, 48B; 旧 v1 记录 36B, 上电兼容解码)。
 * 存放位置: flash bank2 起始扇区 (0x0810_0000, H743 dual-bank 时);
 * 单 bank 配置则退回 bank1 末扇区 (0x081E_0000, memory.x 已把该扇区从链接分配中排除)。
 * 两个位置都远离程序区。上电读回 CRC 校验通过 → 跳过静态标定。
 */
const BIAS_OFFSET_DUAL: usize = 0; // bank2 首扇区 (bank 内偏移)
const BIAS_SECTOR_DUAL: u8 = 0;
const BIAS_OFFSET_SINGLE: usize = 0x1_E0000; // bank1 末扇区
const BIAS_SECTOR_SINGLE: u8 = 15;

/// 把当前 IMU 零偏写入 flash 持久化扇区
/// (扇区擦除期间 hal 内部自旋、无法喂狗, 先临时放宽 IWDG 超时)
fn bias_flash_save(
    bank: &mut stm32h7xx_hal::flash::LockedFlashBank,
    offset: usize,
    sector: u8,
    rec: &BiasRecord,
) -> Result<(), ()> {
    iwdg_slow();
    let r = (|| {
        let mut un = bank.unlocked();
        un.erase_sector(sector).map_err(|_| ())?;
        un.program(offset, rec.encode().iter()).map_err(|_| ())
    })();
    iwdg_restore();
    r
}

/// 从 flash 读回零偏记录 (magic/version/CRC 校验, 失败返回 None)
/// #63：按 v2 的 48 字节读；旧 v1 记录在扇区里只有 36 字节有效、
/// 后面是擦除态 0xFF，decode 的 v1 分支只看前 36 字节，不受影响。
fn bias_flash_load(
    bank: &stm32h7xx_hal::flash::LockedFlashBank,
    offset: usize,
) -> Option<BiasRecord> {
    let data = bank.read_all();
    if offset + BIAS_RECORD_SIZE > data.len() {
        return None;
    }
    let mut buf = [0u8; BIAS_RECORD_SIZE];
    buf.copy_from_slice(&data[offset..offset + BIAS_RECORD_SIZE]);
    BiasRecord::decode(&buf)
}

/// #63：按"磁偏置是否有效"构造落盘记录。
/// `mag_valid == true` 才把当前磁偏置写进 v2 记录的 flags bit0=1；
/// 否则用 `BiasRecord::new`（磁偏置 0、标记无效）——避免从未做过磁校准
/// 的板子在上电标定/改 gyro·accel 零偏后被记成"磁偏置有效"。
fn build_bias_record(
    imu: &Icm20948<HalI2c>,
    mag_valid: bool,
) -> BiasRecord {
    if mag_valid {
        BiasRecord::with_mag(imu.gyro_bias(), imu.accel_bias(), imu.mag_offset())
    } else {
        BiasRecord::new(imu.gyro_bias(), imu.accel_bias())
    }
}

/* ---- #25：运行时参数掉电持久化 ----
 * 与零偏记录同一套机制（magic/version/CRC32，pacer-core::params）。
 * 存放位置与零偏记录不同扇区，绝不覆盖 IMU 零偏（#25/#39）：
 *   dual-bank → bank2 扇区 1（零偏在扇区 0）；
 *   单 bank    → bank1 扇区 14（零偏在末扇区 15）。
 * 上电读回 CRC 校验通过 → 应用到控制器；失败/无记录 → 回默认值并
 * 打印 PARAM DEFAULTS（地面可见）。串口改参数（set pid）统一经
 * Params::set 的上下限检查后立即落盘。 */
const PARAM_OFFSET_DUAL: usize = 0x2_0000; // bank2 扇区 1 (128KB/扇区)
const PARAM_SECTOR_DUAL: u8 = 1;
const PARAM_OFFSET_SINGLE: usize = 0x1_C0000; // bank1 扇区 14
const PARAM_SECTOR_SINGLE: u8 = 14;

fn params_flash_save(
    bank: &mut stm32h7xx_hal::flash::LockedFlashBank,
    offset: usize,
    sector: u8,
    p: &Params,
) -> Result<(), ()> {
    iwdg_slow();
    let r = (|| {
        let mut un = bank.unlocked();
        un.erase_sector(sector).map_err(|_| ())?;
        un.program(offset, p.encode().iter()).map_err(|_| ())
    })();
    iwdg_restore();
    r
}

fn params_flash_load(
    bank: &stm32h7xx_hal::flash::LockedFlashBank,
    offset: usize,
) -> Option<Params> {
    let data = bank.read_all();
    if offset + pacer_core::params::PARAM_RECORD_SIZE > data.len() {
        return None;
    }
    let mut buf = [0u8; pacer_core::params::PARAM_RECORD_SIZE];
    buf.copy_from_slice(&data[offset..offset + pacer_core::params::PARAM_RECORD_SIZE]);
    Params::decode(&buf)
}

/// #25（c-wind 二审）→ #43 验收（c-wind 二审补充）：「落盘基底=已保存
/// 参数记录，非增益项不写回默认」的逻辑已并入 #[idle] 任务（FlashReq
/// 各分支：`params_flash_load` 起步 + `copy_gains_from`/`reset_gains_to_`
/// `defaults`/`set_by_name`）。Flash 擦写不允许发生在 400Hz 控制中断里。

/* ---- #39：复位原因持久化记录 ----
 * 16B：magic("PRST") + version + 原因码 + 异常标志 + CRC32。
 * 存放位置与零偏、参数记录都不同，互不覆盖：
 *   dual-bank → bank2 扇区 2（0x08140000；扇区 0 零偏、扇区 1 参数）；
 *   单 bank    → 无空闲扇区可用（零偏 15 / 参数 14 已占），
 *                退化为只在串口打印原因，不持久化、不拦截解锁。
 * ⚠️ 不能放 bank1：bank1 是程序区（prod 镜像实测用到 0x08024be0，
 * 扇区 0 含向量表），擦 bank1 扇区 0 = 擦掉正在运行的固件
 * （issue #45 指出，原实现放 bank1 扇区 0 属数据损坏级 bug）。
 * bank2 扇区 2 已从链接分配中排除（memory.x），程序涨上来也不会覆盖。
 * 上次是看门狗/窗口看门狗复位（异常复位）→ 本次启动禁止解锁，
 * 直到地面确认（#39：锁同时从持久化记录恢复——正常上电也不解除，
 * 唯一出口是地面 `confirm`，它把记录改写为"已确认"）。 */
const RST_OFFSET_DUAL: usize = 0x4_0000; // bank2 扇区 2
const RST_SECTOR_DUAL: u8 = 2;

/* 原因码（ResetReason → u8）与编码/解码/更新规则在 pacer-core::rst_store */

/* ---- #45 早期启动观测（复位态寄存器级，先于 hal 时钟树） ----
 * 复位后 RCC 默认：SYSCLK=HSI 64M，APB2 div=1 → PCLK2=64M。此处只用
 * 裸寄存器 bring-up 最小输出通路，不等 PLL/GPIO/其他外设：
 *   1) RCC.RSR 手写分类本次复位原因（存 static，后段不再调 hal 读 RSR）；
 *   2) PG7 灯最小 bring-up——串口之前灯就要可用（#45：串口 0 字节时看灯）；
 *   3) 读 bank2 扇区 3 上次启动记录 + bank2 扇区 2 #39 复位记录
 *      （Flash 内存映射直读，无需任何时钟配置）；
 *   4) USART1 最小 bring-up（BRR 按当前 SWS 实际时钟算，自适应 HSI/PLL）
 *      → 首行 PACER BOOT + 本次复位原因 + 上次停住点/故障位置。
 * IWDG 在首行发出之后才启动（原实现首行前启动——早期卡住时可能在任何
 * 串口输出之前被 500ms 看门狗复位，正是 #45 指出的可观测性黑洞）。 */
use core::sync::atomic::{AtomicU8, AtomicU16, Ordering};

/// 本次复位原因码（早期手写 RCC.RSR 分类；panic/HardFault/阶段记录都要用）
static RST_CODE_NOW: AtomicU8 = AtomicU8::new(RST_CODE_OTHER);
/// 当前所处启动阶段（阶段进入时更新；panic/HardFault 落盘标注发生位置）
static BOOT_STAGE: AtomicU8 = AtomicU8::new(0);
/// #45 启动记录下一写入槽位（追加式；写满整扇区擦除后从头追加）
static BOOTLOG_SLOT: AtomicU16 = AtomicU16::new(0);

/// bank2 扇区 3 基址（#45 启动记录追加区，不参与链接分配 memory.x）
const BOOTLOG_ADDR: usize = 0x0816_0000;
const BOOT_BANK2_OFF: usize = 0x0816_0000 - 0x0810_0000; // bank 内偏移 = 扇区3
const RST39_ADDR: usize = 0x0814_0000; // bank2 扇区 2（#39 复位记录，偏移 0）

/// 手写读 RCC.RSR 分类本次复位原因（hal 同口径，RM0433 Rev7 8.4.4）。
/// **读后清标志（RMVF）**——hal `get_reset_reason()` 原本负责清，现由
/// 本函数接管：不清的话各复位标志跨复位累积，下一次启动会误判。
unsafe fn early_read_reset_code() -> u8 {
    let rsr = (*pac::RCC::ptr()).rsr.read();
    let (lpwr, wwdg, iwdg, sft, por, pin, bor, d2, d1, cpu) = (
        rsr.lpwrrstf().bit_is_set(),
        rsr.wwdg1rstf().bit_is_set(),
        rsr.iwdg1rstf().bit_is_set(),
        rsr.sftrstf().bit_is_set(),
        rsr.porrstf().bit_is_set(),
        rsr.pinrstf().bit_is_set(),
        rsr.borrstf().bit_is_set(),
        rsr.d2rstf().bit_is_set(),
        rsr.d1rstf().bit_is_set(),
        rsr.cpurstf().bit_is_set(),
    );
    // 清全部复位标志（跨复位累积会污染下一次启动的分类）
    (*pac::RCC::ptr())
        .rsr
        .modify(|_, w| w.rmvf().set_bit());
    // 与 hal ResetReason 分类表一一对应（顺序：看门狗 > 软件复位 >
    // 上电/掉电/引脚 > 其他），组合态与 hal 判定一致。
    let _ = (lpwr, d1, d2); // 低功耗异常并入 OTHER
    if iwdg && wwdg {
        RST_CODE_WWDG // hal GenericWatchdogReset → 固件原映射同为 WWDG 码
    } else if iwdg {
        RST_CODE_IWDG
    } else if wwdg {
        RST_CODE_WWDG
    } else if sft {
        RST_CODE_SW
    } else if por && pin && bor {
        RST_CODE_POR
    } else if pin && bor {
        RST_CODE_BOR
    } else if pin {
        RST_CODE_PIN
    } else if cpu {
        RST_CODE_SW
    } else {
        RST_CODE_OTHER
    }
}

/// PG7 最小 bring-up（RCC.AHB4ENR + MODER 输出），复位后任何时刻可调。
/// 复位后 GPIO MODER 全 1（analog），PG7 改 output 并拉低（灭）。
unsafe fn early_pg7_init() {
    let rcc = &*pac::RCC::ptr();
    rcc.ahb4enr.modify(|_, w| w.gpiogen().set_bit());
    cortex_m::asm::dsb();
    let gpiog = &*pac::GPIOG::ptr();
    gpiog
        .moder
        .modify(|r, w| w.bits((r.bits() & !(0b11 << 14)) | (0b01 << 14)));
    gpiog.bsrr.write(|w| w.br7().set_bit()); // 灭
}

fn early_led(on: bool) {
    unsafe {
        let gpiog = &*pac::GPIOG::ptr();
        gpiog.bsrr.write(|w| {
            if on {
                w.bs7().set_bit()
            } else {
                w.br7().set_bit()
            }
        });
    }
}

/// 粗延时（复位态 HSI 64MHz 的 nop 循环；灯语/时钟稳定等待不需精确）
fn early_delay(cycles: u32) {
    for _ in 0..cycles {
        cortex_m::asm::nop();
    }
}

/// USART1 最小 bring-up：GPIOA AF7 + APB2EN + CR1(UE|TE) + BRR。
/// BRR 按当前实际时钟算（读 SWS + PPRE2）：HSI=64M / PLL1=256M，
/// 自适应早期（复位态）与故障补初始化（时钟已配置）两种情形。
unsafe fn early_usart1_init() {
    // #45：串口已经打开（UE=1）就直接复用，不重写 BRR/CR1/CR2/CR3——
    // 故障处理里重配正在使用的串口可能打断已在移位的字节。
    // 只有 USART1 尚未打开（故障发生在早期 bring-up 之前）才做下面的
    // 最小初始化；这里只开 GPIOA/USART1 时钟，不碰时钟树（不 freeze）。
    if (*pac::USART1::ptr()).cr1.read().bits() & 0x1 != 0 {
        return;
    }
    let rcc = &*pac::RCC::ptr();
    rcc.ahb4enr.modify(|_, w| w.gpioaen().set_bit());
    rcc.apb2enr.modify(|_, w| w.usart1en().set_bit());
    cortex_m::asm::dsb();
    let gpioa = &*pac::GPIOA::ptr();
    gpioa
        .moder
        .modify(|r, w| w.bits((r.bits() & !(0b11 << 18) & !(0b11 << 20)) | (0b10 << 18) | (0b10 << 20)));
    gpioa
        .afrh
        .modify(|r, w| w.bits((r.bits() & !(0xF << 4) & !(0xF << 8)) | (0x7 << 4) | (0x7 << 8)));
    // 当前 SYSCLK（SWS）与 D2 域 APB2 分频（D2PPRE2）→ PCLK2
    let cfgr = rcc.cfgr.read();
    let sysclk: u32 = if cfgr.sws().is_hsi() {
        64_000_000
    } else if cfgr.sws().is_pll1() {
        256_000_000
    } else {
        64_000_000 // CSI/HSE 等未用配置，兜底按 HSI（波特率偏差可接受）
    };
    // D2PPRE2 原始位（编码值 0=÷1, 4=÷2, 5=÷4, 6=÷8, 7=÷16）
    let ppre2_bits = rcc.d2cfgr.read().d2ppre2().bits();
    let ppre2 = match ppre2_bits {
        4 => 2,
        5 => 4,
        6 => 8,
        7 => 16,
        _ => 1,
    };
    let pclk2 = sysclk / ppre2;
    let usart1 = &*pac::USART1::ptr();
    usart1.brr.write(|w| unsafe { w.bits(pclk2 / config::CFG_DEBUG_UART_BAUD) });
    usart1.cr2.reset();
    usart1.cr3.reset();
    // 8N1（M=00, PCE=0, STOP=00）+ TE + UE
    usart1.cr1.modify(|r, w| unsafe { w.bits(r.bits() & !0x1000F | 0x1 | 0x8) });
}

/// 寄存器级轮询发送：TXE 写 TDR，末尾等 TC（#45：发送要等真正发完）。
/// 串口尚未初始化（TE=0）时静默返回——调用方走灯语通路。
/// **等待 TXE/TC 都有有界超时**（产品审查 2026-12-21 二审第 4 项：
/// TXE 卡死时原实现无限自旋且不喂狗）——超时即放弃后续字节返回
/// （USART1 硬件故障时反正打不出内容，Flash+灯语兜底）。IWDG 已启动
/// 后的调用（S1e 之后）在等待循环里喂狗；IWDG 未启动时喂狗写 KR 无害。
/// 超时上限按 64MHz 下 100ms 估算（115200 一字节 ~78µs@64M，一个字节
/// 等待 100ms 已远超正常情形）。
const EARLY_UART_TXE_WAIT_LOOPS: u32 = 6_400_000;

unsafe fn early_uart_write(s: &str) {
    let usart1 = &*pac::USART1::ptr();
    if usart1.cr1.read().bits() & 0x8 == 0 {
        return; // TE 未使能：串口从未起来
    }
    for b in s.bytes() {
        let mut guard = 0u32;
        while usart1.isr.read().txe().bit_is_clear() {
            guard += 1;
            if guard >= EARLY_UART_TXE_WAIT_LOOPS {
                return; // TXE 卡死：放弃本次输出（Flash+灯语兜底）
            }
            if guard % 64_000 == 0 {
                iwdg_feed(); // 长等待期分片喂狗
            }
        }
        usart1.tdr.write(|w| w.tdr().bits(b as u16));
    }
    let mut guard = 0u32;
    while usart1.isr.read().tc().bit_is_clear() {
        guard += 1;
        if guard >= EARLY_UART_TXE_WAIT_LOOPS {
            return;
        }
        if guard % 64_000 == 0 {
            iwdg_feed();
        }
    }
}

/// Flash 内存映射直读 #45 启动记录扇区（bank2 扇区 3）
fn bootlog_sector_flash() -> &'static [u8] {
    unsafe { core::slice::from_raw_parts(BOOTLOG_ADDR as *const u8, 0x2_0000) }
}

/// 扫描上次启动记录：返回 (最后一条有效记录, 下一可写槽位)。
/// 下一可写槽位跳过撕裂/垃圾槽（bootlog_next_write_slot）。
unsafe fn bootlog_scan_flash() -> (Option<pacer_core::bootlog::BootLogRec>, usize) {
    let sector = bootlog_sector_flash();
    (bootlog_scan(sector).map(|(rec, _)| rec), bootlog_next_write_slot(sector))
}

/* ---- #90：bootlog Flash 擦写有界等待（超时兜底） ----
 *
 * HAL `stm32h7xx-hal 0.16` 的 `erase_sector()` / `program()` 内部等
 * BSY/WBNE/QW 全是无超时自旋（flash/operations.rs wait_ready 等）。
 * bootlog_append 在 S0 done 之后就被调用，此时 IWDG 还没启动
 * （iwdg_start 在 S1e），Flash 控制器一旦卡在 BSY 就永久停板（实测
 * 串口停在 "S0 done: early uart+led"，无复位循环）。
 *
 * 这里照 HAL 的寄存器时序（RM0433 4.7 / operations.rs 同序）实现带
 * 轮询上限的 bank2 擦除/编程：BSY 或 WBNE/QW 超过上限仍不清、或
 * 错误标志置位 → 返回 false，调用方放弃本次记录继续启动（证据留
 * 串口/灯语），不再永久卡死。
 *
 * 超时按空循环轮次计（S0 阶段 DWT 尚未启用作时基）：轮次上限按最慢
 * 的 HSI 64MHz 估——擦除典型 ~1s，取 2 亿轮（64MHz 下约十几秒量级，
 * 256MHz 下约数秒）远大于正常擦除时间，只有 BSY 卡死才走超时分支。 */

/// 扇区擦除 BSY 轮询上限（轮次）
const FLASH_ERASE_POLL_LIMIT: u32 = 200_000_000;
/// 单次 256-bit 编程 / 写队列排空轮询上限（轮次）
const FLASH_PROGRAM_POLL_LIMIT: u32 = 20_000_000;
/// bank2 基址（Pacer 用 dual-bank：bank2 = 0x0810_0000，扇区 3 = 启动记录）
const FLASH_BANK2_BASE: usize = 0x0810_0000;
/// 256-bit 闪存字写粒度（RM0433 4.3.9，H7 单/双 bank 均为 32 字节）
const FLASH_WRITE_WORD_BYTES: usize = 32;

/// 有界等 BSY 清零：超过 `limit` 轮仍为 1 → false。每 64K 轮喂一次狗
/// （IWDG 未启动时写 KR 无副作用；已启动时擦除期靠 iwdg_slow 放宽）。
unsafe fn flash_wait_bsy_clear(bank: &pac::flash::BANK, limit: u32) -> bool {
    let mut n = limit;
    while bank.sr.read().bsy().bit() {
        if n == 0 {
            return false;
        }
        n -= 1;
        if n & 0xFFFF == 0 {
            iwdg_feed();
        }
    }
    true
}

/// 清全部错误标志（与 HAL clear_error_flags 同字段，写 1 清）
unsafe fn flash_hw_clear_errors(bank: &pac::flash::BANK) {
    bank.sr.modify(|_, w| {
        w.pgserr()
            .set_bit()
            .wrperr()
            .set_bit()
            .strberr()
            .set_bit()
            .incerr()
            .set_bit()
            .operr()
            .set_bit()
            .rdperr()
            .set_bit()
            .rdserr()
            .set_bit()
            .dbeccerr()
            .set_bit()
    });
}

/// 任一 Flash 错误标志是否置位（与 HAL Error::read 同字段）
unsafe fn flash_hw_has_error(bank: &pac::flash::BANK) -> bool {
    let sr = bank.sr.read();
    sr.pgserr().bit()
        || sr.wrperr().bit()
        || sr.strberr().bit()
        || sr.incerr().bit()
        || sr.operr().bit()
        || sr.rdperr().bit()
        || sr.rdserr().bit()
        || sr.dbeccerr().bit()
}

/// bank2 解锁（KEY1/KEY2 序列）。HAL `unlock()` 里有 `assert!(!lock)`，
/// debug 构建解锁失败会 panic——这里改成返回 false 由调用方放弃。
unsafe fn flash_bank2_unlock(bank: &pac::flash::BANK) -> bool {
    bank.keyr.write(|w| unsafe { w.keyr().bits(0x4567_0123) });
    bank.keyr.write(|w| unsafe { w.keyr().bits(0xCDEF_89AB) });
    !bank.cr.read().lock().bit()
}

/// 有界扇区擦除（bank2）。时序与 HAL `erase_sector` 一致，等待全部带
/// 超时。返回 true = 擦除完成且无错误标志。
unsafe fn bootlog_flash_erase(sector: u8) -> bool {
    let bank = unsafe { &*pac::FLASH::ptr() }.bank2();
    // 先挡残留/进行中的 BSY（上一操作超时后还没结束）
    if !flash_wait_bsy_clear(bank, FLASH_PROGRAM_POLL_LIMIT) {
        return false;
    }
    if !flash_bank2_unlock(bank) {
        bank.cr.modify(|_, w| w.lock().set_bit());
        return false;
    }
    flash_hw_clear_errors(bank);
    bank.cr.modify(|_, w| unsafe {
        w.start()
            .set_bit()
            .snb()
            .bits(sector)
            .ser()
            .set_bit()
            .pg()
            .clear_bit()
    });
    let ready = flash_wait_bsy_clear(bank, FLASH_ERASE_POLL_LIMIT);
    let err = flash_hw_has_error(bank);
    bank.cr.modify(|_, w| w.lock().set_bit());
    ready && !err
}

/// 有界 256-bit 编程（bank2，单条 32B 记录 = 一个闪存字）。时序与 HAL
/// `program` 一致：PSIZE=256bit → 写 8 个 32 位字 → 等 WBNE/QW → 等
/// BSY → 查错误标志。`off` 为 bank 内偏移，必须 32 字节对齐。
unsafe fn bootlog_flash_program(off: usize, rec: &[u8; BOOTLOG_SIZE]) -> bool {
    if BOOTLOG_SIZE != FLASH_WRITE_WORD_BYTES || off % FLASH_WRITE_WORD_BYTES != 0 {
        return false;
    }
    let bank = unsafe { &*pac::FLASH::ptr() }.bank2();
    if !flash_wait_bsy_clear(bank, FLASH_PROGRAM_POLL_LIMIT) {
        return false;
    }
    if !flash_bank2_unlock(bank) {
        bank.cr.modify(|_, w| w.lock().set_bit());
        return false;
    }
    flash_hw_clear_errors(bank);
    bank.cr.modify(|_, w| unsafe {
        w.psize()
            .bits(0b11) // 256-bit 闪存字
            .ser()
            .clear_bit()
            .pg()
            .set_bit()
    });
    // 写 CR 必须落到器件内存之后才能写 Flash（防 ProgrammingSequence）
    core::sync::atomic::fence(Ordering::SeqCst);

    let ptr = FLASH_BANK2_BASE as *mut u32;
    let base = off / 4;
    for i in 0..(FLASH_WRITE_WORD_BYTES / 4) {
        let j = i * 4;
        let word = u32::from_le_bytes([rec[j], rec[j + 1], rec[j + 2], rec[j + 3]]);
        unsafe { core::ptr::write_volatile(ptr.add(base + i), word) };
    }
    core::sync::atomic::fence(Ordering::SeqCst);

    // 写缓冲空（WBNE=0）+ 编程队列空（QW=0），带轮询上限
    let mut n = FLASH_PROGRAM_POLL_LIMIT;
    let queue_ok = loop {
        let sr = bank.sr.read();
        if !(sr.wbne().bit_is_set() || sr.qw().bit_is_set()) {
            break true;
        }
        if n == 0 {
            break false;
        }
        n -= 1;
    };
    bank.cr.modify(|_, w| w.pg().clear_bit());
    let ready = flash_wait_bsy_clear(bank, FLASH_PROGRAM_POLL_LIMIT);
    let err = flash_hw_has_error(bank);
    bank.cr.modify(|_, w| w.lock().set_bit());
    queue_ok && ready && !err
}

/// #45：追加写一条启动记录到 bank2 扇区 3。写满整扇区擦除后从头追加
/// （c-wind #45：不为记一步擦一次扇区）。扇区独立（#39 复位记录在扇区 2），
/// 擦除无需保住其他记录。flash 句柄现取（steal+split）——调用点：init
/// 阶段 / panic / HardFault handler；RTIC 单核下不存在并发写（handler
/// 抢占一切）。失败静默——证据留灯语通路。
///
/// #90：擦写走上面的有界版本（bootlog_flash_erase / bootlog_flash_program），
/// 超时放弃本次记录继续启动，不再走 HAL 的无超时自旋（S0 阶段 IWDG 未启动，
/// 卡住即永久停板）。
unsafe fn bootlog_append(rec: &[u8; BOOTLOG_SIZE]) {
    let dp = unsafe { stm32h7xx_hal::pac::Peripherals::steal() };
    let (_bank1, bank2) = dp.FLASH.split();
    if bank2.is_none() {
        return; // 单 bank：无法持久化，只留串口/灯语
    }
    let mut slot = BOOTLOG_SLOT.load(Ordering::Relaxed) as usize;
    if !bootlog_full(slot) {
        // 目标槽必须是擦除态；否则（上次写失败/撕裂）跳到后面第一个擦除态槽
        let next = bootlog_next_write_slot(bootlog_sector_flash());
        if next > slot {
            slot = next;
        }
    }
    if bootlog_full(slot) {
        iwdg_slow();
        let ok = unsafe { bootlog_flash_erase(BOOTLOG_SECTOR) };
        iwdg_restore();
        if !ok {
            return;
        }
        slot = 0;
    }
    iwdg_feed();
    let off = BOOT_BANK2_OFF + BOOTLOG_BASE_OFF + slot * BOOTLOG_SIZE;
    let ok = unsafe { bootlog_flash_program(off, rec) };
    iwdg_feed();
    if ok {
        BOOTLOG_SLOT.store((slot + 1) as u16, Ordering::Relaxed);
    }
}

/// #45 灯语：阶段号快闪 N+1 次（80ms 亮/80ms 灭），panic/HardFault 用
/// 另一种节奏（快速双闪）。**只闪一轮**（正常启动继续走）；死循环
/// （0 字节停住/故障停机）由 boot_led_fault_loop 承担。
/// 0 字节路径：每次启动早期（串口可能没出来）闪一次上次停住的阶段——
/// 启动循环卡在同一阶段时，每次复位都重复同样的闪烁（c-wind #45：
/// 串口一直是 0 字节时，看 PG7 的闪烁次数表示停在哪一步）。
fn boot_led_show(stage: u8, fault: bool) {
    if fault {
        // 故障节奏：80ms 亮/80ms 灭 ×2 + 400ms 停
        early_led(true);
        early_delay(5_000_000);
        early_led(false);
        early_delay(5_000_000);
        early_led(true);
        early_delay(5_000_000);
        early_led(false);
        early_delay(25_000_000);
        return;
    }
    // 闪 (阶段号 + 1) 次：阶段 0 闪 1 次，避免"闪 0 次"看不出来
    for _ in 0..(stage as u32 + 1) {
        early_led(true);
        early_delay(5_000_000); // ~80ms @64MHz
        early_led(false);
        early_delay(5_000_000);
    }
}

/// 故障灯语一轮的"喂狗版"延时：把长延时切成小段，每段之间喂狗。
/// 故障节奏一轮 ~720ms > IWDG 500ms 窗口——只在循环顶部喂狗仍会被
/// 复位（日志被冲掉），必须在亮灭/停顿内部也喂。
fn fault_delay_feed(cycles: u32) {
    // 单段上限：按 64MHz 估 ~50ms（256MHz 下 ~12.5ms），远小于 500ms
    const CHUNK: u32 = 3_200_000;
    let mut left = cycles;
    while left > 0 {
        let n = if left > CHUNK { CHUNK } else { left };
        early_delay(n);
        left -= n;
        iwdg_feed();
    }
}

/// 故障节奏双闪一轮 + 分片喂狗（panic/HardFault/外设失败停机共用）
fn boot_led_fault_cycle_fed() {
    early_led(true);
    fault_delay_feed(5_000_000);
    early_led(false);
    fault_delay_feed(5_000_000);
    early_led(true);
    fault_delay_feed(5_000_000);
    early_led(false);
    fault_delay_feed(25_000_000);
}

/// #45 故障死循环：panic/HardFault 打完 Flash 记录和串口后进入——
/// 故障节奏双闪不停。**循环里必须喂狗**：一轮故障灯语 ≈ 80+80+80+80
/// +400+80+80ms ≈ 880ms，超过 500ms IWDG 窗口——不喂狗会被看门狗
/// 打断重来（表现为灯语节奏被打断/板子反复复位），喂狗保持节奏稳定
/// 可观察（证据已在保留记录里，c-wind #45 允许"打完后仍可停住让
/// 看门狗复位"——这里选择保持灯语持续可观察，等地面介入）。
fn boot_led_fault_loop() -> ! {
    loop {
        iwdg_feed();
        boot_led_fault_cycle_fed();
    }
}

/// confirm 改写持久化记录用的原因码：地面确认属软件动作（abnormal=0）
fn rst_code_prev_confirmed() -> u8 {
    RST_CODE_SW
}

/// S1 细阶段号（core::bootlog 定义，固件侧别名——细化启动定位，
/// 产品审查 2026-12-21：细阶段要写 Flash 启动记录，串口静默时灯语
/// 也能区分停在哪一小步）
use pacer_core::bootlog::{
    STAGE_S1A_PWR_ENTER as BOOT_STAGE_PWR_ENTER, STAGE_S1B_PWR_DONE as BOOT_STAGE_PWR_DONE,
    STAGE_S1C_RCC_ENTER as BOOT_STAGE_RCC_ENTER, STAGE_S1D_RCC_DONE as BOOT_STAGE_RCC_DONE,
};

/// S1 细阶段通用写法：推进 BOOT_STAGE + 落盘 StageEnter 记录 + 串口行。
/// 追加写不擦扇区（仅写满时擦、bootlog_append 内部已放宽看门狗），
/// 单条耗时远小于 500ms 窗口；喂狗由调用方的 early_line/自身覆盖——
/// 这里落在 IWDG 已启动之后，前后各喂一次。
fn bootlog_stage_detail(stage: u8, line: &str) {
    iwdg_feed();
    BOOT_STAGE.store(stage, Ordering::Relaxed);
    let rec = bootlog_encode(KIND_STAGE_ENTER, stage, RST_CODE_NOW.load(Ordering::Relaxed), 0, &[0; 12]);
    unsafe { bootlog_append(&rec) };
    unsafe { early_uart_write(line) };
    iwdg_feed();
}

/// 启动外设自检失败统一处理（产品审查 2026-12-21 新增）：
/// ① 写出 KIND_PERIPH_FAIL Flash 启动记录——data[0]=外设 ID，
///    data[1]=**原因码**（11B data 放不下完整文案，回放按码映射完整
///    文案，产品审查 2026-12-21 二审第 6 项）；② 串口打印外设名 +
///    完整失败原因（USART1 若本身坏了走不到这，Flash+灯语兜底）；
/// ③ 四路电机保持停转——本函数在 init 中调用，PWM 要么还没配（S9
///    前）要么停在 1000us idle（S9 后），RTIC 控制环尚未启动，没有
///    任何路径会推油门；④ 停机等待并持续喂狗（不触发看门狗复位，
///    避免反复复位把失败记录冲掉），PG7 故障灯语持续可观察等地面介入。
fn boot_fail_wait(periph: u8, stage: u8, reason_code: u8, detail: &str) -> ! {
    iwdg_feed();
    BOOT_STAGE.store(stage, Ordering::Relaxed);
    let mut data = [0u8; 12];
    data[0] = periph;
    data[1] = reason_code;
    // data[2..12] 留给动态细节 ASCII（如读到的坏 ID 值），不足补 0
    {
        let r = detail.as_bytes();
        let n = r.len().min(10);
        data[2..2 + n].copy_from_slice(&r[..n]);
    }
    let rec = bootlog_encode(KIND_PERIPH_FAIL, stage, RST_CODE_NOW.load(Ordering::Relaxed), 0, &data);
    unsafe { bootlog_append(&rec) };
    // 串口：early 通路（USART1 若坏了静默返回，Flash+灯语兜底）。
    // 原因文案与回放映射共用 fail_reason_name()——串口看到的即回放
    // 看到的，不出现"串口有回放截断"。
    {
        let mut s = heapless::String::<96>::new();
        let _ = write!(s, "BOOT FAIL: {} {}\r\n", periph_name(periph), fail_reason_name(reason_code));
        if !detail.is_empty() {
            let _ = write!(s, "BOOT FAIL DETAIL: {} {}\r\n", periph_name(periph), detail);
        }
        unsafe { early_uart_write(s.as_str()) };
    }
    // 故障灯语循环：分片喂狗，不让 500ms 窗口被打断（见
    // boot_led_fault_cycle_fed 注释）——失败记录/串口证据留在 Flash，
    // 板子停在等待等地面介入，不因看门狗反复复位冲掉日志。
    loop {
        iwdg_feed();
        boot_led_fault_cycle_fed();
    }
}

/// #43 验收（c-wind 二审）：Flash 落盘请求——CLI 分支（400Hz 中断）只
/// 组请求并低优先级 idle 任务擦写，扇区擦除在控制拍间隙执行。
/// 增益以 **Params 表快照** 传递（CLI 分支抄控制器现值），worker 不需要
/// 碰控制器；hover_thr 用 `set_by_name` 名字寻址。flash 句柄在 Shared
/// 的 `bias_bank` 等资源里（worker lock 使用），不随请求移动。
/// （FlashReq 本体定义在 mod app 内——RTIC Shared 字段要求可见性一致。）


// #39：复位记录编码/解码/更新规则已下沉 pacer-core::rst_store（host 单测），
// 固件侧只保留 Flash 扇区位置与擦写。

/* ---- IWDG: 独立看门狗 500 ms ----
 * LSI 32 kHz, PR = /4 → 8 kHz, RLR = 4000 → 0.5 s。
 * stm32h7xx-hal 0.16 没有 IWDG 封装, 直接写 pac 寄存器:
 *   KR 0x5555 解锁 PR/RLR, KR 0xCCCC 启动, KR 0xAAAA 喂狗。
 * 喂狗点: 主循环每一拍 + BusyDelay 忙等 (初始化/标定这类阻塞流程的延时都从那儿走)。
 * （#53：0bb5084 误把 RLR 改成 2000 且注释写成 /32 → 1 kHz → 2 s，
 * 但 iwdg_start/iwdg_restore 实际写 divide_by4 = 8 kHz，真实超时只有
 * ~250ms；这里恢复 4000，与 README 和 PR #52 的 500ms 结论一致。）
 */
/// 8 kHz 下 4000 个计数 = 500 ms (RLR 12 位, 上限 4095)
const IWDG_RELOAD: u32 = 4000;

#[inline(always)]
fn iwdg() -> &'static pac::iwdg::RegisterBlock {
    unsafe { &*pac::IWDG::ptr() }
}

/// 喂狗 (KR = 0xAAAA)
#[inline(always)]
fn iwdg_feed() {
    iwdg().kr.write(|w| w.key().reset());
}

/// DWT 周期计数 → 微秒（256MHz → /256；32 位计数器微秒域 2^24µs
/// ≈16.78s 回绕——#86 B S13 init 窗口 <1s，配合 wrapping_sub 使用）。
/// 仅 feature `flow_pmw3901` 的 S13 启动段使用。
#[cfg(feature = "flow_pmw3901")]
fn dwt_us() -> u64 {
    (cortex_m::peripheral::DWT::cycle_count() as u64) / 256
}

/// 等 PVU/RVU 清零（有界；三审建议项：iwdg_slow/iwdg_restore 也在
/// 启动记录扇区写满擦除时会走到，那里的无上限自旋同样要兜底）。
/// 返回 false = 超时（寄存器更新位一直不清，LSI 异常或写入不生效）。
fn iwdg_wait_updates() -> bool {
    let r = iwdg();
    let mut g = 0u32;
    while r.sr.read().pvu().bit_is_set() {
        g += 1;
        if g >= IWDG_SR_WAIT_LOOPS {
            return false;
        }
    }
    let mut g = 0u32;
    while r.sr.read().rvu().bit_is_set() {
        g += 1;
        if g >= IWDG_SR_WAIT_LOOPS {
            return false;
        }
    }
    true
}

/// 临时把 IWDG 超时拉长（flash 扇区擦除典型 ~1s, hal 内部自旋无法中途喂狗）。
/// 超时按寄存器设置唯一口径：LSI 32 kHz / 256 = 125 Hz，RLR=0xFFF(4095)
/// → 4095/125 ≈ 32.7 s。（旧的"约 131 秒"说法有误，已按寄存器更正。）
///
/// 解锁用 KR=0x5555（`key().enable()`，RM0433 45.3.6：改 PR/RLR 前必须
/// 先写 0x5555，写其他值会重新保护）。产品审查 2026-12-21 指出的旧
/// bug：这里原来写的是 `key().reset()`（0xAAAA 喂狗）——PR/RLR 一直
/// 处于写保护，超时拉长从未生效，擦除超过 500ms 会被看门狗复位。
/// 顺序：解锁 → 等 PVU → 写 PR → 等 PVU → 写 RLR → 等 RVU → 写
/// 0xAAAA 重新上锁并装满计数器。IWDG 未启动时（diag_no_iwdg 或启动
/// 前的早期记录擦除）这些写入同样无害。
/// **PVU/RVU 等待有上限**（三审建议项）：超时直接返回，不再自旋——
/// 更新位永不清时后续擦除本来也会失败，宁可放弃拉长也不卡死。
fn iwdg_slow() {
    let r = iwdg();
    r.kr.write(|w| w.key().enable()); // KR = 0x5555 解锁 PR/RLR
    if !iwdg_wait_updates() {
        return;
    }
    r.pr.write(|w| w.pr().divide_by256()); // 32 kHz / 256 = 125 Hz
    if !iwdg_wait_updates() {
        return;
    }
    r.rlr.write(|w| unsafe { w.bits(0xFFF) }); // 4095 / 125 Hz ≈ 32.7 s
    let _ = iwdg_wait_updates();
    r.kr.write(|w| w.key().reset()); // 0xAAAA 重新上锁 + 装满计数器
}

/// 恢复正常 IWDG 超时 (500ms) 并装满计数（解锁口径同 `iwdg_slow`，
/// PVU/RVU 等待同样有上限——三审建议项）
fn iwdg_restore() {
    let r = iwdg();
    r.kr.write(|w| w.key().enable()); // KR = 0x5555 解锁 PR/RLR
    if !iwdg_wait_updates() {
        return;
    }
    r.pr.write(|w| w.pr().divide_by4()); // 8 kHz
    if !iwdg_wait_updates() {
        return;
    }
    r.rlr.write(|w| unsafe { w.bits(IWDG_RELOAD) });
    let _ = iwdg_wait_updates();
    r.kr.write(|w| w.key().reset()); // 0xAAAA 重新上锁 + 装满计数器
}

/// LSI 就绪等待上限（复位态 DWT 未启用，按 HSI 64MHz 下 nop 循环估算）：
/// LSI 数据手册最长启动时间 ~130µs，6_000_000 次循环远大于 100ms——
/// 这个上限纯粹是防卡死兜底：LSI 硬件异常永远不 ready 时不再无限等。
const LSI_RDY_WAIT_LOOPS: u32 = 6_000_000;

/// PVU/RVU 更新位等待上限（产品审查 2026-12-21 二审第 2 项：IWDG 启动
/// 后等 PVU/RVU 清零不能无限自旋——LSI 异常/寄存器写不生效时兜底）。
/// LSI 8kHz 下 PVU/RVU 最多 5 个 LSI 周期（~625µs）清零，6_000_000 次
/// 循环（~100ms @HSI）远大于此。
const IWDG_SR_WAIT_LOOPS: u32 = 6_000_000;

/// 启动 IWDG（500ms）。启动后关不掉。启动点在首行日志 + PG7 灯语
/// 之后、电源/时钟初始化之前（产品审查 2026-12-21，改回 cd99729
/// 之前的位置）：IWDG 由独立 LSI 驱动（RM0433 45.1），写 0xCCCC 时
/// 硬件强制打开 LSI（RM0433 8.5.2），不需要先完成 PLL/时钟树初始化
/// ——放回时钟配置之前，电源/时钟初始化卡死同样受 500ms 看门狗
/// 保护，复位后能靠启动记录+灯语定位。之后的初始化与标定都要走
/// BusyDelay，靠那里的喂狗撑住。
///
/// 返回 true=看门狗确认启动（KR 已写 0xCCCC）；false=配置失败（LSI
/// 始终不 ready 或 PVU/RVU 超时）。LSI 超时分支也写 0xCCCC 强启
/// （RM0433 8.5.2：0xCCCC 硬件强制开 LSI）——产品审查 2026-12-21
/// 二审第 2 项：旧版超时后直接 return，看门狗实际没启动，但调用方
/// 仍打 "S1f: iwdg done"，两处自相矛盾且失去看门狗保护。false 时
/// 调用方写启动记录+停机等待（唯一保护手段失效不能继续启动）。
fn iwdg_start() -> bool {
    let r = iwdg();
    // LSI 就绪再启动（产品审查 2026-12-21）：0xCCCC 会硬件强制开
    // LSI，但 PVU/RVU 更新位与计数器都由 LSI 驱动——LSI 未就绪时
    // 写 PR/RLR 不生效、等待位也不清。显式置位 RCC_CSR.LSION 并等
    // LSIRDY；超时也写 0xCCCC 强启（硬件强制开 LSI），PR/RLR 可能
    // 没配上（默认 4ms 超时窗口），比没有看门狗强。
    let rcc = unsafe { &*pac::RCC::ptr() };
    rcc.csr.modify(|_, w| w.lsion().on());
    let mut guard = 0u32;
    while rcc.csr.read().lsirdy().bit_is_clear() {
        guard += 1;
        if guard >= LSI_RDY_WAIT_LOOPS {
            // LSI 始终不 ready：仍写 0xCCCC（硬件强制开 LSI），
            // 但 PR/RLR 配置不再继续（等 PVU/RVU 会死等）。
            r.kr.write(|w| w.key().start());
            return false;
        }
    }
    // ST 正确顺序（RM0433 45.3.3 不使用窗口）：先写 0xCCCC 启动
    // IWDG，再写 0x5555 解锁 PR/RLR，配置后等更新位清零。启动之前
    // PVU/RVU 不会清零，必须在启动后再等，否则死循环。
    r.kr.write(|w| w.key().start()); // 0xCCCC 启动看门狗
    r.kr.write(|w| w.key().enable()); // 0x5555 解锁 PR/RLR
    r.pr.write(|w| w.pr().divide_by4()); // 32 kHz / 4 = 8 kHz
    r.rlr.write(|w| unsafe { w.bits(IWDG_RELOAD) });
    let mut g1 = 0u32;
    while r.sr.read().pvu().bit_is_set() {
        g1 += 1;
        if g1 >= IWDG_SR_WAIT_LOOPS {
            return false;
        }
    }
    let mut g2 = 0u32;
    while r.sr.read().rvu().bit_is_set() {
        g2 += 1;
        if g2 >= IWDG_SR_WAIT_LOOPS {
            return false;
        }
    }
    r.kr.write(|w| w.key().reset()); // 0xAAAA 装满计数器
    true
}

/// I2C 总线空闲等待（有界超时，DWT 周期计数）。HAL 的 write_read 内部
/// busy_wait 只在 BERR/ARLO/NACK 时返回 Err，SDA/SCL 被物理拉死且无错误
/// 标志时会无限自旋——这里在每次 I2C 检测前先做有界预检，卡死时返回
/// 一个可落盘、可打串口的明确失败，而不是等 IWDG 500ms 复位（那样
/// 打不出外设名和原因）。DWT 在 S2 已启用。256MHz 下 ~10ms 上限。
const I2C_BUSY_WAIT_CYCLES: u32 = 2_560_000;

fn i2c_bus_free_timeout() -> bool {
    let i2c = unsafe { &*pac::I2C1::ptr() };
    let start = cortex_m::peripheral::DWT::cycle_count();
    while i2c.isr.read().busy().bit_is_set() {
        if cortex_m::peripheral::DWT::cycle_count().wrapping_sub(start) >= I2C_BUSY_WAIT_CYCLES {
            return false;
        }
    }
    true
}

/* ---- 电池 ADC：寄存器级驱动（PB1/ADC1_IN5）----
 * 产品审查 2026-12-21 二审第 4 项：HAL 的 Adc::adc1()（power_up 等
 * LDORDY / calibrate 等 ADCAL / enable 等 ADRDY，adc.rs:677/739）和
 * OneShot::read（内部 block! 无限自旋）都是无超时阻塞——硬件异常时
 * 打不出外设名和原因就被看门狗复位。这里全部换成寄存器级操作 +
 * DWT 超时 + 等待期喂狗（序列按 RM0433 25.4.6/25.4.8/25.4.9/25.4.16）。
 * 前置条件：RCC.D3CCIPR.ADCSSEL 已切 PER（init 里先改）、ADC12 AHB
 * 时钟已使能（ccdr.peripheral.ADC12.enable()）。
 * 内核时钟 = per_ck（HSI 64MHz 复位默认），PRESC=/4 → f_ADC=16MHz，
 * BOOST 按 rev V 表设 lt12_5..lt50 区间（16MHz→lt25）。 */

/// ADC 等待超时（周期数，256MHz 下 ~50ms）
const ADC_WAIT_TIMEOUT: u32 = 12_800_000;

#[inline]
fn adc_wait<F: Fn() -> bool>(timeout_fn: F) -> bool {
    iwdg_feed();
    let start = cortex_m::peripheral::DWT::cycle_count();
    while timeout_fn() {
        if cortex_m::peripheral::DWT::cycle_count().wrapping_sub(start) >= ADC_WAIT_TIMEOUT {
            return false;
        }
        iwdg_feed();
    }
    true
}

/// 电池 ADC 寄存器级驱动（零状态，全静态访问 pac 寄存器）
struct BatAdc;

impl BatAdc {
    /// 使能 AHB 时钟 + 退出 deep power down + 稳压开启 + 校准。
    /// 调用前提：ADC12 外设时钟尚未使能（本函数完成 enable+reset）。
    /// 返回 Err=超时（LDORDY/ADCAL 没有按时完成）。
    fn init() -> Result<(), ()> {
        let rcc = unsafe { &*pac::RCC::ptr() };
        // AHB 时钟使能 + 复位（等价 ccdr.peripheral.ADC12.enable().reset()）
        rcc.ahb1rstr.modify(|_, w| w.adc12rst().set_bit());
        rcc.ahb1rstr.modify(|_, w| w.adc12rst().clear_bit());
        rcc.ahb1enr.modify(|_, w| w.adc12en().set_bit());
        let _ = rcc.ahb1enr.read(); // 读回同步（RM0433 8.5.13 使能后需读回）

        let adc1 = unsafe { &*pac::ADC1::ptr() };
        // 25.4.6 稳压开启：DEEPPWD=0 → ADVREGEN=1
        adc1.cr.modify(|_, w| w.deeppwd().clear_bit());
        adc1.cr.modify(|_, w| w.advregen().set_bit());
        // 等 LDORDY（rev V 有此位，isr bit12）
        if !adc_wait(|| adc1.isr.read().bits() & 0x1000 == 0) {
            return Err(());
        }
        // 25.4.8 校准（单端、全通道）：ADCALDIF=0 ADCALLIN=1 → ADCAL=1
        adc1.cr.modify(|_, w| w.adcaldif().clear_bit().adcallin().set_bit());
        adc1.cr.modify(|_, w| w.adcal().set_bit());
        if !adc_wait(|| adc1.cr.read().adcal().bit_is_set()) {
            return Err(());
        }
        Ok(())
    }

    /// 配置 + 使能（校准成功后调用）。返回 Err=超时（ADRDY 没置位）。
    fn enable() -> Result<(), ()> {
        let adc1 = unsafe { &*pac::ADC1::ptr() };
        let common = unsafe { &*pac::ADC12_COMMON::ptr() };
        // 分频：ker_ck(per_ck=64MHz 复位默认)/4 = 16MHz f_ADC
        // （HAL pac 里 ADC12_COMMON 用 adc3_common 布局，PRESC_A 在其 ccr 模块）
        use stm32h7xx_hal::pac::adc3_common::ccr::PRESC_A;
        common.ccr.modify(|_, w| w.presc().variant(PRESC_A::Div4));
        // BOOST（rev V）：16MHz → lt25
        adc1.cr.modify(|_, w| w.boost().lt25());
        // 25.4.9 使能：清 ADRDY → ADEN=1 → 等 ADRDY=1 → 再清一次
        adc1.isr.modify(|_, w| w.adrdy().set_bit());
        adc1.cr.modify(|_, w| w.aden().set_bit());
        if !adc_wait(|| adc1.isr.read().adrdy().bit_is_clear()) {
            return Err(());
        }
        adc1.isr.modify(|_, w| w.adrdy().set_bit());
        // 单次转换 + 软件触发 + 禁连续
        adc1.cfgr.modify(|_, w| w.cont().clear_bit().exten().disabled().discen().set_bit());
        // 12bit 分辨率（RES=00）
        adc1.cfgr.modify(|_, w| unsafe { w.res().bits(0) });
        // 采样时间：IN5 → SMPR1.SMP5 = T_64（编码 6；通道 5 ≤9 在 SMPR1）
        adc1.smpr1.modify(|_, w| w.smp5().bits(6));
        // 通道预选（PCSEL bit5）+ 规则序列：L=0（1 转换），SQ1=IN5
        adc1.pcsel.modify(|r, w| unsafe { w.pcsel().bits(r.pcsel().bits() | (1 << 5)) });
        adc1.sqr1.modify(|_, w| unsafe { w.sq1().bits(5).l().bits(0) });
        Ok(())
    }

    /// 启动一次转换（PB1=ADC1_IN5）
    fn start_conversion() {
        let adc1 = unsafe { &*pac::ADC1::ptr() };
        adc1.cr.modify(|_, w| w.adstart().set_bit());
    }

    /// 非阻塞读（转换完成返回值，否则 None）
    fn read_sample() -> Option<u32> {
        let adc1 = unsafe { &*pac::ADC1::ptr() };
        if adc1.isr.read().eoc().bit_is_set() {
            let v = adc1.dr.read().bits();
            Some(v)
        } else {
            None
        }
    }

    /// 带超时的完整一次采样（启动 + 有界轮询）。等待期喂狗。
    /// 返回 Err=启动或转换超时。
    fn sample_bounded() -> Result<u32, ()> {
        let adc1 = unsafe { &*pac::ADC1::ptr() };
        // 前置：无转换进行中（ADSTART 已清）——上一次转换没结束时
        // 写 ADSTART 无效（RM0433），有界等待其清零。
        if !adc_wait(|| adc1.cr.read().adstart().bit_is_set()) {
            return Err(());
        }
        Self::start_conversion();
        let start = cortex_m::peripheral::DWT::cycle_count();
        loop {
            if let Some(v) = Self::read_sample() {
                // 读后清 EOC（EOC 由读 DR 清除/或写 1 清——HAL 配置
                // 默认 EOSMP/EOC 写 1 清，读 DR 在单次模式下也清 EOC）
                adc1.isr.modify(|_, w| w.eoc().set_bit());
                return Ok(v);
            }
            if cortex_m::peripheral::DWT::cycle_count().wrapping_sub(start) >= ADC_WAIT_TIMEOUT {
                return Err(());
            }
            iwdg_feed();
        }
    }
}

/// delay (DWT 忙等, 精确微秒)
struct BusyDelay {
    ticks_per_us: u32,
}

impl DelayUs for BusyDelay {
    fn delay_us(&mut self, us: u32) {
        // 忙等期间也喂狗: 标定 (500 次 × 5ms) 这类阻塞流程要走好几秒,
        // 单次等待最长约 50ms, 首尾各喂一次就够, 不在等待循环里写寄存器 (会拉长延时)。
        iwdg_feed();
        let ticks = us * self.ticks_per_us;
        let start = cortex_m::peripheral::DWT::cycle_count();
        while cortex_m::peripheral::DWT::cycle_count().wrapping_sub(start) < ticks {}
        iwdg_feed();
    }
}

impl stm32h7xx_hal::hal::blocking::delay::DelayUs<u8> for BusyDelay {
    fn delay_us(&mut self, us: u8) {
        DelayUs::delay_us(self, us as u32)
    }
}

/// #77：VL53L1X 驱动的 DelayUs（驱动自带 trait，与 embedded-hal 同名
/// 方法歧义时用完全限定调用）
impl pacer_core::vl53l1x::DelayUs for BusyDelay {
    fn delay_us(&mut self, us: u32) {
        DelayUs::delay_us(self, us)
    }
}

/* ---- 寄存器级 I2C 传输（I2C1，IMU 用）----
 * 产品审查 2026-12-21 二审第 4 项：HAL 的 write/read 内部 busy_wait
 * （等 START 清除 i2c.rs:423/455、等 TXIS/RXNE/TCR/STOPF、等总线空闲
 * i2c.rs:125-146）都没有超时——SDA/SCL 物理拉死或器件卡死时无限自旋，
 * IWDG 500ms 复位后打不出外设名和原因。I2C 外设的时序配置仍由 HAL
 * `I2C1.i2c(...)` 完成（TIMINGR/滤波/时钟使能），传输本身全部走这里的
 * 寄存器级函数：每个等待点 DWT 超时 + 喂狗，超时/NACK/BERR/ARLO 返回
 * 明确错误（调用方转成对应外设失败落盘+停机）。
 * 序列按 RM0433 52.4.7/52.4.8/52.4.9（软件触发 + AUTOEND）。 */

/// I2C 等待超时（周期数）。256MHz 下 ~5ms：400kHz 下一字节 ~22.5µs，
/// 14 字节读 ~320µs，5ms 上限已含最坏总线拉扯（时钟延展 25 倍余量）。
const I2C_XFER_TIMEOUT: u32 = 1_280_000;

/// 清错误与停止标志（NACKF/BERR/ARLO/OVR/TIMEOUT/STOP）
///
/// 三审非阻塞建议（2026-12-21）：原来只清 NACKF/ARLO/TIMEOUT/STOP，
/// 注释却写了"清 BERR"——BERR 只能由软件写 ICR.BERRCF 清除（RM0433
/// 47.4.10），不写就永久保持，之后每次传输都会被 `i2c_wait` 立刻判错、
/// 总线再也恢复不了（不会卡死，但错误无法自愈）。这里补上 berrcf。
fn i2c_clear_errors() {
    let i2c = unsafe { &*pac::I2C1::ptr() };
    i2c.icr.write(|w| {
        w.berrcf()
            .set_bit()
            .nackcf()
            .set_bit()
            .arlocf()
            .set_bit()
            .ovrcf()
            .set_bit()
            .timoutcf()
            .set_bit()
            .stopcf()
            .set_bit()
    });
}

/// 等待总线空闲（有界）。Err=超时。
fn i2c_wait_bus_free() -> Result<(), ()> {
    let i2c = unsafe { &*pac::I2C1::ptr() };
    iwdg_feed();
    let start = cortex_m::peripheral::DWT::cycle_count();
    while i2c.isr.read().busy().bit_is_set() {
        if cortex_m::peripheral::DWT::cycle_count().wrapping_sub(start) >= I2C_XFER_TIMEOUT {
            return Err(());
        }
        iwdg_feed();
    }
    Ok(())
}

/// 等待一个 ISR 条件（有界 + 喂狗）。cond 返回 true 表示继续等。
fn i2c_wait<F: Fn() -> bool>(cond: F) -> Result<(), ()> {
    let i2c = unsafe { &*pac::I2C1::ptr() };
    iwdg_feed();
    let start = cortex_m::peripheral::DWT::cycle_count();
    loop {
        let isr = i2c.isr.read();
        if isr.berr().is_error() || isr.arlo().is_lost() || isr.nackf().bit_is_set() {
            i2c_clear_errors();
            return Err(());
        }
        if !cond() {
            return Ok(());
        }
        if cortex_m::peripheral::DWT::cycle_count().wrapping_sub(start) >= I2C_XFER_TIMEOUT {
            return Err(());
        }
        iwdg_feed();
    }
}

/// 发送 START + 地址（写方向），返回是否成功。调用前必须确认总线空闲。
fn i2c_start_write(addr7: u8, nbytes: usize) -> Result<(), ()> {
    let i2c = unsafe { &*pac::I2C1::ptr() };
    i2c.cr2.write(|w| {
        w.sadd()
            .bits((addr7 as u16) << 1)
            .rd_wrn()
            .write()
            .nbytes()
            .bits(nbytes as u8)
            .start()
            .set_bit()
            .autoend()
            .set_bit()
    });
    i2c_wait(|| i2c.isr.read().txis().bit_is_clear())
}

/// 发送 START + 地址（读方向）。等待 RXNE 或 TCR（nbytes>255 时）。
fn i2c_start_read(addr7: u8, nbytes: usize) -> Result<(), ()> {
    let i2c = unsafe { &*pac::I2C1::ptr() };
    i2c.cr2.write(|w| {
        w.sadd()
            .bits((addr7 as u16) << 1)
            .rd_wrn()
            .read()
            .nbytes()
            .bits(nbytes as u8)
            .start()
            .set_bit()
            .autoend()
            .set_bit()
    });
    i2c_wait(|| i2c.isr.read().rxne().bit_is_clear())
}

/// 寄存器写：addr 写 bytes（单次 START，AUTOEND）
///
/// **TXIS 必须在写字节之前等**（产品审查 2026-12-21 三审阻断项 1）：
/// AUTOEND 模式下 NBYTES 计满后硬件直接发 STOP 并置 STOPF，最后一个
/// 字节写进 TXDR 之后 TXIS 不会再置位——写成"写后等 TXIS"时每一次
/// 写寄存器都会在超时后返回 Err，正常板子的 IMU 初始化直接失败停机。
/// HAL `i2c.rs:572-583` 同样是写前等 TXIS。
fn i2c_reg_write(addr7: u8, bytes: &[u8]) -> Result<(), ()> {
    let i2c = unsafe { &*pac::I2C1::ptr() };
    i2c_wait_bus_free()?;
    i2c_start_write(addr7, bytes.len())?;
    for &b in bytes {
        // 地址 ACK 后 TXIS 置位（TXDR 空且可写）；每字节前等
        i2c_wait(|| i2c.isr.read().txis().bit_is_clear())?;
        i2c.txdr.write(|w| w.txdata().bits(b));
    }
    // 等 STOPF（AUTOEND 自动发停止）
    i2c_wait(|| i2c.isr.read().stopf().bit_is_clear())?;
    i2c_clear_errors();
    Ok(())
}

/// 寄存器读（write-then-read 两段式）：先写寄存器地址（写段 AUTOEND
/// 发 STOP，读段重新 START——ICM20948 标准随机读时序），再读。
/// TXIS 等待同样在写字节**之前**（三审阻断项 1；单字节写段写完后
/// TXIS 不再置位，AUTOEND 直接发 STOP 置 STOPF，写后等一定超时）。
fn i2c_reg_read(addr7: u8, reg: u8, buf: &mut [u8]) -> Result<(), ()> {
    let i2c = unsafe { &*pac::I2C1::ptr() };
    i2c_wait_bus_free()?;
    // 写阶段：1 字节寄存器地址
    i2c_start_write(addr7, 1)?;
    i2c_wait(|| i2c.isr.read().txis().bit_is_clear())?;
    i2c.txdr.write(|w| w.txdata().bits(reg));
    // 等 STOPF（写段结束）
    i2c_wait(|| i2c.isr.read().stopf().bit_is_clear())?;
    i2c_clear_errors();
    i2c_wait_bus_free()?;
    // 读阶段
    i2c_start_read(addr7, buf.len())?;
    for b in buf.iter_mut() {
        i2c_wait(|| i2c.isr.read().rxne().bit_is_clear())?;
        *b = i2c.rxdr.read().rxdata().bits();
    }
    i2c_wait(|| i2c.isr.read().stopf().bit_is_clear())?;
    i2c_clear_errors();
    Ok(())
}

/* ---- 16 位寄存器地址版（VL53L1X 用，#77）----
 * VL53L1X 寄存器空间 16 位（与 ICM20948 的 8 位不同）：写段先发
 * reg_hi/reg_lo 两字节再发数据；读段写 2 字节地址后 repeated 流程
 * 同上（write-then-read 两段式，VL53L1X 支持 STOP 后重新 START）。
 * 超时/喂狗/错误清除与 8 位版同一套。
 * #85 复验阻塞 1：ToF 整链路在默认关闭的 feature `tof_vl53l1x`
 * 之下——不开 feature 时这些函数不编译（避免 dead_code）。 */
#[cfg(feature = "tof_vl53l1x")]
fn i2c_reg_write16(addr7: u8, reg: u16, bytes: &[u8]) -> Result<(), ()> {
    let i2c = unsafe { &*pac::I2C1::ptr() };
    i2c_wait_bus_free()?;
    i2c_start_write(addr7, bytes.len() + 2)?;
    for b in [(reg >> 8) as u8, (reg & 0xFF) as u8].iter().chain(bytes.iter()) {
        i2c_wait(|| i2c.isr.read().txis().bit_is_clear())?;
        i2c.txdr.write(|w| w.txdata().bits(*b));
    }
    i2c_wait(|| i2c.isr.read().stopf().bit_is_clear())?;
    i2c_clear_errors();
    Ok(())
}

#[cfg(feature = "tof_vl53l1x")]
fn i2c_reg_read16(addr7: u8, reg: u16, buf: &mut [u8]) -> Result<(), ()> {
    let i2c = unsafe { &*pac::I2C1::ptr() };
    i2c_wait_bus_free()?;
    // 写阶段：2 字节寄存器地址
    i2c_start_write(addr7, 2)?;
    i2c_wait(|| i2c.isr.read().txis().bit_is_clear())?;
    i2c.txdr.write(|w| w.txdata().bits((reg >> 8) as u8));
    i2c_wait(|| i2c.isr.read().txis().bit_is_clear())?;
    i2c.txdr.write(|w| w.txdata().bits((reg & 0xFF) as u8));
    i2c_wait(|| i2c.isr.read().stopf().bit_is_clear())?;
    i2c_clear_errors();
    i2c_wait_bus_free()?;
    // 读阶段
    i2c_start_read(addr7, buf.len())?;
    for b in buf.iter_mut() {
        i2c_wait(|| i2c.isr.read().rxne().bit_is_clear())?;
        *b = i2c.rxdr.read().rxdata().bits();
    }
    i2c_wait(|| i2c.isr.read().stopf().bit_is_clear())?;
    i2c_clear_errors();
    Ok(())
}

/// I2cDev 适配器：传输走寄存器级实现（带超时），HAL I2c 句柄只用于
/// 完成时序/时钟配置（构造后不再调用其阻塞传输方法）。
struct HalI2c {
    _hal: core::mem::ManuallyDrop<stm32h7xx_hal::i2c::I2c<stm32h7xx_hal::device::I2C1>>,
}

impl I2cDev for HalI2c {
    type Error = ();
    fn write_reg(&mut self, reg: u8, val: u8) -> Result<(), Self::Error> {
        i2c_reg_write(IMU_ADDR, &[reg, val]).map_err(|_| ())
    }
    fn read_regs(&mut self, reg: u8, buf: &mut [u8]) -> Result<(), Self::Error> {
        i2c_reg_read(IMU_ADDR, reg, buf).map_err(|_| ())
    }
}

impl HalI2c {
    /// 总线级探测 (CLI `scan`): 对任意 7 位地址做 1 字节 write_read
    fn probe(&mut self, addr: u8) -> Result<(), ()> {
        let mut b = [0u8; 1];
        i2c_reg_read(addr, 0x00, &mut b)
    }
}

/// VL53L1X I2cDev16 适配器（#77）：16 位寄存器地址，走寄存器级
/// 传输函数（带超时+喂狗）。地址由固件持有（CFG_TOF_I2C_ADDR）。
/// #85 复验阻塞 1：仅 feature `tof_vl53l1x` 下编译。
#[cfg(feature = "tof_vl53l1x")]
struct HalI2c16 {
    addr7: u8,
}

#[cfg(feature = "tof_vl53l1x")]
impl pacer_core::vl53l1x::I2cDev16 for HalI2c16 {
    type Error = ();
    fn write_regs(&mut self, reg: u16, data: &[u8]) -> Result<(), Self::Error> {
        i2c_reg_write16(self.addr7, reg, data).map_err(|_| ())
    }
    fn read_regs(&mut self, reg: u16, buf: &mut [u8]) -> Result<(), Self::Error> {
        i2c_reg_read16(self.addr7, reg, buf).map_err(|_| ())
    }
}

/// #85 复验阻塞 1/4：ToF 驱动 + 诊断状态收敛为单一 Local 资源。
/// feature `tof_vl53l1x` 下是完整状态（驱动实例 + 最近一帧透传 +
/// I2C 错误计数，tofdiag/状态行查询）；不开 feature 时是空元组——
/// RTIC task 属性与解构清单不用 cfg 切换（宏属性内无法放 #[cfg]），
/// 仅类型随 feature 变化，未启用时启动输出/飞行行为与 master 逐字
/// 一致（不驱动 PB5、不访问 0x29、无 S12、状态行无 tof 字段）。
#[cfg(feature = "tof_vl53l1x")]
struct TofDiag {
    /// VL53L1X 驱动实例（None=启动自检失败/未装——缺席不阻断启动）
    drv: Option<Vl53l1x<HalI2c16>>,
    /// 最近一帧 RANGESTATUS 原始值 + 短码（tofdiag/状态行透传）
    status_raw: u8,
    status_code: &'static str,
    /// 最近一帧信号率/环境光率（MCPS，诊断透传）
    signal_mcps: f32,
    ambient_mcps: f32,
    /// I2C 传输错误累计（data_ready/read_frame 失败；tofdiag 可见）
    i2c_err: u32,
}

#[cfg(feature = "tof_vl53l1x")]
type TofDiagState = TofDiag;
#[cfg(not(feature = "tof_vl53l1x"))]
type TofDiagState = ();

/* ---- #86 B：PMW3901 光流 SPI 适配器 + 诊断状态 ----
 * 整段在默认关闭的 feature `flow_pmw3901` 之下——不开 feature 时
 * 这些类型/函数不编译（避免 dead_code），启动输出与飞行行为与
 * master 逐字一致。 */

/// SPI1 时钟（config 常量占位 2MHz；Bitcraze 用 4MHz，上板按信号
/// 质量调整）。
#[cfg(feature = "flow_pmw3901")]
const FLOW_SPI_HZ: u32 = config::CFG_FLOW_SPI_HZ;

/// SPI 单字节传输超时（周期数，256MHz 下 ~5ms；2MHz 一字节 4µs，
/// 5ms 上限与 I2C 寄存器级实现同一纪律）。
#[cfg(feature = "flow_pmw3901")]
const SPI_XFER_TIMEOUT: u32 = 1_280_000;

/// PMW3901 SpiDev 适配器：stm32h7xx-hal SPI1（u8 全双工，nb 接口）
/// + CS GPIO。`xfer` 有界等待（DWT 超时 + 喂狗），CS 由驱动状态机
/// 控制翻转。
#[cfg(feature = "flow_pmw3901")]
struct HalSpi {
    spi: stm32h7xx_hal::spi::Spi<
        stm32h7xx_hal::pac::SPI1,
        stm32h7xx_hal::spi::Enabled,
        u8,
    >,
    cs: PE2<Output<PushPull>>,
}

#[cfg(feature = "flow_pmw3901")]
impl PmwSpiDev for HalSpi {
    type Error = ();
    fn xfer(&mut self, b: u8) -> Result<u8, ()> {
        use embedded_hal::spi::FullDuplex;
        let start = cortex_m::peripheral::DWT::cycle_count();
        loop {
            match self.spi.send(b) {
                Ok(()) => break,
                Err(NbError::WouldBlock) => {
                    if cortex_m::peripheral::DWT::cycle_count().wrapping_sub(start)
                        >= SPI_XFER_TIMEOUT
                    {
                        return Err(());
                    }
                    iwdg_feed();
                }
                Err(_) => return Err(()),
            }
        }
        loop {
            match self.spi.read() {
                Ok(v) => return Ok(v),
                Err(NbError::WouldBlock) => {
                    if cortex_m::peripheral::DWT::cycle_count().wrapping_sub(start)
                        >= SPI_XFER_TIMEOUT
                    {
                        return Err(());
                    }
                    iwdg_feed();
                }
                Err(_) => return Err(()),
            }
        }
    }
    fn cs_low(&mut self) {
        self.cs.set_low();
    }
    fn cs_high(&mut self) {
        self.cs.set_high();
    }
}

/// #86 B：光流驱动 + 换算/积分/仲裁状态收敛为单一 Local 资源（
/// TofDiag 同款模式）。feature `flow_pmw3901` 下是完整状态；不开
/// feature 时是空元组——RTIC task 属性与解构清单不用 cfg 切换，
/// 仅类型随 feature 变化，未启用时启动输出/飞行行为与 master 逐字
/// 一致（不访问 SPI1、无 S13、无 flowdiag 输出）。
#[cfg(feature = "flow_pmw3901")]
struct FlowDiag {
    /// PMW3901 驱动实例（None=启动自检失败/未装——缺席不阻断启动）
    drv: Option<Pmw3901<HalSpi>>,
    /// A 部分换算配置（count_scale 等芯片相关参数）
    cfg: OpticalFlowConfig,
    /// A 部分速度积分器（相对位移 + 定点原点，与 #79 家点无关）
    itg: OpticalFlowIntegrator,
    /// A 部分光流/GPS 互斥仲裁器
    arb: FlowGpsArbiter,
    /// 最近一帧运动计数 + 质量（flowdiag 透传）
    last_dx: i16,
    last_dy: i16,
    last_quality: u8,
    /// 最近一帧换算后的世界系速度（m/s，flowdiag 透传）
    last_vx: f32,
    last_vy: f32,
    /// 最近一帧完成时刻（帧间隔计算）
    last_frame_us: Option<u64>,
    /// 最近一次有效换算时刻（CFG_FLOW_LOST_S 失效窗判定）
    last_good_us: Option<u64>,
    /// 光流位置跳变防御参照（clamp_flow_jump）
    prev_pos: Option<(f32, f32)>,
    /// 最近有效光流位置输出（帧间 sticky，与 pos_boundary peek 语义
    /// 一致；超窗 None）
    last_out: Option<(PosVel, u64)>,
    /// 光流链路不健康（质量低/丢帧超窗——诊断与降级可见）
    unhealthy: bool,
    /// 当前活跃位置源（flowdiag 透传）
    active_src: PosSourceKind,
    /// 成功帧数 / 总线错误累计（flowdiag 透传）
    frames: u32,
    bus_err: u32,
}

#[cfg(feature = "flow_pmw3901")]
type FlowDiagState = FlowDiag;
#[cfg(not(feature = "flow_pmw3901"))]
type FlowDiagState = ();

/// ESC duty 换算 + 4 通道输出宏 (CH1-3 ComplementaryDisabled, CH4 ComplementaryImpossible)
/// #35：控制输出按 num_motors 报实际通道数，本步仍只写现有 TIM1 四路
/// （有效通道恒 4）；换六旋翼时扩展这里，不改控制律。
macro_rules! esc_set {
    ($fl:expr, $fr:expr, $rl:expr, $rr:expr, $motor:expr) => {{
        let unit = $fl.get_max_duty() / 20_000; // 1μs duty
        debug_assert!($motor.num_motors <= $motor.motors.len());
        $fl.set_duty(unit * power_to_pulse($motor.motors[0]));
        $fr.set_duty(unit * power_to_pulse($motor.motors[1]));
        $rl.set_duty(unit * power_to_pulse($motor.motors[2]));
        $rr.set_duty(unit * power_to_pulse($motor.motors[3]));
    }};
}

macro_rules! esc_idle {
    ($fl:expr, $fr:expr, $rl:expr, $rr:expr) => {{
        let duty_min = $fl.get_max_duty() / 20; // 1000μs
        $fl.set_duty(duty_min);
        $fr.set_duty(duty_min);
        $rl.set_duty(duty_min);
        $rr.set_duty(duty_min);
    }};
}

/* ---- #28：控制拍耗时度量（DWT 周期计数）----
 * 记录每拍耗时与峰值。数值在真机 dump/status 上读出；本机无法实测，
 * 未注明实测结论前不得把任何数字当作已验证的时序数据。 */
static TICK_CYCLES_LAST: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
static TICK_CYCLES_MAX: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
static TICK_CYCLES_OVER: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

fn tick_timing_record(start_cycles: u32) {
    let end = cortex_m::peripheral::DWT::cycle_count();
    let dt = end.wrapping_sub(start_cycles);
    TICK_CYCLES_LAST.store(dt, core::sync::atomic::Ordering::Relaxed);
    TICK_CYCLES_MAX.fetch_max(dt, core::sync::atomic::Ordering::Relaxed);
    // 超一拍预算（640_000 周期 = 2.5ms @256MHz）即计数；
    // 上电首拍 DWT 起点可能为 0，个别偏差属正常，看趋势。
    if dt > TICK_BUDGET_CYCLES {
        TICK_CYCLES_OVER.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
    }
}

// 一拍预算（周期数）= 256 MHz / 400 Hz = 640_000
const TICK_BUDGET_CYCLES: u32 = 640_000;

/// #37：读成功但数据连续不变的拍数上限（400Hz 下 1000 拍 = 2.5s）。
/// I2C 挂死/传感器锁死时数据一字节不变；超过即按 IMU 不健康处理
/// （imu_ok=false，与 I2C 读失败同一处置）。
const IMU_STALE_LIMIT: u32 = 1000;

/// 融合姿态角自动日志节流：每 N 拍打一行（400Hz / 20 = 20Hz）。
/// 只打滤波后的 R/P/Y 角度，不带原始六轴/磁力计，串口带宽占用很低；
/// 嫌密就把这个值调大（40 → 10Hz）。
const IMU_AUTO_LOG_EVERY: u32 = 20;

/* ---- #29：USART1 发送缓冲队列 — 控制中断里不再阻塞发送 ----
 *
 * 控制拍内所有 USART1 输出（CLI 回复、1Hz 状态、MAVLink）改为入队
 * （push_str/push_bytes），每拍开头 drain 一次非阻塞清空 FIFO。
 * 115200 下 ~87μs/字节：一行状态/一帧 MAVLink（毫秒级）不再占用
 * 控制拍。队列满时丢弃并计数（tx_overflow），可见于 dump/sysinfo。
 * init 阶段（RTIC 启动前）与 reboot 前仍用 write_blocking——那时
 * 没有 400Hz 节拍在跑，阻塞无碍。CLI/状态/MAVLink 三路都保留。
 */
struct UartTxQueue {
    tx: stm32h7xx_hal::serial::Tx<pac::USART1>,
    /// 容量取 16KB：`log` 命令一次性导出 256 条记录（≈10KB）要完整
    /// 入队再逐拍 drain，1KB 会溢出丢字节（审查发现 #40 缺口）。
    /// H743 RAM 充裕，16KB 静态缓冲可承受。
    buf: heapless::Deque<u8, 16384>,
    overflow: u32,
}

impl UartTxQueue {
    fn new(tx: stm32h7xx_hal::serial::Tx<pac::USART1>) -> Self {
        UartTxQueue { tx, buf: heapless::Deque::new(), overflow: 0 }
    }

    /// 入队一段 ASCII（非阻塞，队列满时丢弃尾部并计数）
    fn push_str(&mut self, s: &str) {
        self.push_bytes(s.as_bytes());
    }

    /// 剩余可入队字节数（#40 分批导出用）
    fn free(&self) -> usize {
        self.buf.capacity() - self.buf.len()
    }

    /// 入队一段字节（MAVLink 帧用）
    fn push_bytes(&mut self, data: &[u8]) {
        for &b in data {
            if self.buf.push_back(b).is_err() {
                self.overflow = self.overflow.wrapping_add(1);
            }
        }
    }

    /// 每拍调用：非阻塞把队列内容尽量写入硬件。写不进（TX 忙）即返回，
    /// 绝不阻塞控制拍。剩余字节下拍继续。
    fn drain(&mut self) {
        while let Some(b) = self.buf.pop_front() {
            match self.tx.write(b) {
                Ok(()) => {}
                Err(NbError::WouldBlock) => {
                    // TX 忙：塞回队头，下拍再发
                    let _ = self.buf.push_front(b);
                    return;
                }
                Err(_) => {}
            }
        }
    }

    /// 队列 + 硬件全部发完（init/reboot 专用，阻塞）
    /// TXE 等待有界超时 + 等待期喂狗（产品审查 2026-12-21 二审第 4 项）。
    /// 超时丢弃剩余内容返回——调用方随后多半走 boot_fail_wait（Flash+灯语兜底）。
    fn flush_blocking(&mut self) {
        let start = cortex_m::peripheral::DWT::cycle_count();
        const FLUSH_TIMEOUT: u32 = 64_000_000; // ~250ms @256MHz
        while !self.buf.is_empty() {
            // TX 忙时短暂自旋（init 阶段无控制拍在跑，可阻塞）
            while !self.tx.is_txe() {
                if cortex_m::peripheral::DWT::cycle_count().wrapping_sub(start) >= FLUSH_TIMEOUT {
                    return;
                }
                iwdg_feed();
            }
            if let Some(b) = self.buf.pop_front() {
                let _ = self.tx.write(b);
            }
        }
        while !self.tx.is_txe() {
            if cortex_m::peripheral::DWT::cycle_count().wrapping_sub(start) >= FLUSH_TIMEOUT {
                return;
            }
            iwdg_feed();
        }
    }

    /// 阻塞直写（init 阶段专用；不经队列）
    /// TXE 等待有界超时 + 等待期喂狗。超时放弃剩余字节（串口硬件
    /// 故障打不出内容，Flash+灯语兜底）。
    fn write_blocking(&mut self, s: &str) {
        for b in s.bytes() {
            let start = cortex_m::peripheral::DWT::cycle_count();
            // ~1ms @256MHz 单字节等待上限（115200 一字节 ~87µs）
            const BYTE_TIMEOUT: u32 = 256_000;
            while !self.tx.is_txe() {
                if cortex_m::peripheral::DWT::cycle_count().wrapping_sub(start) >= BYTE_TIMEOUT {
                    return;
                }
                iwdg_feed();
            }
            let _ = self.tx.write(b);
        }
        let start = cortex_m::peripheral::DWT::cycle_count();
        while !self.tx.is_txe() {
            if cortex_m::peripheral::DWT::cycle_count().wrapping_sub(start) >= 256_000 {
                return;
            }
            iwdg_feed();
        }
    }
}

/// MAVLink 辅助：组帧 + 发送（#29：入队而非阻塞 UART），内部推进 sequence
fn mav_serialize_send<D: MessageData>(
    raw: &mut MAVLinkV2MessageRaw,
    hdr: &mut MavHeader,
    data: &D,
    tx: &mut UartTxQueue,
) {
    raw.serialize_message_data(*hdr, data);
    tx.push_bytes(raw.raw_bytes());
    hdr.sequence = hdr.sequence.wrapping_add(1);
}

/// #36：维护类串口命令的统一飞行限制判断（一处集中，不再各条自己判）。
/// scan / reboot / calib / bias 写入 / motor 手动输出只允许在 Disarmed
/// 执行。返回 Err(false) 表示拒绝（调用方用既有 [ERR] not disarmed 风格提示）。
fn maintenance_allowed(state: FlightState) -> Result<(), ()> {
    if state == FlightState::Disarmed {
        Ok(())
    } else {
        Err(())
    }
}

/* ---- panic / HardFault 诊断（#45：寄存器级通路）----
 * 故障时先写 Flash 保留记录再打串口（见 diag_panic / HardFault）；
 * 早期观测通路（early_usart1_init / early_uart_write / 灯语）见上方
 * "#45 早期启动观测" 一节。旧的 DiagTx（重新 freeze 时钟）已删除——
 * 故障处理里重跑完整时钟配置本身可能再失败（c-wind #45）。 */

/// 诊断标记表：`#[used]` 强制保留启动阶段 / panic / HardFault 字符串，
/// 防止链接期把独立字面量所在的匿名 rodata 段回收。
#[used]
static DIAG_MARKERS: [&str; 17] = [
    "PACER BOOT",
    "RST: now=",
    "BOOTLOG: last=",
    "S0 done: early uart+led",
    "S1 done: clock PLL 256M",
    "S4 done: USART1 CLI",
    "S6 done: I2C1+IMU",
    "S7 done: FLASH split",
    "S9 done: TIM1 PWM",
    "S11 done: TIM2/RTIC READY",
    "BOOT FAIL: ",
    "PACER GPS: NOT INSTALLED",
    "PACER TOF: NOT INSTALLED",
    "PACER PANIC",
    "HARD FAULT",
    "PC=",
    "panic: ",
];

#[panic_handler]
fn diag_panic(info: &core::panic::PanicInfo) -> ! {
    use core::sync::atomic::Ordering;
    // #45：**先写 Flash 保留记录，再尝试串口**——"能不能留下证据"不绑在
    // 串口初始化成功上（c-wind #45 明确要求）。
    let stage = BOOT_STAGE.load(Ordering::Relaxed);
    let reason = RST_CODE_NOW.load(Ordering::Relaxed);
    // 原文（message → Display 格式化），落盘取前 12 字节，串口打全文
    let mut msg_txt = heapless::String::<128>::new();
    let _ = write!(msg_txt, "{}", info.message());
    let mut msg = [0u8; 12];
    {
        let b = msg_txt.as_bytes();
        let n = b.len().min(12);
        msg[..n].copy_from_slice(&b[..n]);
    }
    let line = info.location().map(|l| l.line() as u16).unwrap_or(0);
    let rec = bootlog_encode(KIND_PANIC, stage, reason, line, &msg);
    unsafe { bootlog_append(&rec) };
    // 串口：已初始化直接用现有 USART1；没起来则按当前时钟最小补初始化
    // （不重新 freeze 时钟——c-wind #45：DiagTx 重新 freeze 自身可能再失败）
    unsafe { early_usart1_init() };
    unsafe {
        early_uart_write("PACER PANIC\r\n");
        if let Some(loc) = info.location() {
            let mut s = heapless::String::<160>::new();
            let _ = write!(s, "{}:{}:{}\r\n", loc.file(), loc.line(), loc.column());
            early_uart_write(s.as_str());
        }
        let mut s2 = heapless::String::<140>::new();
        let _ = write!(s2, "panic: {}\r\n", msg_txt.as_str());
        early_uart_write(s2.as_str());
    }
    boot_led_fault_loop()
}

#[cortex_m_rt::exception]
unsafe fn HardFault(ef: &cortex_m_rt::ExceptionFrame) -> ! {
    use core::sync::atomic::Ordering;
    use cortex_m::peripheral::SCB;
    // #45：先写 Flash 保留记录（PC/HFSR/CFSR/BFAR 全量落盘），再尝试串口
    let stage = BOOT_STAGE.load(Ordering::Relaxed);
    let reason = RST_CODE_NOW.load(Ordering::Relaxed);
    let pc = ef.pc();
    let hfsr = (*SCB::PTR).hfsr.read();
    let cfsr = (*SCB::PTR).cfsr.read();
    let bfar = (*SCB::PTR).bfar.read();
    let rec = bootlog_encode(KIND_HARDFAULT, stage, reason, 0, &hardfault_data(pc, hfsr, cfsr));
    unsafe { bootlog_append(&rec) };
    unsafe { early_usart1_init() };
    unsafe {
        early_uart_write("HARD FAULT\r\nPC=");
        let mut s = heapless::String::<64>::new();
        let _ = write!(s, "0x{:08X}\r\nHFSR=", pc);
        early_uart_write(s.as_str());
        let mut s = heapless::String::<32>::new();
        let _ = write!(s, "0x{:08X}\r\nCFSR=", hfsr);
        early_uart_write(s.as_str());
        let mut s = heapless::String::<32>::new();
        let _ = write!(s, "0x{:08X}\r\nBFAR=", cfsr);
        early_uart_write(s.as_str());
        let mut s = heapless::String::<32>::new();
        let _ = write!(s, "0x{:08X}\r\n", bfar);
        early_uart_write(s.as_str());
    }
    boot_led_fault_loop()
}

#[app(device = stm32h7xx_hal::pac, peripherals = true)]
mod app {
    use super::*;
    use stm32h7xx_hal::pwm::{Pwm, ComplementaryDisabled, ComplementaryImpossible};
    use stm32h7xx_hal::serial::{Rx, Serial};
    use stm32h7xx_hal::device::{TIM1, USART1, USART3};
    #[allow(unused_imports)]
    use stm32h7xx_hal::{gpio::*, prelude::*, pwr::PwrExt, time::Hertz};
    use pacer_core::icm20948::Icm20948;
    use pacer_core::control::{ControlLoop, TickInput};
    use pacer_core::remote_fsm::RemoteFsm;
    use pacer_core::cmd_frame::CmdFrameParser;
    use pacer_core::cli::{self, BiasSensor, CalibSensor, CliBuf, CliCmd};
    use pacer_core::battery::{voltage_to_status, BatteryStatus};
    use pacer_core::flight::FlightState;
    use pacer_core::motor::power_to_pulse;
    use heapless::String;

    // ---- 跨任务共享（flash_worker priority 0 < ctrl_tick priority 1，
    // 单核 RTIC 用硬件免费的优先级互斥，无临界区开销）----
    // ---- 跨任务共享（idle priority 0 < ctrl_tick priority 1，
    // 单核 RTIC 用硬件免费的优先级互斥，无临界区开销）----
    /// #43 验收（c-wind 二审）：Flash 落盘请求——CLI 分支（400Hz 中断）只
    /// 做内存应用并组请求，由低优先级 idle 任务擦写，扇区擦除在控制拍间隙
    /// 执行。增益以 **Params 表快照** 传递（CLI 分支抄控制器现值），worker
    /// 不需要碰控制器；hover_thr 用 `set_by_name` 名字寻址。flash 句柄在
    /// Shared 的 `bias_bank` 等资源里（idle lock 使用），不随请求移动。
    #[derive(Debug)]
    pub enum FlashReq {
        /// set pid：覆盖 15 项增益快照（非增益项保留基底）
        SaveGains(Params),
        /// reset：增益复位成默认（非增益项保留基底）
        ResetGains,
        /// config set hover_thr：只改 thr.hover 一项
        SetHoverThr(f32),
        /// confirm：把复位记录改写为"已确认"（abnormal=0）
        ConfirmReset,
    }

    #[shared]
    struct Shared {
        /// 待执行的 Flash 落盘请求（CLI 分支填，idle 任务取走执行）。
        /// #43 验收（c-wind 二审）：Flash 擦写（扇区擦除 ~1s 量级）
        /// 移出 400Hz 控制中断——中断里只做内存应用 + 组请求，实际
        /// 擦写由低优先级 idle 任务在控制拍间隙完成。
        flash_req: Option<FlashReq>,
        /// worker 写回的落盘结果（Some(true)=成功 / Some(false)=失败），
        /// ctrl_tick 每拍检查并向 CLI 播报后清空。
        flash_done: Option<bool>,
        /// bank2 flash 句柄（零偏 bank2 扇区 0 / 参数 bank2 扇区 1）。
        /// 搬进 Shared：idle 任务落盘参数要用，ctrl_tick 的地面维护命令
        /// （calib/bias）也要用——两者都在各自任务独占期间 lock 使用。
        bias_bank: Option<stm32h7xx_hal::flash::LockedFlashBank>,
        /// #25：参数记录的 flash 位置（dual/single bank 上电决定）。
        /// idle 落盘参数要用，放 Shared。
        param_off: usize,
        param_sec: u8,
        /// #39：复位记录是否可持久化（dual-bank）。confirm 时由 idle
        /// 任务经 bias_bank（同一 bank2 句柄）擦写 bank2 扇区 2。
        /// 单 bank 配置（记录无法持久化）时为 false，confirm 只清内存锁。
        /// issue #45 更正：原 rst_bank 句柄（bank1）已废弃——bank1 是
        /// 程序区，擦扇区 0 会擦掉正在运行的固件。
        rst_persist: bool,
    }

    // ---- 控制任务独占的状态 (单任务, 无需锁) ----
    #[local]
    struct Local {
        led: PG7<Output<PushPull>>,
        cli_tx: UartTxQueue,
        cli_rx: Rx<USART1>,
        remote_rx: Rx<USART3>,
        imu: Icm20948<HalI2c>,
        imu_ok: bool,
        ctrl: ControlLoop,
        ch_fl: Pwm<TIM1, 0, ComplementaryDisabled>,
        ch_fr: Pwm<TIM1, 1, ComplementaryDisabled>,
        ch_rl: Pwm<TIM1, 2, ComplementaryDisabled>,
        ch_rr: Pwm<TIM1, 3, ComplementaryImpossible>,
        fsm: RemoteFsm,
        cmd_parser: CmdFrameParser,
        cli_line: CliBuf,
        tick: u32,
        status_count: u32,
        imu_err_count: u32,
        telem_enabled: bool,
        telem_hz: u8,
        telem_last_tick: u32,
        /// #37：上一拍 IMU 六轴数据指纹（数据死住检测）
        imu_last_fp: [u32; 6],
        /// #37：数据不变的连续拍数
        imu_stale_count: u32,
        /// IMU 自动日志节流计数器
        imu_auto_log: u32,
        /// #26：待执行的无线命令字节队列（下一拍走 CLI 同一路径）
        rc_pending: heapless::Deque<u8, 160>,
        /// #26：队列溢出丢弃的字节数
        rc_pending_overflow: u32,
        /// #16：ToF 样本输入边界（未装传感器默认；区分未装/无新数据/
        /// 不健康/有效读数，#37 口径带采集时刻。真实驱动就绪后把原始
        /// 测距帧喂 push()，控制拍 take()——不猜型号与引脚）
        tof: TofBoundary,
        /// #85 复验阻塞 1：ToF 驱动 + 诊断收敛为单一资源，类型随
        /// feature `tof_vl53l1x` 切换（开=TofDiag 完整状态：驱动实例
        /// + 最近一帧透传 + I2C 错误计数；关=()，不编译不运行任何
        /// ToF 代码——不驱动 PB5、不访问 0x29、无 S12，启动输出与
        /// 飞行行为与 master 逐字一致）。
        tof_diag: TofDiagState,
        /// #86 B：光流驱动 + 换算/积分/仲裁收敛为单一资源，类型随
        /// feature `flow_pmw3901` 切换（开=FlowDiag 完整状态；关=()，
        /// 不编译不运行任何光流代码——不访问 SPI1、无 S13，启动输出
        /// 与飞行行为与 master 逐字一致）。
        flow_diag: FlowDiagState,
        /// #22：GPS/NMEA 输入边界（未装传感器默认；不解析、不记回家点。
        /// 真实串口驱动就绪后把 NMEA 字节流喂 push_bytes()——不猜型号
        /// 与引脚、不占用调试/遥控串口；控制层 fix.valid=false 时不产生
        /// 可用位置，不做返航动作）
        gps: GpsBoundary,
        /// #24：水平位置输入边界（未装定位源默认；GPS fix → #27 局部
        /// 平面坐标 → 既有位置控制。无效定位不产生可用位置，位置保持
        /// 不打开；CLI pos on/off 切换）
        pos: PosBoundary,
        /// #24：位置保持开关（CLI pos on/off；仅在有效定位时 engage）
        pos_hold_on: bool,
        /// #79：上一拍飞行状态（解锁沿检测：Disarmed→Armed 时按质量
        /// 规则记录回家点，与仿真同一逻辑；拍尾写回）
        prev_flight_state: FlightState,
        /// #40：最小飞行记录（RAM 环形，10Hz 采样）。
        /// #80：pacer-core 写入不搬移的环形缓冲（原 heapless::Vec 写满
        /// 后整体前移 255 条）。容量/条目格式不变，log 输出逐字一致。
        log_buf: FlightLog,
        /// #40：分批导出进度（log 命令每次只导出 TX 队列能装下的条数，
        /// 剩余条目下次 `log` 继续，全部发出后才清空缓冲——导出不完整
        /// 不得清空，否则数据永久丢失）。
        log_export_idx: usize,
        /// #80：未解锁短时原始 IMU 采集状态（纯逻辑状态机；CLI imulog
        /// start/stop/clear 控制，400Hz 拍在已有 imu.read() 结果上喂入）
        imu_capture: RawImuCapture,
        /// #80（c-wind 复验阻塞项）：采集起始 DWT **原始 32 位周期计数**
        ///（不除 256）。喂样本时对（起始, 样本）两个原始计数先
        /// `wrapping_sub` 再 /256（`flight_log::rel_us_from_cycles`）——
        /// DWT CYCCNT 约 16.78 s 回绕一次，先除 256 会在微秒域得到
        /// 2^24 回绕周期，与 32 位 wrapping_sub 假设不匹配（跨回绕点
        /// 样本算出 ~4.28e9 μs 错误时标）；对原始计数回绕减法才是对的。
        imu_cap_start_cycles: u32,
        /// MAVLink v2 帧缓冲（替换旧 telem_frame 20B 帧）
        mav_raw: MAVLinkV2MessageRaw,
        /// MAVLink 发送头（system/component/sequence，sequence 递增）
        mav_hdr: MavHeader,
        /// #53：$PDBG 调试帧开关（默认开；CLI dbg on/off）
        dbg_enabled: bool,
        /// #53：$PDBG 帧率 1~50Hz（默认 20Hz；CLI dbg hz <N>）
        dbg_hz: u8,
        /// #53：$PDBG 帧序号（逐帧 +1）
        dbg_seq: u32,
        /// #53：队列空间不足被整行丢弃的调试帧计数
        dbg_drop_count: u32,
        /// 心跳节拍计数（1Hz）
        hb_last_tick: u32,
        delay: BusyDelay,
        bias_off: usize,
        bias_sec: u8,
        /// #63：`calib mag` 非阻塞采集状态（None=未在采集）。
        /// CLI start 置 Some，主循环每拍累计，stop/cancel 处理后回 None。
        mag_calib: Option<MagHardIronCalib>,
        /// #63：磁偏置是否有效（v2 记录 flags bit0 的运行时来源）。
        /// 上电有有效记录时取 rec.mag_valid，否则为 false；
        /// `calib mag stop` 成功 / `bias mag x|y|z <v>` 置 true；
        /// `bias mag reset` 置 false。所有落盘都经 build_bias_record 用它。
        mag_bias_valid: bool,
    }


    #[init]
    fn init(ctx: init::Context) -> (Shared, Local) {
    let dp = ctx.device;
    let mut cp = ctx.core;

    /* ---- #45 早期启动观测（先于一切时钟/外设初始化）----
     * 复位后立即（HSI 64M 默认时钟，寄存器级）：读复位原因 → PG7 灯 →
     * 读上次启动/复位记录 → USART1 打首行 + 回放上次停住点。IWDG 在
     * 首行发出后才启动（首行前启动=早期卡住会在任何输出前被复位）。 */
    let rst_code = unsafe { early_read_reset_code() };
    RST_CODE_NOW.store(rst_code, Ordering::Relaxed);
    unsafe { early_pg7_init() };
    // 上次启动记录（#45）与 #39 复位记录：Flash 内存映射直读
    let (prev_bootlog, bootlog_next) = unsafe { bootlog_scan_flash() };
    let rst_prev_rec_early: Option<(u8, bool)> = unsafe {
        let buf = core::slice::from_raw_parts(RST39_ADDR as *const u8, RSTREC_SIZE);
        let mut arr = [0u8; RSTREC_SIZE];
        arr.copy_from_slice(buf);
        rst_decode(&arr)
    };
    // 初始化追加写槽位：上次记录之后继续追加（跳过撕裂槽）
    BOOTLOG_SLOT.store(bootlog_next as u16, Ordering::Relaxed);
    // 首行：PACER BOOT + 本次复位原因 + 上次停住点/故障位置
    unsafe { early_usart1_init() };
    unsafe {
        early_uart_write("\r\n=== PACER (STM32H743, Rust) ===\r\nPACER BOOT\r\n");
        let rst_name = match rst_code {
            RST_CODE_POR => "power-on",
            RST_CODE_PIN => "pin (NRST)",
            RST_CODE_SW => "software",
            RST_CODE_BOR => "brownout",
            RST_CODE_WWDG => "watchdog (WWDG)",
            RST_CODE_IWDG => "watchdog (IWDG)",
            _ => "unknown",
        };
        let mut s = heapless::String::<64>::new();
        let _ = write!(s, "RST: now={}\r\n", rst_name);
        early_uart_write(s.as_str());
        // #45：回放上次停住点（Flash 保留记录，掉电后仍在）
        if let Some(rec) = prev_bootlog {
            let rec = &rec;
            let kind_name = match rec.kind {
                KIND_STAGE_ENTER => "STAGE",
                KIND_PANIC => "PANIC",
                KIND_HARDFAULT => "HARDFAULT",
                KIND_PERIPH_FAIL => "PERIPH_FAIL",
                _ => "?",
            };
            let mut s = heapless::String::<200>::new();
            if rec.kind == KIND_HARDFAULT {
                let pc = u32::from_le_bytes([rec.data[0], rec.data[1], rec.data[2], rec.data[3]]);
                let hfsr = u32::from_le_bytes([rec.data[4], rec.data[5], rec.data[6], rec.data[7]]);
                let cfsr = u32::from_le_bytes([rec.data[8], rec.data[9], rec.data[10], rec.data[11]]);
                let _ = write!(
                    s,
                    "BOOTLOG: last={} stage={}({}) reason={} pc=0x{:08X} hfsr=0x{:08X} cfsr=0x{:08X}\r\n",
                    kind_name, rec.stage, stage_name(rec.stage), rec.reason, pc, hfsr, cfsr
                );
            } else if rec.kind == KIND_PERIPH_FAIL {
                // 外设自检失败：data[0]=外设 ID，data[1]=原因码（映射完整
                // 文案，产品审查 2026-12-21：旧版原因 ASCII 截 11B 回放
                // 不完整），data[2..]=动态细节 ASCII（如坏 ID 值）。
                // 阶段号同时映射文案（S1a~S1d 不能只回放数字）。
                let mut detail = heapless::String::<12>::new();
                for b in rec.data[2..].iter() {
                    if *b == 0 { break; }
                    let _ = detail.push(*b as char);
                }
                let _ = write!(
                    s,
                    "BOOTLOG: last={} stage={}({}) reason={} periph={} msg=\"{}\"\r\n",
                    kind_name, rec.stage, stage_name(rec.stage), rec.reason,
                    periph_name(rec.data[0]), fail_reason_name(rec.data[1])
                );
                if !detail.is_empty() {
                    let _ = write!(s, "BOOTLOG: fail detail: {}\r\n", detail.as_str());
                }
            } else if rec.kind == KIND_PANIC {
                let mut msg = heapless::String::<16>::new();
                for b in rec.data.iter() {
                    if *b == 0 { break; }
                    let _ = msg.push(*b as char);
                }
                let _ = write!(
                    s,
                    "BOOTLOG: last={} stage={}({}) reason={} line={} msg=\"{}\"\r\n",
                    kind_name, rec.stage, stage_name(rec.stage), rec.reason, rec.line, msg.as_str()
                );
            } else {
                let _ = write!(
                    s,
                    "BOOTLOG: last={} stage={}({}) reason={}\r\n",
                    kind_name, rec.stage, stage_name(rec.stage), rec.reason
                );
            }
            early_uart_write(s.as_str());
        } else {
            early_uart_write("BOOTLOG: last=none (fresh or erased)\r\n");
        }
        // #39 复位记录也随首行一起打印（c-wind #45：复位原因不等 STAGE3）
        match rst_prev_rec_early {
            Some((code, abnormal)) => {
                let prev = match code {
                    RST_CODE_POR => "power-on",
                    RST_CODE_PIN => "pin (NRST)",
                    RST_CODE_SW => "software",
                    RST_CODE_BOR => "brownout",
                    RST_CODE_WWDG => "watchdog (WWDG)",
                    RST_CODE_IWDG => "watchdog (IWDG)",
                    _ => "other",
                };
                let mut s = heapless::String::<64>::new();
                let _ = write!(s, "RST: prev_record={} abnormal={}\r\n", prev, abnormal as u8);
                early_uart_write(s.as_str());
            }
            None => {
                early_uart_write("RST: prev_record=none (fresh flash or invalid)\r\n");
            }
        }
        early_uart_write("S0 done: early uart+led\r\n");
    }
    // 本次首停阶段记录（S0）落盘；此后每阶段进入各写一条
    BOOT_STAGE.store(0, Ordering::Relaxed);
    {
        let rec = bootlog_encode(KIND_STAGE_ENTER, 0, rst_code, 0, &[0; 12]);
        unsafe { bootlog_append(&rec) };
    }
    // #45 灯语：每次启动早期用 PG7 闪一轮上次停住的阶段（fault 记录用
    // 故障节奏）——串口正常时这是无害的补充信息；串口 0 字节时这是
    // 唯一可见的"停在哪一步"（启动循环卡在同一阶段会重复同样闪烁）。
    // 在 IWDG 启动之前闪，不受 500ms 看门狗约束。
    match prev_bootlog {
        Some(rec) => {
            boot_led_show(
                rec.stage,
                rec.kind == KIND_PANIC
                    || rec.kind == KIND_HARDFAULT
                    || rec.kind == KIND_PERIPH_FAIL,
            );
        }
        None => boot_led_show(0, false),
    }
    let rst_was_abnormal = matches!(rst_code, RST_CODE_IWDG | RST_CODE_WWDG);

    // ---- IWDG 启动（产品审查 2026-12-21 改回此处）----
    // 首行日志 + PG7 灯语已发完、电源/时钟还没动。IWDG 由独立 LSI
    // 驱动（RM0433 45.1），写 0xCCCC 时硬件强制打开 LSI（RM0433
    // 8.5.2，LSI 启动最长 ~130µs），不需要先完成 PLL/时钟树初始化。
    // 放回时钟配置之前：电源/时钟配置这一段卡死同样受 500ms 看门狗
    // 保护，反复复位时启动记录/灯语能定位到停住的阶段。
    // （cd99729 曾把启动挪到 RCC freeze 之后，本 PR 改回。）
    // diag_no_iwdg 诊断构建跳过启动——喂狗函数写 KR 对未启动的
    // IWDG 无副作用，其余路径不变。
    unsafe { early_uart_write("S1e: iwdg start\r\n") };
    if !cfg!(feature = "diag_no_iwdg") {
        // 自检：IWDG 启动失败（LSI 不 ready / PVU-RVU 超时）也写 0xCCCC
        // 强启过，但 PR/RLR 可能没配上——唯一保护手段失效时不能继续
        // 启动（产品审查 2026-12-21 二审第 2 项：旧版超时静默返回但
        // 照打 "iwdg done"）。写启动记录+串口+灯语后停机等待。
        // boot_fail_wait 内部持续"喂狗"对未正常配置的 IWDG 无害（KR
        // 写入即刷新计数），停机循环不受 500ms 窗口约束。
        if !iwdg_start() {
            unsafe { early_uart_write("S1f: iwdg START FAIL\r\n") };
            boot_fail_wait(
                PERIPH_IWDG,
                STAGE_S1E_IWDG,
                FAIL_IWDG_TIMEOUT,
                "",
            );
        }
    }
    unsafe { early_uart_write("S1f: iwdg done\r\n") };
    // 启动后立即喂一次：S1 记录落盘走 bootlog_append，扇区恰好写满
    // 时会先整扇区擦除（~1s，iwdg_slow 已放宽到 32.7s 兜底）——计数
    // 从装满状态起算，擦除期不挨着 500ms 窗口。
    iwdg_feed();

    // ---- 电源 + 时钟: HSI → PLL → 256MHz ---- (S1)
    // #45 阶段日志：早期串口时钟准确（BRR 按实际 SWS 自适应），继续用
    // 寄存器级通路打行，直到正式 USART1（S4）接管。IWDG 已在上方启动，
    // early_line 每次顺带喂狗。
    macro_rules! early_line {
        ($s:expr) => {{
            iwdg_feed();
            unsafe { early_uart_write($s) };
        }};
    }
    let rcc = dp.RCC.constrain();
    BOOT_STAGE.store(1, Ordering::Relaxed);
    {
        let rec = bootlog_encode(KIND_STAGE_ENTER, 1, rst_code, 0, &[0; 12]);
        unsafe { bootlog_append(&rec) };
    }
    early_line!("S1 enter: clock PLL\r\n");
    // S1 细阶段（产品审查 2026-12-21）：不只发串口，同时写入 Flash
    // 启动记录并推进 BOOT_STAGE——串口 0 字节时灯语也能区分停在哪
    // 一小步（stage 12~15：PWR enter/done、RCC enter/done）。这些
    // 记录走 bootlog_append 追加写，不擦扇区，耗时远小于 500ms 窗口
    // （仅扇区写满时才擦，bootlog_append 内部已 iwdg_slow 放宽）。
    bootlog_stage_detail(BOOT_STAGE_PWR_ENTER, "S1a: pwr freeze enter\r\n");
    let pwr = dp.PWR.constrain();
    let vos = pwr.freeze();
    bootlog_stage_detail(BOOT_STAGE_PWR_DONE, "S1b: pwr freeze done\r\n");
    bootlog_stage_detail(BOOT_STAGE_RCC_ENTER, "S1c: rcc freeze enter\r\n");
    let ccdr = rcc
        .sysclk(256.MHz())
        .pclk1(64.MHz())
        .pclk2(64.MHz())
        .freeze(vos, &dp.SYSCFG);
    bootlog_stage_detail(BOOT_STAGE_RCC_DONE, "S1d: rcc freeze done\r\n");
    early_line!("S1 done: clock PLL 256M\r\n");

    // ---- DWT ---- (S2)
    BOOT_STAGE.store(2, Ordering::Relaxed);
    {
        let rec = bootlog_encode(KIND_STAGE_ENTER, 2, rst_code, 0, &[0; 12]);
        unsafe { bootlog_append(&rec) };
    }
    early_line!("S2 enter: DWT\r\n");
    let mut dcb = cp.DCB;
    dcb.enable_trace();
    cp.DWT.enable_cycle_counter();
    let mut delay = BusyDelay {
        ticks_per_us: ccdr.clocks.sysclk().raw() / 1_000_000,
    };
    early_line!("S2 done: DWT\r\n");
    // DBGMCU IWDG 冻结位（调试器 attach 时停狗；运行时不起作用）
    dp.DBGMCU
        .apb4fz1
        .modify(|_, w| w.dbg_iwdg1().set_bit());

    // ---- GPIO ---- (S3)
    BOOT_STAGE.store(3, Ordering::Relaxed);
    {
        let rec = bootlog_encode(KIND_STAGE_ENTER, 3, rst_code, 0, &[0; 12]);
        unsafe { bootlog_append(&rec) };
    }
    early_line!("S3 enter: GPIO\r\n");
    let gpiob = dp.GPIOB.split(ccdr.peripheral.GPIOB);
    let gpiod = dp.GPIOD.split(ccdr.peripheral.GPIOD);
    let gpioa = dp.GPIOA.split(ccdr.peripheral.GPIOA);
    let gpioe = dp.GPIOE.split(ccdr.peripheral.GPIOE);
    let gpiog = dp.GPIOG.split(ccdr.peripheral.GPIOG);

    // LED: PG7（早期已配置过，这里取正式句柄交给 RTIC 状态灯）
    let mut led = gpiog.pg7.into_push_pull_output();
    led.set_low();
    early_line!("S3 done: GPIO\r\n");

    // ---- USART1 正式: PA9/PA10 @115200 (CLI/调试) ---- (S4)
    BOOT_STAGE.store(4, Ordering::Relaxed);
    {
        let rec = bootlog_encode(KIND_STAGE_ENTER, 4, rst_code, 0, &[0; 12]);
        unsafe { bootlog_append(&rec) };
    }
    early_line!("S4 enter: USART1 CLI\r\n");
    let tx1 = gpioa.pa9.into_alternate::<7>();
    let rx1 = gpioa.pa10.into_alternate::<7>();
    // 自检：USART1 初始化失败不再 panic（产品审查 2026-12-21）——
    // 打出串口名 + 失败原因，写 Flash 记录，停机等待并喂狗。
    // 若调试串口本身坏了，early_uart_write 静默返回，Flash+PG7 灯语兜底。
    let usart1: Serial<_> = match dp
        .USART1
        .serial(
            (tx1, rx1),
            DEBUG_UART_BAUD.Hz(),
            ccdr.peripheral.USART1,
            &ccdr.clocks,
        ) {
        Ok(s) => s,
        Err(_) => boot_fail_wait(PERIPH_USART1, 4, FAIL_INIT, ""),
    };
    let (cli_tx_raw, cli_rx) = usart1.split();
    // #29：USART1 输出走队列缓冲，控制拍内只做非阻塞 drain
    let mut cli_tx = UartTxQueue::new(cli_tx_raw);

    cli_tx.write_blocking("S4 done: USART1 CLI @115200\r\nType 'help' for CLI commands\r\n> ");

    // ---- USART3: PD8/PD9 @115200 (遥控/无线回传) ---- (S5)
    BOOT_STAGE.store(5, Ordering::Relaxed);
    {
        let rec = bootlog_encode(KIND_STAGE_ENTER, 5, rst_code, 0, &[0; 12]);
        unsafe { bootlog_append(&rec) };
    }
    cli_tx.write_blocking("S5 enter: USART3 remote\r\n");
    let tx3 = gpiod.pd8.into_alternate::<7>();
    let rx3 = gpiod.pd9.into_alternate::<7>();
    // 自检：USART3 初始化失败同样不 panic，打出串口名 + 失败原因后停机等待喂狗。
    let usart3: Serial<_> = match dp
        .USART3
        .serial(
            (tx3, rx3),
            config::CFG_REMOTE_UART_BAUD.Hz(),
            ccdr.peripheral.USART3,
            &ccdr.clocks,
        ) {
        Ok(s) => s,
        Err(_) => boot_fail_wait(PERIPH_USART3, 5, FAIL_INIT, ""),
    };
    let (_remote_tx, remote_rx) = usart3.split();
    cli_tx.write_blocking("S5 done: USART3 remote\r\n");

    // ---- I2C1 + ICM20948 ---- (S6)
    BOOT_STAGE.store(6, Ordering::Relaxed);
    {
        let rec = bootlog_encode(KIND_STAGE_ENTER, 6, rst_code, 0, &[0; 12]);
        unsafe { bootlog_append(&rec) };
    }
    cli_tx.write_blocking("S6 enter: I2C1+IMU\r\n");
    let scl = gpiob.pb6.into_alternate::<4>().set_open_drain();
    let sda = gpiob.pb7.into_alternate::<4>().set_open_drain();
    let hal_i2c = HalI2c {
        _hal: core::mem::ManuallyDrop::new(dp.I2C1.i2c(
            (scl, sda),
            400.kHz(),
            ccdr.peripheral.I2C1,
            &ccdr.clocks,
        )),
    };
    let mut imu = Icm20948::new(hal_i2c);
    // 自检：I2C 总线有界预检（总线物理卡死时 HAL 会无限自旋，见
    // i2c_bus_free_timeout 注释）——超时按 IMU 失败落盘+停机等待。
    if !i2c_bus_free_timeout() {
        cli_tx.write_blocking("S6 done: I2C1 BUS BUSY TIMEOUT\r\n");
        boot_fail_wait(PERIPH_IMU, 6, FAIL_I2C_BUSY_TIMEOUT, "");
    }
    // #调试：init 前先读 WHO_AM_I，把 NACK/总线挂死与 ID 不匹配区分开。
    // #53：读到值要打印出来（0xEA=ICM-20948），否则区分不了 ID 不匹配。
    let mut whoami: u8 = 0xFF;
    let whoami_rd_ok = imu.read_reg(0x00).map(|v| { whoami = v; v }).is_ok();
    if whoami_rd_ok {
        let mut wb: String<48> = String::new();
        let _ = write!(wb, "S6 whoami pre: id=0x{:02X}\r\n", whoami);
        cli_tx.write_blocking(wb.as_str());
    } else {
        cli_tx.write_blocking("S6 whoami pre: read ERR (NACK/bus hang)\r\n");
    }
    // 自检：IMU 初始化失败不再继续启动（产品审查 2026-12-21）——
    // 打出 IMU + 失败原因，写 Flash 记录，停机等待并喂狗。
    if let Err(e) = imu.init(&mut delay, 400, 8, 1000) {
        cli_tx.write_blocking("S6 done: I2C1+IMU init FAIL\r\n");
        match e {
            IcmError::BadId(id) => {
                let mut rsn = heapless::String::<16>::new();
                let _ = write!(rsn, "id=0x{:02x}", id);
                boot_fail_wait(PERIPH_IMU, 6, FAIL_BAD_ID, rsn.as_str());
            }
            _ => boot_fail_wait(PERIPH_IMU, 6, FAIL_I2C, ""),
        }
    }
    if !imu.mag_present() {
        // 磁力计缺席：不阻断启动（六轴照常），但把最后一次性 SLV4 事务的
        // MST_STATUS 打出来定位：bit4 NACK=AK 不应答；0=master 事务没完成。
        let mut w: String<80> = String::new();
        let _ = write!(
            w,
            "S6 WARN: MAG not responding, continue without mag (mst_status=0x{:02X})\r\n",
            imu.last_mst_status()
        );
        cli_tx.write_blocking(w.as_str());
    } else {
        // 自检：磁力计必须读芯片 ID 核对（原来只配置没读，产品审查点名）
        if !i2c_bus_free_timeout() {
            cli_tx.write_blocking("S6 done: I2C1 BUS BUSY TIMEOUT (mag)\r\n");
            boot_fail_wait(PERIPH_MAG, 6, FAIL_I2C_BUSY_TIMEOUT, "");
        }
        if let Err(e) = imu.verify_mag_id(&mut delay) {
            cli_tx.write_blocking("S6 done: MAGNETOMETER ID FAIL\r\n");
            match e {
                IcmError::BadMagId(id) => {
                    let mut rsn = heapless::String::<16>::new();
                    let _ = write!(rsn, "id=0x{:02x}", id);
                    boot_fail_wait(PERIPH_MAG, 6, FAIL_BAD_MAG_ID, rsn.as_str());
                }
                _ => boot_fail_wait(PERIPH_MAG, 6, FAIL_I2C_NACK, ""),
            }
        }
    }
    cli_tx.write_blocking("S6 done: I2C1+IMU OK\r\n");
    // #调试：磁力计 master 转发诊断——ext_st1 是 AK ST1，全 0/0xFF 说明
    // 转发没拿到 AK 数据；mst_status bit0=NACK 指从机不应答；slv*_ctrl
    // 用于核对 master 从机通道配置是否写入成功；slv1_do 应为 0x02
    // （CNTL2 连续测量模式 2），为 0x00 说明 AK 从未被点亮（读数全零）。
    let dg = imu.mag_diag();
    // 合并 #53（bank_err）与 0952949（slv1_do）：两个字段都在日志里体现
    let mut mb: String<160> = String::new();
    let _ = write!(
        mb,
        "S6 magdiag ST1=0x{:02X} extX=[{:02X},{:02X}] mst=0x{:02X} slv0=[0x{:02X},0x{:02X},0x{:02X}] slv1ctrl=0x{:02X} slv1do=0x{:02X} mstctrl=0x{:02X}{}\r\n",
        dg.ext_st1, dg.ext_x[0], dg.ext_x[1], dg.mst_status,
        dg.slv0_addr, dg.slv0_reg, dg.slv0_ctrl, dg.slv1_ctrl, dg.slv1_do, dg.master_ctrl,
        // #53：mag_diag 结束时切回 Bank 0 失败（重试一次仍失败）——
        // 后续 read() 会读错 bank 寄存器，必须体现在日志里
        if dg.bank_restore_failed { " bank_err=1" } else { "" }
    );
    cli_tx.write_blocking(mb.as_str());
    // 到这里 IMU 已初始化成功（失败路径已在上面停机等待），imu_ok 恒 true；
    // 保留变量供后续标定/控制环/Local 使用（运行期失效仍由 ctrl_tick 置 false）。
    let imu_ok = true;

    // ---- VL53L1X ToF（#77，S12：I2C1 总线已就绪；bootlog stage=17，
    // 12~16 被 S1 细阶段占用）----
    // 产品审查口径（GPS/ToF 同款）：传感器缺席/自检失败**不阻断启动**，
    // 打印原因后按"未装"继续——控制层 TofBoundary installed=false 时
    // 行为与现网逐位一致（高度估计按既有超时口径降级）。
    // #85 复验阻塞 1：整段在默认关闭的 feature `tof_vl53l1x` 之下——
    // 不开 feature 时无 S12、不访问 I2C1 0x29，启动输出与 master 逐字
    // 一致。
    // #85 复验阻塞 2：XSHUT 复位脉冲已删除——PB5 引脚未确认（共同
    // 约束：不猜测尚未定型的引脚），改用 Vl53l1x::init() 内部软复位
    // （SOFT_RESET 寄存器 0→1 + 有界轮询 boot，不依赖任何 GPIO）。
    // 引脚确认后如需硬复位再按确认依据接入可配置常量。
    #[cfg(feature = "tof_vl53l1x")]
    let tof_diag: TofDiag = {
        BOOT_STAGE.store(17, Ordering::Relaxed);
        {
            let rec = bootlog_encode(KIND_STAGE_ENTER, 17, rst_code, 0, &[0; 12]);
            unsafe { bootlog_append(&rec) };
        }
        cli_tx.write_blocking("S12 enter: VL53L1X\r\n");
        let drv = {
            let mut drv = Vl53l1x::new(HalI2c16 { addr7: config::CFG_TOF_I2C_ADDR });
            match drv.init(&mut delay, true) {
                Ok(()) => {
                    // 启动连续测距（timed 模式，25ms 周期 ≈ 40Hz：
                    // timing budget 25ms 决定了周期下限，#85 复验偏差
                    // 项——50Hz 需 budget ≤ 20ms，见 PR 说明）
                    match drv.start_continuous(config::CFG_TOF_PERIOD_MS) {
                        Ok(()) => {
                            let mut w: String<96> = String::new();
                            let _ = write!(
                                w,
                                "S12 done: VL53L1X OK addr=0x{:02X} budget={}us period={}ms\r\n",
                                config::CFG_TOF_I2C_ADDR,
                                config::CFG_TOF_TIMING_BUDGET_US,
                                config::CFG_TOF_PERIOD_MS
                            );
                            cli_tx.write_blocking(w.as_str());
                            Some(drv)
                        }
                        Err(_) => {
                            cli_tx.write_blocking("S12 WARN: VL53L1X start FAIL, continue without ToF\r\n");
                            None
                        }
                    }
                }
                Err(e) => {
                    let mut w: String<96> = String::new();
                    let _ = write!(
                        w,
                        "S12 WARN: VL53L1X init FAIL ({:?}), continue without ToF\r\n",
                        e
                    );
                    cli_tx.write_blocking(w.as_str());
                    None
                }
            }
        };
        cli_tx.write_blocking("S12 done: VL53L1X stage\r\n");
        TofDiag {
            drv,
            status_raw: 0,
            status_code: "n/a",
            signal_mcps: 0.0,
            ambient_mcps: 0.0,
            i2c_err: 0,
        }
    };
    // feature 关闭：空状态（无驱动、无诊断），Local 资源类型仍满足
    // RTIC 清单；不打印任何 S12 行。
    #[cfg(not(feature = "tof_vl53l1x"))]
    let tof_diag: TofDiagState = ();

    // ---- PMW3901 光流（#86 B，S13：SPI1；bootlog stage=18，12~16 被
    // S1 细阶段占用、17 被 ToF S12 占用）----
    // 产品审查口径（GPS/ToF 同款）：传感器缺席/自检失败**不阻断启动**，
    // 打印原因后按"未装"继续——控制层无光流位置时行为与现网逐位一致
    // （水平位置反馈 None，定点不打开，手动飞行不受影响）。
    // #86 B：整段在默认关闭的 feature `flow_pmw3901` 之下——不开
    // feature 时无 S13、不访问 SPI1，启动输出与 master 逐字一致。
    // SPI 引脚占位（config::CFG_FLOW_SPI_*）：**引脚未定，上板前
    // 确认**——常量值只是占位，不构成定型依据。
    #[cfg(feature = "flow_pmw3901")]
    let flow_diag: FlowDiag = {
        BOOT_STAGE.store(18, Ordering::Relaxed);
        {
            let rec = bootlog_encode(KIND_STAGE_ENTER, 18, rst_code, 0, &[0; 12]);
            unsafe { bootlog_append(&rec) };
        }
        cli_tx.write_blocking("S13 enter: PMW3901\r\n");
        // SPI1 @ MODE3（Bitcraze SPISettings(4MHz, MSBFIRST, SPI_MODE3)）；
        // 引脚占位：SCK=PB3 MISO=PB4 MOSI=PB5（AF5）CS=PE2（软件）——
        // 均为 config::CFG_FLOW_SPI_* 占位值，未定型，上板前确认。
        let sck = gpiob.pb3.into_alternate::<5>();
        let miso = gpiob.pb4.into_alternate::<5>();
        let mosi = gpiob.pb5.into_alternate::<5>();
        let mut cs = gpioe.pe2.into_push_pull_output();
        cs.set_high();
        let spi = dp.SPI1.spi(
            (sck, miso, mosi),
            stm32h7xx_hal::spi::MODE_3,
            FLOW_SPI_HZ.Hz(),
            ccdr.peripheral.SPI1,
            &ccdr.clocks,
        );
        let mut drv = Pmw3901::new(HalSpi { spi, cs });
        // 有界 init 轮询（驱动状态机非阻塞；这里循环推进，~125ms 量级：
        // POR 5ms + 段间 100ms + ~75 条寄存器写）。DWT 微秒口径，
        // wrapping_sub 使 2^24µs 回绕窗口内判定正确（init 窗口 <1s）。
        let t0 = dwt_us();
        let mut init_res: Result<(), pacer_core::pmw3901::PmwError> =
            Err(pacer_core::pmw3901::PmwError::NotReady);
        loop {
            match drv.poll(dwt_us()) {
                PmwPoll::InitDone => {
                    init_res = Ok(());
                    break;
                }
                PmwPoll::Failed(e) => {
                    init_res = Err(e);
                    break;
                }
                _ => {}
            }
            iwdg_feed();
            if dwt_us().wrapping_sub(t0) > 500_000 {
                break; // 超时：init_res 保持 NotReady（按失败处理）
            }
        }
        let drv = match init_res {
            Ok(()) => {
                let mut w: String<96> = String::new();
                let _ = write!(
                    w,
                    "S13 done: PMW3901 OK id=0x{:02X}/0x{:02X} spi={}Hz pins=PB{}/PB{}/PB{}+PE{} (unconfirmed)\r\n",
                    drv.chip_id,
                    drv.chip_id_inv,
                    FLOW_SPI_HZ,
                    config::CFG_FLOW_SPI_SCK_PIN,
                    config::CFG_FLOW_SPI_MISO_PIN,
                    config::CFG_FLOW_SPI_MOSI_PIN,
                    config::CFG_FLOW_SPI_CS_PIN
                );
                cli_tx.write_blocking(w.as_str());
                Some(drv)
            }
            Err(e) => {
                let mut w: String<96> = String::new();
                let _ = write!(
                    w,
                    "S13 WARN: PMW3901 init FAIL ({:?}), continue without flow\r\n",
                    e
                );
                cli_tx.write_blocking(w.as_str());
                Some(drv)
            }
        };
        cli_tx.write_blocking("S13 done: PMW3901 stage\r\n");
        FlowDiag {
            drv,
            cfg: OpticalFlowConfig {
                count_scale: config::CFG_FLOW_COUNT_SCALE_RAD,
                invert_x: false,
                invert_y: false,
                min_quality: Some(config::CFG_FLOW_MIN_QUALITY),
            },
            itg: OpticalFlowIntegrator::new(),
            arb: FlowGpsArbiter::new(),
            last_dx: 0,
            last_dy: 0,
            last_quality: 0,
            last_vx: 0.0,
            last_vy: 0.0,
            last_frame_us: None,
            last_good_us: None,
            prev_pos: None,
            last_out: None,
            unhealthy: false,
            active_src: PosSourceKind::None,
            frames: 0,
            bus_err: 0,
        }
    };
    // feature 关闭：空状态（无驱动、无诊断），Local 资源类型仍满足
    // RTIC 清单；不打印任何 S13 行。
    #[cfg(not(feature = "flow_pmw3901"))]
    let flow_diag: FlowDiagState = ();

    // ---- flash: 零偏持久化扇区 (dual-bank 用 bank2 首扇区, 单 bank 退回 bank1 末扇区) ---- (S7)
    // #39 审查修复 + issue #45 更正：复位原因记录放 **bank2 扇区 2**
    // （0x08140000）——bank1 是程序区（prod 镜像实测用到 0x08024be0，
    // 扇区 0 含向量表），原实现擦 bank1 扇区 0 = 擦掉正在运行的固件。
    // bank2 句柄同时服务零偏（扇区 0）/ 参数（扇区 1）/ 复位记录
    // （扇区 2），三个扇区互不覆盖；#45 启动记录在扇区 3（追加式，
    // early 阶段已直读扫描）。rst_persist 只在 dual-bank 时为 true；
    // 单 bank 下 bank2 不存在，复位/启动记录均无法持久化。
    BOOT_STAGE.store(7, Ordering::Relaxed);
    {
        let rec = bootlog_encode(KIND_STAGE_ENTER, 7, rst_code, 0, &[0; 12]);
        unsafe { bootlog_append(&rec) };
    }
    cli_tx.write_blocking("S7 enter: FLASH split\r\n");
    let (bank1, bank2) = dp.FLASH.split();
    let has_bank2 = bank2.is_some();
    let (mut bias_bank, bias_off, bias_sec) = match bank2 {
        Some(b) => (b, BIAS_OFFSET_DUAL, BIAS_SECTOR_DUAL),
        None => (bank1, BIAS_OFFSET_SINGLE, BIAS_SECTOR_SINGLE),
    };
    cli_tx.write_blocking("S7 done: FLASH split\r\n");

    /* ---- #39：复位原因——上次记录已在早期首行回放（rst_prev_rec_early），
     * 这里只负责写入本次原因（编码/更新规则不变）。本次原因码来自早期
     * 手写 RCC.RSR 分类（early_read_reset_code → rst_code）。 */
    let rst_prev_rec = rst_prev_rec_early;
    // 持久化：dual-bank 时复位记录放 bank2 扇区 2（0x08140000，与零偏
    // 扇区 0 / 参数扇区 1 互不覆盖，且不在程序区）；单 bank 无空闲扇区
    // （bias 15 / params 14 已占）→ 只打印不持久化。
    // issue #45 更正：原实现写 bank1 扇区 0 = 程序区，每次上电擦掉
    // 向量表和正在运行的固件，属数据损坏级 bug。
    // #39（#43 验收修正）：写完后 bank2 句柄复制一份进 Shared 的
    // rst_persist（句柄即 bias_bank，同一 bank2）——`confirm` 要更新
    // 持久化记录（写"已确认"），
    // 否则锁只看本次启动原因，异常复位后正常上电即可绕过。
    // #39（c-wind 三审）：写入规则——**记录反映最近一次复位，但未
    // 确认的异常记录不可被冲掉**。原实现"只在上次记录为空/无效时
    // 才写"，漏洞：上次是正常记录 + 本次看门狗复位 → 本次启动锁住
    // 了，但异常没落盘，再下一次正常上电读到的仍是旧正常记录 →
    // 未确认即可解锁。规则：
    //   1. 本次异常 → 必写（abnormal=1，锁=本次原因+记录双保险）；
    //   2. 上次记录异常未确认 → 保留（正常上电不得洗掉未确认异常，
    //      否则锁在"再下一次上电"又被绕过）；
    //   3. 其余（上次正常/已确认/无效）→ 无条件写本次——正常记录
    //      每次上电都更新，记录始终能看出最近一次复位类型。
    // 锁的唯一出口是地面 `confirm`（见 ctrl_tick，erase+重写为已确认，
    // 之后记录恢复"每次上电更新"）。 */
    let rst_rec: [u8; RSTREC_SIZE] =
        rst_next_record(rst_prev_rec, rst_code, rst_was_abnormal);
    // #45 阶段日志：#39 记录擦写（扇区擦除 ~1s）也要有进入/完成行，
    // 否则卡在这里时最后一行停在 S7 done，看不出卡在复位记录擦写
    cli_tx.write_blocking("#39 rst record enter\r\n");
    if has_bank2 {
        iwdg_slow();
        {
            let mut un = bias_bank.unlocked();
            // #53：擦除/写入失败不再 panic——panic 打印 PACER PANIC 不符
            // 合外设自检失败统一格式，且 panic 路径写的是 panic 记录而非
            // 自检失败记录。改走 boot_fail_wait：统一 "BOOT FAIL:" 文案 +
            // 写 Flash 启动记录 + 停机等待持续喂狗（电机停转）。detail 里
            // 写明是复位记录所在扇区，便于区分其它 Flash 失败。
            if let Err(_) = un.erase_sector(RST_SECTOR_DUAL) {
                boot_fail_wait(PERIPH_FLASH, 7, FAIL_FLASH_ERASE, "rst sector erase");
            }
            if let Err(_) = un.program(RST_OFFSET_DUAL, rst_rec.iter()) {
                boot_fail_wait(PERIPH_FLASH, 7, FAIL_FLASH_PROGRAM, "rst sector program");
            }
        }
        iwdg_restore();
    }
    cli_tx.write_blocking("#39 rst record done\r\n");
    if rst_was_abnormal {
        cli_tx.write_blocking( "RST: ABNORMAL (watchdog) - arm locked, send 'confirm'\r\n");
    }

    // ---- IMU 零偏加载 / 上电标定 ---- (S8：阻塞段，静置标定 ~2.5s)
    BOOT_STAGE.store(8, Ordering::Relaxed);
    {
        let rec = bootlog_encode(KIND_STAGE_ENTER, 8, rst_code, 0, &[0; 12]);
        unsafe { bootlog_append(&rec) };
    }
    cli_tx.write_blocking("S8 enter: IMU bias load/calib\r\n");
    // #63：磁偏置有效标志的运行时来源（沿控制拍 local 资源延用）
    let mut mag_bias_valid = false;
    if let Some(rec) = bias_flash_load(&bias_bank, bias_off) {
        // 有效记录: 直接加载, 免去上电静置标定
        imu.set_gyro_bias(&rec.gyro);
        imu.set_accel_bias(&rec.accel);
        // #63：v2 记录带磁偏置且有效时一并恢复（v1 记录 mag_valid=false，保持 0）
        if rec.mag_valid {
            imu.set_mag_offset(&rec.mag_offset);
        }
        mag_bias_valid = rec.mag_valid;
        cli_tx.write_blocking( "PACER IMU OK\r\nPACER IMU CAL LOADED\r\n");
    } else {
        // 无有效记录: 陀螺只要静止（任意姿态）；加速度必须水平静置。
        // 斜躺时不把重力分量写成加速度零偏。读失败才停机；姿态/运动
        // 不合格则跳过该项、不落盘，下次上电再试。
        let g = imu.calibrate_gyro(500, &mut delay);
        let a = imu.calibrate_accel(500, &mut delay);
        let g_hard = matches!(g, Err(e) if !matches!(e, IcmError::NotStill | IcmError::NotLevel));
        let a_hard = matches!(a, Err(e) if !matches!(e, IcmError::NotStill | IcmError::NotLevel));
        if g_hard || a_hard {
            cli_tx.write_blocking("PACER IMU CAL FAIL\r\n");
            let code = if g_hard && a_hard {
                FAIL_GYRO_ACCEL_CAL
            } else if g_hard {
                FAIL_GYRO_CAL
            } else {
                FAIL_ACCEL_CAL
            };
            boot_fail_wait(PERIPH_IMU_CAL, 8, code, "");
        }
        if matches!(g, Err(IcmError::NotStill)) {
            cli_tx.write_blocking("PACER IMU CAL SKIP gyro (not still)\r\n");
        }
        if matches!(a, Err(IcmError::NotStill)) {
            cli_tx.write_blocking("PACER IMU CAL SKIP accel (not still)\r\n");
        } else if matches!(a, Err(IcmError::NotLevel)) {
            cli_tx.write_blocking("PACER IMU CAL SKIP accel (not level)\r\n");
        }
        if g.is_ok() && a.is_ok() {
            // #63：无有效记录 → 磁偏置标志为 false，落盘用 BiasRecord::new
            // （磁偏置 0、标记无效），避免没做过磁校准的板子被记成有效。
            let rec = build_bias_record(&imu, mag_bias_valid);
            let _ = bias_flash_save(&mut bias_bank, bias_off, bias_sec, &rec);
            cli_tx.write_blocking( "PACER IMU OK\r\nPACER IMU CAL DONE\r\n");
        } else {
            cli_tx.write_blocking("PACER IMU OK\r\nPACER IMU CAL PARTIAL\r\n");
        }
    }

    // 姿态滤波 + 控制闭环（每拍逻辑都在 pacer-core::control，固件只做采样与写 PWM）
    let mut ctrl = ControlLoop::new();
    ctrl.set_imu_ok(imu_ok);
    // #39（#43 验收修正）：解锁锁 = 本次启动异常 **或** 上次持久化记录
    // 异常（未确认）。锁状态随记录持久化——异常复位后即使再次正常
    // 上电，未 `confirm` 前仍禁止解锁；`confirm` 会把持久化记录改写
    // 为"已确认"（abnormal=0），锁随之解除。
    let prev_record_abnormal_unconfirmed = matches!(
        rst_prev_rec,
        Some((_, true))
    );
    ctrl.flight.arm_locked = rst_was_abnormal || prev_record_abnormal_unconfirmed;

    // ---- #25：运行时参数掉电保存 ----
    // 读回已保存的参数记录（与零偏记录不同扇区，互不覆盖）：
    // 有效 → 应用到控制器；无效/无记录/保存失败 → 回默认值并打印
    // PARAM DEFAULTS（地面可见）。
    let (param_off, param_sec) = if has_bank2 {
        (PARAM_OFFSET_DUAL, PARAM_SECTOR_DUAL)
    } else {
        (PARAM_OFFSET_SINGLE, PARAM_SECTOR_SINGLE)
    };
    match params_flash_load(&bias_bank, param_off) {
        Some(p) => {
            p.apply_to_attitude(&mut ctrl.att_ctrl);
            // #25（#43 验收修正）：持久化参数里的悬停油门同样要应用
            // 到混控器（原来只应用增益，hover_thr 记录形同虚设）
            p.apply_hover(&mut ctrl.mixer);
            cli_tx.write_blocking( "PACER PARAM LOADED\r\n");
        }
        None => {
            // 默认值兜底：不需要额外动作（控制器本来就是默认增益），
            // 但必须让地面看得出没有用上已保存参数
            cli_tx.write_blocking( "PACER PARAM DEFAULTS\r\n");
        }
    }

    cli_tx.write_blocking("S8 done: IMU bias/params\r\n");

    // ---- TIM1 PWM: 联调锁死 1000μs ---- (S9)
    BOOT_STAGE.store(9, Ordering::Relaxed);
    {
        let rec = bootlog_encode(KIND_STAGE_ENTER, 9, rst_code, 0, &[0; 12]);
        unsafe { bootlog_append(&rec) };
    }
    cli_tx.write_blocking("S9 enter: TIM1 PWM\r\n");
    let pwm_pins = (
        gpioa.pa8.into_alternate::<1>(),
        gpioe.pe11.into_alternate::<1>(),
        gpioe.pe13.into_alternate::<1>(),
        gpioe.pe14.into_alternate::<1>(),
    );
    let (mut ch_fl, mut ch_fr, mut ch_rl, mut ch_rr) =
        dp.TIM1.pwm(pwm_pins, ESC_PWM_HZ.Hz(), ccdr.peripheral.TIM1, &ccdr.clocks);
    let duty_min = ch_fl.get_max_duty() / 20; // 1000μs
    ch_fl.set_duty(duty_min);
    ch_fr.set_duty(duty_min);
    ch_rl.set_duty(duty_min);
    ch_rr.set_duty(duty_min);
    ch_fl.enable();
    ch_fr.enable();
    ch_rl.enable();
    ch_rr.enable();
    // 自检：核对四路 PWM 配置实际写入（产品审查 2026-12-21：原来只打
    // 完成没核对；二审第 5 项：get_max_duty() 返回 ARR+1，测不出
    // ARR==0——必须直接读 TIM1 寄存器）。核对项：ARR>0、CR1.CEN=1、
    // BDTR.MOE=1（主输出使能，关了四路引脚无输出）、四路 CCER 使能位、
    // 四路 CMP=1000µs 怠速值。任一不符：先把四路写回 1000µs 怠速
    // （防止停在带占空的状态），再打出 TIM1 PWM + 失败原因后停机等待
    // 喂狗。
    {
        let t1 = unsafe { &*pac::TIM1::ptr() };
        let arr = t1.arr.read().arr().bits();
        let cen = t1.cr1.read().cen().bit_is_set();
        let moe = t1.bdtr.read().moe().bit_is_set();
        // CCER：CH1/CH2/CH3/CH4 输出使能 = bit0/4/8/12（CCxE）
        let ccer = t1.ccer.read().bits();
        let ccx_en = (ccer & 0x0001) != 0
            && (ccer & 0x0010) != 0
            && (ccer & 0x0100) != 0
            && (ccer & 0x1000) != 0;
        // 四路 CMP 与 1000µs 怠速值核对（PWM 句柄的 get_duty 即 CCRx）
        let cmp_ok = ch_fl.get_duty() == duty_min
            && ch_fr.get_duty() == duty_min
            && ch_rl.get_duty() == duty_min
            && ch_rr.get_duty() == duty_min;
        if arr == 0 || !cen || !moe || !ccx_en || !cmp_ok {
            // 失败先写回四路 1000µs 怠速（停在确定的安全占空）
            esc_idle!(ch_fl, ch_fr, ch_rl, ch_rr);
            cli_tx.write_blocking("S9 done: TIM1 PWM CHECK FAIL\r\n");
            if arr == 0 {
                boot_fail_wait(PERIPH_TIM1_PWM, 9, FAIL_CONFIG_MISMATCH, "arr=0");
            } else if !cen {
                boot_fail_wait(PERIPH_TIM1_PWM, 9, FAIL_CONFIG_MISMATCH, "cr1.cen=0");
            } else if !moe {
                boot_fail_wait(PERIPH_TIM1_PWM, 9, FAIL_CONFIG_MISMATCH, "bdtr.moe=0");
            } else if !ccx_en {
                boot_fail_wait(PERIPH_TIM1_PWM, 9, FAIL_CONFIG_MISMATCH, "ccer.en=0");
            } else {
                boot_fail_wait(PERIPH_TIM1_PWM, 9, FAIL_CONFIG_MISMATCH, "cmp mismatch");
            }
        }
    }
    cli_tx.write_blocking(
        "PACER PWM ENABLED (1000us idle)\r\nS9 done: TIM1 PWM\r\nPACER LINK DEBUG ON\r\n> ",
    );

    // ---- ADC1 电池 ---- (S10)
    BOOT_STAGE.store(10, Ordering::Relaxed);
    {
        let rec = bootlog_encode(KIND_STAGE_ENTER, 10, rst_code, 0, &[0; 12]);
        unsafe { bootlog_append(&rec) };
    }
    cli_tx.write_blocking("S10 enter: ADC1 battery\r\n");
    // PB1 保持模拟输入态（U9-26；板载无分压网络，需外部按
    // pacer-core battery.rs 的 R1=33k/R2=10k 分压后接入，ADC 脚不得
    // 直连电池；采样走 BatAdc 寄存器级静态函数，句柄不需要进 Local——
    // 原来 bat_pin 传进控制拍是为 OneShot::read 的类型参数，现在已无必要）。
    let _ = gpiob.pb1.into_analog();
    // ADC 内核时钟默认 mux=PLL2P，但本工程未使能 PLL2_P；切到 PER(HSI)。
    unsafe {
        (*pac::RCC::ptr())
            .d3ccipr
            .modify(|_, w| w.adcsel().per());
    }
    // 自检（产品审查 2026-12-21 二审第 4 项）：HAL 的 Adc::adc1()/enable()
    // 内部（power_up 等 LDORDY、calibrate 等 ADCAL、enable 等 ADRDY，
    // adc.rs:677/739）都是无超时阻塞——改用寄存器级 BatAdc（见其注释），
    // 每步等待都有 DWT 超时 + 喂狗。校准/使能失败打出电池 ADC + 原因
    // 后停机等待喂狗。
    if let Err(_) = BatAdc::init() {
        cli_tx.write_blocking("S10 done: ADC1 FAIL (cal)\r\n");
        boot_fail_wait(PERIPH_BAT_ADC, 10, FAIL_ADC_CAL_TIMEOUT, "");
    }
    if let Err(_) = BatAdc::enable() {
        cli_tx.write_blocking("S10 done: ADC1 FAIL (en)\r\n");
        boot_fail_wait(PERIPH_BAT_ADC, 10, FAIL_ADC_ENABLE_TIMEOUT, "");
    }
    // 自检：启动时实际采样一次电池 ADC（原实现只打印 OK 没采过样；
    // 一审整改后用 HAL nb 接口——二审指出 OneShot::read 内部 block!
    // 无限自旋，现统一走 BatAdc 寄存器级有界采样）。
    let bat_sample: Result<u32, ()> = BatAdc::sample_bounded();
    match bat_sample {
        Ok(raw) => {
            let mut s = heapless::String::<48>::new();
            let _ = write!(s, "S10 done: ADC1 OK (raw={})\r\n", raw);
            cli_tx.write_blocking(s.as_str());
        }
        Err(_) => {
            cli_tx.write_blocking("S10 done: ADC1 FAIL\r\n");
            boot_fail_wait(PERIPH_BAT_ADC, 10, FAIL_SAMPLE_TIMEOUT, "");
        }
    }

    // ---- 状态 ----
    let fsm = RemoteFsm::new();
    let cmd_parser = CmdFrameParser::new();
    let cli_line = CliBuf::new();
    // #40：分批导出进度（log 命令用）
    let log_export_idx: usize = 0;
    let tick: u32 = 0;
    let status_count: u32 = 0;
    let imu_err_count: u32 = 0;

    // ---- 遥测流 (USART1, MAVLink v2 common dialect) ----
    let telem_enabled = false;
    let telem_hz: u8 = 10;
    let telem_last_tick: u32 = 0;
    // #37：IMU 数据死住检测初值
    let imu_last_fp: [u32; 6] = [0; 6];
    let imu_stale_count: u32 = 0;
    // IMU 自动日志节流计数器
    let imu_auto_log: u32 = 0;
    // #26：无线命令字节队列初值
    let rc_pending: heapless::Deque<u8, 160> = heapless::Deque::new();
    let rc_pending_overflow: u32 = 0;
    // #22：GPS/NMEA 输入边界——未装传感器（硬件未定，#22）。接入真实
    // 驱动时把 installed 置 true 并把 NMEA 字节流喂 push_bytes()
    let gps: GpsBoundary = GpsBoundary::new(false);
    // #16：ToF 样本输入边界——未装传感器（硬件未定，#16；接入真实
    // 驱动时把 installed 置 true 并把原始测距帧喂 push()）
    let tof: TofBoundary = TofBoundary::new(false);
    // #77：ToF 驱动实例与诊断字段（S12 初始化；None=缺席不阻断启动）。
    // 驱动就绪时控制拍 set_installed(true) 后 push 原始帧。
    // #85 复验阻塞 1：tof_diag 已在 S12 段按 feature 构造（开=TofDiag
    // 含驱动；关=()），这里直接进 Local。
    // #24：水平位置输入边界 + 位置保持开关（默认关，未装定位源）
    let pos: PosBoundary = PosBoundary::new(false);
    let pos_hold_on: bool = false;
    // #79：上一拍飞行状态（解锁沿检测初值 = Disarmed）
    let prev_flight_state: FlightState = FlightState::Disarmed;
    // 产品审查 2026-12-21：GPS / ToF 固件尚未接入，启动时明确打印
    // "未安装"，不因此停机（只有已接入外设失败才停机等待）。
    // #85 复验阻塞 1：GPS 行 master 既有；ToF 行仅 feature 下动态
    // 打印（S12 已在前面完成初始化，这里按结果报告）；不开 feature
    // 时保持 master 逐字一致（两行都打 NOT INSTALLED (not wired)）。
    cli_tx.write_blocking("PACER GPS: NOT INSTALLED (not wired)\r\n");
    #[cfg(feature = "tof_vl53l1x")]
    cli_tx.write_blocking("PACER TOF: VL53L1X driver (feature tof_vl53l1x; see S12 for init result)\r\n");
    #[cfg(not(feature = "tof_vl53l1x"))]
    cli_tx.write_blocking("PACER TOF: NOT INSTALLED (not wired)\r\n");
    // #86 B：光流行仅 feature 下打印（master 无此行——不开 feature 时
    // 启动输出与 master 逐字一致）。
    #[cfg(feature = "flow_pmw3901")]
    cli_tx.write_blocking("PACER FLOW: PMW3901 driver (feature flow_pmw3901; see S13 for init result)\r\n");
    // #40：最小飞行记录（RAM 环形，满 256 条后覆盖最旧——#80 环形缓冲
    // 写入不搬移）
    let log_buf: FlightLog = FlightLog::new();
    // #80：未解锁短时原始 IMU 采集状态机（CLI imulog 控制）
    let imu_capture: RawImuCapture = RawImuCapture::new();
    // #80（c-wind 复验阻塞项）：采集起始 DWT 原始 32 位周期计数
    //（start 时更新；喂样本先 wrapping_sub 再 /256）
    let imu_cap_start_cycles: u32 = 0;
    let mav_raw = MAVLinkV2MessageRaw::new();
    let hb_last_tick: u32 = 0;
    // #53：$PDBG 调试帧——默认开启 20Hz（400Hz 拍每 20 拍一帧）
    let dbg_enabled = true;
    let dbg_hz: u8 = 20;
    let dbg_seq: u32 = 0;
    let dbg_drop_count: u32 = 0;
    let mav_hdr = MavHeader {
        system_id: PACER_SYSTEM_ID as u32,
        component_id: PACER_COMPONENT_ID,
        sequence: 0,
    };

    // ---- TIM2: 400Hz 控制节拍中断 (替代忙等主循环) ---- (S11)
    BOOT_STAGE.store(11, Ordering::Relaxed);
    {
        let rec = bootlog_encode(KIND_STAGE_ENTER, 11, rst_code, 0, &[0; 12]);
        unsafe { bootlog_append(&rec) };
    }
    cli_tx.write_blocking("S11 enter: TIM2/RTIC\r\n");
    cli_tx.write_blocking("S11 tim2 timer 400Hz\r\n");
    let mut tim2 = dp.TIM2.timer(
        config::CFG_CONTROL_HZ.Hz(),
        ccdr.peripheral.TIM2,
        &ccdr.clocks,
    );
    tim2.listen(stm32h7xx_hal::timer::Event::TimeOut);
    // 自检：核对 TIM2 配置实际生效（产品审查 2026-12-21：原来只打
    // 完成没核对）。timer(400Hz) 已设置 PSC/ARR 并 resume；读回 ARR/PSC
    // 非零、CR1.CEN=1 即视为配好。任一不符即停机等待喂狗。
    {
        let t2 = unsafe { &*pac::TIM2::ptr() };
        let arr = t2.arr.read().arr().bits();
        let psc = t2.psc.read().psc().bits();
        let cen = t2.cr1.read().cen().bit_is_set();
        if arr == 0 || psc == 0 || !cen {
            cli_tx.write_blocking("S11 done: TIM2 CHECK FAIL\r\n");
            if arr == 0 {
                boot_fail_wait(PERIPH_TIM2, 11, FAIL_CONFIG_MISMATCH, "arr=0");
            } else if psc == 0 {
                boot_fail_wait(PERIPH_TIM2, 11, FAIL_CONFIG_MISMATCH, "psc=0");
            } else {
                boot_fail_wait(PERIPH_TIM2, 11, FAIL_CONFIG_MISMATCH, "cr1.cen=0");
            }
        }
    }

    cli_tx.write_blocking("PACER RTIC READY\r\nS11 done: TIM2/RTIC READY\r\n> ");

    (
        Shared {
            flash_req: None,
            flash_done: None,
            bias_bank: Some(bias_bank),
            param_off,
            param_sec,
            rst_persist: has_bank2,
        },
        Local {
            led,
            cli_tx,
            cli_rx,
            remote_rx,
            imu,
            imu_ok,
            ctrl,
            ch_fl,
            ch_fr,
            ch_rl,
            ch_rr,
            fsm,
            cmd_parser,
            cli_line,
            tick,
            status_count,
            imu_err_count,
            telem_enabled,
            telem_hz,
            telem_last_tick,
            imu_last_fp,
            imu_stale_count,
            imu_auto_log,
            rc_pending,
            rc_pending_overflow,
            gps,
            tof,
            tof_diag,
            flow_diag,
            pos,
            pos_hold_on,
            prev_flight_state,
            log_buf,
            log_export_idx,
            imu_capture,
            imu_cap_start_cycles,
            mav_raw,
            mav_hdr,
            hb_last_tick,
            dbg_enabled,
            dbg_hz,
            dbg_seq,
            dbg_drop_count,
            delay,
            bias_off,
            bias_sec,
            // #63：磁硬铁校准采集状态（CLI start 置 Some，主循环每拍累计）
            mag_calib: None,
            // #63：磁偏置有效标志（上电按有效记录的内容初始化）
            mag_bias_valid,
        },
    )
    }

    // ---- 控制任务: 400Hz (TIM2 中断驱动, 替代原忙等主循环; 每拍逻辑与原循环逐行等价) ----
    #[task(local = [led, cli_tx, cli_rx, remote_rx, imu, imu_ok, ctrl,
        ch_fl, ch_fr, ch_rl, ch_rr, fsm, cmd_parser, cli_line,
        tick, status_count, imu_err_count, telem_enabled, telem_hz,
        telem_last_tick, mav_raw, mav_hdr, hb_last_tick, dbg_enabled, dbg_hz, dbg_seq, dbg_drop_count,
        delay, bias_off, bias_sec, mag_calib, mag_bias_valid,
        imu_last_fp, imu_stale_count, imu_auto_log, rc_pending, rc_pending_overflow, log_buf,
        log_export_idx, imu_capture, imu_cap_start_cycles, gps, tof, tof_diag, flow_diag, pos, pos_hold_on,
        prev_flight_state], shared = [flash_req, flash_done, bias_bank, param_off, param_sec, rst_persist], binds = TIM2, priority = 1)]
    fn ctrl_tick(mut ctx: ctrl_tick::Context) {
        // 解构 local 资源 (RTIC 生成的字段是 &mut T 引用, marker 为 PhantomData)
        let ctrl_tick::LocalResources {
            __rtic_internal_marker: _,
            led,
            cli_tx,
            cli_rx,
            remote_rx,
            imu,
            imu_ok: imu_ok_ref,
            ctrl,
            ch_fl,
            ch_fr,
            ch_rl,
            ch_rr,
            fsm,
            cmd_parser,
            cli_line,
            tick: tick_ref,
            status_count: status_count_ref,
            imu_err_count: imu_err_count_ref,
            telem_enabled: telem_enabled_ref,
            telem_hz: telem_hz_ref,
            telem_last_tick: telem_last_tick_ref,
            imu_last_fp: imu_last_fp_ref,
            imu_stale_count: imu_stale_count_ref,
            imu_auto_log: imu_auto_log_ref,
            rc_pending,
            rc_pending_overflow: rc_pending_overflow_ref,
            log_buf,
            log_export_idx: log_export_idx_ref,
            imu_capture,
            imu_cap_start_cycles: imu_cap_start_cycles_ref,
            gps,
            tof,
            tof_diag,
            flow_diag,
            pos,
            pos_hold_on: pos_hold_on_ref,
            prev_flight_state: prev_flight_state_ref,
            mav_raw,
            mav_hdr,
            hb_last_tick,
            dbg_enabled: dbg_enabled_ref,
            dbg_hz: dbg_hz_ref,
            dbg_seq: dbg_seq_ref,
            dbg_drop_count: dbg_drop_count_ref,
            delay,
            bias_off: bias_off_ref,
            bias_sec: bias_sec_ref,
            mag_calib,
            mag_bias_valid: mag_bias_valid_ref,
        } = ctx.local;
        // 标量状态取拷贝, 任务尾部写回; 其余资源直接用引用绑定
        let mut tick: u32 = *tick_ref;
        // #40：分批导出进度（拍尾写回；本地拷贝便于 CLI 段递增）
        let mut log_export_idx: usize = *log_export_idx_ref;
        let mut status_count: u32 = *status_count_ref;
        let mut imu_err_count: u32 = *imu_err_count_ref;
        let mut telem_enabled: bool = *telem_enabled_ref;
        let mut telem_hz: u8 = *telem_hz_ref;
        let mut telem_last_tick: u32 = *telem_last_tick_ref;
        let mut imu_ok: bool = *imu_ok_ref;
        // #24：位置保持开关（拍尾写回）
        let mut pos_hold_on: bool = *pos_hold_on_ref;
        // #79：上一拍飞行状态（拍尾写回；解锁沿检测用）
        let mut prev_flight_state: FlightState = *prev_flight_state_ref;
        // #37：IMU 数据死住检测状态（拍尾写回）
        let mut imu_last_fp: [u32; 6] = *imu_last_fp_ref;
        let mut imu_stale_count: u32 = *imu_stale_count_ref;
        let mut imu_auto_log: u32 = *imu_auto_log_ref;
        // #85 复验阻塞 1：ToF 驱动 + 诊断在 TofDiag 内（feature 开时
        // 拆字段可变借用——直接原地改，无需拍尾写回；关时 tof_diag 是
        // &mut ()，绑定到下划线避免 unused）。
        #[cfg(feature = "tof_vl53l1x")]
        let TofDiag {
            drv: tof_drv,
            status_raw: tof_last_status_raw,
            status_code: tof_last_status_code,
            signal_mcps: tof_last_signal_mcps,
            ambient_mcps: tof_last_ambient_mcps,
            i2c_err: tof_i2c_err,
        } = tof_diag;
        #[cfg(not(feature = "tof_vl53l1x"))]
        let _ = &tof_diag;
        // #86 B：光流驱动 + 换算/积分/仲裁在 FlowDiag 内（feature 开
        // 时拆字段可变借用——直接原地改，无需拍尾写回；关时 flow_diag
        // 是 &mut ()，绑定到下划线避免 unused）。
        #[cfg(feature = "flow_pmw3901")]
        let FlowDiag {
            drv: flow_drv,
            cfg: flow_cfg,
            itg: flow_itg,
            arb: flow_arb,
            last_dx: flow_last_dx,
            last_dy: flow_last_dy,
            last_quality: flow_last_quality,
            last_vx: flow_last_vx,
            last_vy: flow_last_vy,
            last_frame_us: flow_last_frame_us,
            last_good_us: flow_last_good_us,
            prev_pos: flow_prev_pos,
            last_out: flow_last_out,
            unhealthy: flow_unhealthy,
            active_src: flow_active_src,
            frames: flow_frames,
            bus_err: flow_bus_err,
        } = flow_diag;
        #[cfg(not(feature = "flow_pmw3901"))]
        let _ = &flow_diag;
        // #53：$PDBG 调试帧状态（拍尾写回）
        let mut dbg_enabled: bool = *dbg_enabled_ref;
        let mut dbg_hz: u8 = *dbg_hz_ref;
        let mut dbg_seq: u32 = *dbg_seq_ref;
        let mut dbg_drop_count: u32 = *dbg_drop_count_ref;
        // #26：无线命令队列（队列资源本身是引用，直接用；溢出计数拍尾写回）
        let mut rc_pending_overflow: u32 = *rc_pending_overflow_ref;
        // #63：磁偏置有效标志（拍尾写回）
        let mut mag_bias_valid: bool = *mag_bias_valid_ref;

        iwdg_feed(); // 每拍喂狗 (500ms 掉死自动复位)
        tick = tick.wrapping_add(1);
        // #28：单拍耗时度量起点（DWT 周期计数）
        let tick_start_cycles = cortex_m::peripheral::DWT::cycle_count();

        /* ---- #43 验收（c-wind 二审）：flash_worker 落盘结果播报 ----
         * 参数落盘/confirm 持久化已移交低优先级任务（扇区擦除 ~1s 不能
         * 占用 400Hz 控制拍）。worker 写完置 flash_done，这里向地面播报
         * 最终结果并清标志——CLI 命令即时回复是 "pending"，结果以本播报
         * 为准。 */
        ctx.shared.flash_done.lock(|d| {
            if let Some(ok) = d.take() {
                cli_tx.push_str(if ok {
                    "\r\n[OK] flash saved\r\n> "
                } else {
                    "\r\n[ERR] flash save FAILED (record not persisted)\r\n> "
                });
            }
        });

    /* --- #29：先非阻塞清空 USART1 发送队列（上拍入队的 CLI/状态/
     * MAVLink 字节）。TX 忙即返回，不阻塞控制拍。 --- */
    cli_tx.drain();

    /* --- CLI 字节处理 ---
     * #26：地面串口字节耗尽后，继续处理无线命令队列（rc_pending）——
     * 无线命令走与地面 CLI 逐字节完全相同的解析+分发路径。 */
    'cli_loop: loop {
        let b = match cli_rx.read() {
            Ok(b) => b,
            Err(_) => match rc_pending.pop_front() {
                Some(b) => b,
                None => break 'cli_loop,
            },
        };
        if let Some(line) = cli_line.push(b) {
                    let line: &str = line.as_str();
                    match cli::parse(line) {
                        Some(CliCmd::Help) => {
                            #[cfg(feature = "tof_vl53l1x")]
                            cli_tx.push_str("\r\nCommands: help status sysinfo imu gps pos mag magtest tofdiag dbg dump log imulog pid set reset confirm mode motor telem scan bias calib config reboot\r\ncalib gyro = still, any attitude; calib accel = still and level, Z up\r\ncalib mag [start|stop|cancel] = magnetometer hard-iron calib (non-blocking, rotate slowly around all axes)\r\nbias mag [x|y|z <v>|reset] = magnetometer offset (LSB)\r\nimulog [start [sec]|stop|clear] = raw IMU capture (disarmed only; export batches)\r\ntofdiag = VL53L1X ToF read-only status (driver/last range/RANGESTATUS/i2c errors)\r\nflowdiag = PMW3901 flow read-only status (driver/last counts/quality/speed)\r\n> ");
                            #[cfg(not(feature = "tof_vl53l1x"))]
                            cli_tx.push_str("\r\nCommands: help status sysinfo imu gps pos mag magtest dbg dump log imulog pid set reset confirm mode motor telem scan bias calib config reboot\r\ncalib gyro = still, any attitude; calib accel = still and level, Z up\r\ncalib mag [start|stop|cancel] = magnetometer hard-iron calib (non-blocking, rotate slowly around all axes)\r\nbias mag [x|y|z <v>|reset] = magnetometer offset (LSB)\r\nimulog [start [sec]|stop|clear] = raw IMU capture (disarmed only; export batches)\r\n> ");
                        }
                        Some(CliCmd::Status) => {
                            let a = ctrl.filter.attitude();
                            let mut s = String::<128>::new();
                            let _ = write!(
                                s,
                                "R={} P={} Y={} imu={} bat={:.2}V st={} t={}ms\r\n> ",
                                a.roll as i32,
                                a.pitch as i32,
                                a.yaw as i32,
                                imu_ok as u8,
                                ctrl.battery_v,
                                ctrl.battery_status as u8,
                                tick * LOOP_US / 1000
                            );
                            cli_tx.push_str(s.as_str());
                        }
                        Some(CliCmd::Sysinfo) => {
                            let mut s = String::<160>::new();
                            // #28：CYCCNT + 控制拍耗时（周期数，真机实测数据，
                            // 本机未测）。over = 超出一拍预算 640k 周期的拍数。
                            let _ = write!(
                                s,
                                "MCU=STM32H743 MHz=256 CYCCNT={}\r\ntick_us last={} max={} over={}\r\n> ",
                                cortex_m::peripheral::DWT::cycle_count(),
                                TICK_CYCLES_LAST.load(core::sync::atomic::Ordering::Relaxed) / 256,
                                TICK_CYCLES_MAX.load(core::sync::atomic::Ordering::Relaxed) / 256,
                                TICK_CYCLES_OVER.load(core::sync::atomic::Ordering::Relaxed)
                            );
                            cli_tx.push_str(s.as_str());
                        }
                        Some(CliCmd::Imu) => {
                            // #36：只读取并显示，不再额外推进控制环自己的
                            // 姿态滤波器（之前 update 会把滤波多推一拍）
                            let mut sample = pacer_core::imu_types::ImuSample::default();
                            match imu.read(&mut sample) {
                                Ok(()) => {
                                    let mut s = String::<160>::new();
                                    let _ = write!(
                                        s,
                                        "ax={} ay={} az={} gx={} gy={} gz={}\r\n> ",
                                        sample.accel.x as i16,
                                        sample.accel.y as i16,
                                        sample.accel.z as i16,
                                        sample.gyro.x as i16,
                                        sample.gyro.y as i16,
                                        sample.gyro.z as i16
                                    );
                                    cli_tx.push_str(s.as_str());
                                }
                                Err(_) => {
                                    cli_tx.push_str("PACER IMU READ ERR\r\n> ")
                                }
                            }
                        }
                        Some(CliCmd::Gps) => {
                            // #22：GPS 输入边界状态可见——上板复核真机
                            // 读数用。只读边界状态，不推进解析。
                            // #79：补质量字段（sats/hdop/speed/course）与
                            // 回家点状态语义（home=0 且定位有效 = 解锁时
                            // 质量不合格/未记录，本次飞行无回家点）。
                            let st_s = match gps.status() {
                                pacer_core::gps_boundary::GpsStatus::NotInstalled => "NotInstalled",
                                pacer_core::gps_boundary::GpsStatus::NoNewData => "NoNewData",
                                pacer_core::gps_boundary::GpsStatus::Unhealthy => "Unhealthy",
                                pacer_core::gps_boundary::GpsStatus::Fresh => "Fresh",
                            };
                            let (sent, cs_err, noise) = gps.stats();
                            let f = gps.fix();
                            // 回家点状态（#79 复验：区分未解锁与已解锁无
                            // 合格定位——未解锁（Disarmed/Armed）时还没
                            // 到解锁沿，旧文案 "none (quality gate)" 会
                            // 误报质量拦截）：
                            // - recorded：已记录回家点
                            // - none (disarmed)：未解锁，尚未到解锁沿
                            // - none (quality gate)：已解锁/飞行中，定位
                            //   有效但解锁沿质量不合格（本次飞行无回家点）
                            // - none (no fix)：已解锁/飞行中，定位无效
                            let disarmed_like = prev_flight_state == FlightState::Disarmed
                                || prev_flight_state == FlightState::Armed;
                            let home_s = if gps.home().is_some() {
                                "recorded"
                            } else if disarmed_like {
                                "none (disarmed)"
                            } else if f.valid {
                                "none (quality gate)"
                            } else {
                                "none (no fix)"
                            };
                            // hdop 为 None 时输出 "-"（unwrap_or(0.0) 会
                            // 打印成 hdop=0.00 造成误读）
                            let hdop_s: heapless::String<12> = match f.hdop {
                                Some(h) => {
                                    let mut t: heapless::String<12> = heapless::String::new();
                                    let _ = write!(t, "{:.2}", h);
                                    t
                                }
                                None => {
                                    let mut t: heapless::String<12> = heapless::String::new();
                                    t.push('-').ok();
                                    t
                                }
                            };
                            let mut s = String::<192>::new();
                            let _ = write!(
                                s,
                                "gps status={} valid={} home={} sats={} hdop={} spd={:.2} crs={:.1} sent={} cserr={} noise={} rej={}\r\n> ",
                                st_s,
                                f.valid as u8,
                                home_s,
                                f.sats,
                                hdop_s.as_str(),
                                f.speed_mps.unwrap_or(0.0),
                                f.course_deg.unwrap_or(0.0),
                                sent,
                                cs_err,
                                noise,
                                gps.unhealthy_count()
                            );
                            cli_tx.push_str(s.as_str());
                        }
                        Some(CliCmd::Pos { action }) => {
                            // #24：位置保持开关。engage 仅在有效定位时
                            // 生效（无定位/不健康时报错不假装有位置）。
                            match action {
                                pacer_core::cli::PosAction::Query => {
                                    let mut s = String::<160>::new();
                                    let _ = write!(
                                        s,
                                        "pos on={} poshold={} src={} rej={}\r\n> ",
                                        pos_hold_on as u8,
                                        ctrl.pos_hold.target.is_some() as u8,
                                        pos.status() as u8,
                                        pos.unhealthy_count()
                                    );
                                    cli_tx.push_str(s.as_str());
                                }
                                pacer_core::cli::PosAction::Engage => {
                                    if pos.status()
                                        == pacer_core::pos_boundary::PosStatus::Fresh
                                    {
                                        pos_hold_on = true;
                                        cli_tx.push_str("pos hold armed (locks on next fresh fix)\r\n> ");
                                    } else {
                                        cli_tx.push_str("[ERR] no valid position, pos hold not set\r\n> ");
                                    }
                                }
                                pacer_core::cli::PosAction::Disengage => {
                                    pos_hold_on = false;
                                    cli_tx.push_str("pos hold off\r\n> ");
                                }
                            }
                        }
                        Some(CliCmd::TofDiag) => {
                            // #77/#85 复验阻塞 4：ToF 只读状态查询——
                            // 驱动状态（feature 未启用 / 初始化失败 /
                            // 正常）、最近读数、最近 RANGESTATUS 原始值
                            // 与短码、I2C 错误计数。只查询，不改变状态。
                            #[cfg(not(feature = "tof_vl53l1x"))]
                            {
                                cli_tx.push_str("tof: feature disabled\r\n> ");
                            }
                            #[cfg(feature = "tof_vl53l1x")]
                            {
                                let drv_s = if tof_drv.is_some() {
                                    "ok"
                                } else {
                                    "init fail / absent"
                                };
                                let last_mm = tof.last_taken();
                                let mut s = String::<192>::new();
                                let _ = write!(
                                    s,
                                    "tof drv={} installed={} last={}mm status_raw={} status={} signal={:.1} ambient={:.1} i2cerr={} period={}ms budget={}us\r\n> ",
                                    drv_s,
                                    tof.installed() as u8,
                                    last_mm.map(|v| v as i32).unwrap_or(-1),
                                    *tof_last_status_raw,
                                    *tof_last_status_code,
                                    *tof_last_signal_mcps,
                                    *tof_last_ambient_mcps,
                                    *tof_i2c_err,
                                    config::CFG_TOF_PERIOD_MS,
                                    config::CFG_TOF_TIMING_BUDGET_US
                                );
                                cli_tx.push_str(s.as_str());
                            }
                        }
                        Some(CliCmd::FlowDiag) => {
                            // #86 B：光流只读状态查询——驱动状态（feature
                            // 未启用 / 初始化失败 / 正常）、最近运动计数
                            // 与质量、换算后的世界系速度、活跃位置源。
                            // 只查询，不改变传感器或总线配置。
                            #[cfg(not(feature = "flow_pmw3901"))]
                            {
                                cli_tx.push_str("flow: feature disabled\r\n> ");
                            }
                            #[cfg(feature = "flow_pmw3901")]
                            {
                                let drv_s = match flow_drv {
                                    Some(d) => {
                                        if d.ready() {
                                            "ok"
                                        } else if d.error().is_some() {
                                            "init fail"
                                        } else {
                                            "init.."
                                        }
                                    }
                                    None => "absent",
                                };
                                let src_s = match *flow_active_src {
                                    PosSourceKind::Gps => "gps",
                                    PosSourceKind::Flow => "flow",
                                    PosSourceKind::None => "none",
                                };
                                let mut s = String::<256>::new();
                                let _ = write!(
                                    s,
                                    "flow drv={} frames={} buserr={} last=({},{}) q={} v=({:.2},{:.2})m/s src={} unhealthy={} scale={} pins=PB{}/PB{}/PB{}+PE{} (unconfirmed)\r\n> ",
                                    drv_s,
                                    *flow_frames,
                                    *flow_bus_err,
                                    *flow_last_dx,
                                    *flow_last_dy,
                                    *flow_last_quality,
                                    *flow_last_vx,
                                    *flow_last_vy,
                                    src_s,
                                    *flow_unhealthy as u8,
                                    flow_cfg.count_scale,
                                    config::CFG_FLOW_SPI_SCK_PIN,
                                    config::CFG_FLOW_SPI_MISO_PIN,
                                    config::CFG_FLOW_SPI_MOSI_PIN,
                                    config::CFG_FLOW_SPI_CS_PIN
                                );
                                cli_tx.push_str(s.as_str());
                            }
                        }
                        Some(CliCmd::Mag) => {
                            // #33：磁质量状态可见——上板复核真机读数用。
                            // 只读控制环已有状态，不再推进滤波器。
                            let mut s = String::<160>::new();
                            let st = match ctrl.filter.mag_status() {
                                pacer_core::mag_quality::MagStatus::Ok => "ok",
                                pacer_core::mag_quality::MagStatus::Degraded => "degr",
                                pacer_core::mag_quality::MagStatus::NormRange => "norm",
                                pacer_core::mag_quality::MagStatus::Jump => "jump",
                                pacer_core::mag_quality::MagStatus::Stale => "stale",
                                pacer_core::mag_quality::MagStatus::NoData => "nodata",
                            };
                            // 同时读一拍原始磁力计三轴（LSB，AK09916 0.15µT/LSB），
                            // 排查 norm/stale 拒绝时需要看原始值
                            let mut sample = pacer_core::imu_types::ImuSample::default();
                            let (mx, my, mz, read_err) = match imu.read(&mut sample) {
                                Ok(()) => (sample.mag.x as i32, sample.mag.y as i32, sample.mag.z as i32, false),
                                Err(_) => (0, 0, 0, true),
                            };
                            let (st1, st2) = imu.mag_st1_st2();
                            let _ = write!(
                                s,
                                "{}={} {} {} st1=0x{:02X} st2=0x{:02X} status={} fused={} rejects={} Y={:.1}\r\n> ",
                                if read_err { "mag ERR" } else { "mag" },
                                mx,
                                my,
                                mz,
                                st1,
                                st2,
                                st,
                                ctrl.filter.mag_fused() as u8,
                                ctrl.filter.mag_reject_count(),
                                ctrl.filter.attitude().yaw
                            );
                            cli_tx.push_str(s.as_str());
                        }
                        Some(CliCmd::Pid) => {
                            // 六组增益
                            let mut s = String::<256>::new();
                            let _ = write!(
                                s,
                                "\r\nPID gains:\r\n  roll rate : kp={} ki={} kd={}\r\n  pitch rate: kp={} ki={} kd={}\r\n  yaw rate  : kp={} ki={} kd={}\r\n  roll angle : kp={} ki={} kd={}\r\n  pitch angle: kp={} ki={} kd={}\r\n> ",
                                ctrl.att_ctrl.rate_gains(cli::Axis::Roll, true).unwrap_or((0.0, 0.0, 0.0)).0,
                                ctrl.att_ctrl.rate_gains(cli::Axis::Roll, true).unwrap_or((0.0, 0.0, 0.0)).1,
                                ctrl.att_ctrl.rate_gains(cli::Axis::Roll, true).unwrap_or((0.0, 0.0, 0.0)).2,
                                ctrl.att_ctrl.rate_gains(cli::Axis::Pitch, true).unwrap_or((0.0, 0.0, 0.0)).0,
                                ctrl.att_ctrl.rate_gains(cli::Axis::Pitch, true).unwrap_or((0.0, 0.0, 0.0)).1,
                                ctrl.att_ctrl.rate_gains(cli::Axis::Pitch, true).unwrap_or((0.0, 0.0, 0.0)).2,
                                ctrl.att_ctrl.rate_gains(cli::Axis::Yaw, true).unwrap_or((0.0, 0.0, 0.0)).0,
                                ctrl.att_ctrl.rate_gains(cli::Axis::Yaw, true).unwrap_or((0.0, 0.0, 0.0)).1,
                                ctrl.att_ctrl.rate_gains(cli::Axis::Yaw, true).unwrap_or((0.0, 0.0, 0.0)).2,
                                ctrl.att_ctrl.rate_gains(cli::Axis::Roll, false).unwrap_or((0.0, 0.0, 0.0)).0,
                                ctrl.att_ctrl.rate_gains(cli::Axis::Roll, false).unwrap_or((0.0, 0.0, 0.0)).1,
                                ctrl.att_ctrl.rate_gains(cli::Axis::Roll, false).unwrap_or((0.0, 0.0, 0.0)).2,
                                ctrl.att_ctrl.rate_gains(cli::Axis::Pitch, false).unwrap_or((0.0, 0.0, 0.0)).0,
                                ctrl.att_ctrl.rate_gains(cli::Axis::Pitch, false).unwrap_or((0.0, 0.0, 0.0)).1,
                                ctrl.att_ctrl.rate_gains(cli::Axis::Pitch, false).unwrap_or((0.0, 0.0, 0.0)).2,
                            );
                            cli_tx.push_str(s.as_str());
                        }
                        Some(CliCmd::SetPid { axis, rate_mode, param, value }) => {
                            // #43 验收修正（c-wind 二审）：增益变更的内存
                            // 应用 + 区间校验仍在此处（亚微秒级，不影响控制
                            // 拍），Flash 扇区擦写移交给低优先级 worker——
                            // 擦除 ~1s 自旋不能发生在 400Hz 中断里。落盘
                            // 只能未解锁（地面），飞行中拒绝。
                            if maintenance_allowed(ctrl.flight.state).is_err() {
                                cli_tx.push_str("\r\n[ERR] not disarmed (pid changes only on ground)\r\n> ");
                            } else {
                            // #25：串口改参数必须经参数表上下限，不再直接
                            // 改控制器绕过 Params::set 的区间检查。内存先
                            // 应用（增益立即生效），落盘异步（见 flash_worker）。
                            let idx = Params::gain_index(axis, rate_mode, param);
                            let ok_range = match idx {
                                Some(i) => {
                                    let mut chk = Params::defaults();
                                    chk.copy_gains_from_attitude(&ctrl.att_ctrl);
                                    let ok = chk.set(i, value).is_ok();
                                    if ok {
                                        chk.apply_to_attitude(&mut ctrl.att_ctrl);
                                    }
                                    ok
                                }
                                None => false,
                            };
                            if ok_range {
                                // 增益快照 = 控制器现值（含本次变更）；目标项
                                // 的值已在 apply 时写进控制器，快照自然带上。
                                let mut snap = Params::defaults();
                                snap.copy_gains_from_attitude(&ctrl.att_ctrl);
                                let accepted = ctx.shared.flash_req.lock(|r| {
                                    if r.is_none() {
                                        *r = Some(FlashReq::SaveGains(snap));
                                        true
                                    } else { false }
                                });
                                let mut s = String::<128>::new();
                                let _ = write!(
                                    s,
                                    "\r\n[OK] {} {} {}={}{}\r\n> ",
                                    if rate_mode { "rate" } else { "angle" },
                                    match axis { cli::Axis::Roll => "roll", cli::Axis::Pitch => "pitch", cli::Axis::Yaw => "yaw" },
                                    match param { cli::PidParam::Kp => "kp", cli::PidParam::Ki => "ki", cli::PidParam::Kd => "kd" },
                                    value,
                                    if accepted { " (flash save pending)" } else { " (flash save BUSY, memory applied)" }
                                );
                                cli_tx.push_str(s.as_str());
                            } else {
                                // 区间外或 yaw+angle 组合无效
                                cli_tx.push_str("\r\n[ERR] out of range (params limits)\r\n> ");
                            }
                            }
                        }
                        Some(CliCmd::Confirm) => {
                            // #39：确认异常复位，解除解锁锁（地面明确确认）。
                            // 锁随持久化记录跨上电保持，confirm 必须改写记录
                            // （erase+重写 abnormal=0），否则下次正常上电又被锁。
                            // #43 验收（c-wind 二审）：记录擦写同参数落盘一并
                            // 移交低优先级 flash_worker——内存锁立即解除（飞手
                            // 无需等擦写完成），持久化异步完成、结果由 ctrl_tick
                            // 下一拍播报。
                            if ctrl.flight.arm_locked {
                                ctrl.flight.arm_locked = false;
                                let accepted = ctx.shared.flash_req.lock(|r| {
                                    if r.is_none() {
                                        *r = Some(FlashReq::ConfirmReset);
                                        true
                                    } else { false }
                                });
                                let mut s = heapless::String::<96>::new();
                                let _ = write!(
                                    s,
                                    "\r\n[OK] reset lock confirmed, arm allowed{}\r\n> ",
                                    if accepted { " (persisting...)" } else { " (persist BUSY, memory confirmed)" }
                                );
                                cli_tx.push_str(s.as_str());
                            } else {
                                cli_tx.push_str("\r\n[OK] no reset lock\r\n> ");
                            }
                        }
                        Some(CliCmd::Log) => {
                            // #40（#43 验收修正）：导出最小飞行记录。
                            // 两条纪律：
                            // 1. 分批——TX 队列 16KB，单条最坏 ~64B，256 条
                            //    最坏 ~16.4KB 会溢出。每条入队前看队列剩余
                            //    空间，装不下即停（进度留在 log_export_idx），
                            //    下次 `log` 从断点继续。
                            // 2. 不完整不清空——只有全部条目都发出去了
                            //    才清缓冲；半途而废的导出保留记录。
                            // #80：缓冲改为 pacer-core 写入不搬移的环形
                            // （FlightLog）。数据不被覆盖前移时断点始终
                            // 有效（resume_from_note 校验越界）；写满后
                            // 覆盖最旧条目时固件 push 侧作废断点（置 0，
                            // 下次 log 从头导出）。
                            let n = log_buf.len();
                            // 环形覆盖（wrapped）时旧断点指向的条目已被
                            // 新数据占用：作废重置（与原实现"内容前移作废
                            // 进度"行为一致），下次 log 从头导出。
                            if log_export_idx > n {
                                log_export_idx = 0;
                            }
                            if log_export_idx == 0 {
                                cli_tx.push_str("\r\n--- flight log (10Hz, oldest first) ---\r\n");
                            }
                            let mut sent = 0usize;
                            for i in log_export_idx..n {
                                let e = log_buf.get(i).unwrap();
                                let mut s = heapless::String::<96>::new();
                                let _ = write!(
                                    s,
                                    "{}.{},st{},r{},{},m{},{},{},{},alt{},tick{}us,rc{}\r\n",
                                    e.t_s / 10,
                                    e.t_s % 10,
                                    e.state,
                                    e.roll,
                                    e.pitch,
                                    e.thr,
                                    e.m2,
                                    e.m3,
                                    e.m4,
                                    e.alt_cm,
                                    e.tick_us,
                                    e.fresh
                                );
                                if cli_tx.free() < s.len() {
                                    break;
                                }
                                cli_tx.push_str(s.as_str());
                                log_export_idx += 1;
                                sent += 1;
                            }
                            if log_export_idx >= n {
                                let mut s = heapless::String::<48>::new();
                                let _ = write!(s, "--- {} entries, buffer cleared ---\r\n> ", n);
                                cli_tx.push_str(s.as_str());
                                log_buf.clear();
                                log_export_idx = 0;
                            } else {
                                let mut s = heapless::String::<64>::new();
                                let _ = write!(
                                    s,
                                    "--- sent {}, {} pending (send 'log' to continue) ---\r\n> ",
                                    sent,
                                    n - log_export_idx
                                );
                                cli_tx.push_str(s.as_str());
                            }
                        }
                        Some(CliCmd::ImuLog { action }) => {
                            // #80：未解锁短时原始 IMU 采集。
                            // start 仅 Disarmed（维护命令同一集中判断）；
                            // 导出分批（每条入队前查队列剩余空间，装不下
                            // 即停在断点，下次 imulog 续传）；导出中断不
                            // 损坏数据。采集期间解锁在控制拍 tick() 里停止，
                            // 不影响飞行控制。
                            match action {
                                ImuLogAction::Start(sec) => {
                                    if maintenance_allowed(ctrl.flight.state).is_err() {
                                        cli_tx.push_str("\r\n[ERR] not disarmed (imu capture only on ground)\r\n> ");
                                    } else if imu_capture.active() {
                                        cli_tx.push_str("\r\n[ERR] imulog already capturing\r\n> ");
                                    } else {
                                        // c-wind 复验阻塞项：保存 DWT 原始
                                        // 32 位周期计数（不除 256）。喂样本
                                        // 时对（起始, 样本）两个原始计数先
                                        // wrapping_sub 再 /256——DWT 约
                                        // 16.78s 回绕一次，先除 256 会在
                                        // 微秒域得到 2^24 回绕周期，与 32 位
                                        // wrapping_sub 假设不匹配
                                        *imu_cap_start_cycles_ref =
                                            cortex_m::peripheral::DWT::cycle_count();
                                        // start_us 基准归零：喂样本时固件直接传
                                        // 相对微秒（rel_us_from_cycles 换算，
                                        // 回绕安全），t_rel = t_abs - 0 = 传入值
                                        imu_capture.start(
                                            sec,
                                            1.0 / config::CFG_CONTROL_HZ as f32,
                                            0,
                                        );
                                        let mut s = String::<96>::new();
                                        // sec>0 时附时限；0/缺省=不限时写满为止
                                        if sec > 0.0 {
                                            let _ = write!(
                                                s,
                                                "\r\n[OK] imu capture started (max {}.{:02}s, cap 750 @400Hz)\r\n> ",
                                                sec as u32,
                                                ((sec * 100.0) as u32) % 100
                                            );
                                        } else {
                                            let _ = write!(
                                                s,
                                                "\r\n[OK] imu capture started (no time limit, cap 750 @400Hz)\r\n> "
                                            );
                                        }
                                        cli_tx.push_str(s.as_str());
                                    }
                                }
                                ImuLogAction::Stop => {
                                    if imu_capture.active() {
                                        imu_capture.stop();
                                        let mut s = String::<96>::new();
                                        let _ = write!(
                                            s,
                                            "\r\n[OK] imu capture stopped: {} samples\r\n> ",
                                            imu_capture.len()
                                        );
                                        cli_tx.push_str(s.as_str());
                                    } else {
                                        let mut s = String::<96>::new();
                                        let _ = write!(
                                            s,
                                            "\r\n[OK] no capture running ({} samples buffered)\r\n> ",
                                            imu_capture.len()
                                        );
                                        cli_tx.push_str(s.as_str());
                                    }
                                }
                                ImuLogAction::Clear => {
                                    let n = imu_capture.len();
                                    imu_capture.clear();
                                    let mut s = String::<64>::new();
                                    let _ = write!(
                                        s,
                                        "\r\n[OK] imu capture cleared ({} samples)\r\n> ",
                                        n
                                    );
                                    cli_tx.push_str(s.as_str());
                                }
                                ImuLogAction::Export => {
                                    // 分批导出：每条入队前查队列剩余空间，
                                    // 装不下整行即停（断点留在 imu_capture，
                                    // 下次 imulog 从断点继续）。导出过程中
                                    // 解锁不影响（采集已结束才有数据可导，
                                    // 导出只走 TX 队列）。
                                    // c-wind 验收阻塞 3：采集中拒绝导出
                                    // （议题口径=采集结束后再分批导出；
                                    // 采集中导出会与 push_sample/export
                                    // 断点推进交错，且 Deque 边写边读
                                    // 语义不清）。
                                    if imu_capture.active() {
                                        let mut s = String::<96>::new();
                                        let _ = write!(
                                            s,
                                            "\r\n[ERR] capture still running ({} samples, send 'imulog stop' first)\r\n> ",
                                            imu_capture.len()
                                        );
                                        cli_tx.push_str(s.as_str());
                                    } else {
                                    let total = imu_capture.len();
                                    if total == 0 {
                                        cli_tx.push_str("\r\n--- imu capture empty (start with 'imulog start') ---\r\n> ");
                                    } else {
                                        if imu_capture.export_idx() == 0 {
                                            cli_tx.push_str("\r\n--- imu raw capture (relative us, ax/ay/az x0.001 m/s2, gx/gy/gz x0.01 deg/s, mag LSB) ---\r\n");
                                        }
                                        // 单行最坏 ~64B；按队列剩余空间算本批上限
                                        let max_by_tx = cli_tx.free() / 64;
                                        imu_capture.export_batch(max_by_tx.max(1), |e| {
                                            let mut s = heapless::String::<96>::new();
                                            let _ = write!(
                                                s,
                                                "imulog,{},{},{},{},{},{},{},{},{},{},{}\r\n",
                                                e.t_rel_us,
                                                e.ax, e.ay, e.az,
                                                e.gx, e.gy, e.gz,
                                                e.mx, e.my, e.mz,
                                                e.flags
                                            );
                                            if cli_tx.free() < s.len() {
                                                return Err(());
                                            }
                                            cli_tx.push_str(s.as_str());
                                            Ok(())
                                        });
                                        let sent = imu_capture.export_idx();
                                        if sent >= total {
                                            let mut s = String::<80>::new();
                                            let _ = write!(
                                                s,
                                                "--- {} samples, export done (send 'imulog clear' to discard) ---\r\n> ",
                                                total
                                            );
                                            cli_tx.push_str(s.as_str());
                                            // 导出完成：断点回卷，下次 imulog 从头导
                                            imu_capture.export_rewind();
                                        } else {
                                            let mut s = String::<96>::new();
                                            let _ = write!(
                                                s,
                                                "--- exported {}, {} pending (send 'imulog' to continue) ---\r\n> ",
                                                sent,
                                                total - sent
                                            );
                                            cli_tx.push_str(s.as_str());
                                        }
                                    }
                                    } // 采集中拒绝导出的 else 结束
                                }
                            }
                        }
                        Some(CliCmd::ResetPid) => {
                            // #43 验收修正：同 set pid——内存复位立即生效，
                            // Flash 擦写移交低优先级 worker；只能未解锁（地面）。
                            if maintenance_allowed(ctrl.flight.state).is_err() {
                                cli_tx.push_str("\r\n[ERR] not disarmed (pid changes only on ground)\r\n> ");
                            } else {
                            // 默认值统一从参数表取（rate + angle 两环都复位），
                            // config::CFG_* 只在 params.rs 里作为默认值出现一次。
                            // #25：复位也要落盘（否则上电又回到旧参数）。
                            // #25（c-wind 二审）：基底=已保存记录，只把 15 个
                            // 增益项复位成默认——hover_thr 等其他已保存参数
                            // 不动。
                            let d = Params::defaults();
                            d.apply_to_attitude(&mut ctrl.att_ctrl);
                            let accepted = ctx.shared.flash_req.lock(|r| {
                                if r.is_none() {
                                    *r = Some(FlashReq::ResetGains);
                                    true
                                } else { false }
                            });
                            cli_tx.push_str(if accepted {
                                "\r\n[OK] PID gains reset (rate + angle, flash save pending)\r\n> "
                            } else {
                                "\r\n[OK] PID gains reset (rate + angle, flash save BUSY)\r\n> "
                            });
                            }
                        }
                        Some(CliCmd::Mode { rate }) => match rate {
                            None => cli_tx.push_str(
                                if ctrl.att_ctrl.mode() == pacer_core::attitude::AttMode::Rate {
                                    "\r\n[MODE] RATE\r\n> "
                                } else {
                                    "\r\n[MODE] ANGLE\r\n> "
                                },
                            ),
                            Some(true) => {
                                ctrl.att_ctrl.set_mode(pacer_core::attitude::AttMode::Rate);
                                cli_tx.push_str("\r\n[OK] mode=RATE\r\n> ");
                            }
                            Some(false) => {
                                ctrl.att_ctrl.set_mode(pacer_core::attitude::AttMode::Angle);
                                cli_tx.push_str("\r\n[OK] mode=ANGLE\r\n> ");
                            }
                        },
                        Some(CliCmd::Motor { ch, power }) => {
                            if let Some(ch) = ch {
                                // 单/全通道手动输出 (#36：仅 Disarmed 下允许, 走集中判断)
                                if maintenance_allowed(ctrl.flight.state).is_ok() {
                                    let pulse = power_to_pulse(power);
                                    let unit = ch_fl.get_max_duty() / 20_000;
                                    match ch {
                                        -1 => {
                                            ch_fl.set_duty(unit * pulse);
                                            ch_fr.set_duty(unit * pulse);
                                            ch_rl.set_duty(unit * pulse);
                                            ch_rr.set_duty(unit * pulse);
                                        }
                                        0 => ch_fl.set_duty(unit * pulse),
                                        1 => ch_fr.set_duty(unit * pulse),
                                        2 => ch_rl.set_duty(unit * pulse),
                                        _ => ch_rr.set_duty(unit * pulse),
                                    }
                                    let mut s = String::<64>::new();
                                    let _ = write!(s, "\r\n[OK] motor {}={:.2}\r\n> ", ch, power);
                                    cli_tx.push_str(s.as_str());
                                } else {
                                    cli_tx.push_str("\r\n[ERR] motor test only when disarmed\r\n> ");
                                }
                            } else {
                                cli_tx.push_str("\r\nusage: motor <ch|-1> <0.0~1.0> | stop | arm | disarm\r\n> ");
                            }
                        }
                        Some(CliCmd::MotorStop) => {
                            esc_idle!(ch_fl, ch_fr, ch_rl, ch_rr);
                            cli_tx.push_str("\r\n[OK] motors stopped\r\n> ");
                        }
                        Some(CliCmd::MotorArm) => {
                            /* #13：串口解锁不得绕过摇杆解锁的安全条件
                             * （IMU 正常、遥控已连接、电池非 Critical、
                             * 机体水平），拒绝时给出能看懂的原因。 */
                            let att = ctrl.filter.attitude();
                            let tilt = ctrl.flight.tilt(att.roll, att.pitch);
                            match ctrl
                                .flight
                                .try_arm(tilt, ctrl.battery_status)
                            {
                                ArmResult::Armed => {
                                    cli_tx.push_str("\r\n[OK] armed\r\n> ");
                                }
                                ArmResult::Rejected(reason) => {
                                    let why = match reason {
                                        ArmRejectReason::NotDisarmed => "not disarmed",
                                        ArmRejectReason::ImuFault => "imu fault",
                                        ArmRejectReason::RemoteLost => "remote not connected",
                                        ArmRejectReason::BatteryCritical => "battery critical",
                                        ArmRejectReason::Tilted => "airframe not level",
                                        ArmRejectReason::ResetLock => "reset lock (send 'confirm')",
                                    };
                                    let mut s = String::<64>::new();
                                    let _ = write!(s, "\r\n[ERR] arm rejected: {}\r\n> ", why);
                                    cli_tx.push_str(s.as_str());
                                }
                            }
                        }
                        Some(CliCmd::MotorDisarm) => {
                            ctrl.flight.state = FlightState::Disarmed;
                            esc_idle!(ch_fl, ch_fr, ch_rl, ch_rr);
                            cli_tx.push_str("\r\n[OK] disarmed\r\n> ");
                        }
                        Some(CliCmd::Telem { on, hz }) => {
                            if let Some(h) = hz {
                                telem_hz = h;
                            }
                            if let Some(o) = on {
                                telem_enabled = o;
                            }
                            let mut s = String::<64>::new();
                            let _ = write!(
                                s,
                                "\r\n[TELEM] {} @ {}Hz\r\n> ",
                                if telem_enabled { "ON" } else { "OFF" },
                                telem_hz
                            );
                            cli_tx.push_str(s.as_str());
                        }
                        Some(CliCmd::Dbg { on, hz }) => {
                            // #53：$PDBG 调试帧开关。hz 只改帧率不动开关；
                            // on 只动开关不改帧率。telem（MAVLink 心跳/遥测）
                            // 与 dbg 互斥由发送侧处理（dbg 开时心跳不发）。
                            if let Some(h) = hz {
                                dbg_hz = h;
                            }
                            if let Some(o) = on {
                                dbg_enabled = o;
                            }
                            let mut s = String::<64>::new();
                            let _ = write!(
                                s,
                                "\r\n[DBG] {} @ {}Hz\r\n> ",
                                if dbg_enabled { "ON" } else { "OFF" },
                                dbg_hz
                            );
                            cli_tx.push_str(s.as_str());
                        }
                        Some(CliCmd::Dump) => {
                            let a = ctrl.filter.attitude();
                            let stats = fsm.stats();
                            let mut s = String::<320>::new();
                            // #29：tx_overflow = 发送队列溢出丢弃的字节数
                            // #28：tick last/max 为 DWT 实测拍耗时（μs）
                            let _ = write!(
                                s,
                                "\r\n--- dump ---\r\n  state={} R={} P={} Y={}\r\n  imu={} bat={:.2}V\r\n  rc frames={} drops={} fresh={}\r\n  telem={}/{}Hz\r\n  tick last={}us max={}us over={}\r\n  tx overflow={}\r\n  arm_lock={} rc_pending_ovf={}\r\n> ",
                                ctrl.flight.state as u8,
                                a.roll as i32, a.pitch as i32, a.yaw as i32,
                                imu_ok as u8, ctrl.battery_v,
                                stats.frame_count, stats.drop_count, stats.fresh as u8,
                                telem_enabled as u8, telem_hz,
                                TICK_CYCLES_LAST.load(core::sync::atomic::Ordering::Relaxed) / 256,
                                TICK_CYCLES_MAX.load(core::sync::atomic::Ordering::Relaxed) / 256,
                                TICK_CYCLES_OVER.load(core::sync::atomic::Ordering::Relaxed),
                                cli_tx.overflow,
                                ctrl.flight.arm_locked as u8,
                                rc_pending_overflow
                            );
                            cli_tx.push_str(s.as_str());
                        }
                        Some(CliCmd::Reboot) => {
                            // #36：reboot 与 calib/bias/scan 同一限制——
                            // 飞行中误发会立刻复位、电机回 1000μs
                            if maintenance_allowed(ctrl.flight.state).is_err() {
                                cli_tx.push_str("\r\n[ERR] not disarmed\r\n> ");
                            } else {
                                cli_tx.push_str("\r\n[OK] rebooting...\r\n");
                                // #29：复位前把队列真正发完（复位后队列即消失）
                                cli_tx.flush_blocking();
                                // SCI reset: 写 AIRCR (同 C NVIC_SystemReset)
                                cortex_m::peripheral::SCB::sys_reset();
                            }
                        }
                        Some(CliCmd::MagTest) => {
                            // 磁力计 master 链路现场诊断（只读配置 + 触发一次
                            // SLV4 读），仅 Disarmed；输出每个 MST_CTRL 变体的
                            // USER_CTRL / 逐毫秒 MST_STATUS / EXT_SENS_DATA[0]
                            if maintenance_allowed(ctrl.flight.state).is_err() {
                                cli_tx.push_str("\r\n[ERR] not disarmed\r\n> ");
                            } else {
                                match imu.magtest(&mut *delay) {
                                    Ok(res) => {
                                        for r in res.iter() {
                                            let mut s = String::<384>::new();
                                            let _ = write!(
                                                s,
                                                "{} mstctrl=0x{:02X} uc=0x{:02X} pm=0x{:02X}/0x{:02X} ipc=0x{:02X} int=0x{:02X} st=[",
                                                if r.slv0_variant { "SLV0" } else { "SLV4" },
                                                r.mst_ctrl,
                                                r.user_ctrl,
                                                r.pwr[0],
                                                r.pwr[1],
                                                r.int_pin_before,
                                                r.int_status
                                            );
                                            for b in r.status.iter() {
                                                let _ = write!(s, "{:02X} ", b);
                                            }
                                            let _ = write!(
                                                s,
                                                "] ext0=0x{:02X} slv4ctl=0x{:02X} slv4di=0x{:02X} slv0ctl=0x{:02X} b3=",
                                                r.ext0,
                                                r.slv4_ctrl_after,
                                                r.slv4_di,
                                                r.slv0_ctrl_after
                                            );
                                            for b in r.b3_slv4.iter() {
                                                let _ = write!(s, "{:02X}", b);
                                            }
                                            cli_tx.push_str(s.as_str());
                                            cli_tx.push_str("\r\n");
                                        }
                                        cli_tx.push_str("> ");
                                    }
                                    Err(_) => cli_tx.push_str("\r\n[ERR] magtest i2c\r\n> "),
                                }
                            }
                        }
                        Some(CliCmd::Scan) => {
                            // #36：scan 只允许 Disarmed（长时间占用 IMU 所在
                            // 的 I2C 总线，跑在控制中断里）
                            if maintenance_allowed(ctrl.flight.state).is_err() {
                                cli_tx.push_str("\r\n[ERR] not disarmed\r\n> ");
                            } else {
                            // I2C 总线扫描: 0x08~0x77 逐地址探测
                            cli_tx.push_str("\r\nI2C scan 08-77:");
                            let bus = imu.i2c_mut();
                            let mut found = 0;
                            for a in 0x08u8..=0x77 {
                                if bus.probe(a).is_ok() {
                                    let mut s = String::<24>::new();
                                    let _ = write!(s, " 0x{:02x}", a);
                                    cli_tx.push_str(s.as_str());
                                    found += 1;
                                }
                            }
                            let mut s = String::<48>::new();
                            let _ = write!(s, "\r\n  {} device(s)\r\n> ", found);
                            cli_tx.push_str(s.as_str());
                            }
                        }
                        Some(CliCmd::Bias { sensor, axis, value }) => {
                            match (sensor, axis) {
                                (None, _) | (_, None) => {
                                    // 查询
                                    let g = imu.gyro_bias();
                                    let a = imu.accel_bias();
                                    let mut s = String::<192>::new();
                                    // #63：bias mag 查询单侧磁偏置；其他查询保持原格式
                                    if sensor == Some(BiasSensor::Mag) {
                                        let m = imu.mag_offset();
                                        // #63：同时报出磁偏置是否有效（v2 flags bit0）
                                        let _ = write!(
                                            s,
                                            "\r\nIMU bias mag: x={:.1} y={:.1} z={:.1} (LSB) valid={}\r\n> ",
                                            m.x, m.y, m.z,
                                            if mag_bias_valid { "yes" } else { "no" }
                                        );
                                    } else {
                                        let _ = write!(
                                            s,
                                            "\r\nIMU bias:\r\n  gyro : x={:.3} y={:.3} z={:.3}\r\n  accel: x={:.3} y={:.3} z={:.3}\r\n> ",
                                            g.x, g.y, g.z, a.x, a.y, a.z
                                        );
                                    }
                                    cli_tx.push_str(s.as_str());
                                }
                                (Some(bs), Some(ax)) => {
                                    if maintenance_allowed(ctrl.flight.state).is_err() {
                                        // #36：统一走集中判断（写 flash 期间控制环阻塞 ~1s, 仅地面允许）
                                        cli_tx.push_str("\r\n[ERR] not disarmed\r\n> ");
                                    } else {
                                    let (label, cur) = match bs {
                                        BiasSensor::Gyro => ("gyro", imu.gyro_bias()),
                                        BiasSensor::Accel => ("accel", imu.accel_bias()),
                                        BiasSensor::Mag => ("mag", imu.mag_offset()),
                                    };
                                    let mut nb = cur;
                                    match ax {
                                        cli::Axis::Roll => nb.x = value,
                                        cli::Axis::Pitch => nb.y = value,
                                        cli::Axis::Yaw => nb.z = value,
                                    }
                                    match bs {
                                        BiasSensor::Gyro => imu.set_gyro_bias(&nb),
                                        BiasSensor::Accel => imu.set_accel_bias(&nb),
                                        BiasSensor::Mag => {
                                            imu.set_mag_offset(&nb);
                                            // #63：手工设过磁偏置即视为有效
                                            mag_bias_valid = true;
                                        }
                                    }
                                    // 立即持久化 (flash 坏/写失败只影响下次上电, 不影响本次)
                                    // bias_bank 在 Shared（flash_worker 也要用），lock 访问
                                    // #63：按 mag_bias_valid 构造记录——有效才写磁偏置，
                                    // 无效时用 BiasRecord::new（避免写 gyro/accel 时
                                    // 把"磁偏置无效"改成有效，也避免抹掉有效磁偏置）
                                    let rec = build_bias_record(&imu, mag_bias_valid);
                                    let sv = ctx.shared.bias_bank.lock(|b| {
                                        b.as_mut().map(|bank| bias_flash_save(bank, *bias_off_ref, *bias_sec_ref, &rec).is_ok()).unwrap_or(false)
                                    });
                                    let mut s = String::<80>::new();
                                    let _ = write!(s, "\r\n[OK] {} bias set{}\r\n> ", label,
                                        if sv { " (saved)" } else { " (flash save FAILED)" });
                                    cli_tx.push_str(s.as_str());
                                    }
                                }
                            }
                        }
                        Some(CliCmd::Calib { sensor }) => {
                            if !imu_ok {
                                cli_tx.push_str("\r\n[ERR] no IMU\r\n> ");
                            } else if maintenance_allowed(ctrl.flight.state).is_err() {
                                // #36：统一走集中判断（阻塞标定 + flash 擦除会把 400Hz 控制环冻结数秒, 仅地面允许）
                                cli_tx.push_str("\r\n[ERR] not disarmed\r\n> ");
                            } else {
                                match sensor {
                                    CalibSensor::Gyro => {
                                        cli_tx.push_str("\r\n[...] gyro calib, keep still (~2.5s)\r\n");
                                    }
                                    CalibSensor::Accel => {
                                        cli_tx.push_str("\r\n[...] accel calib, keep still and level (~2.5s)\r\n");
                                    }
                                }
                                let r = match sensor {
                                    CalibSensor::Gyro => imu.calibrate_gyro(500, &mut *delay),
                                    CalibSensor::Accel => imu.calibrate_accel(500, &mut *delay),
                                };
                                match r {
                                    Ok(()) => {
                                        // bias_bank 在 Shared（flash_worker 也要用），lock 访问
                                        // #63：按 mag_bias_valid 构造记录——磁偏置有效才
                                        // 写入（标定 gyro/accel 不会抹掉有效磁偏置），无效
                                        // 时保持无效（不会凭空变成有效）
                                        let rec = build_bias_record(&imu, mag_bias_valid);
                                        let sv = ctx.shared.bias_bank.lock(|b| {
                                            b.as_mut().map(|bank| bias_flash_save(bank, *bias_off_ref, *bias_sec_ref, &rec).is_ok()).unwrap_or(false)
                                        });
                                        // 零偏变了，加速度创新门可能把旧姿态锁住；
                                        // 用新读数重新对准滤波器。
                                        ctrl.filter.reset();
                                        let mut sample = pacer_core::imu_types::ImuSample::default();
                                        if imu.read(&mut sample).is_ok() {
                                            ctrl.filter.init_with_accel(&sample);
                                        }
                                        let mut s = String::<80>::new();
                                        let _ = write!(s, "[OK] calibrated{}\r\n> ",
                                            if sv { " (saved)" } else { " (flash save FAILED)" });
                                        cli_tx.push_str(s.as_str());
                                    }
                                    Err(IcmError::NotStill) => {
                                        cli_tx.push_str("[ERR] calib failed (keep still)\r\n> ");
                                    }
                                    Err(IcmError::NotLevel) => {
                                        cli_tx.push_str("[ERR] calib failed (place level, Z up)\r\n> ");
                                    }
                                    Err(_) => cli_tx.push_str("[ERR] calib failed (IMU read err)\r\n> "),
                                }
                            }
                        }
                        Some(CliCmd::BiasMagReset) => {
                            // #63：bias mag reset — 清除磁偏置（置 0、标记
                            // 无效）并保存；保存记录保留当前 gyro/accel 零偏
                            if maintenance_allowed(ctrl.flight.state).is_err() {
                                cli_tx.push_str("\r\n[ERR] not disarmed\r\n> ");
                            } else {
                                imu.set_mag_offset(&pacer_core::imu_types::Vec3::ZERO);
                                // #63：reset 后磁偏置明确无效——落盘固定用
                                // BiasRecord::new（flags bit0=0），不跟随旧标志
                                mag_bias_valid = false;
                                let rec = BiasRecord::new(
                                    imu.gyro_bias(),
                                    imu.accel_bias(),
                                );
                                let sv = ctx.shared.bias_bank.lock(|b| {
                                    b.as_mut().map(|bank| bias_flash_save(bank, *bias_off_ref, *bias_sec_ref, &rec).is_ok()).unwrap_or(false)
                                });
                                let mut s = String::<80>::new();
                                let _ = write!(s, "\r\n[OK] mag bias cleared{}\r\n> ",
                                    if sv { " (saved)" } else { " (flash save FAILED)" });
                                cli_tx.push_str(s.as_str());
                            }
                        }
                        Some(CliCmd::CalibMag { action }) => {
                            // #63：calib mag — 非阻塞采集（不在 CLI 处理里循环
                            // 采样，400Hz 主循环每拍累计），开始/结束都经
                            // maintenance_allowed() 门控
                            match action {
                                cli::MagCalibAction::Start => {
                                    if maintenance_allowed(ctrl.flight.state).is_err() {
                                        cli_tx.push_str("\r\n[ERR] not disarmed\r\n> ");
                                    } else if !imu_ok {
                                        cli_tx.push_str("\r\n[ERR] no IMU\r\n> ");
                                    } else if !imu.mag_present() {
                                        cli_tx.push_str("\r\n[ERR] no magnetometer\r\n> ");
                                    } else if mag_calib.is_some() {
                                        cli_tx.push_str("\r\n[ERR] mag calib already running (stop or cancel first)\r\n> ");
                                    } else {
                                        *mag_calib = Some(MagHardIronCalib::new());
                                        cli_tx.push_str("\r\n[OK] mag calib started, rotate slowly around all three axes\r\n> ");
                                    }
                                }
                                cli::MagCalibAction::Stop => {
                                    // #63 复验阻塞项：先判门控再 take()——解锁前
                                    // 拒绝时必须保留采集状态与已累计样本，不能把
                                    // mag_calib 取走丢弃
                                    if maintenance_allowed(ctrl.flight.state).is_err() {
                                        cli_tx.push_str("\r\n[ERR] not disarmed\r\n> ");
                                    } else {
                                        match mag_calib.take() {
                                            None => {
                                                cli_tx.push_str("\r\n[ERR] mag calib not running\r\n> ");
                                            }
                                            Some(c) => match c.finish() {
                                                Err(e) => {
                                                    let reason = match e {
                                                        pacer_core::mag_calib::MagCalibFail::TooShort => {
                                                            "too short (<10s)"
                                                        }
                                                        pacer_core::mag_calib::MagCalibFail::TooFewSamples => {
                                                            "too few samples (<1000)"
                                                        }
                                                        pacer_core::mag_calib::MagCalibFail::SpanTooSmall => {
                                                            "axis span <200 LSB (rotate all three axes)"
                                                        }
                                                    };
                                                    let mut s = String::<96>::new();
                                                    let _ = write!(
                                                        s,
                                                        "\r\n[ERR] mag calib failed: {}\r\n> ",
                                                        reason
                                                    );
                                                    cli_tx.push_str(s.as_str());
                                                    // 失败保留原偏置（未 set_mag_offset），
                                                    // 磁偏置有效标志也保持不变
                                                }
                                                Ok(off) => {
                                                    imu.set_mag_offset(&off);
                                                    // #63：磁校准成功 → 磁偏置有效，保存 v2
                                                    // 记录（带当前 gyro/accel 零偏）
                                                    mag_bias_valid = true;
                                                    let rec = build_bias_record(&imu, mag_bias_valid);
                                                    let sv = ctx.shared.bias_bank.lock(|b| {
                                                        b.as_mut().map(|bank| bias_flash_save(bank, *bias_off_ref, *bias_sec_ref, &rec).is_ok()).unwrap_or(false)
                                                    });
                                                    let mut s = String::<96>::new();
                                                    let _ = write!(
                                                        s,
                                                        "\r\n[OK] mag calib offset x={:.1} y={:.1} z={:.1}{}\r\n> ",
                                                        off.x, off.y, off.z,
                                                        if sv { " (saved)" } else { " (flash save FAILED)" }
                                                    );
                                                    cli_tx.push_str(s.as_str());
                                                }
                                            },
                                        }
                                    }
                                }
                                cli::MagCalibAction::Cancel => {
                                    // 放弃本次采集，不改已有偏置
                                    if mag_calib.take().is_some() {
                                        cli_tx.push_str("\r\n[OK] mag calib cancelled\r\n> ");
                                    } else {
                                        cli_tx.push_str("\r\n[ERR] mag calib not running\r\n> ");
                                    }
                                }
                            }
                        }
                        Some(CliCmd::Config { action }) => match action {
                            cli::ConfigAction::Show => {
                                let mut s = String::<256>::new();
                                let _ = write!(
                                    s,
                                    "\r\nConfig:\r\n  hover_thr={:.2}\r\n  max_tilt={:.1}\r\n  takeoff_thr={:.2}\r\n  land_rate={:.2}\r\n  mode={} imu={} bat={:.2}V\r\n> ",
                                    ctrl.mixer.hover_throttle(),
                                    config::CFG_QUAD_MAX_TILT_EMERGENCY,
                                    config::CFG_TAKEOFF_THROTTLE,
                                    config::CFG_LANDING_DESCENT_RATE,
                                    if ctrl.att_ctrl.mode() == pacer_core::attitude::AttMode::Rate { "RATE" } else { "ANGLE" },
                                    imu_ok as u8,
                                    ctrl.battery_v
                                );
                                cli_tx.push_str(s.as_str());
                            }
                            cli::ConfigAction::List => {
                                cli_tx.push_str("\r\nwritable: hover_thr max_tilt takeoff_thr land_rate\r\n> ");
                            }
                            cli::ConfigAction::Set(key, value) => {
                                let k = key.as_str();
                                if k == "hover_thr" {
                                    // #43 三审（c-wind）：①只在未解锁时允许——
                                    // 飞行中改悬停油门还安排 Flash 写入，同
                                    // set pid/reset 的地面维护约束；②接受范围
                                    // 与参数表 thr.hover 一致（0.20~0.80）——
                                    // 原 0.0~1.0 会接受参数表拒绝的值：内存
                                    // 已改、落盘被拒、下次上电回退；③落盘
                                    // 异步移交 worker，此处只回 pending，
                                    // 最终结果以 flash_done 播报为准。
                                    if maintenance_allowed(ctrl.flight.state).is_err() {
                                        cli_tx.push_str("\r\n[ERR] not disarmed\r\n> ");
                                    } else if !(pacer_core::config::CFG_HOVER_THROTTLE_MIN
                                        ..=pacer_core::config::CFG_HOVER_THROTTLE_MAX)
                                        .contains(&value)
                                    {
                                        cli_tx.push_str(
                                            "\r\n[ERR] hover_thr range 0.20~0.80\r\n> ",
                                        );
                                    } else {
                                        // #43 三审：请求被拒（worker 忙）时**不应用
                                        // 内存**——否则 RAM 与 Flash 分叉，下次
                                        // 上电回退，地面难以察觉。
                                        let accepted = ctx.shared.flash_req.lock(|r| {
                                            if r.is_none() {
                                                *r = Some(FlashReq::SetHoverThr(value));
                                                true
                                            } else { false }
                                        });
                                        if accepted {
                                            ctrl.mixer.set_hover_throttle(value);
                                            // #25：同步写参数表并落盘——只改混控器的
                                            // 话下次上电 hover_thr 回默认值，改了等于
                                            // 白改。#43 验收（c-wind 二审）：内存应用
                                            // 在此、Flash 擦写移交 worker。
                                            cli_tx.push_str(
                                                "\r\n[OK] hover_thr set (flash save pending)\r\n> ",
                                            );
                                        } else {
                                            cli_tx.push_str(
                                                "\r\n[ERR] hover_thr NOT set, flash save busy (retry)\r\n> ",
                                            );
                                        }
                                    }
                                } else if k == "max_tilt" {
                                    if (5.0..=90.0).contains(&value) {
                                        ctrl.tilt_max = value;
                                        cli_tx.push_str("\r\n[OK] max_tilt set\r\n> ");
                                    } else {
                                        cli_tx.push_str("\r\n[ERR] max_tilt range 5~90 deg\r\n> ");
                                    }
                                } else if k == "takeoff_thr" || k == "land_rate" {
                                    cli_tx.push_str("\r\n[ERR] read-only for now (const cfg)\r\n> ");
                                } else {
                                    cli_tx.push_str("\r\n[ERR] unknown key (try 'config list')\r\n> ");
                                }
                            }
                        }
                        Some(CliCmd::Alt { action }) => {
                            let mut s = String::<96>::new();
                            match action {
                                cli::AltAction::Query => {
                                    let _ = write!(
                                        s,
                                        "\r\nalt: {} target={:.2} z={:.2} vz={:.2} tof={} out={:.2}\r\n> ",
                                        if ctrl.alt_hold.enabled { "ENGAGED" } else { "OFF" },
                                        ctrl.alt_hold.target,
                                        ctrl.alt_est.z,
                                        ctrl.alt_est.vz,
                                        ctrl.alt_est.valid as u8,
                                        ctrl.alt_hold.output
                                    );
                                }
                                cli::AltAction::Engage => {
                                    if !ctrl.alt_est.valid {
                                        let _ = write!(s, "\r\n[ERR] no fresh ToF, cannot engage\r\n> ");
                                    } else {
                                        ctrl.engage_alt_hold();
                                        let _ = write!(s, "\r\n[OK] alt hold @ {:.2}m\r\n> ", ctrl.alt_hold.target);
                                    }
                                }
                                cli::AltAction::Disengage => {
                                    ctrl.disengage_alt_hold();
                                    let _ = write!(s, "\r\n[OK] alt hold off\r\n> ");
                                }
                                cli::AltAction::Nudge(d) => {
                                    ctrl.nudge_altitude(d);
                                    let _ = write!(s, "\r\n[OK] target {:.2}m\r\n> ", ctrl.alt_hold.target);
                                }
                            }
                            cli_tx.push_str(s.as_str());
                        }
                        Some(CliCmd::Unknown(name)) => {
                            let mut s = String::<48>::new();
                            let _ = write!(s, "\r\n? unknown: {}\r\n> ", name.as_str());
                            cli_tx.push_str(s.as_str());
                        }
                        Some(CliCmd::Mem) => {
                            cli_tx.push_str("\r\nmem: n/a (no-malloc)\r\n> ");
                        }
                        None => cli_tx.push_str("?\r\n> "),
                    }
        } else if (b == b'\r' || b == b'\n') && cli_line.is_empty() {
            cli_tx.push_str("> ");
        }
    }

    /* --- USART3: 双解析器 (遥控帧 0xAA55 / 命令帧 0xAA5A) --- */
    while let Ok(b) = remote_rx.read() {
        if fsm.push_byte(b) {
            // 遥控帧完成 — 命令已在 fsm.cmd
            // issue #8：合法帧（帧头+XOR 通过才算完成帧头节奏；坏帧
            // push_byte 也返回 completed，用 stats 差值识别——更直接的
            // 办法是看本帧是否被 parse 接受：接受时 new_data 置位）
            if fsm.poll().is_some() {
                // 帧被 parse 接受（帧头 + XOR 校验通过）→ 记录合法帧时间。
                // 时间源：tick 计数 400Hz → 每拍 2.5ms，用 pacer-core
                // config::ticks_to_ms（先乘后除；旧写法 wrapping_mul(2500/1000)
                // 会把每拍截成 2ms，500ms 窗口实际拉长到 625ms）。
                // 只刷新新鲜度时间戳；#23 起新鲜度在控制闭环处决定
                // remote_valid（失联不降落，见 #7/#15）。
                let t_ms = config::ticks_to_ms(tick);
                fsm.freshness().note_legal_frame(t_ms);
            }
        }
        if let Some(ev) = cmd_parser.push_byte(b) {
            // #26/#43：合法命令帧必须执行命令文本；校验失败等拒绝
            // 情况显式打印原因（原实现返回空静默吞掉，地面不知道
            // 为什么命令没执行）。命令文本（+行结束符）进入无线命令
            // 队列，下一拍的 CLI 处理段走与地面串口完全相同的解析+
            // 分发路径（同一套 Disarmed 限制、参数上限、回显）。
            match ev {
                pacer_core::cmd_frame::CmdFrameEvent::Cmd(cmd_text) => {
                    for cb in cmd_text.bytes() {
                        if rc_pending.push_back(cb).is_err() {
                            rc_pending_overflow = rc_pending_overflow.wrapping_add(1);
                        }
                    }
                    if rc_pending.push_back(b'\r').is_err() {
                        rc_pending_overflow = rc_pending_overflow.wrapping_add(1);
                    }
                }
                pacer_core::cmd_frame::CmdFrameEvent::CrcFail => {
                    let mut s = heapless::String::<40>::new();
                    let _ = write!(s, "\r\n[RC] cmd frame rejected: CRC fail\r\n> ");
                    cli_tx.push_str(s.as_str());
                }
                pacer_core::cmd_frame::CmdFrameEvent::BadLen => {
                    let mut s = heapless::String::<40>::new();
                    let _ = write!(s, "\r\n[RC] cmd frame rejected: bad len\r\n> ");
                    cli_tx.push_str(s.as_str());
                }
                pacer_core::cmd_frame::CmdFrameEvent::NotUtf8 => {
                    let mut s = heapless::String::<40>::new();
                    let _ = write!(s, "\r\n[RC] cmd frame rejected: not utf8\r\n> ");
                    cli_tx.push_str(s.as_str());
                }
            }
        }
    }

    /* --- IMU 读取 (400Hz) ---
     * #37：样本带采集时刻（DWT 周期计数 → μs，256MHz）。同时跟踪
     * "读成功但数据长时间不变"（I2C 挂死常见症状）：连续 STALE_LIMIT
     * 拍原始数据一字节未变 → 标记 imu 数据不健康（imu_ok=false，
     * 与 I2C 读失败同一处置）。 */
    let mut sample: Option<pacer_core::imu_types::ImuSample> = None;
    // #80（c-wind 复验阻塞项）：与 sample.timestamp_us 同一时刻的 DWT
    // 原始 32 位周期计数——imulog 相对时标必须用这个原始值先
    // wrapping_sub 再 /256（先除 256 会在微秒域得到 2^24 回绕周期，
    // 跨 DWT 回绕点的样本时标错误）
    let mut sample_cycles: Option<u32> = None;
    if imu_ok {
        let mut s = pacer_core::imu_types::ImuSample::default();
        match imu.read(&mut s) {
            Ok(()) => {
                // 时间戳：DWT 周期计数换算微秒（256MHz → /256）；
                // 同一原始计数值留给 imulog 采集换算相对微秒
                let cyc = cortex_m::peripheral::DWT::cycle_count() as u32;
                s.timestamp_us = (cyc as u64) / 256;
                sample_cycles = Some(cyc);
                // 健康检查：原始 accel/gyro 六字节指纹与上拍完全一致
                let fp = [
                    s.accel.x.to_bits(), s.accel.y.to_bits(), s.accel.z.to_bits(),
                    s.gyro.x.to_bits(), s.gyro.y.to_bits(), s.gyro.z.to_bits(),
                ];
                if fp == imu_last_fp {
                    imu_stale_count += 1;
                } else {
                    imu_stale_count = 0;
                }
                imu_last_fp = fp;
                if imu_stale_count >= IMU_STALE_LIMIT {
                    // 读"成功"但数据死住 → 不可信，按 IMU 失效处理
                    // （ctrl.flight.imu_ok 同步置 false：解锁门控与安全链
                    // 用的是控制环里那份，这里只改固件侧 bool 不够）
                    imu_ok = false;
                    ctrl.set_imu_ok(false);
                    cli_tx.push_str("PACER IMU STALE\r\n");
                }
                sample = Some(s);
                // #63：磁硬铁校准采集——在控制拍已有的 imu.read() 结果上
                // 累计**映射后、未减偏置**的三轴 min/max（read() 输出已减
                // 偏置，映射后未减偏置值 = 输出 + mag_offset）与有效样本数
                // （ST1 DRDY=1 且 ST2 HOFL=0）。非阻塞，CLI 仍可正常响应。
                if let Some(c) = mag_calib.as_mut() {
                    let (st1, st2) = imu.mag_st1_st2();
                    let valid = st1 & 0x01 != 0 && st2 & 0x08 == 0;
                    let off = imu.mag_offset();
                    c.push(
                        pacer_core::imu_types::Vec3::new(
                            s.mag.x + off.x,
                            s.mag.y + off.y,
                            s.mag.z + off.z,
                        ),
                        valid,
                        1.0 / config::CFG_CONTROL_HZ as f32,
                    );
                }
                // #调试：融合姿态角自动上报（节流）。原始 accel/gyro/mag 不上串口，
                // 避免 400Hz 原始帧把 115200 刷爆；角度取滤波输出而非原始样本。
                // #53：$PDBG 调试帧开启时不再输出 ATT 行（R/P/Y 已含在
                // 调试帧里，避免同屏两份重复刷屏）；dbg off 时恢复。
                if !dbg_enabled {
                    imu_auto_log += 1;
                    if imu_auto_log >= IMU_AUTO_LOG_EVERY {
                        imu_auto_log = 0;
                        let att = ctrl.filter.attitude();
                        let mut il: String<96> = String::new();
                        let _ = write!(
                            il,
                            "ATT R={:.1} P={:.1} Y={:.1}\r\n",
                            att.roll, att.pitch, att.yaw
                        );
                        cli_tx.push_str(il.as_str());
                    }
                }
            }
            Err(_) => {
                imu_err_count += 1;
                if imu_err_count % config::CFG_IMU_SAMPLE_HZ as u32 == 1 {
                    cli_tx.push_str("PACER IMU READ ERR\r\n");
                }
            }
        }
    }

    /* --- #80：未解锁短时原始 IMU 采集 ---
     * 在本拍已有的 imu.read() 成功结果上喂入（非阻塞、只写内存，
     * μs 级）。每拍检查飞行状态：离开 Disarmed 立即停止采集（只停
     * 采集，不碰任何控制路径）。时限按拍数 × dt 计算。原始数据
     * 不实时上串口（既有纪律），采集结束后 CLI imulog 分批导出。
     * 注意：放在 ctrl.step() 之前——sample 会被 TickInput 移走。 */
    {
        let disarmed = ctrl.flight.state == FlightState::Disarmed;
        let stopped = imu_capture.tick(disarmed);
        if stopped {
            let mut s = String::<96>::new();
            let reason = match imu_capture.stop_reason() {
                Some(pacer_core::flight_log::RawImuStop::Full) => "full",
                Some(pacer_core::flight_log::RawImuStop::Timeout) => "timeout",
                Some(pacer_core::flight_log::RawImuStop::Armed) => "armed (capture aborted)",
                Some(pacer_core::flight_log::RawImuStop::Stopped) => "stopped",
                None => "stopped",
            };
            let _ = write!(
                s,
                "\r\n[IMULOG] capture end ({}): {} samples\r\n> ",
                reason,
                imu_capture.len()
            );
            cli_tx.push_str(s.as_str());
        }
        // 本拍 IMU 读成功才喂（读失败/IMU 失效不产生样本）
        // c-wind 验收阻塞 3：tick() 在 push_sample 之前执行，缓冲写满
        // 发生在 push_sample 内（active 置 false），下一拍 tick() 直接
        // 返回 false——写满提示只能从 push_sample 的停止沿报出。
        else if imu_capture.active() {
            if let (Some(s), Some(sample_cyc)) = (sample, sample_cycles) {
                // 磁有效位与 mag_calib 同口径：ST1 DRDY=1 且 ST2 HOFL=0
                let (st1, st2) = imu.mag_st1_st2();
                let mag_valid = st1 & 0x01 != 0 && st2 & 0x08 == 0;
                // 相对微秒（c-wind 复验阻塞项）：对（起始, 样本）两个
                // DWT 原始 32 位周期计数先 wrapping_sub 再 /256
                //（pacer-core 小函数，单测覆盖不回绕/恰好回绕/跨回绕）；
                // start_us 基准=0，t_rel=传入值
                let t_rel_us = pacer_core::flight_log::rel_us_from_cycles(
                    *imu_cap_start_cycles_ref,
                    sample_cyc,
                );
                if imu_capture.push_sample(
                    s.accel,
                    s.gyro,
                    s.mag,
                    mag_valid,
                    t_rel_us,
                ) {
                    // 写满停止沿：与 tick() 停止沿同格式提示
                    let mut s = String::<96>::new();
                    let _ = write!(
                        s,
                        "\r\n[IMULOG] capture end (full): {} samples\r\n> ",
                        imu_capture.len()
                    );
                    cli_tx.push_str(s.as_str());
                }
            }
        }
    }

    /* --- 电池 (10Hz 节流) --- */
    let mut bat_raw: Option<u16> = None;
    if tick % (config::CFG_CONTROL_HZ / config::CFG_BATTERY_SAMPLE_HZ) == 0 {
        if let Ok(raw) = BatAdc::sample_bounded() {
            bat_raw = Some(raw as u16);
        }
    }

    /* --- 遥测流发送 (USART1, MAVLink v2 common dialect) ---
     * 心跳恒 1Hz；ATTITUDE + SYS_STATUS 随 telem_hz（telem on 时）。
     * #53：$PDBG 调试帧开启时默认不发二进制 MAVLink（文本终端中途
     * 接入会看到 0xFD 开头的乱码/错行）；`telem on` 仍可显式打开——
     * 用户显式要遥测就尊重，dbg off 后恢复默认心跳。 */
    // --- HEARTBEAT @1Hz ---
    let hb_last_tick_local = *hb_last_tick;
    let hb_elapsed = tick.wrapping_sub(hb_last_tick_local);
    if !dbg_enabled && hb_elapsed >= config::CFG_CONTROL_HZ as u32 {
        *hb_last_tick = tick;
            let armed = ctrl.flight.state == FlightState::Armed
                || ctrl.flight.state == FlightState::Flying
                || ctrl.flight.state == FlightState::LostLinkWait
                || ctrl.flight.state == FlightState::Rth;
            let flying = ctrl.flight.state == FlightState::Flying
                || ctrl.flight.state == FlightState::LostLinkWait
                || ctrl.flight.state == FlightState::Rth;
            let emergency = ctrl.flight.state == FlightState::Emergency;
            let st = if emergency {
                pacer_core::mavlink::MavAutopilotState::Emergency
            } else if armed {
                pacer_core::mavlink::MavAutopilotState::Active
            } else {
                pacer_core::mavlink::MavAutopilotState::Standby
            };
            let hf = HeartbeatFields::from_state(armed, flying, emergency, st);
            // MAV_STATE 紧急态抬升至 CRITICAL 之上一档飞行中含义:
            // Standby=3 Active=4 Critical=5 Emergency=6, 直接映射
            let hb = HEARTBEAT_DATA {
                custom_mode: hf.custom_mode,
                mavtype: MavType::MAV_TYPE_QUADROTOR,
                autopilot: MavAutopilot::MAV_AUTOPILOT_GENERIC,
                base_mode: MavModeFlag::from_bits_truncate(hf.base_mode),
                system_status: match hf.system_status {
                    pacer_core::mavlink::MAV_STATE_STANDBY => MavState::MAV_STATE_STANDBY,
                    pacer_core::mavlink::MAV_STATE_ACTIVE => MavState::MAV_STATE_ACTIVE,
                    pacer_core::mavlink::MAV_STATE_CRITICAL => MavState::MAV_STATE_CRITICAL,
                    _ => MavState::MAV_STATE_EMERGENCY,
                },
                mavlink_version: 3,
            };
            mav_serialize_send(mav_raw, mav_hdr, &hb, cli_tx);
        }

        // --- ATTITUDE + SYS_STATUS @telem_hz ---
        // #53：`telem on` 是显式动作，dbg 开启也不挡它（只挡默认心跳）
        if telem_enabled {
            let interval_ticks = (config::CFG_CONTROL_HZ as u32) / (telem_hz as u32).max(1);
            let elapsed = tick.wrapping_sub(telem_last_tick);
            if elapsed >= interval_ticks.max(1) {
                telem_last_tick = tick;
                let att = ctrl.filter.attitude();
                let data = pacer_core::telemetry::TelemetryData {
                    roll_deg: att.roll,
                    pitch_deg: att.pitch,
                    yaw_deg: att.yaw,
                    throttle: ctrl.att_ctrl.output.throttle,
                    voltage: ctrl.battery_v,
                    armed: ctrl.flight.state == FlightState::Armed
                        || ctrl.flight.state == FlightState::Flying
                        || ctrl.flight.state == FlightState::LostLinkWait
                        || ctrl.flight.state == FlightState::Rth,
                    flying: ctrl.flight.state == FlightState::Flying
                        || ctrl.flight.state == FlightState::LostLinkWait
                        || ctrl.flight.state == FlightState::Rth,
                    emergency: ctrl.flight.state == FlightState::Emergency,
                    imu_ok,
                };
                // ATTITUDE (角度单位 rad, 由 pacer_core::mavlink 换算)
                let af = AttitudeFields::from_telemetry(&data);
                let att_msg = ATTITUDE_DATA {
                    time_boot_ms: tick.wrapping_mul(1000 / config::CFG_CONTROL_HZ),
                    roll: af.roll_rad,
                    pitch: af.pitch_rad,
                    yaw: af.yaw_rad,
                    rollspeed: af.rollspeed,
                    pitchspeed: af.pitchspeed,
                    yawspeed: af.yawspeed,
                };
                mav_serialize_send(mav_raw, mav_hdr, &att_msg, cli_tx);

                // SYS_STATUS (电压 mV + 传感器健康位)
                let sf = SysStatusFields::from_telemetry(&data);
                let st_msg = SYS_STATUS_DATA {
                    onboard_control_sensors_present: MavSysStatusSensor::from_bits_truncate(
                        sf.onboard_control_sensors_present,
                    ),
                    onboard_control_sensors_enabled: MavSysStatusSensor::from_bits_truncate(
                        sf.onboard_control_sensors_enabled,
                    ),
                    onboard_control_sensors_health: MavSysStatusSensor::from_bits_truncate(
                        sf.onboard_control_sensors_health,
                    ),
                    load: 0,
                    voltage_battery: sf.voltage_battery,
                    current_battery: sf.current_battery,
                    battery_remaining: sf.battery_remaining,
                    drop_rate_comm: 0,
                    errors_comm: 0,
                    errors_count1: 0,
                    errors_count2: 0,
                    errors_count3: 0,
                    errors_count4: 0,
                };
                mav_serialize_send(mav_raw, mav_hdr, &st_msg, cli_tx);
            }
        }

    /* --- 状态上报 (~1Hz) --- */
    status_count += 1;
    if status_count >= STATUS_EVERY {
        status_count = 0;
        let att = ctrl.filter.attitude();
        let st = voltage_to_status(ctrl.battery_v);
        let st_str = match st {
            BatteryStatus::Ok => "OK",
            BatteryStatus::Warning => "WARN",
            BatteryStatus::Critical => "CRIT",
        };
        let stats = fsm.stats();
        // #85 复验阻塞 1：状态行 tof 字段仅 feature `tof_vl53l1x` 下
        // 存在；不开 feature 时格式与 master 逐字一致（无 tof 字段）。
        #[cfg(feature = "tof_vl53l1x")]
        let mut s = String::<192>::new();
        #[cfg(not(feature = "tof_vl53l1x"))]
        let mut s = String::<160>::new();
        #[cfg(feature = "tof_vl53l1x")]
        let _ = write!(
            s,
            "[STATUS] t={} R={} P={} Y={} imu={} mag={} bat={:.2}V {} rc={} drops={} fresh={} tof={}({:.2}m {})\r\n",
            tick / STATUS_EVERY,
            att.roll as i32,
            att.pitch as i32,
            att.yaw as i32,
            imu_ok as u8,
            ctrl.filter.mag_status() as u8,
            ctrl.battery_v,
            st_str,
            stats.frame_count,
            stats.drop_count,
            stats.fresh as u8,
            tof.installed() as u8,
            tof.last_taken().map(|mm| mm as f32 / 1000.0).unwrap_or(0.0),
            *tof_last_status_code,
        );
        #[cfg(not(feature = "tof_vl53l1x"))]
        let _ = write!(
            s,
            "[STATUS] t={} R={} P={} Y={} imu={} mag={} bat={:.2}V {} rc={} drops={} fresh={}\r\n",
            tick / STATUS_EVERY,
            att.roll as i32,
            att.pitch as i32,
            att.yaw as i32,
            imu_ok as u8,
            ctrl.filter.mag_status() as u8,
            ctrl.battery_v,
            st_str,
            stats.frame_count,
            stats.drop_count,
            stats.fresh as u8
        );
        cli_tx.push_str(s.as_str());
    }

    /* --- LED (#11): 三档节奏 — IMU 失效 5Hz 快闪 > 电池 WARN/CRIT
     * 2.5Hz 双闪 > 正常 0.5Hz 慢闪。节奏实现在 pacer-core
     * status_led_on（core 有单测）。 */
    let phase = (tick / LED_TICK) % 20;
    if status_led_on(imu_ok, voltage_to_status(ctrl.battery_v), phase) {
        led.set_high();
    } else {
        led.set_low();
    }

    /* --- 控制闭环：一拍完整逻辑在 pacer-core::control::step --- */
    {
        // issue #8/#23：推进共享新鲜度判定时刻（400Hz tick → 毫秒，
        // 用 pacer-core config::ticks_to_ms，与仿真同换算语义）。
        // #23 起 fresh 直接决定 remote_valid（与仿真同一套判定）：
        // 遥控帧停发超过新鲜窗口 → remote_valid=false → 状态机进入
        // 失联等待（#7 后失联不降落，等待后返航见 #15）。
        // 注意：新鲜窗口（观测帧是否已停）不是失联后"等待多久"的
        // 产品时长，该时长 Tian 尚未定。
        let t_ms = config::ticks_to_ms(tick);
        let remote_fresh = fsm.freshness().on_tick(t_ms);
        let rc = fsm.cmd();
        // #24：位置样本刷新（产品评审 2026-12-19）。GPS 边界只在
        // 本批收到**新的有效帧**（GpsStatus::Fresh 且 take() 为 Some）
        // 时砰位置边界——不每拍喂旧 fix：否则 GPS 断流后旧位置会
        // 每拍被刷新 last_pos，max_age_s 永远不过期，差分速度恒 0。
        // - Fresh + take()=Some → push_fix 刷新 last_pos/last_local；
        // - NoNewData → 不覆写，让 pos.take(now_us) 按真实帧龄判
        //   max_age_s；
        // - Unhealthy 或 take()=None → 位置边界置 Unhealthy 并清
        //   last_pos（不再放行过期定位）。
        // 时间基准用单调递增的控制拍计数（tick*2500μs @400Hz）——
        // DWT::cycle_count 是 32 位，约 16s 回绕，回绕窗口内
        // saturating_sub 变 0 会让超时判定与差分速度同时失效。
        let now_us = (tick as u64) * 2500;
        // #77：ToF 采集（feature `tof_vl53l1x` 下编译）——驱动就绪时
        // 每拍非阻塞轮询 data_ready()，就绪才 read_frame()（burst 17B
        // + 首帧校准 + DSS 更新 + 清中断，~1ms 量级，40Hz 帧率下每
        // 10 拍一次）。帧值 + 采集时刻喂 TofBoundary；RANGESTATUS/
        // 信号率透传诊断字段（CLI tofdiag / 状态行）。驱动缺席（None）
        // 时跳过，TofBoundary 保持 installed=false，行为与现网一致。
        // 首拍：驱动就绪时把边界置 installed（运行中不重复置位——
        // set_installed 会清空 pending/参照）。
        #[cfg(feature = "tof_vl53l1x")]
        {
            if tof_drv.is_some() && !tof.installed() {
                tof.set_installed(true);
            }
            if let Some(drv) = tof_drv {
                match drv.data_ready() {
                    Ok(true) => {
                        // 采集时刻：直接用控制拍单调时基 now_us（#85 复验
                        // 阻塞 3：DWT::cycle_count 是 32 位，/256 后的微秒
                        // 值每 2^24 μs（≈16.78s）回绕一次，与单调递增的
                        // now_us 相减会在回绕点后算出巨大帧龄 → 全部判
                        // NoNewData，起飞十几秒后 ToF 定高失效。测距在
                        // 上一控制拍已完成、本拍读出，帧龄 ≤ 一拍（2.5ms
                        // << max_age 0.3s），用读帧时的控制拍时刻作采集
                        // 时刻是同一单调时基的安全近似，且回绕免疫。
                        match drv.read_frame() {
                            Ok(frame) => {
                                *tof_last_status_raw = frame.status_raw;
                                *tof_last_status_code = frame.status.short_code();
                                *tof_last_signal_mcps = frame.signal_mcps;
                                *tof_last_ambient_mcps = frame.ambient_mcps;
                                // 只把有效读数喂边界（无效帧 status 透传诊断，
                                // 不喂 mm——量程外的值由边界挡，芯片级失效
                                // 状态在这里挡，两层过滤语义不重叠）
                                if frame.status.is_valid() {
                                    tof.push(Some(frame.range_mm), now_us, now_us);
                                } else {
                                    tof.push(None, now_us, now_us);
                                }
                            }
                            Err(_) => {
                                // I2C 读帧失败：本拍无新数据（不计不健康——
                                // 边界只对"帧值异常"计数，总线错误按断流
                                // 处理，错误次数 tofdiag 可见）
                                *tof_last_status_code = "i2c";
                                *tof_i2c_err = tof_i2c_err.wrapping_add(1);
                            }
                        }
                    }
                    Ok(false) => {
                        // 本拍无新帧（40Hz 帧率下 9/10 的拍走这里）
                    }
                    Err(_) => {
                        // data_ready I2C 错误：总线异常，本拍无新数据
                        *tof_last_status_code = "i2c";
                        *tof_i2c_err = tof_i2c_err.wrapping_add(1);
                    }
                }
            }
        }
        // #86 B：光流采集（feature `flow_pmw3901` 下编译）——驱动就绪
        // 时每拍非阻塞轮询 poll()（一次最多一个状态步骤，延迟未到期
        // 立即返回），完整帧（motion bit 置位）→ A 部分换算层：
        // 计数 × 换算系数 × 高度 / 帧间隔 → 机体系速度（陀螺扣旋转
        // 假流）→ 世界系速度；高度无效（alt_est.valid=false）不输出
        // 速度；质量低于 CFG_FLOW_MIN_QUALITY / 丢帧超 CFG_FLOW_LOST_S
        // 按 Unhealthy 降级（不输出、不积分）。积分位移 → 位置输出
        // （原点=首次有效帧锚定 (0,0)；失效曾有效过才清——恢复后重建
        // 参考系，与仿真同一口径）→ 光流/GPS 互斥仲裁（#86 第 6 条）。
        // 驱动缺席（None）时跳过，水平位置反馈与现网逐位一致。
        // 失联自主阶段（LostLinkWait/Rth）光流不参与供数（与仿真同一
        // 口径——返航目标是 #79 家点系坐标，光流参考系与家点无关）。
        #[cfg(feature = "flow_pmw3901")]
        let flow_pos_feed: Option<PosVel>;
        #[cfg(feature = "flow_pmw3901")]
        {
            if let Some(drv) = flow_drv {
                if drv.ready() {
                    match drv.poll(now_us) {
                        PmwPoll::Frame(mf) => {
                            *flow_last_dx = mf.dx;
                            *flow_last_dy = mf.dy;
                            *flow_last_quality = mf.quality;
                            *flow_frames = flow_frames.wrapping_add(1);
                            // 帧间隔：本帧与上一帧完成时刻的间隔（首帧
                            // 无基准 → dt=0 → 换算层拒收 BadFrameDt）
                            let dt_frame_s = match *flow_last_frame_us {
                                Some(t) => now_us.saturating_sub(t) as f32 / 1_000_000.0,
                                None => 0.0,
                            };
                            *flow_last_frame_us = Some(now_us);
                            // 高度门：alt_est 无效 → 换算层拒收（不输出
                            // 速度、不积分——#86 第 6 条）
                            let alt_valid = ctrl.alt_est.valid;
                            let height = ctrl.alt_est.z;
                            // 陀螺：本拍 IMU 样本（帧内平均角速度近似；
                            // 无样本拍不换算——旋转假流未补偿不得输出）
                            let yaw_deg = ctrl.filter.attitude().yaw;
                            let quality_ok =
                                mf.quality >= config::CFG_FLOW_MIN_QUALITY;
                            if let Some(g) = sample.map(|s| s.gyro) {
                                let frame = FlowFrame {
                                    dx_counts: mf.dx,
                                    dy_counts: mf.dy,
                                    quality: Some(mf.quality),
                                    t_us: mf.t_us,
                                };
                                match flow_velocity(
                                    &frame,
                                    dt_frame_s,
                                    height,
                                    alt_valid,
                                    g,
                                    yaw_deg,
                                    flow_cfg,
                                ) {
                                    Ok(v) if quality_ok => {
                                        *flow_last_vx = v.vx;
                                        *flow_last_vy = v.vy;
                                        // 积分器无基准（首次建立参考系/
                                        // 失效恢复后重建）时锚定 (0,0)
                                        // ——光流是相对测量；#86 第 7 条：
                                        // 切入定点时上层用 apply_pos_hold_
                                        // switch 以当前位置锁定目标，绝不
                                        // 拉回解锁点（与 #79 家点无关）。
                                        if flow_itg.origin().is_none() {
                                            flow_itg.reset_origin_at(0.0, 0.0);
                                        }
                                        flow_itg.integrate(v.vx, v.vy, dt_frame_s, mf.t_us);
                                        *flow_last_good_us = Some(now_us);
                                        *flow_unhealthy = false;
                                        if let Some((px, py)) = flow_itg.position() {
                                            // 跳变防御（积分器异常/垃圾数据）
                                            let (cx, cy) =
                                                clamp_flow_jump(*flow_prev_pos, px, py);
                                            *flow_prev_pos = Some((cx, cy));
                                            *flow_last_out = Some((
                                                PosVel {
                                                    x: cx,
                                                    y: cy,
                                                    vx: v.vx,
                                                    vy: v.vy,
                                                },
                                                now_us,
                                            ));
                                        }
                                    }
                                    _ => {
                                        // 质量低 / 高度无效 / 帧间隔坏：
                                        // 本帧不输出速度也不积分（失效期
                                        // 间累计位移冻结——恢复后不跳变）
                                    }
                                }
                            }
                        }
                        PmwPoll::BusError => {
                            // SPI 传输失败：本拍无新数据（驱动已计数并
                            // 复位读序，下一拍自动重试）
                            *flow_bus_err = flow_bus_err.wrapping_add(1);
                        }
                        _ => {}
                    }
                }
            }
            // 连续丢帧/超时判定（CFG_FLOW_LOST_S 无有效帧 → Unhealthy）：
            // 超窗后清积分器与 sticky 输出（恢复后重建参考系，不带失效
            // 期间累积的错误位置跳变）。
            let flow_expired = match *flow_last_good_us {
                Some(t) => {
                    now_us.saturating_sub(t)
                        > (config::CFG_FLOW_LOST_S * 1_000_000.0) as u64
                }
                None => tick > 40,
            };
            if flow_expired && !*flow_unhealthy {
                *flow_unhealthy = true;
                // 只有**曾经有效过**才清积分器与 sticky 输出（从未有效
                // 过不清——与仿真 be3aaba 同一口径）
                if flow_last_good_us.is_some() {
                    flow_itg.reset();
                    *flow_last_out = None;
                    *flow_prev_pos = None;
                }
            }
            // sticky 输出：最近有效位置在超时窗内仍可读（帧间/短暂
            // NoNewData 沿用既有边界 peek 语义）；超窗 None。
            let mut flow_pos: Option<PosVel> = None;
            if let Some((pv, t)) = *flow_last_out {
                if now_us.saturating_sub(t)
                    <= (config::CFG_FLOW_LOST_S * 1_000_000.0) as u64
                {
                    flow_pos = Some(pv);
                }
            }
            // #86 第 6 条：光流/GPS 互斥仲裁（单一活跃源；失效经冷却
            // 才切换；切换沿上层重置定点目标——apply_pos_hold_switch
            // 用新源当前位置重锁，不跨源换算）。
            let flow_for_arb = match ctrl.flight.state {
                FlightState::LostLinkWait | FlightState::Rth => None,
                _ => flow_pos,
            };
            let (arb_out, src) = flow_arb.update(pos.take(now_us), flow_for_arb, now_us);
            *flow_active_src = src;
            if flow_arb.switched_this_tick() && ctrl.pos_hold.target.is_some() {
                // 切源沿：清定点目标（下面 apply_pos_hold_switch 用新
                // 源当前位置重锁——目标点=新源当前位置，绝不拉回解锁点）
                ctrl.pos_hold.disengage();
            }
            flow_pos_feed = arb_out;
        }
        match gps.status() {
            pacer_core::gps_boundary::GpsStatus::Fresh => {
                if let Some(fix) = gps.take() {
                    pos.push_fix(fix, gps.home(), now_us);
                }
                // #79 复验四：本批解析出了新 RMC 对地速度 → 立即更新
                // 速度反馈（真实串口逐字节到达，GGA 与 RMC 常分属不同
                // 控制拍；旧实现 RMC 速度被 50ms 帧门控挡掉，控制器一
                // 直用落后一个周期的速度）。push_speed 只改速度分量、
                // 不动位置坐标与数据时间戳（不算第二次差分、不延长过
                // 期判定）。固件与仿真同一链路。
                if let Some((sp, crs)) = gps.take_new_rmc_speed() {
                    pos.push_speed(sp, crs, now_us);
                }
            }
            pacer_core::gps_boundary::GpsStatus::NoNewData => {
                // 不覆写时间戳：pos.take(now_us) 按真实帧龄判过期
            }
            _ => {
                pos.notify_loss();
            }
        }
        // #24/#76：位置保持开关——每拍处理走 pacer-core 共享逻辑
        // （apply_pos_hold_switch，仿真同一实现）：Flying 中开且有可用
        // 定位时锁定当前位置为目标、关则清目标（control 层在 pos=None
        // 时自动 disengage，与遥控接管同路径）；**Rth 返航中保留回家
        // 点目标不受手动开关影响**——旧实现 pos_hold_on=false（默认）
        // 时每拍 disengage，把返航刚锁定的原点目标清掉，飞机显示返航
        // 却飞不回去（#76 缺陷）。
        // #79 复验五：RMC 速度失效（曾收到 RMC 但超 1s 无新速度）→
        // 定点控制器切降级模式（位置环增益缩放 CFG_POS_DEGRADED_
        // GAIN_SCALE）；恢复/从未收到 RMC 时保持正常模式。#79 复验六：
        // 返航中不降级 + 速度反馈切返航专用差分路径——接线统一走
        // pacer-core 共享逻辑 apply_rmc_speed_state（与仿真同一实现）。
        let rmc_speed_lost = pos.rmc_speed_lost(now_us);
        ctrl.apply_rmc_speed_state(pos, rmc_speed_lost);
        // #86 B：光流位置经仲裁器输出（feature 开时 flow_pos_feed=仲裁
        // 输出——GPS None 时即光流位置；将来 GPS 接入后由仲裁器互斥）；
        // feature 关时与 master 逐字一致（仅 pos.take）。
        // #86 第 7 条：每次切入定点目标=切入时刻当前位置（apply_pos_
        // hold_switch 内部 engage(pv.x, pv.y)），绝不拉回解锁点；解锁点
        // 只用于 #79 家点。
        #[cfg(feature = "flow_pmw3901")]
        let pos_feed: Option<PosVel> = flow_pos_feed;
        #[cfg(not(feature = "flow_pmw3901"))]
        let pos_feed = pos.take(now_us);
        ctrl.apply_pos_hold_switch(pos_hold_on, pos_feed);
        let out = ctrl.step(
            TickInput {
                sample,
                rc: pacer_core::flight::RemoteCmd {
                    throttle: rc.throttle,
                    roll: rc.roll,
                    pitch: rc.pitch,
                    yaw: rc.yaw,
                },
                remote_valid: remote_fresh,
                battery_raw: bat_raw,
                // #16：ToF 样本输入边界。未装传感器（硬件未定）时
                // take() 恒 None = "没有这个传感器"，与现网行为完全
                // 一致（不假装有高度）；接入真实驱动后：
                //   1) 驱动帧 → tof.push(Some(mm), 采集时刻μs, now_us) 且
                //      控制拍 tof.push(...) 前先 set_installed(true)
                //   2) 每拍 tof.take() —— 有效读数 Some(mm)，未装/无新
                //      数据/不健康（超量程、卡死、跳变被边界挡下）都是
                //      None，估计器按既有超时口径安全降级。
                // 失联等待口径不变：无高度读数保持进入悬停油门。
                tof_mm: tof.take(),
                // #78：未接气压计（硬件未定，气压功能默认关闭）：恒 None =
                // 没有气压源，高度链路与现网逐位一致。接入驱动后由
                // BaroBoundary 过滤供数（ISA 绝对高度，芯片无关）。
                baro_asl_m: None,
                // #24：水平位置样本（经 PosBoundary 过滤）。未装定位源/
                // 无新数据/不健康（无效定位、无家点、样本太旧）都是
                // None——控制层据此不接管位置环、不进 Rth（返航需定位），
                // 失联后停在 LostLinkWait 悬停等待（保守行为，安全链
                // 仍生效）。没有有效定位时保持现有降级行为，不假装有位置。
                pos: pos_feed,
            },
            CONTROL_DT,
        );
        // #79：解锁沿记录回家点（与仿真同一逻辑）——上一拍 Disarmed 且
        // 本拍 Armed 时，按质量规则（合格定位 + 数据未过期）把当前 fix
        // 坐标记为 home。解析器/边界层都不自动记 home（#79：不再把上
        // 电后第一个有效定位固定为回家点）；飞行中永不调用——之后即使
        // 获得合格定位也不能把空中位置当起飞点。串口 motor arm 与摇杆
        // 解锁两条路径都经状态沿覆盖（try_arm 不产生事件，沿检测统一）。
        if prev_flight_state == FlightState::Disarmed && out.state == FlightState::Armed {
            let _recorded = gps.record_home_now(now_us);
        }
        prev_flight_state = out.state;
        esc_set!(ch_fl, ch_fr, ch_rl, ch_rr, &out);

        /* --- #53：串口统一调试帧 $PDBG（默认开，20Hz）---
         * 在 ctrl.step() 之后输出：能拿到同一拍的融合姿态和电机输出。
         * - 行首先发 "\r\n"（帧内已含），避免接在 CLI 提示符后。
         * - 飞行中：out=实际 PWM 输出、mix=实际混控结果、us=实际脉宽。
         * - 未解锁（Disarmed/Armed）：实际输出恒 0、脉宽恒 1000μs
         *   （与 esc 保持怠速一致），mix=安全预览混控（preview_mix，
         *   只打印、没有任何写 PWM 的路径——esc_set! 在本块之前已经
         *   用 out 写完，这里不再碰 PWM）。
         * - 整行先在本地缓冲组好，入队前查队列剩余空间，不足整行
         *   丢弃并计数（半行比丢帧更伤——上位机会把断行当噪声）。
         * - 调试帧开启时不再发二进制 MAVLink 心跳（见发送侧）。 */
        if dbg_enabled {
            // 帧间隔拍数 = 400 / dbg_hz（hz≥1，CLI 已限制 1~50）
            let dbg_interval = ((config::CFG_CONTROL_HZ as u32) / (dbg_hz as u32).max(1)).max(1);
            if tick % dbg_interval == 0 {
                let att = ctrl.filter.attitude();
                let st = out.state as u8;
                // 未解锁（Disarmed/Armed）= 预览混控；其它状态（含
                // Flying/LostLinkWait/Rth/Landing/Emergency）mix 用
                // 实际混控结果 out.motors。预览只在真正没输出时给。
                let disarmed_like = out.state == FlightState::Disarmed
                    || out.state == FlightState::Armed;
                let mix: [f32; 4] = if disarmed_like {
                    pacer_core::dbg_frame::preview_mix(
                        ctrl.mixer.hover_throttle(),
                        att.roll.to_radians(),
                        att.pitch.to_radians(),
                        0.0,
                    )
                } else {
                    [
                        out.motors[0],
                        out.motors[1],
                        out.motors[2],
                        out.motors[3],
                    ]
                };
                let frame = pacer_core::dbg_frame::PdbgFrame {
                    seq: dbg_seq,
                    t_ms: tick * LOOP_US / 1000,
                    state: st,
                    roll: att.roll,
                    pitch: att.pitch,
                    yaw: att.yaw,
                    out: if disarmed_like {
                        [0.0; 4] // 未解锁：实际输出恒 0（硬性安全要求）
                    } else {
                        [
                            out.motors[0],
                            out.motors[1],
                            out.motors[2],
                            out.motors[3],
                        ]
                    },
                    mix,
                };
                dbg_seq = dbg_seq.wrapping_add(1);
                let line = frame.format_line();
                // 队列空间不足：整行丢弃并计数（不能写半行截断）
                if cli_tx.free() >= line.len() {
                    cli_tx.push_str(line.as_str());
                } else {
                    dbg_drop_count = dbg_drop_count.wrapping_add(1);
                }
            }
        }

        /* --- #40：最小飞行记录（10Hz 采样，RAM 环形）---
         * 只做内存写入（μs 级），不做任何阻塞发送；导出走 CLI `log`
         * （经 #29 发送队列异步出）。放在闭环块内——TickOutput `out`
         * 的作用域在这里结束，原实现写在块外编译不过（审查修复）。 */
        if tick % (config::CFG_CONTROL_HZ / 10) == 0 {
            let entry = LogEntry {
                t_s: (tick / (config::CFG_CONTROL_HZ / 10)) as u16,
                state: out.state as u8,
                roll: (out.attitude.roll as f32) as i16,
                pitch: (out.attitude.pitch as f32) as i16,
                thr: (out.motors[0] * 100.0) as u8,
                m2: (out.motors[1] * 100.0) as u8,
                m3: (out.motors[2] * 100.0) as u8,
                m4: (out.motors[3] * 100.0) as u8,
                alt_cm: (out.altitude * 100.0) as i16,
                tick_us: (TICK_CYCLES_LAST.load(core::sync::atomic::Ordering::Relaxed) / 256) as u16,
                fresh: fsm.stats().fresh as u8,
            };
            // #80：环形缓冲写入不搬移（FlightLog 内部覆盖最旧，O(1)）。
            // 写满后继续 push 会覆盖最旧条目：逻辑下标整体前移，旧导出
            // 断点指向的条目已被新数据占用——继续分批导出会静默跳过
            // 条目（c-wind 验收阻塞 2）。与原实现「内容前移作废进度」
            // 行为一致：覆盖发生时作废导出进度，下次 log 从头导出。
            if log_buf.is_full() {
                log_export_idx = 0;
            }
            log_buf.push(entry);
        }
    }

        // ---- 标量状态写回 (下一次中断仍要延续) ----
        *tick_ref = tick;
        *status_count_ref = status_count;
        *imu_err_count_ref = imu_err_count;
        *telem_enabled_ref = telem_enabled;
        *telem_hz_ref = telem_hz;
        *telem_last_tick_ref = telem_last_tick;
        *imu_ok_ref = imu_ok;
        *imu_last_fp_ref = imu_last_fp;
        *imu_stale_count_ref = imu_stale_count;
        *imu_auto_log_ref = imu_auto_log;
        // #77：ToF 驱动诊断写回
        // #85 复验阻塞 1：ToF 诊断在 TofDiag 内原地改（拍首拆字段
        // 借用），无需拍尾写回。
        *rc_pending_overflow_ref = rc_pending_overflow;
        *pos_hold_on_ref = pos_hold_on;
        // #79：上一拍飞行状态写回（解锁沿检测延续到下一拍）
        *prev_flight_state_ref = prev_flight_state;
        // #28：记录本拍耗时（含 queue drain / CLI / 控制闭环全部）
        tick_timing_record(tick_start_cycles);

        // #40：分批导出进度写回（下一拍 log 断点续传用）
        *log_export_idx_ref = log_export_idx;

        // #53：$PDBG 调试帧状态写回
        *dbg_enabled_ref = dbg_enabled;
        *dbg_hz_ref = dbg_hz;
        *dbg_seq_ref = dbg_seq;
        *dbg_drop_count_ref = dbg_drop_count;
        // #63：磁偏置有效标志写回
        *mag_bias_valid_ref = mag_bias_valid;

        /* ---- #32：清除 TIM2 更新标志（UIF）----
         * 核对结论（源码证据，未上板实测）：
         * 1) rtic-macros 2.4.0 的 cortex 后端不代清外设标志——
         *    bindings/cortex.rs 的 interrupt_entry/interrupt_exit 均
         *    返回空 vec，生成的 TIM2 handler 只做优先级管理；
         * 2) stm32h7xx-hal 0.16 的 timer()（原 tick_timer，0bb5084 起换
         *    用 timer(400Hz)；两者配置路径不完全等价——timer() 会做
         *    额外的计数模式/预分频配置，以实际寄存器为准）只在配置阶段调用过一次
         *    clear_irq()，之后不再清。
         * 若不清 UIF：UIF&UIE 保持有效 → 中断返回后立即重入，400Hz
         * 节拍被打乱。因此每拍末尾必须写 SR.UIF=0（写 SR 的清 bit 需
         * 读回两拍延迟，参照 hal clear_irq 的实现）。 */
        {
            let tim2 = unsafe { &*stm32h7xx_hal::pac::TIM2::ptr() };
            tim2.sr.modify(|_, w| w.uif().clear_bit());
            let _ = tim2.sr.read();
            let _ = tim2.sr.read(); // 延迟 2 个外设时钟
        }
    }

    /* ---- #43 验收（c-wind 二审）：Flash 落盘工作低优先级任务 ----
     * 放在 #[idle]（priority 0，控制节拍 1）——只在 TIM2 中断返回后
     * 的空档运行，扇区擦除（~1s 自旋、hal 无法中途喂狗）不再卡 400Hz
     * 控制拍。期间 IWDG 用 iwdg_slow() 拉长到 32.7s（同 init 标定路径），
     * 写完恢复 500ms。控制拍实时性由此彻底与 Flash 擦写解耦。
     * 请求里的增益以 Params 快照传递（CLI 分支抄控制器现值），落盘基底
     * = 已保存记录（#25：非增益项不被写回默认）。
     * 惰性触发：每圈循环轮询 flash_req，无请求即空转（WFI 由编译器
     * 插入 loop 尾）——参数落盘是地面低频动作，轮询开销可忽略。 */
    #[idle(shared = [flash_req, flash_done, bias_bank, param_off, param_sec, rst_persist])]
    fn idle(mut ctx: idle::Context) -> ! {
        loop {
            // 取走请求（None 即无事可做，本圈空转）
            let req = match ctx.shared.flash_req.lock(|r| r.take()) {
                Some(r) => r,
                None => { continue; }
            };
            let ok = match req {
                FlashReq::SaveGains(snap) => {
                    // 基底=已保存记录（读不到才用默认），覆盖增益快照——
                    // hover_thr 等非增益项保留已保存值。bias_bank 与参数位置
                    // 同圈 lock 取用（RTIC 单核优先级锁，无并发冲突）。
                    ctx.shared.bias_bank.lock(|b| {
                        ctx.shared.param_off.lock(|off| {
                            ctx.shared.param_sec.lock(|sec| {
                                b.as_mut().map(|bank| {
                                    let mut p = params_flash_load(bank, *off)
                                        .unwrap_or_else(Params::defaults);
                                    p.copy_gains_from(&snap);
                                    params_flash_save(bank, *off, *sec, &p).is_ok()
                                }).unwrap_or(false)
                            })
                        })
                    })
                }
                FlashReq::ResetGains => {
                    ctx.shared.bias_bank.lock(|b| {
                        ctx.shared.param_off.lock(|off| {
                            ctx.shared.param_sec.lock(|sec| {
                                b.as_mut().map(|bank| {
                                    let mut p = params_flash_load(bank, *off)
                                        .unwrap_or_else(Params::defaults);
                                    p.reset_gains_to_defaults();
                                    params_flash_save(bank, *off, *sec, &p).is_ok()
                                }).unwrap_or(false)
                            })
                        })
                    })
                }
                FlashReq::SetHoverThr(value) => {
                    ctx.shared.bias_bank.lock(|b| {
                        ctx.shared.param_off.lock(|off| {
                            ctx.shared.param_sec.lock(|sec| {
                                b.as_mut().map(|bank| {
                                    let mut p = params_flash_load(bank, *off)
                                        .unwrap_or_else(Params::defaults);
                                    let set_ok = p.set_by_name("thr.hover", value).is_ok();
                                    if !set_ok { return false; }
                                    params_flash_save(bank, *off, *sec, &p).is_ok()
                                }).unwrap_or(false)
                            })
                        })
                    })
                }
                FlashReq::ConfirmReset => {
                    // 复位记录改写为"已确认"（abnormal=0）。记录在 bank2
                    // 扇区 2（issue #45 更正：不能放 bank1 程序区）。单 bank
                    // 配置下 rst_persist=false（无空闲扇区），持久化做不到
                    // → 返回 false，但内存锁已由 CLI 分支解除（与旧
                    // RAM-only 行为一致）。
                    ctx.shared.rst_persist.lock(|persist| {
                        if !*persist {
                            return false;
                        }
                        ctx.shared.bias_bank.lock(|b| {
                            b.as_mut().map(|bank| {
                                iwdg_slow();
                                let ok = {
                                    let mut un = bank.unlocked();
                                    let e = un.erase_sector(RST_SECTOR_DUAL);
                                    let p = un.program(
                                        RST_OFFSET_DUAL,
                                        rst_encode(rst_code_prev_confirmed(), false).iter(),
                                    );
                                    e.is_ok() && p.is_ok()
                                };
                                iwdg_restore();
                                ok
                            }).unwrap_or(false)
                        })
                    })
                }
            };
            ctx.shared.flash_done.lock(|d| *d = Some(ok));
        }
    }
}
