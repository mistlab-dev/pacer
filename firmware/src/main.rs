//! PACER 飞控固件 — Rust + stm32h7xx-hal (embedded-hal)
//!
//! STM32H743, 256 MHz (HSI+PLL)。
//! 外设: USART3 (PD8/PD9 @115200) 遥控帧 (0xAA 0x55, 19B, XOR) + 无线命令帧
//!       (0xAA 0x5A) 双解析器; USART1 CLI (help/status/sysinfo/imu/scan);
//!       ICM20948 @I2C1 400kHz; TIM1 四路 ESC 50Hz; ADC1 电池; LED; IWDG。
//! 控制: 每拍把 IMU/遥控/电池交给 pacer-core::control::ControlLoop，拿回四路推力。
//!       安全链 (倾斜保护/低压降落/信号丢失降落/摇杆解锁) 就在这条链里。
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
use pacer_core::config;
#[allow(unused_imports)]
use pacer_core::cli::{self, BiasSensor, CalibSensor, CliBuf, CliCmd};
#[allow(unused_imports)]
use pacer_core::control::{ControlLoop, TickInput};
#[allow(unused_imports)]
use pacer_core::flight::{status_led_on, ArmRejectReason, ArmResult, FlightState};
#[allow(unused_imports)]
use pacer_core::battery::{voltage_to_status, BatteryStatus};
use pacer_core::bias_store::{BiasRecord, BIAS_RECORD_SIZE};
use pacer_core::params::Params;
#[allow(unused_imports)]
use pacer_core::icm20948::{DelayUs, I2cDev, Icm20948};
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
use rtic::app;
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
 * 记录格式见 pacer-core::bias_store (magic + version + gyro/accel bias + CRC32, 36B)。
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


/* ---- IWDG: 独立看门狗 500 ms ----
 * LSI 32 kHz, PR = /4 → 8 kHz, RLR = 4000 → 0.5 s。
 * stm32h7xx-hal 0.16 没有 IWDG 封装, 直接写 pac 寄存器:
 *   KR 0x5555 解锁 PR/RLR, KR 0xCCCC 启动, KR 0xAAAA 喂狗。
 * 喂狗点: 主循环每一拍 + BusyDelay 忙等 (初始化/标定这类阻塞流程的延时都从那儿走)。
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

/// 临时把 IWDG 超时拉长（flash 扇区擦除典型 ~1s, hal 内部自旋无法中途喂狗）。
/// 超时按寄存器设置唯一口径：LSI 32 kHz / 256 = 125 Hz，RLR=0xFFF(4095)
/// → 4095/125 ≈ 32.7 s。（旧的"约 131 秒"说法有误，已按寄存器更正。）
fn iwdg_slow() {
    let r = iwdg();
    r.kr.write(|w| w.key().reset()); // KR = 0x5555 解锁 PR/RLR
    while r.sr.read().pvu().bit_is_set() {}
    r.pr.write(|w| w.pr().divide_by256()); // 32 kHz / 256 = 125 Hz
    while r.sr.read().pvu().bit_is_set() {}
    r.rlr.write(|w| unsafe { w.bits(0xFFF) }); // 4095 / 125 Hz ≈ 32.7 s
    while r.sr.read().rvu().bit_is_set() {}
    r.kr.write(|w| w.key().reset());
}

/// 恢复正常 IWDG 超时 (500ms) 并装满计数
fn iwdg_restore() {
    let r = iwdg();
    r.kr.write(|w| w.key().reset()); // KR = 0x5555 解锁 PR/RLR
    while r.sr.read().pvu().bit_is_set() {}
    r.pr.write(|w| w.pr().divide_by4()); // 8 kHz
    while r.sr.read().pvu().bit_is_set() {}
    r.rlr.write(|w| unsafe { w.bits(IWDG_RELOAD) });
    while r.sr.read().rvu().bit_is_set() {}
    r.kr.write(|w| w.key().reset());
}

/// 启动 IWDG。启动后关不掉, 所以放在时钟就绪之后、外设初始化之前;
/// 之后的初始化与标定都要走 BusyDelay, 靠那里的喂狗撑住。
fn iwdg_start() {
    let r = iwdg();
    r.kr.write(|w| w.key().enable()); // 解锁 PR/RLR
    r.pr.write(|w| w.pr().divide_by4()); // 32 kHz / 4 = 8 kHz
    while r.sr.read().pvu().bit_is_set() {}
    r.rlr.write(|w| unsafe { w.bits(IWDG_RELOAD) });
    while r.sr.read().rvu().bit_is_set() {}
    r.kr.write(|w| w.key().reset()); // 先把计数器装满, 避免从 0 起算
    r.kr.write(|w| w.key().start());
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

/// I2cDev 适配器: stm32h7xx-hal (embedded-hal 0.2) → pacer-core::I2cDev
struct HalI2c(stm32h7xx_hal::i2c::I2c<stm32h7xx_hal::device::I2C1>);

impl I2cDev for HalI2c {
    type Error = ();
    fn write_reg(&mut self, reg: u8, val: u8) -> Result<(), Self::Error> {
        self.0.write(IMU_ADDR, &[reg, val]).map_err(|_| ())
    }
    fn read_regs(&mut self, reg: u8, buf: &mut [u8]) -> Result<(), Self::Error> {
        self.0.write_read(IMU_ADDR, &[reg], buf).map_err(|_| ())
    }
}

impl HalI2c {
    /// 总线级探测 (CLI `scan`): 对任意 7 位地址做 1 字节 write_read
    fn probe(&mut self, addr: u8) -> Result<(), ()> {
        self.0.write_read(addr, &[0x00], &mut [0u8; 1]).map_err(|_| ())
    }
}

/// ESC duty 换算 + 4 通道输出宏 (CH1-3 ComplementaryDisabled, CH4 ComplementaryImpossible)
macro_rules! esc_set {
    ($fl:expr, $fr:expr, $rl:expr, $rr:expr, $motor:expr) => {{
        let unit = $fl.get_max_duty() / 20_000; // 1μs duty
        $fl.set_duty(unit * power_to_pulse($motor[0]));
        $fr.set_duty(unit * power_to_pulse($motor[1]));
        $rl.set_duty(unit * power_to_pulse($motor[2]));
        $rr.set_duty(unit * power_to_pulse($motor[3]));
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

fn uart_write_str(tx: &mut impl embedded_hal::serial::Write<u8>, s: &str) {
    for b in s.bytes() {
        let _ = nb::block!(tx.write(b));
    }
}

/// MAVLink 辅助：组帧 + 发送（blocking UART），内部推进 sequence
fn mav_serialize_send<D: MessageData>(
    raw: &mut MAVLinkV2MessageRaw,
    hdr: &mut MavHeader,
    data: &D,
    tx: &mut impl embedded_hal::serial::Write<u8>,
) {
    raw.serialize_message_data(*hdr, data);
    for b in raw.raw_bytes() {
        let _ = nb::block!(tx.write(*b));
    }
    hdr.sequence = hdr.sequence.wrapping_add(1);
}

/* ---- 早期 USART1 panic / HardFault 诊断 (替代 panic_halt) ----
 * 故障发生在 init 任意阶段时, 重新最简 bring-up PA9/PA10, 把 panic 位置与
 * 故障寄存器打到同一通路; 不依赖 RTIC/主循环。
 */
struct DiagTx(stm32h7xx_hal::serial::Tx<stm32h7xx_hal::device::USART1>);

impl DiagTx {
    fn init() -> Option<Self> {
        let dp = unsafe { stm32h7xx_hal::pac::Peripherals::steal() };
        let pwr = dp.PWR.constrain();
        let vos = pwr.freeze();
        let ccdr = dp
            .RCC
            .constrain()
            .sysclk(256.MHz())
            .pclk1(64.MHz())
            .pclk2(64.MHz())
            .freeze(vos, &dp.SYSCFG);
        let gpioa = dp.GPIOA.split(ccdr.peripheral.GPIOA);
        let tx = gpioa.pa9.into_alternate::<7>();
        let rx = gpioa.pa10.into_alternate::<7>();
        let serial = dp
            .USART1
            .serial(
                (tx, rx),
                115_200.Hz(),
                ccdr.peripheral.USART1,
                &ccdr.clocks,
            )
            .ok()?;
        let (tx, _) = serial.split();
        Some(DiagTx(tx))
    }

    fn puts(&mut self, s: &str) {
        for b in s.bytes() {
            while !self.0.is_txe() {}
            let _ = self.0.write(b);
        }
        while !self.0.is_txe() {}
    }

    fn hex(&mut self, v: u32) {
        let mut s = heapless::String::<16>::new();
        let _ = write!(s, "0x{:08X}\r\n", v);
        self.puts(&s);
    }
}

/// 诊断标记表：`#[used]` 强制保留 init 阶段 / panic / HardFault 字符串，
/// 防止链接期把独立字面量所在的匿名 rodata 段回收。
#[used]
static DIAG_MARKERS: [&str; 11] = [
    "PACER BOOT",
    "STAGE0: clock+IWDG+USART1 OK",
    "STAGE1: USART3 OK",
    "STAGE2: I2C1 OPEN",
    "STAGE2b: IMU init imu_ok=",
    "STAGE3: FLASH split OK",
    "STAGE4: TIM1 PWM OK",
    "STAGE5: ADC1 OK",
    "STAGE6: TIM2/RTIC READY",
    "PACER PANIC",
    "HARD FAULT",
];

#[panic_handler]
fn diag_panic(info: &core::panic::PanicInfo) -> ! {
    if let Some(mut u) = DiagTx::init() {
        u.puts("PACER PANIC\r\n");
        if let Some(loc) = info.location() {
            let mut s = heapless::String::<128>::new();
            let _ = write!(s, "{}:{}:{}]\r\n", loc.file(), loc.line(), loc.column());
            u.puts(&s);
        }
    }
    loop {}
}

#[cortex_m_rt::exception]
unsafe fn HardFault(_ef: &cortex_m_rt::ExceptionFrame) -> ! {
    use cortex_m::peripheral::SCB;
    if let Some(mut u) = DiagTx::init() {
        u.puts("HARD FAULT\r\nHFSR=");
        u.hex((*SCB::PTR).hfsr.read());
        u.puts("CFSR=");
        u.hex((*SCB::PTR).cfsr.read());
        u.puts("BFAR=");
        u.hex((*SCB::PTR).bfar.read());
    }
    loop {}
}

#[app(device = stm32h7xx_hal::pac, peripherals = true)]
mod app {
    use super::*;
    use stm32h7xx_hal::pwm::{Pwm, ComplementaryDisabled, ComplementaryImpossible};
    use stm32h7xx_hal::serial::{Rx, Serial, Tx};
    use stm32h7xx_hal::adc::{self, Adc, Enabled as AdcEnabled};
    use stm32h7xx_hal::device::{ADC1, TIM1, USART1, USART3};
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

    #[shared]
    struct Shared {}

    // ---- 控制任务独占的状态 (单任务, 无需锁) ----
    #[local]
    struct Local {
        led: PE1<Output<PushPull>>,
        cli_tx: Tx<USART1>,
        cli_rx: Rx<USART1>,
        remote_rx: Rx<USART3>,
        imu: Icm20948<HalI2c>,
        imu_ok: bool,
        ctrl: ControlLoop,
        ch_fl: Pwm<TIM1, 0, ComplementaryDisabled>,
        ch_fr: Pwm<TIM1, 1, ComplementaryDisabled>,
        ch_rl: Pwm<TIM1, 2, ComplementaryDisabled>,
        ch_rr: Pwm<TIM1, 3, ComplementaryImpossible>,
        adc: Adc<ADC1, AdcEnabled>,
        bat_pin: PA5<Analog>,
        fsm: RemoteFsm,
        cmd_parser: CmdFrameParser,
        cli_line: CliBuf,
        tick: u32,
        status_count: u32,
        imu_err_count: u32,
        telem_enabled: bool,
        telem_hz: u8,
        telem_last_tick: u32,
        /// MAVLink v2 帧缓冲（替换旧 telem_frame 20B 帧）
        mav_raw: MAVLinkV2MessageRaw,
        /// MAVLink 发送头（system/component/sequence，sequence 递增）
        mav_hdr: MavHeader,
        /// 心跳节拍计数（1Hz）
        hb_last_tick: u32,
        delay: BusyDelay,
        bias_bank: stm32h7xx_hal::flash::LockedFlashBank,
        bias_off: usize,
        bias_sec: u8,
    }


    #[init]
    fn init(ctx: init::Context) -> (Shared, Local) {
    let dp = ctx.device;
    let mut cp = ctx.core;

    // ---- 电源 + 时钟: HSI → PLL → 256MHz ----
    let pwr = dp.PWR.constrain();
    let vos = pwr.freeze();
    let ccdr = dp
        .RCC
        .constrain()
        .sysclk(256.MHz())
        .pclk1(64.MHz())
        .pclk2(64.MHz())
        .freeze(vos, &dp.SYSCFG);

    // ---- DWT ----
    let mut dcb = cp.DCB;
    dcb.enable_trace();
    cp.DWT.enable_cycle_counter();
    let mut delay = BusyDelay {
        ticks_per_us: ccdr.clocks.sysclk().raw() / 1_000_000,
    };

    // ---- IWDG: 500ms 看门狗 ----
    // 调试时核心被 halt, 计数器也会继续走, 所以先打开 DBGMCU 的 IWDG 冻结位;
    // 运行时没有调试器, 这一位不起作用。
    dp.DBGMCU
        .apb4fz1
        .modify(|_, w| w.dbg_iwdg1().set_bit());
    // 诊断对照：跳过IWDG，确认是否500ms看门狗抢在首行日志前复位；正式release仍启动。
    if !cfg!(feature = "diag_no_iwdg") {
        iwdg_start();
    }

    // ---- GPIO ----
    let gpiob = dp.GPIOB.split(ccdr.peripheral.GPIOB);
    let gpiod = dp.GPIOD.split(ccdr.peripheral.GPIOD);
    let gpioa = dp.GPIOA.split(ccdr.peripheral.GPIOA);
    let gpioe = dp.GPIOE.split(ccdr.peripheral.GPIOE);

    // LED: PE1
    let mut led = gpioe.pe1.into_push_pull_output();
    led.set_low();

    // ---- USART1: PA9/PA10 @115200 (CLI/调试) ----
    let tx1 = gpioa.pa9.into_alternate::<7>();
    let rx1 = gpioa.pa10.into_alternate::<7>();
    let usart1: Serial<_> = dp
        .USART1
        .serial(
            (tx1, rx1),
            DEBUG_UART_BAUD.Hz(),
            ccdr.peripheral.USART1,
            &ccdr.clocks,
        )
        .unwrap();
    let (mut cli_tx, cli_rx) = usart1.split();

    uart_write_str(
        &mut cli_tx,
        "\r\n=== PACER (STM32H743, Rust) ===\r\nPACER BOOT\r\nSTAGE0: clock+IWDG+USART1 OK\r\nType 'help' for CLI commands\r\n> ",
    );

    // ---- USART3: PD8/PD9 @115200 (遥控/无线回传) ----
    let tx3 = gpiod.pd8.into_alternate::<7>();
    let rx3 = gpiod.pd9.into_alternate::<7>();
    let usart3: Serial<_> = dp
        .USART3
        .serial(
            (tx3, rx3),
            config::CFG_REMOTE_UART_BAUD.Hz(),
            ccdr.peripheral.USART3,
            &ccdr.clocks,
        )
        .unwrap();
    let (_remote_tx, remote_rx) = usart3.split();
    uart_write_str(&mut cli_tx, "STAGE1: USART3 OK\r\n");

    // ---- I2C1 + ICM20948 ----
    let scl = gpiob.pb6.into_alternate::<4>().set_open_drain();
    let sda = gpiob.pb7.into_alternate::<4>().set_open_drain();
    let hal_i2c = HalI2c(dp.I2C1.i2c(
        (scl, sda),
        400.kHz(),
        ccdr.peripheral.I2C1,
        &ccdr.clocks,
    ));
    uart_write_str(&mut cli_tx, "STAGE2: I2C1 OPEN\r\n");
    let mut imu = Icm20948::new(hal_i2c);
    let imu_ok = imu.init(&mut delay, 400, 8, 1000).is_ok();
    uart_write_str(&mut cli_tx, "STAGE2b: IMU init imu_ok=");
    uart_write_str(&mut cli_tx, if imu_ok { "1\r\n" } else { "0\r\n" });

    // ---- flash: 零偏持久化扇区 (dual-bank 用 bank2 首扇区, 单 bank 退回 bank1 末扇区) ----
    let (bank1, bank2) = dp.FLASH.split();
    let (mut bias_bank, bias_off, bias_sec) = match bank2 {
        Some(b) => (b, BIAS_OFFSET_DUAL, BIAS_SECTOR_DUAL),
        None => (bank1, BIAS_OFFSET_SINGLE, BIAS_SECTOR_SINGLE),
    };
    uart_write_str(&mut cli_tx, "STAGE3: FLASH split OK\r\n");

    if imu_ok {
        if let Some(rec) = bias_flash_load(&bias_bank, bias_off) {
            // 有效记录: 直接加载, 免去上电静置标定
            imu.set_gyro_bias(&rec.gyro);
            imu.set_accel_bias(&rec.accel);
            uart_write_str(&mut cli_tx, "PACER IMU OK\r\nPACER IMU CAL LOADED\r\n");
        } else {
            // 无有效记录: 常规上电标定 (需静置 ~2.5s) 并立即落盘
            let g_ok = imu.calibrate_gyro(500, &mut delay).is_ok();
            let a_ok = imu.calibrate_accel(500, &mut delay).is_ok();
            if g_ok && a_ok {
                let rec = BiasRecord::new(imu.gyro_bias(), imu.accel_bias());
                let _ = bias_flash_save(&mut bias_bank, bias_off, bias_sec, &rec);
            }
            uart_write_str(&mut cli_tx, "PACER IMU OK\r\nPACER IMU CAL DONE\r\n");
        }
    } else {
        uart_write_str(&mut cli_tx, "PACER NO IMU\r\n");
    }

    // 姿态滤波 + 控制闭环（每拍逻辑都在 pacer-core::control，固件只做采样与写 PWM）
    let mut ctrl = ControlLoop::new();
    ctrl.set_imu_ok(imu_ok);

    // ---- TIM1 PWM: 联调锁死 1000μs ----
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
    uart_write_str(
        &mut cli_tx,
        "PACER PWM ENABLED (1000us idle)\r\nSTAGE4: TIM1 PWM OK\r\nPACER LINK DEBUG ON\r\n> ",
    );

    // ---- ADC1 电池 ----
    let bat_pin = gpioa.pa5.into_analog();
    // ADC 内核时钟默认 mux=PLL2P，但本工程未使能 PLL2_P；切到 PER(HSI)，
    // 否则 HAL adc() 内核时钟检查在 pll2_p_ck().expect 处 panic（adc.rs:401）。
    unsafe {
        (*pac::RCC::ptr())
            .d3ccipr
            .modify(|_, w| w.adcsel().per());
    }
    let adc_cal = dp.ADC1.adc(
        ccdr.clocks.per_ck().unwrap_or(Hertz::MHz(25)),
        &mut delay,
        ccdr.peripheral.ADC12,
        &ccdr.clocks,
    );
    let mut adc = adc_cal.enable();
    adc.set_resolution(adc::Resolution::TwelveBit);
    adc.set_sample_time(adc::AdcSampleTime::T_64);
    uart_write_str(&mut cli_tx, "STAGE5: ADC1 OK\r\n");

    // ---- 状态 ----
    let fsm = RemoteFsm::new();
    let cmd_parser = CmdFrameParser::new();
    let cli_line = CliBuf::new();
    let tick: u32 = 0;
    let status_count: u32 = 0;
    let imu_err_count: u32 = 0;

    // ---- 遥测流 (USART1, MAVLink v2 common dialect) ----
    let telem_enabled = false;
    let telem_hz: u8 = 10;
    let telem_last_tick: u32 = 0;
    let mav_raw = MAVLinkV2MessageRaw::new();
    let hb_last_tick: u32 = 0;
    let mav_hdr = MavHeader {
        system_id: PACER_SYSTEM_ID as u32,
        component_id: PACER_COMPONENT_ID,
        sequence: 0,
    };

    // ---- TIM2: 400Hz 控制节拍中断 (替代忙等主循环) ----
    let mut tim2 = dp.TIM2.tick_timer(
        config::CFG_CONTROL_HZ.Hz(),
        ccdr.peripheral.TIM2,
        &ccdr.clocks,
    );
    tim2.listen(stm32h7xx_hal::timer::Event::TimeOut);

    uart_write_str(&mut cli_tx, "PACER RTIC READY\r\nSTAGE6: TIM2/RTIC READY\r\n> ");

    (
        Shared {},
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
            adc,
            bat_pin,
            fsm,
            cmd_parser,
            cli_line,
            tick,
            status_count,
            imu_err_count,
            telem_enabled,
            telem_hz,
            telem_last_tick,
            mav_raw,
            mav_hdr,
            hb_last_tick,
            delay,
            bias_bank,
            bias_off,
            bias_sec,
        },
    )
    }

    // ---- 控制任务: 400Hz (TIM2 中断驱动, 替代原忙等主循环; 每拍逻辑与原循环逐行等价) ----
    #[task(local = [led, cli_tx, cli_rx, remote_rx, imu, imu_ok, ctrl,
        ch_fl, ch_fr, ch_rl, ch_rr, adc, bat_pin, fsm, cmd_parser, cli_line,
        tick, status_count, imu_err_count, telem_enabled, telem_hz,
        telem_last_tick, mav_raw, mav_hdr, hb_last_tick, delay, bias_bank, bias_off, bias_sec], binds = TIM2, priority = 1)]
    fn ctrl_tick(ctx: ctrl_tick::Context) {
        // 解构 local 资源 (RTIC 生成的字段是 &mut T 引用, marker 为 PhantomData)
        let ctrl_tick::LocalResources {
            __rtic_internal_marker: _,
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
            adc,
            bat_pin,
            fsm,
            cmd_parser,
            cli_line,
            tick: tick_ref,
            status_count: status_count_ref,
            imu_err_count: imu_err_count_ref,
            telem_enabled: telem_enabled_ref,
            telem_hz: telem_hz_ref,
            telem_last_tick: telem_last_tick_ref,
            mav_raw,
            mav_hdr,
            hb_last_tick,
            delay,
            bias_bank,
            bias_off: bias_off_ref,
            bias_sec: bias_sec_ref,
        } = ctx.local;
        // 标量状态取拷贝, 任务尾部写回; 其余资源直接用引用绑定
        let mut tick: u32 = *tick_ref;
        let mut status_count: u32 = *status_count_ref;
        let mut imu_err_count: u32 = *imu_err_count_ref;
        let mut telem_enabled: bool = *telem_enabled_ref;
        let mut telem_hz: u8 = *telem_hz_ref;
        let mut telem_last_tick: u32 = *telem_last_tick_ref;
        let imu_ok: bool = *imu_ok;

        iwdg_feed(); // 每拍喂狗 (500ms 掉死自动复位)
        tick = tick.wrapping_add(1);

    /* --- CLI 字节处理 --- */
    while let Ok(b) = cli_rx.read() {
        if let Some(line) = cli_line.push(b) {
                    let line: &str = line.as_str();
                    match cli::parse(line) {
                        Some(CliCmd::Help) => uart_write_str(
                            &mut *cli_tx,
                            "\r\nCommands: help status sysinfo imu dump pid set reset mode motor telem scan bias calib config reboot\r\n> ",
                        ),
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
                            uart_write_str(&mut *cli_tx, s.as_str());
                        }
                        Some(CliCmd::Sysinfo) => {
                            let mut s = String::<80>::new();
                            let _ = write!(
                                s,
                                "MCU=STM32H743 MHz=256 CYCCNT={}\r\n> ",
                                cortex_m::peripheral::DWT::cycle_count()
                            );
                            uart_write_str(&mut *cli_tx, s.as_str());
                        }
                        Some(CliCmd::Imu) => {
                            let mut sample = pacer_core::imu_types::ImuSample::default();
                            match imu.read(&mut sample) {
                                Ok(()) => {
                                    let att = ctrl.filter.update(&sample, CONTROL_DT);
                                    let mut s = String::<160>::new();
                                    let _ = write!(
                                        s,
                                        "ax={} ay={} az={} gx={} gy={} gz={} R={} P={} Y={}\r\n> ",
                                        sample.accel.x as i16,
                                        sample.accel.y as i16,
                                        sample.accel.z as i16,
                                        sample.gyro.x as i16,
                                        sample.gyro.y as i16,
                                        sample.gyro.z as i16,
                                        att.roll as i16,
                                        att.pitch as i16,
                                        att.yaw as i16
                                    );
                                    uart_write_str(&mut *cli_tx, s.as_str());
                                }
                                Err(_) => {
                                    uart_write_str(&mut *cli_tx, "PACER IMU READ ERR\r\n> ")
                                }
                            }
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
                            uart_write_str(&mut *cli_tx, s.as_str());
                        }
                        Some(CliCmd::SetPid { axis, rate_mode, param, value }) => {
                            if ctrl.att_ctrl.set_rate_gain(axis, rate_mode, param, value) {
                                let mut s = String::<64>::new();
                                let _ = write!(
                                    s,
                                    "\r\n[OK] {} {} {}={}\r\n> ",
                                    if rate_mode { "rate" } else { "angle" },
                                    match axis { cli::Axis::Roll => "roll", cli::Axis::Pitch => "pitch", cli::Axis::Yaw => "yaw" },
                                    match param { cli::PidParam::Kp => "kp", cli::PidParam::Ki => "ki", cli::PidParam::Kd => "kd" },
                                    value
                                );
                                uart_write_str(&mut *cli_tx, s.as_str());
                            } else {
                                uart_write_str(&mut *cli_tx, "\r\n[ERR] yaw has no angle loop\r\n> ");
                            }
                        }
                        Some(CliCmd::ResetPid) => {
                            // 默认值统一从参数表取（rate + angle 两环都复位），
                            // config::CFG_* 只在 params.rs 里作为默认值出现一次
                            let p = Params::defaults();
                            p.apply_to_attitude(&mut ctrl.att_ctrl);
                            uart_write_str(&mut *cli_tx, "\r\n[OK] PID gains reset (rate + angle)\r\n> ");
                        }
                        Some(CliCmd::Mode { rate }) => match rate {
                            None => uart_write_str(
                                &mut *cli_tx,
                                if ctrl.att_ctrl.mode() == pacer_core::attitude::AttMode::Rate {
                                    "\r\n[MODE] RATE\r\n> "
                                } else {
                                    "\r\n[MODE] ANGLE\r\n> "
                                },
                            ),
                            Some(true) => {
                                ctrl.att_ctrl.set_mode(pacer_core::attitude::AttMode::Rate);
                                uart_write_str(&mut *cli_tx, "\r\n[OK] mode=RATE\r\n> ");
                            }
                            Some(false) => {
                                ctrl.att_ctrl.set_mode(pacer_core::attitude::AttMode::Angle);
                                uart_write_str(&mut *cli_tx, "\r\n[OK] mode=ANGLE\r\n> ");
                            }
                        },
                        Some(CliCmd::Motor { ch, power }) => {
                            if let Some(ch) = ch {
                                // 单/全通道手动输出 (仅 Disarmed 下允许, 联调用)
                                if ctrl.flight.state == FlightState::Disarmed {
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
                                    uart_write_str(&mut *cli_tx, s.as_str());
                                } else {
                                    uart_write_str(&mut *cli_tx, "\r\n[ERR] motor test only when disarmed\r\n> ");
                                }
                            } else {
                                uart_write_str(&mut *cli_tx, "\r\nusage: motor <ch|-1> <0.0~1.0> | stop | arm | disarm\r\n> ");
                            }
                        }
                        Some(CliCmd::MotorStop) => {
                            esc_idle!(ch_fl, ch_fr, ch_rl, ch_rr);
                            uart_write_str(&mut *cli_tx, "\r\n[OK] motors stopped\r\n> ");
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
                                    uart_write_str(&mut *cli_tx, "\r\n[OK] armed\r\n> ");
                                }
                                ArmResult::Rejected(reason) => {
                                    let why = match reason {
                                        ArmRejectReason::NotDisarmed => "not disarmed",
                                        ArmRejectReason::ImuFault => "imu fault",
                                        ArmRejectReason::RemoteLost => "remote not connected",
                                        ArmRejectReason::BatteryCritical => "battery critical",
                                        ArmRejectReason::Tilted => "airframe not level",
                                    };
                                    let mut s = String::<64>::new();
                                    let _ = write!(s, "\r\n[ERR] arm rejected: {}\r\n> ", why);
                                    uart_write_str(&mut *cli_tx, s.as_str());
                                }
                            }
                        }
                        Some(CliCmd::MotorDisarm) => {
                            ctrl.flight.state = FlightState::Disarmed;
                            esc_idle!(ch_fl, ch_fr, ch_rl, ch_rr);
                            uart_write_str(&mut *cli_tx, "\r\n[OK] disarmed\r\n> ");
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
                            uart_write_str(&mut *cli_tx, s.as_str());
                        }
                        Some(CliCmd::Dump) => {
                            let a = ctrl.filter.attitude();
                            let stats = fsm.stats();
                            let mut s = String::<256>::new();
                            let _ = write!(
                                s,
                                "\r\n--- dump ---\r\n  state={} R={} P={} Y={}\r\n  imu={} bat={:.2}V\r\n  rc frames={} drops={} fresh={}\r\n  telem={}/{}Hz\r\n> ",
                                ctrl.flight.state as u8,
                                a.roll as i32, a.pitch as i32, a.yaw as i32,
                                imu_ok as u8, ctrl.battery_v,
                                stats.frame_count, stats.drop_count, stats.fresh as u8,
                                telem_enabled as u8, telem_hz
                            );
                            uart_write_str(&mut *cli_tx, s.as_str());
                        }
                        Some(CliCmd::Reboot) => {
                            uart_write_str(&mut *cli_tx, "\r\n[OK] rebooting...\r\n");
                            // SCI reset: 写 AIRCR (同 C NVIC_SystemReset)
                            cortex_m::peripheral::SCB::sys_reset();
                        }
                        Some(CliCmd::Scan) => {
                            // I2C 总线扫描: 0x08~0x77 逐地址探测
                            uart_write_str(&mut *cli_tx, "\r\nI2C scan 08-77:");
                            let bus = imu.i2c_mut();
                            let mut found = 0;
                            for a in 0x08u8..=0x77 {
                                if bus.probe(a).is_ok() {
                                    let mut s = String::<24>::new();
                                    let _ = write!(s, " 0x{:02x}", a);
                                    uart_write_str(&mut *cli_tx, s.as_str());
                                    found += 1;
                                }
                            }
                            let mut s = String::<48>::new();
                            let _ = write!(s, "\r\n  {} device(s)\r\n> ", found);
                            uart_write_str(&mut *cli_tx, s.as_str());
                        }
                        Some(CliCmd::Bias { sensor, axis, value }) => {
                            match (sensor, axis) {
                                (None, _) | (_, None) => {
                                    // 查询
                                    let g = imu.gyro_bias();
                                    let a = imu.accel_bias();
                                    let mut s = String::<160>::new();
                                    let _ = write!(
                                        s,
                                        "\r\nIMU bias:\r\n  gyro : x={:.3} y={:.3} z={:.3}\r\n  accel: x={:.3} y={:.3} z={:.3}\r\n> ",
                                        g.x, g.y, g.z, a.x, a.y, a.z
                                    );
                                    uart_write_str(&mut *cli_tx, s.as_str());
                                }
                                (Some(bs), Some(ax)) => {
                                    if ctrl.flight.state != FlightState::Disarmed {
                                        // 写 flash 期间控制环阻塞 ~1s, 仅地面允许
                                        uart_write_str(&mut *cli_tx, "\r\n[ERR] not disarmed\r\n> ");
                                    } else {
                                    let (label, cur) = match bs {
                                        BiasSensor::Gyro => ("gyro", imu.gyro_bias()),
                                        BiasSensor::Accel => ("accel", imu.accel_bias()),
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
                                    }
                                    // 立即持久化 (flash 坏/写失败只影响下次上电, 不影响本次)
                                    let rec = BiasRecord::new(imu.gyro_bias(), imu.accel_bias());
                                    let sv = bias_flash_save(bias_bank, *bias_off_ref, *bias_sec_ref, &rec).is_ok();
                                    let mut s = String::<80>::new();
                                    let _ = write!(s, "\r\n[OK] {} bias set{}\r\n> ", label,
                                        if sv { " (saved)" } else { " (flash save FAILED)" });
                                    uart_write_str(&mut *cli_tx, s.as_str());
                                    }
                                }
                            }
                        }
                        Some(CliCmd::Calib { sensor }) => {
                            if !imu_ok {
                                uart_write_str(&mut *cli_tx, "\r\n[ERR] no IMU\r\n> ");
                            } else if ctrl.flight.state != FlightState::Disarmed {
                                // 阻塞标定 + flash 擦除会把 400Hz 控制环冻结数秒, 仅地面允许
                                uart_write_str(&mut *cli_tx, "\r\n[ERR] not disarmed\r\n> ");
                            } else {
                                uart_write_str(&mut *cli_tx, "\r\n[...] calibrating, keep still (~2.5s)\r\n");
                                let r = match sensor {
                                    CalibSensor::Gyro => imu.calibrate_gyro(500, &mut *delay),
                                    CalibSensor::Accel => imu.calibrate_accel(500, &mut *delay),
                                };
                                match r {
                                    Ok(()) => {
                                        let rec = BiasRecord::new(imu.gyro_bias(), imu.accel_bias());
                                        let sv = bias_flash_save(bias_bank, *bias_off_ref, *bias_sec_ref, &rec).is_ok();
                                        let mut s = String::<80>::new();
                                        let _ = write!(s, "[OK] calibrated{}\r\n> ",
                                            if sv { " (saved)" } else { " (flash save FAILED)" });
                                        uart_write_str(&mut *cli_tx, s.as_str());
                                    }
                                    Err(_) => uart_write_str(&mut *cli_tx, "[ERR] calib failed (IMU read err)\r\n> "),
                                }
                            }
                        }
                        Some(CliCmd::Config { action }) => match action {
                            cli::ConfigAction::Show => {
                                let mut s = String::<256>::new();
                                let _ = write!(
                                    s,
                                    "\r\nConfig:\r\n  hover_thr={:.2}\r\n  max_tilt={:.1}\r\n  takeoff_thr={:.2}\r\n  land_rate={:.2}\r\n  mode={} imu={} bat={:.2}V\r\n> ",
                                    ctrl.mixer.cfg.throttle_hover,
                                    config::CFG_QUAD_MAX_TILT_EMERGENCY,
                                    config::CFG_TAKEOFF_THROTTLE,
                                    config::CFG_LANDING_DESCENT_RATE,
                                    if ctrl.att_ctrl.mode() == pacer_core::attitude::AttMode::Rate { "RATE" } else { "ANGLE" },
                                    imu_ok as u8,
                                    ctrl.battery_v
                                );
                                uart_write_str(&mut *cli_tx, s.as_str());
                            }
                            cli::ConfigAction::List => {
                                uart_write_str(&mut *cli_tx, "\r\nwritable: hover_thr max_tilt takeoff_thr land_rate\r\n> ");
                            }
                            cli::ConfigAction::Set(key, value) => {
                                let k = key.as_str();
                                if k == "hover_thr" {
                                    if (0.0..=1.0).contains(&value) {
                                        ctrl.mixer.cfg.throttle_hover = value;
                                        uart_write_str(&mut *cli_tx, "\r\n[OK] hover_thr set\r\n> ");
                                    } else {
                                        uart_write_str(&mut *cli_tx, "\r\n[ERR] hover_thr range 0.0~1.0\r\n> ");
                                    }
                                } else if k == "max_tilt" {
                                    if (5.0..=90.0).contains(&value) {
                                        ctrl.tilt_max = value;
                                        uart_write_str(&mut *cli_tx, "\r\n[OK] max_tilt set\r\n> ");
                                    } else {
                                        uart_write_str(&mut *cli_tx, "\r\n[ERR] max_tilt range 5~90 deg\r\n> ");
                                    }
                                } else if k == "takeoff_thr" || k == "land_rate" {
                                    uart_write_str(&mut *cli_tx, "\r\n[ERR] read-only for now (const cfg)\r\n> ");
                                } else {
                                    uart_write_str(&mut *cli_tx, "\r\n[ERR] unknown key (try 'config list')\r\n> ");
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
                            uart_write_str(&mut *cli_tx, s.as_str());
                        }
                        Some(CliCmd::Unknown(name)) => {
                            let mut s = String::<48>::new();
                            let _ = write!(s, "\r\n? unknown: {}\r\n> ", name.as_str());
                            uart_write_str(&mut *cli_tx, s.as_str());
                        }
                        Some(CliCmd::Mem) => {
                            uart_write_str(&mut *cli_tx, "\r\nmem: n/a (no-malloc)\r\n> ");
                        }
                        None => uart_write_str(&mut *cli_tx, "?\r\n> "),
                    }
        } else if (b == b'\r' || b == b'\n') && cli_line.is_empty() {
            uart_write_str(&mut *cli_tx, "> ");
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
                // 只刷新新鲜度观测时间戳，不影响 remote_valid / 丢控行为。
                let t_ms = config::ticks_to_ms(tick);
                fsm.freshness().note_legal_frame(t_ms);
            }
        }
        if cmd_parser.push_byte(b).is_some() {
            uart_write_str(&mut *cli_tx, "[RC] cmd frame received\r\n> ");
        }
    }

    /* --- IMU 读取 (400Hz) --- */
    let mut sample: Option<pacer_core::imu_types::ImuSample> = None;
    if imu_ok {
        let mut s = pacer_core::imu_types::ImuSample::default();
        match imu.read(&mut s) {
            Ok(()) => sample = Some(s),
            Err(_) => {
                imu_err_count += 1;
                if imu_err_count % config::CFG_IMU_SAMPLE_HZ as u32 == 1 {
                    uart_write_str(&mut *cli_tx, "PACER IMU READ ERR\r\n");
                }
            }
        }
    }

    /* --- 电池 (10Hz 节流) --- */
    let mut bat_raw: Option<u16> = None;
    if tick % (config::CFG_CONTROL_HZ / config::CFG_BATTERY_SAMPLE_HZ) == 0 {
        if let Ok(raw) = <adc::Adc<_, adc::Enabled> as embedded_hal::adc::OneShot<
            stm32h7xx_hal::device::ADC1,
            u32,
            _,
        >>::read(&mut *adc, &mut *bat_pin)
        {
            bat_raw = Some(raw as u16);
        }
    }

    /* --- 遥测流发送 (USART1, MAVLink v2 common dialect) ---
     * 心跳恒 1Hz；ATTITUDE + SYS_STATUS 随 telem_hz（telem on 时） */
    // --- HEARTBEAT @1Hz ---
    let hb_last_tick_local = *hb_last_tick;
    let hb_elapsed = tick.wrapping_sub(hb_last_tick_local);
    if hb_elapsed >= config::CFG_CONTROL_HZ as u32 {
        *hb_last_tick = tick;
            let armed = ctrl.flight.state == FlightState::Armed
                || ctrl.flight.state == FlightState::Flying;
            let flying = ctrl.flight.state == FlightState::Flying;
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
            mav_serialize_send(mav_raw, mav_hdr, &hb, &mut *cli_tx);
        }

        // --- ATTITUDE + SYS_STATUS @telem_hz ---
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
                    armed: ctrl.flight.state == FlightState::Armed || ctrl.flight.state == FlightState::Flying,
                    flying: ctrl.flight.state == FlightState::Flying,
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
                mav_serialize_send(mav_raw, mav_hdr, &att_msg, &mut *cli_tx);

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
                mav_serialize_send(mav_raw, mav_hdr, &st_msg, &mut *cli_tx);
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
        let mut s = String::<160>::new();
        let _ = write!(
            s,
            "[STATUS] t={} R={} P={} Y={} imu={} bat={:.2}V {} rc={} drops={} fresh={}\r\n",
            tick / STATUS_EVERY,
            att.roll as i32,
            att.pitch as i32,
            att.yaw as i32,
            imu_ok as u8,
            ctrl.battery_v,
            st_str,
            stats.frame_count,
            stats.drop_count,
            stats.fresh as u8
        );
        uart_write_str(&mut *cli_tx, s.as_str());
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
        // issue #8：推进共享新鲜度观测时刻（400Hz tick → 毫秒，
        // 用 pacer-core config::ticks_to_ms，与仿真同换算语义）。
        // 只更新 fresh 观测位，不进入 remote_valid，不影响丢控行为。
        let t_ms = config::ticks_to_ms(tick);
        let _ = fsm.freshness().on_tick(t_ms);
        let rc = fsm.cmd();
        let out = ctrl.step(
            TickInput {
                sample,
                rc: pacer_core::flight::RemoteCmd {
                    throttle: rc.throttle,
                    roll: rc.roll,
                    pitch: rc.pitch,
                    yaw: rc.yaw,
                },
                remote_valid: rc.valid,
                battery_raw: bat_raw,
                // 还没装 ToF：定高逻辑已就绪，传感器接上后把这里换成实测值即可
                tof_mm: None,
                // 还没有 GPS/光流：位置环逻辑已就绪（#17），定位源接上后
                // 把这里换成实测 PosVel 即可
                pos: None,
            },
            CONTROL_DT,
        );
        esc_set!(ch_fl, ch_fr, ch_rl, ch_rr, &out.motors);
    }

        // ---- 标量状态写回 (下一次中断仍要延续) ----
        *tick_ref = tick;
        *status_count_ref = status_count;
        *imu_err_count_ref = imu_err_count;
        *telem_enabled_ref = telem_enabled;
        *telem_hz_ref = telem_hz;
        *telem_last_tick_ref = telem_last_tick;
    }
}
