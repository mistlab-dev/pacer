//! 严格阶段隔离诊断镜像（diag_chain）。
//!
//! 顺序与共识一致：
//!   1. 最小硬件准备（与已验证出 40 字节的 diag_raw 完全相同）：
//!      PWR freeze → 256MHz PLL → GPIOA → PA9/PA10 AF7 → USART1 115200 8N1。
//!   2. 完整发出首行 `PACER BOOT` 并 flush 后，才开始其余 init。
//!   3. 首行之前不启动 IWDG、不拆分其他 GPIO、不做任何业务外设初始化。
//!   4. BOOT 之后按 main.rs 真实顺序复刻前置步骤并打阶段标记；不启动 IWDG。
//!
//! 仅用于定位正式链在首行之后卡在哪个前置步骤；不改动 main.rs 正式逻辑。

#![no_std]
#![no_main]

use core::fmt::Write;
use core::panic::PanicInfo;
use cortex_m::peripheral::SCB;
use cortex_m_rt::entry;
use heapless::String;
use stm32h7xx_hal::{
    adc,
    delay::Delay,
    pac,
    prelude::*,
    serial::Tx,
    stm32::USART1,
    time::Hertz,
};

struct EarlyUart {
    tx: Tx<USART1>,
}

impl EarlyUart {
    /// 与 diag_raw 完全相同的最小 USART1 bring-up（首行日志前唯一的硬件准备）。
    fn init() -> Self {
        let dp = unsafe { pac::Peripherals::steal() };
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
            .serial((tx, rx), 115_200.Hz(), ccdr.peripheral.USART1, &ccdr.clocks)
            .unwrap();
        let (tx, _) = serial.split();
        Self { tx }
    }

    fn puts(&mut self, s: &str) {
        for b in s.bytes() {
            while !self.tx.is_txe() {}
            self.tx.write(b).ok();
        }
        // 普通阶段日志只压入发送寄存器，不阻塞整帧发完，继续后续初始化。
    }

    fn flush_blocking(&mut self) {
        // 等待发送完成（TC），panic/HF 入口 flush 到 TC 再输出故障信息
        while unsafe { (*USART1::ptr()).isr.read().tc().bit_is_clear() } {}
    }

    fn hex(&mut self, value: u32) {
        let mut s = String::<16>::new();
        write!(s, "0x{:08X}\r\n", value).ok();
        self.puts(&s);
    }
}

/// `#[used]` 强制保留 init 阶段 / panic / HardFault 字符串，
/// 防止链接期把独立字面量所在的 rodata 段回收。
#[used]
static DIAG_MARKERS: [&str; 11] = [
    "PACER BOOT\r\n",
    "STAGE0: DWT+DBGMCU OK\r\n",
    "STAGE-gpio: GPIO B/D/E + LED OK\r\n",
    "STAGE1: USART3 OK\r\n",
    "STAGE2: I2C1 OPEN\r\n",
    "STAGE3: FLASH split OK\r\n",
    "STAGE4: TIM1 PWM OK\r\n",
    "STAGE5: ADC1 OK\r\n",
    "STAGE6: TIM2/RTIC READY\r\n",
    "PACER PANIC\r\n",
    "HARD FAULT\r\n",
];

#[panic_handler]
fn panic(info: &PanicInfo) -> ! {
    let mut uart = EarlyUart::init();
    uart.flush_blocking();
    uart.puts("PACER PANIC\r\n");
    if let Some(loc) = info.location() {
        let mut s = String::<128>::new();
        write!(
            s,
            "{}:{}:{}]\r\n",
            loc.file(),
            loc.line(),
            loc.column()
        )
        .ok();
        uart.puts(&s);
    }
    uart.flush_blocking();
    loop {}
}

#[cortex_m_rt::exception]
unsafe fn HardFault(_ef: &cortex_m_rt::ExceptionFrame) -> ! {
    let mut uart = EarlyUart::init();
    uart.flush_blocking();
    uart.puts("HARD FAULT\r\nHFSR=");
    uart.hex(unsafe { (*SCB::PTR).hfsr.read() });
    uart.puts("CFSR=");
    uart.hex(unsafe { (*SCB::PTR).cfsr.read() });
    uart.puts("BFAR=");
    uart.hex(unsafe { (*SCB::PTR).bfar.read() });
    uart.flush_blocking();
    loop {}
}

#[entry]
fn main() -> ! {
    let dp = unsafe { pac::Peripherals::steal() };
    let mut cp = cortex_m::peripheral::Peripherals::take().unwrap();

    // ---- 1. 最小硬件准备（与 diag_raw 一致），首行之前不做其他业务 init ----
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
    let tx1 = gpioa.pa9.into_alternate::<7>();
    let rx1 = gpioa.pa10.into_alternate::<7>();
    let usart1 = dp
        .USART1
        .serial((tx1, rx1), 115_200.Hz(), ccdr.peripheral.USART1, &ccdr.clocks)
        .unwrap();
    let (uart_tx, _) = usart1.split();
    let mut uart = EarlyUart { tx: uart_tx };

    // ---- 2. 完整首行 PACER BOOT 发出并 flush（此前无 IWDG / 无其他外设） ----
    uart.puts("PACER BOOT\r\n");

    // ---- 3. BOOT 之后：复刻 main.rs 真实前置步骤，逐步打标记（全程不启动 IWDG） ----

    // STAGE0: DWT 周期计数 + DBGMCU 冻结看门狗（main.rs init 417-430）
    let mut dcb = cp.DCB;
    dcb.enable_trace();
    cp.DWT.enable_cycle_counter();
    dp.DBGMCU
        .apb4fz1
        .modify(|_, w| w.dbg_iwdg1().set_bit());
    uart.puts("STAGE0: DWT+DBGMCU OK\r\n");

    // STAGE-gpio: 拆分 GPIOB/D/E/G，LED PG7 拉低（main.rs init）
    let gpiob = dp.GPIOB.split(ccdr.peripheral.GPIOB);
    let gpiod = dp.GPIOD.split(ccdr.peripheral.GPIOD);
    let gpioe = dp.GPIOE.split(ccdr.peripheral.GPIOE);
    let gpiog = dp.GPIOG.split(ccdr.peripheral.GPIOG);
    let mut led = gpiog.pg7.into_push_pull_output();
    led.set_low();
    uart.puts("STAGE-gpio: GPIO B/D/E/G + LED OK\r\n");

    // STAGE1: USART3 PD8/PD9 @115200（main.rs init 466-477）
    let tx3 = gpiod.pd8.into_alternate::<7>();
    let rx3 = gpiod.pd9.into_alternate::<7>();
    let usart3 = dp
        .USART3
        .serial((tx3, rx3), 115_200.Hz(), ccdr.peripheral.USART3, &ccdr.clocks)
        .unwrap();
    let (_remote_tx, _remote_rx) = usart3.split();
    uart.puts("STAGE1: USART3 OK\r\n");

    // STAGE2: I2C1 PB6/PB7 @400kHz（main.rs init 481-488）
    let scl = gpiob.pb6.into_alternate::<4>().set_open_drain();
    let sda = gpiob.pb7.into_alternate::<4>().set_open_drain();
    let _i2c1 = dp
        .I2C1
        .i2c((scl, sda), 400.kHz(), ccdr.peripheral.I2C1, &ccdr.clocks);
    uart.puts("STAGE2: I2C1 OPEN\r\n");

    // STAGE3: FLASH split（main.rs init 496-500）
    let (_bank1, _bank2) = dp.FLASH.split();
    uart.puts("STAGE3: FLASH split OK\r\n");

    // STAGE4: TIM1 PWM 50Hz（main.rs init 528-544）
    let pwm_pins = (
        gpioa.pa8.into_alternate::<1>(),
        gpioe.pe11.into_alternate::<1>(),
        gpioe.pe13.into_alternate::<1>(),
        gpioe.pe14.into_alternate::<1>(),
    );
    let (mut ch_fl, mut ch_fr, mut ch_rl, mut ch_rr) =
        dp.TIM1.pwm(pwm_pins, 50.Hz(), ccdr.peripheral.TIM1, &ccdr.clocks);
    let duty_min = ch_fl.get_max_duty() / 20;
    ch_fl.set_duty(duty_min);
    ch_fr.set_duty(duty_min);
    ch_rl.set_duty(duty_min);
    ch_rr.set_duty(duty_min);
    ch_fl.enable();
    ch_fr.enable();
    ch_rl.enable();
    ch_rr.enable();
    uart.puts("STAGE4: TIM1 PWM OK\r\n");

    // STAGE5: ADC1 PB1/ADC1_IN5（main.rs init）
    let _bat_pin = gpiob.pb1.into_analog();
    let mut delay = Delay::new(cp.SYST, ccdr.clocks);
    // ADC 内核时钟默认 mux=PLL2P，本工程未使能 PLL2_P；切到 PER(HSI)，
    // 否则 HAL 在内核时钟检查 pll2_p_ck().expect 处 panic（adc.rs:401）。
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
    uart.puts("STAGE5: ADC1 OK\r\n");

    // STAGE6: TIM2 400Hz tick（main.rs init 584-589）
    let mut tim2 = dp.TIM2.tick_timer(400.Hz(), ccdr.peripheral.TIM2, &ccdr.clocks);
    tim2.listen(stm32h7xx_hal::timer::Event::TimeOut);
    uart.puts("STAGE6: TIM2/RTIC READY\r\n");

    uart.puts("DIAG ALL STAGES OK\r\n");
    loop {}
}
