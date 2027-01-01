//! Early USART1 panic / HardFault diagnostics + init-stage probe for PACER.
//!
//! PA9 = USART1_TX, PA10 = USART1_RX, 115200 8N1.
//! This is intentionally a separate diagnostic binary: it replaces panic-halt only
//! here, preserves the flight-control main.rs, and writes fault evidence before
//! resetting through the existing IWDG path.
//!
//! The stage mirrors main.rs `#[init]` in the same peripheral order. Each stage
//! prints a marker after the corresponding HAL setup succeeds. If the real board
//! stops after marker N, the formal firmware's silent stop point is the next
//! peripheral (or RTIC startup before stage 0). Panic / HardFault handlers dump
//! the panic location and fault registers over the same UART.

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
    pac::Peripherals,
    prelude::*,
    serial::Tx,
    stm32::USART1,
    time::Hertz,
};

struct EarlyUart {
    tx: Tx<USART1>,
}

impl EarlyUart {
    fn init() -> Self {
        let dp = unsafe { Peripherals::steal() };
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
        while !self.tx.is_txe() {}
    }

    fn hex(&mut self, value: u32) {
        let mut s = String::<16>::new();
        write!(s, "0x{:08X}\r\n", value).ok();
        self.puts(&s);
    }
}

#[panic_handler]
fn panic(info: &PanicInfo) -> ! {
    let mut uart = EarlyUart::init();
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
    loop {}
}

#[cortex_m_rt::exception]
unsafe fn HardFault(_ef: &cortex_m_rt::ExceptionFrame) -> ! {
    let mut uart = EarlyUart::init();
    uart.puts("HARD FAULT\r\nHFSR=");
    uart.hex(unsafe { (*SCB::PTR).hfsr.read() });
    uart.puts("CFSR=");
    uart.hex(unsafe { (*SCB::PTR).cfsr.read() });
    uart.puts("BFAR=");
    uart.hex(unsafe { (*SCB::PTR).bfar.read() });
    loop {}
}

#[entry]
fn main() -> ! {
    let dp = unsafe { Peripherals::steal() };
    let cp = cortex_m::peripheral::Peripherals::take().unwrap();

    // ---- 电源 + 时钟: HSI → PLL → 256MHz (mirror main.rs init 314-323) ----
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
    let gpiob = dp.GPIOB.split(ccdr.peripheral.GPIOB);
    let gpiod = dp.GPIOD.split(ccdr.peripheral.GPIOD);
    let gpioe = dp.GPIOE.split(ccdr.peripheral.GPIOE);

    // ---- USART1: PA9/PA10 @115200 (mirror main.rs init 351-363) ----
    let tx1 = gpioa.pa9.into_alternate::<7>();
    let rx1 = gpioa.pa10.into_alternate::<7>();
    let usart1 = dp
        .USART1
        .serial((tx1, rx1), 115_200.Hz(), ccdr.peripheral.USART1, &ccdr.clocks)
        .unwrap();
    let (uart_tx, _) = usart1.split();
    let mut uart = EarlyUart { tx: uart_tx };

    uart.puts("\r\nPACER DIAG BOOT\r\n");
    uart.puts("DIAG STAGE 0: clock + USART1 OK\r\n");

    // ---- Stage 1: USART3 PD8/PD9 @115200 (mirror main.rs init 370-382) ----
    let tx3 = gpiod.pd8.into_alternate::<7>();
    let rx3 = gpiod.pd9.into_alternate::<7>();
    let usart3 = dp
        .USART3
        .serial((tx3, rx3), 115_200.Hz(), ccdr.peripheral.USART3, &ccdr.clocks)
        .unwrap();
    let (_remote_tx, _remote_rx) = usart3.split();
    uart.puts("DIAG STAGE 1: USART3 OK\r\n");

    // ---- Stage 2: I2C1 PB6/PB7 @400kHz (mirror main.rs init 385-392) ----
    let scl = gpiob.pb6.into_alternate::<4>().set_open_drain();
    let sda = gpiob.pb7.into_alternate::<4>().set_open_drain();
    let _i2c1 = dp
        .I2C1
        .i2c((scl, sda), 400.kHz(), ccdr.peripheral.I2C1, &ccdr.clocks);
    uart.puts("DIAG STAGE 2: I2C1 OK\r\n");

    // ---- Stage 3: FLASH split (mirror main.rs init 397-401) ----
    let (_bank1, _bank2) = dp.FLASH.split();
    uart.puts("DIAG STAGE 3: FLASH OK\r\n");

    // ---- Stage 4: TIM1 PWM 50Hz (mirror main.rs init 428-444) ----
    let pwm_pins = (
        gpioa.pa8.into_alternate::<1>(),
        gpioe.pe11.into_alternate::<1>(),
        gpioe.pe13.into_alternate::<1>(),
        gpioe.pe14.into_alternate::<1>(),
    );
    let (mut ch_fl, mut ch_fr, mut ch_rl, mut ch_rr) =
        dp.TIM1.pwm(pwm_pins, 50.Hz(), ccdr.peripheral.TIM1, &ccdr.clocks);
    let duty_min = ch_fl.get_max_duty() / 20; // 1000μs
    ch_fl.set_duty(duty_min);
    ch_fr.set_duty(duty_min);
    ch_rl.set_duty(duty_min);
    ch_rr.set_duty(duty_min);
    ch_fl.enable();
    ch_fr.enable();
    ch_rl.enable();
    ch_rr.enable();
    uart.puts("DIAG STAGE 4: TIM1 PWM OK\r\n");

    // ---- Stage 5: ADC1 PB1/ADC1_IN5 (mirror main.rs init) ----
    let _bat_pin = gpiob.pb1.into_analog();
    let mut delay = Delay::new(cp.SYST, ccdr.clocks);
    let adc_cal = dp.ADC1.adc(
        ccdr.clocks.per_ck().unwrap_or(Hertz::MHz(25)),
        &mut delay,
        ccdr.peripheral.ADC12,
        &ccdr.clocks,
    );
    let mut adc = adc_cal.enable();
    adc.set_resolution(adc::Resolution::TwelveBit);
    adc.set_sample_time(adc::AdcSampleTime::T_64);
    uart.puts("DIAG STAGE 5: ADC1 OK\r\n");

    // ---- Stage 6: TIM2 400Hz tick (mirror main.rs init 483-488) ----
    let mut tim2 = dp.TIM2.tick_timer(400.Hz(), ccdr.peripheral.TIM2, &ccdr.clocks);
    tim2.listen(stm32h7xx_hal::timer::Event::TimeOut);
    uart.puts("DIAG STAGE 6: TIM2 OK\r\n");

    uart.puts("DIAG ALL STAGES OK; triggering deliberate panic\r\n");
    panic!("deliberate diagnostic panic");
}
