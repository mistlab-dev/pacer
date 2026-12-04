//! PACER v4.0 飞控固件 — Rust + stm32h7xx-hal (embedded-hal)
//!
//! 替代 C 版 FreeRTOS 固件 (STM32H743, 256MHz HSI+PLL)。
//! 阶段四: TIM1 四通道 ESC PWM (PA8/PE11/PE13/PE14, 50Hz, 1000-2000μs)
//!         + ADC1 电池采样 (PA5, 分压 0.2326) + 周期状态上报。
//! 安全: 上电所有 PWM 通道 1000μs (最低)，解锁逻辑阶段六接入前不输出功率。
//!
//! 后续 (阶段五~六): USART3 遥控 → RTIC 三任务闭环。
//! 算法层在 pacer-core (42 项单测通过)，与 C 版逐行对照。

#![no_std]
#![no_main]

use core::fmt::Write as _;
use cortex_m_rt::entry;
use heapless::String;
use pacer_core::battery::{voltage_to_status, BatteryFilter, BatteryStatus};
use pacer_core::icm20948::{DelayUs, I2cDev, Icm20948, ICM20948_ID};
use pacer_core::motor::power_to_pulse;
use panic_halt as _;
use stm32h7xx_hal::{
    adc,
    gpio::*,
    i2c::I2c,
    pac,
    prelude::*,
    pwr::PwrExt,
    serial::{config::Config, Serial},
    time::Hertz,
};

const DEBUG_UART_BAUD: u32 = 115_200; // CFG_DEBUG_UART_BAUD
const IMU_ADDR: u8 = 0x68; // CFG_IMU_I2C_ADDR
/// ESC PWM 50Hz (CFG_ESC_PWM_FREQ_HZ)
const ESC_PWM_HZ: u32 = 50;
/// 状态上报周期 (loop ~1s/tick)
const STATUS_PERIOD_TICKS: u32 = 5;

/// delay 实现 (DWT 忙等, 精确微秒)
struct BusyDelay {
    ticks_per_us: u32,
}

impl stm32h7xx_hal::hal::blocking::delay::DelayUs<u8> for BusyDelay {
    fn delay_us(&mut self, us: u8) {
        DelayUs::delay_us(self, us as u32)
    }
}

impl DelayUs for BusyDelay {
    fn delay_us(&mut self, us: u32) {
        let ticks = us * self.ticks_per_us;
        let start = cortex_m::peripheral::DWT::cycle_count();
        while cortex_m::peripheral::DWT::cycle_count().wrapping_sub(start) < ticks {}
    }
}

fn uart_write_str(tx: &mut impl embedded_hal::serial::Write<u8>, s: &str) {
    for b in s.bytes() {
        let _ = nb::block!(tx.write(b));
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

#[entry]
fn main() -> ! {
    let dp = pac::Peripherals::take().unwrap();
    let mut cp = cortex_m::Peripherals::take().unwrap();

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

    // ---- GPIO ----
    let gpiob = dp.GPIOB.split(ccdr.peripheral.GPIOB);
    let gpioa = dp.GPIOA.split(ccdr.peripheral.GPIOA);
    let gpioe = dp.GPIOE.split(ccdr.peripheral.GPIOE);

    // LED: PE1
    let mut led = gpioe.pe1.into_push_pull_output();
    led.set_low();

    // ---- USART1: PA9/PA10 @115200 ----
    let tx1 = gpioa.pa9.into_alternate::<7>();
    let rx1 = gpioa.pa10.into_alternate::<7>();
    let mut usart1: Serial<_> = dp.USART1.serial(
        (tx1, rx1),
        DEBUG_UART_BAUD.Hz(),
        ccdr.peripheral.USART1,
        &ccdr.clocks,
    )
    .unwrap();
    let (mut tx, _rx) = usart1.split();

    uart_write_str(&mut tx, "\r\n=== PACER v4.0-rs stage4 (STM32H743, Rust) ===\r\nPACER INIT START\r\n");

    // ---- I2C1: PB6/PB7 @400kHz + ICM20948 ----
    let scl = gpiob.pb6.into_alternate::<4>().set_open_drain();
    let sda = gpiob.pb7.into_alternate::<4>().set_open_drain();
    let i2c = dp.I2C1.i2c(
        (scl, sda),
        400.kHz(),
        ccdr.peripheral.I2C1,
        &ccdr.clocks,
    );

    let mut hal_i2c = HalI2c(i2c);
    let mut imu = Icm20948::new(hal_i2c, IMU_ADDR);
    let imu_ok = imu.init(&mut delay, 400, 8, 1000).is_ok();
    if imu_ok {
        let mut s = String::<48>::new();
        let _ = write!(s, "PACER IMU OK (0x{:02X})\r\n", ICM20948_ID);
        uart_write_str(&mut tx, s.as_str());
    } else {
        uart_write_str(&mut tx, "PACER NO IMU\r\n");
    }

    // ---- TIM1 PWM: PA8(CH1=FL)/PE11(CH2=FR)/PE13(CH3=RL)/PE14(CH4=RR), 50Hz ----
    let pwm_pins = (
        gpioa.pa8.into_alternate::<1>(),
        gpioe.pe11.into_alternate::<1>(),
        gpioe.pe13.into_alternate::<1>(),
        gpioe.pe14.into_alternate::<1>(),
    );
    let (mut ch_fl, mut ch_fr, mut ch_rl, mut ch_rr) =
        dp.TIM1.pwm(pwm_pins, ESC_PWM_HZ.Hz(), ccdr.peripheral.TIM1, &ccdr.clocks);

    let max_duty = ch_fl.get_max_duty();
    // 50Hz @ hal 自动分频, max_duty 对应 20ms 周期
    // 1000μs 脉宽 → duty = max_duty * 1000/20000 = max_duty/20 (ESC 停止)
    let duty_min = max_duty / 20;
    ch_fl.set_duty(duty_min);
    ch_fr.set_duty(duty_min);
    ch_rl.set_duty(duty_min);
    ch_rr.set_duty(duty_min);
    // 联调阶段: 输出使能但锁死 1000μs (同 C 版 motor_init 行为)
    ch_fl.enable();
    ch_fr.enable();
    ch_rl.enable();
    ch_rr.enable();
    // MOE (TIM1 高级定时器主输出使能) — hal pwm() 已处理
    uart_write_str(&mut tx, "PACER PWM ENABLED (1000us idle)\r\n");

    // ---- ADC1 电池: PA5, 12-bit ----
    let mut bat_pin = gpioa.pa5.into_analog();
    let adc_cal = dp.ADC1.adc(
        ccdr.clocks.per_ck().unwrap_or(Hertz::MHz(25)),
        &mut delay,
        ccdr.peripheral.ADC12,
        &ccdr.clocks,
    );
    let mut adc = adc_cal.enable();
    adc.set_resolution(adc::Resolution::TwelveBit);
    adc.set_sample_time(adc::AdcSampleTime::T_64);

    let mut bat_filter = BatteryFilter::new();
    let mut heartbeat: u32 = 0;

    // ---- 主循环 (阶段六改 RTIC 三任务) ----
    loop {
        heartbeat = heartbeat.wrapping_add(1);

        // 电池采样
        if let Ok(raw) = <adc::Adc<_, adc::Enabled> as embedded_hal::adc::OneShot<stm32h7xx_hal::device::ADC1, u32, _>>::read(&mut adc, &mut bat_pin) {
            let raw = raw as u16; // u32 → u16
            let v = bat_filter.push(raw);
            if heartbeat % STATUS_PERIOD_TICKS == 0 {
                let st = voltage_to_status(v);
                let st_str = match st {
                    BatteryStatus::Ok => "OK",
                    BatteryStatus::Warning => "WARN",
                    BatteryStatus::Critical => "CRIT",
                };
                let mut s = String::<96>::new();
                let _ = write!(
                    s,
                    "[STATUS] t={} raw={} bat={:.2}V {}\r\n",
                    heartbeat, raw, v, st_str
                );
                uart_write_str(&mut tx, s.as_str());
            }
        }

        // PWM 锁死 1000μs; power_to_pulse 映射逻辑在 pacer-core 单测验证
        let _ = power_to_pulse(0.0);

        // LED 慢闪
        if heartbeat % 2 == 0 {
            led.set_high();
        } else {
            led.set_low();
        }

        DelayUs::delay_us(&mut delay, 1_000_000);
    }
}
