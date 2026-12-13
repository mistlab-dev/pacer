//! 最小 HAL USART1 启动诊断（隔离 bin）。
//!
//! 复用 swd_log_test.rs 已走通的最小初始化顺序：
//!   PWR freeze → 256MHz PLL → PA9/PA10 AF7 → USART1 115200 8N1 → 循环发送。
//! 不启动 IWDG，不初始化 USART3/I2C/IMU/FLASH/TIM/ADC/RTIC。
//! 仅用于验证正式 main.rs 最早日志点能否在最小 USART1 就绪后出字节。

#![no_std]
#![no_main]

use cortex_m_rt::entry;
use stm32h7xx_hal::{pac, prelude::*};

#[panic_handler]
fn diag_panic(_info: &core::panic::PanicInfo) -> ! {
    loop {}
}

#[entry]
fn main() -> ! {
    let dp = pac::Peripherals::take().unwrap();
    let _cp = cortex_m::Peripherals::take().unwrap();

    let pwr = dp.PWR.constrain();
    let _vos = pwr.freeze();
    let ccdr = dp
        .RCC
        .constrain()
        .sysclk(256.MHz())
        .pclk1(64.MHz())
        .pclk2(64.MHz())
        .freeze(_vos, &dp.SYSCFG);

    let gpioa = dp.GPIOA.split(ccdr.peripheral.GPIOA);
    let tx = gpioa.pa9.into_alternate::<7>();
    let rx = gpioa.pa10.into_alternate::<7>();
    let mut serial: stm32h7xx_hal::serial::Serial<_> = dp
        .USART1
        .serial((tx, rx), 115_200.bps(), ccdr.peripheral.USART1, &ccdr.clocks)
        .unwrap();

    let banner: &[u8] = b"PACER RAW BOOT: H743 USART1 115200 8N1\r\n";
    for byte in banner {
        nb::block!(serial.write(*byte)).unwrap();
    }
    // 整行发完即停：不启动 IWDG，不做后续外设初始化。
    loop {}
}
