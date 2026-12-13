#![no_std]
#![no_main]

use core::fmt::Write;
use core::panic::PanicInfo;
use cortex_m_rt::entry;
use stm32h7xx_hal::{pac, prelude::*, serial::Serial};

#[panic_handler]
fn panic(_info: &PanicInfo) -> ! {
    loop {}
}


#[entry]
fn main() -> ! {
    let dp = pac::Peripherals::take().unwrap();
    let cp = cortex_m::Peripherals::take().unwrap();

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
    let mut serial: Serial<_> = dp
        .USART1
        .serial((tx, rx), 115200.bps(), ccdr.peripheral.USART1, &ccdr.clocks)
        .unwrap();

    // SysTick 时钟源为内核时钟 c_ck（=sys_d1cpre_ck）。未显式设置 hclk 时,
    // HAL 默认 HCLK = c_ck/2; 若错传 hclk().raw()，延时会偏短一半（实测 1000ms -> ~500ms）。
    let mut delay = cortex_m::delay::Delay::new(cp.SYST, ccdr.clocks.c_ck().raw());
    let mut counter: u32 = 0;
    let mut line = heapless::String::<128>::new();
    loop {
        line.clear();
        writeln!(line, "PACER TEST LOG {}: H743 USART1 115200", counter).unwrap();
        for byte in line.as_bytes() {
            nb::block!(serial.write(*byte)).unwrap();
        }
        counter += 1;
        delay.delay_ms(1000u32);
    }
}
