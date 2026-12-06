//! 编译期验证：RTIC 2 + stm32h7xx-hal 0.16 + TIM2 400 Hz 硬件任务能否一起工作。
//! 只用于 `cargo build --example rtic_smoke`，不参与固件产物。

#![no_std]
#![no_main]

use panic_halt as _;

#[rtic::app(device = stm32h7xx_hal::pac, peripherals = true)]
mod app {
    use stm32h7xx_hal::{pac, prelude::*, timer::Timer};

    #[shared]
    struct Shared {}

    #[local]
    struct Local {
        tim2: Timer<pac::TIM2>,
        n: u32,
    }

    #[init]
    fn init(cx: init::Context) -> (Shared, Local) {
        let dp = cx.device;
        let pwr = dp.PWR.constrain();
        let vos = pwr.freeze();
        let ccdr = dp
            .RCC
            .constrain()
            .sysclk(256.MHz())
            .pclk1(64.MHz())
            .pclk2(64.MHz())
            .freeze(vos, &dp.SYSCFG);

        let mut tim2 = dp.TIM2.timer(400.Hz(), ccdr.peripheral.TIM2, &ccdr.clocks);
        tim2.listen(stm32h7xx_hal::timer::Event::TimeOut);
        unsafe { pac::NVIC::unmask(pac::Interrupt::TIM2) };

        (Shared {}, Local { tim2, n: 0 })
    }

    /// 400 Hz 控制节拍：TIM2 更新中断触发
    #[task(binds = TIM2, local = [tim2, n], priority = 8)]
    fn ctrl(cx: ctrl::Context) {
        cx.local.tim2.clear_irq();
        *cx.local.n = cx.local.n.wrapping_add(1);
    }
}