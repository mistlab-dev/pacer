//! PACER v4.0 飞控固件 — Rust + stm32h7xx-hal (embedded-hal)
//!
//! 替代 C 版 FreeRTOS 固件 (STM32H743, 256MHz HSI+PLL)。
//! 阶段一骨架: 时钟 256MHz + PE1 LED 心跳 + IWDG 500ms (对应 C 版行为)。
//!
//! 任务规划 (对应 C 版 FreeRTOS 三任务, 后续接入):
//!   ctrl (400Hz) — IMU 读取 + 姿态控制 + 电机输出
//!   rx  (200Hz)  — 遥控接收解析 + 解锁/上锁/起飞/降落逻辑
//!   telem (1Hz)  — 调试遥测输出 + LED + 电池
//!
//! 算法层在 pacer-core (25 项单测通过)，与 C 版逐行对照。

#![no_std]
#![no_main]

use panic_halt as _;

use cortex_m_rt::entry;
use stm32h7xx_hal::{
    independent_watchdog::IndependentWatchdog, pac, prelude::*, pwr::PwrExt, time::Hertz,
};

/// USART1 @115200 (对应 CFG_DEBUG_UART_BAUD)
const CFG_DEBUG_UART_BAUD: u32 = 115_200;

/// IWDG 500ms (对应 CFG_WATCHDOG_TIMEOUT_MS)
const WATCHDOG_TIMEOUT_MS: u32 = 500;

#[entry]
fn main() -> ! {
    let dp = pac::Peripherals::take().unwrap();
    let cp = cortex_m::Peripherals::take().unwrap();

    // ---------------------------------------------------------
    // 电源 + 时钟: HSI 64MHz → PLL → 256MHz (对应 C 版 SYS_CLOCK_HZ)
    // ---------------------------------------------------------
    let pwr = dp.PWR.constrain();
    let vos = pwr.freeze();
    let ccdr = dp
        .RCC
        .constrain()
        .sysclk(256.MHz())
        .pclk1(64.MHz())
        .pclk2(64.MHz())
        .freeze(vos, &dp.SYSCFG);

    // ---------------------------------------------------------
    // LED: PE1 推挽输出 (CFG_LED_PIN = 65 = port E pin 1)
    // ---------------------------------------------------------
    let gpioe = dp.GPIOE.split(ccdr.peripheral.GPIOE);
    let mut led = gpioe.pe1.into_push_pull_output();
    led.set_low();

    // ---------------------------------------------------------
    // IWDG 独立看门狗: 500ms (对应 C 版 watchdog_init(500))
    // ---------------------------------------------------------
    let mut iwdg = IndependentWatchdog::new(dp.IWDG);
    iwdg.start(WATCHDOG_TIMEOUT_MS.millis());
    iwdg.feed();

    // ---------------------------------------------------------
    // DWT 周期计数器 (对应 C 版 dwt_init) — 微秒级计时
    // ---------------------------------------------------------
    let mut dcb = cp.DCB;
    dcb.enable_trace();
    let mut dwt = cp.DWT;
    dwt.enable_cycle_counter();
    let _ = &mut dwt;

    let _ = Hertz::MHz(1); // 触碰 API 防止 unused 警告漂移

    let mut heartbeat: u32 = 0;

    // ---------------------------------------------------------
    // 主循环: 阶段一 = LED 慢闪 + 喂狗 (对应 C telem_task LED 分支)
    // 后续阶段: RTIC 软件任务替换主循环, 接入 IMU/PWM/遥控
    // ---------------------------------------------------------
    loop {
        // 慢闪 0.5Hz: 亮 1s 灭 1s (对应 C led_tick LED_BLINK_SLOW)
        heartbeat = heartbeat.wrapping_add(1);
        if (heartbeat % 20) < 10 {
            led.set_high();
        } else {
            led.set_low();
        }

        // 喂狗 (骨架阶段在循环内喂; 接 RTIC 后放 ctrl 400Hz 任务)
        iwdg.feed();

        // ~1s 延时 (粗略, 骨架阶段; RTIC 阶段改为 timer tick)
        for _ in 0..2_000_000 {
            cortex_m::asm::nop();
        }
    }
}
