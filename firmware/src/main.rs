//! PACER v4.0 飞控固件 — Rust + stm32h7xx-hal (embedded-hal)
//!
//! 替代 C 版 FreeRTOS 固件 (STM32H743, 256MHz HSI+PLL)。
//! 阶段五: USART3 (PD8/PD9 @115200) 遥控帧 (0xAA 0x55, 19B, XOR) + 无线命令帧
//!         (0xAA 0x5A) 双解析器 + USART1 CLI (help/status/sysinfo/imu/scan) +
//!         IMU 姿态实时解算 (Madgwick @400Hz) + 电池采样 + LED 状态。
//! 安全: 电机 PWM 锁死 1000μs (未接入解锁逻辑前不输出功率)。
//!
//! 阶段六: RTIC 三任务闭环 + 安全链 (倾斜保护/低压降落/信号丢失降落/摇杆解锁)。
//! 算法层在 pacer-core (47 项单测通过)，与 C 版逐行对照。

#![no_std]
#![no_main]

use core::fmt::Write as _;
use cortex_m_rt::entry;
use heapless::String;
use pacer_core::battery::{BatteryFilter, BatteryStatus, voltage_to_status};
use pacer_core::cmd_frame::CmdFrameParser;
use pacer_core::config;
use pacer_core::altitude::{AltitudeEstimator, AltitudeHold};
use pacer_core::attitude::AttitudeCtrl;
use pacer_core::cli::{self, BiasSensor, CalibSensor, CliBuf, CliCmd};
use pacer_core::filter::{Filter, FilterConfig};
use pacer_core::flight::{FlightManager, FlightState};
use pacer_core::quad_mixer::{MixerConfig, QuadMixer};
use pacer_core::icm20948::{DelayUs, I2cDev, Icm20948};
use pacer_core::motor::power_to_pulse;
use pacer_core::remote_fsm::RemoteFsm;
use panic_halt as _;
use stm32h7xx_hal::{
    adc, gpio::*, pac, prelude::*, pwr::PwrExt, serial::Serial, time::Hertz,
};

const DEBUG_UART_BAUD: u32 = config::CFG_DEBUG_UART_BAUD;
const IMU_ADDR: u8 = config::CFG_IMU_I2C_ADDR;
const ESC_PWM_HZ: u32 = config::CFG_ESC_PWM_FREQ_HZ;
const CONTROL_DT: f32 = config::CFG_CONTROL_DT;
/// 主循环节拍 2.5ms (≈400Hz) — 阶段六由 RTIC timer 语义接管
const LOOP_US: u32 = config::CFG_CONTROL_INTERVAL_US;
const STATUS_EVERY: u32 = 400; // ~1s @400Hz
const LED_TICK: u32 = config::CFG_CONTROL_HZ / 10; // 10Hz

/// delay (DWT 忙等, 精确微秒)
struct BusyDelay {
    ticks_per_us: u32,
}

impl DelayUs for BusyDelay {
    fn delay_us(&mut self, us: u32) {
        let ticks = us * self.ticks_per_us;
        let start = cortex_m::peripheral::DWT::cycle_count();
        while cortex_m::peripheral::DWT::cycle_count().wrapping_sub(start) < ticks {}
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
    let gpiod = dp.GPIOD.split(ccdr.peripheral.GPIOD);
    let gpioa = dp.GPIOA.split(ccdr.peripheral.GPIOA);
    let gpioe = dp.GPIOE.split(ccdr.peripheral.GPIOE);

    // LED: PE1
    let mut led = gpioe.pe1.into_push_pull_output();
    led.set_low();

    // ---- USART1: PA9/PA10 @115200 (CLI/调试) ----
    let tx1 = gpioa.pa9.into_alternate::<7>();
    let rx1 = gpioa.pa10.into_alternate::<7>();
    let mut usart1: Serial<_> = dp
        .USART1
        .serial(
            (tx1, rx1),
            DEBUG_UART_BAUD.Hz(),
            ccdr.peripheral.USART1,
            &ccdr.clocks,
        )
        .unwrap();
    let (mut cli_tx, mut cli_rx) = usart1.split();

    uart_write_str(
        &mut cli_tx,
        "\r\n=== PACER v4.0-rs stage5 (STM32H743, Rust) ===\r\nPACER INIT START\r\nType 'help' for CLI commands\r\n> ",
    );

    // ---- USART3: PD8/PD9 @115200 (遥控/无线回传) ----
    let tx3 = gpiod.pd8.into_alternate::<7>();
    let rx3 = gpiod.pd9.into_alternate::<7>();
    let mut usart3: Serial<_> = dp
        .USART3
        .serial(
            (tx3, rx3),
            config::CFG_REMOTE_UART_BAUD.Hz(),
            ccdr.peripheral.USART3,
            &ccdr.clocks,
        )
        .unwrap();
    let (_remote_tx, mut remote_rx) = usart3.split();

    // ---- I2C1 + ICM20948 ----
    let scl = gpiob.pb6.into_alternate::<4>().set_open_drain();
    let sda = gpiob.pb7.into_alternate::<4>().set_open_drain();
    let hal_i2c = HalI2c(dp.I2C1.i2c(
        (scl, sda),
        400.kHz(),
        ccdr.peripheral.I2C1,
        &ccdr.clocks,
    ));
    let mut imu = Icm20948::new(hal_i2c, IMU_ADDR);
    let imu_ok = imu.init(&mut delay, 400, 8, 1000).is_ok();    if imu_ok {
        imu.calibrate_gyro(500, &mut delay).ok();
        imu.calibrate_accel(500, &mut delay).ok();
        uart_write_str(&mut cli_tx, "PACER IMU OK\r\nPACER IMU CAL DONE\r\n");
    } else {
        uart_write_str(&mut cli_tx, "PACER NO IMU\r\n");
    }

    // 姿态滤波器 (Madgwick, beta=0.1 同 C 版 CFG_USE_MADGWICK)
    let mut filter = Filter::new(FilterConfig::default());
    let mut attitude_initialized = false;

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
        "PACER PWM ENABLED (1000us idle)\r\nPACER LINK DEBUG ON\r\n> ",
    );

    // ---- ADC1 电池 ----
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
    let mut bat_voltage: f32 = 0.0;

    // ---- 状态 ----
    let mut fsm = RemoteFsm::new();
    let mut cmd_parser = CmdFrameParser::new();
    let mut cli_line = CliBuf::new();
    let mut tick: u32 = 0;
    let mut status_count: u32 = 0;
    let mut imu_err_count: u32 = 0;
    let mut bat_status = pacer_core::battery::BatteryStatus::Ok;

    // ---- 阶段六: 飞行状态机 + 姿态控制 + 混控 ----
    let mut flight = FlightManager::new();
    flight.imu_ok = imu_ok;
    let mut att_ctrl = AttitudeCtrl::new();
    // ---- 定高: ToF + 加速度互补估计 + 串级高度保持 (移植自 C 版 PR #4) ----
    let mut alt_est = AltitudeEstimator::new();
    let mut alt_hold = AltitudeHold::new();
    // 默认 RATE 模式, 同 C 版 attitude_init
    let mut mixer = QuadMixer::new(MixerConfig::default());
    let mut stick_hold_ms: u32 = 0;
    let mut emg_hold_ms: u32 = 0;
    let mut last_sample = pacer_core::imu_types::ImuSample::default();
    // CLI 可调的紧急倾斜阈值 (初值 = CFG_QUAD_MAX_TILT_EMERGENCY)
    let mut tilt_max: f32 = config::CFG_QUAD_MAX_TILT_EMERGENCY;

    // ---- 遥测流 (CLI 共用 USART1, 二进制帧 0xAA 0xA5) ----
    let mut telem_enabled = false;
    let mut telem_hz: u8 = 10;
    let mut telem_last_tick: u32 = 0;
    let mut telem_frame = [0u8; pacer_core::telemetry::TELEM_FRAME_SIZE];

    // ---- 主循环 ~400Hz (阶段六改 RTIC) ----
    loop {
        tick = tick.wrapping_add(1);

        /* --- CLI 字节处理 (对照 C link_debug_run_loop) --- */
        while let Ok(b) = cli_rx.read() {
            if let Some(line) = cli_line.push(b) {
                        let line: &str = line.as_str();
                        match cli::parse(line) {
                            Some(CliCmd::Help) => uart_write_str(
                                &mut cli_tx,
                                "\r\nCommands: help status sysinfo imu dump pid set reset mode motor telem scan bias calib config alt reboot\r\n> ",
                            ),
                            Some(CliCmd::Status) => {
                                let a = filter.attitude();
                                let mut s = String::<128>::new();
                                let _ = write!(
                                    s,
                                    "R={} P={} Y={} imu={} bat={:.2}V st={} t={}ms\r\n> ",
                                    a.roll as i32,
                                    a.pitch as i32,
                                    a.yaw as i32,
                                    imu_ok as u8,
                                    bat_voltage,
                                    bat_status as u8,
                                    tick * LOOP_US / 1000
                                );
                                uart_write_str(&mut cli_tx, s.as_str());
                            }
                            Some(CliCmd::Sysinfo) => {
                                let mut s = String::<80>::new();
                                let _ = write!(
                                    s,
                                    "MCU=STM32H743 MHz=256 CYCCNT={}\r\n> ",
                                    cortex_m::peripheral::DWT::cycle_count()
                                );
                                uart_write_str(&mut cli_tx, s.as_str());
                            }
                            Some(CliCmd::Imu) => {
                                let mut sample = pacer_core::imu_types::ImuSample::default();
                                match imu.read(&mut sample) {
                                    Ok(()) => {
                                        let att = filter.update(&sample, CONTROL_DT);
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
                                        uart_write_str(&mut cli_tx, s.as_str());
                                    }
                                    Err(_) => {
                                        uart_write_str(&mut cli_tx, "PACER IMU READ ERR\r\n> ")
                                    }
                                }
                            }
                            Some(CliCmd::Pid) => {
                                // 对照 C cmd_pid_show: 六组增益
                                let mut s = String::<256>::new();
                                let _ = write!(
                                    s,
                                    "\r\nPID gains:\r\n  roll rate : kp={} ki={} kd={}\r\n  pitch rate: kp={} ki={} kd={}\r\n  yaw rate  : kp={} ki={} kd={}\r\n  roll angle : kp={} ki={} kd={}\r\n  pitch angle: kp={} ki={} kd={}\r\n> ",
                                    att_ctrl.rate_gains(cli::Axis::Roll, true).unwrap_or((0.0, 0.0, 0.0)).0,
                                    att_ctrl.rate_gains(cli::Axis::Roll, true).unwrap_or((0.0, 0.0, 0.0)).1,
                                    att_ctrl.rate_gains(cli::Axis::Roll, true).unwrap_or((0.0, 0.0, 0.0)).2,
                                    att_ctrl.rate_gains(cli::Axis::Pitch, true).unwrap_or((0.0, 0.0, 0.0)).0,
                                    att_ctrl.rate_gains(cli::Axis::Pitch, true).unwrap_or((0.0, 0.0, 0.0)).1,
                                    att_ctrl.rate_gains(cli::Axis::Pitch, true).unwrap_or((0.0, 0.0, 0.0)).2,
                                    att_ctrl.rate_gains(cli::Axis::Yaw, true).unwrap_or((0.0, 0.0, 0.0)).0,
                                    att_ctrl.rate_gains(cli::Axis::Yaw, true).unwrap_or((0.0, 0.0, 0.0)).1,
                                    att_ctrl.rate_gains(cli::Axis::Yaw, true).unwrap_or((0.0, 0.0, 0.0)).2,
                                    att_ctrl.rate_gains(cli::Axis::Roll, false).unwrap_or((0.0, 0.0, 0.0)).0,
                                    att_ctrl.rate_gains(cli::Axis::Roll, false).unwrap_or((0.0, 0.0, 0.0)).1,
                                    att_ctrl.rate_gains(cli::Axis::Roll, false).unwrap_or((0.0, 0.0, 0.0)).2,
                                    att_ctrl.rate_gains(cli::Axis::Pitch, false).unwrap_or((0.0, 0.0, 0.0)).0,
                                    att_ctrl.rate_gains(cli::Axis::Pitch, false).unwrap_or((0.0, 0.0, 0.0)).1,
                                    att_ctrl.rate_gains(cli::Axis::Pitch, false).unwrap_or((0.0, 0.0, 0.0)).2,
                                );
                                uart_write_str(&mut cli_tx, s.as_str());
                            }
                            Some(CliCmd::SetPid { axis, rate_mode, param, value }) => {
                                if att_ctrl.set_rate_gain(axis, rate_mode, param, value) {
                                    let mut s = String::<64>::new();
                                    let _ = write!(
                                        s,
                                        "\r\n[OK] {} {} {}={}\r\n> ",
                                        if rate_mode { "rate" } else { "angle" },
                                        match axis { cli::Axis::Roll => "roll", cli::Axis::Pitch => "pitch", cli::Axis::Yaw => "yaw" },
                                        match param { cli::PidParam::Kp => "kp", cli::PidParam::Ki => "ki", cli::PidParam::Kd => "kd" },
                                        value
                                    );
                                    uart_write_str(&mut cli_tx, s.as_str());
                                } else {
                                    uart_write_str(&mut cli_tx, "\r\n[ERR] yaw has no angle loop\r\n> ");
                                }
                            }
                            Some(CliCmd::ResetPid) => {
                                att_ctrl.set_rate_gains(
                                    (config::CFG_QUAD_ROLL_RATE_KP, config::CFG_QUAD_ROLL_RATE_KI, config::CFG_QUAD_ROLL_RATE_KD),
                                    (config::CFG_QUAD_PITCH_RATE_KP, config::CFG_QUAD_PITCH_RATE_KI, config::CFG_QUAD_PITCH_RATE_KD),
                                    (config::CFG_QUAD_YAW_RATE_KP, config::CFG_QUAD_YAW_RATE_KI, config::CFG_QUAD_YAW_RATE_KD),
                                );
                                uart_write_str(&mut cli_tx, "\r\n[OK] PID gains reset (rate loops)\r\n> ");
                            }
                            Some(CliCmd::Mode { rate }) => match rate {
                                None => uart_write_str(
                                    &mut cli_tx,
                                    if att_ctrl.mode() == pacer_core::attitude::AttMode::Rate {
                                        "\r\n[MODE] RATE\r\n> "
                                    } else {
                                        "\r\n[MODE] ANGLE\r\n> "
                                    },
                                ),
                                Some(true) => {
                                    att_ctrl.set_mode(pacer_core::attitude::AttMode::Rate);
                                    uart_write_str(&mut cli_tx, "\r\n[OK] mode=RATE\r\n> ");
                                }
                                Some(false) => {
                                    att_ctrl.set_mode(pacer_core::attitude::AttMode::Angle);
                                    uart_write_str(&mut cli_tx, "\r\n[OK] mode=ANGLE\r\n> ");
                                }
                            },
                            Some(CliCmd::Motor { ch, power }) => {
                                if let Some(ch) = ch {
                                    // 单/全通道手动输出 (仅 Disarmed 下允许, 联调用)
                                    if flight.state == FlightState::Disarmed {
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
                                        uart_write_str(&mut cli_tx, s.as_str());
                                    } else {
                                        uart_write_str(&mut cli_tx, "\r\n[ERR] motor test only when disarmed\r\n> ");
                                    }
                                } else {
                                    uart_write_str(&mut cli_tx, "\r\nusage: motor <ch|-1> <0.0~1.0> | stop | arm | disarm\r\n> ");
                                }
                            }
                            Some(CliCmd::MotorStop) => {
                                esc_idle!(ch_fl, ch_fr, ch_rl, ch_rr);
                                uart_write_str(&mut cli_tx, "\r\n[OK] motors stopped\r\n> ");
                            }
                            Some(CliCmd::MotorArm) => {
                                if flight.state == FlightState::Disarmed {
                                    flight.state = FlightState::Armed;
                                    uart_write_str(&mut cli_tx, "\r\n[OK] armed\r\n> ");
                                } else {
                                    uart_write_str(&mut cli_tx, "\r\n[ERR] not disarmed\r\n> ");
                                }
                            }
                            Some(CliCmd::MotorDisarm) => {
                                flight.state = FlightState::Disarmed;
                                esc_idle!(ch_fl, ch_fr, ch_rl, ch_rr);
                                uart_write_str(&mut cli_tx, "\r\n[OK] disarmed\r\n> ");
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
                                uart_write_str(&mut cli_tx, s.as_str());
                            }
                            Some(CliCmd::Dump) => {
                                let a = filter.attitude();
                                let stats = fsm.stats();
                                let mut s = String::<256>::new();
                                let _ = write!(
                                    s,
                                    "\r\n--- dump ---\r\n  state={} R={} P={} Y={}\r\n  imu={} bat={:.2}V\r\n  rc frames={} drops={}\r\n  telem={}/{}Hz\r\n> ",
                                    flight.state as u8,
                                    a.roll as i32, a.pitch as i32, a.yaw as i32,
                                    imu_ok as u8, bat_voltage,
                                    stats.frame_count, stats.drop_count,
                                    telem_enabled as u8, telem_hz
                                );
                                uart_write_str(&mut cli_tx, s.as_str());
                            }
                            Some(CliCmd::Reboot) => {
                                uart_write_str(&mut cli_tx, "\r\n[OK] rebooting...\r\n");
                                // SCI reset: 写 AIRCR (同 C NVIC_SystemReset)
                                cortex_m::peripheral::SCB::sys_reset();
                            }
                            Some(CliCmd::Scan) => {
                                // I2C 总线扫描: 0x08~0x77 逐地址探测
                                uart_write_str(&mut cli_tx, "\r\nI2C scan 08-77:");
                                let bus = imu.i2c_mut();
                                let mut found = 0;
                                for a in 0x08u8..=0x77 {
                                    if bus.probe(a).is_ok() {
                                        let mut s = String::<24>::new();
                                        let _ = write!(s, " 0x{:02x}", a);
                                        uart_write_str(&mut cli_tx, s.as_str());
                                        found += 1;
                                    }
                                }
                                let mut s = String::<48>::new();
                                let _ = write!(s, "\r\n  {} device(s)\r\n> ", found);
                                uart_write_str(&mut cli_tx, s.as_str());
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
                                        uart_write_str(&mut cli_tx, s.as_str());
                                    }
                                    (Some(bs), Some(ax)) => {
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
                                        let mut s = String::<64>::new();
                                        let _ = write!(s, "\r\n[OK] {} bias set\r\n> ", label);
                                        uart_write_str(&mut cli_tx, s.as_str());
                                    }
                                }
                            }
                            Some(CliCmd::Calib { sensor }) => {
                                if !imu_ok {
                                    uart_write_str(&mut cli_tx, "\r\n[ERR] no IMU\r\n> ");
                                } else {
                                    uart_write_str(&mut cli_tx, "\r\n[...] calibrating, keep still (~2.5s)\r\n");
                                    let r = match sensor {
                                        CalibSensor::Gyro => imu.calibrate_gyro(500, &mut delay),
                                        CalibSensor::Accel => imu.calibrate_accel(500, &mut delay),
                                    };
                                    match r {
                                        Ok(()) => uart_write_str(&mut cli_tx, "[OK] calibrated\r\n> "),
                                        Err(_) => uart_write_str(&mut cli_tx, "[ERR] calib failed (IMU read err)\r\n> "),
                                    }
                                }
                            }
                            Some(CliCmd::Config { action }) => match action {
                                cli::ConfigAction::Show => {
                                    let mut s = String::<256>::new();
                                    let _ = write!(
                                        s,
                                        "\r\nConfig:\r\n  hover_thr={:.2}\r\n  max_tilt={:.1}\r\n  takeoff_thr={:.2}\r\n  land_rate={:.2}\r\n  mode={} imu={} bat={:.2}V\r\n> ",
                                        mixer.cfg.throttle_hover,
                                        config::CFG_QUAD_MAX_TILT_EMERGENCY,
                                        config::CFG_TAKEOFF_THROTTLE,
                                        config::CFG_LANDING_DESCENT_RATE,
                                        if att_ctrl.mode() == pacer_core::attitude::AttMode::Rate { "RATE" } else { "ANGLE" },
                                        imu_ok as u8,
                                        bat_voltage
                                    );
                                    uart_write_str(&mut cli_tx, s.as_str());
                                }
                                cli::ConfigAction::List => {
                                    uart_write_str(&mut cli_tx, "\r\nwritable: hover_thr max_tilt takeoff_thr land_rate\r\n> ");
                                }
                                cli::ConfigAction::Set(key, value) => {
                                    let k = key.as_str();
                                    if k == "hover_thr" {
                                        if (0.0..=1.0).contains(&value) {
                                            mixer.cfg.throttle_hover = value;
                                            uart_write_str(&mut cli_tx, "\r\n[OK] hover_thr set\r\n> ");
                                        } else {
                                            uart_write_str(&mut cli_tx, "\r\n[ERR] hover_thr range 0.0~1.0\r\n> ");
                                        }
                                    } else if k == "max_tilt" {
                                        if (5.0..=90.0).contains(&value) {
                                            tilt_max = value;
                                            uart_write_str(&mut cli_tx, "\r\n[OK] max_tilt set\r\n> ");
                                        } else {
                                            uart_write_str(&mut cli_tx, "\r\n[ERR] max_tilt range 5~90 deg\r\n> ");
                                        }
                                    } else if k == "takeoff_thr" || k == "land_rate" {
                                        uart_write_str(&mut cli_tx, "\r\n[ERR] read-only for now (const cfg)\r\n> ");
                                    } else {
                                        uart_write_str(&mut cli_tx, "\r\n[ERR] unknown key (try 'config list')\r\n> ");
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
                                            if alt_hold.enabled { "ENGAGED" } else { "OFF" },
                                            alt_hold.target,
                                            alt_est.z,
                                            alt_est.vz,
                                            alt_est.valid as u8,
                                            alt_hold.output
                                        );
                                    }
                                    cli::AltAction::Engage => {
                                        if !alt_est.valid {
                                            let _ = write!(s, "\r\n[ERR] no fresh ToF, cannot engage\r\n> ");
                                        } else {
                                            alt_hold.engage(alt_est.z);
                                            let _ = write!(s, "\r\n[OK] alt hold @ {:.2}m\r\n> ", alt_hold.target);
                                        }
                                    }
                                    cli::AltAction::Disengage => {
                                        alt_hold.disengage();
                                        let _ = write!(s, "\r\n[OK] alt hold off\r\n> ");
                                    }
                                    cli::AltAction::Nudge(d) => {
                                        alt_hold.nudge(d);
                                        let _ = write!(s, "\r\n[OK] target {:.2}m\r\n> ", alt_hold.target);
                                    }
                                }
                                uart_write_str(&mut cli_tx, s.as_str());
                            }
                            Some(CliCmd::Unknown(name)) => {
                                let mut s = String::<48>::new();
                                let _ = write!(s, "\r\n? unknown: {}\r\n> ", name.as_str());
                                uart_write_str(&mut cli_tx, s.as_str());
                            }
                            Some(CliCmd::Mem) => {
                                uart_write_str(&mut cli_tx, "\r\nmem: n/a (no-malloc)\r\n> ");
                            }
                            None => uart_write_str(&mut cli_tx, "?\r\n> "),
                        }
            } else if (b == b'\r' || b == b'\n') && cli_line.is_empty() {
                uart_write_str(&mut cli_tx, "> ");
            }
        }

        /* --- USART3: 双解析器 (遥控帧 0xAA55 / 命令帧 0xAA5A, 同 C 版) --- */
        while let Ok(b) = remote_rx.read() {
            if fsm.push_byte(b) {
                // 遥控帧完成 — 命令已在 fsm.cmd (阶段六读取)
            }
            if cmd_parser.push_byte(b).is_some() {
                uart_write_str(&mut cli_tx, "[RC] cmd frame received\r\n> ");
            }
        }

        /* --- IMU 读取 + 姿态解算 (400Hz) --- */
        if imu_ok {
            let mut sample = pacer_core::imu_types::ImuSample::default();
            match imu.read(&mut sample) {
                Ok(()) => {
                    if !attitude_initialized {
                        filter.init_with_accel(&sample);
                        attitude_initialized = true;
                    }
                    last_sample = sample;
                    let att = filter.update(&sample, CONTROL_DT);
                    /* 高度估计: ToF(暂未接线, 传 None) + 竖直加速度互补推进 */
                    let a_vert = AltitudeEstimator::vertical_accel(sample.accel, att.roll, att.pitch);
                    alt_est.update(None, a_vert, CONTROL_DT);
                }
                Err(_) => {
                    imu_err_count += 1;
                    if imu_err_count % config::CFG_IMU_SAMPLE_HZ as u32 == 1 {
                        uart_write_str(&mut cli_tx, "PACER IMU READ ERR\r\n");
                    }
                }
            }
        }

        /* --- 电池 (10Hz 节流) --- */
        if tick % (config::CFG_CONTROL_HZ / config::CFG_BATTERY_SAMPLE_HZ) == 0 {
            if let Ok(raw) = <adc::Adc<_, adc::Enabled> as embedded_hal::adc::OneShot<
                stm32h7xx_hal::device::ADC1,
                u32,
                _,
            >>::read(&mut adc, &mut bat_pin)
            {
                bat_voltage = bat_filter.push(raw as u16);
                bat_status = voltage_to_status(bat_voltage);
            }
        }

        /* --- 遥测流发送 (telem on @ telem_hz, 二进制帧 0xAA 0xA5 → USART1) --- */
        if telem_enabled {
            let interval_ticks = (config::CFG_CONTROL_HZ as u32) / (telem_hz as u32).max(1);
            let elapsed = tick.wrapping_sub(telem_last_tick);
            if elapsed >= interval_ticks.max(1) {
                telem_last_tick = tick;
                let att = filter.attitude();
                let data = pacer_core::telemetry::TelemetryData {
                    roll_deg: att.roll,
                    pitch_deg: att.pitch,
                    yaw_deg: att.yaw,
                    throttle: att_ctrl.output.throttle,
                    voltage: bat_voltage,
                    armed: flight.state == FlightState::Armed || flight.state == FlightState::Flying,
                    flying: flight.state == FlightState::Flying,
                    emergency: flight.state == FlightState::Emergency,
                    imu_ok,
                };
                pacer_core::telemetry::telemetry_encode(&mut telem_frame, &data);
                for b in telem_frame {
                    let _ = nb::block!(cli_tx.write(b));
                }
            }
        }

        /* --- 状态上报 (~1Hz) --- */
        status_count += 1;
        if status_count >= STATUS_EVERY {
            status_count = 0;
            let att = filter.attitude();
            let st = voltage_to_status(bat_voltage);
            let st_str = match st {
                BatteryStatus::Ok => "OK",
                BatteryStatus::Warning => "WARN",
                BatteryStatus::Critical => "CRIT",
            };
            let stats = fsm.stats();
            let mut s = String::<160>::new();
            let _ = write!(
                s,
                "[STATUS] t={} R={} P={} Y={} imu={} bat={:.2}V {} rc={} drops={}\r\n",
                tick / STATUS_EVERY,
                att.roll as i32,
                att.pitch as i32,
                att.yaw as i32,
                imu_ok as u8,
                bat_voltage,
                st_str,
                stats.frame_count,
                stats.drop_count
            );
            uart_write_str(&mut cli_tx, s.as_str());
        }

        /* --- LED: IMU OK 慢闪 (1s), NO IMU 快闪 --- */
        let phase = (tick / LED_TICK) % 20;
        if imu_ok {
            if phase < 10 {
                led.set_high();
            } else {
                led.set_low();
            }
        } else if phase % 2 == 0 {
            led.set_high();
        } else {
            led.set_low();
        }

        /* --- 控制闭环 (解锁后才输出; 联调阶段 FlightManager 保持 Disarmed) --- */
        {
            let att = filter.attitude();
            // 遥控命令 → flight manager (命令在 fsm.cmd, 阶段五已解析)
            let rc = fsm.cmd();
            flight.rc = pacer_core::flight::RemoteCmd {
                throttle: rc.throttle,
                roll: rc.roll,
                pitch: rc.pitch,
                yaw: rc.yaw,
            };
            flight.remote_connected = rc.valid; // 阶段六: 加超时判定

            let tilt = flight.tilt(att.roll, att.pitch);
            if let Some(_ev) = flight.handle_sticks(stick_hold_ms, tilt, bat_status) {
                // 事件日志 (阶段六: log_printf)
            }
            let _safety_ev = flight.check_safety(att.roll, att.pitch, bat_status, tilt_max);
            if flight.handle_emergency_clear(emg_hold_ms) {
                stick_hold_ms = 0;
                emg_hold_ms = 0;
            }

            // 姿态控制 + 混控 → PWM (仅解锁后)
            if flight.state == FlightState::Flying {
                // 定高开着但 ToF 失效 → 立刻交回手动，不允许拿旧高度硬撑
                if alt_hold.enabled && !alt_est.valid {
                    alt_hold.disengage();
                }
                let eff_thr = if alt_hold.enabled && alt_est.valid {
                    // 定高接管油门（ToF 未接线时 alt_est.valid 恒为 false，走手动）
                    alt_hold.throttle(alt_est.z, alt_est.vz, CONTROL_DT)
                } else {
                    flight.takeoff_ramp(rc.throttle, CONTROL_DT)
                };
                att_ctrl.set_input(eff_thr, rc.roll, rc.pitch, rc.yaw);
                let out = att_ctrl.update(&att, &last_sample, CONTROL_DT);
                let motors = mixer.update(out.throttle, out.roll, out.pitch, out.yaw);
                esc_set!(ch_fl, ch_fr, ch_rl, ch_rr, &motors.motor);
            } else if flight.state == FlightState::Landing {
                let thr = flight.landing_step(CONTROL_DT);
                att_ctrl.set_input(thr, 0.0, 0.0, 0.0);
                let out = att_ctrl.update(&att, &last_sample, CONTROL_DT);
                let motors = mixer.update(out.throttle, out.roll, out.pitch, out.yaw);
                esc_set!(ch_fl, ch_fr, ch_rl, ch_rr, &motors.motor);
            } else {
                // Disarmed/Armed/Emergency: 电机停止 (1000μs)
                esc_idle!(ch_fl, ch_fr, ch_rl, ch_rr);
                if flight.state == FlightState::Armed {
                    mixer.arm();
                    att_ctrl.set_enabled(true);
                } else {
                    mixer.disarm();
                    att_ctrl.set_enabled(false);
                }
            }
        }

        DelayUs::delay_us(&mut delay, LOOP_US);
    }
}
