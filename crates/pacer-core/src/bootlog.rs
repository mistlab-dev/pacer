//! #45 启动记录持久化（纯逻辑，固件启动阶段写 / panic / HardFault 写）
//!
//! 与 #39 复位记录（rst_store，bank2 扇区 2 偏移 0）分扇区存放：
//! 启动记录独占 bank2 扇区 3（0x08160000），扇区内**追加写入**——
//! 不为记一步擦一次扇区（c-wind #45 更正评论）；写满后整扇区擦除
//! （本扇区不与 #39 记录共址，擦除无需先搬移其他记录）。
//!
//! 记录格式 32B：magic(4) + version(1) + kind(1) + stage(1) + reason(1) +
//! line(2) + data(12) + reserved(6) + crc32(4)。放 core 是为了格式/扫描
//! 规则可 host 单测——固件侧只做 Flash 擦写。
//!
//! 用途（#45 架构更正评论）：
//!   - 启动每进入一步写一条 kind=StageEnter（本次复位原因码随行）；
//!   - panic / HardFault 先写 kind=Panic/HardFault（位置+原文/故障寄存器）
//!     再尝试串口——"能不能留下证据"不绑在串口初始化成功上；
//!   - 下一次启动打出首行后，读出最后一条有效记录，打印上次停住点、
//!     上次复位原因和故障位置。

/// 记录尺寸（字节）
pub const BOOTLOG_SIZE: usize = 32;
/// bank2 扇区 3 基址（0x08160000，128KB，不参与链接分配）
pub const BOOTLOG_SECTOR: u8 = 3;
/// 扇区内起始偏移（避开扇区头部，留调试余量）
pub const BOOTLOG_BASE_OFF: usize = 0x40;
/// bank2 单扇区 128KB；扇区内可用槽数（对齐 32B）
pub const BOOTLOG_SLOTS: usize = (0x2_0000 - BOOTLOG_BASE_OFF) / BOOTLOG_SIZE;

const BOOTLOG_MAGIC: u32 = 0x4754_4250; // "PBTG" LE
const BOOTLOG_VERSION: u8 = 1;

/// 记录类型
pub const KIND_STAGE_ENTER: u8 = 1;
pub const KIND_STAGE_DONE: u8 = 2;
pub const KIND_PANIC: u8 = 3;
pub const KIND_HARDFAULT: u8 = 4;
/// 启动外设自检失败（产品审查 2026-12-21）：data[0]=外设 ID
/// （PERIPH_*），data[1]=失败原因码（FAIL_*，回放经 fail_reason_name
/// 映射完整文案——11B data 放不下文案，2026-12-21 二审第 6 项），
/// data[2..]=动态细节 ASCII（如读到的坏 ID 值，不足补 0）。失败后
/// 固件停机等待并喂狗，Flash 记录不会被看门狗复位冲掉，下次启动
/// 首行回放能直接点出"哪个外设、什么原因"。
pub const KIND_PERIPH_FAIL: u8 = 5;

/// 启动自检外设 ID（KIND_PERIPH_FAIL 记录的 data[0]）
pub const PERIPH_USART1: u8 = 1;
pub const PERIPH_USART3: u8 = 2;
pub const PERIPH_IMU: u8 = 3;
pub const PERIPH_IMU_CAL: u8 = 4;
pub const PERIPH_MAG: u8 = 5;
pub const PERIPH_BAT_ADC: u8 = 6;
pub const PERIPH_TIM1_PWM: u8 = 7;
pub const PERIPH_TIM2: u8 = 8;
/// 独立看门狗自身（2026-12-21 二审：IWDG 启动失败=唯一保护手段失效，
/// 不能继续启动）
pub const PERIPH_IWDG: u8 = 9;
/// Flash（#53：复位记录所在扇区擦除/写入失败改走统一 boot_fail_wait，
/// 不再 panic）
pub const PERIPH_FLASH: u8 = 10;

/// 外设 ID → 名字（首行回放/CLI 打印用）
pub fn periph_name(id: u8) -> &'static str {
    match id {
        PERIPH_USART1 => "USART1",
        PERIPH_USART3 => "USART3",
        PERIPH_IMU => "IMU",
        PERIPH_IMU_CAL => "IMU_CAL",
        PERIPH_MAG => "MAGNETOMETER",
        PERIPH_BAT_ADC => "BATTERY_ADC",
        PERIPH_TIM1_PWM => "TIM1_PWM",
        PERIPH_TIM2 => "TIM2",
        PERIPH_IWDG => "IWDG",
        PERIPH_FLASH => "FLASH",
        _ => "UNKNOWN",
    }
}

/// 失败原因码（KIND_PERIPH_FAIL 的 data[1]）——11 字节 data 放不下完整
/// 文案，改存原因码，回放时映射完整文案（产品审查 2026-12-21：失败
/// 原因回放被截断 → 用原因码映射完整文案）。
pub const FAIL_NONE: u8 = 0;
pub const FAIL_INIT: u8 = 1;
pub const FAIL_I2C_BUSY_TIMEOUT: u8 = 2;
pub const FAIL_I2C_NACK: u8 = 3;
pub const FAIL_BAD_ID: u8 = 4;
pub const FAIL_BAD_MAG_ID: u8 = 5;
pub const FAIL_NOT_READY: u8 = 6;
pub const FAIL_I2C: u8 = 7;
pub const FAIL_GYRO_CAL: u8 = 8;
pub const FAIL_ACCEL_CAL: u8 = 9;
pub const FAIL_GYRO_ACCEL_CAL: u8 = 10;
pub const FAIL_CONFIG_MISMATCH: u8 = 11;
pub const FAIL_SAMPLE_TIMEOUT: u8 = 12;
pub const FAIL_ADC_ENABLE_TIMEOUT: u8 = 13;
pub const FAIL_ADC_CAL_TIMEOUT: u8 = 14;
pub const FAIL_IWDG_TIMEOUT: u8 = 15;
/// Flash 扇区擦除失败（#53：复位记录擦除失败，不再 panic）
pub const FAIL_FLASH_ERASE: u8 = 16;
/// Flash 页编程失败（#53：复位记录写入失败，不再 panic）
pub const FAIL_FLASH_PROGRAM: u8 = 17;

/// 原因码 → 完整文案（首行回放/CLI 打印用；串口即时打印也可用同文案）
pub fn fail_reason_name(code: u8) -> &'static str {
    match code {
        FAIL_INIT => "init failed",
        FAIL_I2C_BUSY_TIMEOUT => "I2C bus busy timeout",
        FAIL_I2C_NACK => "I2C NACK",
        FAIL_BAD_ID => "bad chip id",
        FAIL_BAD_MAG_ID => "bad mag id",
        FAIL_NOT_READY => "not ready",
        FAIL_I2C => "I2C error",
        FAIL_GYRO_CAL => "gyro calibration failed",
        FAIL_ACCEL_CAL => "accel calibration failed",
        FAIL_GYRO_ACCEL_CAL => "gyro+accel calibration failed",
        FAIL_CONFIG_MISMATCH => "config mismatch",
        FAIL_SAMPLE_TIMEOUT => "sample timeout",
        FAIL_ADC_ENABLE_TIMEOUT => "enable timeout",
        FAIL_ADC_CAL_TIMEOUT => "calibration timeout",
        FAIL_IWDG_TIMEOUT => "watchdog start timeout",
        FAIL_FLASH_ERASE => "flash erase failed",
        FAIL_FLASH_PROGRAM => "flash program failed",
        _ => "unknown",
    }
}

/// 阶段号（与固件启动步骤对应；0 = 最早，随日志补打）
/// 12~15 为 S1 电源/时钟细阶段（产品审查 2026-12-21：S1a~S1d 写入
/// Flash 启动记录并推进 BOOT_STAGE，串口静默时灯语也能区分）：
///   12 = S1a PWR freeze enter, 13 = S1b PWR freeze done,
///   14 = S1c RCC freeze enter, 15 = S1d RCC freeze done。
/// 16 = S1e IWDG 启动（2026-12-21 二审：看门狗启动失败要写启动记录
/// 停机——卡在 IWDG 启动本身时最后一条记录停在 16 可定位）。
/// 17 = S12 VL53L1X ToF（#85）、18 = S13 PMW3901 光流（#86 B）——
/// 注意 bootlog_decode 按 STAGE_MAX=16 校验，17/18 的 Flash 记录解码
/// 时会被拒绝（#85 既有口径，stage_name 映射仅供 BOOT_STAGE panic
/// 诊断与串口文案使用；本 PR 不改校验语义）。
pub const STAGE_MIN: u8 = 0;
pub const STAGE_MAX: u8 = 16;

/// S1 细阶段号（见 STAGE_MAX 注释）
pub const STAGE_S1A_PWR_ENTER: u8 = 12;
pub const STAGE_S1B_PWR_DONE: u8 = 13;
pub const STAGE_S1C_RCC_ENTER: u8 = 14;
pub const STAGE_S1D_RCC_DONE: u8 = 15;
pub const STAGE_S1E_IWDG: u8 = 16;

/// 阶段号 → 名字（首行回放用；产品审查 2026-12-21：stage 12~15 不能
/// 只回放数字，要映射成 S1a~S1d 文案）
pub fn stage_name(stage: u8) -> &'static str {
    match stage {
        0 => "S0 early uart+led",
        1 => "S1 clock PLL",
        2 => "S2 DWT",
        3 => "S3 GPIO",
        4 => "S4 USART1 CLI",
        5 => "S5 USART3 remote",
        6 => "S6 I2C1+IMU",
        7 => "S7 FLASH",
        8 => "S8 IMU bias/calib",
        9 => "S9 TIM1 PWM",
        10 => "S10 ADC1 battery",
        11 => "S11 TIM2/RTIC",
        17 => "S12 VL53L1X ToF",
        18 => "S13 PMW3901 flow",
        STAGE_S1A_PWR_ENTER => "S1a pwr freeze enter",
        STAGE_S1B_PWR_DONE => "S1b pwr freeze done",
        STAGE_S1C_RCC_ENTER => "S1c rcc freeze enter",
        STAGE_S1D_RCC_DONE => "S1d rcc freeze done",
        STAGE_S1E_IWDG => "S1e iwdg start",
        _ => "S?",
    }
}

/// 复用 #39 的复位原因码（RST_CODE_*），直接 use 转出保持单一来源
pub use crate::rst_store::{
    RST_CODE_BOR, RST_CODE_IWDG, RST_CODE_OTHER, RST_CODE_PIN, RST_CODE_POR, RST_CODE_SW,
    RST_CODE_WWDG,
};

use crate::bias_store::crc32;

/// 一条启动记录（解码后的语义视图）
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BootLogRec {
    /// 记录类型（KIND_*）
    pub kind: u8,
    /// 阶段号（Panic/HardFault 时为发生时所处的阶段；12~15 为 S1
    /// 电源/时钟细阶段）
    pub stage: u8,
    /// 本次复位原因码（RST_CODE_*）
    pub reason: u8,
    /// Panic 的行号（HardFault 的 PC 全量在 data，此字段为 0）；其余为 0
    pub line: u16,
    /// Panic 原文前 12 字节（不足补 0）/ HardFault 的 PC(4)+HFSR(4)+CFSR(4)；
    /// 阶段记录为 0
    pub data: [u8; 12],
}

/// 编码一条启动记录
pub fn bootlog_encode(kind: u8, stage: u8, reason: u8, line: u16, data: &[u8; 12]) -> [u8; BOOTLOG_SIZE] {
    let mut buf = [0u8; BOOTLOG_SIZE];
    buf[0..4].copy_from_slice(&BOOTLOG_MAGIC.to_le_bytes());
    buf[4] = BOOTLOG_VERSION;
    buf[5] = kind;
    buf[6] = stage;
    buf[7] = reason;
    buf[8..10].copy_from_slice(&line.to_le_bytes());
    buf[10..22].copy_from_slice(data);
    // buf[22..28] reserved
    let crc = crc32(&buf[0..28]);
    buf[28..32].copy_from_slice(&crc.to_le_bytes());
    buf
}

/// 解码一条启动记录；magic/版本/CRC/kind/stage 任一无效即 None
pub fn bootlog_decode(buf: &[u8; BOOTLOG_SIZE]) -> Option<BootLogRec> {
    if u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]) != BOOTLOG_MAGIC {
        return None;
    }
    if buf[4] != BOOTLOG_VERSION {
        return None;
    }
    let crc = u32::from_le_bytes([buf[28], buf[29], buf[30], buf[31]]);
    if crc32(&buf[0..28]) != crc {
        return None;
    }
    let kind = buf[5];
    if !(KIND_STAGE_ENTER..=KIND_PERIPH_FAIL).contains(&kind) {
        return None;
    }
    if buf[6] > STAGE_MAX {
        return None;
    }
    if buf[7] > RST_CODE_OTHER {
        return None;
    }
    let mut data = [0u8; 12];
    data.copy_from_slice(&buf[10..22]);
    Some(BootLogRec {
        kind,
        stage: buf[6],
        reason: buf[7],
        line: u16::from_le_bytes([buf[8], buf[9]]),
        data,
    })
}

/// 读槽（扇区数据切片 → 对应记录字节）；越界/数据不足返回 None
fn slot_bytes<'a>(sector: &'a [u8], slot: usize) -> Option<&'a [u8; BOOTLOG_SIZE]> {
    let off = BOOTLOG_BASE_OFF + slot * BOOTLOG_SIZE;
    if off + BOOTLOG_SIZE > sector.len() {
        return None;
    }
    let s: &[u8; BOOTLOG_SIZE] = sector[off..off + BOOTLOG_SIZE].try_into().ok()?;
    Some(s)
}

/// 扫描追加区：返回 (最后一条有效记录, 下一写入槽位)。
/// 扫描从前往后找**最后一个** magic/CRC 有效槽——擦除后旧槽是 0xFF，
/// 未写入槽也是 0xFF，天然终止；有效记录后的 0xFF 槽解码失败即跳过
/// 直到扫完（防止中间槽损坏导致漏读后面记录）。
/// 返回 None 表示追加区无有效记录（首次使用或全部无效）。
pub fn bootlog_scan(sector: &[u8]) -> Option<(BootLogRec, usize)> {
    let mut last: Option<(BootLogRec, usize)> = None;
    for slot in 0..BOOTLOG_SLOTS {
        if let Some(bytes) = slot_bytes(sector, slot) {
            if let Some(rec) = bootlog_decode(bytes) {
                last = Some((rec, slot + 1));
            }
        } else {
            break;
        }
    }
    last
}

/// 下一写入槽是否越界（满）——满了固件整扇区擦除后从头追加
pub fn bootlog_full(next_slot: usize) -> bool {
    next_slot >= BOOTLOG_SLOTS
}

/// 槽是否仍为擦除态（全 0xFF，从未被编程）
fn slot_erased(bytes: &[u8; BOOTLOG_SIZE]) -> bool {
    bytes.iter().all(|&b| b == 0xFF)
}

/// 下一可写槽位：从最后一条有效记录之后开始，跳过所有**非擦除态**的槽
/// （写入中掉电/复位留下的撕裂槽、垃圾槽——H7 同一 32B flash word 不能
/// 二次编程，且带 ECC，重写会失败或触发 ECC 错误），返回第一个全 0xFF 槽。
/// 返回 BOOTLOG_SLOTS 表示其后没有可写槽（满，需整扇区擦除）。
/// 无有效记录时从槽 0 开始找。
pub fn bootlog_next_write_slot(sector: &[u8]) -> usize {
    let mut slot = match bootlog_scan(sector) {
        Some((_, next)) => next,
        None => 0,
    };
    while slot < BOOTLOG_SLOTS {
        match slot_bytes(sector, slot) {
            Some(bytes) if slot_erased(bytes) => return slot,
            Some(_) => slot += 1,
            None => break,
        }
    }
    BOOTLOG_SLOTS
}

/// HardFault data 打包：PC(4) + HFSR(4) + CFSR(4)
pub fn hardfault_data(pc: u32, hfsr: u32, cfsr: u32) -> [u8; 12] {
    let mut d = [0u8; 12];
    d[0..4].copy_from_slice(&pc.to_le_bytes());
    d[4..8].copy_from_slice(&hfsr.to_le_bytes());
    d[8..12].copy_from_slice(&cfsr.to_le_bytes());
    d
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec;

    fn stage_rec(stage: u8) -> [u8; BOOTLOG_SIZE] {
        bootlog_encode(KIND_STAGE_ENTER, stage, RST_CODE_POR, 0, &[0; 12])
    }

    #[test]
    fn encode_decode_roundtrip() {
        let rec = bootlog_encode(KIND_PANIC, 3, RST_CODE_IWDG, 1234, b"unwrap on No");
        let d = bootlog_decode(&rec).unwrap();
        assert_eq!(d.kind, KIND_PANIC);
        assert_eq!(d.stage, 3);
        assert_eq!(d.reason, RST_CODE_IWDG);
        assert_eq!(d.line, 1234);
        assert_eq!(&d.data[..6], b"unwrap");
    }

    #[test]
    fn decode_rejects_corruption() {
        let mut rec = stage_rec(1);
        rec[6] = 9; // 破坏 stage 不更新 CRC
        assert_eq!(bootlog_decode(&rec), None);
        rec = stage_rec(1);
        rec[0] = 0xFF; // 破坏 magic（=擦除后的空槽形态之一）
        assert_eq!(bootlog_decode(&rec), None);
        // 空槽（0xFF）
        let erased = [0xFF; BOOTLOG_SIZE];
        assert_eq!(bootlog_decode(&erased), None);
    }

    #[test]
    fn periph_fail_record_roundtrip() {
        let mut d = [0u8; 12];
        d[0] = PERIPH_IMU;
        d[1..7].copy_from_slice(b"bad id");
        let rec = bootlog_encode(KIND_PERIPH_FAIL, 6, RST_CODE_POR, 0, &d);
        let r = bootlog_decode(&rec).unwrap();
        assert_eq!(r.kind, KIND_PERIPH_FAIL);
        assert_eq!(r.stage, 6);
        assert_eq!(r.data[0], PERIPH_IMU);
        assert_eq!(&r.data[1..7], b"bad id");
        assert_eq!(periph_name(PERIPH_IMU), "IMU");
        assert_eq!(periph_name(PERIPH_MAG), "MAGNETOMETER");
        assert_eq!(periph_name(0), "UNKNOWN");
    }

    /// 原因码映射完整文案（产品审查 2026-12-21：11B 截断 → 原因码），
    /// FAIL_NONE=0 保留；常见文案非空且关键码不撞名
    #[test]
    fn fail_reason_names() {
        assert_eq!(FAIL_NONE, 0);
        assert_eq!(fail_reason_name(FAIL_INIT), "init failed");
        assert_eq!(fail_reason_name(FAIL_I2C_BUSY_TIMEOUT), "I2C bus busy timeout");
        assert_eq!(fail_reason_name(FAIL_I2C_NACK), "I2C NACK");
        assert_eq!(fail_reason_name(FAIL_BAD_MAG_ID), "bad mag id");
        assert_eq!(fail_reason_name(FAIL_GYRO_ACCEL_CAL), "gyro+accel calibration failed");
        assert_eq!(fail_reason_name(FAIL_CONFIG_MISMATCH), "config mismatch");
        assert_eq!(fail_reason_name(FAIL_SAMPLE_TIMEOUT), "sample timeout");
        assert_eq!(fail_reason_name(200), "unknown");
        // 每个已定义码都映射到非 "unknown" 文案
        for c in [FAIL_INIT, FAIL_I2C_BUSY_TIMEOUT, FAIL_I2C_NACK, FAIL_BAD_ID, FAIL_BAD_MAG_ID,
            FAIL_NOT_READY, FAIL_I2C, FAIL_GYRO_CAL, FAIL_ACCEL_CAL, FAIL_GYRO_ACCEL_CAL,
            FAIL_CONFIG_MISMATCH, FAIL_SAMPLE_TIMEOUT, FAIL_ADC_ENABLE_TIMEOUT,
            FAIL_ADC_CAL_TIMEOUT, FAIL_IWDG_TIMEOUT, FAIL_FLASH_ERASE, FAIL_FLASH_PROGRAM] {
            assert_ne!(fail_reason_name(c), "unknown", "code {} 未映射", c);
        }
    }

    /// #53：复位记录 Flash 失败走 boot_fail_wait（不再 panic）——
    /// 新增 PERIPH_FLASH 与 FAIL_FLASH_ERASE/PROGRAM 映射可回放
    #[test]
    fn flash_fail_names() {
        assert_eq!(periph_name(PERIPH_FLASH), "FLASH");
        assert_eq!(fail_reason_name(FAIL_FLASH_ERASE), "flash erase failed");
        assert_eq!(fail_reason_name(FAIL_FLASH_PROGRAM), "flash program failed");
        // 组合出的串口首行（固件 boot_fail_wait 的格式）
        let mut d = [0u8; 12];
        d[0] = PERIPH_FLASH;
        d[1] = FAIL_FLASH_ERASE;
        let rec = bootlog_encode(KIND_PERIPH_FAIL, 7, RST_CODE_POR, 0, &d);
        let r = bootlog_decode(&rec).unwrap();
        assert_eq!(r.data[0], PERIPH_FLASH);
        assert_eq!(r.data[1], FAIL_FLASH_ERASE);
        // 组合出的串口首行（固件 boot_fail_wait 的格式；不用 std format!，
        // 按字段逐一断言）
        let mut line: heapless::String<64> = heapless::String::new();
        use core::fmt::Write as _;
        let _ = write!(
            line,
            "BOOT FAIL: {} {}",
            periph_name(r.data[0]),
            fail_reason_name(r.data[1])
        );
        assert_eq!(line.as_str(), "BOOT FAIL: FLASH flash erase failed");
    }

    /// 阶段号映射文案（产品审查 2026-12-21：S1a~S1d 回放不能只打数字）
    #[test]
    fn stage_names_s1_detail() {
        assert_eq!(stage_name(STAGE_S1A_PWR_ENTER), "S1a pwr freeze enter");
        assert_eq!(stage_name(STAGE_S1B_PWR_DONE), "S1b pwr freeze done");
        assert_eq!(stage_name(STAGE_S1C_RCC_ENTER), "S1c rcc freeze enter");
        assert_eq!(stage_name(STAGE_S1D_RCC_DONE), "S1d rcc freeze done");
        assert_eq!(stage_name(0), "S0 early uart+led");
        assert_eq!(stage_name(6), "S6 I2C1+IMU");
        assert_eq!(stage_name(99), "S?");
        // 0..=15 全部有映射且非 "S?"
        for s in STAGE_MIN..=STAGE_MAX {
            assert_ne!(stage_name(s), "S?", "stage {} 未映射", s);
        }
    }

    #[test]
    fn hardfault_data_packs_registers() {
        let d = hardfault_data(0x0801_2345, 0x4000_0000, 0x0200_0000);
        assert_eq!(u32::from_le_bytes([d[0], d[1], d[2], d[3]]), 0x0801_2345);
        let rec = bootlog_encode(KIND_HARDFAULT, 2, RST_CODE_PIN, 0, &d);
        let dd = bootlog_decode(&rec).unwrap();
        let pc = u32::from_le_bytes([dd.data[0], dd.data[1], dd.data[2], dd.data[3]]);
        assert_eq!(pc, 0x0801_2345);
        let hfsr = u32::from_le_bytes([dd.data[4], dd.data[5], dd.data[6], dd.data[7]]);
        assert_eq!(hfsr, 0x4000_0000);
    }

    /// 追加写入后扫描：取最后一条有效记录 + 下一槽位
    #[test]
    fn scan_finds_last_valid() {
        let mut sector = vec![0xFFu8; 0x2_0000];
        for s in 0..=4u8 {
            let off = BOOTLOG_BASE_OFF + s as usize * BOOTLOG_SIZE;
            let rec = stage_rec(s);
            sector[off..off + BOOTLOG_SIZE].copy_from_slice(&rec);
        }
        let (rec, next) = bootlog_scan(&sector).unwrap();
        assert_eq!(rec.stage, 4, "应取最后一条有效记录");
        assert_eq!(rec.kind, KIND_STAGE_ENTER);
        assert_eq!(next, 5, "下一写入槽位");
    }

    /// 中间槽损坏不阻断后续有效记录的读取
    #[test]
    fn scan_skips_corrupt_middle_slot() {
        let mut sector = vec![0xFFu8; 0x2_0000];
        for s in 0..=3u8 {
            let off = BOOTLOG_BASE_OFF + s as usize * BOOTLOG_SIZE;
            let rec = if s == 2 {
                // 槽 2 写坏（例如擦写中掉电）：magic 撕裂
                let mut r = stage_rec(s);
                r[1] = 0xAB;
                r
            } else {
                stage_rec(s)
            };
            sector[off..off + BOOTLOG_SIZE].copy_from_slice(&rec);
        }
        let (rec, next) = bootlog_scan(&sector).unwrap();
        assert_eq!(rec.stage, 3);
        assert_eq!(next, 4);
    }

    /// 空扇区（擦除态）扫描返回 None
    #[test]
    fn scan_empty_sector_is_none() {
        let sector = [0xFFu8; 0x2_0000];
        assert_eq!(bootlog_scan(&sector), None);
    }

    /// 全零（未初始化 RAM/Flash 残留）也视作无记录
    #[test]
    fn scan_zeroed_sector_is_none() {
        let sector = [0u8; 0x2_0000];
        assert_eq!(bootlog_scan(&sector), None);
    }

    /// 撕裂槽（写入中掉电）：下一可写槽跳过它，落到后面第一个擦除态槽
    #[test]
    fn next_slot_skips_torn_tail() {
        let mut sector = vec![0xFFu8; 0x2_0000];
        for s in 0..=2u8 {
            let off = BOOTLOG_BASE_OFF + s as usize * BOOTLOG_SIZE;
            sector[off..off + BOOTLOG_SIZE].copy_from_slice(&stage_rec(s));
        }
        // 槽 3 撕裂：部分字节已编程但 CRC 无效
        let off3 = BOOTLOG_BASE_OFF + 3 * BOOTLOG_SIZE;
        sector[off3] = 0x50;
        sector[off3 + 1] = 0x42;
        assert_eq!(bootlog_next_write_slot(&sector), 4);
        // 正常追加：紧跟最后一条
        sector[off3] = 0xFF;
        sector[off3 + 1] = 0xFF;
        assert_eq!(bootlog_next_write_slot(&sector), 3);
    }

    /// 无有效记录：擦除态 → 0；开头有垃圾槽 → 跳到第一个擦除态槽
    #[test]
    fn next_slot_without_valid_record() {
        let sector = vec![0xFFu8; 0x2_0000];
        assert_eq!(bootlog_next_write_slot(&sector), 0);
        let mut sector = vec![0xFFu8; 0x2_0000];
        sector[BOOTLOG_BASE_OFF] = 0x00;
        assert_eq!(bootlog_next_write_slot(&sector), 1);
    }

    /// 末尾之后没有擦除态槽 → 返回 BOOTLOG_SLOTS（满）
    #[test]
    fn next_slot_full_when_no_erased_left() {
        let mut sector = vec![0x00u8; 0x2_0000];
        let off = BOOTLOG_BASE_OFF + 5 * BOOTLOG_SIZE;
        sector[off..off + BOOTLOG_SIZE].copy_from_slice(&stage_rec(5));
        assert_eq!(bootlog_next_write_slot(&sector), BOOTLOG_SLOTS);
        assert!(bootlog_full(bootlog_next_write_slot(&sector)));
    }

    /// 写满判定：下一槽位到达槽数上限即满（固件此时整扇区擦除重头追加）
    #[test]
    fn full_boundary() {
        assert!(!bootlog_full(0));
        assert!(bootlog_full(BOOTLOG_SLOTS));
    }

    /// S1 细阶段（12~15）编解码：旧固件记录（stage ≤ 11）与新细阶段
    /// 记录都能解码——扫描不能因细阶段号越界把整条链路读断
    #[test]
    fn s1_detail_stages_roundtrip() {
        let cases = [
            (STAGE_S1A_PWR_ENTER, "pwr enter"),
            (STAGE_S1B_PWR_DONE, "pwr done"),
            (STAGE_S1C_RCC_ENTER, "rcc enter"),
            (STAGE_S1D_RCC_DONE, "rcc done"),
        ];
        for (stage, tag) in cases {
            let rec = bootlog_encode(KIND_STAGE_ENTER, stage, RST_CODE_POR, 0, &[0; 12]);
            let d = bootlog_decode(&rec).unwrap();
            assert_eq!(d.kind, KIND_STAGE_ENTER);
            assert_eq!(d.stage, stage, "{}", tag);
        }
        // 越界阶段号仍然拒绝（+1 超过 STAGE_MAX）
        let bad = bootlog_encode(KIND_STAGE_ENTER, STAGE_MAX + 1, RST_CODE_POR, 0, &[0; 12]);
        assert!(bootlog_decode(&bad).is_none());
    }

    /// 扫描链路里混入细阶段记录：最后一条有效记录仍能被读到
    #[test]
    fn scan_mixed_with_detail_stages() {
        let mut sector = vec![0xFFu8; 0x2_0000];
        for s in [3u8, STAGE_S1A_PWR_ENTER, STAGE_S1C_RCC_ENTER] {
            let off = BOOTLOG_BASE_OFF + s as usize % 16 * BOOTLOG_SIZE;
            sector[off..off + BOOTLOG_SIZE]
                .copy_from_slice(&bootlog_encode(KIND_STAGE_ENTER, s, RST_CODE_POR, 0, &[0; 12]));
        }
        let (rec, next) = bootlog_scan(&sector).unwrap();
        assert_eq!(rec.stage, STAGE_S1C_RCC_ENTER);
        assert!(next > 0);
    }
}
