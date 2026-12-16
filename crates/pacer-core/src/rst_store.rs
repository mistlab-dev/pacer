//! #39 复位记录持久化（纯逻辑，固件 init 写 bank1 扇区 / confirm 改写）
//!
//! 记录格式 16B：magic(4) + version(1) + 复位原因码(1) + abnormal(1) +
//! reserved(1) + crc32(4)。放 core 是为了规则可 host 单测——固件侧只做
//! Flash 擦写，不做决策。

/// 记录尺寸（字节）
pub const RSTREC_SIZE: usize = 16;
const RSTREC_MAGIC: u32 = 0x5253_5450; // "PRST" LE
const RSTREC_VERSION: u8 = 1;

/// 复位原因码（与固件 RCC.RSR 分类一一对应）
pub const RST_CODE_POR: u8 = 0;
pub const RST_CODE_PIN: u8 = 1;
pub const RST_CODE_SW: u8 = 2;
pub const RST_CODE_BOR: u8 = 3;
pub const RST_CODE_WWDG: u8 = 4;
pub const RST_CODE_IWDG: u8 = 5;
pub const RST_CODE_OTHER: u8 = 6;

/// confirm 改写持久化记录用的原因码：地面确认属软件动作（abnormal=0）
pub const RST_CODE_CONFIRMED: u8 = RST_CODE_SW;

use crate::bias_store::crc32;

/// 编码一条复位记录
pub fn rst_encode(code: u8, abnormal: bool) -> [u8; RSTREC_SIZE] {
    let mut buf = [0u8; RSTREC_SIZE];
    buf[0..4].copy_from_slice(&RSTREC_MAGIC.to_le_bytes());
    buf[4] = RSTREC_VERSION;
    buf[5] = code;
    buf[6] = abnormal as u8;
    // buf[7] reserved
    let crc = crc32(&buf[0..8]);
    buf[8..12].copy_from_slice(&crc.to_le_bytes());
    buf
}

/// 解码一条复位记录；magic/版本/CRC/原因码任一无效即 None（视作无记录）
pub fn rst_decode(buf: &[u8; RSTREC_SIZE]) -> Option<(u8, bool)> {
    if u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]) != RSTREC_MAGIC {
        return None;
    }
    if buf[4] != RSTREC_VERSION {
        return None;
    }
    let crc = u32::from_le_bytes([buf[8], buf[9], buf[10], buf[11]]);
    if crc32(&buf[0..8]) != crc {
        return None;
    }
    if buf[5] > RST_CODE_OTHER {
        return None;
    }
    Some((buf[5], buf[6] != 0))
}

/// 本次上电应写入持久化记录的内容（#39，c-wind 三审定稿规则）：
///   1. 本次异常 → 写本次（异常必落盘——否则"已有正常记录 + 本次看门狗
///      复位"时异常不落盘，再下一次正常上电即可未确认解锁）；
///   2. 上次异常未确认且本次正常 → 保留上次（正常上电不得洗掉未确认
///      异常，否则锁在"再下一次上电"又被绕过）；
///   3. 其余（上次正常/已确认/无记录）→ 写本次——记录反映最近一次
///      复位类型，不一直保留更早那条。
/// 锁的唯一出口是地面 `confirm`（改写为已确认记录，规则 3 恢复生效）。
pub fn rst_next_record(
    prev: Option<(u8, bool)>,
    this_code: u8,
    this_abnormal: bool,
) -> [u8; RSTREC_SIZE] {
    match prev {
        Some((code, abnormal)) if abnormal && !this_abnormal => rst_encode(code, abnormal),
        _ => rst_encode(this_code, this_abnormal),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn encode_decode_roundtrip() {
        let rec = rst_encode(RST_CODE_IWDG, true);
        assert_eq!(rst_decode(&rec), Some((RST_CODE_IWDG, true)));
        let rec = rst_encode(RST_CODE_POR, false);
        assert_eq!(rst_decode(&rec), Some((RST_CODE_POR, false)));
    }

    #[test]
    fn decode_rejects_corruption() {
        let mut rec = rst_encode(RST_CODE_IWDG, true);
        rec[5] = RST_CODE_SW; // 破坏内容不更新 CRC
        assert_eq!(rst_decode(&rec), None);
        rec = rst_encode(RST_CODE_POR, false);
        rec[0] = 0xFF; // 破坏 magic
        assert_eq!(rst_decode(&rec), None);
    }

    /// 规则 1：本次异常必写，即使覆盖旧正常记录
    #[test]
    fn abnormal_this_boot_always_written() {
        let prev = rst_encode(RST_CODE_POR, false);
        let prev = rst_decode(&prev);
        let rec = rst_next_record(prev, RST_CODE_IWDG, true);
        assert_eq!(rst_decode(&rec), Some((RST_CODE_IWDG, true)));
    }

    /// 规则 1（三审漏洞回归）：上次正常 + 本次看门狗 → 异常必须落盘，
    /// 否则再下一次正常上电读到旧正常记录即可未确认解锁
    #[test]
    fn watchdog_after_normal_record_persists_abnormal() {
        // 上电链：正常 → 看门狗 → 正常。第二次上电（看门狗）必须把
        // 异常写进记录，第三次上电（正常）读到的仍是异常。
        let rec1 = rst_next_record(None, RST_CODE_POR, false);
        let prev = rst_decode(&rec1);
        // 第二次上电：看门狗复位（异常）
        let rec2 = rst_next_record(prev, RST_CODE_IWDG, true);
        assert_eq!(rst_decode(&rec2), Some((RST_CODE_IWDG, true)));
        // 第三次上电：正常上电（规则 2，保留异常未确认）
        let prev = rst_decode(&rec2);
        let rec3 = rst_next_record(prev, RST_CODE_POR, false);
        assert_eq!(
            rst_decode(&rec3),
            Some((RST_CODE_IWDG, true)),
            "正常上电不得洗掉未确认的异常记录"
        );
        // 第四次上电：仍正常，锁依旧（从记录恢复）
        let prev = rst_decode(&rec3);
        let rec4 = rst_next_record(prev, RST_CODE_POR, false);
        assert_eq!(rst_decode(&rec4), Some((RST_CODE_IWDG, true)));
    }

    /// 规则 2 + 出口：confirm 直接改写为已确认（固件 idle 任务不走
    /// next_record——确认是显式地面动作，必须无条件覆盖），改写后记录
    /// 恢复"每次上电更新"。
    #[test]
    fn confirm_clears_lock_then_record_updates() {
        // 异常落盘（前置）
        let _ = rst_next_record(None, RST_CODE_IWDG, true);
        // confirm：地面显式动作，无条件改写为已确认（固件 idle 直接 encode）
        let rec = rst_encode(RST_CODE_CONFIRMED, false);
        assert_eq!(rst_decode(&rec), Some((RST_CODE_CONFIRMED, false)));
        // 之后正常上电：正常更新（不再保留旧记录）
        let prev = rst_decode(&rec);
        let rec = rst_next_record(prev, RST_CODE_PIN, false);
        assert_eq!(rst_decode(&rec), Some((RST_CODE_PIN, false)));
    }

    /// 规则 3：正常链路上记录反映最近一次复位（不一直保留更早那条）
    #[test]
    fn record_reflects_latest_reset() {
        let rec = rst_next_record(None, RST_CODE_POR, false);
        let prev = rst_decode(&rec);
        let rec = rst_next_record(prev, RST_CODE_PIN, false);
        assert_eq!(rst_decode(&rec), Some((RST_CODE_PIN, false)));
    }

    /// 规则 1 边界：上次异常未确认 + 本次也异常 → 写本次（新异常覆盖，
    /// 锁来源=本次原因+记录，二者一致）
    #[test]
    fn abnormal_overwrites_stale_abnormal() {
        let rec = rst_next_record(Some((RST_CODE_BOR, true)), RST_CODE_IWDG, true);
        assert_eq!(rst_decode(&rec), Some((RST_CODE_IWDG, true)));
    }
}
