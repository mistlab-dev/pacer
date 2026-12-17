/* STM32H743（2MB Flash @0x08000000, 128KB DTCMRAM @0x20000000, 512KB AXI SRAM @0x24000000）
 * 板型未确认：VITx 与 ZIT6 两种写法并存（README vs 真机诊断记录），确认前不动链接布局与外设引脚（issue #31）。
 * 注: flash 末尾 128KB (0x081E0000) 预留给 IMU 零偏持久化扇区 (见 firmware/src/main.rs
 * bias_flash_save), 不参与链接分配, 固件最多可用 1920KB。
 * 注: bank2 扇区 2 (0x08140000, 128KB) 预留给 #39 复位原因记录
 * (issue #45 更正: 不能放 bank1 程序区), bank2 扇区 3 (0x08160000,
 * 128KB) 预留给 #45 启动记录 (追加式, bootlog.rs)。bank2 不在 FLASH
 * 段内, 天然不参与链接分配。bank2 扇区 0/1 分别是零偏/参数记录。 */
MEMORY
{
    FLASH (rx)   : ORIGIN = 0x08000000, LENGTH = 1920K
    DTCMRAM (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
    RAM (rwx)    : ORIGIN = 0x24000000, LENGTH = 512K
}
