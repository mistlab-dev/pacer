/* STM32H743ZIT6（鹿小班 LXB743ZI-P1，issue #31 已确认真机板型；2MB Flash @0x08000000, 128KB DTCMRAM @0x20000000, 512KB AXI SRAM @0x24000000）
 *
 * 存储扇区布局（均不得被程序覆盖）：
 *   dual-bank:  bank2 扇区 0 (0x08100000) IMU 零偏
 *               bank2 扇区 1 (0x08120000) 运行时参数 (#25)
 *               bank2 扇区 2 (0x08140000) #39 复位原因记录
 *               bank2 扇区 3 (0x08160000) #45 启动记录（追加式, bootlog.rs）
 *   单 bank:    bank1 扇区 14 (0x081C0000) 参数, 扇区 15 (0x081E0000) 零偏
 *
 * issue #45 审查修复：原 LENGTH = 1920K 只排除了末尾 128KB (0x081E0000)，
 * 0x08100000–0x081DFFFF（bank2 扇区 0–6 与单 bank 参数扇区 14）仍在 FLASH
 * 段内，固件涨过 1MB 后会覆盖零偏/参数/#39/#45 记录。注释里"bank2 不在
 * FLASH 段内"的说法不成立。现把可用范围限制为 bank1 的 1MB
 * (0x08000000–0x080FFFFF)，上述存储扇区全部排除在链接分配之外。
 * 当前 release 镜像约 147KB，远小于 1MB。 */
MEMORY
{
    FLASH (rx)   : ORIGIN = 0x08000000, LENGTH = 1024K
    DTCMRAM (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
    RAM (rwx)    : ORIGIN = 0x24000000, LENGTH = 512K
}
