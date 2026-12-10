/* STM32H743VITx: 2MB Flash @0x08000000, 128KB DTCMRAM @0x20000000, 512KB AXI SRAM @0x24000000
 * 注: flash 末尾 128KB (0x081E0000) 预留给 IMU 零偏持久化扇区 (见 firmware/src/main.rs
 * bias_flash_save), 不参与链接分配, 固件最多可用 1920KB。 */
MEMORY
{
    FLASH (rx)   : ORIGIN = 0x08000000, LENGTH = 1920K
    DTCMRAM (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
    RAM (rwx)    : ORIGIN = 0x24000000, LENGTH = 512K
}
