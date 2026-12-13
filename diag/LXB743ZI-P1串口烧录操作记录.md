# 鹿小班 LXB743ZI-P1 串口烧录操作记录

## 这次解决的关键
- 目标板：鹿小班 LXB743ZI-P1，主控 STM32H743ZIT6。
- 使用微雪 CH347T，串口下载必须切到 M0 或 M1 的 UART 模式；M3 是 JTAG/SWD 模式，不能用 COM3/4 这类普通串口方式烧录。
- 这次最终在 M0 模式下使用 COM3 成功读到 Bootloader：Bootloader 版本 0x31，Chip ID 0x450，确认 STM32H74xxx/75xxx，Flash 2048 KiB。

## 正确进入 Bootloader 的按键时序
这块板 BOOT0 和 RESET 都是按键，不是只按复位，也不是两个一起松开：
1. 先按住 BOOT0 键不松开。
2. 保持 BOOT0 按住，按一下 RESET 键，然后立刻松开 RESET。
3. BOOT0 继续保持约 0.5 秒。
4. 在 BOOT0 仍按住或刚松开的窗口内，让串口软件发送 115200、8E1 的连接。
5. 成功识别后再烧录；烧完退出 Bootloader，BOOT0 恢复低电平，按一次 RESET 启动用户程序。

## 串口接线
- CH347 TXD1 接板上 USART1_RX / PA10。
- CH347 RXD1 接板上 USART1_TX / PA9。
- GND 接 GND；转换器 3.3V 可按官方原理图供电，禁止把转换器 5V 接到板上 +5V 或 BOOT0。
- CTS、RTS、NRST 手动串口 ISP 不接；不要裸接 RTS→NRST 来碰运气。
- 针位只以 LXB743ZI-P1 官方原理图为准：2×4P 中 1=SWCLK/PA14，2=SWDIO/PA13，3=GND，4=+5V，5=USART1_RX/PA10，6=USART1_TX/PA9，7=NRST，8=3.3V。

## 常见误判
- 红灯亮只代表供上电，不代表 BOOT0 是 3.3V，也不代表进入了 Bootloader。
- CH347 TX 灯闪只代表转换器在发数据，不代表 STM32 回了 0x79 应答。
- COM 口变化、M0/M1/M2 拨码、TX/RX 交叉都试过仍 timeout 时，优先查 BOOT0 按键时序、BOOT_ADD1/RDP 选项字节，不要再无目的地换针或接 RST。
