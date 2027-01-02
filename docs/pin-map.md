# PACER 引脚分配表（鹿小班 LXB743ZI-P1 / STM32H743ZIT6）

依据：
- `LXB743ZI-P1原理图.pdf`（核心板版本 V2.0）：U9、U10 两组 2×30 2.54 mm 排针逐脚定义，板载外设网络，H1 烧录排针。
- `STM32H743ZI_datasheet.pdf`（DS12110 Rev 11）Table 10 引脚复用功能表、引脚定义表（ADC 通道）。
- 当前 master `3eb0bd3c` 上的 `firmware/src/main.rs` 实际初始化代码，包括默认关闭的 `flow_pmw3901` feature。

---

## 1. 板级排针位置说明

- 核心板只有 **U9、U10 两组 2×30 排针（2.54 mm）** 对外引出 IO。
- **U9 位于板子上边缘一侧，U10 位于下边缘一侧**（按背面丝印图标注；背面视角与正面左右镜像）：
  - 两组排针的 **1/2 脚都在同一端**：靠近正面右侧的 Type-C、RST/BOOT 按键、H1 烧录排针；
  - **59/60 脚在另一端**：靠近正面左侧的摄像头 FPC、LCD FPC 与 TF 卡座一侧。
- 排针脚号规律：每一列的上排为奇数脚、下排为偶数脚（U9 为 1/2、3/4……59/60 共 30 列；U10 相同）。下表直接用 `U9-脚号` / `U10-脚号` 表示实际位置。
- 另有一组 **H1 2×4P 卧贴排针**：SWDIO(PA13)、SWCLK(PA14)、RST、3.3V、+5V、GND、TXD(PA9/USART1_TX)、RXD(PA10/USART1_RX)。其中 PA9/PA10 与 U10-6/U10-5 是同一网络，不能当作两路串口用。

> 电源脚：U9-1/2 为 3.3V，U9-3/4 为 +5V，U9-12 为 VREF（模拟参考，默认经 R1 0Ω 接 VDDA），U9-13/14、U10-1/2/3/4 为 GND，U10-13 为 VBAT（备份电源）。这些脚不是 GPIO，禁止当普通 IO 分配。

---

## 2. 当前固件已占用（`firmware/src/main.rs`）

| 引脚 | U9/U10 位置 | 功能 | 外设 / 模式 | 说明 |
|---|---|---|---|---|
| PG7 | U10-53 | 板载用户 LED1 | GPIO 推挽输出（AHB4 GPIOG 时钟） | 启动灯语、运行状态；早期 `early_pg7_init` 直接配 MODER/BSRR |
| PA9 | U10-6（并接 H1 TXD） | USART1_TX | AF7 | CLI / 调试串口 115200 |
| PA10 | U10-5（并接 H1 RXD） | USART1_RX | AF7 | CLI / 调试串口 115200 |
| PD8 | U9-49 | USART3_TX | AF7 | 遥控 / 无线回传 |
| PD9 | U9-50 | USART3_RX | AF7 | 遥控 / 无线回传 |
| PB6 | U10-26 | I2C1_SCL | AF4 开漏 | IMU（ICM20948）与 ToF 共用 I2C1 |
| PB7 | U10-23 | I2C1_SDA | AF4 开漏 | IMU（ICM20948）与 ToF 共用 I2C1 |
| PA8 | U10-47 | TIM1_CH1 | AF1 | ESC 1（FL） |
| PE11 | U9-38 | TIM1_CH2 | AF1 | ESC 2（FR） |
| PE13 | U9-40 | TIM1_CH3 | AF1 | ESC 3（RL） |
| PE14 | U9-41 | TIM1_CH4 | AF1 | ESC 4（RR） |
| PB1 | U9-26 | 电池电压采样 | 模拟输入（ADC1_INP5），GPIOB | `battery.rs` 按 R上=33kΩ / R下=10kΩ（分压比 0.2326）换算；**板载没有分压网络**，需外部加分压后再接入，ADC 脚不得直连电池 |
| PB3 | U10-27 | PMW3901 SPI1_SCK | AF5 | 仅 `flow_pmw3901` feature 启用；当前为占位引脚，上板前确认 |
| PB4 | U10-28 | PMW3901 SPI1_MISO | AF5 | 仅 `flow_pmw3901` feature 启用；当前为占位引脚，上板前确认 |
| PB5 | U10-25 | PMW3901 SPI1_MOSI | AF5 | 仅 `flow_pmw3901` feature 启用；当前为占位引脚，上板前确认 |
| PE2 | U10-20 | PMW3901 片选 CS | GPIO 推挽输出 | 软件 CS，默认拉高；仅 `flow_pmw3901` feature 启用；当前为占位引脚，上板前确认 |
| PA13 | H1（不在 U9/U10 排针上） | SWDIO | 调试保留 | 应用代码不重配 |
| PA14 | H1（不在 U9/U10 排针上） | SWCLK | 调试保留 | 应用代码不重配 |

---

## 3. 板载外设占用（不可外接复用）

| 板载外设 | 占用引脚 | U9/U10 位置 | 原理图网络 / 说明 |
|---|---|---|---|
| 用户 LED1（蓝） | PG7 | U10-53 | `LED_PG7`，经限流电阻接 LED，板载已焊接 |
| 电源 LED22（红） | — | — | 直接接 3.3V，不占 GPIO |
| W25Q64 Flash（U6，八线/四线 SPI） | PG6、PF10、PF6、PF7、PF8、PF9 | U9-58、U9-53、U9-54、U9-56、U9-55、U9-57 | `/CS=PG6`、`CLK=PF10`、`IO0=PF8`、`IO1=PF9`、`IO2=PF7`、`IO3=PF6`（OCTOSPIM/QUADSPI） |
| TF 卡座（U12） | PC8、PC9、PC10、PC11、PC12、PD2 | U10-49、U10-50、U10-41、U10-48、U10-45、U10-42 | `D0=PC8`、`D1=PC9`、`D2=PC10`、`D3=PC11`、`CK=PC12`、`CMD=PD2`（SDMMC1） |
| LCD FPC（U7，SPI6） | PG13、PG14、PG8、PG15、PG12 | U10-32、U10-29、U10-54、U10-30、U10-31 | `SCK=PG13`、`MOSI=PG14`、`NSS=PG8`、`DC=PG15`、`BL=PG12` |
| 摄像头 FPC（FPC1，24P） | PA4、PA5、PA6、PG9、PC6、PC7、PG10、PG11、PE4、PD3、PE5、PE6、PC4、PF13、PF14、PF15 | U9-17、U9-18、U9-19、U10-36、U10-51、U10-52、U10-33、U10-34、U10-18、U10-39、U10-15、U10-16、U9-21、U9-30、U9-29、U9-32 | `HSYNC=PA4`、`PIXCLK=PA6`、`VSYNC=PG9`、`D0/D1=PC6/PC7`、`D2/D3=PG10/PG11`、`D4=PE4`、`D5=PD3`、`D6/D7=PE5/PE6`、`PWDN=PF13`、`SCCB_SCL=PF14`、`SCCB_SDA=PF15`；PC4、PA5 也接 FPC1，均不可外接 |
| USB Type-C（U11） | PA11、PA12 | U9-5、U9-6 | `USB0_N=PA11`、`USB0_P=PA12`；核心板无硬件 USB 转串口电路 |
| H1 烧录排针（2×4P） | PA13、PA14、PA9、PA10、RST | 排针 U10-5/6 同时并联 PA9/PA10 | SWD + USART1 + 复位 + 电源 |
| 25 MHz 晶振 X2 | PH0、PH1 | 不在 U9/U10 排针上 | `OSC_25M_IN/OUT` |
| 32.768 kHz 晶振 X1 | PC14、PC15 | 不在 U9/U10 排针上 | `OSC_32K_IN/OUT` |
| BOOT0 按键 / RST 按键 | BOOT0（138 脚）、NRST（25 脚） | 不在 U9/U10 排针上 | 复位电路、BOOT0 10k 下拉 |

---

## 4. U9 排针完整定义（1–60 脚）

| 脚号 | 网络/引脚 | 状态 | 说明 |
|---:|---|---|---|
| 1 | 3.3V | 电源 | — |
| 2 | 3.3V | 电源 | — |
| 3 | +5V | 电源 | — |
| 4 | +5V | 电源 | — |
| 5 | PA11 | 板载 | USB Type-C `USB0_N` |
| 6 | PA12 | 板载 | USB Type-C `USB0_P` |
| 7 | PC1 | 空闲 | SPI2_MOSI(AF5) 等可作备选 |
| 8 | PC0 | 空闲 | — |
| 9 | PA1 | **预留** | 备用串口 1：UART4_RX，AF8 |
| 10 | PA0 | **预留** | 备用串口 1：UART4_TX，AF8 |
| 11 | PA2 | 空闲 | USART2_TX(AF7) 可作 GPS 备选引脚，未分配 |
| 12 | VREF | 参考电压 | 经 R1 0Ω 接 VDDA；非 GPIO |
| 13 | GND | 地 | — |
| 14 | GND | 地 | — |
| 15 | PC2_C | 空闲 | 直接模拟脚（ADC3_INP0 等），建议只作模拟用 |
| 16 | PC3_C | 空闲 | 直接模拟脚（ADC3_INP1 等），建议只作模拟用 |
| 17 | PA4 | 板载 | 摄像头 FPC `DCMI_HSYNC` |
| 18 | PA5 | 板载 | 摄像头 FPC（ADC1_INP19，不是电池采样，未使用） |
| 19 | PA6 | 板载 | 摄像头 FPC `DCMI_PIXCLK` |
| 20 | PA3 | 空闲 | USART2_RX(AF7) 可作 GPS 备选引脚，未分配 |
| 21 | PC4 | 板载 | 摄像头 FPC |
| 22 | PA7 | 空闲 | SPI1_MOSI(AF5)、SPI6_MOSI(AF8) 可作备选 |
| 23 | PB0 | 空闲 | — |
| 24 | PC5 | 空闲 | — |
| 25 | PB2 | 空闲 | SPI3_MOSI(AF7) |
| 26 | PB1 | **固件占用** | 电池电压采样 ADC1_INP5（模拟输入，GPIOB；需外部 33k/10k 分压） |
| 27 | PF12 | 空闲 | — |
| 28 | PF11 | 空闲 | SPI5_MOSI(AF5)，但 SPI5 其余信号被板载占用，不能组成完整 SPI |
| 29 | PF14 | 板载 | 摄像头 `SCCB_SCL`（也是 I2C4_SCL AF4） |
| 30 | PF13 | 板载 | 摄像头 `CAMERAPWDN` |
| 31 | PG0 | 空闲 | — |
| 32 | PF15 | 板载 | 摄像头 `SCCB_SDA`（也是 I2C4_SDA AF4） |
| 33 | PE7 | **预留** | 备用串口 2：UART7_RX，AF7 |
| 34 | PG1 | 空闲 | — |
| 35 | PE8 | **预留** | 备用串口 2：UART7_TX，AF7 |
| 36 | PE9 | 空闲 | UART7_RTS(AF7) 可选流控，未分配 |
| 37 | PE10 | 空闲 | UART7_CTS(AF7) 可选流控，未分配 |
| 38 | PE11 | **固件占用** | TIM1_CH2，AF1，ESC 2（FR） |
| 39 | PE12 | 空闲 | SPI4_SCK(AF5)，但 SPI4 其余信号被板载占用，不能组成完整 SPI |
| 40 | PE13 | **固件占用** | TIM1_CH3，AF1，ESC 3（RL） |
| 41 | PE14 | **固件占用** | TIM1_CH4，AF1，ESC 4（RR） |
| 42 | PB11 | 空闲 | I2C2_SDA(AF4) 可作备选；USART3_RX(alt) 因 USART3 已用 PD8/PD9 不可再作独立串口 |
| 43 | PE15 | 空闲 | — |
| 44 | PB10 | 空闲 | I2C2_SCL(AF4) 可作备选；USART3_TX(alt) 因 USART3 已用 PD8/PD9 不可再作独立串口 |
| 45 | PB14 | **预留** | 备用 SPI2_MISO，AF5 |
| 46 | PB13 | **预留** | 备用 SPI2_SCK，AF5 |
| 47 | PB12 | **预留** | 备用 SPI2 软件片选 CS（GPIO 输出；SPI2_NSS AF5 可选） |
| 48 | PB15 | **预留** | 备用 SPI2_MOSI，AF5 |
| 49 | PD8 | **固件占用** | USART3_TX，AF7，遥控/无线 |
| 50 | PD9 | **固件占用** | USART3_RX，AF7，遥控/无线 |
| 51 | PD10 | 空闲 | — |
| 52 | PD11 | 空闲 | — |
| 53 | PF10 | 板载 | W25Q64 `CLK` |
| 54 | PF6 | 板载 | W25Q64 `IO3`（/HOLD/RESET） |
| 55 | PF8 | 板载 | W25Q64 `IO0`（DI） |
| 56 | PF7 | 板载 | W25Q64 `IO2`（/WP） |
| 57 | PF9 | 板载 | W25Q64 `IO1`（DO） |
| 58 | PG6 | 板载 | W25Q64 `/CS` |
| 59 | PD12 | **预留** | 备用 I2C（I2C4_SCL），AF4 |
| 60 | PD13 | **预留** | 备用 I2C（I2C4_SDA），AF4 |

---

## 5. U10 排针完整定义（1–60 脚）

| 脚号 | 网络/引脚 | 状态 | 说明 |
|---:|---|---|---|
| 1 | GND | 地 | — |
| 2 | GND | 地 | — |
| 3 | GND | 地 | — |
| 4 | GND | 地 | — |
| 5 | PA10 | **固件占用** | USART1_RX，AF7，调试/CLI（与 H1 RXD 同网络） |
| 6 | PA9 | **固件占用** | USART1_TX，AF7，调试/CLI（与 H1 TXD 同网络） |
| 7 | PC13 | 空闲 | 普通 GPIO |
| 8 | PF0 | **预留** | 气压计 I2C2_SDA，AF4 |
| 9 | PF1 | **预留** | 气压计 I2C2_SCL，AF4 |
| 10 | PF2 | 空闲 | I2C2_SMBA(AF4) 可选，未分配 |
| 11 | PF4 | 空闲 | — |
| 12 | PF3 | 空闲 | — |
| 13 | VBAT | 电源 | 备份域电源脚，非 GPIO、非电池采样 |
| 14 | PF5 | 空闲 | — |
| 15 | PE5 | 板载 | 摄像头 FPC `DCMI_D6` |
| 16 | PE6 | 板载 | 摄像头 FPC `DCMI_D7` |
| 17 | PE3 | 空闲 | — |
| 18 | PE4 | 板载 | 摄像头 FPC `DCMI_D4` |
| 19 | PB8 | 空闲 | I2C1_SCL(U10)/I2C4_SCL(AF6)/UART4_RX(AF8) 备选，未分配 |
| 20 | PE2 | **固件占用** | PMW3901 软件 CS（GPIO 输出）；仅 `flow_pmw3901` feature 启用；**占位引脚，上板前确认** |
| 21 | PE0 | 空闲 | UART8_RX(AF8) 备选，未分配 |
| 22 | PB9 | 空闲 | I2C1_SDA/I2C4_SDA/UART4_TX 备选，未分配 |
| 23 | PB7 | **固件占用** | I2C1_SDA，AF4 开漏，IMU/ToF |
| 24 | PE1 | 空闲 | UART8_TX(AF8) 备选，未分配 |
| 25 | PB5 | **固件占用** | PMW3901 SPI1_MOSI，AF5；仅 `flow_pmw3901` feature 启用 |
| 26 | PB6 | **固件占用** | I2C1_SCL，AF4 开漏，IMU/ToF |
| 27 | PB3 | **固件占用** | PMW3901 SPI1_SCK，AF5；仅 `flow_pmw3901` feature 启用 |
| 28 | PB4 | **固件占用** | PMW3901 SPI1_MISO，AF5；仅 `flow_pmw3901` feature 启用 |
| 29 | PG14 | 板载 | LCD FPC `SPI6_MOSI` |
| 30 | PG15 | 板载 | LCD FPC `LCD_DC` |
| 31 | PG12 | 板载 | LCD FPC `LCD_BL` |
| 32 | PG13 | 板载 | LCD FPC `SPI6_SCK` |
| 33 | PG10 | 板载 | 摄像头 FPC `DCMI_D2` |
| 34 | PG11 | 板载 | 摄像头 FPC `DCMI_D3` |
| 35 | PD7 | **预留** | GPS PPS 秒脉冲（GPIO 输入 / EXTI7，可选） |
| 36 | PG9 | 板载 | 摄像头 FPC `DCMI_VSYNC` |
| 37 | PD5 | **预留** | GPS USART2_TX，AF7 |
| 38 | PD6 | **预留** | GPS USART2_RX，AF7 |
| 39 | PD3 | 板载 | 摄像头 FPC `DCMI_D5` |
| 40 | PD4 | 空闲 | — |
| 41 | PC10 | 板载 | TF 卡 `SDMMC1_D2` |
| 42 | PD2 | 板载 | TF 卡 `SDMMC1_CMD` |
| 43 | PD1 | 空闲 | UART4_TX(AF8) 备选；因 UART4 已分配 PA0/PA1，不可同时启用 |
| 44 | PA15 | 空闲 | SPI1_NSS(AF5，硬件 NSS 备选)、复位默认 JTDI；未分配 |
| 45 | PC12 | 板载 | TF 卡 `SDMMC1_CK` |
| 46 | PD0 | 空闲 | UART4_RX(AF8) 备选；因 UART4 已分配 PA0/PA1，不可同时启用 |
| 47 | PA8 | **固件占用** | TIM1_CH1，AF1，ESC 1（FL） |
| 48 | PC11 | 板载 | TF 卡 `SDMMC1_D3` |
| 49 | PC8 | 板载 | TF 卡 `SDMMC1_D0` |
| 50 | PC9 | 板载 | TF 卡 `SDMMC1_D1` |
| 51 | PC6 | 板载 | 摄像头 FPC `DCMI_D0` |
| 52 | PC7 | 板载 | 摄像头 FPC `DCMI_D1` |
| 53 | PG7 | **固件占用** | 板载用户 LED1（推挽输出）；不要外接模块 |
| 54 | PG8 | 板载 | LCD FPC `SPI6_NSS` |
| 55 | PG4 | 空闲 | — |
| 56 | PG5 | 空闲 | — |
| 57 | PG2 | 空闲 | — |
| 58 | PG3 | 空闲 | — |
| 59 | PD14 | 空闲 | — |
| 60 | PD15 | 空闲 | — |

---

## 6. 建议预留模块引脚（按实际排针位置规划）

| 模块 | 功能信号 | 引脚 | U9/U10 实际位置 | 外设 / 模式 | 备注 |
|---|---|---|---|---|---|
| **GPS** | 串口 TX | PD5 | U10-37 | USART2_TX，AF7 | U10 中左段（第 18–19 列区域） |
| | 串口 RX | PD6 | U10-38 | USART2_RX，AF7 | 与 PD5 同列相邻，便于做成一个 3/4P 接插件 |
| | PPS（可选） | PD7 | U10-35 | GPIO 输入，EXTI7 | 与 GPS 同区域；不用可悬空 |
| **气压计** | SCL | PF1 | U10-9 | I2C2_SCL，AF4 | U10 右端（靠近 Type-C/SWD 侧），第 4–5 列 |
| | SDA | PF0 | U10-8 | I2C2_SDA，AF4 | 独立 I2C2，避开 IMU/ToF 的 I2C1；地址 0x76/0x77 不冲突 |
| **备用 SPI（SPI2）** | SCK | PB13 | U9-46 | SPI2_SCK，AF5 | U9 中左段第 23–24 列，4 个连续脚位块（45–48） |
| | MISO | PB14 | U9-45 | SPI2_MISO，AF5 | 同上 |
| | MOSI | PB15 | U9-48 | SPI2_MOSI，AF5 | 同上 |
| | 片选 CS | PB12 | U9-47 | GPIO 推挽输出（软件 CS；SPI2_NSS AF5 可选） | 这是备用 SPI，不是 PMW3901 光流引脚；光流当前使用 SPI1 |
| **备用串口 1（UART4）** | TX | PA0 | U9-10 | UART4_TX，AF8 | U9 右端第 5 列，干净独立区域 |
| | RX | PA1 | U9-9 | UART4_RX，AF8 | 与 TX 同一列上下排列 |
| **备用串口 2（UART7）** | TX | PE8 | U9-35 | UART7_TX，AF7 | U9 中左段第 17–18 列 |
| | RX | PE7 | U9-33 | UART7_RX，AF7 | 紧邻 ESC 的 PE11（U9-38），接线时与 ESC 线束分开走 |
| **备用 I2C（I2C4）** | SCL | PD12 | U9-59 | I2C4_SCL，AF4 | U9 最左端第 30 列（TF/摄像头端角落），被 QSPI flash 引脚隔开 |
| | SDA | PD13 | U9-60 | I2C4_SDA，AF4 | 与 SCL 同列 |

### 6.1 分布与间距说明

- 6 组预留模块分布在两组排针、6 个不同区域：
  - **U9（上边缘）**：UART4（右端第 5 列）→ UART7（中左第 17–18 列）→ 备用 SPI2（中左第 23–24 列）→ I2C4（最左端第 30 列）。
  - **U10（下边缘）**：气压计 I2C2（右端第 4–5 列）→ GPS USART2（中左第 18–19 列）。
- U10 上 PMW3901 光流当前占用 PB3/PB4/PB5/PE2（第 10、13–14、20 脚附近），因此 SPI1 不再作为备用 SPI 分配；备用 SPI 改到 U9 的 SPI2 脚位。
- U9 上相邻两组预留模块之间至少隔 4 列（约 12.7 mm 排针边距，中心距约 15 mm）；U10 上气压计与 GPS 中心距约 15 mm，中间隔着 LCD/摄像头专用列。
- 所有预留脚均避开：当前固件占用引脚、板载 USB/LED/W25Q64/TF/LCD/摄像头 FPC 全部网络、电源/地/VREF/VBAT，以及 H1 排针信号。

### 6.2 使用预留接口时的硬件注意

- **I2C2（气压计）与 I2C4（备用）需要外部 4.7 kΩ 上拉电阻到 3.3 V**（原理图未给这两组预留脚画上拉）。
- **PMW3901 光流模块供电请用 3.3 V**（核心板排针 +5V 为 5 V，注意模块电平是否兼容 3.3 V）。
- **PMW3901 的 PB3/PB4** 复位默认是 JTDO/NJTRST（AF0）；启用为 AF5 后调试口只剩 PA13/PA14 两线 SWD，烧录方式保持 SWD。
- 同一外设的备用引脚不能同时启用：例如 UART4 选了 PA0/PA1 后，PD0/PD1（U10-46/43）不能再作为第二个 UART4；USART3 已用 PD8/PD9 后，PB10/PB11 不能再作独立串口。
- PC2_C/PC3_C（U9-15/16）是带 `_C` 的直接模拟脚，未作为数字 IO 分配。

---

## 7. 因板载占用无法安全分配的接口（不强行分配）

| 接口 | 可用引脚情况（STM32H743ZIT6 数据手册） | 结论 |
|---|---|---|
| USART6 | TX：PG14(U10-29，LCD SPI6_MOSI)、PC6(U10-51，摄像头 D0)；RX：PG9(U10-36，摄像头 VSYNC)、PC7(U10-52，摄像头 D1) | 全部被板载外设占用，**无法分配**（旧表 “PG14/PG9 作备用串口 1” 无效，已废弃） |
| LPUART1 | TX/RX 仅 PA9/PA10（USART1 已用）与 PB6/PB7（I2C1 已用） | 无空闲脚组，**不可用** |
| I2C3 | SCL：PA8(U10-47，ESC 1 TIM1_CH1) / PH7（未引出到排针）；SDA：PC9(U10-50，TF D1) / PH8（未引出） | 无空闲脚组，**不可用** |
| SPI4 | SCK 仅剩 PE12(U9-39) 空闲；PE2(U10-20) 已被 PMW3901 CS 占用；MISO（PE13/PE5）、MOSI（PE14/PE6）、NSS（PE11/PE4）均被 ESC 或摄像头占用 | 缺少 MISO/MOSI/NSS，**不能组成完整 SPI** |
| SPI5 | SCK=PF7、MISO=PF8、NSS=PF6 全被板载 W25Q64（OCTOSPIM/QUADSPI）占用；仅 MOSI=PF11 空闲 | **不可用**（旧表 “PF7/PF8/PF9 作光流 SPI5” 与 W25Q64 冲突，已废弃） |
| SPI6 | 板载 LCD 使用 PG13(SCK)/PG14(MOSI)/PG8(NSS)；备用脚 PB3/PB4/PB5/PA15 与 SPI1 共用脚位 | 不能与 LCD 同时使用，也不能作为额外独立 SPI；SPI1 脚位已由 PMW3901 占用 |
| SPI3 | 可用脚 PB3/PB4/PB5/PA15 与 SPI1 完全相同（仅 AF 编号不同：AF6/AF7） | 只能与 SPI1 二选一，不能提供额外总线 |
| USART1 / USART3 的备用脚 | PB14/PB15（USART1 AF4）、PB10/PB11（USART3 AF7 alt）虽空闲，但外设实例已被调试串口/遥控串口占用 | 不能构成新的独立串口；PB14/PB15 已用于备用 SPI2，PB10/PB11 仅保留作 I2C2 备选 |

---

## 8. 电池采样修正说明

- 官方原理图中 **PA5（U9-18）接摄像头 FPC**，且 PA5 在 STM32H743 上复用为 **ADC1_INP19**，不是 ADC1_IN5；原代码“PA5 + ADC1_IN5”引脚与通道不匹配，且会与摄像头冲突。
- 全板原理图**没有电池分压网络**（`VBAT` 是 MCU 备份电源脚，不是采样分压）。因此电池采样改到 **PB1（U9-26，ADC1_INP5）**，由外部电阻分压后接入。
- 固件侧已同步：
  - `main.rs` 电池初始化改为 `gpiob.pb1.into_analog()`，ADC1 使用通道 5（PCSEL bit5、SQ1=5、SMP5=T_64），与 `pacer-core::battery` 的换算一致；
  - `pacer-core/src/battery.rs` 注释改为 PB1；
  - `diag_chain.rs` / `diag_panic.rs` 的旧 PA5/PE1 同步改为 PB1 与 PG7。
- 外部接线（与 `battery.rs` 参数一致）：电池正极 → 33 kΩ（上臂）→ **PB1（U9-26）** → 10 kΩ（下臂）→ GND（U9-13/14）；分压比 0.2326，满量程约 14.19 V，适配 3S LiPo（满电 12.6 V，警告 10.5 V，严重 9.6 V）。切勿将电池直接接到 PB1。

---

## 9. 冲突检查结论

1. 当前固件实际使用：PG7、PA9/PA10、PD8/PD9、PB6/PB7、PA8、PE11/PE13/PE14、PB1，以及 `flow_pmw3901` 下的 PB3/PB4/PB5/PE2，加上 SWD 的 PA13/PA14，无彼此重复占用，且不再落在 USB、W25Q64、TF、LCD、摄像头 FPC 网络上。
2. 6 组预留模块均为 STM32H743ZIT6 数据手册中明确标注的复用功能，且与固件占用、板载外设零重叠；同一外设实例不重复分配。
3. 无法安全分配的 USART6、LPUART1、I2C3、SPI4、SPI5 已明确标注，不再沿用旧表中的错误分配。
4. 固件构建验证：默认配置、`tof_vl53l1x` 配置与 `flow_pmw3901` 配置均已编译通过。
