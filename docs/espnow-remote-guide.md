# PACER 无线遥控方案 — ESP-NOW 双 ESP32 桥接

## 技术方案概述

### 架构图

```
电脑 (pacer-remote/remote_send.py)
  │
  │ USB (串口, 115200)
  ▼
地面 ESP32  (ground.ino)
  │
  │ ESP-NOW 2.4GHz 无线直连 (无 WiFi 路由器)
  ▼
机载 ESP32  (air.ino)
  │
  │ UART (115200, 19 字节帧协议)
  ▼
STM32H743 飞控 (USART3, PD8/PD9)
```

### 通信链路说明

- **电脑 → 地面 ESP32**：USB 虚拟串口，115200 波特率，发送 19 字节遥控帧
- **地面 ESP32 → 机载 ESP32**：ESP-NOW 协议，2.4GHz 频段，无需建立 TCP/UDP 连接，直接发送
- **机载 ESP32 → STM32**：UART（Serial2），115200 波特率，与飞控 USART3 连接

### 帧格式 (19 字节 v2)

与飞控 `src/remote/remote.c` 协议一致：

```
[0]     0xAA         帧头 1
[1]     0x55         帧头 2
[2..5]  throttle     (float, 0~1, 小端)
[6..9]  roll         (float, -1~+1, 小端)
[10..13] pitch       (float, -1~+1, 小端)
[14..17] yaw         (float, -1~+1, 小端)
[18]    XOR 校验     前 18 字节异或和
```

### ESP-NOW 特点

- 乐鑫原生协议，工作在 2.4GHz
- **不需要 WiFi 路由器**，两块 ESP32 直接通信
- 无连接建立过程，发就完事，延迟低（~1-2ms）
- 最大单包 250 字节，我们一包 19 字节绰绰有余
- 无应答不可靠传输（适合遥控场景，丢包由飞控端超时保护兜底）

---

## 硬件准备

### 材料清单

| 项目 | 数量 | 说明 |
|------|------|------|
| ESP32 开发板 | 2 | ESP32 DevKit / ESP32 Mini / NodeMCU 均可 |
| USB 数据线 | 1 | 供地面 ESP32 连接电脑 |
| 杜邦线 (母对母) | 4 | 连接机载 ESP32 ↔ STM32 |
| 电脑 | 1 | 运行遥控发送程序 |

### 接线

#### 机载 ESP32 ↔ STM32（USART3）

| ESP32 引脚 | STM32 引脚 | 说明 |
|-----------|-----------|------|
| TX (GPIO17) | PD9 (USART3_RX) | ESP32 发 → STM32 收 |
| RX (GPIO16) | PD8 (USART3_TX) | ESP32 收 ← STM32 发 |
| GND | GND | 共地 |
| 3.3V | 3.3V | 供电 |

> ⚠️ **注意：** ESP32 工作电压 3.3V，**绝对不能接 5V**，否则烧 ESP32。
>
> 如果 ESP32 是 Mini 型号且没引出 GPIO16/17，需修改 `air.ino` 里的 `UART_TX_PIN` / `UART_RX_PIN`，找一个空闲 UART 引脚代替。

#### 地面 ESP32

- USB 直接连电脑
- 不需要额外接线（除非使用 ADC 摇杆模式）

---

## 软件准备

### 开发环境

- **Arduino IDE**（推荐）或 PlatformIO
- 安装 **ESP32 开发板支持**：Arduino IDE → 偏好设置 → 附加开发板管理器 URL 添加 `https://espressif.github.io/arduino-esp32/package_esp32_index.json`，然后工具 → 开发板管理器搜索 "ESP32" 安装
- 库：ESP32 自带 `esp_now` 库，无需额外安装

### 文件位置

所有 ESP-NOW 相关代码在项目 `tools/espnow-remote/` 目录下：

```
tools/espnow-remote/
├── README.md              # 英文说明（已有）
├── protocol.h             # 帧协议定义（空/地共用）
├── mac_config.h.example   # MAC 配置模板
├── air/
│   ├── air.ino            # 机载端固件
│   └── protocol.h         # 副本（编译用）
├── ground/
│   ├── ground.ino         # 地面端固件
│   └── protocol.h         # 副本（编译用）
```

---

## 配置与烧录步骤

### 第一步：获取两块 ESP32 的 MAC 地址

每块 ESP32 的 MAC 是唯一的，需要互填。

1. 先不配 MAC，直接烧录 **air.ino** 到机载 ESP32
2. 打开串口监视器（115200 波特率），会打印：
   ```
   Air MAC (copy to ground sketch): XX:XX:XX:XX:XX:XX
   ```
3. 把这个 MAC 记下来
4. 同样烧录 **ground.ino** 到地面 ESP32，记下它的 MAC

### 第二步：配置 MAC

方法一（推荐）：创建 `mac_config.h` 放到 `air/` 和 `ground/` 目录：

**`tools/espnow-remote/air/mac_config.h`：**
```c
#define PACER_GROUND_MAC {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF}  // 地面 ESP32 的 MAC
```

**`tools/espnow-remote/ground/mac_config.h`：**
```c
#define PACER_AIR_MAC {0x11, 0x22, 0x33, 0x44, 0x55, 0x66}  // 机载 ESP32 的 MAC
```

方法二：直接改 `.ino` 文件里的 `#else` 那行默认 MAC（不推荐，每次升级会覆盖）

> 不配 MAC 也能跑（默认广播地址 `0xFF...FF`），但广播包所有 ESP32 都能收到，建议配好。

### 第三步：烧录固件

| 固件 | 烧录到 | 操作 |
|------|--------|------|
| `air/air.ino` | 机载 ESP32（无人机上） | Arduino IDE 打开，选好 COM 口和板子，直接烧 |
| `ground/ground.ino` | 地面 ESP32（电脑旁） | 同上 |

**烧录注意：**
- 如果改过引脚，刷新前确认 `UART_TX_PIN` / `UART_RX_PIN` 正确
- 烧录时 ESP32 需要按一下 BOOT 键（有些板子自动复位）

### 第四步：配置飞控

项目 `include/app/config.h` 中：

```c
#define CFG_REMOTE_DEBUG       1    // 联调时保持开启，验证遥控数据
#define CFG_REMOTE_DEBUG_HZ    10   // 遥控调试输出频率
```

如果飞控还没接电机，保持 `CFG_UART_PLAIN_DEBUG = 1`，此时飞控只读 IMU 和遥控数据，不输出 PWM。

---

## 联调测试

### 方式一：演示波形（最简单，验证 ESP-NOW 链路）

1. 地面 ESP32 编译时加 `-D DEMO_JOYSTICK=1`（或在 `ground.ino` 开头取消 `DEMO_JOYSTICK` 注释）
2. 烧录后地面端会每隔 20ms 自动发送测试波形（油门 0，摇杆正弦摆动）
3. 机载 ESP32 串口监视器会看到：
   ```
   espnow_rx=50 uart_tx=50 bad=0
   ```
4. 如果 `bad=0` 且 `rx` 持续增长，说明 ESP-NOW 链路通畅

### 方式二：串口桥 + pacer-remote

地面端编译为默认串口桥模式，然后：

#### 方法 A：使用 Go 版 pacer-remote

```bash
cd tools/pacer-remote
go build -o pacer-remote main.go          # 编译
./pacer-remote -port /dev/ttyUSB0 -demo   # Linux
pacer-remote.exe -port COM3 -demo          # Windows
```

#### 方法 B：使用 Python 版脚本

```bash
python scripts/remote_send.py --port COM3 --demo
```

两种方式都能向地面 ESP32 发遥控帧，然后通过 ESP-NOW 传到机载端，再送给 STM32。

### 方式三：ADC 摇杆（不用电脑）

1. 准备 4 个 10kΩ 电位器，分别接：
   - GPIO34 → 油门 (throttle)
   - GPIO35 → roll
   - GPIO32 → pitch
   - GPIO33 → yaw
2. 编译 `ground.ino` 时加 `-D ADC_JOYSTICK=1`
3. 烧录后直接摇杆控制

### 验证飞控接收

飞控调试串口（USART1）接电脑，波特率 **105600**（注意不是 115200，见下方注意事项），会看到：

```
PACER REMOTE T=0.00 R=0.12 P=0.08 Y=0.00 conn=1 frames=100 drops=0
```

`conn=1` 表示遥控已连接，`frames` 不断增长说明数据正常。

---

## 注意事项

### ⚠️ 波特率偏差（重要）

飞控当前使用 **HSI 内部振荡器**（无外部晶振），UART 波特率实际有偏差：

| 设置值 | 实际值 |
|--------|--------|
| 115200 | ≈ **105600**（偏差 ~-8%） |

**串口助手务必设成 `105600`**，否则打印乱码。如果以后接了 HSE 外部晶振，两端统一切回 115200 即可。

### ⚠️ ESP-NOW 与遥控距离

- ESP-NOW 视距理论 ~200m，实际受环境阻挡影响大
- 首次测试建议 **1-2 米内**
- 室内穿墙会明显衰减
- 飞控端有信号丢失保护（`CFG_NO_SIGNAL_TIMEOUT_SEC = 0.5s`），超时自动降落

### ⚠️ 安全第一

- **台架测试务必拆桨！**
- 上电前确认 ESP32 接 3.3V 而非 5V
- 机载 ESP32 离电机和 ESC 远一些，避免 2.4G 信号被干扰
- 首次联调 IMU 后先验证遥控数据，再启 FreeRTOS 飞控

### 烧录顺序

```
1. 烧录 air.ino    → 记下 MAC
2. 烧录 ground.ino → 记下 MAC
3. 配好 mac_config.h
4. 重新烧录 air.ino（带正确 MAC）
5. 测试 ESP-NOW 链路
6. 接 STM32，验证飞控遥控接收
```

### 引脚适配

如果用的 ESP32 型号不同（如 ESP32 Mini），需要改引脚定义：

```c
// air.ino 开头
#define UART_TX_PIN  17   // 改这个
#define UART_RX_PIN  16   // 改这个
```

### 与其他 2.4G 设备的冲突

ESP-NOW 工作在 2.4GHz 频段，可能与以下设备互相干扰：
- RC 遥控接收机（如果也用 2.4G）
- WiFi 路由器（同一频道）
- 蓝牙设备

测试时保持 ESP-NOW 与 RC 接收机拉开距离。

---

## 故障排查

| 现象 | 可能原因 | 解决方法 |
|------|---------|---------|
| 串口打印乱码 | 波特率不对 | 设 105600（而非 115200） |
| `espnow_rx=0` | MAC 配错 / 距离太远 | 检查 mac_config.h，拉近距离 |
| `bad` 计数增长 | 帧格式错误 | 检查协议是否匹配（19 字节 v2） |
| 飞控显示 `conn=0` | USART3 未通 / 接线错误 | 检查 ESP2↔STM32 接线 |
| 机载 ESP 不打印 | Serial2 引脚不对 | 确认 UART_TX/RX_PIN 与实际接线一致 |
| 地面端 `fail` 增长 | ESP-NOW 发送失败 | 检查对方 ESP32 是否上电 |

---

## 相关文件索引

| 项目 | 路径 |
|------|------|
| 飞控 I2C 配置 | `src/hal/hal_i2c.c` |
| 飞控 USART3 遥控接收 | `src/remote/remote.c` |
| 飞控遥控协议定义 | `src/remote/remote.h` |
| 飞控全局配置 | `include/app/config.h` |
| Go 版遥控发送程序 | `tools/pacer-remote/main.go` |
| Python 版遥控发送脚本 | `scripts/remote_send.py` |
| 链路监视脚本 | `scripts/link_monitor.py` |

---

*文档版本 2026-07-27*
