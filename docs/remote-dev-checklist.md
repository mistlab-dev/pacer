# PACER 无线联调实测 Checklist（电脑端状态查看 + 无线调试命令 + 键盘遥控）

> 适用固件版本：`dd1ba3b`（含串口 DMA、flash/task 命令、键盘遥控、双向 ESP-NOW、遥测回传、无线命令帧）
> 更新：2026-08-06

---

## 0. 架构全貌

```
电脑 (pacer-remote)
  │  USB 串口 (115200)
  ▼
地面 ESP32  (ground.ino)
  │  ESP-NOW 2.4GHz 无线直连（无 WiFi 路由器）
  ▼
机载 ESP32  (air.ino)
  │  UART (115200) — PD8=TX, PD9=RX
  ▼
STM32H743 飞控 (USART3)
  └── 遥控帧 0xAA 0x55  →  控制飞行 (4 通道)
  └── 命令帧 0xAA 0x5A  →  远程 CLI 调试 (task/flash/pid/...)
  └── 遥测帧 0xAA 0xA5  →  状态回传 (姿态/电压/油门/状态)
  └── 日志镜像           →  CLI 命令输出回传 (远程可见结果)
```

### 三种帧 + 日志镜像（按第 2 字节区分）
| 帧 | 头部 | 长度 | 方向 | 用途 |
|----|------|------|------|------|
| 遥控帧 | 0xAA 0x55 | 19B 固定 | 电脑→飞控 | 油门/横滚/俯仰/偏航 |
| 命令帧 | 0xAA 0x5A | 变长 (3+len+1) | 电脑→飞控 | 远程 CLI 命令 |
| 遥测帧 | 0xAA 0xA5 | 20B 固定 | 飞控→电脑 | 状态回传 (1Hz) |
| 日志镜像 | — | 文本 | 飞控→电脑 | 命令输出/调试日志 |

---

## 1. 硬件接线

### 电脑 → 地面 ESP32
- 地面 ESP32 用 **USB 线直插电脑**（枚举虚拟串口 /dev/ttyUSB*）

### 机载 ESP32 ↔ 飞控 USART3
| 机载 ESP32 | 飞控 STM32 | 说明 |
|-----------|-----------|------|
| TX (GPIO17) | USART3 RX (PD9) | ESP32 发 → 飞控收 |
| RX (GPIO16) | USART3 TX (PD8) | 飞控发 → ESP32 收 |
| GND | GND | **必须共地** |

> ⚠️ 一定要共地，否则 ESP-NOW 和串口都会随机乱码/丢帧。

---

## 2. 烧录顺序（按序执行）

### ① STM32 飞控固件（本地有工具链的机器）
```bash
cd pacer
# 确认 config.h 已开:
#   CFG_UART_TX_DMA         = 1   (串口 DMA)
#   CFG_WIRELESS_LOG_MIRROR = 1   (命令输出无线回传)
#   CFG_UART_PLAIN_DEBUG    = 1   (联调模式)
cmake -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build
```
用 ST-Link 烧录 `build/*.elf`。

### ② 机载 ESP32 (air.ino)
1. 打开 `tools/espnow-remote/air/air.ino`
2. 先烧一遍，打开 Serial Monitor（115200），**记下打印的 "Air MAC"**
3. 把 Air MAC 填进 `air.ino` 的 `PACER_AIR_MAC`（如已有则跳过）

### ③ 地面 ESP32 (ground.ino)
1. 打开 `tools/espnow-remote/ground/ground.ino`
2. 把上一步 Air MAC 填进 `PACER_AIR_MAC`
3. 烧录，Serial Monitor **记下 "Ground MAC"**
4. 把 Ground MAC 回填到 `air.ino` 的 `PACER_GROUND_MAC`，**重烧 air.ino**

---

## 3. 电脑端工具准备
```bash
# 在本地电脑（非开发机）编译
cd tools/pacer-remote
go build -o pacer-remote .
```

---

## 4. 实测步骤（每步有验证点）

### Step 1：确认串口设备
```bash
ls /dev/ttyUSB*
# 应看到地面 ESP32 的串口，如 /dev/ttyUSB0
```

### Step 2：验证地面桥连通
打开地面 ESP32 的 Serial Monitor，应该每 2 秒滚动：
```
espnow: init ok
ground mac: DC:...
tx=0  rx_telem=0  bad=0
```

### Step 3：验证无线配对（两端能互发）
- 地面 Serial Monitor：`tx` 数字应增长（发送成功）
- 机载 Serial Monitor（USB 调试口）：应看到 `rc: rx=... uart_tx=... bad=0`

> 🔧 若 `bad>0` 或 `tx` 不涨：检查 MAC 配对是否对、两 ESP32 距离/供电。

### Step 4：验证键盘遥控（飞控收到指令）
```bash
./pacer-remote -port /dev/ttyUSB0 -keyboard
```
- 按 **W** → 机载 ESP32 Serial Monitor `uart_tx` 应增长
- 按 **TAB** → 飞控侧（如接调试口）应打印解锁日志
- **ESC** 退出

> 键位：W/S 油门 · A/D 偏航 · ↑/↓ 俯仰 · ←/→ 横滚 · TAB 解锁 · SPACE 急停

### Step 5：验证实时遥测（飞控状态回传）
```bash
./pacer-remote -port /dev/ttyUSB0 -telem
```
应每秒滚动一帧：
```
[TELEM] DIS         R=   0.1 P=  -2.3 Y=  45.0 | 11.55V | T=0.00 | IMU:OK
```
- `DIS/ARM/FLY/EMG` = 解锁状态；`IMU:OK/FAIL` = IMU 健康
- 数据不刷新 → 查遥测帧头（0xAA 0xA5）是否被 0x55/0x5A 干扰、波特率、共地

### Step 6：验证远程调试命令（无线下发 CLI）
```bash
# 发一条命令 + 看回传输出
./pacer-remote -port /dev/ttyUSB0 -cmd "task" -telem
./pacer-remote -port /dev/ttyUSB0 -cmd "flash"
```
应在终端看到 STM32 返回的命令输出（task 列表 / flash 占用 等）。
- 有输出 → 日志镜像链路 ✅
- 只有遥测帧无文本 → 检查 `CFG_WIRELESS_LOG_MIRROR=1`

### Step 7：组合测试（键盘 + 遥测同时）
```bash
./pacer-remote -port /dev/ttyUSB0 -keyboard -telem
```
一边飞一边看状态。⚠️ 首次**先别解锁**，SPACE 急停随时可按。

---

## 5. 可用调试命令速查
```bash
-cmd "task"                    # FreeRTOS 任务列表
-cmd "flash"                   # Flash 占用
-cmd "pid"                     # PID 参数
-cmd "set p 2.0 1.5 0.01"      # 在线调 PID（示例，以实际命令为准）
-cmd "mode angle"              # 切模式
-cmd "motor pwm 1000 ..."      # 电机测试（⚠️ 注意安全，卸桨）
-cmd "dump"                    # 系统快照
-cmd "imu"                     # IMU + 姿态实时
-cmd "sysinfo"                 # 系统信息
-cmd "mem"                     # 内存统计
```
> 具体命令名以 `cli.c` 为准，可用 `-cmd "help"` 查看。

---

## 6. 常见问题排查

| 现象 | 可能原因 | 检查 |
|------|---------|------|
| 电脑收不到遥测 | 共地/波特率/链路 | Step 3、5 |
| 命令发了没回显 | `CFG_WIRELESS_LOG_MIRROR` 未开 | config.h |
| 键盘控制没反应 | 地面 ESP 未配对 / bad>0 | Step 3、4 |
| 串口乱码 | 波特率不符 / 未共地 | 链路接线 |
| 飞控不受控 | 遥控帧 0x55 被 0x5A 干扰 | 两者共存时确认帧头正确 |

---

## 7. 安全提示
- ⚠️ **电机测试 / 解锁前先卸桨**
- ⚠️ 键盘油门是**保持型**（松手不掉油门），飞起来别慌，SPACE 急停
- ⚠️ 开发机 124.220.224.223 不搞 Rust；固件编译在本地工具链机器
