# PACER — STM32H743 四旋翼飞控 · Rust 重写版

用 Rust 重写原 C + FreeRTOS 飞控：算法层抽成 no_std 纯逻辑库 `pacer-core`（宿主机可单测），
固件层基于 `stm32h7xx-hal`。外设配置、控制流程、通信协议与 C 版逐项对照，
**协议逐字节兼容，地面站和 ESP32 遥控桥无需改动**。

## 分支

| 分支 | 内容 | 状态 |
|---|---|---|
| `master` | **Rust 重写（当前默认分支）** | 开发中 |
| `main` | C + FreeRTOS 旧版 | 保留作对照，不再开发 |
| `wip/pacer-continue-from-f820a6b0` | C 版最后一个调试改动 | 存档 |

两个分支历史独立，没有共同祖先。

## 硬件

| 项目 | 配置 |
|---|---|
| MCU | STM32H743VI @ 256 MHz（HSI + PLL），APB 64 MHz |
| IMU | ICM20948，I2C1 PB6/PB7 @ 400 kHz，AD0=0 → `0x68` |
| ESC | TIM1 四通道 50 Hz，1000–2000 μs：CH1 FL/PA8、CH2 FR/PE11、CH3 RL/PE13、CH4 RR/PE14 |
| 遥控 | USART3 PD8/PD9 @ 115200（19 B 帧，`0xAA55`） |
| 调试 / CLI | USART1 PA9/PA10 @ 115200（板载 CH347 UART0） |
| 电池 | ADC1 PA5，3S LiPo，10 Hz 采样 + 8 点滑动平均 |
| LED / 看门狗 | PE1；IWDG 500 ms |

## 分层

| 层 | 实现 |
|---|---|
| 算法核心 | `crates/pacer-core` — `no_std` 纯逻辑，宿主机 `cargo test` 覆盖 |
| 固件 | `firmware` — `cortex-m-rt` 入口，400 Hz 主循环 |
| HAL | `stm32h7xx-hal` 0.16（embedded-hal 0.2） |
| 目标 | `thumbv7em-none-eabihf`（H743 双精度 FPU） |

## 目录

```
crates/pacer-core/src/
  attitude.rs    322  串级 PID 姿态控制（rate / angle 双模式）
  battery.rs     115  电压换算 / 状态判定 / 滑动平均
  cli.rs         574  CLI 命令解析（help/status/pid/mode/motor/telem/imu/config/bias/calib…）
  cmd_frame.rs   174  无线命令帧解析（0xAA5A）
  config.rs      108  全部运行时常量，逐项对照 C 版 config.h
  filter.rs      287  Madgwick + 互补滤波
  flight.rs      347  飞行状态机 + 安全链
  icm20948.rs    461  ICM20948/AK09916 驱动（bank 感知，mock I2C 单测）
  imu_types.rs    47  IMU 数据类型
  math_util.rs   103  数学工具
  motor.rs       136  油门 → 脉宽映射 / arm 门控
  pid.rs         104  通用 PID（抗积分饱和、输出限幅）
  quad_mixer.rs  160  X 型四旋翼混控
  remote_fsm.rs  259  遥控帧状态机（19 B，含重同步）
  telemetry.rs   144  20 B 二进制遥测帧编解码

firmware/
  src/main.rs    721  外设初始化 + 400 Hz 控制闭环
  memory.x            H743 内存布局
```

## 迁移进度

已完成：

- **阶段一** 时钟 256 MHz / LED / IWDG / DWT
- **阶段二** `pacer-core` 算法层全量移植
- **阶段三** ICM20948 驱动 + I2C1 + USART1 输出 + 总线扫描
- **阶段四** TIM1 四通道 PWM + ADC1 电池采样
- **阶段五** USART3 双解析器（遥控帧 + 命令帧）+ CLI + 400 Hz 姿态解算
- **阶段六** 飞行状态机 + 安全链（倾斜急停 / 低压降落 / 丢信号降落 / 摇杆解锁）+ 控制闭环
- CLI 完整命令集（`pid set` / `mode` / `config` / `bias` / `calib` / `telem` / `scan` …）
- 20 B 二进制遥测无线回传

未完成：

- **RTIC 任务化**。`rtic` / `rtic-monotonics` 依赖已写进 `firmware/Cargo.toml`，
  但代码里没有任何 `#[rtic::app]`，当前仍是单 `main` 忙等循环，控制环靠轮询而非硬定时中断。
- USART DMA 收发、气压计、SD 卡黑匣子、GPS / MAVLink、CI

## 构建与测试

```bash
rustup target add thumbv7em-none-eabihf
cargo test -p pacer-core                                             # 71 项单测
cargo build -p pacer-firmware --release --target thumbv7em-none-eabihf
```

实测环境 rustc 1.95.0：单测 71 passed；release 编译约 26 s，ELF 1.3 MB（含 debuginfo）。
当前有 5 处 `dead_code` / `unused_mut` 警告未清。

## 协议

| 链路 | 帧 | 说明 |
|---|---|---|
| 遥控 | 19 B，`0xAA55` 头 + XOR 校验 | 4 通道摇杆 + 开关位 |
| 无线命令 | `0xAA5A` 头 | PC → 飞控远程下发 CLI 命令 |
| 遥测 | 20 B 二进制 | 姿态 / 电机 / 电池 / 状态位 |
| CLI | 文本行 | USART1 交互 |

## 安全

- 未解锁时四路 PWM 锁死 1000 μs，不输出功率
- 信号丢失 → 通道回中并进入自动降落，超时后 PWM 回 1000 μs
- 倾斜超 60° 触发急停；电池低于 9.6 V 强制降落
- 装机首飞前必须复刻 C 版 `PLAIN_DEBUG` 联调流程（先验 IMU，再验遥控，最后上桨）