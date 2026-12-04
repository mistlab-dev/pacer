# PACER-RS — Rust 飞控固件（C 版替代）

用 Rust（embedded-hal 生态）重写 PACER 四旋翼飞控，替代 C 版 FreeRTOS 固件
（仓库 mistlab-dev/pacer，STM32H743）。

## 技术栈

| 层 | 实现 |
|---|---|
| 算法核心 | `pacer-core`（no_std 纯算法库，宿主机单测 25 项） |
| MCU HAL | `stm32h7xx-hal` 0.16（embedded-hal 1.0） |
| 目标 | `thumbv7em-none-eabihf`（H743 双精度 FPU） |
| 调度 | 阶段二起接入 `cortex-m-rtic`（无 OS，硬实时） |

## 目录

```
crates/pacer-core/    纯算法核心（无硬件依赖）
  src/pid.rs          ← C src/ctrl/pid.c        （逐行对照）
  src/filter.rs       ← C src/filter/filter.c   （Madgwick + 互补）
  src/attitude.rs     ← C src/ctrl/attitude.c   （串级 PID）
  src/quad_mixer.rs   ← C src/ctrl/quad_mixer.c （X 型混控）
  src/remote_fsm.rs   ← C src/remote/remote_fsm.c（19B 遥控帧）
  src/telemetry.rs    ← C src/telemetry/telemetry.c（20B 遥测帧）
  src/config.rs       ← C include/app/config.h  （全部常量逐项对照）
  src/math_util.rs    ← C include/hal/math_util.h
firmware/             STM32H743 固件
  src/main.rs         阶段一骨架：时钟 256MHz + LED + IWDG
```

## 迁移路线（对应 C 版行为）

- [x] **阶段一（骨架）**：HSI→PLL 256MHz、PE1 LED、IWDG 500ms、DWT
- [x] **阶段二（算法层）**：pacer-core 全部移植 + 单测通过（25 项）
- [x] **阶段三（传感器）**：ICM20948/AK09916 驱动（embedded-hal I2c trait，
  寄存器流程按 C 版；bank 感知 mock I2C 宿主机单测）+ 固件接入 I2C1 (PB6/PB7 @400kHz)
  + USART1 (PA9/PA10 @115200) 输出 + I2C 总线扫描（对照 C 版联调流程）
- [x] **阶段四（执行器）**：TIM1 四通道 PWM（PA8/PE11/PE13/PE14, 50Hz, 联调锁死 1000μs）
  + ADC1 电池采样（PA5, 12-bit, 分压 0.2326 + 8 点滑动平均）+ 纯逻辑层
  battery.rs / motor.rs（8 项单测：脉宽映射/arm 门控/电压换算/滤波收敛）
  + I2cDev 最小 trait（解耦 embedded-hal 0.2/1.0 版本撕裂）
- [x] **阶段五（通信）**：USART1 CLI（help/status/sysinfo/imu, 对照 C link_debug_run_loop）
  + USART3 (PD8/PD9 @115200) 双解析器：遥控帧 (0xAA55, RemoteFsm) + 无线命令帧 (0xAA5A,
  CmdFrameParser, 新增 5 项单测) + Madgwick 姿态 400Hz 实时解算 + LED/电池状态
- [x] **阶段六（闭环）**：flight.rs 纯逻辑飞行状态机 + 安全链（11 项单测）：
  倾斜保护急停 / 电池低压自动降落 / 信号丢失自动降落 / 摇杆解锁（IMU+水平+电量门控）/
  上锁 / 起飞油门渐变 / 自动降落递减触地 / 紧急停机恢复 — 全部逐条对照 C 版 app.c；
  固件接入完整闭环：姿态控制（串级 PID）+ 混控 → TIM1 PWM 输出（解锁门控，
  Disarmed/Armed/Emergency 锁死 1000μs）
- [ ] **后续打磨**：主循环 → RTIC timer task 化（消除忙等）；USART3 TX 遥测回传
  （20B 二进制帧，编解码已就绪）；CLI 完整命令集（pid set 等，对照 C cli.c 929 行）

## 构建

```bash
rustup target add thumbv7em-none-eabihf
cargo test -p pacer-core              # 算法层单测（宿主机）
cargo build -p pacer-firmware --release --target thumbv7em-none-eabihf
```

## 安全注意

- 协议（遥控 19B 帧 / 命令帧 / 遥测 20B 帧 / CLI 命令集）与 C 版逐字节兼容，
  地面站和 ESP32 无需改动。
- 飞行验证前必须复刻 C 版 PLAIN_DEBUG 联调流程（IMU/遥控先验证），
  PWM fail-safe（信号丢失 → 1000μs）行为与 C 版一致。
