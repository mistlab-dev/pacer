# PACER 飞控开发路线图

> 最后更新: 2026-08-05

## ✅ 已完成

### Bug 修复 (2026-06-18 审查发现的 6 个 bug)
- [x] 重复 `HAL_UART_MspInit` — 统一到 usart_printf.c
- [x] 重复 `HAL_UART_RxCpltCallback` — 统一到 usart_printf.c
- [x] I2C1 从未初始化 — `hal_i2c1_init()` 在 app_init 中调用
- [x] `_sbrk` 堆边界检查错误 — 用 `_heap_limit` 代替 `_estack`
- [x] 链接脚本双重堆分配 — 合并为单一 `.heap` section
- [x] 遥控协议注释不一致 — remote_fsm 重构

### 调试基础设施 (2026-08-04)
- [x] `dwt.h` — DWT 周期计数器 (精确计时)
- [x] CLI `scan` — I2C 总线扫描 (自动标注常见传感器)
- [x] CLI `sysinfo` — MCU/时钟/运行时间/CYCCNT
- [x] CLI `mem` — .data/.bss/堆使用量/FreeRTOS 堆统计
- [x] CLI `motor` — 单电机测试 / arm / disarm / stop / **test** (自动序列)
- [x] CLI `imu` — 实时 IMU + 姿态 + 读取耗时 (微秒级)
- [x] CLI `dump` — 完整系统快照 (一敲出全部状态)
- [x] PLAIN_DEBUG 模式启用 CLI + DWT + I2C 自动扫描
- [x] debug loop 内嵌 CLI 交互 (不用 FreeRTOS 也能敲命令)
- [x] `log_flush()` 在 PLAIN_DEBUG 也生效

### 性能优化 (2026-08-04)
- [x] IMU 读取 — 去掉冗余 `select_bank(0)`，省 ~10μs/帧
- [x] 电池电压 — `check_safety()` 缓存结果，不再 3 次重复计算
- [x] PID D 项 — 除法改乘 `inv_dt`
- [x] 控制环耗时监控 — 每 500 帧输出 max 耗时 + overrun 计数
- [x] `hal_tim_pwm_get_pulse()` — 读 ESC 脉宽
- [x] `app_is_landing()` — 查询降落状态

---

## 🔜 下一步 (按优先级)

### P0 — 装机验证前必须
- [x] **CLI `log <level>`** — 运行时调日志等级 (off/error/info/debug)
  - IMU/remote 模块已迁移到新宏 (LOGE/LOGI)
- [x] **CLI `config`** — 查看/修改运行时配置 (油门阈值、安全参数等)
  - 支持 show/get/set/list/reset, 16 个运行时可调参数
  - battery.c / remote.c 已迁移到运行时配置
- [x] **远程遥测流式输出** — `dump` 改为周期自动推送
  - CLI `telem on/off/hz`, CSV 格式, 支持 PC 绘图
  - PLAIN_DEBUG 模式 telem_task 自动按 Hz 推送

### P1 — 装机验证阶段
- [x] **IMU 读取错误重试** — I2C 失败后自动重试 1~2 次
  - 在 imu.c 接口层加 k_max_retries=2，对上层透明
- [x] **CLI `motor calib`** — ESC 行程校准一键流程
  - motor_calibrate_start() 输出 MAX(2000us)，10s 后自动 finish 输出 MIN(1000us)
- [x] **姿态模式切换** — CLI `mode rate/angle` 运行时切换
  - 用 `attitude_set_mode()`, 带 PID 重置避免切换抖动
- [x] **CLI `imu bias`** — 显示/手动设置陀螺仪零偏
  - `imu bias show/zero/calib/set <gx> <gy> <gz>`
- [x] **看门狗超时可配置** — 加入 runtime_config (watchdog_timeout_ms)，启动时生效
  - IWDG 是硬件看门狗启动后不可改，改为启动用运行时值初始化

### P2 — 功能完善
- [ ] **气压计驱动** — SPL06-001 或 BMP280，高度融合
- [ ] **SD 卡飞行日志** — 黑匣子，记录 IMU/PID/电机/遥控数据
- [ ] **CLI `flash`** — Flash/RAM 使用量 + 段大小
- [ ] **CLI `task`** — FreeRTOS 任务列表 (名/栈/优先级/CPU 占用)
- [ ] **CLI `plot`** — 实时数据流输出 (配合 PC 端绘图工具)
- [ ] **串口 DMA** — printf/遥测用 DMA 发送，释放 CPU

### P3 — 扩展功能
- [ ] **GPS 驱动** — 外场定位 (BN-220 / BN-880)
- [ ] **MAVLink 协议** — 对接 QGroundControl / Mission Planner
- [ ] **航点导航** — 预设路径自主飞行
- [ ] **ESP-NOW 遥控完善** — 当前只有基础桥接，需完善丢包重传
- [ ] **电池电量计** — coulomb counting 替代电压估算

### P4 — 代码质量
- [ ] **单元测试覆盖** — 现有 test/ 目录扩展
- [ ] **CI/CD** — GitHub Actions 自动编译 + 测试
- [ ] **代码规范** — clang-format + clang-tidy 配置
- [ ] **文档** — docs/ 目录补充硬件接线图、校准流程、故障排查

---

## 📐 技术决策记录

| 日期 | 决策 | 原因 |
|------|------|------|
| 2026-06 | RPi Zero → STM32H743 | 裸机实时性，去掉 Linux 调度抖动 |
| 2026-06 | FreeRTOS 多任务 | 控制环 400Hz 独立任务，不被其他模块阻塞 |
| 2026-06 | Madgwick 滤波 | 互补滤波 yaw 会漂移，Madgwick + 磁力计修正 |
| 2026-08 | PLAIN_DEBUG 模式保留 CLI | 装机前需要交互调试，不能只靠 printf |
| 2026-08 | DWT 替代 SysTick 计时 | SysTick 被 FreeRTOS 占用，DWT 不冲突 |

## ⚠️ 开发机编译环境 (2026-08-05)

开发机 `/usr/bin/arm-none-eabi-gcc` 的汇编器软链接指向了 `arm-linux-gnu-as`，
不认识 `armv7e-m`，导致 startup 汇编编译失败。另外缺 newlib sysroot (`stdint.h`)。

**代码改动不影响编译逻辑，也未在开发机验证编译。** 请在本地装好 GNU Arm Embedded
Toolchain (14.x) 后手动编译：

```bash
arm-none-eabi-gcc --version   # 应 >= 12 且 as 支持 armv7e-m
cd pacer && rm -rf build && mkdir build && cd build
cmake -DCMAKE_TOOLCHAIN_FILE=../cmake/arm-toolchain.cmake ..
make -j
```

---

## 🗂️ 文件索引

| 模块 | 文件 | 说明 |
|------|------|------|
| 入口 | `src/main.c` | 时钟配置 + app_init |
| 应用 | `src/app/app.c` | FreeRTOS 任务 + 控制主循环 |
| CLI | `src/app/cli.c` | 串口命令行 (dump/motor/imu/scan...) |
| IMU | `src/sensor/impl/imu_icm20948.c` | ICM20948 驱动 |
| 滤波 | `src/filter/filter.c` | Madgwick / 互补 |
| PID | `src/ctrl/pid.c` | 通用 PID |
| 姿态 | `src/ctrl/attitude.c` | 串级 PID 控制器 |
| 混控 | `src/ctrl/quad_mixer.c` | X 型四旋翼 |
| 电机 | `src/motor/motor.c` | ESC PWM |
| 遥控 | `src/remote/remote.c` + `remote_fsm.c` | UART 遥控 |
| 遥测 | `src/telemetry/telemetry.c` | 二进制帧协议 |
| 电池 | `src/hal/battery.c` | ADC 电压检测 |
| 定时 | `src/hal/hal_tim.c` | TIM1 PWM |
| I2C | `src/hal/hal_i2c.c` | I2C1 总线 |
| 延时 | `src/hal/hal_gpio.c` | DWT 微秒延时 |
| 调试 | `src/hal/usart_printf.c` | printf 重定向 + 环形日志 |
| 链接 | `cmake/stm32h743vi_flash.ld` | 内存布局 |
| 配置 | `include/app/config.h` | 所有编译时常量 |
