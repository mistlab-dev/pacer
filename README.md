# PACER — STM32H743 四旋翼飞控

[![CI](https://github.com/mistlab-dev/pacer/actions/workflows/ci.yml/badge.svg)](https://github.com/mistlab-dev/pacer/actions/workflows/ci.yml)

Rust 编写的四旋翼飞控固件：算法层抽成 no_std 纯逻辑库 `pacer-core`（宿主机可单测），
固件层基于 `stm32h7xx-hal`。协议对外稳定，地面站与 ESP32 遥控桥直连。

## 硬件

| 项目 | 配置 |
|---|---|
| MCU | STM32H743ZI（真机板型：鹿小班 LXB743ZI-P1 / STM32H743ZIT6，issue #31 已确认；后续 ToF、GPS、光流等外设引脚选型按 H743ZI 封装为准）@ 256 MHz（HSI + PLL），APB 64 MHz |
| IMU | ICM20948，I2C1 PB6/PB7 @ 400 kHz，AD0=0 → `0x68` |
| ESC | TIM1 四通道 50 Hz，1000–2000 μs：CH1 FL/PA8、CH2 FR/PE11、CH3 RL/PE13、CH4 RR/PE14 |
| 遥控 | USART3 PD8/PD9 @ 115200（19 B 帧，`0xAA55`） |
| 调试 / CLI | USART1 PA9/PA10 @ 115200（板载 CH347 UART0；#53 起默认输出 20Hz `$PDBG` 调试帧） |
| 电池 | ADC1 PB1（ADC1_INP5），3S LiPo，10 Hz 采样 + 8 点滑动平均；板载无分压网络，需外部 33 kΩ/10 kΩ 分压 |
| LED / 看门狗 | PG7；IWDG 500 ms |
| 光流（可选） | PMW3901，SPI1 PB3/PB4/PB5 + 软件 CS PE2；仅 `flow_pmw3901` feature 启用，引脚为占位值，上板前确认 |

## 分层

| 层 | 实现 |
|---|---|
| 算法核心 | `crates/pacer-core` — `no_std` 纯逻辑，宿主机 `cargo test` 覆盖 |
| 仿真 | `crates/pacer-sim` — 刚体模型 + IMU 合成 + 场景脚本，PC 上跑真闭环 |
| 固件 | `firmware` — RTIC 任务，TIM2 400Hz 中断驱动（`ctrl_tick`），每拍调用 `ControlLoop::step` |
| HAL | `stm32h7xx-hal` 0.16（embedded-hal 0.2） |
| 目标 | `thumbv7em-none-eabihf`（H743 双精度 FPU） |

## 目录

```
crates/pacer-core/src/
  altitude.rs    315  定高：ToF + 加速度互补融合，位置 P + 速度 PI
  attitude.rs    374  串级 PID 姿态控制（rate / angle 双模式，陀螺 40 Hz 低通）
  battery.rs     115  电压换算 / 状态判定 / 滑动平均
  cli.rs         574  CLI 命令解析（help/status/pid/mode/motor/telem/imu/config/bias/calib…）
  cmd_frame.rs   174  无线命令帧解析（0xAA5A）
  config.rs      108  全部运行时常量
  control.rs     551  400 Hz 单拍闭环：IMU→滤波→高度→状态机→安全链→姿态→分配层（含 9 项单测）
  filter.rs      322  Madgwick + 互补滤波（三轴归一化，倾斜姿态不塌陷）
  flight.rs      347  飞行状态机 + 安全链
  icm20948.rs    461  ICM20948/AK09916 驱动（bank 感知，mock I2C 单测）
  imu_types.rs    47  IMU 数据类型
  dbg_frame.rs   170  #53 串口调试帧 $PDBG：格式化/异或校验/未解锁预览混控（宿主单测）
  math_util.rs   103  数学工具
  motor.rs       136  油门 → 脉宽映射 / arm 门控
  pid.rs         133  通用 PID（抗积分饱和、输出限幅、D 项低通）
  quad_mixer.rs  160  X 型四旋翼分配实现（#35 后机型分配接口见 mixer.rs）
  remote_fsm.rs  259  遥控帧状态机（19 B，含重同步）
  telemetry.rs   144  20 B 二进制遥测帧编解码

crates/pacer-sim/src/
  plant.rs       172  简化刚体：三轴角运动 + 电机推力滞后 + 一维高度 + ToF 模型 + 确定性噪声
  scenario.rs    433  场景脚本（标称/自稳/手动对照/倾斜急停/定高/ToF 掉线/低压/失联等待返航/无 IMU 等）
  main.rs             CLI：跑场景、打表、给 PASS/FAIL

firmware/
  src/main.rs    711  外设初始化 + 采样 + 写 PWM（控制逻辑全部在 pacer-core）
  memory.x            H743 内存布局
```

## 功能

- 时钟 256 MHz、DWT 精确计时、IWDG 500 ms 看门狗（控制中断每拍喂狗，阻塞延时里也喂，调试 halt 时由 DBGMCU 冻结）、状态 LED
- **控制由 TIM2 更新中断 + RTIC 任务（`ctrl_tick`）驱动**（不再忙等主循环）
- USART1 发送经缓冲队列，控制拍内只做非阻塞 drain（#29）；CLI/状态/MAVLink 三路都保留
- ICM20948 全量驱动（寄存器/bank 切换/磁力计/零偏校准），I2C 总线扫描
- Madgwick 姿态解算（400 Hz），互补滤波可选
- 四路 ESC PWM（50 Hz）+ ADC 电池采样与分级告警
- 遥控帧与无线命令帧双解析器，均带重同步与 CRC/异或校验
- 飞行状态机与安全链：倾斜急停、低压降落、摇杆解锁、起飞油门渐变、自动降落触地；
  失联后不直接降落（#7/#9），先悬停等待（时长暂定，见 CFG_LOSTLINK_WAIT_SEC，#15），
  超时且有定位则自动返航，无定位继续等待
- 串级 PID 姿态控制 + X 型混控 + 解锁门控输出；Rate（手动）/ Angle（自稳）双模式，
  **上电默认 Rate**，要自稳先 `mode angle`
- CLI 完整命令集（`pid set` / `mode` / `config` / `bias` / `calib` / `telem` / `scan` / `dump` …）
- **串口调试帧 `$PDBG`（#53，默认开 20Hz）**：一行 ASCII 帧同时带融合姿态
  R/P/Y、四轴电机实际输出（归一化 + PWM 脉宽）与混控结果，异或校验；
  未解锁时输出安全预览混控（随倾斜实时变化）但实际输出恒 0、PWM 恒
  1000μs；CLI `dbg on|off|hz <N>`（1~50）开关；调试帧开启时 USART1
  不再混发二进制 MAVLink 心跳（防中途接入看到乱码），上位机工具见
  `scripts/pacer_monitor.py`
- 20 B 二进制遥测无线回传
- 单拍控制链集中在 `pacer-core::control::ControlLoop`，固件与 PC 仿真共用同一份实现
- 宿主机闭环仿真器 `pacer-sim`：刚体 + IMU 合成 + ToF 模型 + 场景脚本，无需硬件即可验证飞行流程
- 定高（室内用）：ToF 测距 + 加速度互补融合出高度与垂直速度，位置 P + 速度 PI 出油门；ToF 失效 0.3 s 内自动交回手动

## 待办

- ~~控制环从 `main` 忙等循环改为硬定时中断（TIM2 400 Hz）驱动~~ **已完成**（RTIC `ctrl_tick`）；把串口/LED/电池拆出控制中断任务**仍未做**（#28/#29，串口发送已改队列化，LED/电池/CLI 还在控制任务里）
- ToF 定高传感器（VL53L1X，I2C1 `0x29`，与 IMU 共挂）：驱动与固件接入已合入（#85，`tof_vl53l1x` feature，默认关闭）；真机测距验证未完成
- 光流定点（PMW3901，仅 SPI）：驱动、换算/仲裁软件与固件接入已合入（#89/#96，`flow_pmw3901` feature，默认关闭，SPI 引脚为占位值）；真机光流与定点闭环验证未完成
- USART DMA 收发、气压计、SD 卡黑匣子（最小 RAM 飞行记录已实现：CLI `log`）、GPS / MAVLink、CI

## 构建与测试

```bash
rustup target add thumbv7em-none-eabihf

cargo test -p pacer-core                     # 单测（算法层，含 #53 $PDBG/预览混测）
cargo test -p pacer-sim                      # 8 项闭环集成测试
cargo run -p pacer-sim                       # 跑全部仿真场景，打印结论
cargo run -p pacer-sim -- balance -v         # 单场景 + 逐帧表
cargo run -p pacer-sim -- --csv nominal      # 导出 CSV 画图

# #64 PX4 真实日志回放（默认 eskf，与固件 control.rs 一致）
# px4 模式（默认）：pyulog 导出的 sensor_combined + vehicle_attitude
# pacer 模式：产品侧 13 列合并 CSV（含磁力计 LSB 与 PX4 姿态真值），或 --mag 单独给磁
# --filter both 同时跑 eskf/madgwick 对比；--segments 分段统计（含磁融合占比）
# --pdbg out.log 按 --pdbg-hz（默认 20）导出 $PDBG，viewer --replay 可直接回放
cargo run -p pacer-replay -- <imu.csv> [attitude.csv] [bias.csv] \
    [--input px4|pacer] [--filter eskf|madgwick|both] [--mag <mag.csv>] \
    [--csv out.csv] [--pdbg out.log] [--segments a-b,...]

python3 scripts/test_pacer_monitor.py        # #53 上位机工具单测（纯标准库）
python3 scripts/test_pacer_attitude_viewer.py  # #56 3D 姿态展示工具单测（纯标准库）
cargo test -p pacer-replay                   # #64 回放工具单测（解析/对齐/统计/$PDBG 导出）

cargo build -p pacer-firmware --release --target thumbv7em-none-eabihf
```

`cargo build --workspace` 会把固件也编到宿主机会链接失败（`cortex-m-rt` 的向量表只能在
thumb 目标链接），本机构建请带上 `--target` 或用 `--exclude pacer-firmware`。

实测环境 rustc 1.95.0：单测 89 passed，仿真 9/9 场景 PASS；release 编译约 3–26 s
（增量/冷编译），ELF 1.3 MB（含 debuginfo），零编译告警。

### 无硬件怎么验

| 层 | 能验什么 | 覆盖不到 |
|---|---|---|
| `pacer-core` 单测 | 滤波、PID、混控、状态机、安全链、协议编解码 | 时序、时序相关的耦合 |
| `pacer-sim` 闭环 | 解锁/起飞/降落全流程、姿态收敛、三类安全保护、IMU 失效、定高抗阵风与 ToF 掉线降级 | 真实气动、ESC、振动 |
| 真机（ST-Link + probe-rs/RTT） | I2C 时序、ESC 死区与响应、供电纹波、振动下的姿态 | —— |

仿真跑的是固件里同一份 `ControlLoop`，不是另写一套对照实现——固件 `main.rs` 每拍只做
"读 IMU / 读电池 / 调 `step` / 写 PWM"，所以这里的 PASS 对真机逻辑是有意义的。

## 协议

| 链路 | 帧 | 说明 |
|---|---|---|
| 遥控 | 19 B，`0xAA55` 头 + XOR 校验 | 4 通道摇杆 + 开关位 |
| 无线命令 | `0xAA5A` 头 | PC → 飞控远程下发 CLI 命令 |
| 遥测 | 20 B 二进制 | 姿态 / 电机 / 电池 / 状态位 |
| CLI | 文本行 | USART1 交互 |
| 调试帧 | `$PDBG,...*CS` 文本行（#53） | USART1，默认 20Hz：姿态 R/P/Y + 四轴输出/混控/脉宽，XOR 校验 |

### 串口调试帧与上位机工具（#53）

固件在 USART1（115200 8N1）默认输出 20Hz 调试帧：

```
\r\n$PDBG,seq,t_ms,state,R,P,Y,out1,out2,out3,out4,mix1,mix2,mix3,mix4,us1,us2,us3,us4*CS\r\n
```

- 电机顺序固定 `1=FL, 2=FR, 3=RL, 4=RR`；`out` 是实际写 PWM 的归一化输出，
  `us` 是实际脉宽（1000~2000μs）；`mix` 是混控计算值。
- **未解锁（Disarmed/Armed）安全语义**：`out1..4` 恒 0、`us1..4` 恒 1000，
  `mix1..4` 是随倾斜实时变化的**预览混控**（只用于打印，没有任何写 PWM 的
  路径）——桌面无桨倾斜机身即可看四轴会怎么响应。
- 校验 `CS` = `$` 与 `*` 之间（不含）所有字节的异或，2 位大写 hex。
- CLI：`dbg`（查询）、`dbg on`、`dbg off`、`dbg hz <N>`（1~50）。
- 调试帧开启时不发二进制 MAVLink 心跳（防乱码）；`telem on` 仍可显式打开。

上位机工具 `scripts/pacer_monitor.py`（跨平台 Python 3）：

```bash
pip install pyserial                      # 只有真实串口需要；replay/demo/测试用标准库

python3 scripts/pacer_monitor.py --port COM3 --baud 115200   # 真实串口（dtr/rts 拉低，防误复位）
python3 scripts/pacer_monitor.py --replay scripts/sample_pacer_serial.log --plain
python3 scripts/pacer_monitor.py --demo                    # 内置模拟流
python3 scripts/pacer_monitor.py --demo --csv frames.csv   # 帧存 CSV
python3 scripts/test_pacer_monitor.py                      # 单元测试（unittest）
```

- 中途接入自动同步：按字节缓冲遇 `\n` 切行、丢弃接入后的残段，行内查找
  `$PDBG,` 前缀并校验 `*CS`，粘着 `> ` 或乱码也能取出完整帧。
- 兼容旧 `ATT R=.. P=.. Y=..`、`[STATUS]`、`S0~S11`/`BOOT FAIL` 启动日志
  （原样显示）；二进制噪声（如 MAVLink `0xFD`）与坏校验帧单独计数，不输出乱码。
- 界面区分「实际 PWM 输出」与「未解锁混控预览（安全，电机停转）」两组数据，
  实时显示 R/P/Y、状态、帧率与 M1~M4 柱状条；`--plain` 逐行打印便于存日志。

### 3D 姿态展示工具（#56）

`scripts/pacer_attitude_viewer.py` + `scripts/pacer_attitude_viewer.html`：PC 端
图形化机身姿态展示。本地 HTTP 服务 + SSE 推送，浏览器打开即用；页面纯
HTML5 Canvas 2D + 自写 3D 透视投影实现，**100% 离线，无任何外网资源**。
解析复用 `pacer_monitor.py` 同一套实现（含 `$` 的异或校验、中途接入同步、
二进制噪声只计数）。

```bash
pip install pyserial                      # 只有真实串口需要；replay/demo/测试用标准库

python3 scripts/pacer_attitude_viewer.py --port COM3 --baud 115200     # 真实串口
python3 scripts/pacer_attitude_viewer.py --port /dev/ttyUSB0           # Linux 串口
python3 scripts/pacer_attitude_viewer.py --replay scripts/sample_pacer_serial.log   # 回放日志（按原节奏，循环）
python3 scripts/pacer_attitude_viewer.py --demo                        # 内置模拟流
python3 scripts/test_pacer_attitude_viewer.py                          # 单元测试（unittest，不需要串口）
```

单元测试里有 `TestPageRuntimeSmoke`：用 `node` 把页面里的整段 `<script>`
真实执行一遍（`scripts/_page_smoke_node.js` 给 `document`、`EventSource`、
`requestAnimationFrame` 等做最小替身），断言 `connectSSE()` 真的把
`onmessage` 挂上、喂 `$PDBG` / `ATT` 帧后状态栏与电机面板被更新、
`frameLoop()` 不抛错；并把历史 bug（`es.onmessage` 未定义、被 `try/catch`
吞掉导致画面不刷新）注回去，反向验证这条回归确实抓得住。另有
`TestProject3DProjection`（#59）：用 `node` 真跑 `scripts/_projection_node.js`
（同样最小替身），在默认视角下实际计算投影坐标，断言 3D 视图左右不镜像
（FRONT 比机尾更远、M1 FL 在 M2 FR 左边）、Roll/Pitch/Yaw 方向与页面约定
一致、任意姿态下电机圆盘/标签/FRONT 箭头不超出 420x360 画布、机身面按
深度从远到近排序绘制。这些项需要本机有 `node`（没装时自动 skip 并写明
原因）；其余 Python 单测只用标准库。

页面脚本的替身统一用 `Object.defineProperty(globalThis, ...)` 定义：较新的
Node（21+）把 `navigator`、`EventSource` 等内建量定义为只读 getter，直接赋值
会抛 `Cannot set property ... which has only a getter`；这样 Node 20 和
Node 24 都能跑。

SSE 推送是**事件驱动、随到随发**：`/events` 队列空时用条件变量等待并大约每秒
发一条注释行保活，一有新帧立刻写出，不会攒成「一秒一批」（否则浏览器每批只
画得出最后一帧，回放会长时间停在每轮末尾的 `R=2.1`）。`TestSseDeliveryLatency`
按 50ms 发布节奏断言单帧「发布→到达」延迟与相邻间隔都在毫秒级，并把旧实现
（`sleep(1.0)` 轮询）注回去验证这两条测试确实抓得住。

参数：数据源 `--port` / `--replay` / `--demo` 三选一；`--baud`（默认 115200）、
`--host`（默认 127.0.0.1）、`--http-port`（默认 8765，被占用时给出清楚提示）、
`--no-open`（不自动开浏览器）、`--speed`（回放倍率，0=尽快）、`--no-loop`
（回放不循环）。

两种串口连接方式：

- **默认：Python 后端经 pyserial 读串口**，SSE（`/events`）实时推页面。
  打开串口显式 `dtr=False, rts=False` 防误复位；只读串口，不向板子发数据。
  兼容所有浏览器，也支持 `--demo` / `--replay`。
- **可选：页面「浏览器直连串口」按钮**，Web Serial API（Chrome/Edge 在
  `localhost` 下可用），不支持的浏览器按钮置灰并说明原因。Web Serial 读到
  的字节走页面内同一套解析逻辑（同样含 `$` 校验、`ATT` 解析），打开时同样
  不拉高 DTR/RTS。

界面各区域：

- **3D 机身视图**：相机位于机尾后方（+z 侧）朝机头（-z）俯视，左右与方向
  约定一致（不镜像）；X 型布局，电机 `M1 FL`（左前）/`M2 FR`（右前）/
  `M3 RL`（左后）/`M4 RR`（右后），机头红色箭头 + `FRONT` 标识；随
  Roll/Pitch/Yaw 实时 3D 旋转；机身面与机臂/电机按深度从远到近绘制
  （画家算法）；默认视角下任意姿态（Roll/Pitch ±45°、Yaw 0~360°）电机圆盘、
  标签与 `FRONT` 箭头完整显示、不被画布裁切；鼠标拖拽调观察视角（往下拖更
  俯视）、「重置视角」「偏航归零」按钮；四个电机圆盘颜色/大小随展示值强弱
  变化（未解锁用预览混控，解锁飞行用实际输出）。
- **人工地平线**：地平线随 Roll 旋转、随 Pitch 上下移动，显示 R/P/Y 实时数值
  （1 位小数）。
- **四路电机面板**：M1~M4 柱状图、百分比与 PWM 脉宽；state 0/1 醒目标注
  「未解锁混控预览（安全，电机停转）」（实际 PWM 显示 0% / 1000μs），state≥2
  标注「实际 PWM 输出」；`ATT` 行无电机数据时显示「无电机数据」而不是 0。
- **链路状态栏**：数据源模式、帧率、有效帧/坏帧/噪声计数、飞行状态名、
  最近的启动或状态日志；超 1 秒无新帧提示「无数据」。截断/坏校验帧与二进制
  噪声（MAVLink `0xFD` 等）只计数不显示乱码，姿态保持上一帧有效值。

**姿态方向约定（与 pacer-core 一致）**：Roll 正 = 右滚（右侧向下、左侧抬起）；
Pitch 正 = 机头向下（前倾/低头）；Yaw 正 = 机头向左（从上往下看逆时针）。


## 安全

- 未解锁时四路 PWM 锁死 1000 μs，不输出功率
- 信号丢失 → 不直接降落（#7/#9）；先悬停等待（等待时长暂定，见
  CFG_LOSTLINK_WAIT_SEC，#15），遥控帧停止由新鲜度判定发现（与仿真
  同一套）。等待超时且有定位则自动返航，无定位继续等待。
- 倾斜超 60° 触发急停；电池低于 9.6 V 强制降落
- 装机首飞前必须完成联调：先验 IMU，再验遥控，最后上桨
