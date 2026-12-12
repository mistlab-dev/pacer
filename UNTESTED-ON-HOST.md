# UNTESTED-ON-HOST

按任务要求，本分支（feat/pacer-gps-software）的编译与测试**未在本机运行**：
未执行 cargo build / cargo test / cargo check / rustc / 任何固件交叉编译
（Pico 宿主机内存有限，禁止编译）。

测试以源码形式写入 crates/pacer-core/src/gps.rs（12 个单测）和
crates/pacer-sim/tests/gps_inject.rs（3 个测试），需要在使用方机器上
以 cargo test -p pacer-core -p pacer-sim 验证。

范围确认：
- 纯软件 GPS 解析（NMEA 0183 GGA/RMC）+ 仿真注入，无硬件依赖。
- 未分配任何引脚，未使用/未配置 USART1（调试/CLI）或 USART3（遥控）。
- 未实现返航（RTH）、未改失控行为、未加自动降落、未改降落逻辑。
- 未声称 GPS 硬件已连接：硬件未接线，仅为软件解析 + 仿真注入。

## 2026-12-12 PR #18 review-fix（cbd0500 之上）

- 本轮 review-fix（编译错误、RMC 字段下界、nmea_coord 小数位切分）同样未在本机编译或测试（按任务要求禁跑 cargo/rustc，OOM 风险），仅经人工代码审阅验证。
