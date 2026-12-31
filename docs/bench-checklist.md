# PACER 无桨台架核对清单（issue #81）

> 装机首飞前必须完成联调：先验 IMU，再验遥控，最后上桨（README「安全」）。
> 本清单区分 **基础检查**（不必等待 #77/#78/#79）与 **新增传感器检查**
> （依赖对应议题合入与硬件接入）。
>
> **模拟测试通过不能代替实机验收**：`scripts/bench_check.py` 的模拟
> 测试只验证脚本自身行为；下面全部项目必须由人工在无桨实机上完成，
> 每一项都要保存原始串口日志。

## 使用方式

1. **人工拆除桨叶**（B 部分前置条件，未拆桨不得通电测试电机相关项）。
2. 烧录当前固件（`firmware/`），串口 115200 8N1（USART1，PA9/PA10；
   打开串口前把 DTR/RTS 拉低，`send_cli.py` / `pacer_monitor.py` /
   `bench_check.py` 已内置该处理，避免 USB 转串口误复位板子）。
3. 运行只读检查脚本（只发送只读查询，不解锁、不驱动电机、不写 Flash、
   不修改参数）：
   ```
   python3 scripts/bench_check.py --port COM3 --out-dir bench_logs
   ```
   输出 `bench_raw.log`（原始串口日志）、`bench_report.json` /
   `bench_report.txt`（检查结果）。串口超时/断开时脚本在有限时间内结束
   并报告错误，已收集的原始日志仍会保存。
4. 脚本未覆盖或需要人工判断的项目按本清单逐项核对，每项保存原始
   串口日志（可用 `scripts/pacer_monitor.py --port COM3 --plain` 录制，
   或 `scripts/send_cli.py COM3 <cmd> --wait 3` 单条查询）。
5. 全部项目通过后才进入装桨首飞。

## 只读命令白名单（脚本自动发送，人工复核可复用）

`help` `status` `sysinfo` `dump` `imu` `mag` `bias` `bias mag`
`config` `mode` `dbg` `gps` `pos` `alt` `scan` `mem`

- 白名单逐条对照固件 CLI（`crates/pacer-core/src/cli.rs` +
  `firmware/src/main.rs`）确认无副作用。
- **`magtest` 不在白名单内**：它会改写 I2C master 配置（关 SLV0、清
  BYPASS_EN、复位 I2C master）且结束后不恢复常规磁力计配置，不是只读
  查询，脚本自动流程一律不发送；如需磁力计 master 链路诊断，按 A5 的
  **人工步骤**执行（先保存正常 `mag` 读数 → `magtest` → 重新上电 →
  再判断磁力计读数）。
- **不要**在联调中发送：`log`（导出完成会清空飞行记录缓冲）、
  `imulog`（改变采集状态）、`arm` / `motor`（解锁/驱动电机）、
  `set` / `reset` / `config set` / `bias ... x|y|z` / `bias mag reset`
  （写参数/写 Flash）、`calib`（校准）、`reboot`（重启）、`confirm`
  （清除解锁锁）、`telem on/off` / `dbg on/off` / `mode rate|angle` /
  `alt on|off` / `pos on|off`（改变运行状态）。

## A. 基础检查（无桨，不依赖新增传感器）

| # | 项目 | 方法 | 通过标准 | 日志 |
|---|------|------|----------|------|
| A1 | 启动过程完整 | 上电观察启动日志（脚本自动收集） | `S0 done` ~ `S11 done: TIM2/RTIC READY` 全部出现，无 `BOOT FAIL:` | 保存启动段原始日志 |
| A2 | 复位原因正常 | 启动日志 `RST: now=`（脚本自动收集） | `power-on` / `pin (NRST)` / `software` 属正常；`watchdog (IWDG/WWDG)` 属异常（需人工排查后 `confirm`）；`unknown` 需人工判断 | 保存启动段原始日志 |
| A3 | IMU 零偏加载/标定 | 启动日志 `PACER IMU CAL LOADED/DONE/PARTIAL` | LOADED 或 DONE；PARTIAL/SKIP 需人工核对静置条件后重试 | 保存启动段原始日志 |
| A4 | IMU 读数 | `imu` 命令（脚本自动发送） | 有回复且 az 在 1g 邻域（±8g 量程 1g≈4096 LSB）；**人工核对三轴方向**（沿机体轴分别倾斜，读数符号与方向一致） | 保存 `imu` 回复 + 人工倾斜时的读数 |
| A5 | 磁力计读数与方向 | `mag` / `bias mag`（脚本自动发送）；`magtest` 为**人工诊断步骤**（见下） | `status=ok`（或 degr）、fused=1、原始读数非全零；**人工核对方向**（绕轴旋转，航向变化方向正确） | 保存 `mag`/`bias mag` 回复 |
| A5a | 磁力计 master 链路诊断（人工，可选） | 人工执行，脚本不发：①先保存正常的 `mag` 读数（A5）→ ②人工发送 `magtest`（`send_cli.py COM3 magtest --wait 5`，仅 Disarmed）→ ③**做完后重新上电**（magtest 改写 I2C master 配置且结束不恢复，复电后固件重新初始化磁力计链路）→ ④重新上电后再发 `mag`，结合诊断输出与复电后读数判断磁力计链路 | 诊断输出与复电后 `mag` 读数一致、链路正常；判断以复电后读数为准 | 保存 `magtest` 回复 + 复电后 `mag` 回复 |
| A6 | 遥控帧接收 | `dump` 的 `rc frames/drops/fresh`（脚本自动收集） | frames>0、drops 不增长、fresh=1 | 保存 `dump` 回复 |
| A7 | 遥控通道方向（人工） | 逐通道推杆，观察 `status`/`$PDBG` 姿态响应 | 各通道方向与机体运动一致；**人工操作**，脚本不驱动电机 | 保存推杆过程的 $PDBG 日志 |
| A8 | 失联等待/交回手动（人工） | 解锁前断开遥控（无桨、未解锁状态观察状态机） | 断开遥控后进入等待（LostLinkWait），恢复后交回手动；**不得自动降落** | 保存失联/恢复过程日志 |
| A9 | 控制节拍 400 Hz、单拍耗时 | `sysinfo` / `dump` 的 `tick_us last/max/over`（脚本自动收集） | 控制节拍 400 Hz；last 与 max < 2.5 ms（2500 μs）且 over=0 | 保存 `sysinfo`/`dump` 回复 |
| A10 | 电池电压 | `status` / `config` 的 `bat=`（脚本自动收集） | 读数与万用表实测一致（±0.2V） | 保存 `status`/`config` 回复 |
| A11 | $PDBG 调试帧 | 脚本自动收 3s 窗口 | 帧校验通过、无坏帧刷屏（20Hz） | 保存 $PDBG 段原始日志 |
| A12 | I2C 总线 | `scan`（脚本自动发送，仅 Disarmed） | 扫到 IMU 0x68/0x69（及已接外设地址），无总线卡死 | 保存 `scan` 回复 |

## B. 参数掉电保存（人工单独操作，不由只读脚本写入）

| # | 项目 | 方法 | 通过标准 | 日志 |
|---|------|------|----------|------|
| B1 | 零偏掉电保存 | 上电完成标定（A3）→ 断电 → 重新上电 | 第二次上电出现 `PACER IMU CAL LOADED` | 保存两次上电日志 |
| B2 | 运行参数掉电保存 | 人工用 `config set hover_thr <v>` 修改（**人工执行**，脚本不写）→ 断电 → 上电 `config` 查询 | 修改值仍在（脚本只做查询核对） | 保存修改与核对日志 |

## C. 新增传感器检查（依赖对应议题合入与硬件接入后补测）

| # | 项目 | 依赖 | 方法 | 通过标准 | 日志 |
|---|------|------|------|----------|------|
| C1 | ToF 读数 | #77（PR #85 合入 + 驱动接入） | `alt` 的 `tof=` 标志（脚本自动收集；未安装时启动日志 `PACER TOF: NOT INSTALLED` 标 NOT_INSTALLED 跳过） | tof=1 且读数与实际距离一致（人工用已知距离核对） | 保存 `alt` 回复 + 人工核对记录 |
| C2 | 气压高度 | #78（气压计硬件确定后） | 人工核对高度估计与实际（议题合入后补充方法） | 读数一致 | 保存核对日志 |
| C3 | GPS | #79（GPS 串口驱动接入后） | `gps` 命令（脚本自动收集；未安装时标 NOT_INSTALLED 跳过） | status=Fresh、sats>0、hdop 合理；人工核对坐标 | 保存 `gps` 回复 |
| C4 | 光流定点 | #86（PMW3901 驱动合入后） | 议题合入后补充方法 | 议题口径 | 保存核对日志 |

> C 部分传感器未安装时，脚本标 `NOT_INSTALLED`，不影响 A 部分基础检查
> 的通过判定；安装后按本清单补测并保存日志。

## 验收纪律

- **全部 A/B（及已接入的 C）项目通过后，才进入装桨首飞。**
- 模拟测试（`scripts/test_bench_check.py`）通过不能代替实机验收。
- 每一项的原始串口日志随验收材料归档（脚本输出目录 `bench_logs/`，
  人工项目按上表逐项保存）。
