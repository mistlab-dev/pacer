# PACER 飞控启动链静默诊断归档（STM32H743 / LXB743ZI-P1）

本目录归档 2026-12-13 在鹿小班 LXB743ZI-P1（STM32H743ZIT6，Cortex-M7，2MB Flash）真机上定位“正式固件烧入后 USART1 完全静默、启动早期停机”过程中用到的探针脚本、隔离诊断源码、烧录日志与时序图。

> 说明：这里的 `.rs` 是当时真机验证过的**快照**；可直接编译的活源码位于仓库工作树 `firmware/src/diag_*.rs` 与 `firmware/src/main.rs`。本次归档提交已纳入诊断源码、`firmware/Cargo.toml` 的 bin 条目、`release_diag` profile、`diag_no_iwdg` feature 及配套链接配置。

## 1. 硬件与通路基线（已真机确认）

- 板型/芯片：LXB743ZI-P1，STM32H743ZIT6，Cortex-M7，NVM 2MB。（注：README 早期写法为 STM32H743VI，与此处不一致；issue #31 已确认真机板型以 STM32H743ZI（LXB743ZI-P1 / STM32H743ZIT6）为准，后续外设引脚按 H743ZI 封装选型。）
- 串口：CH347T，`COM3`；ROM Bootloader `115200 / 8E1`，用户固件 `115200 / 8N1`。
- 接线：CH347 TXD1 → PA10(USART1_RX)，CH347 RXD1 → PA9(USART1_TX)，GND ↔ GND；CTS/RTS/NRST 不接，禁止裸接 RTS→NRST。
- 握手读到：Chip ID `0x450`，BootLoader protocol `3.1`，Device `STM32H7xx`，Cortex-M7。
- 进 Bootloader 时序：按住 BOOT0 不松 → 点按 RESET 后立刻松开 RESET → BOOT0 再保持约 0.5s → 8E1 连接；烧完 BOOT0 恢复低电平，按一次 RESET 启动用户程序。详见 `diag/LXB743ZI-P1串口烧录操作记录.md`。

## 2. 真机证据时间线

| # | 镜像 / 来源 | 烧录回读 | 8N1 实测结果 | 结论 |
|---|---|---|---|---|
| 1 | `pacer.bin`（正式 RTIC 固件） | verified | 0 字节 | 正式链早期静默 |
| 2 | `diag_panic.bin`（独立 Stage 探针） | verified | 0 字节 | 未达首行 |
| 3 | `pacer_diag.bin`（main.rs 嵌入 STAGE0–6 + panic/HF，release_diag 关 LTO，`#[used]` 保留字符串） | verified，bin 内 11/11 标记在位 | 0 字节 | 当时 BOOT0 未松开，板在 Bootloader |
| 4 | `pacer_no_iwdg.bin`（feature `diag_no_iwdg` 跳过 `iwdg_start()`） | verified | 0 字节 | 同上（Bootloader 状态干扰） |
| 5 | `diag_raw.bin`（最小 bring-up：PWR freeze → 256MHz PLL → GPIOA → PA9/PA10 AF7 → USART1 115200，发一行即停；无 IWDG、无其他外设） | verified（下载 6.658s / 校验 1.794s） | **40 字节**：`PACER RAW BOOT: H743 USART1 115200 8N1` | 最小 USART1 通路在真机正常；前几次 0 字节是 BOOT0 仍按住停在 Bootloader，**不是串口硬件故障** |
| 6 | `pacer_stage.bin`（正式 main.rs，默认 IWDG） | verified | 0 字节 | 正式链仍静默 |
| 7 | `diag_chain.bin`（最小就绪先发 `PACER BOOT`，再按真实 init 顺序复刻前置步骤并打阶段标记；全程不启动 IWDG） | 首版 verified；修复后 30.16KB，下载 8.340s / 校验 3.471s，verified | 首版 0 字节；复测 **275 字节**（一个周期） | 见下 |

### diag_chain 复测（修复前）收到的标记

- 收到：`PACER BOOT`、`STAGE0: DWT+DBGMCU OK`、`STAGE-gpio: GPIO B/D/E + LED OK`、`STAGE1: USART3 OK`、`STAGE2: I2C1 OPEN`、`STAGE3: FLASH split OK`、`STAGE4: TIM1 PWM OK`。
- `PACER PANIC`：`stm32h7xx-hal-0.16.0/src/adc.rs:401:32`。
- 未收到：`STAGE5: ADC1 OK`、`STAGE6: TIM2/RTIC READY`。

## 3. 已定位根因 #1：ADC1 内核时钟选到未使能的 PLL2_P（已在工作树修复）

- 现象：`adc.rs:401` 为 `clocks.pll2_p_ck().expect("ADC: PLL2_P must be enabled")`。
- 原因：RCC 复位后 ADC12 内核时钟 mux 默认 `Pll2P`；本工程只配了 PLL1 供 SYSCLK，**PLL2_P 未使能**，`pll2_p_ck()` 返回 `None`，expect 直接 panic。
- 修复（main.rs 与 diag_chain.rs 同步）：在调用 `ADC1.adc(...)` 之前，把 ADC12 内核时钟切到 `PER(HSI)`。
  - 寄存器：RCC `D3CCIPR` 的 `ADCSEL` 位 16:17，`Per = 2`。
  - 直接写 pac：
    ```rust
    unsafe {
        (*pac::RCC::ptr())
            .d3ccipr
            .modify(|_, w| w.adcsel().per());
    }
    ```
- 修复后复测：panic 位置离开 `adc.rs:401`，说明该 expect 已不再触发。

## 4. 当前阻塞点 #2（未解决）

修复 ADC 时钟后，`diag_chain.bin` 复测仍 **275 字节**，panic 移动到 `stm32h7xx-hal-0.16.0/src/timer.rs:574:1`（`hal!` 宏展开的定时器实现），`STAGE5: ADC1 OK`、`STAGE6: TIM2/RTIC READY` 仍未收到。

- 区间：在 `STAGE4: TIM1 PWM OK` 之后、`STAGE6: TIM2 tick_timer(400Hz)` 之前；TIM1 PWM 已成功。
- 待办：优先核查 TIM2 内核时钟是否也选到未使能的 PLL 输出（与 ADC 同类问题）；若软件侧仍无法定位，需 ST-LINK/V3 或等价调试器抓复位后 PC 与 HardFault 寄存器（HFSR/CFSR/BFAR）。
- 本机尚无在真机验证过串口输出的完整固件基线；`swd_log_test` 为最简回环模板，未确认真机回显。

## 5. 复现命令（仓库根 `D:\work\pacer\pacer`）

构建诊断镜像（必须带 thumbv7em target，否则按主机目标链接会报 cortex-m-rt 内联汇编/未定义符号）：

```powershell
cargo build --profile release_diag --target thumbv7em-none-eabihf --bin diag_chain
# 可选：跳过 IWDG 对照
cargo build --profile release_diag --target thumbv7em-none-eabihf --bin pacer --features diag_no_iwdg
```

导出 bin / hex（`arm-none-eabi-objcopy`，14.2 rel1）：

```powershell
$obj="C:\Program Files (x86)\Arm GNU Toolchain arm-none-eabi\14.2 rel1\bin\arm-none-eabi-objcopy.exe"
& $obj -O binary  <elf> <bin>
& $obj -O ihex    <elf> <hex>
```

握手探针（8E1，只读，不控制 DTR/RTS/NRST/BOOT0）：

```powershell
py scripts\boot_probe.py COM3 115200   # 0x7F 同步；0x79=ACK，0x1F=NACK
```

烧录（CubeProgrammer CLI，0x08000000，带 `-v` 回读校验）：

```powershell
py scripts\flash_uart.py COM3 firmware\build\diag_chain.bin
# 等价 CLI:
# STM32_Programmer_CLI.exe -c "port=COM3 br=115200 P=EVEN" -d <bin> 0x08000000 -v
```

监听（8N1，先开监听、BOOT0 保持低电平、再点一次 RESET）：

```powershell
py scripts\serial_probe.py COM3 115200 N 15
```

## 6. 构建期注意事项（踩过的坑）

- release profile（`opt-level=3` + `lto=true` + `codegen-units=1`）会在链接期回收无直接引用的诊断字符串；诊断用独立 `release_diag` profile（关 LTO、codegen-units=16），并用 `#[used]` 静态标记表强制保留阶段/panic/HF 字面量。
- `.cargo/config.toml` 不要再重复声明 link-arg `-Tlink.x`；链接脚本只由 `firmware/build.rs` 声明一次，否则报 FLASH region already defined。
- 串口取证必须“先监听后 RESET”，且确认 BOOT0 已松开为低；停在 Bootloader 时 8N1 恒为 0 字节，不能误判为 UART 故障。

## 7. 目录内容

- `scripts/`（仓库根，复用探针/烧录/时序图脚本）：`boot_probe.py`、`serial_probe.py`、`flash_uart.py`、`draw_boot_timing.py`。
- `diag/src/`：`diag_raw.rs`（最小出字节基线）、`diag_chain.rs`（阶段对照 + ADC 时钟修复版）、`diag_panic.rs`（早期 panic/HF 探针）、`swd_log_test.rs`（最简回环模板）。
- `diag/logs/`：各次 CubeProgrammer 烧录/回读校验日志（`flash_*.log`）。
- `diag/assets/pacer_boot_timing.png`：启动/烧录/初始化时序与证据分级图。
- `diag/LXB743ZI-P1串口烧录操作记录.md`：按键时序、接线、常见误判记录。

## 8. 本次归档提交边界

### 已纳入本次提交

- 诊断探针源码：`firmware/src/diag_chain.rs`、`diag_panic.rs`、`diag_raw.rs`、`swd_log_test.rs`。
- `firmware/src/main.rs` 中本次诊断相关改动：早期 USART1 panic / HardFault 诊断、init 阶段标记、ADC 内核时钟切 PER(HSI) 修复、`diag_no_iwdg` 跳过 IWDG 对照逻辑。
- 构建配置：`firmware/Cargo.toml`（诊断 bin 条目 / feature）、`Cargo.toml`（`release_diag` / `release_logtest` profile）、`.cargo/config.toml`（链接脚本只由 build.rs 声明）、`Cargo.lock`（移除 `panic-halt`）。
- 归档资料：本目录 `diag/`（README、源码快照 `diag/src/`、烧录日志 `diag/logs/`、时序图 `diag/assets/`、基线镜像 `diag/firmware/`、操作记录）。

### 明确排除、未纳入本次提交（原样保留）

- `crates/pacer-core/src/gps.rs`：PR#18 原有的三处 panic 加固，独立于本次归档；当前与 HEAD 无 diff，未 stage、未触碰。
- `src/main.rs`（宿主 CLI）：与 HEAD 无 diff，未触碰。
- `firmware/build/` 下的 `.bin/.hex` 为可复现构建产物，未入库；受保护的 `pacer.bin`、`flash_pacer.log` 原样保留。
