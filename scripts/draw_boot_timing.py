# -*- coding: utf-8 -*-
"""
PACER (STM32H743) 启动 / 烧录 / 初始化时序图 PNG 绘制。

证据分级（严格区分已验证与未验证，不把推测画成事实）：
  [已验证] 来自 flash_pacer.log / flash_diag.log（CubeProgrammer 真机烧录日志）
           以及 LXB743ZI-P1串口烧录操作记录.md（按键时序、接线）。
  [源码顺序] 来自 firmware/src/main.rs 的 init 打印点顺序；真机串口逐行回显未保存，
           属"固件设计顺序，待真机串口抓包确认"，不作为已发生事实。
  [待确认] 本机未留存真机串口回显记录，故障/静默具体根因尚未确认。
"""
from PIL import Image, ImageDraw, ImageFont
from pathlib import Path

W, H = 1960, 1400
OUT = Path(__file__).resolve().parent.parent / "firmware" / "build" / "pacer_boot_timing.png"

# ---- palette ----
BG = "#FFFFFF"
INK = "#1A1A1A"
GRID = "#D9D9D9"
VERIFIED = "#2E7D32"
VERIFIED_FILL = "#E8F5E9"
DESIGN = "#E65100"
DESIGN_FILL = "#FFF3E0"
UNVER = "#757575"
UNVER_FILL = "#F0F0F0"
FAULT = "#C62828"
FAULT_FILL = "#FDECEA"
BLUE = "#1565C0"

FONT = "C:/Windows/Fonts/msyh.ttc"
FONT_BD = "C:/Windows/Fonts/msyhbd.ttc"


def f(size, bold=False):
    return ImageFont.truetype(FONT_BD if bold else FONT, size)


img = Image.new("RGB", (W, H), BG)
d = ImageDraw.Draw(img)

# ---- layout constants ----
X0, X1 = 280, 1900
TOP = 150
# phase columns
PHASES = [
    ("P1 进入 Bootloader\n(按键时序)", 280, 540),
    ("P2 Bootloader 握手识别\n(COM3 115200 8E1)", 540, 880),
    ("P3 烧录 + 校验\n(已验证日志)", 880, 1230),
    ("P4 退出 Bootloader\n复位启动用户程序", 1230, 1450),
    ("P5 用户程序 init 阶段\n(固件源码顺序·待真机确认)", 1450, 1760),
    ("P6 故障 / 静默点\n(待确认·未定性)", 1760, 1900),
]

# ---- title ----
d.text((30, 22), "PACER 飞控 STM32H743 — 启动 / 烧录 / 初始化时序图", font=f(30, True), fill=INK)
d.text((30, 70), "板型 LXB743ZI-P1 (H743ZIT6) · 链路 CH347T UART <-> USART1: PA9=TX, PA10=RX · 115200 8E1",
       font=f(17), fill=INK)

# ---- legend ----
ly = 112
legend = [
    (VERIFIED_FILL, VERIFIED, "已验证（真机烧录日志 / 操作记录）"),
    (DESIGN_FILL, DESIGN, "固件源码设计顺序（真机回显待确认）"),
    (UNVER_FILL, UNVER, "未验证 / 待确认（不画成事实）"),
    (FAULT_FILL, FAULT, "故障 / 静默区段（根因未确认）"),
]
lx = 30
for fill, edge, txt in legend:
    d.rectangle([lx, ly, lx + 26, ly + 18], fill=fill, outline=edge, width=2)
    d.text((lx + 34, ly - 1), txt, font=f(15), fill=INK)
    lx += 34 + d.textlength(txt, font=f(15)) + 30

# ---- phase header ----
for title, a, b in PHASES:
    d.rectangle([a, TOP, b, TOP + 64], fill="#F5F7FA", outline=GRID, width=1)
    lines = title.split("\n")
    for i, ln in enumerate(lines):
        d.text((a + 8, TOP + 8 + i * 22), ln, font=f(14, True), fill=INK)

# ---- row definitions ----
rows = [
    ("BOOT0 按键", 230, 300),
    ("RESET 按键", 310, 380),
    ("串口链路\nCH347 <-> PA9/PA10", 390, 470),
    ("Bootloader 日志\n(CubeProgrammer)", 480, 660),
    ("用户程序 init 日志\n(main.rs 打印点)", 670, 1050),
    ("故障 / 状态标注", 1060, 1180),
]

for name, ya, yb in rows:
    d.line([X0, ya, X1, ya], fill=GRID, width=1)
    d.line([X0, yb, X1, yb], fill=GRID, width=1)
    d.text((30, (ya + yb) // 2 - 18), name, font=f(16, True), fill=INK)

# phase vertical separators
for _, a, b in PHASES:
    d.line([a, TOP, a, 1180], fill=GRID, width=1)
d.line([X1, TOP, X1, 1180], fill=GRID, width=1)


def box(ax, ay, bx, by, fill, edge, width=2, dash=False):
    if dash:
        # approximate dashed rect
        for x in range(int(ax), int(bx), 10):
            d.line([x, ay, min(x + 6, bx), ay], fill=edge, width=width)
            d.line([x, by, min(x + 6, bx), by], fill=edge, width=width)
        for y in range(int(ay), int(by), 10):
            d.line([ax, y, ax, min(y + 6, by)], fill=edge, width=width)
            d.line([bx, y, bx, min(y + 6, by)], fill=edge, width=width)
    else:
        d.rectangle([ax, ay, bx, by], fill=fill, outline=edge, width=width)


def text(x, y, s, size=14, bold=False, fill=INK, line=20):
    for i, ln in enumerate(s.split("\n")):
        d.text((x, y + i * line), ln, font=f(size, bold), fill=fill)


# ============ P1 按键时序 (已验证, 操作记录) ============
# BOOT0: 按下保持到 ~P1 末; RESET 点按
box(300, 244, 520, 286, VERIFIED_FILL, VERIFIED)
text(308, 250, "BOOT0 按住不放\n（保持 ≥0.5s）", 13, True, VERIFIED)

box(348, 324, 430, 366, VERIFIED_FILL, VERIFIED)
text(356, 332, "点按 RESET", 12, True, VERIFIED)
# RESET 松开箭头说明
text(440, 332, "按下后\n立刻松开", 12, fill=INK)

# P1 串口等待
box(300, 404, 520, 456, UNVER_FILL, UNVER, dash=True)
text(308, 412, "在 BOOT0 仍按住 / 刚松开的\n窗口内发起 115200 8E1 连接", 12, fill=UNVER)

# ============ P2 Bootloader 握手识别 (已验证日志) ============
box(552, 492, 868, 648, VERIFIED_FILL, VERIFIED)
p2 = (
    "· COM3 opened · 8E1 / 115200 / flow=off\n"
    "· Activating device: OK\n"
    "· Chip ID: 0x450\n"
    "· BootLoader protocol version: 3.1\n"
    "· Device: STM32H7xx · Cortex-M7\n"
    "· NVM size: 2 MBytes (default)\n"
    "（0x7F 同步 → 应答 0x79 ACK）"
)
text(560, 500, p2, 13, False, INK, 21)

# ============ P3 烧录 + 校验 (已验证日志) ============
box(892, 492, 1218, 648, VERIFIED_FILL, VERIFIED)
p3 = (
    "· 解析 bin -> 擦除 sector 0 (0x08000000)\n"
    "· Download 进度 0→100% → download complete\n"
    "· Verify 进度 0→100% → verified successfully\n"
    "\n"
    "实测耗时（日志）：\n"
    "· pacer.bin 115.79KB：下载 18.386s / 校验 13.354s\n"
    "· diag_panic.bin 23.64KB：下载 7.605s / 校验 2.732s"
)
text(900, 500, p3, 12.5, False, INK, 20)

# ============ P4 退出 / 复位启动 ============
box(1240, 244, 1440, 286, UNVER_FILL, UNVER, dash=True)
text(1248, 250, "BOOT0 恢复低电平", 12, fill=UNVER)

box(1268, 324, 1360, 366, VERIFIED_FILL, VERIFIED)
text(1276, 332, "按一次 RESET", 12, True, VERIFIED)
text(1370, 332, "启动用户程序", 12, fill=INK)

box(1240, 404, 1440, 456, DESIGN_FILL, DESIGN)
text(1248, 412, "用户程序从 0x08000000\n开始执行（向量表 / 入口）", 12, fill=DESIGN)

# ============ P5 用户程序 init 阶段 (源码顺序, 待真机确认) ============
box(1460, 480, 1750, 1040, DESIGN_FILL, DESIGN)
p5 = (
    "init 顺序（main.rs 源码，打印点）：\n"
    "────────────────────────────\n"
    "(1) 时钟 HSI->PLL->256MHz\n"
    "(2) DWT 周期计数器\n"
    "(3) DBGMCU 冻结 IWDG + IWDG 启动\n"
    "(4) GPIO / LED PE1\n"
    "(5) USART1 PA9/PA10 @115200\n"
    "    打印: === PACER (H743, Rust) ===\n"
    "          PACER INIT START\n"
    "          Type 'help'…  >\n"
    "(6) USART3 PD8/PD9 @115200（遥控）\n"
    "(7) I2C1 PB6/PB7 @400k + ICM20948 init\n"
    "(8) FLASH split（偏置持久化扇区）\n"
    "    IMU 分支打印：\n"
    "      OK+记录: IMU OK / CAL LOADED\n"
    "      OK+标定: IMU OK / CAL DONE\n"
    "      失败:     NO IMU\n"
    "(9) ControlLoop::new()\n"
    "(10) TIM1 PWM 50Hz，四路锁 1000us\n"
    "    打印: PWM ENABLED (1000us idle)\n"
    "          LINK DEBUG ON  >\n"
    "(11) ADC1 PA5 电池采样\n"
    "(12) 遥控/命令 FSM、遥测 MAV 头\n"
    "(13) TIM2 400Hz 节拍中断 listen\n"
    "(14) 打印: PACER RTIC READY  >\n"
    "(15) 返回 Shared/Local，RTIC 调度\n"
    "     ctrl_tick（400Hz 控制环）"
)
text(1468, 490, p5, 12, False, INK, 19)

# ============ P6 故障 / 静默 (待确认) ============
box(1768, 670, 1892, 1040, FAULT_FILL, FAULT, dash=True)
p6 = (
    "静默 / 故障点\n（本机未留存\n真机串口回显）\n"
    "──────────\n"
    "候选停滞区\n（源码可推断，\n尚未定性）：\n"
    "· (1) 之前：\n"
    "  RTIC 启动前 /\n"
    "  时钟或 DWT\n"
    "· (7) I2C1/IMU\n"
    "  无应答挂起\n"
    "· (5)/(6) USART\n"
    "  unwrap 失败\n"
    "· 其它 HardFault\n"
    "──────────\n"
    "须用 serial_probe\n"
    "抓包 + diag_panic\n"
    "分段探针定位"
)
text(1776, 680, p6, 12, False, FAULT, 19)

# ---- row6 故障标注行 ----
box(300, 1072, 1750, 1164, UNVER_FILL, UNVER, dash=True)
text(
    312, 1082,
    "现状结论：现有材料只验证到「Bootloader 可连接、擦除/下载/校验成功」；"
    "用户程序在上电后串口实际输出到哪一行、是否静默及停滞在哪一级，"
    "本机没有保存真机回显记录，属待确认项，图中不以实线/既定结论呈现。",
    13, False, INK, 22,
)

# ---- bottom notes: 接线 ----
by = 1210
d.text((30, by), "接线（以 LXB743ZI-P1 官方原理图 H1 为准，已验证）", font=f(16, True), fill=INK)
notes = [
    "· CH347 TXD1 -> USART1_RX / PA10；CH347 RXD1 -> USART1_TX / PA9；GND <-> GND。",
    "· CTS/RTS/NRST 手动串口 ISP 不接；禁止裸接 RTS→NRST；禁止把转换器 5V 接到板上 +5V 或 BOOT0。",
    "· 探针脚本：boot_probe.py（0x7F 同步 / 0x79 ACK / 0x1F NACK）、serial_probe.py（只读监听回显）、flash_uart.py（CubeProgrammer CLI 烧录）。",
    "· diag_panic.rs 分段探针：Stage0 时钟+USART1 -> (1) USART3 -> (2) I2C1 -> (3) FLASH -> (4) TIM1 PWM -> (5) ADC1 -> (6) TIM2；"
    "若真机停在 marker N，静默点为下一外设（或 RTIC 启动前）。stage 回显同样待真机抓包确认。",
]
for i, n in enumerate(notes):
    d.text((30, by + 30 + i * 26), n, font=f(13), fill=INK)

OUT.parent.mkdir(parents=True, exist_ok=True)
img.save(OUT, "PNG")
print("saved:", OUT)
