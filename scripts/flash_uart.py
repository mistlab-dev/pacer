"""通过 STM32CubeProgrammer CLI 经 CH347 UART 烧录 swd_log_test.bin（ROM bootloader, 115200/8E1）。

前置（物理，AI 无法代按）：按操作记录时序进入 Bootloader —— 按住 BOOT0 → 点按 RESET → 保持 BOOT0 约 0.5s。
接线（仅官方原理图 H1）：
  pin5 USART1_RX/PA10 ← CH347 TXD
  pin6 USART1_TX/PA9  → CH347 RXD
  pin3 GND ↔ CH347 GND
  不接 5V / NRST / SWD 信号。
用法:
  py scripts\flash_uart.py COM3 firmware\build\swd_log_test.bin
"""
import subprocess
import sys
from pathlib import Path

CLI = r"C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe"
FLASH_BASE = "0x08000000"


def main() -> int:
    port = sys.argv[1] if len(sys.argv) > 1 else "COM3"
    bin_path = Path(sys.argv[2] if len(sys.argv) > 2 else
                     r"firmware\build\swd_log_test.bin")
    if not bin_path.is_absolute():
        bin_path = Path(__file__).resolve().parent.parent / bin_path
    if not bin_path.exists():
        print(f"bin 不存在: {bin_path}")
        return 2

    cmd = [
        CLI,
        "-c", f"port={port} br=115200 P=EVEN",
        "-d", str(bin_path), FLASH_BASE,
        "-v",
    ]
    print(" ".join(cmd), flush=True)
    # #92：CLI 进度条输出含非 UTF-8 字节（0xB1 等），text=True 直接
    # UnicodeDecodeError 崩溃——烧录实际已成功却报失败，重试可能打断
    # 烧录留下残缺镜像。固定 utf-8 + errors="replace"，解码永不抛异常。
    proc = subprocess.run(
        cmd, capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=300
    )
    print(proc.stdout)
    if proc.stderr:
        print(proc.stderr, file=sys.stderr)
    return proc.returncode


if __name__ == "__main__":
    raise SystemExit(main())
