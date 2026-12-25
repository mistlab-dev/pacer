r"""向 PACER 串口 CLI 发一条命令并打印回显（用户程序 8N1，不写 flash）。

打开串口前把 DTR/RTS 拉低，避免 USB 转串口误复位板子。

用法:
    py scripts/send_cli.py COM3 magtest [--wait 3] [--grep mstctrl]
"""
import argparse
import sys
import time

import serial


def open_port(port: str, baud: int) -> serial.Serial:
    # 与 pacer_monitor.py 相同：先构造未打开的 Serial()，在 open() 前把
    # DTR/RTS 设为 False。Serial(port=...) 会立刻按默认值拉高这两根线。
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = baud
    ser.bytesize = 8
    ser.parity = serial.PARITY_NONE
    ser.stopbits = 1
    ser.timeout = 0.2
    for name in ("dtr", "rts"):
        try:
            setattr(ser, name, False)
        except (AttributeError, ValueError, OSError):
            pass
    ser.open()
    return ser


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("port")
    ap.add_argument("cmd")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--wait", type=float, default=3.0, help="发完后继续收多少秒")
    ap.add_argument("--grep", default=None, help="只打印包含该子串的行")
    a = ap.parse_args()

    s = open_port(a.port, a.baud)
    try:
        time.sleep(0.3)
        while s.in_waiting:
            s.read(4096)
        s.write((a.cmd.strip() + "\r\n").encode())
        end = time.monotonic() + a.wait
        out = b""
        while time.monotonic() < end:
            d = s.read(4096)
            if d:
                out += d
    finally:
        s.close()

    txt = out.decode("ascii", "replace")
    for line in txt.splitlines():
        if a.grep is None or a.grep in line:
            sys.stdout.write(line.strip() + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
