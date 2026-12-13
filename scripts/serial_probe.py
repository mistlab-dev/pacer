r"""串口探针：按指定波特率/校验位打开 COM 口，监听若干秒，原样回显收到的字节。

用法:
    py scripts\serial_probe.py COM3 115200 N 3
    py scripts\serial_probe.py COM3 115200 E 3   # E=偶校验(Bootloader), N=无校验(用户程序)
不做任何复位/BOOT0 操作，只读。
"""
import sys
import time

import serial


def main() -> int:
    port = sys.argv[1]
    baud = int(sys.argv[2]) if len(sys.argv) > 2 else 115200
    parity_arg = (sys.argv[3] if len(sys.argv) > 3 else "N").upper()
    seconds = float(sys.argv[4]) if len(sys.argv) > 4 else 3.0
    parity = {"N": serial.PARITY_NONE, "E": serial.PARITY_EVEN, "O": serial.PARITY_ODD}[parity_arg]

    print(f"opening {port} @ {baud}, 8{parity_arg}1, listen {seconds}s ...", flush=True)
    try:
        ser = serial.Serial(port, baudrate=baud, parity=parity, bytesize=8, stopbits=1, timeout=0.2)
    except Exception as exc:  # noqa: BLE001
        print(f"OPEN FAILED: {exc!r}")
        return 2

    end = time.monotonic() + seconds
    total = 0
    try:
        while time.monotonic() < end:
            data = ser.read(256)
            if data:
                total += len(data)
                hex_part = " ".join(f"{b:02X}" for b in data)
                ascii_part = "".join(chr(b) if 32 <= b < 127 else "." for b in data)
                print(f"[{time.monotonic():.3f}] {len(data)}B | {hex_part} | {ascii_part}", flush=True)
    finally:
        ser.close()
    print(f"done. total {total} bytes.", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
