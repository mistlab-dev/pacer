"""ROM Bootloader 握手探针（只读，不控制 DTR/RTS/NRST/BOOT0）。

STM32 USART ROM bootloader: 主机发 0x7F 同步字节, 应答 0x79=ACK, 0x1F=NACK。
用法: py scripts\boot_probe.py COM3 [baud]
"""
import sys
import time

import serial


def probe(port: str, baud: int) -> int:
    print(f"== {port} @ {baud} 8E1 handshake ==", flush=True)
    try:
        ser = serial.Serial(port, baudrate=baud, parity=serial.PARITY_EVEN,
                            bytesize=8, stopbits=1, timeout=0.5)
    except Exception as exc:  # noqa: BLE001
        print(f"  OPEN FAILED: {exc!r}")
        return 2
    try:
        ser.reset_input_buffer()
        ser.write(b"\x7F")
        ser.flush()
        time.sleep(0.3)
        data = ser.read(64)
        if not data:
            print("  no reply (timeout): 未进入 Bootloader, 或接线/通道不对")
            return 1
        hex_part = " ".join(f"{b:02X}" for b in data)
        ack = "ACK 0x79" if data[0] == 0x79 else ("NACK 0x1F" if data[0] == 0x1F else "未知应答")
        print(f"  reply {len(data)}B: {hex_part} -> {ack}")
        return 0 if data[0] == 0x79 else 3
    finally:
        ser.close()


def main() -> int:
    port = sys.argv[1]
    baud = int(sys.argv[2]) if len(sys.argv) > 2 else 115200
    return probe(port, baud)


if __name__ == "__main__":
    raise SystemExit(main())
