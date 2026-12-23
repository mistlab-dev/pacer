r"""监听 + 发命令的最小串口脚本：先收 sec 秒，再发 cmd，再收 sec 秒，全部原样存文件。"""
import sys
import time

import serial

port, cmd, secs, out = sys.argv[1], sys.argv[2], float(sys.argv[3]), sys.argv[4]
s = serial.Serial(port, 115200, parity=serial.PARITY_NONE, timeout=0.2)
buf = bytearray()
try:
    end = time.monotonic() + secs
    while time.monotonic() < end:
        d = s.read(4096)
        if d:
            buf += d
    s.reset_input_buffer()
    s.write((cmd + "\r\n").encode())
    end = time.monotonic() + secs
    while time.monotonic() < end:
        d = s.read(4096)
        if d:
            buf += d
finally:
    s.close()
open(out, "wb").write(bytes(buf))
print(f"saved {len(buf)} bytes to {out}")
