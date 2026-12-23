#!/usr/bin/env python3
r"""pacer_monitor.py — PACER 串口调试帧 $PDBG 上位机监视器（issue #53）

解析固件 USART1（115200 8N1）上的统一调试帧：

    \r\n$PDBG,seq,t_ms,state,R,P,Y,out1..4,mix1..4,us1..4*CS\r\n

并兼容旧 `ATT R=.. P=.. Y=..`、`[STATUS] ...` 与 S0~S11 / BOOT FAIL 等
启动日志行。非 ASCII 噪声（如 MAVLink 二进制帧 0xFD 开头）和校验失败
的坏帧单独计数，不按文本输出乱码。

依赖：
    真实串口需要 pyserial（`pip install pyserial`）；
    --replay / --demo / 测试只用标准库，没装 pyserial 也能跑。

用法：
    python3 scripts/pacer_monitor.py --port COM3 --baud 115200
    python3 scripts/pacer_monitor.py --replay scripts/sample_pacer_serial.log --plain
    python3 scripts/pacer_monitor.py --demo
    python3 scripts/pacer_monitor.py --demo --csv out.csv
    python3 scripts/pacer_monitor.py --demo --plain

安全说明：本工具只读串口。构造未打开的 Serial 并在 open() 之前把
dtr/rts 属性设为 False（打开过程应用的就是已设低的状态），
避免某些 USB 转串口把 DTR/RTS 接到板子复位脚导致一打开就复位。
"""
from __future__ import annotations

import argparse
import math
import sys
import time
from dataclasses import dataclass, field
from typing import Iterable, Iterator, List, Optional, TextIO

# 飞行状态编号 → 名称（与 pacer-core FlightState 顺序一致）
STATE_NAMES = {
    0: "Disarmed",
    1: "Armed",
    2: "Flying",
    3: "LostLinkWait",
    4: "Rth",
    5: "Landing",
    6: "Emergency",
}

MOTOR_NAMES = ["M1 FL", "M2 FR", "M3 RL", "M4 RR"]

# 启动日志行前缀（原样显示，不做解析）
BOOT_LOG_PREFIXES = ("S0", "S1", "S2", "S3", "S4", "S5", "S6", "S7", "S8",
                     "S9", "S10", "S11", "S1a", "S1b", "S1c", "S1d", "S1e",
                     "BOOT FAIL", "PACER", "RST:", "#39", "#45", "BOOTLOG")


@dataclass
class PdbgFrame:
    """一帧解析成功的 $PDBG。"""
    seq: int
    t_ms: int
    state: int
    roll: float
    pitch: float
    yaw: float
    out: List[float]
    mix: List[float]
    us: List[int]

    @property
    def state_name(self) -> str:
        return STATE_NAMES.get(self.state, f"st{self.state}")


@dataclass
class LineStats:
    """帧/行统计。"""
    frames_ok: int = 0
    frames_bad_cs: int = 0
    noise_lines: int = 0
    boot_lines: int = 0
    att_lines: int = 0
    status_lines: int = 0
    drop_noise_bytes: int = 0
    last_frame: Optional[PdbgFrame] = None
    fps_hist: List[float] = field(default_factory=list)


def checksum(payload: str) -> str:
    """$PDBG 的 $ 起、* 前（含 $，不含 *）全字节异或，2 位大写 hex。"""
    cs = 0
    for b in payload.encode("ascii", "replace"):
        cs ^= b
    return f"{cs:02X}"


def make_frame(seq: int, t_ms: int, state: int, roll: float, pitch: float,
               yaw: float, out: List[float], mix: List[float]) -> str:
    """按固件格式组一帧完整 $PDBG 行（含 \r\n 前缀与 *CS\r\n 结尾）。

    --demo 用；与固件 pacer_core::dbg_frame::PdbgFrame::format_line 同格式。
    """
    us = [int(1000 + max(0.0, min(1.0, v)) * 1000) for v in out]
    body = (
        f"$PDBG,{seq},{t_ms},{state},{roll:.1f},{pitch:.1f},{yaw:.1f},"
        + ",".join(f"{v:.3f}" for v in out) + ","
        + ",".join(f"{v:.3f}" for v in mix) + ","
        + ",".join(str(v) for v in us)
    )
    return f"\r\n{body}*{checksum(body)}\r\n"


def parse_pdbg(line: str) -> Optional[PdbgFrame]:
    """从一行（可能带 `> ` 前缀或噪声尾巴）提取并校验 $PDBG 帧。

    返回 None = 这行不是调试帧；帧存在但校验失败时抛 ValueError。
    """
    start = line.find("$PDBG,")
    if start < 0:
        return None
    body = line[start:]
    star = body.rfind("*")
    if star < 0:
        raise ValueError("no checksum marker")
    payload = body[:star]
    tail = body[star + 1:]
    cs = "".join(c for c in tail if c in "0123456789ABCDEFabcdef")[:2]
    if len(cs) != 2:
        raise ValueError("bad checksum length")
    if checksum(payload) != cs.upper():
        raise ValueError("checksum mismatch")
    f = payload.split(",")
    # $PDBG,seq,t_ms,state,R,P,Y,out1..4,mix1..4,us1..4 = 19 段
    if len(f) != 19 or f[0] != "$PDBG":
        raise ValueError(f"bad field count {len(f)}")
    return PdbgFrame(
        seq=int(f[1]),
        t_ms=int(f[2]),
        state=int(f[3]),
        roll=float(f[4]),
        pitch=float(f[5]),
        yaw=float(f[6]),
        out=[float(x) for x in f[7:11]],
        mix=[float(x) for x in f[11:15]],
        us=[int(x) for x in f[15:19]],
    )


def classify_line(line: str, stats: LineStats) -> Optional[PdbgFrame]:
    """单行分类：调试帧 / ATT / STATUS / 启动日志 / 噪声。返回解析出的帧。"""
    stripped = line.strip()
    if not stripped:
        return None
    try:
        fr = parse_pdbg(stripped)
    except ValueError:
        stats.frames_bad_cs += 1
        return None
    if fr is not None:
        stats.frames_ok += 1
        stats.last_frame = fr
        return fr
    if stripped.startswith("$PDBG"):
        # 找到 $PDBG 但字段不完整 —— 按坏帧算（截断帧）
        stats.frames_bad_cs += 1
        return None
    if stripped.startswith("ATT R=") or stripped.startswith("ATT "):
        stats.att_lines += 1
        return None
    if stripped.startswith("[STATUS]") or stripped.startswith("[TELEM]") or stripped.startswith("[DBG]"):
        stats.status_lines += 1
        return None
    if any(stripped.startswith(p) for p in BOOT_LOG_PREFIXES):
        stats.boot_lines += 1
        # 启动日志原样显示到日志区（stderr，不干扰 --csv 重定向）
        print(f"[boot] {stripped}", file=sys.stderr)
        return None
    # 其余可打印 ASCII 文本（CLI 回显、提示符等）当噪声行
    if all(32 <= ord(c) < 127 for c in stripped):
        stats.noise_lines += 1
        return None
    stats.noise_lines += 1
    stats.drop_noise_bytes += len(stripped)
    return None


def iter_text_lines(stream: Iterable[bytes]) -> Iterator[str]:
    r"""按字节缓冲、遇 \n 切行。

    中途接入时第一段不完整数据（无 \n 结尾就遇到 $PDBG 之外的断点）
    会被自然丢弃：接入后的第一段没有 \n，直到第一个 \n 才成行——
    那一段是残行，classify 时因为找不到完整 *CS 而计入坏帧/噪声，
    最多等一帧就对齐。
    """
    buf = bytearray()
    for chunk in stream:
        if not chunk:
            continue
        buf.extend(chunk)
        while True:
            nl = buf.find(b"\n")
            if nl < 0:
                # 只保留最近 512 字节，防止无 \n 的二进制流撑爆内存
                if len(buf) > 512:
                    del buf[:-512]
                break
            raw = bytes(buf[: nl + 1])
            del buf[: nl + 1]
            # 非 ASCII 字节按替换字符显示（计数进噪声），绝不输出乱码原文
            yield raw.decode("ascii", errors="replace")


def human_bar(v: float, width: int = 20) -> str:
    """0~1 → 柱状条 [#####.....]"""
    v = max(0.0, min(1.0, v))
    n = int(round(v * width))
    return "[" + "#" * n + "." * (width - n) + "]"


def render_frame(fr: PdbgFrame, stats: LineStats, plain: bool) -> str:
    """把一帧渲染成显示块（--plain 单行 / 交互式多行）。"""
    if plain:
        mix_label = "preview" if fr.state in (0, 1) else "actual"
        return (f"seq={fr.seq} t={fr.t_ms}ms st={fr.state_name} "
                f"R={fr.roll:7.1f} P={fr.pitch:7.1f} Y={fr.yaw:7.1f} | "
                + " ".join(f"{MOTOR_NAMES[i].split()[0]}={fr.out[i]*100:5.1f}%/{fr.us[i]}us"
                           for i in range(4))
                + f" | mix[{mix_label}] " + " ".join(f"{fr.mix[i]:.3f}" for i in range(4)))
    lines = []
    lines.append(f"seq={fr.seq}  t={fr.t_ms}ms  state={fr.state_name}  "
                 f"frames_ok={stats.frames_ok} bad={stats.frames_bad_cs} "
                 f"noise={stats.noise_lines}")
    lines.append(f"姿态  R={fr.roll:7.1f}  P={fr.pitch:7.1f}  Y={fr.yaw:7.1f}  (deg)")
    lines.append("实际 PWM 输出（写 PWM 的值）:")
    for i in range(4):
        lines.append(f"  {MOTOR_NAMES[i]}  {fr.out[i]*100:5.1f}%  {fr.us[i]}us  "
                     + human_bar(fr.out[i]))
    if fr.state in (0, 1):  # Disarmed / Armed
        lines.append("未解锁混控预览（安全，电机停转）:")
    else:
        lines.append("实际混控结果:")
    for i in range(4):
        lines.append(f"  {MOTOR_NAMES[i]}  {fr.mix[i]*100:5.1f}%  "
                     + human_bar(fr.mix[i]))
    return "\n".join(lines)


def run_sink(lines: Iterable[str], csv_path: Optional[str], plain: bool,
             demo_like: bool = False) -> LineStats:
    """消费文本行流：解析、统计、显示、可选 CSV。"""
    stats = LineStats()
    csv_f: Optional[TextIO] = None
    if csv_path:
        csv_f = open(csv_path, "w", encoding="utf-8", newline="")
        csv_f.write("seq,t_ms,state,roll,pitch,yaw,"
                    "out1,out2,out3,out4,mix1,mix2,mix3,mix4,"
                    "us1,us2,us3,us4\n")
    last_render = 0.0
    try:
        for line in lines:
            for seg in line.split("\r"):
                if not seg:
                    continue
                fr = classify_line(seg, stats)
                if fr is not None:
                    if csv_f is not None:
                        csv_f.write(
                            f"{fr.seq},{fr.t_ms},{fr.state},{fr.roll},{fr.pitch},{fr.yaw},"
                            + ",".join(f"{v}" for v in fr.out) + ","
                            + ",".join(f"{v}" for v in fr.mix) + ","
                            + ",".join(f"{v}" for v in fr.us) + "\n")
                    now = time.monotonic()
                    if plain:
                        print(render_frame(fr, stats, plain=True), flush=True)
                    elif now - last_render >= 0.05:
                        last_render = now
                        # 交互式：光标回到显示块顶部重画（显示块 9 行）
                        if stats.frames_ok > 1:
                            sys.stdout.write("\x1b[9F\x1b[J")
                        sys.stdout.write(render_frame(fr, stats, plain=False) + "\n")
                        sys.stdout.flush()
    finally:
        if csv_f is not None:
            csv_f.close()
    return stats


def stream_serial(port: str, baud: int) -> Iterator[bytes]:
    """真实串口字节流。pyserial 缺失时给出明确报错。"""
    try:
        import serial  # type: ignore
    except ImportError:
        raise SystemExit("需要 pyserial：pip install pyserial（或改用 --replay/--demo）")
    # 关键：不要拉 DTR/RTS，避免某些 USB 转串口把这两个信号接到板子复位脚，
    # 一打开串口就把板子复位。pyserial 的 Serial() 构造器没有 dtr/rts 关键字
    # 参数（那是别的库的 API，传进去会 ValueError），而且 Serial(port=...) 会
    # 立即打开端口——打开过程中 dtr/rts 按默认值拉高，之后再设低就来不及了。
    # 所以必须：先构造一个未打开的 Serial()，配好端口参数，在 open() 之前把
    # dtr/rts 设为 False，再真正打开，让打开过程应用的就是已设低的状态。
    # 部分平台/驱动不支持这两个属性，失败时忽略即可（只读前提下宁可保留
    # 驱动默认，也不要因此开不了串口）。
    ser = serial.Serial()  # 不传 port，保持关闭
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
    try:
        while True:
            data = ser.read(256)
            if data:
                yield data
    finally:
        ser.close()


def stream_replay(path: str) -> Iterator[bytes]:
    with open(path, "rb") as f:
        while True:
            chunk = f.read(4096)
            if not chunk:
                break
            yield chunk


def stream_demo() -> Iterator[bytes]:
    """内置模拟流：姿态正弦变化 + 未解锁预览混控随之变化。"""
    t0 = time.monotonic()
    seq = 0
    while True:
        t = time.monotonic() - t0
        roll = 15.0 * math.sin(t * 0.9)
        pitch = 12.0 * math.sin(t * 0.7 + 1.0)
        yaw = (t * 20.0) % 360.0
        state = 0  # Disarmed：演示预览混控
        mix = preview_mix_from_angles(roll, pitch)
        line = make_frame(seq, int(t * 1000), state, roll, pitch, yaw,
                          [0.0] * 4, mix)
        yield line.encode("ascii")
        seq += 1
        time.sleep(0.05)  # ~20Hz


def preview_mix_from_angles(roll_deg: float, pitch_deg: float) -> List[float]:
    """与 pacer_core::dbg_frame::preview_mix 同口径的 X 型预览（demo 用）。

    FL = h - sin(p) + sin(r) - 0
    FR = h - sin(p) - sin(r) + 0
    RL = h + sin(p) + sin(r) + 0
    RR = h + sin(p) - sin(r) - 0
    """
    h = 0.5
    r = max(-1.0, min(1.0, math.sin(math.radians(roll_deg))))
    p = max(-1.0, min(1.0, math.sin(math.radians(pitch_deg))))
    cl = lambda v: max(0.0, min(1.0, v))
    return [cl(h - p + r), cl(h - p - r), cl(h + p + r), cl(h + p - r)]


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="PACER $PDBG 串口调试帧监视器（只读串口，不会写板子）")
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--port", help="真实串口（如 COM3 / /dev/ttyUSB0）")
    src.add_argument("--replay", help="回放串口日志文件")
    src.add_argument("--demo", action="store_true", help="内置模拟 $PDBG 流")
    ap.add_argument("--baud", type=int, default=115200, help="波特率（默认 115200）")
    ap.add_argument("--csv", help="把解析出的 $PDBG 帧存成 CSV")
    ap.add_argument("--plain", action="store_true", help="逐行打印（便于重定向/存日志）")
    args = ap.parse_args(argv)

    if args.port:
        byte_stream: Iterator[bytes] = stream_serial(args.port, args.baud)
    elif args.replay:
        byte_stream = stream_replay(args.replay)
    else:
        byte_stream = stream_demo()

    lines = iter_text_lines(byte_stream)
    if args.plain or args.csv or args.replay:
        stats = run_sink(lines, args.csv, plain=True)
    else:
        # 交互式全屏：先打印表头
        print("\n" * 9)
        stats = run_sink(lines, args.csv, plain=False)
    print(
        f"\n--- 统计: $PDBG ok={stats.frames_ok}  坏校验/截断={stats.frames_bad_cs}  "
        f"噪声行={stats.noise_lines}  启动日志={stats.boot_lines}  "
        f"ATT={stats.att_lines}  STATUS={stats.status_lines} ---",
        file=sys.stderr,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
