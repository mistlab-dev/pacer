#!/usr/bin/env python3
r"""pacer_imu_export.py — PACER #80 飞行记录/原始 IMU 采集导出转换工具

两个功能：

1. `--imu`：把固件 `imulog` 命令导出的原始 IMU 采集行转换成
   `pacer-replay --input pacer` 可读的合并 CSV（13 列：
   t_us,ax,ay,az,gx,gy,gz,mx,my,mz,roll,pitch,yaw）。

   固件导出行格式（pacer-core::flight_log::RawImuCapture 分批导出）：

       imulog,<t_rel_us>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>,<mx>,<my>,<mz>,<flags>

   单位换算（与固件定点化互逆）：
   - t_rel_us：相对采集开始的微秒数 → 直接作 t_us（pacer-replay 相对
     首帧计算分段，无需绝对时间）；
   - ax/ay/az：0.001 m/s² 定点 → ×0.001（pacer 约定：重力指示向量
     m/s²，静止 az≈+9.81）；
   - gx/gy/gz：0.01 °/s 定点 → ×0.01（pacer 约定 deg/s）；
   - mx/my/mz：原始 LSB → 不换算（pacer-replay --input pacer 磁 LSB 直送）；
   - flags bit0=磁有效：无效拍磁三轴置 NaN（pacer-replay 对齐层按
     "≤当前时刻最新一条"取用，NaN 行被 parse_merged_line 拒绝——
     磁缺失语义与 PX4 日志一致）。

   真值列（roll/pitch/yaw）：本机采集没有外部真值，输出 NaN 占位
   （pacer-replay 无真值时只跑滤波器、不做误差统计）。

2. `--log`：显示固件 `log` 命令导出的飞行记录（#40 格式），
   `--log-csv` 可同时转成 CSV。

   固件 log 行格式（pacer-core::flight_log::LogEntry 导出）：

       <S>.<T>,st<state>,r<roll>,<pitch>,m<thr>,<m2>,<m3>,<m4>,alt<alt_cm>,tick<tick_us>us,rc<fresh>

损坏/缺失行处理：无法解析的行计入 bad_lines 并在 stderr 报告数量
（不静默忽略）；`--strict` 时损坏行导致退出码 1。

输入源：
- `--file <path>`：串口捕获文本文件（如 `send_cli.py COM3 imulog > cap.txt`
  或终端复制粘贴保存的文本）；
- `--stdin`：从标准输入读（管道）。

用法示例：
    python3 scripts/pacer_imu_export.py --file capture.txt --imu out_imu.csv
    python3 scripts/pacer_imu_export.py --file capture.txt --log
    python3 scripts/pacer_imu_export.py --file capture.txt --log --log-csv out_log.csv
    cat capture.txt | python3 scripts/pacer_imu_export.py --stdin --imu out_imu.csv

回放（CI 与本机自测同款）：
    cargo run -p pacer-replay -- out_imu.csv --input pacer

只依赖标准库；不连接真实串口（串口捕获由 send_cli.py 等既有工具完成）。
"""
from __future__ import annotations

import argparse
import math
import sys
from dataclasses import dataclass, field
from typing import List, Optional, TextIO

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

REPLAY_HEADER = "t_us,ax,ay,az,gx,gy,gz,mx,my,mz,roll,pitch,yaw"
LOG_HEADER = "t_s,state,roll,pitch,thr,m2,m3,m4,alt_cm,tick_us,fresh"


@dataclass
class ImuRow:
    """一行 imulog 原始 IMU 采集（定点值已换算为物理单位）。"""
    t_us: int
    ax: float
    ay: float
    az: float
    gx: float
    gy: float
    gz: float
    mx: float  # NaN = 该拍磁无效
    my: float
    mz: float
    mag_valid: bool


@dataclass
class LogRow:
    """一行 log 飞行记录。"""
    t_s: int
    state: int
    roll: int
    pitch: int
    thr: int
    m2: int
    m3: int
    m4: int
    alt_cm: int
    tick_us: int
    fresh: int

    @property
    def state_name(self) -> str:
        return STATE_NAMES.get(self.state, f"st{self.state}")


@dataclass
class ParseStats:
    """行级统计（缺失/损坏行必须报告，不静默忽略）。"""
    total_lines: int = 0
    imulog_ok: int = 0
    log_ok: int = 0
    bad_lines: int = 0
    skipped_lines: int = 0  # 空行/提示符/其他固件输出（非数据行）
    bad_examples: List[str] = field(default_factory=list)

    def note_bad(self, raw: str) -> None:
        self.bad_lines += 1
        if len(self.bad_examples) < 5:
            self.bad_examples.append(raw[:120])


def parse_imulog_line(line: str) -> Optional[ImuRow]:
    """解析一行 imulog 导出。行内字段缺失/损坏返回 None（计入 bad）。"""
    s = line.strip()
    if not s.startswith("imulog,"):
        return None
    body = s[len("imulog,"):]
    f = body.split(",")
    if len(f) != 11:
        return None
    try:
        t = int(f[0], 10)
        flags = int(f[10], 10)
        if t < 0 or flags < 0:
            return None
        ax = int(f[1], 10) * 0.001
        ay = int(f[2], 10) * 0.001
        az = int(f[3], 10) * 0.001
        gx = int(f[4], 10) * 0.01
        gy = int(f[5], 10) * 0.01
        gz = int(f[6], 10) * 0.01
        mag_valid = (flags & 0x01) != 0
        if mag_valid:
            mx = float(int(f[7], 10))
            my = float(int(f[8], 10))
            mz = float(int(f[9], 10))
        else:
            mx = my = mz = math.nan
    except ValueError:
        return None
    return ImuRow(t, ax, ay, az, gx, gy, gz, mx, my, mz, mag_valid)


def parse_log_line(line: str) -> Optional[LogRow]:
    """解析一行 log 飞行记录（固件 #40 格式，字段前缀混排）。

    格式：`<S>.<T>,st<state>,r<roll>,<pitch>,m<thr>,<m2>,<m3>,<m4>,
    alt<alt_cm>,tick<tick_us>us,rc<fresh>`
    """
    s = line.strip()
    if not s or "," not in s:
        return None
    f = s.split(",")
    if len(f) != 11:
        return None
    try:
        # t_s: "<S>.<T>"
        t_part = f[0]
        if "." not in t_part:
            return None
        sec, tenth = t_part.split(".", 1)
        t_s = int(sec, 10) * 10 + int(tenth, 10)
        # st<state>
        if not f[1].startswith("st"):
            return None
        state = int(f[1][2:], 10)
        # r<roll>,<pitch>
        if not f[2].startswith("r"):
            return None
        roll = int(f[2][1:], 10)
        pitch = int(f[3], 10)
        # m<thr>,<m2>,<m3>,<m4>
        if not f[4].startswith("m"):
            return None
        thr = int(f[4][1:], 10)
        m2 = int(f[5], 10)
        m3 = int(f[6], 10)
        m4 = int(f[7], 10)
        # alt<alt_cm>
        if not f[8].startswith("alt"):
            return None
        alt_cm = int(f[8][3:], 10)
        # tick<tick_us>us
        if not f[9].startswith("tick") or not f[9].endswith("us"):
            return None
        tick_us = int(f[9][4:-2], 10)
        # rc<fresh>
        if not f[10].startswith("rc"):
            return None
        fresh = int(f[10][2:], 10)
    except ValueError:
        return None
    return LogRow(t_s, state, roll, pitch, thr, m2, m3, m4, alt_cm, tick_us, fresh)


def iter_lines(fh):
    """逐行迭代（兼容文本行迭代器）。"""
    return iter(fh)


def convert_imu(rows: List[ImuRow], out: TextIO) -> None:
    """写 pacer-replay --input pacer 合并 CSV（13 列）。"""
    out.write(REPLAY_HEADER + "\n")
    for r in rows:
        out.write(
            f"{r.t_us},{r.ax:.3f},{r.ay:.3f},{r.az:.3f},"
            f"{r.gx:.2f},{r.gy:.2f},{r.gz:.2f},"
            f"{fmt_nan(r.mx)},{fmt_nan(r.my)},{fmt_nan(r.mz)},"
            f"nan,nan,nan\n"
        )


def fmt_nan(v: float) -> str:
    if math.isnan(v):
        return "nan"
    return f"{v:.1f}"


def show_log(rows: List[LogRow], out: TextIO) -> None:
    """人读格式显示飞行记录。"""
    out.write(f"flight log: {len(rows)} entries (oldest first)\n")
    out.write(f"{'t(s)':>10}  {'state':<12} {'roll':>6} {'pitch':>6} {'thr':>5} "
              f"{'m2':>5} {'m3':>5} {'m4':>5} {'alt(cm)':>8} {'tick(us)':>8} rc\n")
    for r in rows:
        out.write(
            f"{r.t_s / 10:>10.1f}  {r.state_name:<12} {r.roll:>6} {r.pitch:>6} "
            f"{r.thr:>5} {r.m2:>5} {r.m3:>5} {r.m4:>5} {r.alt_cm:>8} "
            f"{r.tick_us:>8} {r.fresh}\n"
        )


def write_log_csv(rows: List[LogRow], out: TextIO) -> None:
    out.write(LOG_HEADER + "\n")
    for r in rows:
        out.write(
            f"{r.t_s},{r.state},{r.roll},{r.pitch},{r.thr},{r.m2},{r.m3},"
            f"{r.m4},{r.alt_cm},{r.tick_us},{r.fresh}\n"
        )


def report_stats(stats: ParseStats, strict: bool) -> int:
    print(
        f"lines={stats.total_lines} imulog={stats.imulog_ok} log={stats.log_ok} "
        f"skipped={stats.skipped_lines} bad={stats.bad_lines}",
        file=sys.stderr,
    )
    for ex in stats.bad_examples:
        print(f"  bad line example: {ex!r}", file=sys.stderr)
    if stats.bad_lines > 0:
        print(
            f"WARNING: {stats.bad_lines} damaged/unparseable data line(s) "
            f"(not silently ignored)",
            file=sys.stderr,
        )
        if strict:
            print("strict mode: exiting 1", file=sys.stderr)
            return 1
    if stats.imulog_ok == 0 and stats.log_ok == 0:
        print("no data lines found (neither imulog nor log)", file=sys.stderr)
        return 1
    return 0


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="Convert PACER #80 imulog/log serial export to replay CSV / display"
    )
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--file", help="serial capture text file")
    src.add_argument("--stdin", action="store_true", help="read from stdin")
    ap.add_argument("--imu", metavar="OUT.csv",
                    help="write pacer-replay --input pacer merged CSV (13 cols)")
    ap.add_argument("--log", action="store_true", help="display flight log entries")
    ap.add_argument("--log-csv", metavar="OUT.csv", help="write flight log CSV")
    ap.add_argument("--strict", action="store_true",
                    help="exit 1 if any damaged line found")
    a = ap.parse_args(argv)

    if not (a.imu or a.log or a.log_csv):
        ap.error("nothing to do: pass --imu and/or --log and/or --log-csv")

    if a.stdin:
        text = sys.stdin.read()
    else:
        with open(a.file, "r", encoding="utf-8", errors="replace") as fh:
            text = fh.read()

    stats = ParseStats()
    imu_rows: List[ImuRow] = []
    log_rows: List[LogRow] = []
    for raw in text.splitlines():
        stats.total_lines += 1
        line = raw.strip()
        if not line:
            stats.skipped_lines += 1
            continue
        row = parse_imulog_line(line)
        if row is not None:
            imu_rows.append(row)
            stats.imulog_ok += 1
            continue
        lrow = parse_log_line(line)
        if lrow is not None:
            log_rows.append(lrow)
            stats.log_ok += 1
            continue
        # 非数据行：固件提示/表头/提示符等——跳过但不计损坏
        if line.startswith("---") or line.startswith(">") or line.startswith("[") \
                or _looks_like_noise(line):
            stats.skipped_lines += 1
            continue
        # 以 imulog 开头但解析失败 = 损坏数据行
        if line.startswith("imulog,"):
            stats.note_bad(raw)
            continue
        # 看起来像 log 数据但解析失败（11 段且首段含 '.'）也计损坏
        parts = line.split(",")
        if len(parts) == 11 and "." in parts[0]:
            stats.note_bad(raw)
            continue
        stats.skipped_lines += 1

    if a.imu:
        with open(a.imu, "w", encoding="utf-8") as fh:
            convert_imu(imu_rows, fh)
        print(f"imu CSV written: {a.imu} ({len(imu_rows)} rows)", file=sys.stderr)
    if a.log:
        show_log(log_rows, sys.stdout)
    if a.log_csv:
        with open(a.log_csv, "w", encoding="utf-8") as fh:
            write_log_csv(log_rows, fh)
        print(f"log CSV written: {a.log_csv} ({len(log_rows)} rows)", file=sys.stderr)

    return report_stats(stats, a.strict)


def _looks_like_noise(line: str) -> bool:
    """固件启动日志/状态行等非数据输出（跳过不计损坏）。"""
    prefixes = ("S0", "S1", "S2", "S3", "S4", "S5", "S6", "S7", "S8", "S9",
                "S10", "S11", "BOOT", "PACER", "RST:", "#39", "#45", "$PDBG",
                "ATT ", "MCU=", "tick_us", "I2C", "Commands:", "calib", "bias")
    return line.startswith(prefixes)


if __name__ == "__main__":
    raise SystemExit(main())
