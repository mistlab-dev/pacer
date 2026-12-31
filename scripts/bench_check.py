#!/usr/bin/env python3
r"""bench_check.py — PACER 无桨台架只读检查脚本（issue #81 A 部分）。

复用 scripts/send_cli.py 的串口打开方式（DTR/RTS 先拉低再 open，避免
USB 转串口误复位板子）与 scripts/pacer_monitor.py 的 $PDBG 帧解析/
启动日志分类，收集：

  - 启动阶段日志（S0~S11 / S1a~S1e 细阶段）与 BOOT FAIL
  - 复位原因（RST: now= / RST: prev_record= / RST: ABNORMAL）
  - status / dump / sysinfo 快照（单拍耗时 tick last/max/over）
  - IMU（imu 命令）、磁力计（mag / bias mag）、GPS / 位置 / 定高边界
  - 遥控帧统计（dump 的 rc frames/drops/fresh）
  - $PDBG 调试帧流（20Hz，含姿态与未解锁预览混控）

只发送固定白名单内的只读查询命令。白名单逐条对照固件 CLI 分发
（crates/pacer-core/src/cli.rs + firmware/src/main.rs）确认无副作用：
不解锁、不驱动电机、不写 Flash、不修改参数、不重启、不校准。
`log`（导出完成会清空缓冲区）、`imulog`（改变采集状态）等有副作用的
命令一律不发送；不提供发送任意命令的入口。

用法（真实串口）:
    python3 scripts/bench_check.py --port COM3 [--baud 115200]
    python3 scripts/bench_check.py --port /dev/ttyUSB0 --out-dir bench_logs

用法（模拟串口，自测/CI）:
    python3 scripts/bench_check.py --replay scripts/sample_bench_serial.log

输出:
    --out-dir 目录下保存原始串口日志（bench_raw.log）与检查结果
    （bench_report.json / bench_report.txt）。串口超时/断开时在有限
    时间内结束并报告错误；已收集的原始日志仍会写出。

依赖：真实串口需要 pyserial；--replay / 测试只用标准库。
"""
from __future__ import annotations

import argparse
import json
import os
import re
import sys
import time
from typing import Callable, Dict, List, Optional, Tuple

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import pacer_monitor as pm  # noqa: E402  (复用 $PDBG 解析/启动日志分类)

# ---------------------------------------------------------------------------
# 只读白名单（逐条对照固件 CLI 分发确认，见模块 docstring）
# ---------------------------------------------------------------------------

# (命令, 等待回复秒数, 用途说明)
READONLY_COMMANDS: List[Tuple[str, float, str]] = [
    ("help", 1.0, "CLI 命令列表"),
    ("status", 1.0, "姿态/电池/状态快照"),
    ("sysinfo", 1.0, "MCU 频率与单拍耗时 tick_us last/max/over"),
    ("dump", 1.0, "统计快照（遥控帧数/丢帧/新鲜度、tick 耗时、解锁锁）"),
    ("imu", 1.0, "一拍原始 IMU 读数"),
    ("mag", 1.0, "磁力计质量状态 + 一拍原始磁读数"),
    ("bias", 1.0, "陀螺/加速度零偏查询"),
    ("bias mag", 1.0, "磁偏置查询"),
    ("config", 1.0, "运行参数查询"),
    ("mode", 1.0, "姿态控制模式查询"),
    ("dbg", 1.0, "$PDBG 调试帧开关状态查询"),
    ("gps", 1.0, "GPS 边界状态查询"),
    ("pos", 1.0, "位置边界状态查询"),
    ("alt", 1.0, "定高状态查询"),
    ("scan", 3.0, "I2C 总线扫描（只读探测，仅 Disarmed）"),
    ("mem", 1.0, "内存信息（no-malloc 固定回复）"),
]

# 明确禁止的命令（测试用：断言白名单不含这些；脚本自身也无任意命令入口）
FORBIDDEN_PATTERNS = (
    "arm", "disarm", "motor", "telem on", "telem off", "telem hz",
    "mode rate", "mode angle", "set", "reset", "confirm", "reboot",
    "calib", "log", "imulog", "alt on", "alt off", "alt +", "alt -",
    "pos on", "pos off", "dbg on", "dbg off", "dbg hz", "bias gyro x",
    "bias gyro y", "bias gyro z", "bias accel x", "bias accel y",
    "bias accel z", "bias mag x", "bias mag y", "bias mag z",
    "bias mag reset", "config set", "config list",
    # magtest 会改写 I2C_MST_CTRL/INT_PIN_CFG（关 SLV0/BYPASS_EN、复位
    # I2C master）且结束后不恢复常规磁力计配置，不是只读查询，
    # 自动流程一律不发（人工诊断步骤见 docs/bench-checklist.md）。
    "magtest",
)

# ---------------------------------------------------------------------------
# 启动日志 / 复位原因解析（对照 firmware/src/main.rs 输出）
# ---------------------------------------------------------------------------

# 启动阶段完成行（正常启动应全部出现；S1a~S1e/S2/S3 细阶段可选）
BOOT_STAGE_PATTERNS: List[Tuple[str, str]] = [
    (r"^S0 done: early uart\+led", "S0 早期串口+LED"),
    (r"^S1 done: clock PLL 256M", "S1 时钟 PLL 256M"),
    (r"^S2 done: DWT", "S2 DWT"),
    (r"^S3 done: GPIO", "S3 GPIO"),
    (r"^S4 done: USART1 CLI", "S4 USART1 CLI"),
    (r"^S5 done: USART3 remote", "S5 USART3 遥控串口"),
    (r"^S6 done: I2C1\+IMU OK", "S6 I2C1+IMU"),
    (r"^S7 done: FLASH split", "S7 FLASH 分区"),
    (r"^S8 done: IMU bias/params", "S8 IMU 零偏/参数"),
    (r"^S9 done: TIM1 PWM", "S9 TIM1 PWM"),
    (r"^S10 done: ADC1 OK", "S10 ADC1 电池"),
    (r"^S11 done: TIM2/RTIC READY", "S11 TIM2/RTIC 就绪"),
]

# 启动失败行（出现即判启动失败）
BOOT_FAIL_RE = re.compile(r"^BOOT FAIL: (.+)$")

# 复位原因行
RST_NOW_RE = re.compile(r"^RST: now=(.+)$")
RST_PREV_RE = re.compile(r"^RST: prev_record=(\S+) abnormal=(\d)$")
RST_ABNORMAL_RE = re.compile(r"^RST: ABNORMAL \(watchdog\)")

# 正常复位原因（POR/PIN/SW 属正常；WWDG/IWDG/unknown 需人工判断）
NORMAL_RST = {"power-on", "pin (nrst)", "software"}
ABNORMAL_RST = {"watchdog (wwdg)", "watchdog (iwdg)"}

# IMU 校准结果行
IMU_CAL_RE = re.compile(r"^PACER IMU CAL (LOADED|DONE|PARTIAL|FAIL|SKIP.*)$")

# 可选传感器未安装行
OPT_NOT_INSTALLED_RE = re.compile(r"^PACER (GPS|TOF): NOT INSTALLED")

# $PDBG 帧率统计窗口（秒）
PDBG_WINDOW_S = 3.0


def classify_reset(reason: str) -> str:
    """复位原因分类：normal / abnormal / unknown。"""
    low = reason.strip().lower()
    if low in NORMAL_RST:
        return "normal"
    if low in ABNORMAL_RST:
        return "abnormal"
    return "unknown"


def items_by_name_local(items) -> Dict[str, dict]:
    """把检查项列表转成 {item: 判定}（run_check 内部用）。"""
    return {it["item"]: it for it in items}


def parse_tick_us(text: str) -> Tuple[Optional[int], Optional[int], Optional[int]]:
    """从 sysinfo/dump 文本提取单拍耗时 (last_us, max_us, over)。

    sysinfo:  tick_us last={} max={} over={}
    dump:     tick last={}us max={}us over={}
    """
    last = max_us = over = None
    m = re.search(r"tick_us last=(\d+) max=(\d+) over=(\d+)", text)
    if m:
        last, max_us, over = int(m.group(1)), int(m.group(2)), int(m.group(3))
        return last, max_us, over
    m = re.search(r"tick last=(\d+)us max=(\d+)us over=(\d+)", text)
    if m:
        last, max_us, over = int(m.group(1)), int(m.group(2)), int(m.group(3))
    return last, max_us, over


def parse_rc_stats(text: str) -> Tuple[Optional[int], Optional[int], Optional[bool]]:
    """从 dump 文本提取遥控帧统计 (frames, drops, fresh)。"""
    m = re.search(r"rc frames=(\d+) drops=(\d+) fresh=(\d)", text)
    if not m:
        return None, None, None
    return int(m.group(1)), int(m.group(2)), m.group(3) == "1"


def parse_imu_line(text: str) -> Optional[Dict[str, float]]:
    """解析 `imu` 命令回复：ax=.. ay=.. az=.. gx=.. gy=.. gz=.."""
    m = re.search(
        r"ax=(-?\d+) ay=(-?\d+) az=(-?\d+) gx=(-?\d+) gy=(-?\d+) gz=(-?\d+)", text)
    if not m:
        return None
    keys = ["ax", "ay", "az", "gx", "gy", "gz"]
    return {k: int(v) for k, v in zip(keys, m.groups())}


def parse_mag_line(text: str) -> Optional[Dict[str, object]]:
    """解析 `mag` 命令回复（固件 #33 格式）。

    正常: mag=<mx> <my> <mz> st1=0x.. st2=0x.. status=<st> fused=<0/1> rejects=<n> Y=<f>
    读失败: mag ERR=0 0 0 st1=... （前缀 mag ERR，固件 "{}={}" 格式）
    """
    m = re.search(
        r"mag(?: ERR)?=(-?\d+) (-?\d+) (-?\d+) st1=0x([0-9A-Fa-f]+) "
        r"st2=0x([0-9A-Fa-f]+) status=(\w+) fused=(\d) rejects=(\d+) Y=(-?[\d.]+)",
        text)
    if not m:
        return None
    err = "mag ERR" in text
    return {
        "mx": int(m.group(1)), "my": int(m.group(2)), "mz": int(m.group(3)),
        "st1": int(m.group(4), 16), "st2": int(m.group(5), 16),
        "status": m.group(6), "fused": m.group(7) == "1",
        "rejects": int(m.group(8)), "yaw": float(m.group(9)),
        "read_err": err,
    }


def parse_gps_line(text: str) -> Optional[Dict[str, object]]:
    """解析 `gps` 命令回复（#22/#79 格式）。"""
    m = re.search(
        r"gps status=(\w+) valid=(\d) home=([^ ]+(?: \([^)]*\))?) sats=(\d+) "
        r"hdop=(\S+) spd=(-?[\d.]+) crs=(-?[\d.]+) sent=(\d+) cserr=(\d+) noise=(\d+) rej=(\d+)",
        text)
    if not m:
        return None
    return {
        "status": m.group(1), "valid": m.group(2) == "1",
        "home": m.group(3), "sats": int(m.group(4)), "hdop": m.group(5),
        "spd": float(m.group(6)), "crs": float(m.group(7)),
        "sent": int(m.group(8)), "cserr": int(m.group(9)),
        "noise": int(m.group(10)), "rej": int(m.group(11)),
    }


def parse_pos_line(text: str) -> Optional[Dict[str, object]]:
    """解析 `pos` 命令回复：pos on={} poshold={} src={} rej={}（src 为状态编号）。"""
    m = re.search(r"pos on=(\d) poshold=(\d) src=(\d) rej=(\d+)", text)
    if not m:
        return None
    src_names = {0: "NotInstalled", 1: "NoNewData", 2: "Unhealthy", 3: "Fresh"}
    return {
        "hold_on": m.group(1) == "1", "locked": m.group(2) == "1",
        "src": src_names.get(int(m.group(3)), f"st{m.group(3)}"),
        "rej": int(m.group(4)),
    }


def parse_alt_line(text: str) -> Optional[Dict[str, object]]:
    """解析 `alt` 命令回复：alt: {} target=.. z=.. vz=.. tof={} out=.."""
    m = re.search(
        r"alt: (\w+) target=(-?[\d.]+) z=(-?[\d.]+) vz=(-?[\d.]+) tof=(\d) out=(-?[\d.]+)",
        text)
    if not m:
        return None
    return {
        "engaged": m.group(1) == "ENGAGED", "target": float(m.group(2)),
        "z": float(m.group(3)), "vz": float(m.group(4)),
        "tof_valid": m.group(5) == "1", "output": float(m.group(6)),
    }


def parse_bias_mag_line(text: str) -> Optional[Dict[str, object]]:
    """解析 `bias mag` 回复：IMU bias mag: x=.. y=.. z=.. (LSB) valid=yes|no"""
    m = re.search(
        r"IMU bias mag: x=(-?[\d.]+) y=(-?[\d.]+) z=(-?[\d.]+) \(LSB\) valid=(yes|no)",
        text)
    if not m:
        return None
    return {"x": float(m.group(1)), "y": float(m.group(2)),
            "z": float(m.group(3)), "valid": m.group(4) == "yes"}


def parse_config_line(text: str) -> Optional[Dict[str, object]]:
    """解析 `config` 回复（hover_thr/max_tilt/takeoff_thr/land_rate/mode/imu/bat）。"""
    m = re.search(
        r"hover_thr=([\d.]+)\s+max_tilt=([\d.]+)\s+takeoff_thr=([\d.]+)\s+"
        r"land_rate=([\d.]+)\s+mode=(\w+)\s+imu=(\d)\s+bat=([\d.]+)V", text)
    if not m:
        return None
    return {"hover_thr": float(m.group(1)), "max_tilt": float(m.group(2)),
            "takeoff_thr": float(m.group(3)), "land_rate": float(m.group(4)),
            "mode": m.group(5), "imu_ok": m.group(6) == "1",
            "bat": float(m.group(7))}


def parse_status_line(text: str) -> Optional[Dict[str, object]]:
    """解析 `status` 回复：R=.. P=.. Y=.. imu=.. bat=..V st=.. t=..ms"""
    m = re.search(
        r"R=(-?\d+) P=(-?\d+) Y=(-?\d+) imu=(\d) bat=([\d.]+)V st=(\d) t=(\d+)ms",
        text)
    if not m:
        return None
    return {"roll": int(m.group(1)), "pitch": int(m.group(2)),
            "yaw": int(m.group(3)), "imu_ok": m.group(4) == "1",
            "bat": float(m.group(5)), "bat_status": int(m.group(6)),
            "uptime_ms": int(m.group(7))}


# ---------------------------------------------------------------------------
# 检查项判定
# ---------------------------------------------------------------------------

TICK_BUDGET_US = 2500  # 议题 B.2：单拍耗时 < 2.5ms


def judge_boot(text: str) -> Dict[str, object]:
    """启动阶段判定：正常 / 失败 / 阶段缺失。"""
    lines = text.splitlines()
    found: Dict[str, bool] = {}
    fail_line: Optional[str] = None
    for line in lines:
        line = line.strip()
        for pat, name in BOOT_STAGE_PATTERNS:
            if re.match(pat, line):
                found[name] = True
        m = BOOT_FAIL_RE.match(line)
        if m:
            fail_line = m.group(1)
    missing = [name for _, name in BOOT_STAGE_PATTERNS if not found.get(name)]
    if fail_line:
        verdict = "FAIL"
        detail = f"BOOT FAIL: {fail_line}"
    elif missing:
        verdict = "INCOMPLETE"
        detail = "缺失阶段: " + ", ".join(missing)
    else:
        verdict = "PASS"
        detail = "S0~S11 全部出现"
    return {"item": "boot_stages", "verdict": verdict, "detail": detail,
            "missing": missing, "boot_fail": fail_line}


def judge_reset(text: str) -> Dict[str, object]:
    """复位原因判定：normal / abnormal / unknown / missing。"""
    now: Optional[str] = None
    prev: Optional[str] = None
    prev_abnormal: Optional[bool] = None
    abnormal_banner = False
    for line in text.splitlines():
        line = line.strip()
        m = RST_NOW_RE.match(line)
        if m:
            now = m.group(1)
        m = RST_PREV_RE.match(line)
        if m:
            prev, prev_abnormal = m.group(1), m.group(2) == "1"
        if RST_ABNORMAL_RE.match(line):
            abnormal_banner = True
    if now is None:
        return {"item": "reset_reason", "verdict": "MISSING",
                "detail": "未收到 RST: now= 行（可能未从头接入启动日志）"}
    cls = classify_reset(now)
    detail = f"now={now}"
    if prev is not None:
        detail += f"; prev_record={prev} abnormal={1 if prev_abnormal else 0}"
    if abnormal_banner:
        detail += "; arm locked (send 'confirm' 由人工处理)"
    # 本次复位异常 → FAIL；unknown → WARN（人工判断）；normal → PASS
    if cls == "abnormal":
        verdict = "FAIL"
    elif cls == "unknown":
        verdict = "WARN"
    else:
        verdict = "PASS"
    return {"item": "reset_reason", "verdict": verdict, "detail": detail,
            "now": now, "prev": prev, "prev_abnormal": prev_abnormal}


def judge_tick(text: str) -> Dict[str, object]:
    """单拍耗时判定：< 2.5ms 且 over=0。"""
    last, max_us, over = parse_tick_us(text)
    if last is None:
        return {"item": "tick_time", "verdict": "MISSING",
                "detail": "未从 sysinfo/dump 提取到 tick 耗时"}
    if max_us is not None and max_us >= TICK_BUDGET_US:
        verdict = "FAIL"
    elif over is not None and over > 0:
        verdict = "FAIL"
    else:
        verdict = "PASS"
    return {"item": "tick_time", "verdict": verdict,
            "detail": f"last={last}us max={max_us}us over={over} (预算 {TICK_BUDGET_US}us)",
            "last_us": last, "max_us": max_us, "over": over}


def judge_imu(text: str) -> Dict[str, object]:
    """IMU 读数判定：有回复且 az 明显非零（重力 ≈ +8192 LSB @8g 满量程）。"""
    d = parse_imu_line(text)
    if d is None:
        return {"item": "imu", "verdict": "MISSING",
                "detail": "未解析到 imu 命令回复"}
    az = d["az"]
    # 8g 满量程 32768 LSB → 1g ≈ 4096 LSB；水平静置 az ≈ +4096
    ok = 2048 <= az <= 6144
    verdict = "PASS" if ok else "WARN"
    detail = f"az={az} LSB（1g≈4096 @±8g）" + ("" if ok else "（不在 1g 邻域，人工核对方向/姿态）")
    return {"item": "imu", "verdict": verdict, "detail": detail, "axes": d}


def judge_mag(text: str) -> Dict[str, object]:
    """磁力计判定：有读数、status 非 nodata/stale。"""
    d = parse_mag_line(text)
    if d is None:
        return {"item": "mag", "verdict": "MISSING",
                "detail": "未解析到 mag 命令回复"}
    if d.get("read_err"):
        return {"item": "mag", "verdict": "FAIL",
                "detail": "mag 读失败（mag ERR）", "data": d}
    st = str(d["status"])
    if st in ("nodata", "stale"):
        verdict = "WARN"
    else:
        verdict = "PASS"
    return {"item": "mag", "verdict": verdict,
            "detail": f"status={st} fused={d['fused']} rejects={d['rejects']} "
                      f"raw=({d['mx']},{d['my']},{d['mz']}) LSB", "data": d}


def judge_rc(text: str) -> Dict[str, object]:
    """遥控帧判定：dump 的 rc frames>0 且 fresh=1。"""
    frames, drops, fresh = parse_rc_stats(text)
    if frames is None:
        return {"item": "rc_frames", "verdict": "MISSING",
                "detail": "未从 dump 提取到 rc frames"}
    if frames == 0:
        verdict = "WARN"
        detail = "rc frames=0（遥控未连接或未发帧——人工核对遥控器）"
    elif not fresh:
        verdict = "WARN"
        detail = f"frames={frames} 但 fresh=0（帧已停/超新鲜窗口）"
    else:
        verdict = "PASS"
        detail = f"frames={frames} drops={drops} fresh=1"
    return {"item": "rc_frames", "verdict": verdict, "detail": detail,
            "frames": frames, "drops": drops, "fresh": fresh}


def judge_optional(sensor: str, text: str, installed_re: re.Pattern) -> Dict[str, object]:
    """可选传感器判定：未安装 → NOT_INSTALLED（不影响基础检查）。"""
    m = installed_re.search(text)
    if m:
        return {"item": sensor, "verdict": "NOT_INSTALLED",
                "detail": f"{sensor} 未安装（启动日志明确标注），跳过"}
    # 启动日志没有「未安装」标注 → 查命令回复
    if sensor == "gps":
        d = parse_gps_line(text)
        if d is None:
            return {"item": sensor, "verdict": "MISSING",
                    "detail": "gps 命令无回复"}
        if d["status"] == "NotInstalled":
            return {"item": sensor, "verdict": "NOT_INSTALLED",
                    "detail": "gps status=NotInstalled，跳过"}
        verdict = "PASS" if d["valid"] else "WARN"
        return {"item": sensor, "verdict": verdict,
                "detail": f"status={d['status']} sats={d['sats']} home={d['home']}",
                "data": d}
    if sensor == "tof":
        # ToF 经 `alt` 回复的 tof= 标志可见（1=估计有效）；未装时启动
        # 日志有 NOT INSTALLED 标注，已装但无有效读数 → WARN 不标通过
        m2 = re.search(r"tof=(\d)", text)
        if m2 is None:
            return {"item": sensor, "verdict": "MISSING",
                    "detail": "alt 命令无回复，无法判断 ToF 状态"}
        if m2.group(1) == "1":
            return {"item": sensor, "verdict": "PASS",
                    "detail": "alt 回复 tof=1（高度估计有效）"}
        return {"item": sensor, "verdict": "WARN",
                "detail": "alt 回复 tof=0（无有效 ToF 读数——人工核对安装/接线）"}
    return {"item": sensor, "verdict": "NOT_CHECKED",
            "detail": f"{sensor} 未检查（依赖对应议题合入后人工核对）"}


# ---------------------------------------------------------------------------
# 串口后端（真实 / 回放），复用 send_cli.py 的打开方式
# ---------------------------------------------------------------------------

class SerialBackend:
    """真实串口后端。打开方式与 scripts/send_cli.py 相同：
    构造未打开的 Serial，open() 前把 DTR/RTS 设为 False。"""

    def __init__(self, port: str, baud: int):
        try:
            import serial  # type: ignore
        except ImportError:
            raise SystemExit("真实串口需要 pyserial：pip install pyserial（或改用 --replay）")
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
        self.ser = ser

    def read_until_idle(self, idle_s: float, hard_timeout_s: float) -> bytes:
        """读到 idle_s 静默或 hard_timeout_s 硬超时为止（有限时间返回）。"""
        out = bytearray()
        end = time.monotonic() + hard_timeout_s
        last_data = time.monotonic()
        while time.monotonic() < end:
            try:
                chunk = self.ser.read(512)
            except OSError as exc:
                raise ConnectionError(f"serial read failed: {exc!r}") from exc
            if chunk:
                out.extend(chunk)
                last_data = time.monotonic()
            elif time.monotonic() - last_data >= idle_s:
                break
        return bytes(out)

    def write(self, data: bytes) -> None:
        self.ser.write(data)

    def close(self) -> None:
        try:
            self.ser.close()
        except OSError:
            pass


class ReplayBackend:
    """回放后端：从文件读原始串口日志字节，按命令分隔符切出回复。

    日志格式约定（模拟器/自测用，与真实日志共存）：
        >>> <命令>\r\n          —— 脚本发送的命令行（回显）
        <回复字节>...\r\n       —— 直到下一个 >>> 或文件尾
    """

    def __init__(self, path: str):
        with open(path, "rb") as fh:
            self.data = fh.read()
        self.pos = 0

    def read_until_idle(self, idle_s: float, hard_timeout_s: float) -> bytes:
        del idle_s, hard_timeout_s  # 回放无真实时序
        if self.pos >= len(self.data):
            return b""
        # 找下一个 >>> 分隔；找到时跳过 ">>> <cmd>\r\n" 命令行本身，
        # 从其后开始返回回复内容（下次调用返回下一段）
        nxt = self.data.find(b">>>", self.pos)
        if nxt < 0:
            chunk, self.pos = self.data[self.pos:], len(self.data)
            return chunk
        eol = self.data.find(b"\n", nxt)
        if eol < 0:
            chunk, self.pos = self.data[self.pos:nxt], len(self.data)
            return chunk
        chunk, self.pos = self.data[self.pos:nxt], eol + 1
        return chunk

    def write(self, data: bytes) -> None:
        del data  # 回放不消费写请求

    def close(self) -> None:
        pass


# ---------------------------------------------------------------------------
# 主流程
# ---------------------------------------------------------------------------

def run_check(backend, out_dir: str, skip_pdbg: bool = False) -> Tuple[Dict[str, object], str]:
    """执行全部只读检查。返回 (结果字典, 原始日志文本)。"""
    os.makedirs(out_dir, exist_ok=True)
    raw_parts: List[bytes] = []
    results: Dict[str, object] = {"items": [], "errors": []}

    def collect(tag: str, idle_s: float, hard_s: float) -> str:
        """收一段回复，追加进原始日志，返回解码文本。"""
        try:
            data = backend.read_until_idle(idle_s, hard_s)
        except ConnectionError as exc:
            results["errors"].append(f"{tag}: {exc}")  # type: ignore[union-attr]
            data = b""
        raw_parts.append(f">>> [{tag}]\r\n".encode("ascii", "replace"))
        raw_parts.append(data)
        return data.decode("ascii", "replace")

    # 1) 启动阶段 + 复位原因（上电即打印；中途接入可能已错过——
    #    错过的阶段按 INCOMPLETE/MISSING 如实报告，不标通过）
    boot_text = collect("boot", idle_s=1.5, hard_s=8.0)
    boot_items = [judge_boot(boot_text), judge_reset(boot_text),
                  judge_optional("tof", boot_text,
                                 re.compile(r"^PACER TOF: NOT INSTALLED", re.M)),
                  judge_optional("gps", boot_text,
                                 re.compile(r"^PACER GPS: NOT INSTALLED", re.M))]
    results["items"].extend(boot_items)  # type: ignore[union-attr]

    # 2) 逐条发送只读白名单命令
    replies: Dict[str, str] = {}
    for cmd, wait_s, purpose in READONLY_COMMANDS:
        backend.write((cmd + "\r\n").encode("ascii"))
        text = collect(f"cmd:{cmd}", idle_s=min(wait_s, 1.0), hard_s=wait_s + 2.0)
        replies[cmd] = text

    # 3) 各命令回复判定
    results["items"].append(judge_tick(replies.get("sysinfo", "") + replies.get("dump", "")))  # type: ignore[union-attr]
    results["items"].append(judge_imu(replies.get("imu", "")))       # type: ignore[union-attr]
    results["items"].append(judge_mag(replies.get("mag", "")))       # type: ignore[union-attr]
    results["items"].append(judge_rc(replies.get("dump", "")))       # type: ignore[union-attr]
    results["items"].append(judge_optional("gps", replies.get("gps", ""),   # type: ignore[union-attr]
                                           re.compile(r"^PACER GPS: NOT INSTALLED", re.M)))
    # ToF：启动日志已判 NOT_INSTALLED 时不再用 alt 回复覆盖（未安装是
    # 更明确的结论）；启动日志缺失标注时才用 alt 的 tof= 标志判断
    if items_by_name_local(results["items"]).get("tof", {}).get("verdict") != "NOT_INSTALLED":  # type: ignore[union-attr]
        results["items"].append(judge_optional("tof", replies.get("alt", ""),  # type: ignore[union-attr]
                                               re.compile(r"^PACER TOF: NOT INSTALLED", re.M)))

    # status / config / pos / alt / bias mag 快照存档（不判 PASS/FAIL，
    # 供人工核对方向与读数）
    for cmd, parser, key in (
        ("status", parse_status_line, "status"),
        ("config", parse_config_line, "config"),
        ("pos", parse_pos_line, "pos"),
        ("alt", parse_alt_line, "alt"),
        ("bias mag", parse_bias_mag_line, "bias_mag"),
    ):
        parsed = parser(replies.get(cmd, ""))
        results[key] = parsed if parsed is not None else None  # type: ignore[assignment]

    # 4) $PDBG 调试帧窗口（20Hz；dbg 默认开）——统计帧率与状态
    if not skip_pdbg:
        dbg_text = collect("pdbg", idle_s=1.0, hard_s=PDBG_WINDOW_S + 2.0)
        stats = pm.LineStats()
        for seg in dbg_text.split("\r\n"):
            for sub in seg.split("\r"):
                pm.classify_line(sub, stats)
        results["pdbg"] = {
            "frames_ok": stats.frames_ok, "frames_bad_cs": stats.frames_bad_cs,
            "boot_lines": stats.boot_lines, "noise_lines": stats.noise_lines,
        }

    # 5) 汇总结论：任何 FAIL/MISSING → overall FAIL；WARN/NOT_INSTALLED 不阻塞
    verdicts = [it["verdict"] for it in results["items"]]  # type: ignore[index]
    if any(v in ("FAIL", "MISSING") for v in verdicts):
        results["overall"] = "FAIL"    # type: ignore[assignment]
    elif any(v == "INCOMPLETE" for v in verdicts):
        results["overall"] = "INCOMPLETE"  # type: ignore[assignment]
    else:
        results["overall"] = "PASS"    # type: ignore[assignment]
    results["generated_by"] = "scripts/bench_check.py (issue #81 A, readonly)"  # type: ignore[assignment]
    results["note"] = "模拟测试通过不能代替实机验收（issue #81 B 部分须人工无桨实测）"  # type: ignore[assignment]

    raw_log = b"".join(raw_parts).decode("ascii", "replace")
    return results, raw_log


def write_outputs(results: Dict[str, object], raw_log: str, out_dir: str) -> Tuple[str, str]:
    """写出原始日志与检查结果（json + txt）。返回 (json_path, raw_path)。"""
    raw_path = os.path.join(out_dir, "bench_raw.log")
    with open(raw_path, "w", encoding="utf-8") as fh:
        fh.write(raw_log)
    json_path = os.path.join(out_dir, "bench_report.json")
    with open(json_path, "w", encoding="utf-8") as fh:
        json.dump(results, fh, ensure_ascii=False, indent=2)
    txt_path = os.path.join(out_dir, "bench_report.txt")
    with open(txt_path, "w", encoding="utf-8") as fh:
        fh.write(f"overall: {results.get('overall')}\n")
        for it in results.get("items", []):  # type: ignore[arg-type]
            fh.write(f"  [{it['verdict']:>11}] {it['item']}: {it['detail']}\n")
        for err in results.get("errors", []):  # type: ignore[arg-type]
            fh.write(f"  [ERROR] {err}\n")
    return json_path, raw_path


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="PACER 无桨台架只读检查（issue #81 A；只发只读查询，不解锁/不驱动电机/不写 Flash）")
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--port", help="真实串口（如 COM3 / /dev/ttyUSB0）")
    src.add_argument("--replay", help="回放串口日志（模拟串口，自测/CI 用）")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--out-dir", default="bench_logs", help="输出目录（原始日志+报告）")
    ap.add_argument("--skip-pdbg", action="store_true", help="跳过 $PDBG 帧窗口")
    args = ap.parse_args(argv)

    if args.port:
        backend = SerialBackend(args.port, args.baud)
    else:
        backend = ReplayBackend(args.replay)

    try:
        results, raw_log = run_check(backend, args.out_dir, skip_pdbg=args.skip_pdbg)
    finally:
        backend.close()

    json_path, raw_path = write_outputs(results, raw_log, args.out_dir)
    print(f"overall: {results.get('overall')}")
    for it in results.get("items", []):  # type: ignore[arg-type]
        print(f"  [{it['verdict']:>11}] {it['item']}: {it['detail']}")
    for err in results.get("errors", []):  # type: ignore[arg-type]
        print(f"  [ERROR] {err}")
    print(f"report: {json_path}")
    print(f"raw log: {raw_path}")
    # overall != PASS → 退出码 1（CI/人工都能用）；报告与日志已保存
    return 0 if results.get("overall") == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
