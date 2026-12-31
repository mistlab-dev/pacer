#!/usr/bin/env python3
r"""test_bench_check.py — bench_check.py 单元测试（issue #81 A，标准库 unittest）。

用仅依赖标准库的模拟串口（回放后端）覆盖议题 #81 全部软件验收标准：

1. 正常启动 / 启动失败（BOOT FAIL）/ 异常复位（watchdog）/ 数据缺失
   四种情形能区分；失败或缺失的项目不会被标为通过。
2. 脚本发送的命令全部属于只读白名单（不解锁、不驱动电机、不写 Flash、
   不修改参数）；白名单不含 log/imulog 等有副作用的命令。
3. 串口超时/断开时脚本在有限时间内结束并报告错误；已收集的原始日志
   仍保存。
4. 未安装的 ToF/GPS 标为 NOT_INSTALLED，不影响基础检查。
5. 核对清单文件存在且区分基础检查与新增传感器检查。

运行：python3 scripts/test_bench_check.py
（只依赖标准库与 scripts/bench_check.py，不需要 pyserial）
"""
from __future__ import annotations

import contextlib
import io
import json
import os
import re
import sys
import tempfile
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import bench_check as bc  # noqa: E402

REPO = os.path.dirname(HERE)

# ---------------------------------------------------------------------------
# 模拟串口：可编程回复的假后端
# ---------------------------------------------------------------------------


class FakeSerial:
    """可编程模拟串口：记录写入的命令，按命令返回预置回复。

    - `replies`: 命令 → 回复文本（未配置的命令回复空）
    - `fail_after`: 第 N 次 read_until_idle 后抛 ConnectionError（模拟断开）
    - `hang`: True 时 read_until_idle 永不返回数据（模拟静默超时）
    """

    def __init__(self, boot_text: str = "", replies: dict | None = None,
                 fail_after: int | None = None, hang: bool = False):
        self.boot_text = boot_text
        self.replies = replies or {}
        self.sent: list[str] = []
        self.reads = 0
        self.fail_after = fail_after
        self.hang = hang
        self.closed = False

    def read_until_idle(self, idle_s: float, hard_timeout_s: float) -> bytes:
        self.reads += 1
        if self.fail_after is not None and self.reads > self.fail_after:
            raise ConnectionError("simulated disconnect")
        if self.hang:
            # 模拟静默：立即返回空（真实后端会等 idle/超时，这里直接空）
            return b""
        if self.reads == 1:
            return self.boot_text.encode("ascii", "replace")
        # 找到本次对应的命令（sent 列表按顺序）
        idx = self.reads - 2
        if idx < len(self.sent):
            cmd = self.sent[idx]
            return self.replies.get(cmd, "").encode("ascii", "replace")
        return b""

    def write(self, data: bytes) -> None:
        self.sent.append(data.decode("ascii", "replace").strip())

    def close(self) -> None:
        self.closed = True


# ---------------------------------------------------------------------------
# 固件输出样例（逐字对照 firmware/src/main.rs 格式）
# ---------------------------------------------------------------------------

BOOT_OK = (
    "\r\n=== PACER (STM32H743, Rust) ===\r\nPACER BOOT\r\n"
    "RST: now=power-on\r\n"
    "BOOTLOG: last=STAGE stage=11(S11 TIM2/RTIC) reason=0\r\n"
    "RST: prev_record=power-on abnormal=0\r\n"
    "S0 done: early uart+led\r\n"
    "S1e: iwdg start\r\n"
    "S1a: pwr freeze enter\r\nS1b: pwr freeze done\r\n"
    "S1c: rcc freeze enter\r\nS1d: rcc freeze done\r\n"
    "S1 enter: clock PLL\r\nS1 done: clock PLL 256M\r\n"
    "S2 enter: DWT\r\nS2 done: DWT\r\n"
    "S3 enter: GPIO\r\nS3 done: GPIO\r\n"
    "S4 done: USART1 CLI @115200\r\nType 'help' for CLI commands\r\n> "
    "S5 enter: USART3 remote\r\nS5 done: USART3 remote\r\n"
    "S6 enter: I2C1+IMU\r\n"
    "S6 whoami pre: id=0xEA\r\n"
    "S6 magdiag ST1=0x01 extX=[0x88,0x1F] mst=0x00 slv0=[0x8C,0x10,0x89] "
    "slv1ctrl=0x81 slv1do=0x02 mstctrl=0x17\r\n"
    "S6 done: I2C1+IMU OK\r\n"
    "S7 enter: FLASH split\r\nS7 done: FLASH split\r\n"
    "S8 enter: IMU bias load/calib\r\n"
    "PACER IMU OK\r\nPACER IMU CAL LOADED\r\n"
    "S8 done: IMU bias/params\r\n"
    "S9 enter: TIM1 PWM\r\n"
    "PACER PWM ENABLED (1000us idle)\r\nS9 done: TIM1 PWM\r\nPACER LINK DEBUG ON\r\n> "
    "S10 enter: ADC1 battery\r\nS10 done: ADC1 OK (raw=3632)\r\n"
    "PACER GPS: NOT INSTALLED (not wired)\r\nPACER TOF: NOT INSTALLED (not wired)\r\n"
    "S11 enter: TIM2/RTIC\r\nS11 tim2 timer 400Hz\r\n"
    "PACER RTIC READY\r\nS11 done: TIM2/RTIC READY\r\n> "
)

BOOT_FAIL = BOOT_OK.replace(
    "S6 done: I2C1+IMU OK\r\n",
    "S6 done: I2C1+IMU init FAIL\r\nBOOT FAIL: IMU bad chip id\r\n")
# 失败后阶段不再继续 → 删掉 S7 之后的阶段行
for gone in ("S7 enter: FLASH split\r\n", "S7 done: FLASH split\r\n",
             "S8 enter: IMU bias load/calib\r\n", "PACER IMU OK\r\n",
             "PACER IMU CAL LOADED\r\n", "S8 done: IMU bias/params\r\n",
             "S9 enter: TIM1 PWM\r\n", "PACER PWM ENABLED (1000us idle)\r\n",
             "S9 done: TIM1 PWM\r\n", "PACER LINK DEBUG ON\r\n",
             "S10 enter: ADC1 battery\r\n", "S10 done: ADC1 OK (raw=3632)\r\n",
             "S11 enter: TIM2/RTIC\r\n", "S11 tim2 timer 400Hz\r\n",
             "PACER RTIC READY\r\n", "S11 done: TIM2/RTIC READY\r\n"):
    BOOT_FAIL = BOOT_FAIL.replace(gone, "")

BOOT_WATCHDOG = BOOT_OK.replace(
    "RST: now=power-on\r\n",
    "RST: now=watchdog (IWDG)\r\nRST: ABNORMAL (watchdog) - arm locked, send 'confirm'\r\n")

# 各命令回复（固件格式）
REPLIES_OK = {
    "help": "\r\nCommands: help status sysinfo imu gps pos mag magtest dbg dump log imulog pid set reset confirm mode motor telem scan bias calib config reboot\r\n> ",
    "status": "R=1 P=-2 Y=272 imu=1 bat=11.82V st=0 t=560ms\r\n> ",
    "sysinfo": "MCU=STM32H743 MHz=256 CYCCNT=123456789\r\ntick_us last=1200 max=1500 over=0\r\n> ",
    "dump": ("\r\n--- dump ---\r\n  state=0 R=1 P=-2 Y=272\r\n  imu=1 bat=11.82V\r\n"
             "  rc frames=1234 drops=0 fresh=1\r\n  telem=0/5Hz\r\n"
             "  tick last=1200us max=1500us over=0\r\n  tx overflow=0\r\n"
             "  arm_lock=0 rc_pending_ovf=0\r\n> "),
    "imu": "ax=10 ay=-20 az=4096 gx=0 gy=0 gz=0\r\n> ",
    "mag": "mag=120 -130 240 st1=0x01 st2=0x00 status=ok fused=1 rejects=0 Y=272.5\r\n> ",
    "magtest": "SLV4 mstctrl=0x17 uc=0x05 pm=0x01/0x00 ipc=0x02 int=0x00 st=[...] ext0=0x48 slv4ctl=0x03 slv4di=0x48 slv0ctl=0x00 b3=...\r\n> ",
    "bias": "\r\nIMU bias:\r\n  gyro : x=0.010 y=-0.020 z=0.005\r\n  accel: x=0.100 y=-0.050 z=0.000\r\n> ",
    "bias mag": "\r\nIMU bias mag: x=12.0 y=-13.0 z=24.0 (LSB) valid=yes\r\n> ",
    "config": "\r\nConfig:\r\n  hover_thr=0.55\r\n  max_tilt=60.0\r\n  takeoff_thr=0.75\r\n  land_rate=0.40\r\n  mode=ANGLE imu=1 bat=11.82V\r\n> ",
    "mode": "\r\n[MODE] ANGLE\r\n> ",
    "dbg": "\r\n[DBG] ON @ 20Hz\r\n> ",
    "gps": "gps status=NotInstalled valid=0 home=none (disarmed) sats=0 hdop=- spd=0.00 crs=0.0 sent=0 cserr=0 noise=0 rej=0\r\n> ",
    "pos": "pos on=0 poshold=0 src=0 rej=0\r\n> ",
    "alt": "\r\nalt: OFF target=0.00 z=0.00 vz=0.00 tof=0 out=0.00\r\n> ",
    "scan": "\r\nI2C scan 08-77: 0x68 0x69\r\n  found 2\r\n> ",
    "mem": "\r\nmem: n/a (no-malloc)\r\n> ",
}


def make_backend(boot=BOOT_OK, replies=None, **kw) -> FakeSerial:
    r = dict(REPLIES_OK)
    if replies:
        r.update(replies)
    return FakeSerial(boot, r, **kw)


def run_with(backend, out_dir: str, **run_kw):
    buf_out, buf_err = io.StringIO(), io.StringIO()
    with contextlib.redirect_stdout(buf_out), contextlib.redirect_stderr(buf_err):
        results, raw_log = bc.run_check(backend, out_dir, **run_kw)
    return results, raw_log


def items_by_name(results):
    return {it["item"]: it for it in results["items"]}


# ---------------------------------------------------------------------------
# 1) 正常启动 / 启动失败 / 异常复位 / 数据缺失
# ---------------------------------------------------------------------------


class TestVerdicts(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.out = os.path.join(self.tmp.name, "logs")

    def tearDown(self):
        self.tmp.cleanup()

    def test_normal_boot_all_pass(self):
        results, _ = run_with(make_backend(), self.out)
        self.assertEqual(results["overall"], "PASS")
        items = items_by_name(results)
        self.assertEqual(items["boot_stages"]["verdict"], "PASS")
        self.assertEqual(items["reset_reason"]["verdict"], "PASS")
        self.assertEqual(items["tick_time"]["verdict"], "PASS")
        self.assertEqual(items["imu"]["verdict"], "PASS")
        self.assertEqual(items["mag"]["verdict"], "PASS")
        self.assertEqual(items["rc_frames"]["verdict"], "PASS")
        self.assertEqual(items["gps"]["verdict"], "NOT_INSTALLED")
        self.assertEqual(items["tof"]["verdict"], "NOT_INSTALLED")

    def test_boot_fail_detected_not_pass(self):
        results, _ = run_with(make_backend(boot=BOOT_FAIL), self.out)
        self.assertEqual(results["overall"], "FAIL")
        items = items_by_name(results)
        self.assertEqual(items["boot_stages"]["verdict"], "FAIL")
        self.assertIn("IMU bad chip id", items["boot_stages"]["detail"])
        # 失败后 S7~S11 缺失 → INCOMPLETE 也不会标 PASS
        self.assertNotEqual(items["boot_stages"]["verdict"], "PASS")

    def test_watchdog_reset_is_abnormal(self):
        results, _ = run_with(make_backend(boot=BOOT_WATCHDOG), self.out)
        items = items_by_name(results)
        self.assertEqual(items["reset_reason"]["verdict"], "FAIL")
        self.assertEqual(results["overall"], "FAIL")
        self.assertIn("watchdog", items["reset_reason"]["detail"])

    def test_unknown_reset_is_warn_not_pass(self):
        boot = BOOT_OK.replace("RST: now=power-on", "RST: now=unknown")
        results, _ = run_with(make_backend(boot=boot), self.out)
        items = items_by_name(results)
        self.assertEqual(items["reset_reason"]["verdict"], "WARN")
        self.assertNotEqual(items["reset_reason"]["verdict"], "PASS")

    def test_missing_data_not_pass(self):
        # 全部命令回复为空 → 相关项 MISSING，overall != PASS
        results, _ = run_with(make_backend(replies={k: "" for k in REPLIES_OK}), self.out)
        self.assertNotEqual(results["overall"], "PASS")
        items = items_by_name(results)
        self.assertEqual(items["tick_time"]["verdict"], "MISSING")
        self.assertEqual(items["imu"]["verdict"], "MISSING")
        self.assertEqual(items["mag"]["verdict"], "MISSING")
        self.assertEqual(items["rc_frames"]["verdict"], "MISSING")

    def test_missing_boot_lines_incomplete_not_pass(self):
        # 中途接入：只有 S9 之后的阶段 → INCOMPLETE
        partial = BOOT_OK[BOOT_OK.index("S9 enter: TIM1 PWM"):]
        results, _ = run_with(make_backend(boot=partial), self.out)
        items = items_by_name(results)
        self.assertEqual(items["boot_stages"]["verdict"], "INCOMPLETE")
        self.assertNotEqual(results["overall"], "PASS")

    def test_tick_over_budget_fails(self):
        replies = {"sysinfo": "MCU=STM32H743 MHz=256 CYCCNT=1\r\ntick_us last=2600 max=3100 over=7\r\n> "}
        results, _ = run_with(make_backend(replies=replies), self.out)
        items = items_by_name(results)
        self.assertEqual(items["tick_time"]["verdict"], "FAIL")
        self.assertEqual(results["overall"], "FAIL")

    def test_mag_read_err_fails(self):
        replies = {"mag": "mag ERR=0 0 0 st1=0x00 st2=0x00 status=nodata fused=0 rejects=0 Y=0.0\r\n> "}
        results, _ = run_with(make_backend(replies=replies), self.out)
        items = items_by_name(results)
        self.assertEqual(items["mag"]["verdict"], "FAIL")

    def test_rc_no_frames_warns(self):
        replies = {"dump": REPLIES_OK["dump"].replace("rc frames=1234 drops=0 fresh=1",
                                                      "rc frames=0 drops=0 fresh=0")}
        results, _ = run_with(make_backend(replies=replies), self.out)
        items = items_by_name(results)
        self.assertEqual(items["rc_frames"]["verdict"], "WARN")
        self.assertNotEqual(items["rc_frames"]["verdict"], "PASS")


# ---------------------------------------------------------------------------
# 2) 只读白名单
# ---------------------------------------------------------------------------


class TestReadonlyWhitelist(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.out = os.path.join(self.tmp.name, "logs")

    def tearDown(self):
        self.tmp.cleanup()

    def test_all_sent_commands_in_whitelist(self):
        backend = make_backend()
        run_with(backend, self.out)
        whitelist = {cmd for cmd, _, _ in bc.READONLY_COMMANDS}
        for cmd in backend.sent:
            self.assertIn(cmd, whitelist, f"发送了白名单外的命令: {cmd!r}")

    def test_whitelist_has_no_forbidden_pattern(self):
        whitelist = [cmd for cmd, _, _ in bc.READONLY_COMMANDS]
        for cmd in whitelist:
            for bad in bc.FORBIDDEN_PATTERNS:
                self.assertNotEqual(cmd.strip(), bad.strip(),
                                    f"白名单混入禁止命令: {cmd}")
                # 白名单命令不得以禁止词开头（如 "bias mag" 允许，
                # "bias mag reset" 禁止）
                self.assertFalse(
                    cmd.strip().startswith(bad.strip()) and bad.strip() != "set"
                    and cmd.strip() != bad.strip(),
                    f"白名单命令 {cmd!r} 匹配禁止模式 {bad!r}")

    def test_whitelist_excludes_log_imulog(self):
        cmds = [cmd for cmd, _, _ in bc.READONLY_COMMANDS]
        self.assertNotIn("log", cmds)
        self.assertNotIn("imulog", cmds)
        self.assertNotIn("imulog start", cmds)
        self.assertNotIn("reboot", cmds)
        self.assertNotIn("confirm", cmds)
        self.assertNotIn("calib gyro", cmds)
        self.assertNotIn("motor -1 0.5", cmds)

    def test_no_arbitrary_command_entry(self):
        # 脚本不提供发送任意命令的入口：run_check 只发 READONLY_COMMANDS
        with open(os.path.join(HERE, "bench_check.py"), encoding="utf-8") as fh:
            src = fh.read()
        self.assertNotIn("input(", src, "脚本不得从 stdin 读任意命令")
        # backend.write 只出现在 collect 之前的白名单循环里
        writes = [m.start() for m in re.finditer(r"backend\.write\(", src)]
        self.assertEqual(len(writes), 1, "backend.write 只能在白名单循环出现一次")

    def test_sent_commands_match_firmware_cli(self):
        # 白名单逐条对照固件 CLI 解析（cli.rs parse 的命令字）
        with open(os.path.join(REPO, "crates/pacer-core/src/cli.rs"),
                  encoding="utf-8") as fh:
            cli_src = fh.read()
        for cmd, _, _ in bc.READONLY_COMMANDS:
            first = cmd.split()[0]
            self.assertIn(f'"{first}"', cli_src,
                          f"白名单命令 {first!r} 不在固件 CLI 解析表中")

    def test_magtest_scan_disarmed_only_documented(self):
        # scan 固件侧仅 Disarmed 允许——脚本注释须说明
        with open(os.path.join(HERE, "bench_check.py"), encoding="utf-8") as fh:
            src = fh.read()
        self.assertIn("仅 Disarmed", src)

    def test_magtest_never_sent_automatically(self):
        # magtest 会改写 I2C master 配置且结束不恢复，不是只读查询——
        # 白名单不得包含，且模拟运行时实际发送的命令中不得出现 magtest
        whitelist = [cmd for cmd, _, _ in bc.READONLY_COMMANDS]
        self.assertNotIn("magtest", whitelist)
        self.assertIn("magtest", bc.FORBIDDEN_PATTERNS)
        self.assertNotIn("magtest", whitelist,
                         "自动白名单不得包含 magtest")
        # 模拟一次完整运行，断言脚本实际发送的命令里没有 magtest
        backend = make_backend()
        run_with(backend, self.out)
        sent_cmds = list(backend.sent)
        self.assertTrue(sent_cmds, "脚本应至少发送一条命令")
        self.assertNotIn("magtest", sent_cmds,
                         "脚本自动流程不得发送 magtest")
        # 磁力计自动检查只保留 mag 与 bias mag（都实际发送）
        self.assertIn("mag", sent_cmds)
        self.assertIn("bias mag", sent_cmds)

    def test_docs_do_not_list_magtest_as_automatic(self):
        # 核对清单不得把 magtest 列为脚本自动发送的命令
        with open(os.path.join(HERE, "..", "docs", "bench-checklist.md"),
                  encoding="utf-8") as fh:
            doc = fh.read()
        section = doc.split("## 只读命令白名单", 1)[1].split("## A.", 1)[0]
        # 白名单命令枚举行（以 `help` 开头的那一行）不得含 magtest
        list_line = next(line for line in section.splitlines()
                         if line.strip().startswith("`help`"))
        self.assertNotIn("magtest", list_line,
                         "脚本自动发送命令列表不得包含 magtest")
        # 人工诊断步骤须写明：先保存正常 mag 读数、做完后重新上电再判断
        self.assertIn("重新上电", doc)
        self.assertIn("人工", doc)


# ---------------------------------------------------------------------------
# 3) 超时 / 断开：有限时间结束 + 报告错误 + 保存日志
# ---------------------------------------------------------------------------


class TestTimeoutAndDisconnect(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.out = os.path.join(self.tmp.name, "logs")

    def tearDown(self):
        self.tmp.cleanup()

    def test_disconnect_reports_error_and_saves_log(self):
        backend = make_backend(fail_after=2)
        t0 = time.monotonic()
        results, raw_log = run_with(backend, self.out)
        elapsed = time.monotonic() - t0
        self.assertLess(elapsed, 30.0, "断开时必须在有限时间内结束")
        self.assertTrue(results["errors"], "断开必须报告错误")
        self.assertTrue(any("disconnect" in e for e in results["errors"]))
        # 已收集的原始日志仍保存
        json_path, raw_path = bc.write_outputs(results, raw_log, self.out)
        self.assertTrue(os.path.exists(raw_path))
        self.assertGreater(os.path.getsize(raw_path), 0)
        self.assertTrue(os.path.exists(json_path))

    def test_silent_port_finishes_bounded(self):
        # hang 后端：所有 read 返回空 → 脚本仍应结束（MISSING 而非卡死）
        backend = make_backend(hang=True)
        t0 = time.monotonic()
        results, raw_log = run_with(backend, self.out)
        elapsed = time.monotonic() - t0
        self.assertLess(elapsed, 60.0, "静默串口必须在有限时间内结束")
        self.assertNotEqual(results["overall"], "PASS")
        items = items_by_name(results)
        self.assertEqual(items["boot_stages"]["verdict"], "INCOMPLETE")
        # 日志仍写出
        _, raw_path = bc.write_outputs(results, raw_log, self.out)
        self.assertTrue(os.path.exists(raw_path))

    def test_replay_backend_bounded(self):
        # 回放空文件 → 立即结束且全部 MISSING
        with tempfile.NamedTemporaryFile("wb", suffix=".log", delete=False) as fh:
            empty = fh.name
        try:
            backend = bc.ReplayBackend(empty)
            t0 = time.monotonic()
            results, _ = run_with(backend, self.out)
            self.assertLess(time.monotonic() - t0, 10.0)
            self.assertNotEqual(results["overall"], "PASS")
        finally:
            os.unlink(empty)

    def test_replay_backend_splits_commands(self):
        # 回放后端按 >>> 分隔：第一段是启动日志，之后按命令切；
        # ">>> <cmd>" 命令行本身被跳过，回复段不含标记
        with tempfile.NamedTemporaryFile("wb", suffix=".log", delete=False) as fh:
            fh.write(b"S0 done\r\n>>> status\r\nR=0 P=0 Y=0 imu=1 bat=11.8V st=0 t=1ms\r\n>>> imu\r\nax=0 ay=0 az=4096 gx=0 gy=0 gz=0\r\n")
            path = fh.name
        try:
            backend = bc.ReplayBackend(path)
            first = backend.read_until_idle(0.1, 1.0)
            self.assertIn(b"S0 done", first)
            self.assertNotIn(b"R=0", first)
            second = backend.read_until_idle(0.1, 1.0)
            self.assertIn(b"R=0", second)
            self.assertNotIn(b">>>", second)
            third = backend.read_until_idle(0.1, 1.0)
            self.assertIn(b"ax=0", third)
        finally:
            os.unlink(path)


# ---------------------------------------------------------------------------
# 4) 可选传感器未安装
# ---------------------------------------------------------------------------


class TestOptionalSensors(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.out = os.path.join(self.tmp.name, "logs")

    def tearDown(self):
        self.tmp.cleanup()

    def test_gps_tof_not_installed_marked(self):
        results, _ = run_with(make_backend(), self.out)
        items = items_by_name(results)
        self.assertEqual(items["gps"]["verdict"], "NOT_INSTALLED")
        self.assertEqual(items["tof"]["verdict"], "NOT_INSTALLED")
        # 不影响基础检查
        self.assertEqual(items["boot_stages"]["verdict"], "PASS")
        self.assertEqual(items["imu"]["verdict"], "PASS")

    def test_gps_installed_fresh_passes(self):
        replies = {"gps": "gps status=Fresh valid=1 home=recorded sats=9 hdop=0.90 spd=0.10 crs=90.0 sent=40 cserr=0 noise=0 rej=0\r\n> "}
        results, _ = run_with(make_backend(replies=replies), self.out)
        items = items_by_name(results)
        self.assertEqual(items["gps"]["verdict"], "PASS")
        self.assertEqual(items["gps"]["data"]["sats"], 9)

    def test_gps_installed_no_fix_warns(self):
        replies = {"gps": "gps status=NoNewData valid=0 home=none (disarmed) sats=0 hdop=- spd=0.00 crs=0.0 sent=0 cserr=0 noise=0 rej=0\r\n> "}
        results, _ = run_with(make_backend(replies=replies), self.out)
        items = items_by_name(results)
        self.assertEqual(items["gps"]["verdict"], "WARN")
        self.assertNotEqual(items["gps"]["verdict"], "PASS")

    def test_tof_installed_invalid_warns_not_pass(self):
        # ToF 已安装（启动日志无 NOT INSTALLED 标注）但 alt 回复 tof=0
        # （无有效读数）→ WARN 不标通过
        boot = BOOT_OK.replace("PACER TOF: NOT INSTALLED (not wired)\r\n", "")
        replies = {"alt": "\r\nalt: OFF target=0.00 z=0.00 vz=0.00 tof=0 out=0.00\r\n> "}
        results, _ = run_with(make_backend(boot=boot, replies=replies), self.out)
        items = items_by_name(results)
        self.assertEqual(items["tof"]["verdict"], "WARN")
        self.assertNotEqual(items["tof"]["verdict"], "PASS")


# ---------------------------------------------------------------------------
# 5) 解析器与输出文件
# ---------------------------------------------------------------------------


class TestParsers(unittest.TestCase):
    def test_parse_tick_us_sysinfo(self):
        self.assertEqual(bc.parse_tick_us("tick_us last=1200 max=1500 over=0"),
                         (1200, 1500, 0))

    def test_parse_tick_us_dump(self):
        self.assertEqual(bc.parse_tick_us("tick last=1300us max=1600us over=2"),
                         (1300, 1600, 2))

    def test_parse_rc_stats(self):
        self.assertEqual(bc.parse_rc_stats("rc frames=100 drops=3 fresh=1"),
                         (100, 3, True))
        self.assertEqual(bc.parse_rc_stats("no rc line"), (None, None, None))

    def test_parse_imu_line(self):
        d = bc.parse_imu_line("ax=10 ay=-20 az=4096 gx=0 gy=0 gz=0")
        self.assertEqual(d["az"], 4096)
        self.assertIsNone(bc.parse_imu_line("PACER IMU READ ERR"))

    def test_parse_mag_line(self):
        d = bc.parse_mag_line("mag=120 -130 240 st1=0x01 st2=0x00 status=ok fused=1 rejects=0 Y=272.5")
        self.assertEqual(d["mx"], 120)
        self.assertTrue(d["fused"])
        self.assertFalse(d["read_err"])
        d2 = bc.parse_mag_line("mag ERR=0 0 0 st1=0x00 st2=0x00 status=nodata fused=0 rejects=0 Y=0.0")
        self.assertTrue(d2["read_err"])

    def test_parse_gps_line(self):
        d = bc.parse_gps_line("gps status=NotInstalled valid=0 home=none (disarmed) sats=0 hdop=- spd=0.00 crs=0.0 sent=0 cserr=0 noise=0 rej=0")
        self.assertEqual(d["status"], "NotInstalled")
        self.assertEqual(d["hdop"], "-")

    def test_parse_bias_mag_line(self):
        d = bc.parse_bias_mag_line("IMU bias mag: x=12.0 y=-13.0 z=24.0 (LSB) valid=yes")
        self.assertTrue(d["valid"])
        self.assertEqual(d["y"], -13.0)

    def test_classify_reset(self):
        self.assertEqual(bc.classify_reset("power-on"), "normal")
        self.assertEqual(bc.classify_reset("pin (NRST)"), "normal")
        self.assertEqual(bc.classify_reset("watchdog (IWDG)"), "abnormal")
        self.assertEqual(bc.classify_reset("watchdog (WWDG)"), "abnormal")
        self.assertEqual(bc.classify_reset("unknown"), "unknown")

    def test_report_json_writable(self):
        tmp = tempfile.TemporaryDirectory()
        try:
            results, raw_log = run_with(make_backend(), os.path.join(tmp.name, "l"))
            json_path, raw_path = bc.write_outputs(results, raw_log, os.path.join(tmp.name, "l"))
            with open(json_path, encoding="utf-8") as fh:
                data = json.load(fh)
            self.assertEqual(data["overall"], results["overall"])
            with open(raw_path, encoding="utf-8") as fh:
                self.assertIn("PACER BOOT", fh.read())
        finally:
            tmp.cleanup()

    def test_main_replay_exit_code(self):
        # main() 对回放日志可跑：正常样例 → 0；空文件 → 非 0
        with tempfile.NamedTemporaryFile("wb", suffix=".log", delete=False) as fh:
            fh.write(BOOT_OK.encode("ascii"))
            for cmd, _, _ in bc.READONLY_COMMANDS:
                fh.write(f">>> {cmd}\r\n".encode("ascii"))
                fh.write(REPLIES_OK.get(cmd, "").encode("ascii"))
            good = fh.name
        with tempfile.NamedTemporaryFile("wb", suffix=".log", delete=False) as fh:
            fh.write(b"")
            empty = fh.name
        try:
            out = os.path.join(self.tmpdir(), "o1")
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                rc = bc.main(["--replay", good, "--out-dir", out, "--skip-pdbg"])
            self.assertEqual(rc, 0)
            out2 = os.path.join(self.tmpdir(), "o2")
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                rc = bc.main(["--replay", empty, "--out-dir", out2, "--skip-pdbg"])
            self.assertNotEqual(rc, 0)
        finally:
            os.unlink(good)
            os.unlink(empty)

    @staticmethod
    def tmpdir():
        import tempfile as _t
        return _t.gettempdir()


# ---------------------------------------------------------------------------
# 6) 核对清单文件
# ---------------------------------------------------------------------------


class TestChecklistDoc(unittest.TestCase):
    DOC_CANDIDATES = [
        os.path.join(REPO, "docs", "bench-checklist.md"),
        os.path.join(REPO, "docs", "BENCH-CHECKLIST.md"),
    ]

    def test_checklist_exists(self):
        path = next((p for p in self.DOC_CANDIDATES if os.path.exists(p)), None)
        self.assertIsNotNone(path, "仓库中必须有无桨台架核对清单 docs/bench-checklist.md")
        with open(path, encoding="utf-8") as fh:
            text = fh.read()
        # 区分基础检查与新增传感器检查
        self.assertIn("基础检查", text)
        self.assertIn("新增传感器", text)
        # 写明人工实机项目与保存原始日志要求
        for kw in ("拆除桨叶", "400 Hz", "2.5 ms", "原始串口日志"):
            self.assertIn(kw, text)
        # 参数掉电保存为人工单独操作（不由只读脚本写入）
        self.assertIn("参数掉电", text)
        self.assertIn("人工", text)
        # 模拟测试不能代替实机验收
        self.assertIn("模拟测试", text)

    def test_checklist_mentions_script(self):
        path = next((p for p in self.DOC_CANDIDATES if os.path.exists(p)), None)
        with open(path, encoding="utf-8") as fh:
            text = fh.read()
        self.assertIn("bench_check.py", text)


if __name__ == "__main__":
    unittest.main()
