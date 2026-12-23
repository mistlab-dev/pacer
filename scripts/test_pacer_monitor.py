#!/usr/bin/env python3
r"""test_pacer_monitor.py — pacer_monitor.py 的单元测试（标准库 unittest）。

覆盖：回放样例日志、中途接入同步、坏校验、二进制噪声、旧格式兼容、
CSV 输出、demo 帧格式与固件格式一致性。

运行：python3 scripts/test_pacer_monitor.py
（只依赖标准库与 scripts/pacer_monitor.py，不需要 pyserial）
"""
from __future__ import annotations

import contextlib
import csv
import inspect
import io
import os
import sys
import threading
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import pacer_monitor as pm  # noqa: E402

SAMPLE = os.path.join(HERE, "sample_pacer_serial.log")


def run_lines(raw_lines):
    """把文本行列表过一遍 iter_text_lines + run_sink，返回 (stats, stdout, stderr)。"""
    stats_out = {}

    def gen():
        for l in raw_lines:
            yield l.encode("latin1")

    buf_out, buf_err = io.StringIO(), io.StringIO()
    with contextlib.redirect_stdout(buf_out), contextlib.redirect_stderr(buf_err):
        stats = pm.run_sink(pm.iter_text_lines(gen()), None, plain=True)
    return stats, buf_out.getvalue(), buf_err.getvalue()


class TestChecksumAndMakeFrame(unittest.TestCase):
    def test_checksum_matches_firmware_format(self):
        # 与 pacer_core 同格式：异或、2 位大写 hex
        body = "$PDBG,0,0,0,0.0,0.0,0.0,0.000,0.000,0.000,0.000,0.500,0.500,0.500,0.500,1000,1000,1000,1000"
        expected = 0
        for b in body.encode():
            expected ^= b
        self.assertEqual(pm.checksum(body), f"{expected:02X}")

    def test_make_frame_roundtrip(self):
        line = pm.make_frame(1, 250, 0, 0.0, 0.0, 0.0, [0.0] * 4, [0.5] * 4)
        self.assertTrue(line.startswith("\r\n$PDBG,"))
        self.assertTrue(line.endswith("\r\n"))
        fr = pm.parse_pdbg(line.strip())
        self.assertIsNotNone(fr)
        self.assertEqual(fr.seq, 1)
        self.assertEqual(fr.us, [1000, 1000, 1000, 1000])

    def test_make_frame_us_mapping(self):
        line = pm.make_frame(0, 0, 2, 0, 0, 0, [0.0, 0.5, 1.0, 0.25], [0.5] * 4)
        fr = pm.parse_pdbg(line.strip())
        self.assertEqual(fr.us, [1000, 1500, 2000, 1250])


class TestParsePdbg(unittest.TestCase):
    def test_ok_with_prefix(self):
        line = "> " + pm.make_frame(5, 100, 2, 1.0, 2.0, 3.0, [0.5] * 4, [0.5] * 4).strip()
        fr = pm.parse_pdbg(line)
        self.assertEqual(fr.seq, 5)
        self.assertEqual(fr.state_name, "Flying")

    def test_bad_checksum_raises(self):
        line = pm.make_frame(5, 100, 0, 0, 0, 0, [0.0] * 4, [0.5] * 4).strip()
        bad = line[:-4] + "FF\r\n"  # 破坏校验
        with self.assertRaises(ValueError):
            pm.parse_pdbg(bad)

    def test_non_frame_returns_none(self):
        self.assertIsNone(pm.parse_pdbg("ATT R=1.0 P=2.0 Y=3.0"))
        self.assertIsNone(pm.parse_pdbg("[STATUS] x"))
        self.assertIsNone(pm.parse_pdbg("S6 done: I2C1+IMU OK"))


class TestReplaySampleLog(unittest.TestCase):
    def test_replay_counts_and_content(self):
        stats, out, err = run_lines([open(SAMPLE, "rb").read().decode("latin1")])
        # 样例里：4 帧完整（seq 8=坏CS、9、10、11）+ 1 截断首行
        self.assertEqual(stats.frames_bad_cs, 2, "截断首行 + *FF 坏帧")
        self.assertEqual(stats.frames_ok, 3, "seq 9/10/11 三帧好帧")
        self.assertEqual(stats.att_lines, 1)
        self.assertEqual(stats.status_lines, 1)
        # 启动日志行：S6 done、S6 magdiag、#39、BOOT FAIL = 4 行
        self.assertEqual(stats.boot_lines, 4)
        self.assertEqual(stats.noise_lines, 2, "二进制噪声行 + '> status'")
        # 输出不含 0xFD 原始乱码（latin1 里是 ý）
        self.assertNotIn("\xfd", out)
        # 好帧被渲染
        self.assertIn("seq=9", out)
        self.assertIn("seq=11", out)
        # 帧内容正确
        self.assertIsNotNone(stats.last_frame)
        self.assertEqual(stats.last_frame.seq, 11)
        self.assertEqual(stats.last_frame.state_name, "Flying")
        self.assertEqual(stats.last_frame.us, [1520, 1480, 1510, 1490])

    def test_replay_plain_output_has_no_binary_garbage(self):
        stats, out, err = run_lines([open(SAMPLE, "rb").read().decode("latin1")])
        for ch in out:
            self.assertTrue(ord(ch) < 128 or ch in "\r\n", f"输出混入非 ASCII: {ch!r}")


class TestMidStreamSync(unittest.TestCase):
    def test_midstream_partial_first_chunk(self):
        """中途接入：第一段是不完整的 $PDBG（无 \\n），应丢弃并对齐下一帧。"""
        good = pm.make_frame(100, 5000, 2, 1.0, 2.0, 3.0, [0.5] * 4, [0.5] * 4)
        partial = "$PDBG,99,4990,0,0.0,0.0,0.0,0.000,0.0"  # 截断，无 \n
        # 分两个 chunk 模拟接入时机：先收到残段（无 \n），再收到完整行
        chunk1 = (partial + good[:40]).encode()          # 残段+好帧前半
        chunk2 = (good[40:] + "\r\n").encode()           # 好帧后半+换行
        stats, out, _ = run_lines([chunk1.decode("latin1"), chunk2.decode("latin1")])
        # 残行（partial+前40字节）不成帧：找 $PDBG 但字段不完整/坏校验
        self.assertEqual(stats.frames_ok, 1, "只有一个完整好帧")
        self.assertEqual(stats.frames_bad_cs, 1, "残段计坏帧")

    def test_alignment_after_prefix_garbage(self):
        """帧前粘着提示符也能对齐。"""
        good = pm.make_frame(7, 700, 0, 0, 0, 0, [0.0] * 4, [0.5] * 4).strip()
        stats, out, _ = run_lines(["> > > " + good + "\r\n"])
        self.assertEqual(stats.frames_ok, 1)
        self.assertIn("seq=7", out)


class TestBinaryNoise(unittest.TestCase):
    def test_mavlink_fd_noise_counted(self):
        noise = "\xfd\x09\x00\x00\x01\x2c\xff\x01\x01\x2c\x00\x00\r\n"
        good = pm.make_frame(3, 300, 0, 0, 0, 0, [0.0] * 4, [0.5] * 4)
        stats, out, _ = run_lines([noise, good])
        self.assertEqual(stats.frames_ok, 1)
        self.assertGreaterEqual(stats.noise_lines, 1, "二进制噪声按噪声计数")
        self.assertNotIn("\xfd", out, "不输出乱码原文")


class TestLegacyFormats(unittest.TestCase):
    def test_att_and_status_and_boot(self):
        lines = [
            "ATT R=1.5 P=-2.5 Y=90.0\r\n",
            "[STATUS] R=1 P=-2 Y=90 imu=1 bat=11.9V st=2 t=100ms\r\n",
            "S0 early uart ok\r\n",
            "S6 done: I2C1+IMU OK\r\n",
            "S6 magdiag ST1=0x01 mst=0x00 bank_err=1\r\n",
            "BOOT FAIL: IMU bad chip id\r\n",
            "#39 rst record done\r\n",
        ]
        stats, _, err = run_lines(lines)
        self.assertEqual(stats.att_lines, 1)
        self.assertEqual(stats.status_lines, 1)
        self.assertEqual(stats.boot_lines, 5)
        # 启动日志原样显示
        self.assertIn("[boot] S6 done: I2C1+IMU OK", err)
        self.assertIn("[boot] BOOT FAIL: IMU bad chip id", err)


class TestCsvOutput(unittest.TestCase):
    def test_csv_written(self):
        import tempfile
        good1 = pm.make_frame(1, 100, 0, 0, 0, 0, [0.0] * 4, [0.5] * 4)
        good2 = pm.make_frame(2, 150, 2, 1.0, -1.0, 2.0, [0.5] * 4, [0.5] * 4)
        with tempfile.NamedTemporaryFile(mode="w", suffix=".csv", delete=False) as f:
            path = f.name
        try:
            buf_out, buf_err = io.StringIO(), io.StringIO()
            with contextlib.redirect_stdout(buf_out), contextlib.redirect_stderr(buf_err):
                pm.run_sink(pm.iter_text_lines([(good1 + good2).encode("latin1")]),
                            path, plain=True)
            with open(path, newline="") as f:
                rows = list(csv.reader(f))
            self.assertEqual(len(rows), 3, "表头+2 帧")
            self.assertEqual(rows[0][:4], ["seq", "t_ms", "state", "roll"])
            self.assertEqual(rows[1][0], "1")
            self.assertEqual(rows[2][0], "2")
            self.assertEqual(rows[2][7], "0.5")  # out1
        finally:
            os.unlink(path)


class TestDemo(unittest.TestCase):
    def test_demo_frames_parse_and_preview_changes(self):
        """--demo 生成的帧可解析、格式合法、预览混控随姿态变化。"""
        gen = pm.stream_demo()
        frames = []
        for _ in range(8):
            raw = next(gen)
            fr = pm.parse_pdbg(raw.decode("ascii").strip())
            self.assertIsNotNone(fr)
            self.assertEqual(fr.state, 0, "demo 是未解锁状态")
            self.assertEqual(fr.us, [1000] * 4, "未解锁脉宽必须 1000")
            for v in fr.out:
                self.assertEqual(v, 0.0, "未解锁实际输出必须 0")
            frames.append(fr)
        # 姿态在动 → 预览混控在动
        mixes = [tuple(f.mix) for f in frames]
        self.assertGreater(len(set(mixes)), 1, "预览混控应随姿态变化")

    def test_demo_matches_core_preview_math(self):
        """demo 预览混控与 pacer-core preview_mix 的 X 型公式一致（折叠对照）。

        core: FL = h - sin(p) + sin(r) - yaw；FR = h - sin(p) - sin(r) + yaw
              RL = h + sin(p) + sin(r) + yaw；RR = h + sin(p) - sin(r) - yaw
        demo: 同公式 yaw=0。
        """
        import math
        roll_deg, pitch_deg = 10.0, -15.0
        h, r, p = 0.5, math.sin(math.radians(roll_deg)), math.sin(math.radians(pitch_deg))
        cl = lambda v: max(0.0, min(1.0, v))
        expected = [cl(h - p + r), cl(h - p - r), cl(h + p + r), cl(h + p - r)]
        got = pm.preview_mix_from_angles(roll_deg, pitch_deg)
        for a, b in zip(expected, got):
            self.assertAlmostEqual(a, b, places=6)


class TestRender(unittest.TestCase):
    def test_plain_render_fields(self):
        fr = pm.PdbgFrame(seq=9, t_ms=510, state=0, roll=8.1, pitch=-3.5, yaw=271.0,
                          out=[0.0] * 4, mix=[0.47, 0.53, 0.54, 0.46],
                          us=[1000] * 4)
        stats = pm.LineStats()
        text = pm.render_frame(fr, stats, plain=True)
        self.assertIn("Disarmed", text)
        self.assertIn("M1=  0.0%/1000us", text)
        self.assertIn("0.470", text)

    def test_interactive_render_labels_preview_safety(self):
        fr = pm.PdbgFrame(seq=1, t_ms=10, state=1, roll=0.0, pitch=0.0, yaw=0.0,
                          out=[0.0] * 4, mix=[0.5] * 4, us=[1000] * 4)
        stats = pm.LineStats()
        text = pm.render_frame(fr, stats, plain=False)
        self.assertIn("未解锁混控预览（安全，电机停转）", text)
        # 飞行状态标注为实际混控结果
        fr2 = pm.PdbgFrame(seq=2, t_ms=20, state=2, roll=0.0, pitch=0.0, yaw=0.0,
                           out=[0.5] * 4, mix=[0.5] * 4, us=[1500] * 4)
        text2 = pm.render_frame(fr2, stats, plain=False)
        self.assertIn("实际 PWM 输出", text2)
        self.assertIn("实际混控结果", text2)


class TestSerialPortOpen(unittest.TestCase):
    """真实串口打开路径的回归（用 PTY 模拟，不需要真板）。

    背景：pacer_monitor.stream_serial 曾把 dtr=False / rts=False 当关键字参数
    传给 serial.Serial()，而 pyserial 的构造器根本没有这两个参数（那是别的
    库的 API）——真实 --port 路径一打开就 ValueError，串口一行数据都读不到。
    这个用例锁死"能打开 + 读回字节 + DTR/RTS 被拉低"三件事。
    """

    def test_opens_port_reads_bytes_and_lowers_dtr_rts(self):
        try:
            import serial  # noqa: F401
        except ImportError:
            self.skipTest("未安装 pyserial")
        try:
            import pty
        except ImportError:
            self.skipTest("当前平台没有 pty 模块")

        master, slave = pty.openpty()
        slave_name = os.ttyname(slave)
        try:
            payload = b"\r\n$PDBG,1,10,0,1.0,2.0,3.0," \
                      b"0.500,0.500,0.500,0.500," \
                      b"0.500,0.500,0.500,0.500," \
                      b"1500,1500,1500,1500*00\r\n"

            def feeder() -> None:
                time.sleep(0.15)
                os.write(master, payload)

            th = threading.Thread(target=feeder, daemon=True)
            th.start()

            gen = pm.stream_serial(slave_name, 115200)
            got = b""
            deadline = time.monotonic() + 3.0
            try:
                while len(got) < len(payload) and time.monotonic() < deadline:
                    chunk = next(gen)
                    got += chunk
            except StopIteration:
                pass
            finally:
                gen.close()
            th.join(timeout=1)

            self.assertIn(b"$PDBG", got, f"真实串口路径没读到数据: {got!r}")
            self.assertTrue(got.endswith(b"\r\n"))
        finally:
            os.close(master)
            os.close(slave)

    def test_stream_serial_does_not_pass_dtr_rts_as_kwargs(self):
        """源码级锁死：Serial() 构造调用里不能再出现 dtr=/rts= 关键字。

        pyserial 3.5 的 Serial.__init__ 没有这两个参数，写进去就是 ValueError；
        这个断言防止再把"打开即复位"的写法带回来。
        """
        src = inspect.getsource(pm.stream_serial)
        call = src.split("serial.Serial(", 1)[1].split(")", 1)[0]
        self.assertNotIn("dtr=", call)
        self.assertNotIn("rts=", call)
        # 但仍必须显式把两个信号设低
        self.assertIn("dtr", src)
        self.assertIn("rts", src)


class _StubSerial:
    """记录"open() 发生那一刻" dtr/rts 状态的 Serial 替身。

    c-wind 审核指出：pyserial 3.5 的 Serial(port=...) 会立刻打开端口，
    打开过程中 dtr/rts 按默认值 _dtr_state=True/_rts_state=True 拉高，
    打开完成后再 setattr False 就来不及了——板子在打开瞬间已经被复位。
    本替身在 open() 被调用的瞬间快照 dtr/rts 值，测试据此断言
    "打开时就已经是 False"，而不是只看打开之后的最终值。
    """

    DEFAULT_DTR_AT_OPEN = object()  # 占位：打开时 dtr 从未被设过低
    DEFAULT_RTS_AT_OPEN = object()

    def __init__(self, snapshot):
        self._snapshot = snapshot
        self.is_open = False
        self.port = None
        self.baudrate = None
        self.bytesize = None
        self.parity = None
        self.stopbits = None
        self.timeout = None
        self._dtr = None
        self._rts = None

    @property
    def dtr(self):
        return self._dtr

    @dtr.setter
    def dtr(self, value):
        self._dtr = value

    @property
    def rts(self):
        return self._rts

    @rts.setter
    def rts(self, value):
        self._rts = value

    def open(self):
        # 快照打开那一刻的信号状态（未设过 = None，保持 None）
        self._snapshot.append((self._dtr, self._rts))
        self.is_open = True

    def read(self, _n):
        # 前几次返回空（模拟超时无数据），随后抛 OSError 终止上层循环，
        # 让 stream_serial 的 finally close() 走到、测试可以结束。
        self._reads = getattr(self, "_reads", 0) + 1
        if self._reads >= 3:
            raise OSError("stub: read end")
        return b""

    def close(self):
        self.is_open = False


class TestDtrRtsStateAtOpen(unittest.TestCase):
    """锁死顺序：open() 发生时 dtr/rts 必须已经是 False。

    背景（c-wind 审核意见 2026-12-22）：上一版在 Serial(port=...) 立即
    打开之后再设 dtr/rts=False，打开过程仍按 pyserial 默认值把两个信号
    拉高，USB 转串口接到复位脚的板子依然会被复位。本用例用替身模块
    替换 sys.modules["serial"]，在 open() 瞬间快照 dtr/rts，断言两者
    都已经是 False。
    """

    def test_dtr_and_rts_are_false_at_open_time(self):
        import types

        stub_mod = types.ModuleType("serial")
        stub_mod.PARITY_NONE = "N"
        snapshot = []

        class StubWithRecord(_StubSerial):
            def __init__(self, *args, **kwargs):
                # 构造时不允许传 port（如果传了会立即打开，顺序就错了）
                assert not args and not kwargs, (
                    "stream_serial 不得在构造时传 port/参数导致立即打开"
                )
                super().__init__(snapshot)

        stub_mod.Serial = StubWithRecord
        saved = sys.modules.get("serial")
        sys.modules["serial"] = stub_mod
        try:
            gen = pm.stream_serial("/dev/null-does-not-exist", 115200)
            next(gen)  # 触发 open() + 首次 read
            gen.close()
        except OSError:
            pass  # stub read 主动终止上层循环
        finally:
            if saved is None:
                sys.modules.pop("serial", None)
            else:
                sys.modules["serial"] = saved

        self.assertEqual(len(snapshot), 1, f"open() 应恰好发生一次: {snapshot}")
        dtr_at_open, rts_at_open = snapshot[0]
        self.assertIs(dtr_at_open, False,
                      "open() 那一刻 dtr 不是 False（pyserial 默认会拉高）")
        self.assertIs(rts_at_open, False,
                      "open() 那一刻 rts 不是 False（pyserial 默认会拉高）")

    def test_revert_to_open_first_fails(self):
        """反向验证：判据必须能区分"先打开后设低"与"先设低后打开"。

        用同一个替身（属性可正常 setattr、open() 瞬间快照）分别按两种
        顺序驱动，验证快照判据的区分能力：

        - 旧写法（上一版实现，c-wind 审核打回的那版）：
          Serial(port=...) 构造时立即打开，pyserial 默认
          _dtr_state/_rts_state=True 已在打开瞬间生效，之后 setattr
          False 只改变后续状态 —— 快照应为 (True, True)。
        - 新写法（当前实现）：先 setattr False 再 open() —— 快照为
          (False, False)。

        test_dtr_and_rts_are_false_at_open_time 断言的是 (False, False)，
        若实现退回旧顺序，替身同样的快照机制就会得到 (True, True)，
        该测试必然失败 —— 判据确实锁得住顺序。
        """
        snapshot_old, snapshot_new = [], []

        # 与 pyserial 一致的替身：默认状态 True，属性可设，open 快照
        def make_stub(snapshot):
            class _S:
                def __init__(self, *args, **kwargs):
                    # kwargs 里传了 port 就模拟 pyserial 的立即打开
                    self._dtr = True   # pyserial 默认 _dtr_state=True
                    self._rts = True   # pyserial 默认 _rts_state=True
                    self._snapshot = snapshot
                    if args or kwargs:
                        self._snapshot.append((self._dtr, self._rts))
                        self.is_open = True

                @property
                def dtr(self):
                    return self._dtr

                @dtr.setter
                def dtr(self, v):
                    self._dtr = v

                @property
                def rts(self):
                    return self._rts

                @rts.setter
                def rts(self, v):
                    self._rts = v

                def open(self):
                    self._snapshot.append((self._dtr, self._rts))
                    self.is_open = True

            return _S

        # 旧写法：构造即打开（默认 True 生效），之后才 setattr False
        S_old = make_stub(snapshot_old)
        ser = S_old(port="/dev/x", baudrate=115200)
        ser.dtr = False
        ser.rts = False
        # 新写法：构造不打开，先设低，再 open()
        S_new = make_stub(snapshot_new)
        ser2 = S_new()
        ser2.dtr = False
        ser2.rts = False
        ser2.open()

        self.assertEqual(snapshot_old, [(True, True)],
                         "旧写法（构造即打开）打开瞬间应为默认 True")
        self.assertEqual(snapshot_new, [(False, False)])
        # 判据区分度：同样断言拿到两种顺序会得到不同结果
        self.assertNotEqual(snapshot_old, snapshot_new)


if __name__ == "__main__":
    unittest.main(verbosity=2)
