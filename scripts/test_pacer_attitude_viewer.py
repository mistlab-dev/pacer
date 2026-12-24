#!/usr/bin/env python3
r"""test_pacer_attitude_viewer.py — pacer_attitude_viewer.py 单元测试（issue #56）

只依赖标准库与 scripts/pacer_monitor.py（不需要 pyserial、不需要真串口、
不需要浏览器）。覆盖：

- 本地 HTTP 服务能返回页面（HTTP 200）；页面和脚本无任何外网
  http:// / https:// 资源引用（localhost / 127.0.0.1 除外）。
- --replay 样例日志 / --demo 下解析出有效 JSON 姿态事件，字段齐全、
  数值与日志一致。
- $PDBG 校验：正确帧通过；改一位判为坏帧；校验和含 `$`。
- 中途截断首行、二进制 0xFD 噪声被计数且不产生姿态事件。
- ATT R=.. P=.. Y=.. 被解析成姿态值。
- 未解锁帧标为 preview，实际 PWM 0% / 1000μs。
- 页面脚本用 node 真跑一遍（TestPageRuntimeSmoke）：connectSSE() 必须真的
  挂上 EventSource.onmessage、喂 $PDBG/ATT 帧后状态栏与电机面板被更新、
  frameLoop 不抛错；并把历史 bug（es.onmessage 未定义被 try/catch 吞掉）
  注回去反向验证这条回归真的能抓到。

运行：python3 -m unittest scripts/test_pacer_attitude_viewer.py
"""
from __future__ import annotations

import json
import math
import os
import re
import shutil
import subprocess
import sys
import threading
import time
import unittest
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import pacer_monitor as pm  # noqa: E402
import pacer_attitude_viewer as pav  # noqa: E402

SAMPLE = os.path.join(HERE, "sample_pacer_serial.log")


def feed_lines(raw_lines, source="serial"):
    """把字节块列表喂给 feed_worker，收集全部事件。"""
    hub = pav.Hub()
    sess = pav.Session(source)
    stop = threading.Event()
    events = []
    got = threading.Event()

    def on_pub(ev):
        events.append(ev)

    class RecordHub(pav.Hub):
        pass

    # 简单方式：不真正订阅，直接monkeypatch publish 收集
    orig_pub = hub.publish
    hub.publish = lambda ev: (events.append(ev), orig_pub(ev))  # type: ignore
    t = threading.Thread(
        target=pav.feed_worker, args=(iter(raw_lines), hub, sess, stop),
        daemon=True)
    t.start()
    t.join(timeout=10)
    stop.set()
    return events, sess


def run_sample_events():
    with open(SAMPLE, "rb") as f:
        data = f.read()
    return feed_lines([data])


class TestChecksumIncludesDollar(unittest.TestCase):
    """$PDBG 校验：含 `$`（与 pacer_monitor.checksum 完全一致，直接复用）。"""

    def test_checksum_is_pacer_monitor_implementation(self):
        # viewer 没有自己实现校验：直接复用 pm.checksum（同一函数对象）
        self.assertIs(pav.pm.checksum, pm.checksum)

    def test_checksum_covers_dollar(self):
        # "$" 单字节异或 = ord('$')；若实现不含 $ 会得到 0x00
        self.assertEqual(pm.checksum("$"), "24")

    def test_good_frame_passes_bad_bit_fails(self):
        line = pm.make_frame(5, 100, 2, 1.0, 2.0, 3.0, [0.5] * 4, [0.5] * 4)
        good = line.strip()
        fr = pm.parse_pdbg(good)
        self.assertIsNotNone(fr)
        # 把 "$" 换成别的字符 → 找不到 "$PDBG," → 不成帧（校验和域从 $ 起，
        # 去掉 $ 的帧不是合法帧；单字节层面含 $ 另见 test_checksum_covers_dollar）
        frame_no_dollar = "X" + good[1:]
        self.assertIsNone(pm.parse_pdbg(frame_no_dollar))
        # 改载荷一位（数字→不同数字）且不动 CS → 坏帧
        i = good.index("0.500") + 1  # '0' → 任意不同数字
        repl = "9" if good[i] != "9" else "8"
        bad_payload = good[:i] + repl + good[i+1:]
        with self.assertRaises(ValueError):
            pm.parse_pdbg(bad_payload)
        # 改 CS 两位 → 坏帧
        bad_cs = good[:-2] + "FF" if good[-2:] != "FF" else good[:-2] + "00"
        with self.assertRaises(ValueError):
            pm.parse_pdbg(bad_cs)

    def test_sample_log_known_checksums(self):
        # 样例日志里正确帧的 *06/*0A/*31 都是「含 $」算出来的
        for tail in ("*06", "*0A", "*31"):
            for line in open(SAMPLE, "rb").read().decode("latin1").split("\n"):
                segs = [s for s in line.split("\r") if s.strip()]
                for seg in segs:
                    if seg.startswith("$PDBG") and seg.endswith(tail):
                        payload = seg[: seg.rfind("*")]
                        self.assertEqual(pm.checksum(payload), tail[1:])


class TestReplayParsing(unittest.TestCase):
    """--replay 样例日志：事件字段齐全、数值与日志一致。"""

    def setUp(self):
        self.events, self.sess = run_sample_events()

    def _pdbg_events(self):
        return [e for e in self.events if e["type"] == "pdbg"]

    def test_valid_pdbg_frames_with_expected_values(self):
        evs = self._pdbg_events()
        seqs = [e["seq"] for e in evs]
        # 样例：seq 7 截断不算帧；坏 CS 的 seq 8 不产生事件；好帧 9/10/11
        self.assertEqual(seqs, [9, 10, 11])
        last = evs[-1]
        # 与日志 $PDBG,11,610,2,2.1,-1.0,272.5,...,1520,1480,1510,1490*31 一致
        self.assertEqual(last["seq"], 11)
        self.assertEqual(last["t_ms"], 610)
        self.assertEqual(last["state"], 2)
        self.assertEqual(last["state_name"], "Flying")
        self.assertAlmostEqual(last["roll"], 2.1)
        self.assertAlmostEqual(last["pitch"], -1.0)
        self.assertAlmostEqual(last["yaw"], 272.5)
        self.assertEqual(last["us"], [1520, 1480, 1510, 1490])
        for v in last["out"]:
            self.assertGreater(v, 0.0)
        self.assertFalse(last["preview"])

    def test_event_fields_complete(self):
        for e in self._pdbg_events():
            for key in ("type", "seq", "t_ms", "state", "state_name", "roll",
                        "pitch", "yaw", "out", "mix", "us", "preview", "stats"):
                self.assertIn(key, e, f"缺字段 {key}")
            self.assertEqual(len(e["out"]), 4)
            self.assertEqual(len(e["mix"]), 4)
            self.assertEqual(len(e["us"]), 4)

    def test_bad_cs_and_noise_counted_no_events(self):
        s = self.sess.stats
        # 截断首行（seq 7 无 *CS）+ seq 8 *FF 坏帧 = 2
        self.assertEqual(s.frames_bad_cs, 2)
        # 二进制噪声行（0xFD 开头）+ '> status' = 2
        self.assertEqual(s.noise_lines, 2)
        # 坏帧 seq 8 与噪声都不产生姿态事件
        seqs = [e["seq"] for e in self.events if e["type"] == "pdbg"]
        self.assertNotIn(8, seqs)
        self.assertNotIn(7, seqs)

    def test_att_parsed(self):
        atts = [e for e in self.events if e["type"] == "att"]
        self.assertEqual(len(atts), 1)
        self.assertEqual(atts[0]["roll"], 12.4)
        self.assertEqual(atts[0]["pitch"], -6.0)
        self.assertEqual(atts[0]["yaw"], 272.0)
        # ATT 无电机数据：字段为 null，不是 0
        self.assertIsNone(atts[0]["out"])
        self.assertIsNone(atts[0]["mix"])
        self.assertIsNone(atts[0]["us"])

    def test_logs_and_status(self):
        logs = [e["text"] for e in self.events if e["type"] == "log"]
        self.assertTrue(any("S6 done: I2C1+IMU OK" in t for t in logs))
        self.assertTrue(any("BOOT FAIL" in t for t in logs))
        self.assertTrue(any(t.startswith("[STATUS]") for t in logs))
        self.assertEqual(self.sess.stats.boot_lines, 4)
        self.assertEqual(self.sess.stats.status_lines, 1)

    def test_disarmed_preview_vs_flying_actual(self):
        evs = {e["seq"]: e for e in self._pdbg_events()}
        # seq 9/10 是未解锁（state 0）：preview=True、out 全 0、us 全 1000
        for seq in (9, 10):
            e = evs[seq]
            self.assertEqual(e["state"], 0)
            self.assertTrue(e["preview"])
            self.assertEqual(e["out"], [0.0, 0.0, 0.0, 0.0])
            self.assertEqual(e["us"], [1000, 1000, 1000, 1000])
        # seq 11 飞行中：preview=False，us 为真实脉宽
        e = evs[11]
        self.assertFalse(e["preview"])
        self.assertNotEqual(e["us"], [1000] * 4)


class TestAttParsing(unittest.TestCase):
    def test_att_with_cli_prompt_prefix(self):
        events, sess = feed_lines(["> ATT R=-3.5 P=7.2 Y=359.9\r\n".encode()])
        atts = [e for e in events if e["type"] == "att"]
        self.assertEqual(len(atts), 1)
        self.assertEqual((atts[0]["roll"], atts[0]["pitch"], atts[0]["yaw"]),
                         (-3.5, 7.2, 359.9))
        self.assertEqual(sess.stats.att_lines, 1)
        self.assertEqual(sess.stats.frames_ok, 0)

    def test_att_negative_values(self):
        events, _ = feed_lines([b"ATT R=-12.4 P=-6.0 Y=-0.5\r\n"])
        atts = [e for e in events if e["type"] == "att"]
        self.assertEqual(atts[0]["roll"], -12.4)
        self.assertEqual(atts[0]["yaw"], -0.5)

    def test_att_event_json_serializable(self):
        events, _ = feed_lines([b"ATT R=1.0 P=2.0 Y=3.0\r\n"])
        blob = json.dumps(events[0], ensure_ascii=False)
        obj = json.loads(blob)
        self.assertEqual(obj["type"], "att")
        self.assertIsNone(obj["out"], "ATT 帧电机字段必须为 null")


class TestMidstreamAndNoise(unittest.TestCase):
    def test_truncated_first_line_and_fd_noise(self):
        good = pm.make_frame(100, 5000, 2, 1.0, 2.0, 3.0, [0.5] * 4, [0.5] * 4)
        # 中途接入：首段是残行（无 \n 结尾不完整）
        chunk1 = b"$PDBG,99,4990,0,0.0,0.0,0.0,0.0"
        chunk2 = good.encode("latin1")
        noise = bytes([0xFD, 0x09, 0x00, 0x2C, 0xFF, 0x01]) + b"\r\n"
        events, sess = feed_lines([chunk1, chunk2, noise])
        pdbg = [e for e in events if e["type"] == "pdbg"]
        # 残行不成好帧，只有完整的一帧
        self.assertEqual([e["seq"] for e in pdbg], [100])
        self.assertGreaterEqual(sess.stats.frames_bad_cs, 1)
        # 0xFD 噪声计数，且事件流里没有乱码文本
        self.assertGreaterEqual(sess.stats.noise_lines, 1)
        blob = json.dumps(events, ensure_ascii=False)
        self.assertNotIn("\xfd", blob)
        # 没有任何事件从噪声里编造出姿态（好帧 roll=1.0 之外不应有别的姿态来源）
        rolls = set()
        for e in events:
            if e.get("type") in ("pdbg", "att"):
                rolls.add(e["roll"])
        self.assertEqual(rolls, {1.0})

    def test_noise_only_stream_no_attitude_events(self):
        events, sess = feed_lines([
            bytes([0xFD, 0x0A, 0x00, 0x01]) + b"\r\n",
            bytes([0xFD, 0x0B, 0x00, 0x02]) + b"\r\n",
        ])
        self.assertEqual([e for e in events if e["type"] in ("pdbg", "att")], [])
        self.assertGreaterEqual(sess.stats.noise_lines, 2)


class TestDemoSource(unittest.TestCase):
    """--demo 流经 viewer 通路解析出有效事件。"""

    def test_demo_events_valid_and_preview(self):
        hub = pav.Hub()
        sess = pav.Session("demo")
        stop = threading.Event()
        events = []
        orig = hub.publish
        hub.publish = lambda ev: (events.append(ev), orig(ev))  # type: ignore
        t = threading.Thread(target=pav.feed_worker,
                             args=(pm.stream_demo(), hub, sess, stop),
                             daemon=True)
        t.start()
        deadline = time.time() + 10
        while len([e for e in events if e["type"] == "pdbg"]) < 5 \
                and time.time() < deadline:
            time.sleep(0.05)
        stop.set()
        evs = [e for e in events if e["type"] == "pdbg"]
        self.assertGreaterEqual(len(evs), 5)
        for e in evs:
            self.assertEqual(e["state"], 0, "demo 是未解锁状态")
            self.assertTrue(e["preview"])
            self.assertEqual(e["out"], [0.0, 0.0, 0.0, 0.0])
            self.assertEqual(e["us"], [1000, 1000, 1000, 1000])
        # 姿态在动 → 事件姿态值有变化
        rolls = {round(e["roll"], 1) for e in evs}
        self.assertGreater(len(rolls), 1)
        # JSON 可序列化（SSE 实际会做的操作）
        for e in evs:
            json.dumps(e, ensure_ascii=False)


class TestReplayStream(unittest.TestCase):
    def test_replay_stream_line_rhythm_and_loop(self):
        # speed=0（尽快）、不循环：应正好吐出日志内容后结束
        chunks = list(pav.stream_replay_lines(
            SAMPLE, speed=0.0, loop=False))
        blob = b"".join(chunks)
        self.assertIn(b"$PDBG,11,610", blob)
        # speed=1、循环：单轮结束后会继续（检查总量大于单轮）
        gen = pav.stream_replay_lines(SAMPLE, speed=1.0, loop=True)
        count = 0
        for chunk in gen:
            count += 1
            if count > 200:
                break
        gen.close()
        self.assertGreater(count, 200)


class TestHttpServer(unittest.TestCase):
    """本地 HTTP 服务：页面 200、SSE /events 输出有效 JSON 事件。"""

    @classmethod
    def setUpClass(cls):
        with open(pav.PAGE_PATH, "rb") as f:
            cls.page = f.read()
        cls.hub = pav.Hub()
        cls.server = pav.make_server("127.0.0.1", 0, cls.hub, cls.page)
        cls.port = cls.server.server_address[1]
        cls.thread = threading.Thread(target=cls.server.serve_forever,
                                      daemon=True)
        cls.thread.start()

    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown()
        cls.server.server_close()

    def test_page_http_200(self):
        with urllib.request.urlopen(
                f"http://127.0.0.1:{self.port}/", timeout=5) as resp:
            body = resp.read()
            self.assertEqual(resp.status, 200)
            self.assertEqual(body, self.page)
            self.assertIn(b"<canvas", body)
            self.assertIn("3D 机身".encode(), body)

    def test_sse_events_json(self):
        resp = urllib.request.urlopen(
            f"http://127.0.0.1:{self.port}/events", timeout=5)
        time.sleep(0.3)  # 等 handler 订阅 hub
        ev1 = pav.pdbg_event(
            pm.PdbgFrame(seq=42, t_ms=1234, state=2, roll=3.4, pitch=-5.6,
                         yaw=270.0, out=[0.5, 0.5, 0.5, 0.5],
                         mix=[0.5, 0.5, 0.5, 0.5],
                         us=[1500, 1500, 1500, 1500]),
            self.hub and pav.Session("test"))
        self.hub.publish(ev1)
        ev2 = pav.att_event(12.4, -6.0, 272.0, pav.Session("test"))
        self.hub.publish(ev2)
        got = []
        deadline = time.time() + 5
        while len(got) < 2 and time.time() < deadline:
            line = resp.readline()
            if line.startswith(b"data: "):
                got.append(json.loads(line[6:].decode("utf-8")))
        resp.close()
        self.assertEqual(len(got), 2, "SSE 应输出两条 JSON 事件")
        e1, e2 = got
        self.assertEqual(e1["type"], "pdbg")
        self.assertEqual(e1["seq"], 42)
        self.assertEqual(e1["roll"], 3.4)
        self.assertEqual(e1["us"], [1500, 1500, 1500, 1500])
        self.assertFalse(e1["preview"])
        for key in ("type", "seq", "t_ms", "state", "state_name", "roll",
                    "pitch", "yaw", "out", "mix", "us", "preview", "stats"):
            self.assertIn(key, e1)
        self.assertEqual(e2["type"], "att")
        self.assertEqual((e2["roll"], e2["pitch"], e2["yaw"]), (12.4, -6.0, 272.0))
        self.assertIsNone(e2["out"])


class TestPageRuntimeSmoke(unittest.TestCase):
    """c-wind #57 二审（2026-12-22）阻塞项回归：页面脚本必须真能跑起来。

    5075968 把 `es` 改名成 `sse` 时漏改了 `es.onmessage`，`ReferenceError`
    被 connectSSE() 的 try/catch 吞掉 → `/events` 连上了但 onmessage 没挂，
    页面永远停在初始状态。这类「运行期才炸、Python 单测看不出来」的问题，
    用 node 把整段 <script> 放进严格模式函数里真实执行来兜住：
    见 scripts/_page_smoke_node.js（给 document/EventSource/
    requestAnimationFrame 做最小替身，然后喂 $PDBG/ATT 帧断言状态栏、
    电机面板、数据源与 frameLoop 都不抛错）。
    """

    SMOKE = os.path.join(HERE, "_page_smoke_node.js")

    @classmethod
    def setUpClass(cls):
        if shutil.which("node") is None:
            raise unittest.SkipTest(
                "本机没有 node，跳过页面运行时冒烟（python3 -m unittest 其余项不受影响）")

    @classmethod
    def _node(cls, page_path):
        p = subprocess.run(["node", cls.SMOKE, page_path],
                           capture_output=True, text=True, timeout=60)
        try:
            data = json.loads(p.stdout.strip() or "{}")
        except json.JSONDecodeError:
            raise AssertionError(
                f"node 冒烟脚本输出无法解析: {p.stdout!r} / {p.stderr!r}")
        return p, data

    def test_page_script_runs_without_runtime_error(self):
        p, data = self._node(pav.PAGE_PATH)
        self.assertEqual(p.returncode, 0,
                         f"页面脚本运行期失败: {data.get('errors')} "
                         f"失败项: {[k for k, v in (data.get('checks') or {}).items() if not v]}"
                         f" 备注: {data.get('notes')}")
        checks = data.get("checks") or {}
        for key in ("scriptLoadsClean", "eventSourceCreated", "onmessageSet",
                    "onopenSet", "onerrorSet", "onmessageSetAfterRecall",
                    "pdbgApplied", "sourceFromBackend", "motorDataPresent",
                    "statusRpynum", "statusFramesOk", "statusSourceName",
                    "badgeActualOutput", "frameLoopNoThrow",
                    "attApplied", "attClearsMotors", "attSourceBackend",
                    "attNoteNoMotorData"):
            self.assertTrue(checks.get(key), f"页面冒烟检查未通过: {key}")
        self.assertEqual(data.get("errors"), [])
        # 收帧后状态栏真的被更新（不是停在初始态）
        self.assertRegex(data["dom"]["rpynum"], r"R=3\.4")
        self.assertEqual(str(data["dom"]["nok"]), "7")
        self.assertEqual(data["dom"]["demosel"], "演示")

    def test_page_script_runs_under_node24_globals(self):
        """c-wind 三审：Node 24 的 navigator/EventSource 是只读 getter。

        本机只装了 Node 20（那里可以直接赋值），所以用
        scripts/run_smoke_node24sim.js 先把这些内建量装成只读 getter，再加载
        冒烟脚本；冒烟脚本里如果还残留 `globalThis.navigator = {}` 这类直接
        赋值，就会在页面脚本执行之前抛错。Node 24 真机上同样走这条路径。
        """
        sim = os.path.join(HERE, "run_smoke_node24sim.js")
        self.assertTrue(os.path.exists(sim), f"缺少 {sim}")
        p = subprocess.run(["node", sim, pav.PAGE_PATH],
                           capture_output=True, text=True, timeout=60)
        try:
            data = json.loads(p.stdout.strip() or "{}")
        except json.JSONDecodeError:
            raise AssertionError(
                f"Node24 语义模拟输出无法解析: {p.stdout!r} / {p.stderr!r}")
        self.assertEqual(p.returncode, 0,
                         f"Node 24 全局量语义下页面冒烟失败: "
                         f"{data.get('errors')} {data.get('checks')}")
        self.assertEqual(data.get("errors"), [])
        self.assertTrue((data.get("checks") or {}).get("onmessageSet"))

    def test_smoke_detects_undefined_es_regression(self):
        """反向验证冒烟脚本本身有效：把 bug 注回去必须被抓到。"""
        with open(pav.PAGE_PATH, "r", encoding="utf-8") as f:
            text = f.read()
        self.assertIn("    sse.onmessage = function(e){", text,
                      "connectSSE() 里应使用 sse.onmessage")
        buggy = text.replace("    sse.onmessage = function(e){",
                             "    es.onmessage = function(e){", 1)
        self.assertNotEqual(buggy, text, "注入 bug 失败，页面写法已变")
        import tempfile
        with tempfile.NamedTemporaryFile("w", suffix=".html", delete=False,
                                         encoding="utf-8") as fp:
            fp.write(buggy)
            bad_path = fp.name
        try:
            p, data = self._node(bad_path)
            self.assertNotEqual(p.returncode, 0,
                                "注入 es.onmessage 回归后冒烟脚本仍报通过")
            self.assertFalse((data.get("checks") or {}).get("onmessageSet"),
                             "冒烟脚本没有发现 onmessage 未挂上")
        finally:
            os.unlink(bad_path)


class TestSseDeliveryLatency(unittest.TestCase):
    """c-wind 三审（2026-12-22）阻塞项回归：SSE 必须「有新帧就立刻发」。

    旧实现在队列空时先发心跳再 `time.sleep(1.0)`，睡眠期间新到的帧只能排队，
    醒来后一批帧在几毫秒内连续写出，浏览器每批只画得出最后一帧——回放样例
    每轮最后一帧是 R=2.1，页面会几十秒停在 R=2.1。

    这里按 ~50ms 间隔发布姿态不同的帧，断言客户端收到相邻帧的间隔接近发布
    间隔（时间戳在客户端读行时打），并且每一帧的值都到达了，没有被攒批。
    """

    @classmethod
    def setUpClass(cls):
        with open(pav.PAGE_PATH, "rb") as f:
            cls.page = f.read()
        cls.hub = pav.Hub()
        cls.server = pav.make_server("127.0.0.1", 0, cls.hub, cls.page)
        cls.port = cls.server.server_address[1]
        cls.thread = threading.Thread(target=cls.server.serve_forever,
                                      daemon=True)
        cls.thread.start()

    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown()
        cls.server.server_close()

    def test_frames_are_not_batched_by_one_second_sleep(self):
        publish_interval = 0.05  # ~20Hz，与 demo 流同频
        n = 10
        resp = urllib.request.urlopen(
            f"http://127.0.0.1:{self.port}/events", timeout=10)
        arrived = []  # [(arrival_monotonic, roll)]，由读线程填
        stop = threading.Event()

        def reader():
            # 必须与发布并发读，否则量到的「到达时刻」其实是读取时刻
            while not stop.is_set() and len(arrived) < n:
                line = resp.readline()
                if not line:
                    break
                if line.startswith(b"data: "):
                    ev = json.loads(line[6:].decode("utf-8"))
                    if ev.get("type") == "att":
                        arrived.append((time.monotonic(), ev["roll"]))

        rt = threading.Thread(target=reader, daemon=True)
        try:
            time.sleep(0.3)  # 等 handler 订阅 hub
            rt.start()       # 先开始读，再逐帧发布并记录发布时刻
            published = {}
            rolls = [float(i + 1) for i in range(n)]
            for roll in rolls:
                published[roll] = time.monotonic()
                self.hub.publish(pav.att_event(roll, -1.0, 272.5,
                                               pav.Session("test")))
                time.sleep(publish_interval)
            deadline = time.time() + 8
            while len(arrived) < n and time.time() < deadline:
                time.sleep(0.02)
        finally:
            stop.set()
            rt.join(timeout=5)
            resp.close()

        got = arrived
        self.assertEqual(len(got), n,
                         f"应收到 {n} 帧姿态，实际 {len(got)}：{got}")
        # 每一帧的值都到了，没有只保留一批里的最后一帧
        self.assertEqual({r for _, r in got}, set(rolls))

        # 关键判据：每一帧「发布 → 客户端读到」的延迟都必须很小。
        # 旧实现（队列空 sleep 1s）下，睡眠期发布的帧要等约 1 秒才出去，
        # 单帧延迟最高接近 1 秒；攒批时这些帧还几乎同时到达、相邻间隔为 0，
        # 所以只看相邻间隔抓不到，必须看发布→到达延迟。
        latencies = sorted(at - published[roll] for at, roll in got)
        worst = latencies[-1]
        median = latencies[len(latencies) // 2]
        self.assertLess(worst, 0.35,
                        f"单帧最大投递延迟 {worst:.2f}s（中位 {median:.2f}s），"
                        f"接近 1 秒说明又被 sleep(1.0) 攒成一批了"
                        f"（延迟序列: {[round(x, 3) for x in latencies]}）")
        self.assertLess(median, publish_interval * 3,
                        f"中位投递延迟 {median:.3f}s 明显大于发布间隔 "
                        f"{publish_interval}s，数据没有随到随发")

        gaps = [b[0] - a[0] for a, b in zip(got, got[1:])]
        avg = sum(gaps) / len(gaps)
        self.assertLess(avg, publish_interval * 3,
                        f"平均相邻间隔 {avg:.3f}s 明显大于发布间隔 "
                        f"{publish_interval}s（间隔序列: "
                        f"{[round(g, 3) for g in gaps]}）")


    def test_replay_sample_roll_values_reach_client_in_order(self):
        """回放样例按原节奏（speed=1.0，帧距 50ms）时中间值必须逐个到达。

        旧实现下每批只交出末尾的 2.1，8.1/12.4 到不了画面上；而且相邻帧到达
        间隔会被拉成约 1 秒（一批一次）。这里同时断言两件事：样例里的中间值
        都到了、相邻帧到达间隔远小于 1 秒。
        """
        sample = SAMPLE
        self.assertTrue(os.path.exists(sample), f"样例日志不存在: {sample}")
        stop = threading.Event()

        def feeder():
            gen = pav.stream_replay_lines(sample, speed=1.0, loop=True)
            sess = pav.Session("replay")
            try:
                for chunk in gen:
                    if stop.is_set():
                        break
                    for ev in pav.process_line(
                            chunk.decode("utf-8", "replace"), sess):
                        self.hub.publish(ev)
            finally:
                gen.close()

        t = threading.Thread(target=feeder, daemon=True)
        t.start()
        resp = urllib.request.urlopen(
            f"http://127.0.0.1:{self.port}/events", timeout=10)
        got = []  # [(arrival, roll)]
        try:
            time.sleep(0.3)
            deadline = time.time() + 10
            while len(got) < 9 and time.time() < deadline:
                line = resp.readline()
                if not line:
                    break
                if line.startswith(b"data: "):
                    ev = json.loads(line[6:].decode("utf-8"))
                    if ev.get("type") == "pdbg":
                        got.append((time.monotonic(), ev["roll"]))
        finally:
            resp.close()
            stop.set()

        self.assertGreaterEqual(len(got), 6, f"应收到至少 6 帧，实际 {got}")
        rolls = [r for _, r in got]
        # 样例日志里 roll 依次是 3.2 / 5.0 / 8.1 / 12.4 / 2.1（前两帧坏校验被挡）
        self.assertIn(8.1, rolls, f"中间的 8.1 没有到达客户端：{rolls}")
        self.assertIn(12.4, rolls, f"中间的 12.4 没有到达客户端：{rolls}")
        self.assertGreaterEqual(len(set(rolls)), 3, f"只画出了 {rolls}")

        gaps = [b[0] - a[0] for a, b in zip(got, got[1:])]
        worst = max(gaps)
        # 帧距 50ms、轮间 0.3s；攒批的旧实现会出现约 1 秒的空白
        self.assertLess(worst, 0.75,
                        f"相邻帧最大到达间隔 {worst:.2f}s，接近 1 秒说明又被"
                        f"攒成一批了（间隔序列: {[round(g, 3) for g in gaps]}）")



class TestNoExternalResources(unittest.TestCase):
    """页面与脚本完全离线：无任何外网 http(s) 资源引用。"""

    FILES = [pav.PAGE_PATH, os.path.abspath(pav.__file__)]

    def test_no_external_urls(self):
        url_re = re.compile(r"https?://[A-Za-z0-9._~:/?#\[\]@!$&'()*+,;=%{}-]+")
        for path in self.FILES:
            with open(path, "rb") as f:
                text = f.read().decode("utf-8", errors="replace")
            for m in url_re.finditer(text):
                url = m.group(0)
                # 允许指到本机自身（localhost / 127.0.0.1）
                host = re.split(r"[/:?#]", url.split("://", 1)[1], 1)[0]
                allowed = host in ("localhost", "127.0.0.1") or "{" in url
                self.assertTrue(
                    allowed, f"{os.path.basename(path)} 引用了外网资源: {url}")

    def test_page_uses_relative_eventsource(self):
        with open(pav.PAGE_PATH, "r", encoding="utf-8") as f:
            text = f.read()
        self.assertIn('new EventSource("/events")', text)
        # 没有引用 three.js 等库（纯手写投影）
        self.assertNotIn("three.js", text.lower().replace(" ", ""))
        self.assertNotIn("cdn", text.lower())


class TestRot3DBaseline(unittest.TestCase):
    """c-wind 初审 #57（2026-12-22）整改回归：

    1. 电机圆盘/标签必须随姿态旋转（draw3D 里 project(R([...]))）。
    2. rotXYZ 语义：roll→pitch→yaw 作用于机体向量，且
       pitch>0 = 机头向下、roll>0 = 右滚、yaw>0 = 机头向左。
       用 node 真实执行 HTML 里的 rotXYZ 源码核对 4 组基准点：
       - pitch=+30°: [0,0,-1] 的 y<0
       - roll=+30°:  [1,0,0] 的 y<0
       - yaw=+30°:   [0,0,-1] 的 x<0
       - yaw=+90°, pitch=+30°: [0,0,-1] 的 y<0（俯仰不被偏航吞掉）
    3. 状态栏数据源优先取后端 source_name，不写死「串口」。
    """

    @classmethod
    def rot_xyz_src(cls):
        with open(pav.PAGE_PATH, "r", encoding="utf-8") as f:
            text = f.read()
        m = re.search(r"function rotXYZ\(v, roll, pitch, yaw\)\{.*?\n\}",
                      text, re.S)
        if not m:
            raise AssertionError("HTML 里找不到 rotXYZ 函数定义")
        return m.group(0)

    def _node_eval(self, js_lines):
        src = self.rot_xyz_src() + """
var deg2rad_ = function(d){ return d*Math.PI/180; };
function deg2rad(d){ return d*Math.PI/180; }
var out = [];
""" + "\n".join(js_lines) + """
console.log(JSON.stringify(out));
"""
        p = subprocess.run(["node", "-e", src], capture_output=True,
                           text=True, timeout=15)
        self.assertEqual(p.returncode, 0,
                         f"node 执行 rotXYZ 失败: {p.stderr}")
        return json.loads(p.stdout.strip())

    def test_motor_disk_rotates_with_attitude(self):
        """电机圆盘项目点必须先过 R(...) 再投影（初审阻塞项 1）。"""
        with open(pav.PAGE_PATH, "r", encoding="utf-8") as f:
            text = f.read()
        self.assertIn(
            "var pr = project(R([MOTOR_POS_X[m][0], 0.05, MOTOR_POS_X[m][2]]));",
            text,
            "电机圆盘未随姿态旋转（缺 R(...)）")

    def test_rotxyz_baseline_points(self):
        d30 = "deg2rad(30)"
        out = self._node_eval([
            "out.push(rotXYZ([0,0,-1], 0, %s, 0));   // pitch +30 机头向下" % d30,
            "out.push(rotXYZ([1,0,0], %s, 0, 0));    // roll +30 右滚" % d30,
            "out.push(rotXYZ([0,0,-1], 0, 0, %s));   // yaw +30 机头向左" % d30,
            "out.push(rotXYZ([0,0,-1], 0, %s, deg2rad(90))); // yaw90+pitch30" % d30,
        ])
        p30, r30, y30, y90p30 = out
        self.assertLess(p30[1], 0, "pitch=+30° 时机头 [0,0,-1] 应向下（y<0）")
        self.assertLess(r30[1], 0, "roll=+30° 时右翼 [1,0,0] 应向下（y<0）")
        self.assertLess(y30[0], 0, "yaw=+30° 时机头 [0,0,-1] 应向左（x<0）")
        self.assertLess(y90p30[1], 0,
                        "yaw=90°+pitch=30° 时机头应向下（y<0，俯仰不被偏航吞掉）")
        # 数值核对：pitch30 → y=-0.5；roll30 → y=-0.5；yaw30 → x=-0.5
        self.assertAlmostEqual(p30[1], -0.5, places=6)
        self.assertAlmostEqual(r30[1], -0.5, places=6)
        self.assertAlmostEqual(y30[0], -0.5, places=6)
        self.assertAlmostEqual(y90p30[0], -0.8660254, places=6)
        self.assertAlmostEqual(y90p30[1], -0.5, places=6)

    def test_source_name_prefers_backend(self):
        """applyEvent 优先取 ev.stats.source_name（初审阻塞项 3）。"""
        with open(pav.PAGE_PATH, "r", encoding="utf-8") as f:
            text = f.read()
        self.assertIn(
            "st.sourceName = (ev.stats && ev.stats.source_name) || sourceName;",
            text,
            "applyEvent 应优先取后端 source_name（演示/回放/串口）")
        # SSE 回调传入的只是兜底：stats 里缺 source_name 时才用
        m = re.search(r"function connectSSE\(\)\{.*?\n\}", text, re.S)
        self.assertIsNotNone(m, "找不到 connectSSE")
        self.assertIn("applyEvent(ev,", m.group(0))


class TestProject3DProjection(unittest.TestCase):
    """issue #59（2026-12-24）回归：3D 投影左右镜像、画布裁切、深度排序。

    旧 project() 的 `z = z + cam.dist` 让相机实际位于旋转后的 -z 侧、朝 +z 看，
    整个 3D 画面左右镜像（FRONT 最近、左前电机 M1 FL 落在画面右侧）。
    这里从页面 <script> 里取出 project / rotXYZ / collect3DItems / cam / MOTOR_POS_X，
    用 node 在默认视角（camYaw=-30°, camPitch=+22°）下真实计算投影，
    按 #59 验收标准逐条断言。
    """

    PROJ = os.path.join(HERE, "_projection_node.js")
    W, H = 420, 360
    D2R = math.pi / 180.0

    @classmethod
    def setUpClass(cls):
        if shutil.which("node") is None:
            raise unittest.SkipTest("本机没有 node，跳过 3D 投影测试")
        with open(pav.PAGE_PATH, "r", encoding="utf-8") as f:
            cls.page_src = f.read()
        # project 必须用修好的口径：depth = dist - z（相机在 +z 侧朝 -z 看）
        m = re.search(r"function project\(p\)\{.*?\n\}", cls.page_src, re.S)
        if not m:
            raise AssertionError("HTML 里找不到 project 函数定义")
        proj_src = m.group(0)
        if "cam.dist - z" not in proj_src:
            raise AssertionError(
                "project() 未修镜像问题：透视深度应为 depth = cam.dist - z "
                f"（相机位于 +z 侧机尾后方朝 -z 看）；实际源码：\n{proj_src}")
        if "z + cam.dist" in proj_src or "z +cam.dist" in proj_src:
            raise AssertionError("project() 仍残留 z = z + cam.dist（相机在 -z 侧的旧口径）")

    @classmethod
    def _probe(cls, attitude=(0, 0, 0)):
        """跑 _projection_node.js，返回解析后的 JSON。"""
        task = json.dumps({"attitude": list(attitude)})
        p = subprocess.run(["node", cls.PROJ, pav.PAGE_PATH, task],
                           capture_output=True, text=True, timeout=60)
        try:
            data = json.loads(p.stdout.strip() or "{}")
        except json.JSONDecodeError:
            raise AssertionError(
                f"投影脚本输出无法解析: {p.stdout!r} / {p.stderr!r}")
        if p.returncode != 0 or "fatal" in data:
            raise AssertionError(f"node 投影脚本失败: {data} {p.stderr}")
        return data

    @classmethod
    def _motor(cls, data, name):
        for mrec in data["motors"]:
            if mrec["name"] == name:
                return mrec
        raise AssertionError(f"找不到电机 {name}: {data['motors']}")

    # ---- 验收 1：R=0, P=0, Y=0（机尾后方朝机头俯视，左右不镜像） ----

    def test_yaw0_front_is_farthest_and_left_right_not_mirrored(self):
        data = self._probe((0, 0, 0))
        fl = self._motor(data, "M1 FL")
        fr = self._motor(data, "M2 FR")
        rl = self._motor(data, "M3 RL")
        rr = self._motor(data, "M4 RR")
        front = data["front"]
        # FRONT 指向远离相机的前方：深度大于全部 4 个电机（机尾一侧最近）
        for mrec in data["motors"]:
            self.assertGreater(
                front["depth"], mrec["depth"],
                f"FRONT depth={front['depth']} 应比 {mrec['name']} "
                f"depth={mrec['depth']} 更远（相机在机尾 +z 侧朝 -z 看）")
        # 两个前电机的深度大于两个后电机（前 = -z = 更远离相机）
        for rear, front_m in (("M3 RL", "M1 FL"), ("M4 RR", "M2 FR")):
            self.assertGreater(
                self._motor(data, front_m)["depth"],
                self._motor(data, rear)["depth"],
                f"前电机 {front_m} 应比后电机 {rear} 更深（更远）")
        # 左前在右前左边、左后在右后右边（画面上不镜像）
        self.assertLess(fl["x"], fr["x"],
                        f"M1 FL(x={fl['x']:.0f}) 应在 M2 FR(x={fr['x']:.0f}) 左边")
        self.assertLess(rl["x"], rr["x"],
                        f"M3 RL(x={rl['x']:.0f}) 应在 M4 RR(x={rr['x']:.0f}) 左边")

    def test_yaw0_front_arrow_leaves_toward_nose_not_viewer(self):
        """默认视角下 FRONT 箭头（机头 -z 方向）深度必须大于机尾方向点。

        直接用页面 rotXYZ/project 核对：机头 [0,0,-1.55] 与机尾 [0,0,+1.55]
        的深度关系 —— 修好的相机（+z 侧）下机头更远。旧镜像实现下正好相反。
        """
        task = json.dumps({
            "attitude": [0, 0, 0],
            "probePoints": [[0, 0, -1.55], [0, 0, 1.55]],
        })
        p = subprocess.run(["node", self.PROJ, pav.PAGE_PATH, task],
                           capture_output=True, text=True, timeout=60)
        data = json.loads(p.stdout.strip())
        nose, tail = data["probe"][0], data["probe"][1]
        self.assertGreater(nose["depth"], tail["depth"],
                           f"机头 depth={nose['depth']} 应比机尾 "
                           f"depth={tail['depth']} 更远（相机在机尾后方）")

    # ---- 验收 2：Roll > 0 右滚 = 右侧向下 ----

    def test_roll20_right_side_lower_on_screen(self):
        base = self._probe((0, 0, 0))
        data = self._probe((20, 0, 0))
        # 屏幕 y 向下为正：右滚后右侧（FR/RR）的 y 应更大（更低）
        for right, left in (("M2 FR", "M1 FL"), ("M4 RR", "M3 RL")):
            self.assertGreater(
                self._motor(data, right)["y"], self._motor(data, left)["y"],
                f"Roll=+20（右滚）时 {right}(y={self._motor(data, right)['y']:.0f}) "
                f"应比 {left}(y={self._motor(data, left)['y']:.0f}) 更低（屏幕 y 更大）")
        # 相对平放状态：FR/RR 的 y 增大、FL/RL 的 y 减小（右侧向下、左侧抬起）
        for right, left in (("M2 FR", "M1 FL"), ("M4 RR", "M3 RL")):
            self.assertGreater(self._motor(data, right)["y"],
                               self._motor(base, right)["y"],
                               f"右滚后 {right} 应向下（y 增大）")
            self.assertLess(self._motor(data, left)["y"],
                            self._motor(base, left)["y"],
                            f"右滚后 {left} 应抬起（y 减小）")

    # ---- 验收 3：Pitch > 0 机头向下 ----

    def test_pitch20_nose_side_down_tail_side_up(self):
        base = self._probe((0, 0, 0))
        data = self._probe((0, 20, 0))
        # FRONT 箭头与两个前电机向下（y 增大），两个后电机向上（y 减小）
        self.assertGreater(data["front"]["y"], base["front"]["y"],
                           f"Pitch=+20 时 FRONT 应向下："
                           f"y {base['front']['y']:.0f} → {data['front']['y']:.0f}")
        for front_m, rear in (("M1 FL", "M3 RL"), ("M2 FR", "M4 RR")):
            self.assertGreater(
                self._motor(data, front_m)["y"], self._motor(base, front_m)["y"],
                f"Pitch=+20 时前电机 {front_m} 应向下（y 增大）")
            self.assertLess(
                self._motor(data, rear)["y"], self._motor(base, rear)["y"],
                f"Pitch=+20 时后电机 {rear} 应向上（y 减小）")

    # ---- 验收 4：Yaw > 0 机头向左 ----

    def test_yaw30_front_moves_left(self):
        base = self._probe((0, 0, 0))
        data = self._probe((0, 0, 30))
        self.assertLess(data["front"]["x"], base["front"]["x"],
                        f"Yaw=+30（机头向左）时 FRONT x 应减小："
                        f"{base['front']['x']:.0f} → {data['front']['x']:.0f}")

    # ---- 验收 5：任意姿态下不超出 420x360 画布 ----

    def test_full_envelope_fits_canvas(self):
        """Yaw 0~359 每 15°、Roll/Pitch ∈ {-45,-30,0,30,45} 全组合，
        4 个电机投影点 + 最大圆盘半径（13+7=20）与标签留白（文字基线在
        圆盘上方 r+4，再留一行 ~11px）、FRONT 箭头尖端 + 文字留白，
        都必须完整落在 420x360 内。
        """
        rolls = (-45, -30, 0, 30, 45)
        pitches = (-45, -30, 0, 30, 45)
        worst = None
        for roll in rolls:
            for pitch in pitches:
                for yaw in range(0, 360, 15):
                    data = self._probe((roll, pitch, yaw))
                    # 电机圆盘：最大半径 20；标签画在圆盘上方 r+4 处再占 ~11px 高
                    for mrec in data["motors"]:
                        cx, cy = mrec["x"], mrec["y"]
                        margin = {
                            "left": cx - 20, "right": cx + 20,
                            "top": cy - 20 - 4 - 11, "bottom": cy + 20,
                        }
                        self._check_bounds(margin, f"{mrec['name']} R={roll} P={pitch} Y={yaw}")
                    # FRONT 箭头尖端：文字 "FRONT"（~44px 宽）在上方 12px 处，
                    # 箭头半宽 ~5px；留 22px 水平边距
                    fx, fy = data["front"]["x"], data["front"]["y"]
                    self._check_bounds({
                        "left": fx - 22, "right": fx + 22,
                        "top": fy - 12 - 14, "bottom": fy + 5,
                    }, f"FRONT R={roll} P={pitch} Y={yaw}")
                    worst = margin
        # 默认视角下机身不能缩得太小：4 个电机圆盘（含半径）的水平范围
        # 应占画布宽的大部分（含近大远小的透视放大）
        data = self._probe((0, 0, 0))
        xs = [m["x"] for m in data["motors"]]
        span = (max(xs) + 20) - (min(xs) - 20)
        self.assertGreater(span, self.W * 0.55,
                           f"默认视角下电机布局水平范围 {span:.0f}px "
                           f"不足画布宽 {self.W} 的 55%，机身缩得太小")

    def _check_bounds(self, margin, what):
        self.assertGreaterEqual(margin["left"], 0,
                                f"{what} 左边被裁：x={margin['left']:.0f}")
        self.assertLessEqual(margin["right"], self.W,
                             f"{what} 右边被裁：x={margin['right']:.0f} > {self.W}")
        self.assertGreaterEqual(margin["top"], 0,
                                f"{what} 上边被裁：y={margin['top']:.0f}")
        self.assertLessEqual(margin["bottom"], self.H,
                             f"{what} 下边被裁：y={margin['bottom']:.0f} > {self.H}")

    # ---- 验收 6：深度排序（画家算法，远的先画） ----

    def test_face_draw_order_is_far_to_near(self):
        """任意姿态下 items 必须按 depth 降序排列（远→近）；并抽一个
        机头正对相机的角度（Yaw=180°，机头转向 +z / 相机一侧）核对：
        尾面（fi=0）比头面（fi=1）远、且先画。
        """
        for att in ((0, 0, 0), (0, 0, 180), (20, -10, 210), (0, 0, 45)):
            data = self._probe(att)
            items = data["items"]
            depths = [it["depth"] for it in items]
            for i in range(1, len(depths)):
                self.assertGreaterEqual(
                    depths[i - 1], depths[i] - 1e-9,
                    f"姿态 {att} 下绘制顺序不是从远到近："
                    f"第 {i-1} 项 depth={depths[i-1]:.3f} < 第 {i} 项 depth={depths[i]:.3f}")
        # Yaw=180°：机头（-z）转向 +z / 相机一侧 → 头面（fi=0，z=-l）最近、
        # 尾面（fi=1，z=+l）最远，尾面必须先画（画家算法：远者先画）
        data = self._probe((0, 0, 180))
        faces = {it["fi"]: it for it in data["items"] if it["kind"] == "face"}
        nose, tail = faces[0], faces[1]
        self.assertGreater(tail["depth"], nose["depth"],
                           f"Yaw=180 时尾面 depth={tail['depth']:.2f} 应比头面 "
                           f"depth={nose['depth']:.2f} 更远（机头朝向相机）")
        self.assertLess(data["items"].index(tail), data["items"].index(nose),
                        "尾面（更远）必须先于头面（更近）绘制")


if __name__ == "__main__":
    unittest.main(verbosity=2)
