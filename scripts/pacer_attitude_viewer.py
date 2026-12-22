#!/usr/bin/env python3
r"""pacer_attitude_viewer.py — PACER PC 端 3D 机身姿态展示工具（issue #56）

读取调试串口（USART1，115200 8N1）的 ``$PDBG`` / 旧 ``ATT`` 数据，通过本地
HTTP 服务 + SSE 实时推送到浏览器页面，用 3D 四轴机身模型展示
Roll / Pitch / Yaw 与四路电机输出。

解析逻辑完全复用 scripts/pacer_monitor.py（同一套 iter_text_lines /
parse_pdbg / checksum / classify_line），校验和与 $PDBG 字段语义与上位机
文字版一致。ATT R=.. P=.. Y=.. 行会真正解析出姿态驱动 3D 视图（此时无电机
数据，四路面板显示「无电机数据」而不是 0）。

方向约定（与 pacer-core 一致，不要画反）：
    Roll  正 = 右滚（右侧向下、左侧抬起）
    Pitch 正 = 机头向下（前倾/低头）
    Yaw   正 = 机头向左（从上往下看逆时针）

用法：
    python3 scripts/pacer_attitude_viewer.py --port COM3 --baud 115200
    python3 scripts/pacer_attitude_viewer.py --port /dev/ttyUSB0
    python3 scripts/pacer_attitude_viewer.py --replay scripts/sample_pacer_serial.log
    python3 scripts/pacer_attitude_viewer.py --demo

参数：
    --port / --replay / --demo  三选一数据源
    --baud       串口波特率（默认 115200）
    --host       HTTP 监听地址（默认 127.0.0.1）
    --http-port  HTTP 端口（默认 8765，被占用时给出清楚提示）
    --no-open    不自动打开浏览器
    --speed      回放速度倍率（默认 1.0 按日志原节奏；0 = 尽快）
    --loop / --no-loop  回放结束后是否循环（默认循环）

页面完全离线（scripts/pacer_attitude_viewer.html，纯 Canvas 2D + 自写 3D
透视投影，无任何外网资源）。另提供「浏览器直连串口」按钮（Web Serial API，
Chrome/Edge 在 localhost 下可用）；不支持的浏览器按钮置灰。

安全说明：本工具只读串口，不向板子发送任何数据。Python 后端打开串口时
显式 dtr=False, rts=False（与 pacer_monitor.py 一致，防误复位）；页面内
Web Serial 打开后也把 DTR/RTS 拉低。

依赖：真实串口需要 pyserial（pip install pyserial）；--demo / --replay /
测试只用标准库。
"""
from __future__ import annotations

import argparse
import json
import os
import re
import sys
import threading
import time
import webbrowser
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Dict, Iterable, Iterator, List, Optional

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import pacer_monitor as pm  # noqa: E402  复用同一套解析实现

PAGE_PATH = os.path.join(HERE, "pacer_attitude_viewer.html")

# 旧格式 ATT 行：允许前面粘着 CLI 提示符 `> `
ATT_RE = re.compile(
    r"ATT\s+R=(-?\d+(?:\.\d+)?)\s+P=(-?\d+(?:\.\d+)?)\s+Y=(-?\d+(?:\.\d+)?)")

DEFAULT_HTTP_PORT = 8765

SOURCE_NAMES = {
    "serial": "串口",
    "replay": "回放",
    "demo": "演示",
    "webserial": "浏览器直连",
}


# ---------------------------------------------------------------- stats


class Session:
    """解析统计 + 帧率计算（线程安全只写于单个 feed 线程）。"""

    def __init__(self, source: str):
        self.source = source
        self.stats = pm.LineStats()
        self.frame_times: deque = deque(maxlen=64)

    def snapshot(self) -> Dict:
        now = time.monotonic()
        recent = [t for t in self.frame_times if now - t <= 2.0]
        hz = (len(recent) / 2.0) if len(recent) >= 2 else 0.0
        return {
            "source": self.source,
            "source_name": SOURCE_NAMES.get(self.source, self.source),
            "frames_ok": self.stats.frames_ok,
            "frames_bad_cs": self.stats.frames_bad_cs,
            "noise_lines": self.stats.noise_lines,
            "boot_lines": self.stats.boot_lines,
            "att_lines": self.stats.att_lines,
            "status_lines": self.stats.status_lines,
            "hz": round(hz, 1),
        }


# ---------------------------------------------------------------- events


def pdbg_event(fr: pm.PdbgFrame, sess: Session) -> Dict:
    """一帧 $PDBG → SSE JSON（电机字段齐全；state 0/1 标 preview）。"""
    return {
        "type": "pdbg",
        "seq": fr.seq,
        "t_ms": fr.t_ms,
        "state": fr.state,
        "state_name": fr.state_name,
        "roll": fr.roll,
        "pitch": fr.pitch,
        "yaw": fr.yaw,
        "out": list(fr.out),
        "mix": list(fr.mix),
        "us": list(fr.us),
        "preview": fr.state in (0, 1),
        "stats": sess.snapshot(),
    }


def att_event(roll: float, pitch: float, yaw: float, sess: Session) -> Dict:
    """ATT 行 → SSE JSON：只有姿态，电机字段为 null（不是 0）。"""
    return {
        "type": "att",
        "seq": None,
        "t_ms": None,
        "state": None,
        "state_name": None,
        "roll": roll,
        "pitch": pitch,
        "yaw": yaw,
        "out": None,
        "mix": None,
        "us": None,
        "preview": None,
        "stats": sess.snapshot(),
    }


def log_event(text: str, sess: Session) -> Dict:
    return {"type": "log", "text": text, "stats": sess.snapshot()}


def parse_att(line: str) -> Optional[tuple]:
    """从一行里提取 `ATT R=.. P=.. Y=..`（允许 `> ` 前缀）。无则 None。"""
    m = ATT_RE.search(line)
    if not m:
        return None
    return (float(m.group(1)), float(m.group(2)), float(m.group(3)))


def process_line(line: str, sess: Session) -> List[Dict]:
    """单行（可能带 \\r 分段）→ 若干 SSE 事件。

    分类与计数完全交给 pacer_monitor.classify_line（同一套口径）：
    $PDBG 好帧/坏帧、ATT/STATUS 计数、启动日志、噪声。ATT 在这里真正
    解析出姿态值（pacer_monitor 只计数）。
    """
    events: List[Dict] = []
    for seg in line.split("\r"):
        stripped = seg.strip()
        if not stripped:
            continue
        # ATT：先于 classify（classify 只计数不解析），且不含 $PDBG
        att = parse_att(stripped)
        if att is not None and "$PDBG" not in stripped:
            sess.stats.att_lines += 1
            events.append(att_event(att[0], att[1], att[2], sess))
            continue
        # 启动日志 / [STATUS]：进日志区（classify_line 仍负责计数）
        if (stripped.startswith("[STATUS]") or stripped.startswith("[TELEM]")
                or stripped.startswith("[DBG]")
                or any(stripped.startswith(p) for p in pm.BOOT_LOG_PREFIXES)):
            events.append(log_event(stripped, sess))
        fr = pm.classify_line(stripped, sess.stats)
        if fr is not None:
            sess.frame_times.append(time.monotonic())
            events.append(pdbg_event(fr, sess))
    return events


# ---------------------------------------------------------------- hub


class Hub:
    """SSE 订阅广播：每个订阅者一个有界队列，满则丢弃最旧事件。

    队列空时订阅端用同一个 Condition 等待，publish() 立刻唤醒——**不能靠
    `sleep(1.0)` 轮询取数据**：睡眠期间新到的帧只能排队，醒来后一批帧在几
    毫秒内连续写出，浏览器要到下一次绘制才刷新，一批里只画得出最后一帧
    （c-wind 三审阻塞项：回放页 42 秒停在每轮末尾的 R=2.1）。
    """

    #: 队列空时的心跳间隔（秒）。只用来发 SSE 注释行保活，不影响数据时延。
    KEEPALIVE_SEC = 1.0

    def __init__(self) -> None:
        self._subs: List["deque"] = []
        self._cond = threading.Condition(threading.Lock())

    def subscribe(self) -> "deque":
        q: "deque" = deque(maxlen=256)
        with self._cond:
            self._subs.append(q)
        return q

    def unsubscribe(self, q: "deque") -> None:
        with self._cond:
            if q in self._subs:
                self._subs.remove(q)

    def publish(self, ev: Dict) -> None:
        with self._cond:
            for q in self._subs:
                if len(q) == q.maxlen:
                    q.popleft()
                q.append(ev)
            self._cond.notify_all()

    def next_event(self, q: "deque",
                   timeout: float = KEEPALIVE_SEC) -> Optional[Dict]:
        """阻塞取下一个事件：有新事件立刻返回，最多等 timeout 秒。

        返回 None 表示超时（队列仍空，调用方可以发一个心跳注释）。
        用事件驱动而不是固定 sleep，保证数据进队列就立刻交出去，
        不会被攒成一批（见类注释）。
        """
        deadline = time.monotonic() + timeout
        with self._cond:
            while True:
                if q:
                    return q.popleft()
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None
                self._cond.wait(remaining)


# ---------------------------------------------------------------- sources


def stream_replay_lines(path: str, speed: float = 1.0,
                        loop: bool = True) -> Iterator[bytes]:
    """按日志原节奏回放（按 $PDBG 的 t_ms 差值 sleep）。speed<=0 = 尽快。

    回放结束可循环（默认循环，每轮间隔 0.3s）。
    """
    while True:
        last_t: Optional[int] = None
        with open(path, "rb") as f:
            for raw in f:
                m = re.search(rb"\$PDBG,\d+,(\d+),", raw)
                if m and speed and speed > 0:
                    t = int(m.group(1))
                    if last_t is not None:
                        d = (t - last_t) / 1000.0 / speed
                        if 0.0 < d < 2.0:
                            time.sleep(d)
                    last_t = t
                yield raw
        if not loop:
            break
        time.sleep(0.3)


def feed_worker(byte_stream: Iterable[bytes], hub: Hub, sess: Session,
                stop: threading.Event) -> None:
    """消费字节流 → 文本行 → 事件广播。"""
    try:
        for line in pm.iter_text_lines(byte_stream):
            if stop.is_set():
                break
            for ev in process_line(line, sess):
                hub.publish(ev)
    except SystemExit as exc:  # pacer_monitor.stream_serial 缺 pyserial 时
        msg = str(exc) or "需要 pyserial：pip install pyserial"
        print(msg, file=sys.stderr)
        hub.publish(log_event(f"[错误] {msg}", sess))
    except Exception as exc:  # 串口被拔掉等 IO 错误：报错并退出线程
        msg = f"数据源读取出错，已停止: {exc!r}"
        print(msg, file=sys.stderr)
        hub.publish(log_event(f"[错误] {msg}", sess))


# ---------------------------------------------------------------- server


class ViewerHandler(BaseHTTPRequestHandler):
    hub: Hub = None  # type: ignore[assignment]
    page: bytes = b""
    server_version = "pacer-attitude-viewer/1.0"

    def do_GET(self) -> None:  # noqa: N802
        path = self.path.split("?", 1)[0]
        if path in ("/", "/index.html"):
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(self.page)))
            self.end_headers()
            self.wfile.write(self.page)
            return
        if path == "/events":
            self._handle_sse()
            return
        self.send_error(404, "Not Found")

    def _handle_sse(self) -> None:
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream; charset=utf-8")
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Access-Control-Allow-Origin", "same-origin")
        self.end_headers()
        q = self.hub.subscribe()
        try:
            self.wfile.write(b"retry: 3000\n\n")
            self.wfile.flush()
            while True:
                # 事件驱动：有新帧立刻发出去；只有队列真的空着等满一个
                # 心跳间隔才发注释行保活。绝不能先 sleep 再取数据，
                # 否则新到的帧会被攒成一批，页面一批只画最后一帧。
                ev = self.hub.next_event(q, timeout=self.hub.KEEPALIVE_SEC)
                if ev is None:
                    self.wfile.write(b": keepalive\n\n")
                    self.wfile.flush()
                    continue
                data = json.dumps(ev, ensure_ascii=False)
                self.wfile.write(f"data: {data}\n\n".encode("utf-8"))
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass
        finally:
            self.hub.unsubscribe(q)

    def log_message(self, fmt: str, *args) -> None:  # 静默访问日志
        pass


def make_server(host: str, port: int, hub: Hub,
                page: bytes) -> ThreadingHTTPServer:
    ViewerHandler.hub = hub
    ViewerHandler.page = page

    class Server(ThreadingHTTPServer):
        daemon_threads = True
        allow_reuse_address = True

    return Server((host, port), ViewerHandler)


def load_page() -> bytes:
    if not os.path.exists(PAGE_PATH):
        raise SystemExit(
            f"找不到页面文件 {PAGE_PATH}，请与 pacer_attitude_viewer.py 放在同一目录")
    with open(PAGE_PATH, "rb") as f:
        return f.read()


# ---------------------------------------------------------------- main


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="PACER 3D 姿态展示工具（只读串口，不会写板子）")
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--port", help="真实串口（如 COM3 / /dev/ttyUSB0）")
    src.add_argument("--replay", help="回放串口日志文件")
    src.add_argument("--demo", action="store_true", help="内置模拟 $PDBG 流")
    ap.add_argument("--baud", type=int, default=115200,
                    help="波特率（默认 115200）")
    ap.add_argument("--host", default="127.0.0.1",
                    help="HTTP 监听地址（默认 127.0.0.1）")
    ap.add_argument("--http-port", type=int, default=DEFAULT_HTTP_PORT,
                    help=f"HTTP 端口（默认 {DEFAULT_HTTP_PORT}）")
    ap.add_argument("--no-open", action="store_true",
                    help="不自动打开浏览器")
    ap.add_argument("--speed", type=float, default=1.0,
                    help="回放速度倍率（默认 1.0 原节奏；0 = 尽快）")
    ap.add_argument("--no-loop", dest="loop", action="store_false",
                    help="回放结束后不循环（默认循环）")
    args = ap.parse_args(argv)

    if args.port:
        source, byte_stream = "serial", None  # 线程里再打开（缺 pyserial 不炸进程）
    elif args.replay:
        source = "replay"
        if not os.path.exists(args.replay):
            raise SystemExit(f"回放文件不存在: {args.replay}")
        byte_stream: Optional[Iterator[bytes]] = stream_replay_lines(
            args.replay, speed=args.speed, loop=args.loop)
    else:
        source, byte_stream = "demo", pm.stream_demo()

    page = load_page()
    hub = Hub()
    sess = Session(source)
    stop = threading.Event()

    if source == "serial":
        def open_serial() -> Iterator[bytes]:
            return pm.stream_serial(args.port, args.baud)
        worker_stream: Iterable[bytes] = SerialLazy(open_serial)
    else:
        worker_stream = byte_stream

    threading.Thread(target=feed_worker,
                     args=(worker_stream, hub, sess, stop),
                     daemon=True).start()

    try:
        server = make_server(args.host, args.http_port, hub, page)
    except OSError as exc:
        print(f"[错误] HTTP 端口 {args.http_port} 无法监听（{exc}）。\n"
              f"  端口可能被占用：换一个端口，例如\n"
              f"    python3 scripts/pacer_attitude_viewer.py --http-port 8766 ...",
              file=sys.stderr)
        return 1

    url = "http://" + args.host + ":" + str(server.server_address[1]) + "/"
    print(f"PACER 姿态展示: {url}  （数据源: {SOURCE_NAMES[source]}，"
          f"Ctrl+C 退出）")
    print("方向约定: Roll 正=右滚, Pitch 正=机头向下, Yaw 正=机头向左")
    if not args.no_open:
        try:
            webbrowser.open(url)
        except Exception:
            pass  # 无图形环境的机器上忽略，手动打开 URL 即可
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n退出")
    finally:
        stop.set()
        server.server_close()
    return 0


class SerialLazy:
    """延迟打开串口：在 feed 线程里第一次迭代时才 serial.Serial(...)，
    pyserial 缺失时错误经 feed_worker 转成日志事件而不是崩掉 main。"""

    def __init__(self, opener) -> None:
        self._opener = opener
        self._it: Optional[Iterator[bytes]] = None

    def __iter__(self) -> Iterator[bytes]:
        return self

    def __next__(self) -> bytes:
        if self._it is None:
            self._it = self._opener()
        return next(self._it)


if __name__ == "__main__":
    raise SystemExit(main())
