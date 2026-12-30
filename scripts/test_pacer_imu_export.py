#!/usr/bin/env python3
r"""test_pacer_imu_export.py — pacer_imu_export.py 单元测试（#80，标准库 unittest）。

覆盖：
- imulog 行解析：正常行、磁无效位（NaN 磁）、缺字段/坏数字=损坏行；
- log 行解析：#40 固件格式（字段前缀混排）、坏行=损坏；
- 损坏行统计报告：bad_lines 计数、--strict 退出码 1、不静默忽略；
- CSV 转换：13 列表头、单位换算（0.001 m/s² / 0.01 °/s）、磁 NaN 列、
  真值列 NaN 占位；
- 模拟串口导出端到端：构造固件风格导出文本（含提示行/表头/空行/
  损坏行）→ 转换 → 输出文件行数与数值核对；
- 显示与 log CSV 输出。

运行：python3 scripts/test_pacer_imu_export.py
（只依赖标准库与 scripts/pacer_imu_export.py，不需要 pyserial）
"""
from __future__ import annotations

import contextlib
import io
import math
import os
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import pacer_imu_export as pie  # noqa: E402


def run_main(argv):
    """跑 main() 并捕获 stdout/stderr，返回 (rc, out, err)。"""
    buf_out, buf_err = io.StringIO(), io.StringIO()
    with contextlib.redirect_stdout(buf_out), contextlib.redirect_stderr(buf_err):
        rc = pie.main(argv)
    return rc, buf_out.getvalue(), buf_err.getvalue()


def make_imulog_line(t, ax, ay, az, gx, gy, gz, mx, my, mz, flags):
    return f"imulog,{t},{ax},{ay},{az},{gx},{gy},{gz},{mx},{my},{mz},{flags}"


def make_log_line(t_s, state, roll, pitch, thr, m2, m3, m4, alt_cm, tick_us, fresh):
    return (f"{t_s // 10}.{t_s % 10},st{state},r{roll},{pitch},m{thr},{m2},"
            f"{m3},{m4},alt{alt_cm},tick{tick_us}us,rc{fresh}")


class TestImulogParse(unittest.TestCase):
    def test_valid_line(self):
        row = pie.parse_imulog_line(make_imulog_line(5000, 10, -20, 9810, 150, -250, 25, 120, -130, 240, 1))
        self.assertIsNotNone(row)
        self.assertEqual(row.t_us, 5000)
        self.assertAlmostEqual(row.ax, 0.01)
        self.assertAlmostEqual(row.ay, -0.02)
        self.assertAlmostEqual(row.az, 9.81)
        self.assertAlmostEqual(row.gx, 1.5)
        self.assertAlmostEqual(row.gy, -2.5)
        self.assertAlmostEqual(row.gz, 0.25)
        self.assertEqual(row.mx, 120.0)
        self.assertTrue(row.mag_valid)

    def test_mag_invalid_flag_gives_nan(self):
        row = pie.parse_imulog_line(make_imulog_line(0, 0, 0, 9810, 0, 0, 0, 120, -130, 240, 0))
        self.assertIsNotNone(row)
        self.assertFalse(row.mag_valid)
        self.assertTrue(math.isnan(row.mx))
        self.assertTrue(math.isnan(row.my))
        self.assertTrue(math.isnan(row.mz))

    def test_damaged_lines(self):
        # 缺字段
        self.assertIsNone(pie.parse_imulog_line("imulog,100,1,2,3"))
        # 坏数字
        self.assertIsNone(pie.parse_imulog_line("imulog,100,1,2,3,4,5,6,7,8,abc,1"))
        # 负时间戳
        self.assertIsNone(pie.parse_imulog_line("imulog,-1,1,2,3,4,5,6,7,8,9,1"))
        # 非 imulog 行
        self.assertIsNone(pie.parse_imulog_line("hello world"))
        # 截断行（串口半行）
        self.assertIsNone(pie.parse_imulog_line("imulog,100,1,2,3,4,5,6,7,8,9"))


class TestLogParse(unittest.TestCase):
    def test_valid_line(self):
        line = make_log_line(123, 2, -5, 7, 50, 51, 52, 53, 120, 640, 1)
        row = pie.parse_log_line(line)
        self.assertIsNotNone(row)
        self.assertEqual(row.t_s, 123)
        self.assertEqual(row.state, 2)
        self.assertEqual(row.roll, -5)
        self.assertEqual(row.pitch, 7)
        self.assertEqual(row.thr, 50)
        self.assertEqual(row.m2, 51)
        self.assertEqual(row.m3, 52)
        self.assertEqual(row.m4, 53)
        self.assertEqual(row.alt_cm, 120)
        self.assertEqual(row.tick_us, 640)
        self.assertEqual(row.fresh, 1)
        self.assertEqual(row.state_name, "Flying")

    def test_damaged_lines(self):
        self.assertIsNone(pie.parse_log_line("12,st2,r-5,7"))  # 字段不足
        self.assertIsNone(pie.parse_log_line("12x.3,st2,r-5,7,m50,51,52,53,alt120,tick640us,rc1"))  # t 坏
        self.assertIsNone(pie.parse_log_line("12.3,xx2,r-5,7,m50,51,52,53,alt120,tick640us,rc1"))  # st 坏
        self.assertIsNone(pie.parse_log_line("12.3,st2,r-5,7,m50,51,52,53,alt120,tick640,rc1"))  # tick 无 us
        self.assertIsNone(pie.parse_log_line("12.3,st2,r-5,7,m50,51,52,53,alt120,tick640us,rcx"))  # rc 坏


class TestConvertImu(unittest.TestCase):
    def test_csv_header_and_values(self):
        rows = [
            pie.parse_imulog_line(make_imulog_line(0, 10, -20, 9810, 150, -250, 25, 120, -130, 240, 1)),
            pie.parse_imulog_line(make_imulog_line(2500, 0, 0, 9800, 0, 0, 0, 0, 0, 0, 0)),
        ]
        out = io.StringIO()
        pie.convert_imu(rows, out)
        lines = out.getvalue().splitlines()
        self.assertEqual(lines[0], pie.REPLAY_HEADER)
        self.assertEqual(len(lines), 3)
        f1 = lines[1].split(",")
        self.assertEqual(len(f1), 13)
        self.assertEqual(f1[0], "0")
        self.assertEqual(f1[1], "0.010")
        self.assertEqual(f1[3], "9.810")
        self.assertEqual(f1[4], "1.50")
        self.assertEqual(f1[6], "0.25")
        self.assertEqual(f1[7], "120.0")
        # 真值列 NaN 占位
        self.assertEqual(f1[10], "nan")
        self.assertEqual(f1[11], "nan")
        self.assertEqual(f1[12], "nan")
        # 磁无效行 → NaN
        f2 = lines[2].split(",")
        self.assertEqual(f2[0], "2500")
        self.assertTrue(all(math.isnan(float(v)) for v in f2[7:10]))


class TestEndToEnd(unittest.TestCase):
    """模拟串口导出文本 → 转换 → pacer-replay 可读 CSV。"""

    def make_capture(self, n=50, damaged=2):
        lines = [
            "\r\n--- imu raw capture (relative us, ax/ay/az x0.001 m/s2, gx/gy/gz x0.01 deg/s, mag LSB) ---",
            "> ",
            "",
        ]
        for i in range(n):
            t = i * 2500
            # 静止水平姿态：az≈9.81g 指示向量，微噪声；磁 ~47µT 模长
            ax = int(round(0.01 * ((i % 7) - 3)))
            ay = int(round(-0.02 * ((i % 5) - 2)))
            az = 9810 + ((i % 3) - 1)
            gx = ((i % 11) - 5) * 2
            gy = ((i % 13) - 6) * 2
            gz = ((i % 9) - 4)
            # 磁：绕 z 转 90° 时 mx≈0, my≈267（40µT/0.15），mz≈167（25µT/0.15）
            mx = 267 if (i // 10) % 2 == 0 else 0
            my = 0 if (i // 10) % 2 == 0 else 267
            mz = 167
            flags = 1
            lines.append(make_imulog_line(t, ax, ay, az, gx, gy, gz, mx, my, mz, flags))
        # 损坏行（串口噪声/半行）
        lines.append("imulog,99999,1,2,3")  # 缺字段
        lines.append("imulog,100000,1,2,3,4,5,6,7,8,xyz,1")  # 坏数字
        lines.append("--- 50 samples, export done (send 'imulog clear' to discard) ---")
        return "\r\n".join(lines) + "\r\n", n, damaged

    def test_convert_and_report(self):
        capture, n, damaged = self.make_capture()
        with tempfile.TemporaryDirectory() as td:
            cap = os.path.join(td, "cap.txt")
            out_csv = os.path.join(td, "out_imu.csv")
            with open(cap, "w", encoding="utf-8") as fh:
                fh.write(capture)
            rc, out, err = run_main(["--file", cap, "--imu", out_csv])
            self.assertEqual(rc, 0, err)
            self.assertIn(f"imulog={n}", err)
            self.assertIn(f"bad={damaged}", err)
            self.assertIn("not silently ignored", err)
            with open(out_csv, encoding="utf-8") as fh:
                content = fh.read()
            lines = content.splitlines()
            self.assertEqual(lines[0], pie.REPLAY_HEADER)
            self.assertEqual(len(lines), 1 + n)
            # 时间戳单调
            ts = [int(l.split(",")[0]) for l in lines[1:]]
            self.assertEqual(ts, sorted(ts))
            self.assertEqual(ts[0], 0)
            self.assertEqual(ts[-1], (n - 1) * 2500)

    def test_strict_mode_fails_on_damaged(self):
        capture, _, _ = self.make_capture()
        with tempfile.TemporaryDirectory() as td:
            cap = os.path.join(td, "cap.txt")
            with open(cap, "w", encoding="utf-8") as fh:
                fh.write(capture)
            rc, out, err = run_main(["--file", cap, "--imu", os.path.join(td, "o.csv"), "--strict"])
            self.assertEqual(rc, 1)
            self.assertIn("strict mode", err)

    def test_no_data_fails(self):
        with tempfile.TemporaryDirectory() as td:
            cap = os.path.join(td, "cap.txt")
            with open(cap, "w", encoding="utf-8") as fh:
                fh.write("PACER BOOT\r\n> \r\n")
            rc, out, err = run_main(["--file", cap, "--imu", os.path.join(td, "o.csv")])
            self.assertEqual(rc, 1)
            self.assertIn("no data lines", err)

    def test_stdin_path(self):
        capture, n, _ = self.make_capture(n=10, damaged=0)
        # subprocess 走真 stdin 管道（contextlib 无 redirect_stdin）
        import subprocess
        p = subprocess.run(
            [sys.executable, os.path.join(HERE, "pacer_imu_export.py"),
             "--stdin", "--imu", os.path.join(tempfile.gettempdir(), "p80_test_stdin.csv")],
            input=capture.encode(), capture_output=True, timeout=60,
        )
        try:
            self.assertEqual(p.returncode, 0, p.stderr)
            self.assertIn(f"imulog={n}".encode(), p.stderr)
        finally:
            fp = os.path.join(tempfile.gettempdir(), "p80_test_stdin.csv")
            if os.path.exists(fp):
                os.unlink(fp)

    def test_log_display_and_csv(self):
        lines = [
            "--- flight log (10Hz, oldest first) ---",
            make_log_line(0, 0, 0, 0, 5, 5, 5, 5, 0, 600, 0),
            make_log_line(12, 2, -3, 4, 50, 51, 52, 53, 120, 640, 1),
            "--- 2 entries, buffer cleared ---",
        ]
        with tempfile.TemporaryDirectory() as td:
            cap = os.path.join(td, "cap.txt")
            log_csv = os.path.join(td, "log.csv")
            with open(cap, "w", encoding="utf-8") as fh:
                fh.write("\r\n".join(lines) + "\r\n")
            rc, out, err = run_main(["--file", cap, "--log", "--log-csv", log_csv])
            self.assertEqual(rc, 0, err)
            self.assertIn("flight log: 2 entries", out)
            self.assertIn("Flying", out)
            self.assertIn("Disarmed", out)
            with open(log_csv, encoding="utf-8") as fh:
                csv_lines = fh.read().splitlines()
            self.assertEqual(csv_lines[0], pie.LOG_HEADER)
            self.assertEqual(len(csv_lines), 3)
            self.assertEqual(csv_lines[1], "0,0,0,0,5,5,5,5,0,600,0")
            self.assertEqual(csv_lines[2], "12,2,-3,4,50,51,52,53,120,640,1")

    def test_replay_csv_readable_by_pacer_replay(self):
        """转换出的 CSV 必须能被 pacer-replay --input pacer 解析。

        只在 CI（PACER_RUN_REPLAY_E2E=1）里真跑 cargo run——本机按任务
        约束不跑任何 Rust 编译/测试，未设变量时跳过（CI 会设）。"""
        import shutil
        if os.environ.get("PACER_RUN_REPLAY_E2E") != "1":
            self.skipTest("set PACER_RUN_REPLAY_E2E=1 (CI) to run pacer-replay end-to-end")
        cargo = shutil.which("cargo")
        if cargo is None:
            self.skipTest("cargo not available")
        capture, n, _ = self.make_capture(n=200, damaged=0)
        repo = os.path.dirname(HERE)
        with tempfile.TemporaryDirectory() as td:
            cap = os.path.join(td, "cap.txt")
            out_csv = os.path.join(td, "out_imu.csv")
            with open(cap, "w", encoding="utf-8") as fh:
                fh.write(capture)
            rc, _, err = run_main(["--file", cap, "--imu", out_csv])
            self.assertEqual(rc, 0, err)
            p = subprocess.run(
                [cargo, "run", "-p", "pacer-replay", "--bin", "pacer-replay", "--",
                 out_csv, "--input", "pacer", "--segments", "0.1-1.0"],
                cwd=repo, capture_output=True, text=True, timeout=600,
            )
            self.assertEqual(p.returncode, 0,
                             f"pacer-replay failed:\n{p.stdout}\n{p.stderr}")
            self.assertIn("IMU 帧: 200", p.stdout)


class TestFirmwareFormatCompat(unittest.TestCase):
    """与固件 pacer-core::flight_log 导出格式逐字兼容（单测锁定）。"""

    def test_line_prefix_and_field_count(self):
        # 固件导出行：imulog,<t>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>,<mx>,<my>,<mz>,<flags>
        # 12 个逗号分隔字段（含 imulog 前缀）
        line = make_imulog_line(12345, -1, 2, -3, 4, -5, 6, -7, 8, -9, 1)
        self.assertEqual(len(line.split(",")), 12)
        row = pie.parse_imulog_line(line)
        self.assertIsNotNone(row)
        self.assertEqual(row.t_us, 12345)
        self.assertEqual(row.mx, -7.0)

    def test_negative_mag_values(self):
        row = pie.parse_imulog_line(make_imulog_line(0, 0, 0, 0, 0, 0, 0, -32768, 32767, 0, 1))
        self.assertIsNotNone(row)
        self.assertEqual(row.mx, -32768.0)
        self.assertEqual(row.my, 32767.0)


if __name__ == "__main__":
    unittest.main()
