"""
纯逻辑单测（不碰硬件/网络）：协议解析 + autotune 指标与建议。
运行：
    cd host
    python -m unittest tests.test_logic -v
或： python tests/test_logic.py
"""
import os
import sys
import unittest

# 让 tests/ 能 import 上级目录的 protocol / autotune
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import protocol
from protocol import parse_telemetry, build_command
import autotune
from autotune import analyze_records, _metrics, KSI_RATIO


class TestProtocol(unittest.TestCase):
    LINE = ("T,12345,3.20,-0.40,15.0,-120,60.0,1.50,20,-18,0,"
            "42.00,1.800,0.0200,0.00010")

    def test_parse_ok(self):
        tm = parse_telemetry(self.LINE)
        self.assertIsNotNone(tm)
        self.assertEqual(tm.t_ms, 12345)
        self.assertAlmostEqual(tm.pitch, 3.20)
        self.assertAlmostEqual(tm.err, -0.40)
        self.assertEqual(tm.out, -120)
        self.assertEqual(tm.spd_l, 20)
        self.assertEqual(tm.spd_r, -18)
        self.assertEqual(tm.st, 0)
        self.assertEqual(tm.st_name, "run")
        self.assertAlmostEqual(tm.ksp, 0.02)
        self.assertAlmostEqual(tm.ksi, 0.0001)

    def test_parse_roundtrip_fields(self):
        tm = parse_telemetry(self.LINE)
        d = tm.as_dict()
        for f in protocol.TELE_FIELDS:
            self.assertIn(f, d)
        self.assertEqual(d["st_name"], "run")

    def test_parse_bad(self):
        self.assertIsNone(parse_telemetry("garbage"))
        self.assertIsNone(parse_telemetry("T,1,2,3"))          # 字段数不对
        self.assertIsNone(parse_telemetry("X,1,2,3,4,5,6,7,8,9,10,11,12,13,14"))
        self.assertIsNone(parse_telemetry(""))

    def test_build_command(self):
        self.assertEqual(build_command("kp", 42), "kp 42")
        self.assertEqual(build_command("rst"), "rst")


def _recs(err, v, st=0, out=0, w=0.0, kp=40.0, kd=2.0, ksp=0.0, ksi=0.0):
    """构造等长遥测记录列表。err/v 为序列，其余取常量。"""
    n = len(err)
    vv = v if isinstance(v, (list, tuple)) else [v] * n
    ss = st if isinstance(st, (list, tuple)) else [st] * n
    return [{"pitch": 0.0, "err": err[i], "w": w, "out": out, "v": vv[i],
             "st": ss[i], "kp": kp, "kd": kd, "ksp": ksp, "ksi": ksi}
            for i in range(n)]


class TestMetrics(unittest.TestCase):
    def test_metrics_basic(self):
        err = [1, -1, 1, -1, 1, -1]
        m = _metrics(err, [0]*6, [0]*6, [0]*6, 1000)
        self.assertAlmostEqual(m["rms_err"], 1.0, places=3)
        self.assertAlmostEqual(m["ptp_err"], 2.0, places=3)
        self.assertEqual(m["n"], 6)
        self.assertGreaterEqual(m["zc"], 4)   # 频繁过零

    def test_saturation(self):
        out = [1000, -1000, 1000, 0]      # 3/4 饱和
        m = _metrics([0]*4, [0]*4, out, [0]*4, 1000)
        self.assertAlmostEqual(m["sat"], 0.75, places=2)


class TestAdvisor(unittest.TestCase):
    def test_oscillating_suggests_kd(self):
        # 大峰峰(±6°=12) 或有跌倒 → 建议加 Kd
        err = [6, -6, 6, -6, 6, -6, 6, -6]
        res = analyze_records(_recs(err, v=0, kd=2.0), out_limit=1000)
        params = [s["param"] for s in res["suggest"]]
        self.assertIn("kd", params)

    def test_stable_drift_suggests_ksp_and_ksi_ratio(self):
        # 直立稳(小峰峰、小rms) 但有速度漂移 → 建议引入 Ksp 且 Ksi=Ksp/200
        err = [0.3, -0.3, 0.2, -0.2, 0.3, -0.3, 0.2, -0.2]
        res = analyze_records(_recs(err, v=80.0, ksp=0.0), out_limit=1000)
        sug = {s["param"]: s for s in res["suggest"]}
        self.assertIn("ksp", sug)
        self.assertIn("ksi", sug)
        # 核心：Ksi 建议值 == Ksp 建议值 / 200
        self.assertAlmostEqual(sug["ksi"]["to"], round(sug["ksp"]["to"] / KSI_RATIO, 5), places=6)

    def test_sluggish_suggests_kp(self):
        # 峰峰小但 rms 偏大(偏软) → 建议加 Kp
        err = [1.5, 1.4, 1.6, 1.5, 1.5, 1.4, 1.6, 1.5]
        res = analyze_records(_recs(err, v=0.0, kp=20.0), out_limit=1000)
        params = [s["param"] for s in res["suggest"]]
        self.assertIn("kp", params)

    def test_fall_counting(self):
        err = [0.0] * 6
        st = [0, 1, 1, 0, 1, 0]     # 两次跌倒上升沿
        res = analyze_records(_recs(err, v=0.0, st=st), out_limit=1000)
        self.assertEqual(res["falls"], 2)


if __name__ == "__main__":
    unittest.main(verbosity=2)
