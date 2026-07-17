"""
半自动调参 Agent（带安全边界）—— 见项目计划 Phase 3。

定位：**加速手动整定 + 自动记录**，不是"魔法自平衡"。它读遥测、按分阶段
策略在你设定的上下限内小步调 PID，并在危险时急停。务必：车架空或有人扶、
连摔即停、随时可一键急停。

两种模式：
  · offline：只分析一段已保存/实时窗口的遥测，给"下一步建议参数+理由"，不下发。
  · online ：在边界内自动下发命令、观察指标、迭代（需 arm 且人盯着）。

指标：
  · rms_err   倾角误差均方根（越小越稳）
  · ptp_err   倾角误差峰峰值（越大越接近失稳/大幅摆动）
  · zc        误差过零次数（振荡快慢的粗略指示）
  · w_rms     角速度均方根（抖动/剧烈程度）
  · sat       输出饱和占比（|out|≥95%限幅）
  · drift     平均速度绝对值（速度环该不该介入）
  · falls     窗口内跌倒次数（安全）

分阶段（与本工程"速度环→目标角度"的串级一致）：
  KP → KD → KSP(且 Ksi=Ksp/200) → DONE
"""
from __future__ import annotations
import asyncio
import time
import csv
import math

try:
    import numpy as np
except Exception:                    # numpy 不在也能跑（退化实现）
    np = None

# 阶段
IDLE, KP, KD, KSP, DONE, ABORTED = "idle", "kp", "kd", "ksp", "done", "aborted"

DEFAULT_CFG = {
    "kp_min": 0.0,   "kp_max": 120.0,     # 直立环比例边界（本工程 out 量程 ±1000）
    "kd_min": 0.0,   "kd_max": 6.0,       # 直立环微分边界
    "ksp_min": 0.0,  "ksp_max": 0.5,      # 速度环比例边界（输出是角度偏置，故很小）
    "kp_seed": 12.0, "kd_seed": 1.0, "ksp_seed": 0.02,
    "step_up": 1.25, "step_dn": 0.80,     # 每步放大/回退系数
    "settle_s": 4.0,                      # 每步观察时长(秒)
    "max_falls": 3, "fall_window_s": 6.0, # 窗口内连摔阈值→急停
    "osc_ptp_hi": 8.0,                    # err 峰峰(°)：判"接近失稳"，KP 收手
    "osc_ptp_ok": 2.5,                    # err 峰峰(°)：判"够稳"，KD 可收手
    "drift_ok": 30.0,                     # 平均|v|：判速度漂移已够小
}

# Ksi = Ksp / 200（呼应"200 倍"经验关系；本工程串级也适用此比值作起点）
KSI_RATIO = 200.0


def _metrics(err, w, out, v, out_limit):
    """从数组算指标。err/w/out/v 为等长序列。"""
    n = len(err)
    if n == 0:
        return dict(rms_err=0, ptp_err=0, zc=0, w_rms=0, sat=0, drift=0, n=0)
    if np is not None:
        err = np.asarray(err, float); w = np.asarray(w, float)
        out = np.asarray(out, float); v = np.asarray(v, float)
        mean = err.mean()
        rms_err = float(np.sqrt(np.mean(err ** 2)))
        ptp_err = float(err.max() - err.min())
        zc = int(np.count_nonzero(np.diff(np.sign(err - mean)) != 0))
        w_rms = float(np.sqrt(np.mean(w ** 2)))
        sat = float(np.mean(np.abs(out) >= 0.95 * max(1.0, out_limit)))
        drift = float(np.mean(np.abs(v)))
    else:                                                # 无 numpy 的退化实现
        mean = sum(err) / n
        rms_err = math.sqrt(sum(e * e for e in err) / n)
        ptp_err = max(err) - min(err)
        signs = [1 if (e - mean) >= 0 else -1 for e in err]
        zc = sum(1 for i in range(1, n) if signs[i] != signs[i - 1])
        w_rms = math.sqrt(sum(x * x for x in w) / n)
        sat = sum(1 for o in out if abs(o) >= 0.95 * max(1.0, out_limit)) / n
        drift = sum(abs(x) for x in v) / n
    return dict(rms_err=round(rms_err, 3), ptp_err=round(ptp_err, 3), zc=zc,
                w_rms=round(w_rms, 2), sat=round(sat, 3), drift=round(drift, 2), n=n)


def analyze_records(recs, out_limit=1000):
    """离线分析：recs 为 [{pitch,err,w,out,v,st,kp,kd,ksp,ksi}, ...]。
    返回 {metrics, falls, suggest:[{param,from,to,why}], text}。纯建议，不下发。"""
    err = [r["err"] for r in recs]
    w = [r["w"] for r in recs]
    out = [r["out"] for r in recs]
    v = [r["v"] for r in recs]
    m = _metrics(err, w, out, v, out_limit)
    # 跌倒次数（st 上升沿到 1）
    falls = 0
    prev = None
    for r in recs:
        if r["st"] == 1 and prev != 1:
            falls += 1
        prev = r["st"]
    cur = recs[-1] if recs else {"kp": 0, "kd": 0, "ksp": 0, "ksi": 0}

    suggest, notes = [], []
    kp, kd, ksp = cur.get("kp", 0), cur.get("kd", 0), cur.get("ksp", 0)

    if falls > 0 or m["ptp_err"] >= DEFAULT_CFG["osc_ptp_hi"]:
        # 太颠/摔：优先加阻尼，其次降比例
        notes.append(f"检测到 {falls} 次跌倒 / 峰峰 {m['ptp_err']}°，接近失稳。")
        suggest.append({"param": "kd", "from": kd, "to": round(kd * 1.3 + 0.2, 3),
                        "why": "加大 Kd 增阻尼、压振荡"})
        if m["sat"] > 0.3:
            suggest.append({"param": "kp", "from": kp, "to": round(kp * 0.85, 2),
                            "why": f"输出饱和 {int(m['sat']*100)}%，Kp 偏大，回退一点"})
    elif m["ptp_err"] <= DEFAULT_CFG["osc_ptp_ok"] and m["rms_err"] <= 1.0:
        notes.append("直立已较稳。")
        if m["drift"] > DEFAULT_CFG["drift_ok"]:
            new_ksp = round(max(ksp, DEFAULT_CFG["ksp_seed"]) * (1.5 if ksp > 0 else 1.0), 4)
            suggest.append({"param": "ksp", "from": ksp, "to": new_ksp,
                            "why": f"平均速度漂移 {m['drift']}，引入/加大速度环消漂移"})
            suggest.append({"param": "ksi", "from": cur.get("ksi", 0),
                            "to": round(new_ksp / KSI_RATIO, 5),
                            "why": "按 Ksi=Ksp/200 配套设定"})
        else:
            notes.append("速度漂移也小，可认为整定基本到位。")
    else:
        notes.append(f"偏软/回复不够利落(rms={m['rms_err']}°)。")
        suggest.append({"param": "kp", "from": kp, "to": round(max(kp, DEFAULT_CFG['kp_seed']) * 1.2, 2),
                        "why": "适当加大 Kp 增强回复"})

    text = " ".join(notes) or "无明显问题。"
    return {"metrics": m, "falls": falls, "suggest": suggest, "text": text}


def analyze_csv(path, out_limit=1000):
    """读 logger 写的 telemetry.csv 做离线分析。"""
    recs = []
    with open(path, "r", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            try:
                recs.append({k: float(row[k]) for k in
                             ("pitch", "err", "w", "out", "v", "kp", "kd", "ksp", "ksi")}
                            | {"st": int(float(row["st"]))})
            except (KeyError, ValueError):
                continue
    if not recs:
        return {"error": f"{path} 无有效遥测"}
    return analyze_records(recs, out_limit)


class AutoTuner:
    def __init__(self, send, notify, cfg=None):
        """send: async fn(line)->None 下发命令; notify: fn(dict) 推事件给 UI/日志。"""
        self._send = send
        self._notify = notify
        self.cfg = dict(DEFAULT_CFG)
        if cfg:
            self.cfg.update(cfg)
        self.mode = "offline"          # offline / online
        self.armed = False             # 在线闭环前必须 arm（人已架空/扶车）
        self.running = False
        self.stage = IDLE
        self.msg = "未启动"
        self.last_tm = None
        self._win = []                 # [(t, err, w, out, v)]
        self._falls = []               # 跌倒时间戳
        self._prev_st = None
        self._last_step_t = 0.0
        self._out_limit = 1000

    # ---------- 遥测输入（同步，主循环里调用）----------
    def on_telemetry(self, tm):
        self.last_tm = tm
        now = time.time()
        self._win.append((now, tm.err, tm.w, tm.out, tm.v))
        # 只保留最近 settle_s*2 秒，避免无限增长
        horizon = max(self.cfg["settle_s"] * 2, self.cfg["fall_window_s"]) + 1
        cutoff = now - horizon
        while self._win and self._win[0][0] < cutoff:
            self._win.pop(0)
        # 跌倒上升沿
        if tm.st == 1 and self._prev_st != 1:
            self._falls.append(now)
        self._prev_st = tm.st
        self._falls = [t for t in self._falls if t > now - self.cfg["fall_window_s"]]

    def _window_metrics(self, secs):
        now = time.time()
        seg = [r for r in self._win if r[0] >= now - secs]
        if not seg:
            return None
        return _metrics([r[1] for r in seg], [r[2] for r in seg],
                        [r[3] for r in seg], [r[4] for r in seg], self._out_limit)

    def status(self):
        p = {}
        if self.last_tm:
            p = {"kp": self.last_tm.kp, "kd": self.last_tm.kd,
                 "ksp": self.last_tm.ksp, "ksi": self.last_tm.ksi}
        return {"mode": self.mode, "armed": self.armed, "running": self.running,
                "stage": self.stage, "msg": self.msg, "params": p,
                "metrics": self._window_metrics(self.cfg["settle_s"]) or {},
                "recent_falls": len(self._falls)}

    # ---------- UI 命令（异步）----------
    async def handle(self, m: dict):
        act = m.get("action")
        if act == "mode":
            self.mode = "online" if m.get("mode") == "online" else "offline"
            self._emit(f"模式={self.mode}")
        elif act == "config":
            self.cfg.update(m.get("cfg", {}))
            self._emit("参数边界已更新")
        elif act == "arm":
            self.armed = True
            self._emit("已布防：确认小车已架空/有人扶好，才可 start 在线闭环")
        elif act == "disarm":
            self.armed = False
            self.running = False
            self._emit("已撤防")
        elif act == "start":
            await self._start()
        elif act == "stop":
            self.running = False
            self.stage = IDLE
            self._emit("已手动停止调参（未急停电机）")
        elif act == "analyze":
            await self._analyze(m.get("path"))

    async def _start(self):
        if self.mode != "online":
            self._emit("当前是 offline 模式：请用 analyze 做离线建议；或先切 online")
            return
        if not self.armed:
            self._emit("拒绝：请先 arm（并确认小车已架空/扶稳）")
            return
        self.running = True
        self.stage = KP
        self._last_step_t = time.time()
        # 播种起点（若当前为 0），并保证从已知安全的小值开始
        tm = self.last_tm
        kp = max(tm.kp if tm else 0, self.cfg["kp_seed"])
        kd = max(tm.kd if tm else 0, self.cfg["kd_seed"])
        await self._set("kp", round(kp, 2))
        await self._set("kd", round(kd, 3))
        self._emit("在线闭环开始：Stage KP。随时可急停(stop)。")

    async def _analyze(self, path):
        if path:
            res = analyze_csv(path, self._out_limit)
        else:
            # 分析实时窗口
            seg = self._win
            if not seg:
                self._emit("暂无遥测可分析")
                return
            tm = self.last_tm
            recs = [{"err": r[1], "w": r[2], "out": r[3], "v": r[4], "st": 0,
                     "pitch": 0, "kp": tm.kp, "kd": tm.kd, "ksp": tm.ksp, "ksi": tm.ksi}
                    for r in seg]
            res = analyze_records(recs, self._out_limit)
        self._notify({"kind": "analysis", "result": res})
        self._emit("离线分析完成：见建议")

    # ---------- 在线闭环主循环 ----------
    async def run(self):
        while True:
            await asyncio.sleep(0.2)
            if not self.running:
                continue
            # —— 安全第一：连摔即急停 ——
            if len(self._falls) >= self.cfg["max_falls"]:
                await self._abort(f"{self.cfg['fall_window_s']:.0f}s 内连摔 "
                                  f"{len(self._falls)} 次")
                continue
            # 每 settle_s 做一次决策
            if time.time() - self._last_step_t < self.cfg["settle_s"]:
                continue
            self._last_step_t = time.time()
            m = self._window_metrics(self.cfg["settle_s"])
            if not m or m["n"] < 5:
                continue
            await self._step(m)

    async def _step(self, m):
        tm = self.last_tm
        if tm is None:
            return
        c = self.cfg
        if self.stage == KP:
            if m["ptp_err"] >= c["osc_ptp_hi"] or m["sat"] > 0.5:
                new = self._clamp(tm.kp * c["step_dn"], c["kp_min"], c["kp_max"])
                await self._set("kp", round(new, 2))
                self._emit(f"KP: 峰峰{m['ptp_err']}°接近失稳→回退 Kp={new:.2f}，转 KD")
                self.stage = KD
            elif tm.kp >= c["kp_max"]:
                self._emit("KP: 已到上限，转 KD")
                self.stage = KD
            else:
                new = self._clamp(tm.kp * c["step_up"], c["kp_min"], c["kp_max"])
                await self._set("kp", round(new, 2))
                self._emit(f"KP: 加大 Kp={new:.2f} (rms={m['rms_err']} ptp={m['ptp_err']})")
        elif self.stage == KD:
            if m["ptp_err"] <= c["osc_ptp_ok"] and m["w_rms"] < 60:
                self._emit(f"KD: 已够稳(ptp={m['ptp_err']}°)，转 KSP")
                self.stage = KSP
            elif tm.kd >= c["kd_max"]:
                self._emit("KD: 已到上限，转 KSP")
                self.stage = KSP
            else:
                new = self._clamp(tm.kd * c["step_up"], c["kd_min"], c["kd_max"])
                await self._set("kd", round(new, 3))
                self._emit(f"KD: 加大 Kd={new:.3f} 压振荡 (ptp={m['ptp_err']} w={m['w_rms']})")
        elif self.stage == KSP:
            if m["drift"] <= c["drift_ok"]:
                self._emit(f"KSP: 漂移已小(drift={m['drift']})，完成整定")
                await self._finish()
            elif tm.ksp >= c["ksp_max"]:
                self._emit("KSP: 已到上限，完成整定")
                await self._finish()
            else:
                seed = tm.ksp if tm.ksp > 0 else c["ksp_seed"]
                new = self._clamp(seed * c["step_up"], c["ksp_min"], c["ksp_max"])
                await self._set("ksp", round(new, 4))
                await self._set("ksi", round(new / KSI_RATIO, 5))   # Ksi=Ksp/200
                self._emit(f"KSP: Ksp={new:.4f} Ksi={new/KSI_RATIO:.5f} 消漂移 (drift={m['drift']})")

    async def _finish(self):
        self.running = False
        self.stage = DONE
        tm = self.last_tm
        if tm:
            self._emit(f"整定完成：Kp={tm.kp:.2f} Kd={tm.kd:.3f} "
                       f"Ksp={tm.ksp:.4f} Ksi={tm.ksi:.5f}")

    async def _abort(self, reason):
        self.running = False
        self.armed = False
        self.stage = ABORTED
        await self._send("stop")              # 软急停：立即失能电机
        self._emit(f"!! 安全中止并急停：{reason}")

    # ---------- 工具 ----------
    async def _set(self, param, value):
        await self._send(f"{param} {value}")
        self._notify({"kind": "param", "param": param, "value": value})

    def _emit(self, msg):
        self.msg = msg
        self._notify({"kind": "msg", "text": msg, "stage": self.stage})

    @staticmethod
    def _clamp(x, lo, hi):
        return max(lo, min(hi, x))
