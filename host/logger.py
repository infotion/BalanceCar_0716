"""
会话日志 —— 把调试过程真正落盘，不用再从串口窗口复制。

  每次 start() 建一个目录 logs/<时间戳>/，写三份文件：
    · telemetry.csv  每条遥测一行（host_ms + 全部字段），可直接用 Excel/pandas 画图
    · session.log    收发的文本(命令 tx / 回显与设备日志 rx / 系统事件 / autotune 决策)
    · meta.json      本次会话的元信息(开始时间、设备名等)
"""
from __future__ import annotations
import os
import csv
import json
import time
import datetime

from protocol import TELE_FIELDS, Telemetry


class SessionLogger:
    def __init__(self, base_dir: str):
        self.base_dir = base_dir
        self.session_dir: str | None = None
        self.active = False
        self.tele_count = 0
        self._tele_fp = None
        self._tele_writer = None
        self._raw_fp = None

    def start(self, meta: dict | None = None) -> str:
        os.makedirs(self.base_dir, exist_ok=True)
        ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        self.session_dir = os.path.join(self.base_dir, ts)
        os.makedirs(self.session_dir, exist_ok=True)

        self._tele_fp = open(os.path.join(self.session_dir, "telemetry.csv"),
                             "w", newline="", encoding="utf-8")
        self._tele_writer = csv.writer(self._tele_fp)
        self._tele_writer.writerow(["host_ms"] + TELE_FIELDS)

        self._raw_fp = open(os.path.join(self.session_dir, "session.log"),
                            "w", encoding="utf-8")

        with open(os.path.join(self.session_dir, "meta.json"), "w", encoding="utf-8") as f:
            json.dump({"started": ts, **(meta or {})}, f, ensure_ascii=False, indent=2)

        self.active = True
        self.tele_count = 0
        self.log_raw("sys", f"=== session start {ts} ===")
        return self.session_dir

    def log_telemetry(self, tm: Telemetry):
        if not self.active or not self._tele_writer:
            return
        host_ms = int(time.time() * 1000)
        self._tele_writer.writerow([host_ms] + [getattr(tm, f) for f in TELE_FIELDS])
        self.tele_count += 1
        if self.tele_count % 20 == 0:      # 每 ~1s flush 一次，掉电也少丢
            self._tele_fp.flush()

    def log_raw(self, direction: str, text: str):
        """direction: tx / tx-auto / rx / sys / auto"""
        if not self.active or not self._raw_fp:
            return
        ts = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]
        self._raw_fp.write(f"{ts} {direction:>7} {text}\n")
        self._raw_fp.flush()

    def stop(self):
        if self.active:
            self.log_raw("sys", "=== session stop ===")
        self.active = False
        for fp in (self._tele_fp, self._raw_fp):
            try:
                if fp:
                    fp.close()
            except Exception:
                pass
        self._tele_fp = self._raw_fp = self._tele_writer = None
