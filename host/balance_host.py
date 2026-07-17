"""
平衡车 BLE 上位机 —— 入口

一个 asyncio 事件循环里同时跑：
  · BleLink   —— 连小车、收发 NUS
  · aiohttp   —— 提供网页仪表盘(/) 与 WebSocket(/ws)
  · SessionLogger —— 全程日志自动落盘

运行：
  pip install -r requirements.txt
  python balance_host.py            # 默认名 BalanceCar，端口 8080，自动开浏览器
  python balance_host.py --name BalanceCar --port 8080 --no-browser
"""
from __future__ import annotations
import os
import sys
import json
import asyncio
import logging
import argparse
import webbrowser

# 依赖装在本目录 libs/（pip --target 装的），把它加进 import 搜索路径。
# 这样即使系统没单独装/配置好 Python-pip，直接 `python balance_host.py` 也能跑。
_LIBS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "libs")
if os.path.isdir(_LIBS) and _LIBS not in sys.path:
    sys.path.insert(0, _LIBS)

from aiohttp import web, WSMsgType

from ble_link import BleLink
from protocol import parse_telemetry
from logger import SessionLogger

HERE = os.path.dirname(os.path.abspath(__file__))
WEB_DIR = os.path.join(HERE, "web")
LOG_DIR = os.path.join(HERE, "logs")

log = logging.getLogger("host")


class Hub:
    """把 BLE / 日志 / WebSocket 粘在一起。"""

    def __init__(self, name: str):
        self.name = name
        self.ws: set[web.WebSocketResponse] = set()
        self.out_q: asyncio.Queue = asyncio.Queue(maxsize=2000)
        self.logger = SessionLogger(LOG_DIR)
        self.ble = BleLink(name=name, on_line=self._on_line, on_state=self._on_state)
        self.logger.start(meta={"device": name})     # 一开机就落盘

    # ---------- BLE 回调（在事件循环线程内被调用）----------
    def _on_line(self, line: str):
        tm = parse_telemetry(line)
        if tm is not None:
            self.logger.log_telemetry(tm)
            self._enqueue({"type": "tele", "d": tm.as_dict()})
        else:
            self.logger.log_raw("rx", line)
            self._enqueue({"type": "text", "s": line})

    def _on_state(self, connected: bool):
        self.logger.log_raw("sys", f"BLE {'connected' if connected else 'disconnected'}")
        self._enqueue(self.status_msg())

    # ---------- 命令下发 ----------
    async def send_cmd(self, line: str, origin: str = "user") -> bool:
        ok = await self.ble.send(line)
        self.logger.log_raw("tx" if origin == "user" else "tx-auto", line)
        tail = "" if ok else "   [未连接]"
        self._enqueue({"type": "text", "s": f"> {line}{tail}"})
        return ok

    # ---------- WebSocket ----------
    def _enqueue(self, msg: dict):
        try:
            self.out_q.put_nowait(msg)
        except asyncio.QueueFull:
            pass

    def status_msg(self) -> dict:
        return {
            "type": "status",
            "connected": self.ble.connected(),
            "device": self.name,
            "logging": self.logger.active,
            "session": self.logger.session_dir,
            "tele_count": self.logger.tele_count,
        }

    async def broadcaster(self):
        async def status_ticker():
            while True:
                self._enqueue(self.status_msg())
                await asyncio.sleep(1.0)
        asyncio.create_task(status_ticker())

        while True:
            msg = await self.out_q.get()
            if not self.ws:
                continue
            data = json.dumps(msg, ensure_ascii=False)
            for w in list(self.ws):
                try:
                    await w.send_str(data)
                except Exception:
                    self.ws.discard(w)

    async def ws_handler(self, request: web.Request):
        ws = web.WebSocketResponse(heartbeat=20)
        await ws.prepare(request)
        self.ws.add(ws)
        try:
            await ws.send_str(json.dumps(self.status_msg(), ensure_ascii=False))
            async for msg in ws:
                if msg.type == WSMsgType.TEXT:
                    await self._on_ws_msg(msg.data)
                elif msg.type == WSMsgType.ERROR:
                    break
        finally:
            self.ws.discard(ws)
        return ws

    async def _on_ws_msg(self, data: str):
        try:
            m = json.loads(data)
        except Exception:
            return
        t = m.get("type")
        if t == "cmd":
            line = str(m.get("line", "")).strip()
            if line:
                await self.send_cmd(line)
        elif t == "log":
            act = m.get("action")
            if act == "start" and not self.logger.active:
                self.logger.start(meta={"device": self.name})
            elif act == "stop":
                self.logger.stop()
            elif act == "new":
                self.logger.stop()
                self.logger.start(meta={"device": self.name})
            self._enqueue(self.status_msg())

    async def index(self, request: web.Request):
        return web.FileResponse(os.path.join(WEB_DIR, "index.html"))


async def main_async(args):
    os.makedirs(LOG_DIR, exist_ok=True)
    hub = Hub(args.name)

    app = web.Application()
    app.router.add_get("/", hub.index)
    app.router.add_get("/ws", hub.ws_handler)

    runner = web.AppRunner(app)
    await runner.setup()
    site = web.TCPSite(runner, args.host, args.port)
    await site.start()

    url = f"http://127.0.0.1:{args.port}/"
    print(f"\n  平衡车上位机已启动 → {url}")
    print(f"  日志目录: {hub.logger.session_dir}")
    print("  (Ctrl+C 退出)\n")
    if not args.no_browser:
        try:
            webbrowser.open(url)
        except Exception:
            pass

    try:
        await asyncio.gather(hub.ble.run(), hub.broadcaster())
    finally:
        hub.logger.stop()


def main():
    ap = argparse.ArgumentParser(description="平衡车 BLE 上位机（网页仪表盘 + 日志 + 半自动调参）")
    ap.add_argument("--name", default="BalanceCar", help="小车 BLE 名（固件里是 BalanceCar）")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--no-browser", action="store_true", help="不自动打开浏览器")
    args = ap.parse_args()

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s: %(message)s")
    try:
        asyncio.run(main_async(args))
    except KeyboardInterrupt:
        print("\n退出。")


if __name__ == "__main__":
    main()
