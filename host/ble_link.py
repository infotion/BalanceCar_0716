"""
BLE 传输层（bleak）—— 连接小车的 Nordic UART 服务(NUS)。

  · 按设备名 "BalanceCar"（或 NUS 服务 UUID）扫描并连接；
  · 订阅 TX(notify)，把收到的字节按行拆好回调 on_line(str)；
  · send(line) 写 RX(write) 把命令发给小车；
  · 断开自动重连，直到 stop()。

只做"搬运字节+拆行"，不认识业务协议（解析在 protocol.py）。
"""
from __future__ import annotations
import asyncio
import logging

from bleak import BleakClient, BleakScanner

log = logging.getLogger("ble")

# Nordic UART Service，与固件 ble_link.c 的 UUID 一致
NUS_SVC = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
NUS_RX  = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"   # write:  PC -> 小车
NUS_TX  = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"   # notify: 小车 -> PC


class BleLink:
    def __init__(self, name="BalanceCar", on_line=None, on_state=None):
        self.name = name
        self.on_line = on_line       # 回调(str)：收到的每一行文本
        self.on_state = on_state     # 回调(bool)：连接状态变化
        self._client: BleakClient | None = None
        self._rx_buf = ""
        self._connected = False
        self._stop = False
        self._send_lock = asyncio.Lock()

    # ---------- 对外接口 ----------
    def connected(self) -> bool:
        return self._connected

    def stop(self):
        self._stop = True

    async def send(self, line: str) -> bool:
        """发送一行命令（自动补换行）。未连接则返回 False。"""
        if not self._client or not self._connected:
            return False
        if not line.endswith("\n"):
            line += "\n"
        async with self._send_lock:
            try:
                await self._client.write_gatt_char(NUS_RX, line.encode("utf-8"), response=False)
                return True
            except Exception as e:               # noqa: BLE001
                log.warning("发送失败: %s", e)
                return False

    async def run(self):
        """连接循环：扫描→连接→服务，断开后自动重连，直到 stop()。"""
        while not self._stop:
            dev = await self._find()
            if not dev:
                log.info("未找到 %s，2s 后重试…", self.name)
                await asyncio.sleep(2)
                continue
            try:
                await self._serve(dev)
            except Exception as e:               # noqa: BLE001
                log.warning("连接中断: %s", e)
                self._set_state(False)
                await asyncio.sleep(2)

    # ---------- 内部 ----------
    async def _find(self):
        try:
            dev = await BleakScanner.find_device_by_name(self.name, timeout=8.0)
            if dev:
                return dev
            # 退路：按 NUS 服务 UUID 找（名字被系统改过时）
            return await BleakScanner.find_device_by_filter(
                lambda d, ad: NUS_SVC in [u.lower() for u in (ad.service_uuids or [])],
                timeout=8.0,
            )
        except Exception as e:                   # noqa: BLE001
            log.warning("扫描失败: %s", e)
            return None

    async def _serve(self, dev):
        def _on_disconnect(_c):
            self._set_state(False)

        async with BleakClient(dev, disconnected_callback=_on_disconnect) as client:
            self._client = client
            self._rx_buf = ""
            await client.start_notify(NUS_TX, self._on_notify)
            self._set_state(True)
            log.info("已连接 %s", getattr(dev, "address", dev))
            # 保活直到断开或 stop
            while not self._stop and client.is_connected:
                await asyncio.sleep(0.3)
            try:
                await client.stop_notify(NUS_TX)
            except Exception:
                pass
        self._client = None
        self._set_state(False)

    def _on_notify(self, _char, data: bytearray):
        try:
            text = bytes(data).decode("utf-8", errors="replace")
        except Exception:
            return
        self._rx_buf += text
        # 按 '\n' 拆完整行；不完整的尾巴留在缓冲里等下次
        while "\n" in self._rx_buf:
            line, self._rx_buf = self._rx_buf.split("\n", 1)
            line = line.rstrip("\r")
            if line and self.on_line:
                self.on_line(line)

    def _set_state(self, connected: bool):
        if connected != self._connected:
            self._connected = connected
            if self.on_state:
                self.on_state(connected)
