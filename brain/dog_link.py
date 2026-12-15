"""电脑 <-> 小狗 的 WebSocket 连接 (电脑是服务端, 狗连上来)

协议见 firmware/src/main.cpp 顶部注释.
"""
from __future__ import annotations

import asyncio
import json
import logging
import struct
import time
from dataclasses import dataclass, field
from typing import Any, Optional

from websockets.asyncio.server import ServerConnection, serve
from websockets.exceptions import ConnectionClosed

log = logging.getLogger("dog")


@dataclass
class DogState:
    connected: bool = False
    name: str = "豆豆"
    fw: str = ""
    pose: str = "unknown"
    action: str = "idle"
    busy: bool = False
    torque: bool = False
    fallen: bool = False
    bat: float = 0.0
    pitch: float = 0.0
    roll: float = 0.0
    dist: int = -1
    touch: bool = False
    speaking: bool = False
    tricks: list[str] = field(default_factory=list)
    last_update: float = 0.0

    def summary(self) -> dict[str, Any]:
        return {
            "connected": self.connected, "pose": self.pose, "current_action": self.action,
            "battery_volts": self.bat,
            "battery_percent": max(0, min(100, round((self.bat - 6.4) / (8.4 - 6.4) * 100))) if self.bat > 3 else None,
            "front_distance_mm": self.dist if self.dist > 0 else None,
            "pitch_deg": self.pitch, "roll_deg": self.roll,
            "motors_on": self.torque, "fallen": self.fallen,
        }


class DogLink:
    """管理与小狗的连接. 所有方法都是 async, 在同一个事件循环里使用."""

    def __init__(self, host: str = "0.0.0.0", port: int = 8765):
        self.host, self.port = host, port
        self.state = DogState()
        self.mic_queue: asyncio.Queue[bytes] = asyncio.Queue(maxsize=400)   # PCM16 16k
        self.events: asyncio.Queue[dict] = asyncio.Queue()
        self._ws: Optional[ServerConnection] = None
        self._next_id = 1
        self._pending: dict[int, asyncio.Future] = {}
        self._snaps: dict[int, asyncio.Future] = {}
        self._connected_evt = asyncio.Event()
        self._server = None
        self._hb_task: Optional[asyncio.Task] = None

    # ------------------------------------------------------------------ server
    async def start(self):
        self._server = await serve(self._handler, self.host, self.port, max_size=4 * 1024 * 1024,
                                   ping_interval=10, ping_timeout=10)
        self._hb_task = asyncio.create_task(self._heartbeat())
        log.info("等待小狗连接 ws://%s:%d/dog", self.host, self.port)

    async def wait_connected(self, timeout: Optional[float] = None):
        await asyncio.wait_for(self._connected_evt.wait(), timeout)

    async def _handler(self, ws: ServerConnection):
        if ws.request is not None and ws.request.path != "/dog":
            await ws.close(code=1008, reason="unknown path")
            return
        if self._ws is not None:
            log.warning("新的小狗连接, 替换旧连接")
            await self._ws.close()
        self._ws = ws
        self.state.connected = True
        self._connected_evt.set()
        log.info("小狗已连接: %s", ws.remote_address)
        try:
            async for msg in ws:
                if isinstance(msg, bytes):
                    self._on_binary(msg)
                else:
                    self._on_text(msg)
        except ConnectionClosed:
            pass
        finally:
            if self._ws is ws:
                self._ws = None
                self.state.connected = False
                self._connected_evt.clear()
                for fut in list(self._pending.values()) + list(self._snaps.values()):
                    if not fut.done():
                        fut.set_exception(ConnectionError("dog disconnected"))
                self._pending.clear()
                self._snaps.clear()
                log.warning("小狗断开连接")
                await self.events.put({"t": "event", "e": "disconnected"})

    def _on_text(self, txt: str):
        try:
            m = json.loads(txt)
        except json.JSONDecodeError:
            return
        t = m.get("t")
        if t == "state":
            s = self.state
            for k in ("pose", "action", "busy", "torque", "fallen", "bat", "pitch", "roll", "dist", "touch", "speaking"):
                if k in m:
                    setattr(s, k, m[k])
            s.last_update = time.time()
        elif t == "hello":
            self.state.name = m.get("name", self.state.name)
            self.state.fw = m.get("fw", "")
            self.state.tricks = [x for x in m.get("tricks", "").split(",") if x]
            log.info("小狗 %s 固件 %s", self.state.name, self.state.fw)
        elif t == "done":
            fut = self._pending.pop(int(m.get("id", 0)), None) or self._snaps.pop(int(m.get("id", 0)), None)
            if fut and not fut.done():
                fut.set_result(m)
        elif t == "event":
            log.info("事件: %s %s", m.get("e"), m.get("msg", ""))
            self.events.put_nowait(m)

    def _on_binary(self, b: bytes):
        if not b:
            return
        kind = b[0]
        if kind == 0x01:
            try:
                self.mic_queue.put_nowait(b[1:])
            except asyncio.QueueFull:
                pass  # 处理不过来就丢
        elif kind == 0x02 and len(b) > 5:
            (sid,) = struct.unpack("<I", b[1:5])
            fut = self._snaps.pop(sid, None)
            if fut and not fut.done():
                fut.set_result(b[5:])

    async def _heartbeat(self):
        """每秒一次心跳. 固件 3 s 收不到任何消息就停止走路, 所以这个任务绝不能因为一次发送失败而退出."""
        while True:
            await asyncio.sleep(1.0)
            if self._ws is not None:
                try:
                    await self.send({"cmd": "ping"})
                except ConnectionError:
                    pass  # 刚好断开: 等重连后继续

    # ------------------------------------------------------------------ API
    async def send(self, obj: dict):
        ws = self._ws
        if ws is None:
            raise ConnectionError("小狗没有连接")
        try:
            await ws.send(json.dumps(obj, ensure_ascii=False))
        except ConnectionClosed as e:
            raise ConnectionError("小狗连接断开") from e

    def _new_id(self) -> int:
        i = self._next_id
        self._next_id += 1
        return i

    async def act(self, type_: str, timeout: float = 30.0, **params) -> dict:
        """执行动作并等待完成. 返回 {"ok": bool, "msg": str}"""
        aid = self._new_id()
        fut = asyncio.get_running_loop().create_future()
        self._pending[aid] = fut
        try:
            await self.send({"cmd": "act", "id": aid, "type": type_, **params})
        except ConnectionError:
            self._pending.pop(aid, None)
            raise
        try:
            return await asyncio.wait_for(fut, timeout)
        except asyncio.TimeoutError:
            self._pending.pop(aid, None)
            return {"ok": False, "msg": "timeout"}

    async def stop(self):
        if self._ws is not None:
            await self.send({"cmd": "stop"})

    async def snap(self, timeout: float = 5.0) -> bytes:
        sid = self._new_id()
        fut = asyncio.get_running_loop().create_future()
        self._snaps[sid] = fut
        await self.send({"cmd": "snap", "id": sid})
        res = await asyncio.wait_for(fut, timeout)
        if isinstance(res, dict):  # done ok=false
            raise RuntimeError(res.get("msg", "camera failed"))
        return res

    async def face(self, expr: str):
        if self._ws is not None:
            await self.send({"cmd": "face", "expr": expr})

    async def mic(self, on: bool):
        await self.send({"cmd": "mic", "on": on})

    async def play_pcm(self, pcm16: bytes, chunk: int = 8192, max_ahead_s: float = 12.0):
        """把 16kHz 单声道 PCM16 发给小狗扬声器.
        狗端只有 20 s 缓冲, 满了会丢; 所以最多领先实际播放 max_ahead_s 秒, 再多就按播放速度慢慢发."""
        t0 = time.monotonic()
        sent_s = 0.0
        for i in range(0, len(pcm16), chunk):
            ws = self._ws
            if ws is None:
                return
            part = pcm16[i:i + chunk]
            if len(part) % 2:
                part = part[:-1]
            ahead = sent_s - (time.monotonic() - t0)
            if ahead > max_ahead_s:
                await asyncio.sleep(ahead - max_ahead_s)
            try:
                await ws.send(b"\x03" + part)
            except ConnectionClosed:
                return
            sent_s += len(part) / 2 / 16000

    async def raw(self, obj: dict):
        await self.send(obj)
