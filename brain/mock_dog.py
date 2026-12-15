"""模拟小狗: 实现和真固件相同的 WebSocket 协议, 没有硬件也能测试大脑.

    python mock_dog.py                # 连接 ws://127.0.0.1:8765/dog
    MOCK_DIST=90 python mock_dog.py   # 模拟前方有障碍物 (9 cm)
"""
from __future__ import annotations

import asyncio
import io
import json
import os
import struct
import time

from websockets.asyncio.client import connect
from websockets.exceptions import ConnectionClosed

POSES = {"stand", "sit", "lie", "bow"}
TRICKS = {"wag_tail": 2.0, "nod": 1.6, "shake_head": 1.6, "shake_paw": 3.8, "stretch": 2.8, "dance": 4.0}
TRICK_END_POSE = {"shake_paw": "sit", "stretch": "stand", "dance": "stand"}
PERIOD = {0: 0.8, 1: 0.6, 2: 0.45}


def fake_jpeg(text: str) -> bytes:
    try:
        from PIL import Image, ImageDraw
        img = Image.new("RGB", (640, 480), (200, 220, 235))
        d = ImageDraw.Draw(img)
        d.rectangle([0, 330, 640, 480], fill=(150, 110, 80))          # 地板
        d.rectangle([380, 180, 560, 360], fill=(230, 80, 60))         # 一个红色盒子
        d.ellipse([120, 270, 220, 370], fill=(250, 210, 40))          # 一个黄色球
        d.text((10, 10), text, fill=(0, 0, 0))
        buf = io.BytesIO()
        img.save(buf, "JPEG", quality=80)
        return buf.getvalue()
    except ImportError:
        # 1x1 灰色 JPEG
        return bytes.fromhex(
            "ffd8ffe000104a46494600010100000100010000ffdb004300080606070605080707070909080a0c140d0c0b0b0c1912130f141d1a1f1e1d1a1c1c20242e2720222c231c1c2837292c30313434341f27393d38323c2e333432ffc0000b080001000101011100ffc4001f0000010501010101010100000000000000000102030405060708090a0bffc400b5100002010303020403050504040000017d01020300041105122131410613516107227114328191a1082342b1c11552d1f02433627282090a161718191a25262728292a3435363738393a434445464748494a535455565758595a636465666768696a737475767778797a838485868788898a92939495969798999aa2a3a4a5a6a7a8a9aab2b3b4b5b6b7b8b9bac2c3c4c5c6c7c8c9cad2d3d4d5d6d7d8d9dae1e2e3e4e5e6e7e8e9eaf1f2f3f4f5f6f7f8f9faffda0008010100003f00fbd3ffd9")


class MockDog:
    def __init__(self, url: str, name: str = "豆豆", verbose: bool = True):
        self.url, self.name, self.verbose = url, name, verbose
        self.pose, self.action, self.busy, self.torque = "lie", "idle", False, False
        self.dist = int(os.environ.get("MOCK_DIST", "800"))
        self.bat = float(os.environ.get("MOCK_BAT", "7.8"))
        self.task: asyncio.Task | None = None
        self.audio_bytes = 0
        self.log: list[str] = []   # 测试用: 记录执行过的动作
        self.pings: list[float] = []  # 测试用: 收到心跳的时间
        self.ws = None

    def say(self, *a):
        if self.verbose:
            print("   🐶 [模拟小狗]", *a, flush=True)

    async def run(self, stop_after: float | None = None):
        async with connect(self.url, max_size=4 * 1024 * 1024) as ws:
            self.ws = ws
            await self.send({"t": "hello", "fw": "mock", "name": self.name,
                             "tricks": ",".join(TRICKS), "poses": "stand,sit,lie,bow"})
            st = asyncio.create_task(self.state_loop())
            t0 = time.time()
            try:
                async for msg in ws:
                    if isinstance(msg, bytes):
                        if msg[:1] == b"\x03":
                            self.audio_bytes += len(msg) - 1
                        continue
                    await self.on_cmd(json.loads(msg))
                    if stop_after and time.time() - t0 > stop_after:
                        break
            finally:
                st.cancel()
                if self.task and not self.task.done():
                    self.task.cancel()   # 断线后不再执行 (真固件靠 3 s 心跳超时停下)

    async def send(self, obj):
        try:
            await self.ws.send(json.dumps(obj, ensure_ascii=False))
        except ConnectionClosed:
            pass  # 已断开: 丢弃

    async def state_loop(self):
        while True:
            await self.send({"t": "state", "pose": self.pose, "action": self.action, "busy": self.busy,
                             "torque": self.torque, "fallen": False, "bat": self.bat, "pitch": 0.5, "roll": -0.3,
                             "dist": self.dist, "touch": False, "speaking": False})
            await asyncio.sleep(0.2)

    async def event(self, e: str, msg: str = ""):
        """测试用: 模拟固件主动上报的事件 (fall / low_battery / obstacle / touch / heartbeat_lost)"""
        await self.send({"t": "event", "e": e, "id": 0, "msg": msg})

    async def finish(self, aid, ok=True, msg=""):
        self.busy, self.action = False, "idle"
        await self.send({"t": "done", "id": aid, "ok": ok, "msg": msg})

    async def do_action(self, m):
        try:
            await self._do_action(m)
        except asyncio.CancelledError:  # 被 stop 或新动作打断: 和真固件一样回 done ok=false
            await self.finish(m.get("id", 0), False, "stopped")

    async def _do_action(self, m):
        aid, typ = m.get("id", 0), m.get("type")
        self.busy, self.torque = True, True
        if typ == "pose":
            name = m.get("name")
            if name not in POSES:
                return await self.finish(aid, False, "unknown pose")
            self.action = name
            self.say(f"姿态 -> {name}")
            await asyncio.sleep(0.6)
            self.pose = name
            self.log.append(f"pose:{name}")
            return await self.finish(aid)
        if typ == "walk":
            d, steps, speed = m.get("dir", "forward"), int(m.get("steps", 2)), int(m.get("speed", 1))
            if self.bat < 6.4:
                return await self.finish(aid, False, "battery low")
            if d == "forward" and 0 < self.dist < 120:
                return await self.finish(aid, False, "obstacle ahead")
            if self.pose != "stand":
                self.say("先站起来")
                await asyncio.sleep(0.6)
                self.pose = "stand"
            self.action = "walk"
            self.say(f"走路 {d} x{steps} 步 (速度 {speed})")
            await asyncio.sleep(min(steps * PERIOD.get(speed, 0.6), 3.0))  # 模拟时缩短等待
            self.log.append(f"walk:{d}:{steps}")
            return await self.finish(aid)
        if typ == "trick":
            name = m.get("name")
            if name not in TRICKS:
                return await self.finish(aid, False, "unknown trick")
            self.action = name
            self.say(f"表演 {name}")
            await asyncio.sleep(min(TRICKS[name], 2.0))
            self.pose = TRICK_END_POSE.get(name, self.pose)
            self.log.append(f"trick:{name}")
            return await self.finish(aid)
        if typ == "head":
            self.say(f"转头 pan={m.get('pan')} tilt={m.get('tilt')}")
            self.log.append("head")
            return await self.finish(aid)
        return await self.finish(aid, False, "unknown")

    async def on_cmd(self, m):
        cmd = m.get("cmd")
        if cmd == "ping":
            self.pings.append(time.time())
            return
        if cmd == "act":
            if self.task and not self.task.done():
                self.task.cancel()
            self.task = asyncio.create_task(self.do_action(m))
        elif cmd == "stop":
            self.say("停!")
            self.log.append("stop")
            if self.task and not self.task.done():
                self.task.cancel()
        elif cmd == "snap":
            self.say("拍照")
            self.log.append("snap")
            jpg = fake_jpeg("MOCK CAMERA")
            await self.ws.send(b"\x02" + struct.pack("<I", m.get("id", 1)) + jpg)
        elif cmd == "face":
            self.say(f"表情 {m.get('expr')}")
        elif cmd in ("mic", "torque", "balance", "calib", "calib_save", "servo_raw"):
            self.say(f"{cmd} {m}")


if __name__ == "__main__":
    asyncio.run(MockDog("ws://127.0.0.1:8765/dog").run())
