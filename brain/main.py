"""豆豆机器小狗 —— 电脑端大脑

    python main.py                 # 语音 + 键盘, 等真小狗连上来
    python main.py --mock          # 同时启动一只模拟小狗 (不需要硬件)
    python main.py --text          # 只用键盘打字下指令
    python main.py --no-llm        # 不调用 Claude, 只认本地口令 (停/坐下/站起来/趴下/握手/摇尾巴/往前走N步/后退/左转/右转/转圈/叫)

需要: ANTHROPIC_API_KEY (或 `ant auth login`), ffmpeg; 语音模式还需要 faster-whisper.
"""
from __future__ import annotations

import argparse
import asyncio
import logging
import sys
import time

from brain import Brain, normalize
from dog_link import DogLink
from voice import Ears, Mouth

STOP_WORDS = {"停", "停下", "停止", "别动", "站住", "不许动", "stop"}
# 语音识别常把"停"听成这些. 整句只有这些音时也当作"停": 多停一次没有坏处, 漏掉一次"停"才危险.
# (实测 Whisper base: 单字"停" 8 次里 0 次识别对, 多数听成"请")
STOP_SOUNDALIKES = {"请", "挺", "听", "亭", "婷", "廷", "庭", "请下", "挺下", "听下", "亭下", "停停",
                    "停一下", "请停", "请停下", "别懂", "别冻", "憋动", "不需动", "不许冻"}


def is_stop(text: str, dog_name: str) -> bool:
    n = normalize(text, dog_name)
    return n in STOP_WORDS or n in STOP_SOUNDALIKES or any(w in n for w in ("停下", "别动", "不许动"))
ATTENTION_S = 20.0   # 叫过名字/摸过头之后 20 秒内不用再叫名字


class App:
    def __init__(self, args):
        self.args = args
        self.dog = DogLink(port=args.port)
        self.mouth = Mouth()
        self.brain = Brain(self.dog, self.mouth, dog_name=args.name, effort=args.effort, on_say=self._print_say)
        self.queue: asyncio.Queue[str] = asyncio.Queue()
        self.current: asyncio.Task | None = None
        self.attention_until = 0.0

    async def _print_say(self, text: str):
        print(f"🐶 {self.args.name}: {text}", flush=True)

    # ------------------------------------------------------------- 输入
    async def submit(self, text: str, from_voice: bool):
        text = text.strip()
        if not text:
            return
        if is_stop(text, self.args.name):
            # 停: 最高优先级, 打断一切
            print("🛑 停!", flush=True)
            await self.dog.stop()
            while not self.queue.empty():
                self.queue.get_nowait()
            if self.current and not self.current.done():
                self.current.cancel()
            self.brain.notes.append("主人说了'停'，你立刻停下了。")
            return
        if from_voice:
            if self.args.name in text:
                self.attention_until = time.time() + ATTENTION_S
            elif time.time() > self.attention_until:
                logging.info("(没叫名字, 忽略) %s", text)
                return
            self.attention_until = time.time() + ATTENTION_S
        await self.queue.put(text)

    async def worker(self):
        while True:
            text = await self.queue.get()
            print(f"👤 主人: {text}", flush=True)
            if await self.brain.try_local(text):
                continue
            if self.args.no_llm:
                print("   (--no-llm 模式只认: 停 / 坐下 / 站起来 / 趴下 / 握手 / 摇尾巴 / 往前走N步 / 后退N步 / 左转 / 右转 / 转圈 / 叫一声)")
                continue
            self.current = asyncio.create_task(self.brain.handle(text))
            try:
                await self.current
            except asyncio.CancelledError:
                print("   (任务被打断)", flush=True)
            except Exception:
                logging.exception("处理指令出错")

    async def keyboard(self):
        loop = asyncio.get_running_loop()
        while True:
            line = await loop.run_in_executor(None, sys.stdin.readline)
            if not line:
                await asyncio.sleep(3600)
                continue
            await self.submit(line, from_voice=False)

    async def voice(self):
        ears = Ears(self.dog.mic_queue, whisper_model=self.args.whisper, dog_name=self.args.name,
                    on_speech_start=lambda: self.dog.face("listening"))
        async for audio in ears.utterances():
            if self.dog.state.speaking:
                continue
            text = await ears.transcribe(audio)
            logging.info("听到: %s", text)
            if text:
                await self.submit(text, from_voice=True)
            else:
                await self.dog.face("normal")

    async def events(self):
        while True:
            e = await self.dog.events.get()
            kind = e.get("e")
            if kind == "touch":
                self.attention_until = time.time() + ATTENTION_S
            elif kind == "fall":
                await self._speak_now("哎呀，我摔倒了，快扶我起来。")
            elif kind == "low_battery":
                await self._speak_now("我没电了，要充电啦。")
            elif kind == "obstacle":
                await self.dog.face("surprised")
            elif kind == "disconnected":
                print("⚠️  小狗断开了, 等待重连 ...", flush=True)
                await self.dog.wait_connected()
                print("✅ 小狗重新连上了", flush=True)
                if not self.args.text:
                    await self.dog.mic(True)

    async def _speak_now(self, text: str):
        print(f"🐶 {self.args.name}: {text}", flush=True)
        pcm = await self.mouth.tts(text)
        if pcm:
            await self.dog.play_pcm(pcm)

    # ------------------------------------------------------------- main
    async def run(self):
        await self.dog.start()
        tasks = []
        if self.args.mock:
            from mock_dog import MockDog
            tasks.append(asyncio.create_task(MockDog(f"ws://127.0.0.1:{self.args.port}/dog", self.args.name).run()))
        print(f"等待 {self.args.name} 连接 (端口 {self.args.port}) ...", flush=True)
        await self.dog.wait_connected()
        await asyncio.sleep(0.3)
        print(f"✅ {self.args.name} 已连接. 直接打字下指令" + ("" if self.args.text else f", 或者对它说话 (先叫'{self.args.name}')"),
              flush=True)
        tasks += [asyncio.create_task(self.worker()), asyncio.create_task(self.keyboard()),
                  asyncio.create_task(self.events())]
        if not self.args.text:
            await self.dog.mic(True)
            tasks.append(asyncio.create_task(self.voice()))
        await asyncio.gather(*tasks)


def main():
    ap = argparse.ArgumentParser(description="豆豆机器小狗 - 电脑端大脑")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--name", default="豆豆")
    ap.add_argument("--mock", action="store_true", help="启动模拟小狗")
    ap.add_argument("--text", action="store_true", help="只用键盘, 不开麦克风")
    ap.add_argument("--no-llm", action="store_true", help="不调用 Claude")
    ap.add_argument("--effort", default="low", choices=["low", "medium", "high"],
                    help="Claude 思考力度: low 最快 (默认), 复杂任务可用 medium")
    ap.add_argument("--whisper", default="small", help="Whisper 模型: tiny/base/small/medium")
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args()
    logging.basicConfig(level=logging.INFO if args.verbose else logging.WARNING,
                        format="%(asctime)s %(name)s %(message)s", datefmt="%H:%M:%S")
    try:
        asyncio.run(App(args).run())
    except KeyboardInterrupt:
        print("\n再见!")


if __name__ == "__main__":
    main()
