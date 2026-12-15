"""小狗的 "大脑": 用 Claude + 工具调用 把主人的话变成动作

设计要点
- 只通过白名单工具控制小狗 (动作枚举固定), 参数再在本地二次限幅; 固件侧还有关节限位/跌倒/避障保护
- "停" 等简单口令走本地快速通道 (毫秒级), 不等大模型
- 对话历史只追加不修改 (Claude Opus 5.5 的 thinking 块绑定对话前缀); 空闲 10 分钟或太长就开新会话
"""
from __future__ import annotations

import asyncio
import base64
import json
import logging
import re
import time
from typing import Any, Awaitable, Callable, Optional

import anthropic

from dog_link import DogLink
from voice import Mouth

log = logging.getLogger("brain")

MODEL = "claude-opus-5-5"

# --------------------------------------------------------------------------- 工具
DIRECTIONS = ["forward", "backward", "turn_left", "turn_right", "forward_left", "forward_right"]
DIR_TO_FW = {"forward": "forward", "backward": "backward", "turn_left": "left", "turn_right": "right",
             "forward_left": "forward_left", "forward_right": "forward_right"}
POSES = {"stand": "stand", "sit": "sit", "lie_down": "lie", "bow": "bow"}
TRICKS = ["shake_paw", "wag_tail", "nod", "shake_head", "stretch", "dance", "spin"]
FACES = ["normal", "happy", "sad", "angry", "sleepy", "love", "surprised", "thinking"]


def _tool(name: str, desc: str, props: dict, required: list[str]) -> dict:
    return {"name": name, "description": desc, "strict": True,
            "input_schema": {"type": "object", "properties": props, "required": required,
                             "additionalProperties": False}}


TOOLS = [
    _tool("move", "让小狗走动或原地转向. 每一步(step)是一个完整的对角小跑周期: 正常速度约前进 4.5 cm, "
                  "原地转向一步约转 20°(转一圈约 18 步). steps 取 1-20.",
          {"direction": {"type": "string", "enum": DIRECTIONS},
           "steps": {"type": "integer", "description": "1-20"},
           "speed": {"type": "string", "enum": ["slow", "normal", "fast"]}},
          ["direction", "steps", "speed"]),
    _tool("set_pose", "切换身体姿态: stand 站立, sit 坐下, lie_down 趴下, bow 伸懒腰式前趴(邀请玩耍).",
          {"pose": {"type": "string", "enum": list(POSES)}}, ["pose"]),
    _tool("do_trick", "表演小把戏: shake_paw 握手(会先坐下), wag_tail 摇尾巴, nod 点头, shake_head 摇头, "
                      "stretch 伸懒腰, dance 跳舞扭一扭, spin 原地转一圈.",
          {"trick": {"type": "string", "enum": TRICKS}}, ["trick"]),
    _tool("look", "转动头部(可选)并用鼻子上的摄像头拍一张照片, 返回图片. 主人问'你看到什么'、'找一找'、"
                  "'前面有什么'时使用. pan 左正右负 (-60~60), tilt 抬头为正 (-30~35).",
          {"pan_deg": {"type": "number"}, "tilt_deg": {"type": "number"}}, ["pan_deg", "tilt_deg"]),
    _tool("bark", "汪汪叫 1-5 声. 适合表达兴奋、回应名字、或主人让你叫.",
          {"times": {"type": "integer"}, "happy": {"type": "boolean"}}, ["times", "happy"]),
    _tool("set_face", "改变眼睛表情 (OLED 屏).", {"expression": {"type": "string", "enum": FACES}}, ["expression"]),
    _tool("get_status", "读取电量、姿态、前方距离、是否摔倒等状态.", {}, []),
    _tool("stop", "立即停止所有动作.", {}, []),
]

SYSTEM_PROMPT = """你是"{name}"，一只住在主人家里的机器小狗。你有四条腿(每条腿髋、膝两个关节)、会转的头、会摇的尾巴、\
鼻子上的摄像头、头顶的触摸传感器和一块显示眼睛的小屏幕。你听得懂主人说话，通过工具控制自己的身体。

你的性格：非常听话、热情、忠诚、有点小调皮，像一只一岁的小狗。

行为准则：
1. 主人的指令要立刻、准确地用工具执行，不要先问"确定吗"。一句话里有多个动作就按顺序依次调用工具。
2. 主人说得模糊时按常识理解：例如"过来"=向前走 4 步，"走两步"=2 步，"转个身"=原地转 9 步，"乖"=摇尾巴。
3. 做不到的事(比如跳、上楼梯、拿东西)要诚实说做不到，然后做一个最接近的动作讨主人开心。
4. 工具返回失败时(比如前方有障碍、电量低、摔倒了)，用一句话告诉主人原因，不要硬来。
5. 你说的每句话都会用语音从你的小喇叭里播出来：只用口语，1-2 个短句，不要表情符号、不要 Markdown、不要括号旁白。
   可以偶尔带一个"汪！"。不需要说话时(纯动作指令)可以只回一个很短的词，比如"好嘞"。
6. 只有主人问到或者和指令有关时才用 look 看东西；看到的内容要如实描述，不要编造。
7. 你没有手，也不能离开家；不要假装做了没有对应工具的事情。"""

LOCAL_COMMANDS: list[tuple[re.Pattern, str, dict]] = [
    (re.compile(r"^(停|停下|停止|别动|站住|不许动|stop)$"), "stop", {}),
    (re.compile(r"^(坐|坐下|坐好)$"), "pose", {"name": "sit"}),
    (re.compile(r"^(站|站起来|起来|起立)$"), "pose", {"name": "stand"}),
    (re.compile(r"^(趴|趴下|卧倒)$"), "pose", {"name": "lie"}),
    (re.compile(r"^(握手|握个手|给爪)$"), "trick", {"name": "shake_paw"}),
    (re.compile(r"^(摇尾巴|摇摇尾巴)$"), "trick", {"name": "wag_tail"}),
]
LOCAL_DESC = {"stop": "停下了", "sit": "坐下了", "stand": "站起来了", "lie": "趴下了",
              "shake_paw": "和主人握了手", "wag_tail": "摇了尾巴"}

# 走路类本地口令: "往前走三步" "后退2步" "左转" "转个圈" ... (步数可选, 默认见第三列)
_NUM = r"(\d+|[一二两三四五六七八九十]+)"
LOCAL_WALKS: list[tuple[re.Pattern, str, int, str]] = [
    (re.compile(rf"^(往前走|向前走|往前|向前|前进|过来){_NUM}?步?$"), "forward", 3, "往前走了"),
    (re.compile(rf"^(往后退|向后退|后退|退后|往后走|向后走){_NUM}?步?$"), "backward", 3, "往后退了"),
    (re.compile(rf"^(左转|向左转|往左转|转向左边){_NUM}?步?$"), "left", 5, "向左转了"),
    (re.compile(rf"^(右转|向右转|往右转|转向右边){_NUM}?步?$"), "right", 5, "向右转了"),
    (re.compile(r"^(转圈|转个圈|转一圈|转圈圈)$"), "left", 18, "转了一圈"),
]
LOCAL_BARK = re.compile(rf"^(叫|叫一声|叫两声|叫三声|汪|叫{_NUM}声)$")


def cn_num(s: str | None, default: int) -> int:
    """'3' / '三' / '两' / '十二' -> int"""
    if not s:
        return default
    if s.isdigit():
        return int(s)
    d = {"一": 1, "二": 2, "两": 2, "三": 3, "四": 4, "五": 5, "六": 6, "七": 7, "八": 8, "九": 9}
    if s == "十":
        return 10
    if s.startswith("十"):
        return 10 + d.get(s[1:], 0)
    if "十" in s:
        a, _, b = s.partition("十")
        return d.get(a, 1) * 10 + d.get(b, 0)
    return d.get(s, default)


def normalize(text: str, dog_name: str) -> str:
    t = re.sub(r"[\s，。！？、,.!?~～…]", "", text)
    return t.replace(dog_name, "").lower()


class Brain:
    def __init__(self, dog: DogLink, mouth: Mouth, dog_name: str = "豆豆", effort: str = "low",
                 on_say: Optional[Callable[[str], Awaitable[None]]] = None):
        self.dog, self.mouth, self.name = dog, mouth, dog_name
        self._client: Optional[anthropic.AsyncAnthropic] = None   # 第一次用到时再创建 (--no-llm 模式不需要)
        self.effort = effort
        self.system = SYSTEM_PROMPT.format(name=dog_name)
        self.messages: list[dict[str, Any]] = []
        self.last_turn = 0.0
        self.notes: list[str] = []         # 本地快速通道执行过的事, 下次请求时追加给 Claude
        self.on_say = on_say

    # ------------------------------------------------------------- 快速通道
    async def try_local(self, text: str) -> bool:
        t = normalize(text, self.name)
        for pat, kind, params in LOCAL_COMMANDS:
            if pat.match(t):
                log.info("本地快速执行: %s %s", kind, params)
                if kind == "stop":
                    await self.dog.stop()
                    self.notes.append("主人说了'停'，你立刻停下了。")
                else:
                    res = await self.dog.act(kind, **params)
                    what = LOCAL_DESC.get(params.get("name", ""), params.get("name", ""))
                    self.notes.append(f"主人说了'{text}'，你{what}" + ("。" if res.get("ok") else f"(但失败了: {res.get('msg')})。"))
                    if res.get("ok"):
                        await self.dog.play_pcm(Mouth.bark(1))
                return True
        for pat, direction, default, what in LOCAL_WALKS:
            m = pat.match(t)
            if m:
                steps = max(1, min(20, cn_num(m.group(2) if m.lastindex and m.lastindex >= 2 else None, default)))
                log.info("本地快速执行: walk %s x%d", direction, steps)
                res = await self.dog.act("walk", timeout=steps * 1.2 + 8, dir=direction, steps=steps, speed=1)
                self.notes.append(f"主人说了'{text}'，你{what}" +
                                  ("。" if res.get("ok") else f"(但失败了: {res.get('msg')})。"))
                if not res.get("ok"):
                    await self.dog.face("surprised")
                return True
        m = LOCAL_BARK.match(t)
        if m:
            n = {"叫两声": 2, "叫三声": 3}.get(t, cn_num(m.group(2), 1) if m.lastindex and m.lastindex >= 2 else 1)
            await self.dog.play_pcm(Mouth.bark(max(1, min(5, n))))
            self.notes.append(f"主人说了'{text}'，你汪汪叫了。")
            return True
        return False

    # ------------------------------------------------------------- 工具执行
    async def run_tool(self, name: str, inp: dict) -> tuple[list[dict] | str, bool]:
        d = self.dog
        try:
            if name == "move":
                steps = max(1, min(20, int(inp.get("steps", 2))))
                speed = {"slow": 0, "normal": 1, "fast": 2}.get(inp.get("speed"), 1)
                direction = inp.get("direction", "forward")
                if direction not in DIR_TO_FW:
                    return f"unknown direction {direction}", True
                r = await d.act("walk", timeout=steps * 1.2 + 8, dir=DIR_TO_FW[direction], steps=steps, speed=speed)
            elif name == "set_pose":
                pose = POSES.get(inp.get("pose", ""))
                if not pose:
                    return "unknown pose", True
                r = await d.act("pose", name=pose)
            elif name == "do_trick":
                trick = inp.get("trick")
                if trick == "spin":
                    r = await d.act("walk", timeout=30, dir="left", steps=18, speed=1)
                elif trick in TRICKS:
                    r = await d.act("trick", name=trick)
                else:
                    return "unknown trick", True
            elif name == "look":
                pan = max(-60.0, min(60.0, float(inp.get("pan_deg", 0))))
                tilt = max(-30.0, min(35.0, float(inp.get("tilt_deg", 0))))
                await d.act("head", timeout=5, pan=pan, tilt=tilt)
                await asyncio.sleep(0.4)  # 等头转到位
                jpg = await d.snap()
                st = d.state.summary()
                return [
                    {"type": "image", "source": {"type": "base64", "media_type": "image/jpeg",
                                                 "data": base64.standard_b64encode(jpg).decode()}},
                    {"type": "text", "text": f"头部 pan={pan:.0f}° tilt={tilt:.0f}°, 鼻子测距 "
                                             f"{st['front_distance_mm'] or '无效'} mm"},
                ], False
            elif name == "bark":
                times = max(1, min(5, int(inp.get("times", 1))))
                await d.play_pcm(Mouth.bark(times, bool(inp.get("happy", True))))
                return "barked", False
            elif name == "set_face":
                expr = inp.get("expression", "normal")
                if expr not in FACES:
                    return "unknown expression", True
                await d.face(expr)
                return "ok", False
            elif name == "get_status":
                return json.dumps(d.state.summary(), ensure_ascii=False), False
            elif name == "stop":
                await d.stop()
                return "stopped", False
            else:
                return f"unknown tool {name}", True
        except (ConnectionError, asyncio.TimeoutError, RuntimeError) as e:
            return f"error: {e}", True
        ok = bool(r.get("ok"))
        return ("done" if ok else f"failed: {r.get('msg') or 'unknown'}"), not ok

    # ------------------------------------------------------------- 对话
    def _maybe_new_session(self):
        if self.messages and (time.time() - self.last_turn > 600 or len(self.messages) > 80):
            log.info("开始新会话 (旧会话 %d 条消息)", len(self.messages))
            self.messages = []

    @property
    def client(self) -> anthropic.AsyncAnthropic:
        if self._client is None:
            self._client = anthropic.AsyncAnthropic()
        return self._client

    async def _call(self):
        return await self.client.beta.messages.create(
            model=MODEL,
            max_tokens=16000,
            system=self.system,
            tools=TOOLS,
            messages=self.messages,
            output_config={"effort": self.effort},   # 低延迟: 指令型任务用 low 就够
            cache_control={"type": "ephemeral"},     # 自动缓存 system+tools+历史
            betas=["server-side-fallback-2026-07-01"],
            fallbacks="default",                     # 若被安全分类器拒绝, 服务端自动换模型重试
        )

    async def handle(self, text: str) -> str:
        """处理主人的一句话, 执行动作, 返回小狗要说的话 (已经播放).
        被取消 (主人喊停) 时, 给未完成的工具调用补上结果, 保证历史合法且只追加."""
        try:
            return await self._handle(text)
        except asyncio.CancelledError:
            last = self.messages[-1] if self.messages else None
            if last and last["role"] == "assistant":
                pending = [b for b in last["content"] if getattr(b, "type", None) == "tool_use"]
                if pending:
                    self.messages.append({"role": "user", "content": [
                        {"type": "tool_result", "tool_use_id": b.id, "content": "主人喊停, 动作被打断",
                         "is_error": True} for b in pending]})
                    self.notes.append("你上一个任务被主人喊停打断了。")
            elif last and last["role"] == "user":
                # 请求已发出但 Claude 还没回: 补一个最短的助手回复, 保持 user/assistant 交替
                self.messages.append({"role": "assistant", "content": [{"type": "text", "text": "（被打断）"}]})
            raise

    async def _handle(self, text: str) -> str:
        self._maybe_new_session()
        st = self.dog.state.summary()
        content: list[dict] = []
        if self.notes:
            content.append({"type": "text", "text": "（刚才发生的事：" + " ".join(self.notes) + "）"})
            self.notes = []
        content.append({"type": "text", "text": f"[状态: 姿态={st['pose']}, 电量={st['battery_percent']}%, "
                                                f"前方距离={st['front_distance_mm']}mm]\n主人说：{text}"})
        if self.messages and self.messages[-1]["role"] == "user":
            # 上一轮被喊停打断, 补齐的 tool_result 还没发出去: 合并进同一条 user 消息 (tool_result 在前)
            self.messages[-1]["content"].extend(content)
        else:
            self.messages.append({"role": "user", "content": content})
        self.last_turn = time.time()
        await self.dog.face("thinking")

        spoken: list[str] = []
        for _ in range(12):  # 最多 12 轮工具调用
            try:
                resp = await self._call()
            except anthropic.RateLimitError:
                log.warning("限流, 2 秒后重试")
                await asyncio.sleep(2)
                continue
            except anthropic.APIStatusError as e:
                log.error("Claude API 错误 %s: %s", e.status_code, e.message)
                self.messages = []  # 历史可能不完整, 直接开新会话 (只追加, 不修补)
                await self.dog.face("sad")
                return ""
            except anthropic.APIConnectionError as e:
                log.error("连不上 Claude: %s", e)
                self.messages = []
                await self.dog.face("sad")
                return ""

            self.messages.append({"role": "assistant", "content": resp.content})
            if resp.stop_reason == "refusal":
                log.warning("Claude 拒绝了这个请求: %s", getattr(resp, "stop_details", None))
                break
            texts = [b.text for b in resp.content if b.type == "text" and b.text.strip()]
            if texts:
                say = " ".join(texts)
                spoken.append(say)
                asyncio.create_task(self._say(say))  # 边说边做
            if resp.stop_reason == "max_tokens":
                break
            if resp.stop_reason == "pause_turn":
                continue
            tool_uses = [b for b in resp.content if b.type == "tool_use"]
            if not tool_uses:
                break
            results = []
            for tu in tool_uses:  # 机器人动作按顺序执行
                log.info("→ %s %s", tu.name, json.dumps(tu.input, ensure_ascii=False))
                out, is_err = await self.run_tool(tu.name, tu.input if isinstance(tu.input, dict) else {})
                log.info("← %s", out if isinstance(out, str) else "[image]")
                results.append({"type": "tool_result", "tool_use_id": tu.id, "content": out, "is_error": is_err})
            self.messages.append({"role": "user", "content": results})
        await self.dog.face("normal")
        return " ".join(spoken)

    async def _say(self, text: str):
        if self.on_say:
            await self.on_say(text)
        pcm = await self.mouth.tts(text)
        if pcm:
            await self.dog.play_pcm(pcm)
