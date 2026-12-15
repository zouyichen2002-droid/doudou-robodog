"""离线测试大脑: 真实 Anthropic SDK + 模拟 HTTP 传输 + 模拟小狗. 不花钱, 不需要 API key.

    python test_brain.py
"""
import asyncio
import json

import anthropic
import httpx2 as httpx

import brain as brain_mod
from brain import Brain
from dog_link import DogLink
from mock_dog import MockDog
from voice import Mouth

PORT = 8798


def msg(content, stop="tool_use"):
    return {"id": "msg_test", "type": "message", "role": "assistant", "model": "claude-opus-5-5",
            "content": content, "stop_reason": stop, "stop_sequence": None,
            "usage": {"input_tokens": 10, "output_tokens": 10}}


def tu(i, name, inp):
    return {"type": "tool_use", "id": f"toolu_{i}", "name": name, "input": inp}


class FakeAPI:
    def __init__(self, script):
        self.script = list(script)
        self.requests = []

    async def __call__(self, request: httpx.Request):
        body = json.loads(request.content)
        self.requests.append((dict(request.headers), body))
        if not self.script:
            return httpx.Response(200, json=msg([{"type": "text", "text": "汪"}], "end_turn"))
        delay, reply = self.script.pop(0)
        await asyncio.sleep(delay)
        return httpx.Response(200, json=reply)


async def make(script):
    api = FakeAPI(script)
    client = anthropic.AsyncAnthropic(api_key="test-key", max_retries=0,
                                      http_client=anthropic.DefaultAsyncHttpxClient(transport=httpx.MockTransport(api)))
    return api, client


async def main():
    dog = DogLink(port=PORT)
    await dog.start()
    mock = MockDog(f"ws://127.0.0.1:{PORT}/dog", verbose=False)
    mtask = asyncio.create_task(mock.run())
    await dog.wait_connected(5)
    await asyncio.sleep(0.4)

    mouth = Mouth()
    said = []

    async def no_tts(text):
        said.append(text)
        return Mouth.bark(1)
    mouth.tts = no_tts

    # ---------------- 场景 1: 多工具 + 看东西 ----------------
    api, client = await make([
        (0, msg([{"type": "text", "text": "好嘞！"}, tu(1, "set_pose", {"pose": "sit"}),
                 tu(2, "do_trick", {"trick": "shake_paw"})])),
        (0, msg([tu(3, "look", {"pan_deg": 0, "tilt_deg": 0})])),
        (0, msg([{"type": "text", "text": "我看到一个红盒子和一个黄球。"}], "end_turn")),
    ])
    b = Brain(dog, mouth)
    b._client = client
    reply = await b.handle("豆豆，坐下握个手，然后看看前面有什么")
    await asyncio.sleep(0.3)
    assert mock.log == ["pose:sit", "trick:shake_paw", "head", "snap"], mock.log
    hdr, first = api.requests[0]
    assert first["model"] == "claude-opus-5-5"
    assert first["fallbacks"] == "default" and "server-side-fallback-2026-07-01" in hdr.get("anthropic-beta", "")
    assert first["output_config"] == {"effort": "low"}
    assert first["cache_control"] == {"type": "ephemeral"}
    assert all(t["strict"] and t["input_schema"]["additionalProperties"] is False for t in first["tools"])
    # 第 2 次请求: 两个 tool_result 在同一条 user 消息里
    _, second = api.requests[1]
    last = second["messages"][-1]
    assert last["role"] == "user" and [c["type"] for c in last["content"]] == ["tool_result", "tool_result"]
    assert all(not c["is_error"] for c in last["content"]), last
    # 第 3 次请求: look 返回了图片
    _, third = api.requests[2]
    img = third["messages"][-1]["content"][0]["content"][0]
    assert img["type"] == "image" and img["source"]["media_type"] == "image/jpeg" and len(img["source"]["data"]) > 1000
    # 历史只追加: 第 2 次请求的消息是第 3 次请求的前缀
    assert third["messages"][:len(second["messages"])] == second["messages"]
    assert reply == "好嘞！ 我看到一个红盒子和一个黄球。", reply
    print("✓ 场景1 多工具顺序执行 + 拍照 + 请求格式 + 只追加历史")

    # ---------------- 场景 2: 失败回传 (前方有障碍) ----------------
    mock.dist = 80
    mock.log.clear()
    api2, client2 = await make([
        (0, msg([tu(4, "move", {"direction": "forward", "steps": 5, "speed": "normal"})])),
        (0, msg([{"type": "text", "text": "前面有东西挡住啦。"}], "end_turn")),
    ])
    b._client = client2
    await b.handle("往前走五步")
    res = api2.requests[1][1]["messages"][-1]["content"][0]
    assert res["is_error"] and "obstacle" in res["content"], res
    mock.dist = 800
    print("✓ 场景2 小狗拒绝 (障碍物) -> is_error 回传给 Claude")

    # ---------------- 场景 3: 主人喊停, 打断长动作 ----------------
    mock.log.clear()
    api3, client3 = await make([
        (0, msg([tu(5, "move", {"direction": "forward", "steps": 20, "speed": "slow"})])),
    ])
    b._client = client3
    n_before = len(b.messages)
    task = asyncio.create_task(b.handle("走二十步"))
    await asyncio.sleep(0.8)
    await dog.stop()
    task.cancel()
    try:
        await task
    except asyncio.CancelledError:
        pass
    tail = b.messages[n_before:]
    assert [m["role"] for m in tail] == ["user", "assistant", "user"], [m["role"] for m in tail]
    assert tail[-1]["content"][0]["type"] == "tool_result" and tail[-1]["content"][0]["is_error"]
    # 下一句话能正常继续 (历史合法: user/assistant 交替, 每个 tool_use 都有结果)
    api4, client4 = await make([(0, msg([{"type": "text", "text": "好的。"}], "end_turn"))])
    b._client = client4
    await b.handle("算了，坐下吧")
    roles = [m["role"] for m in api4.requests[0][1]["messages"]]
    assert all(roles[i] != roles[i + 1] for i in range(len(roles) - 1)), roles
    assert "被主人喊停打断" in json.dumps(api4.requests[0][1]["messages"][-1], ensure_ascii=False)
    print("✓ 场景3 喊停打断 -> 补齐 tool_result, 下一轮对话正常")

    # ---------------- 场景 4: 本地快速通道 ----------------
    mock.log.clear()
    assert await b.try_local("豆豆，趴下！")
    assert mock.log == ["pose:lie"], mock.log
    assert not await b.try_local("豆豆你今天开心吗")
    print("✓ 场景4 本地口令不经过大模型")

    print("\nALL BRAIN TESTS PASSED")
    mtask.cancel()


if __name__ == "__main__":
    asyncio.run(main())
