"""端到端测试: main.py 的 App (不调用 Claude) + DogLink + 模拟小狗. 不需要硬件和 API key.

    python test_e2e.py

覆盖: 本地走路/转向/叫的口令, 障碍物和低电量拒绝, "停" 打断走路, 固件事件 (摔倒/低电/摸头) 的处理,
断线重连 (进行中的动作报错, 心跳恢复, 重连后能继续执行), 心跳在一次发送失败后不会停止.
"""
import argparse
import asyncio
import time

from dog_link import DogLink
from main import App, is_stop
from mock_dog import MockDog
from voice import Mouth

PORT = 8795
URL = f"ws://127.0.0.1:{PORT}/dog"


async def until(cond, timeout=5.0, what="condition"):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if cond():
            return
        await asyncio.sleep(0.02)
    raise AssertionError(f"超时: {what}")


async def main():
    args = argparse.Namespace(port=PORT, name="豆豆", mock=False, text=True, no_llm=True,
                              effort="low", whisper="tiny", verbose=False)
    app = App(args)
    spoken = []

    async def fake_tts(text):
        spoken.append(text)
        return Mouth.bark(1)
    app.mouth.tts = fake_tts
    await app.dog.start()
    mock = MockDog(URL, verbose=False)
    mt = asyncio.create_task(mock.run())
    await app.dog.wait_connected(5)
    tasks = [asyncio.create_task(app.worker()), asyncio.create_task(app.events())]
    await asyncio.sleep(0.3)

    async def say(text, done_log=None, timeout=8.0):
        await app.submit(text, from_voice=False)
        if done_log:
            await until(lambda: done_log in mock.log, timeout, done_log)
        else:
            await until(lambda: app.queue.empty(), timeout, "queue empty")
            await asyncio.sleep(0.2)

    # ---------- 1. 本地走路 / 转向 / 叫 ----------
    await say("豆豆，往前走两步", "walk:forward:2")
    await say("后退一步", "walk:backward:1")
    await say("左转", "walk:left:5")
    bytes0 = mock.audio_bytes
    await say("叫三声")
    await until(lambda: mock.audio_bytes - bytes0 >= len(Mouth.bark(3)), 3, "bark audio")
    await say("往前走五十步", "walk:forward:20", timeout=10)   # 步数被限制到 20
    assert mock.pose == "stand"
    print("✓ 本地口令: 前进/后退/左转/叫三声, 步数上限 20")

    # ---------- 2. 障碍物 / 低电量: 小狗拒绝, 大脑记录失败 ----------
    mock.dist = 80
    n = len(mock.log)
    await say("往前走三步")
    assert len(mock.log) == n, mock.log[n:]
    assert "obstacle" in app.brain.notes[-1], app.brain.notes[-1]
    await say("后退一步", "walk:backward:1")      # 后退不受前方障碍影响
    mock.dist, mock.bat = 800, 6.2
    await say("往前走一步")
    assert "battery" in app.brain.notes[-1], app.brain.notes[-1]
    mock.bat = 7.8
    print("✓ 前方障碍 / 低电量时拒绝前进, 失败原因记录下来交给 Claude")

    # ---------- 3. "停" 打断走路 ----------
    await app.submit("往前走十步", from_voice=False)
    await until(lambda: mock.action == "walk", 3, "walking")
    t0 = time.time()
    await app.submit("停！", from_voice=False)
    await until(lambda: "stop" in mock.log and not mock.busy, 2, "stopped")
    assert time.time() - t0 < 0.5
    assert "walk:forward:10" not in mock.log
    print(f"✓ 走路中喊停: {1000 * (time.time() - t0):.0f} ms 内停下")
    # 语音识别常把"停"听错: 整句只是近音字时也要停; 但正常句子里带这些字不能误停
    for t in ["停", "停下", "豆豆，停下！", "别动", "不许动", "请", "请下。", "挺", "豆豆 请下"]:
        assert is_stop(t, "豆豆"), t
    for t in ["请坐下", "听话", "豆豆，往前走", "挺好的", "你听到了吗"]:
        assert not is_stop(t, "豆豆"), t
    print("✓ 喊停的近音字 (请/挺/请下…) 也会停, 正常句子不误停")

    # ---------- 4. 语音: 没叫名字时忽略, 叫过名字 20 秒内不用再叫 ----------
    n = len(mock.log)
    await app.submit("坐下", from_voice=True)
    await asyncio.sleep(0.5)
    assert len(mock.log) == n, "没叫名字不应执行"
    await app.submit("豆豆，坐下", from_voice=True)
    await until(lambda: mock.pose == "sit", 3, "sit")
    await app.submit("趴下", from_voice=True)
    await until(lambda: mock.pose == "lie", 3, "lie")
    print("✓ 语音注意力: 不叫名字忽略, 叫过名字后 20 秒内可以直接说")

    # ---------- 5. 固件事件 ----------
    await mock.event("fall", "fell over, motors off")
    await until(lambda: any("摔倒" in s for s in spoken), 3, "fall speech")
    await mock.event("low_battery", "battery critical")
    await until(lambda: any("没电" in s for s in spoken), 3, "battery speech")
    app.attention_until = 0
    await mock.event("touch", "head touched")
    await until(lambda: app.attention_until > time.time(), 3, "touch attention")
    print("✓ 事件: 摔倒/低电量会说话提醒, 摸头后不叫名字也能听指令")

    # ---------- 6. 断线重连 ----------
    walk = asyncio.create_task(app.dog.act("walk", dir="forward", steps=10, speed=0))
    await until(lambda: mock.action == "walk", 3, "walking before disconnect")
    await mock.ws.close()
    try:
        await asyncio.wait_for(walk, 3)
        raise AssertionError("断线时进行中的动作应该报错")
    except ConnectionError:
        pass
    await until(lambda: not app.dog.state.connected, 3, "disconnected")
    try:
        await app.dog.act("pose", name="sit")
        raise AssertionError("没连接时应该报错")
    except ConnectionError:
        pass
    assert not app.dog._pending, "失败的动作不应残留在等待表里"
    mock2 = MockDog(URL, verbose=False)
    mt2 = asyncio.create_task(mock2.run())
    await app.dog.wait_connected(5)
    await asyncio.sleep(2.2)
    assert len(mock2.pings) >= 2, f"重连后心跳应恢复, 实际 {len(mock2.pings)}"
    await say("站起来", None)
    await until(lambda: "pose:stand" in mock2.log, 3, "stand after reconnect")
    print(f"✓ 断线: 进行中的动作立即报错; 重连后心跳恢复 ({len(mock2.pings)} 次/2.2 s), 指令正常执行")

    # ---------- 7. 心跳在一次发送失败后继续 ----------
    real = app.dog.send

    async def flaky(obj):
        app.dog.send = real
        raise ConnectionError("simulated")
    app.dog.send = flaky
    await asyncio.sleep(1.2)
    n = len(mock2.pings)
    await asyncio.sleep(2.1)
    assert not app.dog._hb_task.done() and len(mock2.pings) - n >= 2
    print("✓ 心跳任务在发送失败后继续运行 (固件 3 s 没心跳会停止走路)")

    # ---------- 8. 长语音按播放速度发送, 不撑爆小狗 20 s 缓冲 ----------
    pcm = bytes(2 * 16000 * 3)   # 3 s
    t0 = time.monotonic()
    await app.dog.play_pcm(pcm, max_ahead_s=1.0)
    el = time.monotonic() - t0
    assert 1.6 < el < 2.6, el    # 领先 1 s, 3 s 的音频大约 2 s 发完
    print(f"✓ 语音下发限速: 3 s 音频, 最多领先 1 s, 用时 {el:.1f} s")

    for t in tasks + [mt, mt2]:
        t.cancel()
    print("\nALL E2E TESTS PASSED")


if __name__ == "__main__":
    asyncio.run(main())
