"""离线测试语音链路 (不需要麦克风/喇叭/网络):

    python test_voice.py

1. 嘴巴: 文字 -> 16 kHz PCM (edge-tts, 不可用时用 macOS `say`; 都没有则跳过)
2. 叫声合成
3. 耳朵 VAD: 把 "底噪 + 两句话 + 静音" 按小狗麦克风的分包方式喂进去, 应该正好切出两句
4. 语音识别 (装了 faster-whisper 才测): 把合成的话再识别回来
5. 音频下发: DogLink.play_pcm -> 模拟小狗收到的字节数一致
"""
import asyncio
import os
import shutil
import sys

import numpy as np

from dog_link import DogLink
from mock_dog import MockDog
from voice import SR, Ears, Mouth

PORT = 8797


def noise(sec, rms, rng):
    return (rng.standard_normal(int(SR * sec)) * rms).astype(np.int16)


async def feed(q, pcm: np.ndarray, chunk_bytes=1024):
    """按小狗的分包大小 (1 KB = 32 ms) 把音频放进麦克风队列"""
    b = pcm.tobytes()
    for i in range(0, len(b), chunk_bytes):
        await q.put(b[i:i + chunk_bytes])
        await asyncio.sleep(0)


async def main():
    rng = np.random.default_rng(1)
    mouth = Mouth()
    skipped = []

    # ---------- 1. TTS ----------
    phrases = ["豆豆，坐下", "往前走三步然后看看前面有什么"]
    pcms = []
    if shutil.which("ffmpeg") and (shutil.which("say") or _has("edge_tts")):
        for p in phrases:
            pcm = await mouth.tts(p)
            assert pcm and len(pcm) % 2 == 0, p
            sec = len(pcm) / 2 / SR
            peak = np.abs(np.frombuffer(pcm, np.int16)).max()
            assert 0.4 < sec < 8 and peak > 3000, (p, sec, peak)
            pcms.append(np.frombuffer(pcm, np.int16))
            print(f"✓ TTS '{p}' -> {sec:.2f} s, 峰值 {peak}")
    else:
        skipped.append("TTS (没有 ffmpeg 或 say/edge-tts)")
        # 用两段 "像语音" 的调制噪声代替
        for d in (1.0, 2.2):
            t = np.arange(int(SR * d)) / SR
            env = 0.5 + 0.5 * np.sin(2 * np.pi * 4 * t) ** 2
            pcms.append((rng.standard_normal(len(t)) * 6000 * env).astype(np.int16))
    assert await mouth.tts("   ") is None

    # ---------- 2. 叫声 ----------
    for n in (1, 3, 9):
        b = np.frombuffer(Mouth.bark(n), np.int16)
        expect = min(max(n, 1), 5) * 0.28
        assert abs(len(b) / SR - expect) < 0.02 and np.abs(b).max() > 20000, (n, len(b))
    print("✓ 叫声合成 1/3/5(上限) 声")

    # ---------- 3. VAD ----------
    q: asyncio.Queue = asyncio.Queue()
    starts = []

    async def on_start():
        starts.append(1)
    ears = Ears(q, on_speech_start=on_start)
    stream = np.concatenate([noise(1.0, 120, rng), pcms[0], noise(1.2, 120, rng),
                             pcms[1], noise(1.5, 120, rng)])
    got = []

    async def collect():
        async for u in ears.utterances():
            got.append(u)
    task = asyncio.create_task(collect())
    await feed(q, stream)
    await asyncio.sleep(0.2)
    task.cancel()
    assert len(got) == 2, f"应切出 2 句, 实际 {len(got)}"
    for u, ref in zip(got, pcms):
        ref_s, u_s = len(ref) / SR, len(u) / SR
        # 切出来的长度 ≈ 原句 (TTS 头尾有静音被 VAD 去掉, 末尾多 0.7 s 静音判定 + 0.3 s 预录)
        assert ref_s * 0.5 < u_s < ref_s + 1.2, (ref_s, u_s)
        assert u.dtype == np.float32 and np.abs(u).max() <= 1.0
    assert len(starts) == 2
    print(f"✓ VAD 切句: 2 句, 长度 {len(got[0]) / SR:.2f} s / {len(got[1]) / SR:.2f} s")

    # 只有底噪 + 一声短促的敲击 (< 100 ms) 不应该触发
    q2: asyncio.Queue = asyncio.Queue()
    ears2 = Ears(q2)
    got2 = []

    async def collect2():
        async for u in ears2.utterances():
            got2.append(u)
    t2 = asyncio.create_task(collect2())
    click = (rng.standard_normal(int(SR * 0.06)) * 8000).astype(np.int16)
    await feed(q2, np.concatenate([noise(1.0, 150, rng), click, noise(2.0, 150, rng)]))
    await asyncio.sleep(0.1)
    t2.cancel()
    assert not got2, "短促噪声不应被当成一句话"
    print("✓ VAD 抗干扰: 底噪 + 60 ms 敲击声不触发")

    # ---------- 4. Whisper ----------
    if _has("faster_whisper") and pcms and not skipped:
        ears3 = Ears(asyncio.Queue(), whisper_model=os.environ.get("WHISPER", "base"), dog_name="豆豆")
        text = await ears3.transcribe(pcms[0].astype(np.float32) / 32768)
        print(f"✓ Whisper 识别: '{text}'")
        assert "豆豆" in text, f"名字没识别出来: {text}"
        # 幻听保护: 纯噪声不应出字, 带提示原文的输出要丢弃
        quiet = (np.random.default_rng(5).standard_normal(SR * 2) * 0.05).astype(np.float32)
        assert await ears3.transcribe(quiet) == "", "纯噪声不应识别出文字"
        assert ears3.clean("以下是对机器小狗豆豆说的普通话。") == ""
        assert ears3.clean("豆豆 搖尾巴") == "豆豆 摇尾巴"
        print("✓ Whisper 幻听保护: 纯噪声不出字, 提示原文被丢弃, 繁体转简体")
    else:
        skipped.append("Whisper 识别 (未安装 faster-whisper)")

    # ---------- 5. 音频下发 ----------
    dog = DogLink(port=PORT)
    await dog.start()
    mock = MockDog(f"ws://127.0.0.1:{PORT}/dog", verbose=False)
    mt = asyncio.create_task(mock.run())
    await dog.wait_connected(5)
    pcm = pcms[1].tobytes() + Mouth.bark(2)
    await dog.play_pcm(pcm)
    for _ in range(50):
        if mock.audio_bytes >= len(pcm):
            break
        await asyncio.sleep(0.05)
    assert mock.audio_bytes == len(pcm), (mock.audio_bytes, len(pcm))
    print(f"✓ 音频下发到小狗: {len(pcm)} 字节")
    mt.cancel()

    for s in skipped:
        print(f"- 跳过: {s}")
    print("\nALL VOICE TESTS PASSED")


def _has(mod):
    try:
        __import__(mod)
        return True
    except ImportError:
        return False


if __name__ == "__main__":
    sys.exit(asyncio.run(main()))
