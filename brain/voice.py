"""耳朵 (语音活动检测 + 语音识别) 和嘴巴 (语音合成 + 叫声)

- 麦克风音频来自小狗 (16 kHz PCM16), 用能量 VAD 切出一句话
- 语音识别: faster-whisper, 本地运行, 中文效果好 (首次运行会下载模型)
- 语音合成: edge-tts (需要联网) -> ffmpeg 解码为 16 kHz PCM; 不可用时退回 macOS `say`
"""
from __future__ import annotations

import asyncio
import logging
import math
import shutil
import subprocess
import tempfile
from typing import AsyncIterator, Optional

import numpy as np

log = logging.getLogger("voice")
SR = 16000


# =============================================================================
# 耳朵
# =============================================================================
class Ears:
    def __init__(self, mic_queue: asyncio.Queue, whisper_model: str = "small", language: str = "zh",
                 on_speech_start=None):
        self.q = mic_queue
        self.model_name = whisper_model
        self.language = language
        self._model = None
        self.on_speech_start = on_speech_start

    def _load(self):
        if self._model is None:
            from faster_whisper import WhisperModel  # 延迟导入, 纯文字模式不需要
            log.info("加载 Whisper 模型 %s ...", self.model_name)
            self._model = WhisperModel(self.model_name, device="auto", compute_type="int8")
        return self._model

    async def utterances(self) -> AsyncIterator[np.ndarray]:
        """不断产出一句话的音频 (float32, 16 kHz)"""
        frame = 320  # 20 ms
        buf = np.zeros(0, dtype=np.int16)
        noise = 300.0
        speech: list[np.ndarray] = []
        voiced_ms = silence_ms = 0
        in_speech = False
        pre_roll: list[np.ndarray] = []
        while True:
            chunk = await self.q.get()
            buf = np.concatenate([buf, np.frombuffer(chunk, dtype=np.int16)])
            while len(buf) >= frame:
                f, buf = buf[:frame], buf[frame:]
                rms = math.sqrt(float(np.mean(f.astype(np.float32) ** 2)) + 1e-9)
                loud = rms > max(noise * 3.0, 500)
                if not in_speech:
                    noise = 0.98 * noise + 0.02 * rms if not loud else noise
                    pre_roll = (pre_roll + [f])[-15:]  # 300 ms 预录
                    voiced_ms = voiced_ms + 20 if loud else 0
                    if voiced_ms >= 100:
                        in_speech, speech, silence_ms = True, list(pre_roll), 0
                        if self.on_speech_start:
                            asyncio.create_task(self.on_speech_start())
                else:
                    speech.append(f)
                    silence_ms = silence_ms + 20 if not loud else 0
                    dur = len(speech) * 20
                    if silence_ms >= 700 or dur >= 12000:
                        in_speech, voiced_ms = False, 0
                        audio = np.concatenate(speech).astype(np.float32) / 32768.0
                        if dur - silence_ms >= 300:
                            yield audio

    async def transcribe(self, audio: np.ndarray) -> str:
        def run():
            model = self._load()
            segs, _ = model.transcribe(audio, language=self.language, beam_size=1, vad_filter=False,
                                       initial_prompt="以下是对机器小狗的普通话口令。")
            return "".join(s.text for s in segs).strip()
        return await asyncio.to_thread(run)


# =============================================================================
# 嘴巴
# =============================================================================
class Mouth:
    def __init__(self, voice: str = "zh-CN-XiaoyiNeural", rate: str = "+10%", pitch: str = "+25Hz"):
        self.voice, self.rate, self.pitch = voice, rate, pitch
        self.ffmpeg = shutil.which("ffmpeg")

    def _decode(self, path: str) -> bytes:
        out = subprocess.run([self.ffmpeg, "-loglevel", "error", "-i", path, "-f", "s16le", "-ac", "1",
                              "-ar", str(SR), "-"], capture_output=True, check=True)
        return out.stdout

    async def tts(self, text: str) -> Optional[bytes]:
        """文字 -> 16 kHz PCM16. 失败返回 None"""
        if not text.strip() or not self.ffmpeg:
            return None
        with tempfile.TemporaryDirectory() as d:
            try:
                import edge_tts
                mp3 = f"{d}/a.mp3"
                await edge_tts.Communicate(text, self.voice, rate=self.rate, pitch=self.pitch).save(mp3)
                return await asyncio.to_thread(self._decode, mp3)
            except Exception as e:  # 无网络 / 未安装
                log.debug("edge-tts 不可用: %s", e)
            if shutil.which("say"):
                aiff = f"{d}/a.aiff"
                proc = await asyncio.create_subprocess_exec("say", "-v", "Tingting", "-o", aiff, text)
                await proc.wait()
                if proc.returncode == 0:
                    return await asyncio.to_thread(self._decode, aiff)
        return None

    @staticmethod
    def bark(times: int = 1, happy: bool = True) -> bytes:
        """合成 "汪" 声: 带共振峰的短促噪声+谐波"""
        out = []
        rng = np.random.default_rng()
        for i in range(max(1, min(times, 5))):
            n = int(SR * 0.16)
            t = np.arange(n) / SR
            f0 = (620 if happy else 420) * (1 - 0.35 * t / t[-1])
            phase = 2 * np.pi * np.cumsum(f0) / SR
            tone = sum(np.sin(k * phase) / k for k in range(1, 6))
            env = np.minimum(1, t / 0.01) * np.exp(-t / 0.06)
            sig = (0.7 * tone + 0.3 * rng.standard_normal(n)) * env
            out.append(sig / (np.max(np.abs(sig)) + 1e-9) * 0.8)
            out.append(np.zeros(int(SR * 0.12)))
        pcm = (np.concatenate(out) * 32767).astype(np.int16)
        return pcm.tobytes()
