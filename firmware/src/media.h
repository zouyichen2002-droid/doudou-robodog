// 声音 (PDM 麦克风 + I2S 功放) 与摄像头
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace audio {
static const uint32_t SAMPLE_RATE = 16000;
bool begin();
// 麦克风: 取出最多 maxSamples 个 16-bit 采样 (16 kHz 单声道), 返回实际个数
size_t readMic(int16_t* out, size_t maxSamples);
void setMicEnabled(bool on);
// 扬声器: 放入 16-bit 单声道 PCM, 返回放入的个数 (缓冲满时可能小于 n)
size_t play(const int16_t* pcm, size_t n);
void stopPlayback();
bool speaking();  // 正在放音 (含 300 ms 尾巴). 期间麦克风静音, 避免听到自己
}  // namespace audio

namespace cam {
bool begin();
// 拍一张 JPEG, 写到 out (前面预留 headroom 字节给协议头). 返回总长度, 0 = 失败. 调用者 free(out)
size_t snapJpeg(uint8_t** out, size_t headroom);
}  // namespace cam
