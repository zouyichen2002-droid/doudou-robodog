#include "media.h"

#include <Arduino.h>
#include <driver/i2s.h>
#include <esp_camera.h>
#include <string.h>

#include "config.h"

// ============================================================================
// 单生产者/单消费者环形缓冲 (放在 PSRAM)
// ============================================================================
struct Ring {
  int16_t* buf = nullptr;
  size_t cap = 0;
  volatile size_t head = 0, tail = 0;  // head: 写, tail: 读
  bool alloc(size_t n) {
    buf = (int16_t*)ps_malloc(n * sizeof(int16_t));
    if (!buf) buf = (int16_t*)malloc(n * sizeof(int16_t));
    cap = n;
    return buf != nullptr;
  }
  size_t used() const { return (head + cap - tail) % cap; }
  size_t space() const { return cap - 1 - used(); }
  size_t push(const int16_t* p, size_t n) {
    size_t k = 0;
    while (k < n && space() > 0) {
      buf[head] = p[k++];
      head = (head + 1) % cap;
    }
    return k;
  }
  size_t pop(int16_t* p, size_t n) {
    size_t k = 0;
    while (k < n && used() > 0) {
      p[k++] = buf[tail];
      tail = (tail + 1) % cap;
    }
    return k;
  }
  void clear() { tail = head; }
};

namespace audio {

static Ring micRing, spkRing;
static volatile bool micOn = false;
static volatile uint32_t lastPlayMs = 0;
static volatile bool ampOn = false;

static void micTask(void*) {
  static int16_t chunk[256];
  for (;;) {
    size_t got = 0;
    i2s_read(I2S_NUM_0, chunk, sizeof chunk, &got, portMAX_DELAY);
    size_t n = got / 2;
    if (!micOn || speaking()) continue;
    for (size_t i = 0; i < n; i++) {  // PDM 输出偏小, 增益 x4 并限幅
      int32_t v = (int32_t)chunk[i] * 4;
      chunk[i] = v > 32767 ? 32767 : (v < -32768 ? -32768 : v);
    }
    micRing.push(chunk, n);  // 满了就丢 (主循环来不及发送时)
  }
}

static void spkTask(void*) {
  static int16_t mono[256];
  static int16_t stereo[512];
  for (;;) {
    size_t n = spkRing.pop(mono, 256);
    if (n == 0) {
      if (ampOn && millis() - lastPlayMs > 400) {
        digitalWrite(PIN_AMP_SD, LOW);
        ampOn = false;
      }
      vTaskDelay(pdMS_TO_TICKS(5));
      continue;
    }
    if (!ampOn) {
      digitalWrite(PIN_AMP_SD, HIGH);
      ampOn = true;
      delay(2);
    }
    for (size_t i = 0; i < n; i++) stereo[2 * i] = stereo[2 * i + 1] = mono[i];
    size_t w = 0;
    i2s_write(I2S_NUM_1, stereo, n * 4, &w, portMAX_DELAY);
    lastPlayMs = millis();
  }
}

bool begin() {
  pinMode(PIN_AMP_SD, OUTPUT);
  digitalWrite(PIN_AMP_SD, LOW);
  if (!micRing.alloc(SAMPLE_RATE * 2) || !spkRing.alloc(SAMPLE_RATE * 20)) return false;  // 2 s / 20 s

  // --- PDM 麦克风: I2S0 RX ---
  i2s_config_t mc = {};
  mc.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX | I2S_MODE_PDM);
  mc.sample_rate = SAMPLE_RATE;
  mc.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
  mc.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT;
  mc.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  mc.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  mc.dma_buf_count = 8;
  mc.dma_buf_len = 256;
  i2s_pin_config_t mp = {};
  mp.mck_io_num = I2S_PIN_NO_CHANGE;
  mp.bck_io_num = I2S_PIN_NO_CHANGE;
  mp.ws_io_num = PIN_PDM_CLK;
  mp.data_out_num = I2S_PIN_NO_CHANGE;
  mp.data_in_num = PIN_PDM_DATA;
  if (i2s_driver_install(I2S_NUM_0, &mc, 0, nullptr) != ESP_OK) return false;
  i2s_set_pin(I2S_NUM_0, &mp);

  // --- 扬声器: I2S1 TX -> MAX98357A ---
  i2s_config_t sc = {};
  sc.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
  sc.sample_rate = SAMPLE_RATE;
  sc.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
  sc.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
  sc.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  sc.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  sc.dma_buf_count = 8;
  sc.dma_buf_len = 256;
  sc.tx_desc_auto_clear = true;
  i2s_pin_config_t sp = {};
  sp.mck_io_num = I2S_PIN_NO_CHANGE;
  sp.bck_io_num = PIN_I2S_BCLK;
  sp.ws_io_num = PIN_I2S_LRC;
  sp.data_out_num = PIN_I2S_DOUT;
  sp.data_in_num = I2S_PIN_NO_CHANGE;
  if (i2s_driver_install(I2S_NUM_1, &sc, 0, nullptr) != ESP_OK) return false;
  i2s_set_pin(I2S_NUM_1, &sp);

  xTaskCreatePinnedToCore(micTask, "mic", 4096, nullptr, 5, nullptr, 0);
  xTaskCreatePinnedToCore(spkTask, "spk", 4096, nullptr, 5, nullptr, 0);
  return true;
}

size_t readMic(int16_t* out, size_t maxSamples) { return micRing.pop(out, maxSamples); }
void setMicEnabled(bool on) {
  micOn = on;
  if (!on) micRing.clear();
}
size_t play(const int16_t* pcm, size_t n) {
  lastPlayMs = millis();
  return spkRing.push(pcm, n);
}
void stopPlayback() { spkRing.clear(); }
bool speaking() { return spkRing.used() > 0 || millis() - lastPlayMs < 300; }

}  // namespace audio

// ============================================================================
// 摄像头 (XIAO ESP32S3 Sense 板载 OV2640/OV3660)
// ============================================================================
namespace cam {

static bool ok = false;

bool begin() {
  camera_config_t c = {};
  c.pin_pwdn = -1;
  c.pin_reset = -1;
  c.pin_xclk = 10;
  c.pin_sccb_sda = 40;
  c.pin_sccb_scl = 39;
  c.pin_d7 = 48;
  c.pin_d6 = 11;
  c.pin_d5 = 12;
  c.pin_d4 = 14;
  c.pin_d3 = 16;
  c.pin_d2 = 18;
  c.pin_d1 = 17;
  c.pin_d0 = 15;
  c.pin_vsync = 38;
  c.pin_href = 47;
  c.pin_pclk = 13;
  c.xclk_freq_hz = 20000000;
  c.ledc_timer = LEDC_TIMER_0;
  c.ledc_channel = LEDC_CHANNEL_0;
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size = FRAMESIZE_VGA;  // 640x480, 足够 Claude 看清
  c.jpeg_quality = 12;
  c.fb_count = 1;
  c.fb_location = CAMERA_FB_IN_PSRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;
  c.sccb_i2c_port = 1;  // Wire 用 I2C0 (舵机/传感器), 摄像头用 I2C1
  ok = esp_camera_init(&c) == ESP_OK;
  return ok;
}

size_t snapJpeg(uint8_t** out, size_t headroom) {
  *out = nullptr;
  if (!ok) return 0;
  camera_fb_t* fb = esp_camera_fb_get();  // 丢掉一张旧帧, 保证拍到的是"现在"
  if (fb) esp_camera_fb_return(fb);
  fb = esp_camera_fb_get();
  if (!fb) return 0;
  size_t total = fb->len + headroom;
  uint8_t* buf = (uint8_t*)ps_malloc(total);
  if (buf) {
    memcpy(buf + headroom, fb->buf, fb->len);
    *out = buf;
  }
  esp_camera_fb_return(fb);
  return buf ? total : 0;
}

}  // namespace cam
