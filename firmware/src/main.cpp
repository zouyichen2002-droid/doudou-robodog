// 豆豆机器小狗 —— 主程序: WiFi + WebSocket 与电脑端 "大脑" 通信
//
// 协议 (WebSocket, 狗是客户端, 连 ws://BRAIN_HOST:BRAIN_PORT/dog)
//   电脑 -> 狗 (JSON 文本):
//     {"cmd":"ping"}                                   心跳, 每秒一次
//     {"cmd":"act","id":7,"type":"pose","name":"sit"}  姿态: stand|sit|lie|bow
//     {"cmd":"act","id":8,"type":"walk","dir":"forward","steps":4,"speed":1}
//         dir: forward|backward|left|right|forward_left|forward_right  speed: 0 慢 1 中 2 快
//     {"cmd":"act","id":9,"type":"trick","name":"shake_paw"}
//     {"cmd":"act","id":10,"type":"head","pan":20,"tilt":-10}
//     {"cmd":"stop"}                                   立刻停 (同时停止放音)
//     {"cmd":"snap","id":11}                           拍照 -> 二进制 0x02 帧
//     {"cmd":"face","expr":"happy"}                    表情
//     {"cmd":"mic","on":true}                          开/关麦克风上传
//     {"cmd":"torque","on":false}  {"cmd":"balance","on":true}
//     {"cmd":"servo_raw","ch":0,"deg":90}  {"cmd":"calib","ch":0,"offset":-3.5}  {"cmd":"calib_save"}
//   电脑 -> 狗 (二进制): 0x03 + PCM16LE 16kHz 单声道  -> 扬声器
//   狗 -> 电脑 (JSON): hello / state (5 Hz) / done / event
//   狗 -> 电脑 (二进制): 0x01 + PCM16LE 麦克风;  0x02 + id(4B LE) + JPEG
#include <Arduino.h>
#include <ArduinoJson.h>
#include <WebSocketsClient.h>
#include <WiFi.h>
#include <Wire.h>

#include "config.h"
#include "face.h"
#include "hw.h"
#include "media.h"
#include "motion.h"

#if __has_include("secrets.h")
#include "secrets.h"
#else
#error "请把 src/secrets.example.h 复制为 src/secrets.h 并填写 WiFi 和电脑 IP"
#endif

#define FW_VERSION "1.0.0"

static WebSocketsClient ws;
static bool wsConnected = false;
static volatile uint32_t pendingSnapId = 0;
static bool micWanted = false;

static void sendJson(JsonDocument& doc) {
  static char buf[768];
  size_t n = serializeJson(doc, buf, sizeof buf);
  if (wsConnected) ws.sendTXT(buf, n);
}

static void postSimple(motion::CmdType t, uint32_t id = 0, const char* name = "", float a = 0, float b = 0,
                       bool flag = false) {
  motion::Cmd c{};
  c.type = t;
  c.id = id;
  strncpy(c.name, name ? name : "", sizeof c.name - 1);
  c.a = a;
  c.b = b;
  c.flag = flag;
  motion::post(c);
}

static void handleText(const char* txt, size_t len) {
  JsonDocument doc;
  if (deserializeJson(doc, txt, len)) return;
  motion::heartbeat();
  const char* cmd = doc["cmd"] | "";
  uint32_t id = doc["id"] | 0;
  if (!strcmp(cmd, "ping")) return;
  if (!strcmp(cmd, "act")) {
    const char* type = doc["type"] | "";
    if (!strcmp(type, "pose")) postSimple(motion::CMD_POSE, id, doc["name"] | "");
    else if (!strcmp(type, "walk")) postSimple(motion::CMD_WALK, id, doc["dir"] | "forward", doc["steps"] | 2, doc["speed"] | 1);
    else if (!strcmp(type, "trick")) postSimple(motion::CMD_TRICK, id, doc["name"] | "");
    else if (!strcmp(type, "head")) postSimple(motion::CMD_HEAD, id, "", doc["pan"] | 0.0f, doc["tilt"] | 0.0f);
    else if (!strcmp(type, "stop")) postSimple(motion::CMD_STOP, id);
  } else if (!strcmp(cmd, "stop")) {
    postSimple(motion::CMD_STOP);
    audio::stopPlayback();
  } else if (!strcmp(cmd, "snap")) {
    pendingSnapId = id ? id : 1;
  } else if (!strcmp(cmd, "face")) {
    int e = face::fromName(doc["expr"] | "normal");
    if (e >= 0) face::set((face::Expr)e);
  } else if (!strcmp(cmd, "mic")) {
    micWanted = doc["on"] | false;
    audio::setMicEnabled(micWanted);
  } else if (!strcmp(cmd, "audio_stop")) {
    audio::stopPlayback();
  } else if (!strcmp(cmd, "torque")) {
    postSimple(motion::CMD_TORQUE, id, "", 0, 0, doc["on"] | false);
  } else if (!strcmp(cmd, "balance")) {
    postSimple(motion::CMD_BALANCE, id, "", 0, 0, doc["on"] | false);
  } else if (!strcmp(cmd, "servo_raw")) {
    postSimple(motion::CMD_RAW, id, "", doc["ch"] | 0, doc["deg"] | 90.0f);
  } else if (!strcmp(cmd, "calib")) {
    postSimple(motion::CMD_OFFSET, id, "", doc["ch"] | 0, doc["offset"] | 0.0f);
  } else if (!strcmp(cmd, "calib_save")) {
    postSimple(motion::CMD_SAVE_OFFSETS, id);
  }
}

static void handleBinary(const uint8_t* p, size_t len) {
  motion::heartbeat();
  if (len < 3 || p[0] != 0x03) return;
  static int16_t tmp[512];  // 拷贝到对齐的缓冲区再放音
  size_t n = (len - 1) / 2, off = 0;
  while (off < n) {
    size_t k = min((size_t)512, n - off);
    memcpy(tmp, p + 1 + off * 2, k * 2);
    audio::play(tmp, k);
    off += k;
  }
}

static void onWs(WStype_t type, uint8_t* payload, size_t length) {
  switch (type) {
    case WStype_CONNECTED: {
      wsConnected = true;
      JsonDocument d;
      d["t"] = "hello";
      d["fw"] = FW_VERSION;
      d["name"] = DOG_NAME;
      d["tricks"] = motion::trickNames();
      d["poses"] = "stand,sit,lie,bow";
      sendJson(d);
      face::set(face::HAPPY);
      break;
    }
    case WStype_DISCONNECTED:
      if (wsConnected) {
        postSimple(motion::CMD_STOP);
        audio::setMicEnabled(false);
        face::set(face::SAD);
      }
      wsConnected = false;
      break;
    case WStype_TEXT:
      handleText((const char*)payload, length);
      break;
    case WStype_BIN:
      handleBinary(payload, length);
      break;
    default:
      break;
  }
}

static void sendState() {
  motion::Status s = motion::status();
  JsonDocument d;
  d["t"] = "state";
  d["pose"] = s.pose;
  d["action"] = s.action;
  d["busy"] = s.busy;
  d["torque"] = s.torque;
  d["fallen"] = s.fallen;
  d["balance"] = s.balance;
  d["bat"] = roundf(s.s.vbat * 100) / 100;
  d["pitch"] = roundf(s.s.pitch * 10) / 10;
  d["roll"] = roundf(s.s.roll * 10) / 10;
  d["dist"] = s.s.dist_mm;
  d["touch"] = s.s.touch;
  d["speaking"] = audio::speaking();
  d["rssi"] = WiFi.RSSI();
  JsonArray j = d["joints"].to<JsonArray>();
  for (int i = 0; i < J_COUNT; i++) j.add(roundf(s.joints[i] * 10) / 10);
  sendJson(d);
}

static void sendEvent(const motion::Event& e) {
  static const char* names[] = {"done", "obstacle", "fall", "low_battery", "touch", "heartbeat_lost"};
  JsonDocument d;
  if (e.type == motion::EV_DONE) {
    d["t"] = "done";
    d["id"] = e.id;
    d["ok"] = e.ok;
    d["msg"] = e.msg;
  } else {
    d["t"] = "event";
    d["e"] = names[e.type];
    d["id"] = e.id;
    d["msg"] = e.msg;
  }
  sendJson(d);
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n[doudou] boot " FW_VERSION);
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  bool okServo = servos::begin();
  bool okImu = sensors::begin();
  bool okFace = face::begin();
  bool okAudio = audio::begin();
  bool okCam = cam::begin();
  Serial.printf("[doudou] pca9685=%d imu=%d tof=%d oled=%d audio=%d cam=%d psram=%u\n", okServo, okImu,
                sensors::get().tof_ok, okFace, okAudio, okCam, (unsigned)ESP.getPsramSize());
  face::set(face::SLEEPY);
  motion::begin();

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);  // 降低延迟
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  ws.begin(BRAIN_HOST, BRAIN_PORT, "/dog");
  ws.onEvent(onWs);
  ws.setReconnectInterval(2000);
}

void loop() {
  ws.loop();
  if (!wsConnected) {
    delay(5);
    // 断网时也要把事件队列清掉, 避免堆积
    motion::Event e;
    while (motion::nextEvent(e)) {
    }
    return;
  }

  // 麦克风 -> 电脑
  static uint8_t micBuf[1 + 1024];
  if (micWanted) {
    size_t n = audio::readMic((int16_t*)(micBuf + 2), 511);  // +2 保证 int16 对齐
    if (n >= 256) {
      micBuf[1] = 0x01;
      ws.sendBIN(micBuf + 1, 1 + n * 2);
    }
  }

  motion::Event e;
  while (motion::nextEvent(e)) sendEvent(e);

  static uint32_t lastState = 0;
  if (millis() - lastState > 200) {
    lastState = millis();
    sendState();
  }

  if (pendingSnapId) {
    uint32_t id = pendingSnapId;
    pendingSnapId = 0;
    uint8_t* buf = nullptr;
    size_t n = cam::snapJpeg(&buf, 5);
    if (n) {
      buf[0] = 0x02;
      memcpy(buf + 1, &id, 4);
      ws.sendBIN(buf, n);
      free(buf);
    } else {
      JsonDocument d;
      d["t"] = "done";
      d["id"] = id;
      d["ok"] = false;
      d["msg"] = "camera failed";
      sendJson(d);
    }
  }
}
