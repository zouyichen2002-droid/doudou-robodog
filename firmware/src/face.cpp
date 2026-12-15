#include "face.h"

#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Arduino.h>
#include <Wire.h>
#include <string.h>

namespace face {

static Adafruit_SSD1306 oled(128, 64, &Wire, -1);
static bool ok = false;
static volatile Expr expr = NORMAL;
static volatile int8_t lookX = 0, lookY = 0;
static Expr drawnExpr = EXPR_COUNT;
static uint32_t nextBlink = 3000, blinkUntil = 0, lastDraw = 0;
static bool drawnBlink = false;
static int8_t drawnLX = 99, drawnLY = 99;

static const char* NAMES[EXPR_COUNT] = {"normal", "happy", "sad", "angry", "sleepy",
                                        "love", "surprised", "listening", "thinking", "dizzy"};

bool begin() {
  ok = oled.begin(SSD1306_SWITCHCAPVCC, 0x3C, false, false);
  if (ok) {
    oled.clearDisplay();
    oled.display();
  }
  return ok;
}

void set(Expr e) { if (e < EXPR_COUNT) expr = e; }
int fromName(const char* n) {
  for (int i = 0; i < EXPR_COUNT; i++)
    if (strcmp(n, NAMES[i]) == 0) return i;
  return -1;
}
void setLook(int8_t dx, int8_t dy) {
  lookX = constrain(dx, -10, 10);
  lookY = constrain(dy, -10, 10);
}

static void heart(int cx, int cy, int r) {
  oled.fillCircle(cx - r / 2, cy - r / 3, r / 2 + 1, SSD1306_WHITE);
  oled.fillCircle(cx + r / 2, cy - r / 3, r / 2 + 1, SSD1306_WHITE);
  oled.fillTriangle(cx - r, cy - r / 6, cx + r, cy - r / 6, cx, cy + r, SSD1306_WHITE);
}

static void eye(int cx, int cy, Expr e, bool blink, bool left, int lx, int ly) {
  const int W = 34, H = 36;
  if (blink && e != SLEEPY) {
    oled.fillRoundRect(cx - W / 2, cy - 2, W, 4, 2, SSD1306_WHITE);
    return;
  }
  switch (e) {
    case HAPPY:  // ^ ^
      for (int t = 0; t < 4; t++) {
        oled.drawLine(cx - 14, cy + 6 - t, cx, cy - 10 - t, SSD1306_WHITE);
        oled.drawLine(cx, cy - 10 - t, cx + 14, cy + 6 - t, SSD1306_WHITE);
      }
      break;
    case SLEEPY:
      oled.fillRoundRect(cx - W / 2, cy + 4, W, 5, 2, SSD1306_WHITE);
      break;
    case LOVE:
      heart(cx, cy, 15);
      break;
    case SURPRISED:
      oled.fillCircle(cx, cy, 17, SSD1306_WHITE);
      oled.fillCircle(cx, cy, 7, SSD1306_BLACK);
      break;
    case DIZZY:
      for (int r = 4; r <= 16; r += 6) oled.drawCircle(cx, cy, r, SSD1306_WHITE);
      break;
    default: {
      int ex = cx + lx, ey = cy + ly;
      if (e == LISTENING) ey -= 4;
      oled.fillRoundRect(ex - W / 2, ey - H / 2, W, H, 9, SSD1306_WHITE);
      oled.fillCircle(ex + lx / 2 + 6, ey - 8, 4, SSD1306_BLACK);  // 高光
      if (e == SAD) {  // 外侧眼角下垂
        if (left) oled.fillTriangle(ex - W / 2 - 1, ey - H / 2 - 1, ex + 4, ey - H / 2 - 1, ex - W / 2 - 1, ey, SSD1306_BLACK);
        else oled.fillTriangle(ex + W / 2 + 1, ey - H / 2 - 1, ex - 4, ey - H / 2 - 1, ex + W / 2 + 1, ey, SSD1306_BLACK);
      } else if (e == ANGRY) {  // 内侧眉压
        if (left) oled.fillTriangle(ex - W / 2, ey - H / 2 - 1, ex + W / 2 + 1, ey - H / 2 - 1, ex + W / 2 + 1, ey - 2, SSD1306_BLACK);
        else oled.fillTriangle(ex + W / 2, ey - H / 2 - 1, ex - W / 2 - 1, ey - H / 2 - 1, ex - W / 2 - 1, ey - 2, SSD1306_BLACK);
      } else if (e == THINKING) {
        oled.fillRect(ex - W / 2, ey - H / 2, W, H / 3, SSD1306_BLACK);
      }
    }
  }
}

void update(uint32_t now) {
  if (!ok || now - lastDraw < 80) return;
  Expr e = expr;
  bool blink = false;
  if (now >= nextBlink) {
    blinkUntil = now + 120;
    nextBlink = now + 2500 + (esp_random() % 4000);
  }
  if (now < blinkUntil) blink = true;
  int lx = lookX, ly = lookY;
  if (e == THINKING) {  // 眼珠往右上漂
    lx = 6;
    ly = -4;
  }
  if (e == drawnExpr && blink == drawnBlink && lx == drawnLX && ly == drawnLY) return;
  lastDraw = now;
  oled.clearDisplay();
  eye(32, 32, e, blink, true, lx, ly);
  eye(96, 32, e, blink, false, lx, ly);
  if (e == LISTENING) {
    for (int i = 0; i < 3; i++) oled.fillCircle(52 + i * 12, 60, 2, SSD1306_WHITE);
  }
  oled.display();  // 1 KB @ 400 kHz ≈ 25 ms
  drawnExpr = e;
  drawnBlink = blink;
  drawnLX = lx;
  drawnLY = ly;
}

}  // namespace face
