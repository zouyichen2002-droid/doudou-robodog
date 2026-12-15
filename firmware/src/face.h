// OLED 眼睛表情 (128x64 SSD1306, 一块屏显示两只眼睛)
#pragma once
#include <stdint.h>

namespace face {
enum Expr : uint8_t { NORMAL = 0, HAPPY, SAD, ANGRY, SLEEPY, LOVE, SURPRISED, LISTENING, THINKING, DIZZY, EXPR_COUNT };
bool begin();
void set(Expr e);
int fromName(const char* name);  // -1 = 未知
void setLook(int8_t dx, int8_t dy);  // 眼珠方向 -10..10
void update(uint32_t nowMs);  // 在控制任务里调用, 内部限频 (~12 fps)
}  // namespace face
