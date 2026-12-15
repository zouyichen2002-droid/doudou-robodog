// 运动控制任务 (50 Hz, 独占 I2C): 姿态、步态、小把戏、安全保护
#pragma once
#include <stdint.h>

#include "config.h"
#include "hw.h"

namespace motion {

enum CmdType : uint8_t {
  CMD_STOP, CMD_POSE, CMD_WALK, CMD_TRICK, CMD_HEAD, CMD_TORQUE,
  CMD_RAW, CMD_OFFSET, CMD_SAVE_OFFSETS, CMD_BALANCE
};

struct Cmd {
  CmdType type;
  uint32_t id;      // 电脑端动作编号, 完成后回 done 事件
  char name[16];    // pose 名 / trick 名 / walk 方向
  float a, b;       // walk: a=步数(周期) b=速度档 0..2 | head: a=pan b=tilt | raw/offset: a=通道 b=角度
  bool flag;        // torque/balance 开关
};

enum EvType : uint8_t { EV_DONE, EV_OBSTACLE, EV_FALL, EV_LOW_BATTERY, EV_TOUCH, EV_HEARTBEAT_LOST };
struct Event {
  EvType type;
  uint32_t id;
  bool ok;
  char msg[40];
};

struct Status {
  char pose[12];    // 最近一次稳定的姿态
  char action[16];  // 正在执行的动作, 空闲为 "idle"
  uint32_t action_id;
  bool busy, torque, balance, fallen;
  sensors::Data s;
  float joints[J_COUNT];
};

void begin();                // 创建控制任务 (核心 1)
bool post(const Cmd& c);     // 线程安全
bool nextEvent(Event& e);    // 线程安全, 非阻塞
Status status();             // 线程安全快照
void heartbeat();            // 收到电脑任何消息时调用
const char* trickNames();    // 逗号分隔, 给电脑端参考

}  // namespace motion
