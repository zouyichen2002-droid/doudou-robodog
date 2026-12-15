// 底层硬件: 舵机 (PCA9685) 与传感器 (MPU6050 / VL53L0X / 电池 / 触摸)
// 只能在控制任务里调用 (I2C 不做跨任务加锁)
#pragma once
#include <stdint.h>

#include "config.h"

namespace servos {
bool begin();                         // 初始化 PCA9685, 读取 NVS 校准值, 默认卸力
void setTorque(bool on);              // OE 引脚: on = 输出 PWM
bool torque();
void setJoint(uint8_t j, float deg);  // 关节角目标 (度), 自动限位
void snapAll();                       // 当前值直接跳到目标 (上电使能前用)
void update(float dt);                // 限速 + 写 PWM, 每个控制周期调用一次
float joint(uint8_t j);               // 当前 (限速后) 关节角
void writeRaw(uint8_t j, float servoDeg);  // 校准用: 直接给舵机角 0..180
void setOffset(uint8_t j, float offsetDeg);
float offset(uint8_t j);
void saveOffsets();
}  // namespace servos

namespace sensors {
struct Data {
  float pitch = 0, roll = 0;  // 度. pitch>0 抬头, roll>0 左侧抬高
  float gyro_z = 0;           // 度/秒
  int dist_mm = -1;           // 鼻子前方距离, -1 = 无效
  float vbat = 0;             // 伏
  bool touch = false;
  bool imu_ok = false, tof_ok = false;
};
bool begin();
void update(float dt);  // 每个控制周期调用
const Data& get();
}  // namespace sensors
