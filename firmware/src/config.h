// 豆豆机器小狗 —— 硬件配置 (与 electronics/pinmap.md、mechanical/robodog_cad.py 保持一致)
#pragma once
#include <stdint.h>

// ---------------- 引脚 (XIAO ESP32S3 Sense) ----------------
#define PIN_VBAT_ADC   1    // D0  电池分压
#define PIN_TOUCH      2    // D1  TTP223
#define PIN_SERVO_OE   3    // D2  PCA9685 OE, 低有效 (外部 10k 上拉 = 默认无力)
#define PIN_AMP_SD     4    // D3  MAX98357A 使能
#define PIN_SDA        5    // D4
#define PIN_SCL        6    // D5
#define PIN_I2S_BCLK   7    // D8
#define PIN_I2S_LRC    8    // D9
#define PIN_I2S_DOUT   9    // D10
#define PIN_PDM_CLK    42   // 板载 PDM 麦克风
#define PIN_PDM_DATA   41

// ---------------- 电池 ----------------
#define VBAT_DIVIDER   (133.0f / 33.0f)  // 100k / 33k
#define VBAT_WARN      6.4f              // 3.2 V/节: 提醒 + 禁止行走
#define VBAT_CRITICAL  6.1f              // 趴下并卸力

// ---------------- 几何 (mm), 必须与 CAD 参数一致 ----------------
#define LEG_L1         70.0f
#define LEG_L2         75.0f
#define HIP_X          75.0f    // 髋轴到机身中心
#define FOOT_Y         91.5f    // 足端到中心线 (CAD 派生值 foot_y)

// ---------------- 舵机 ----------------
// PCA9685 通道顺序: FL_hip, FL_knee, FR_hip, FR_knee, RL_hip, RL_knee, RR_hip, RR_knee, 颈水平, 颈俯仰, 尾巴
enum Joint : uint8_t {
  J_FL_HIP = 0, J_FL_KNEE, J_FR_HIP, J_FR_KNEE, J_RL_HIP, J_RL_KNEE, J_RR_HIP, J_RR_KNEE,
  J_NECK_PAN, J_NECK_TILT, J_TAIL, J_COUNT
};
enum Leg : uint8_t { FL = 0, FR = 1, RL = 2, RR = 3 };

// 舵机转向: 左侧舵机输出轴朝 +Y, 右侧朝 -Y, 所以同一关节运动左右符号相反.
// 装好后用 brain/tools/calibrate.py 验证: 命令 "髋 +20°" 应当让脚往前.
static const int8_t SERVO_DIR[J_COUNT] = {+1, +1, -1, -1, +1, +1, -1, -1, +1, +1, +1};

// 关节角 (度) 在舵机 90° 时的值: 髋 0° = 大腿竖直, 膝 90° = 直角
static const float JOINT_NEUTRAL[J_COUNT] = {0, 90, 0, 90, 0, 90, 0, 90, 0, 0, 0};
// 关节限位 (度), 来自 CAD 碰撞扫掠: 髋 ±60° 内无干涉, 留 15° 余量到 ±75°
static const float JOINT_MIN[J_COUNT] = {-75, 15, -75, 15, -75, 15, -75, 15, -60, -30, -50};
static const float JOINT_MAX[J_COUNT] = { 75, 165, 75, 165, 75, 165, 75, 165, 60, 35, 50};
// 每 tick (20 ms) 最大角度变化 = 限速 (度/秒 / 50)
static const float JOINT_MAX_SPEED[J_COUNT] = {420, 420, 420, 420, 420, 420, 420, 420, 300, 300, 600};

#define SERVO_US_MIN   500
#define SERVO_US_MAX   2500
#define CONTROL_HZ     50

// ---------------- 安全 ----------------
#define HEARTBEAT_TIMEOUT_MS  3000   // 失去电脑心跳: 停止行走, 原地站好
#define TILT_FALL_DEG         55.0f  // 超过即判定摔倒 -> 卸力
#define OBSTACLE_MM           120    // 前进时前方距离小于此值 -> 停
#define CLIFF_MM              0      // 预留: 若把 ToF 斜向下装, 可做防跌落
