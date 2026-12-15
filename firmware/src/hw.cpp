#include "hw.h"

#include <Adafruit_PWMServoDriver.h>
#include <Arduino.h>
#include <Preferences.h>
#include <VL53L0X.h>
#include <Wire.h>
#include <math.h>

// ============================================================================
// 舵机
// ============================================================================
namespace servos {

static Adafruit_PWMServoDriver pca(0x40, Wire);
static float target[J_COUNT], cur[J_COUNT], offs[J_COUNT], lastWritten[J_COUNT];
static bool torqueOn = false;
static Preferences prefs;

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

static void writeServoDeg(uint8_t ch, float servoDeg) {
  servoDeg = clampf(servoDeg, 0, 180);
  uint16_t us = (uint16_t)(SERVO_US_MIN + (SERVO_US_MAX - SERVO_US_MIN) * servoDeg / 180.0f);
  pca.writeMicroseconds(ch, us);
}

static float jointToServo(uint8_t j, float deg) {
  return 90.0f + SERVO_DIR[j] * (deg - JOINT_NEUTRAL[j]) + offs[j];
}

bool begin() {
  pinMode(PIN_SERVO_OE, OUTPUT);
  digitalWrite(PIN_SERVO_OE, HIGH);  // 先卸力
  Wire.beginTransmission(0x40);
  bool ok = (Wire.endTransmission() == 0);
  pca.begin();
  pca.setOscillatorFrequency(27000000);
  pca.setPWMFreq(50);
  prefs.begin("servo", false);
  for (int j = 0; j < J_COUNT; j++) {
    char key[8];
    snprintf(key, sizeof key, "o%d", j);
    offs[j] = prefs.getFloat(key, 0.0f);
    target[j] = cur[j] = JOINT_NEUTRAL[j];
    lastWritten[j] = NAN;
  }
  return ok;
}

void setTorque(bool on) {
  torqueOn = on;
  digitalWrite(PIN_SERVO_OE, on ? LOW : HIGH);
}
bool torque() { return torqueOn; }

void setJoint(uint8_t j, float deg) {
  if (j >= J_COUNT || isnan(deg)) return;
  target[j] = clampf(deg, JOINT_MIN[j], JOINT_MAX[j]);
}

void snapAll() {
  for (int j = 0; j < J_COUNT; j++) cur[j] = target[j];
}

void update(float dt) {
  for (int j = 0; j < J_COUNT; j++) {
    float maxStep = JOINT_MAX_SPEED[j] * dt;
    float d = target[j] - cur[j];
    cur[j] += clampf(d, -maxStep, maxStep);
    float s = jointToServo(j, cur[j]);
    if (isnan(lastWritten[j]) || fabsf(s - lastWritten[j]) > 0.05f) {
      writeServoDeg(j, s);
      lastWritten[j] = s;
    }
  }
}

float joint(uint8_t j) { return j < J_COUNT ? cur[j] : 0; }

void writeRaw(uint8_t j, float servoDeg) {
  if (j >= J_COUNT) return;
  writeServoDeg(j, servoDeg);
  lastWritten[j] = servoDeg;
  // 让 update() 不要立刻覆盖: 反算关节角
  cur[j] = target[j] = (servoDeg - 90.0f - offs[j]) * SERVO_DIR[j] + JOINT_NEUTRAL[j];
}

void setOffset(uint8_t j, float o) {
  if (j < J_COUNT) {
    offs[j] = clampf(o, -30, 30);
    lastWritten[j] = NAN;
  }
}
float offset(uint8_t j) { return j < J_COUNT ? offs[j] : 0; }

void saveOffsets() {
  for (int j = 0; j < J_COUNT; j++) {
    char key[8];
    snprintf(key, sizeof key, "o%d", j);
    prefs.putFloat(key, offs[j]);
  }
}

}  // namespace servos

// ============================================================================
// 传感器
// ============================================================================
namespace sensors {

static Data d;
static VL53L0X tof;
static const uint8_t MPU = 0x68;
static float gyroBias[3] = {0, 0, 0};
static bool firstAttitude = true;

// IMU 安装方向: 默认 GY-521 板子 X 轴朝前、Y 轴朝左、元件面朝上.
// 如果装反了, 改这里的映射即可 (装好后看 status 里 pitch/roll 的符号来确认).
#define IMU_AX(a) (a[0])
#define IMU_AY(a) (a[1])
#define IMU_AZ(a) (a[2])

static void mpuWrite(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  Wire.write(v);
  Wire.endTransmission();
}

static bool mpuRead(int16_t raw[7]) {
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU, 14) != 14) return false;
  for (int i = 0; i < 7; i++) raw[i] = (int16_t)((Wire.read() << 8) | Wire.read());
  return true;
}

bool begin() {
  pinMode(PIN_TOUCH, INPUT);
  analogReadResolution(12);
  // MPU6050
  mpuWrite(0x6B, 0x00);  // 唤醒
  delay(50);
  mpuWrite(0x1A, 0x03);  // DLPF 44 Hz
  mpuWrite(0x1B, 0x08);  // 陀螺 ±500 °/s
  mpuWrite(0x1C, 0x08);  // 加速度 ±4 g
  int16_t raw[7];
  d.imu_ok = mpuRead(raw);
  if (d.imu_ok) {  // 开机静止 0.5 s 标定陀螺零偏
    long sum[3] = {0, 0, 0};
    int n = 0;
    for (int i = 0; i < 100; i++) {
      if (mpuRead(raw)) {
        for (int k = 0; k < 3; k++) sum[k] += raw[4 + k];
        n++;
      }
      delay(5);
    }
    for (int k = 0; k < 3; k++) gyroBias[k] = n ? (float)sum[k] / n : 0;
  }
  // VL53L0X
  tof.setTimeout(30);
  d.tof_ok = tof.init();
  if (d.tof_ok) {
    tof.setMeasurementTimingBudget(33000);
    tof.startContinuous(50);
  }
  return d.imu_ok;
}

void update(float dt) {
  int16_t raw[7];
  if (d.imu_ok && mpuRead(raw)) {
    float a[3] = {raw[0] / 8192.0f, raw[1] / 8192.0f, raw[2] / 8192.0f};
    float g[3];
    for (int k = 0; k < 3; k++) g[k] = (raw[4 + k] - gyroBias[k]) / 65.5f;
    float ax = IMU_AX(a), ay = IMU_AY(a), az = IMU_AZ(a);
    float gx = IMU_AX(g), gy = IMU_AY(g), gz = IMU_AZ(g);
    float accPitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.2958f;
    float accRoll = atan2f(ay, az) * 57.2958f;
    if (firstAttitude) {
      d.pitch = accPitch;
      d.roll = accRoll;
      firstAttitude = false;
    } else {  // 互补滤波
      const float k = 0.98f;
      d.pitch = k * (d.pitch - gy * dt) + (1 - k) * accPitch;
      d.roll = k * (d.roll + gx * dt) + (1 - k) * accRoll;
    }
    d.gyro_z = gz;
  }
  if (d.tof_ok && (tof.readReg(VL53L0X::RESULT_INTERRUPT_STATUS) & 0x07)) {
    uint16_t mm = tof.readRangeContinuousMillimeters();
    d.dist_mm = (tof.timeoutOccurred() || mm >= 2000) ? -1 : mm;
  }
  static uint8_t div = 0;
  if (++div >= 5) {  // 10 Hz 采样电池
    div = 0;
    float v = analogReadMilliVolts(PIN_VBAT_ADC) / 1000.0f * VBAT_DIVIDER;
    d.vbat = (d.vbat < 1.0f) ? v : d.vbat * 0.9f + v * 0.1f;
  }
  d.touch = digitalRead(PIN_TOUCH) == HIGH;
}

const Data& get() { return d; }

}  // namespace sensors
