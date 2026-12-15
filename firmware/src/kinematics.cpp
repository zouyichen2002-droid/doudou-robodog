#include "kinematics.h"

#include <math.h>
#include <string.h>

namespace kin {

static const float RAD = 180.0f / (float)M_PI;

LegAngles legIK(Foot f, float L1, float L2) {
  LegAngles r{0, 0, true};
  float d2 = f.x * f.x + f.z * f.z;
  float d = sqrtf(d2);
  const float dmax = L1 + L2 - 0.5f;
  const float dmin = fabsf(L1 - L2) + 15.0f;
  if (d > dmax || d < dmin) {  // 投影到可达环内, 保持方向
    float s = (d > dmax ? dmax : dmin) / (d > 1e-3f ? d : 1.0f);
    f.x *= s;
    f.z *= s;
    d2 = f.x * f.x + f.z * f.z;
    r.ok = false;
  }
  float c2 = (d2 - L1 * L1 - L2 * L2) / (2.0f * L1 * L2);
  if (c2 > 1.0f) c2 = 1.0f;
  if (c2 < -1.0f) c2 = -1.0f;
  float t2 = acosf(c2);
  float t1 = atan2f(f.x, -f.z) - atan2f(L2 * sinf(t2), L1 + L2 * cosf(t2));
  r.hip = t1 * RAD;
  r.knee = t2 * RAD;
  return r;
}

Foot legFK(float hipDeg, float kneeDeg, float L1, float L2) {
  float t1 = hipDeg / RAD, t2 = kneeDeg / RAD;
  float kx = L1 * sinf(t1), kz = -L1 * cosf(t1);
  return Foot{kx + L2 * sinf(t1 + t2), kz - L2 * cosf(t1 + t2)};
}

// 所有姿态都已用 CAD 脚本验证: 关节角在限位内且无干涉
static const Pose POSES[POSE_COUNT] = {
    /* stand   */ {{{0, -105}, {0, -105}, {0, -105}, {0, -105}}},
    /* sit     */ {{{15, -128}, {15, -128}, {0, -65}, {0, -65}}},
    /* lie     */ {{{20, -60}, {20, -60}, {0, -60}, {0, -60}}},
    /* bow     */ {{{25, -65}, {25, -65}, {0, -118}, {0, -118}}},
    /* sit_paw */ {{{15, -128}, {55, -85}, {0, -65}, {0, -65}}},  // 坐着抬右前爪 (握手)
};
static const char* POSE_NAMES[POSE_COUNT] = {"stand", "sit", "lie", "bow", "sit_paw"};

const Pose& pose(PoseId id) { return POSES[id < POSE_COUNT ? id : 0]; }
const char* poseName(PoseId id) { return POSE_NAMES[id < POSE_COUNT ? id : 0]; }
int poseFromName(const char* name) {
  for (int i = 0; i < POSE_COUNT; i++)
    if (strcmp(name, POSE_NAMES[i]) == 0) return i;
  return -1;
}

Pose lerp(const Pose& a, const Pose& b, float t) {
  if (t < 0) t = 0;
  if (t > 1) t = 1;
  float s = 0.5f - 0.5f * cosf(t * (float)M_PI);
  Pose p;
  for (int i = 0; i < 4; i++) {
    p.f[i].x = a.f[i].x + (b.f[i].x - a.f[i].x) * s;
    p.f[i].z = a.f[i].z + (b.f[i].z - a.f[i].z) * s;
  }
  return p;
}

// 单条腿一个周期内的足端轨迹. u in [0,1): 前一半支撑 (脚向后划), 后一半摆动 (抬脚向前)
static Foot footCycle(float u, float stride, float lift, float height) {
  Foot f;
  if (u < 0.5f) {
    float s = u / 0.5f;  // 0..1
    f.x = stride * (0.5f - s);
    f.z = -height;
  } else {
    float s = (u - 0.5f) / 0.5f;
    float sm = 0.5f - 0.5f * cosf(s * (float)M_PI);  // 摆动相水平方向平滑
    f.x = stride * (-0.5f + sm);
    f.z = -height + lift * sinf(s * (float)M_PI);
  }
  return f;
}

Pose trot(const GaitParams& g, float phase, float amp) {
  // 对角腿同相: FL+RR 相位 0, FR+RL 相位 0.5
  static const float offs[4] = {0.0f, 0.5f, 0.5f, 0.0f};
  // 差速转向: 左腿步幅 (1 - turn), 右腿 (1 + turn). turn=+1 时左腿后退右腿前进 -> 原地左转
  float turn = g.turn < -1 ? -1 : (g.turn > 1 ? 1 : g.turn);
  float fwd = (fabsf(turn) > 0.99f) ? 0.0f : g.dir;
  Pose p;
  for (int i = 0; i < 4; i++) {
    bool left = (i == 0 || i == 2);
    float side = left ? (fwd - turn) : (fwd + turn);
    if (side > 1) side = 1;
    if (side < -1) side = -1;
    float u = phase + offs[i];
    u -= floorf(u);
    float lift = g.lift_mm * (amp > 0.05f ? 1.0f : amp / 0.05f);
    p.f[i] = footCycle(u, g.stride_mm * side * amp, lift, g.height_mm);
  }
  return p;
}

}  // namespace kin
