// 电脑上运行的运动学单元测试:
//   c++ -std=c++17 -O2 -I../src test_kinematics.cpp ../src/kinematics.cpp -o /tmp/tk && /tmp/tk
// 检查: IK/FK 互逆; 所有预设姿态与各种步态参数下关节角都在 config.h 限位内.
#include <math.h>
#include <stdio.h>

#include <initializer_list>

#include "config.h"
#include "kinematics.h"

static int fails = 0;
#define CHECK(c, ...)            \
  do {                           \
    if (!(c)) {                  \
      printf("FAIL: " __VA_ARGS__); \
      printf("\n");              \
      fails++;                   \
    }                            \
  } while (0)

static void checkPose(const kin::Pose& p, const char* what) {
  for (int i = 0; i < 4; i++) {
    LegAngles a = kin::legIK(p.f[i], LEG_L1, LEG_L2);
    int jh = i * 2, jk = i * 2 + 1;
    CHECK(a.ok, "%s leg %d unreachable (%.1f, %.1f)", what, i, p.f[i].x, p.f[i].z);
    CHECK(a.hip >= JOINT_MIN[jh] && a.hip <= JOINT_MAX[jh], "%s leg %d hip %.1f out of range", what, i, a.hip);
    CHECK(a.knee >= JOINT_MIN[jk] && a.knee <= JOINT_MAX[jk], "%s leg %d knee %.1f out of range", what, i, a.knee);
  }
}

int main() {
  // 1) IK/FK 互逆
  int n = 0;
  for (float x = -60; x <= 60; x += 5)
    for (float z = -140; z <= -50; z += 5) {
      LegAngles a = kin::legIK({x, z}, LEG_L1, LEG_L2);
      if (!a.ok) continue;
      Foot f = kin::legFK(a.hip, a.knee, LEG_L1, LEG_L2);
      CHECK(fabsf(f.x - x) < 0.01f && fabsf(f.z - z) < 0.01f, "IK/FK mismatch at %.0f,%.0f", x, z);
      n++;
    }
  printf("IK/FK roundtrip: %d points\n", n);

  // 2) 已知值 (与 CAD 脚本对照): 站立 z=-105
  LegAngles s = kin::legIK({0, -105}, LEG_L1, LEG_L2);
  printf("stand: hip %.2f knee %.2f\n", s.hip, s.knee);
  CHECK(fabsf(s.hip + 45.46f) < 0.1f && fabsf(s.knee - 87.27f) < 0.1f, "stand angles differ from CAD");

  // 3) 预设姿态
  for (int i = 0; i < kin::POSE_COUNT; i++) checkPose(kin::pose((kin::PoseId)i), kin::poseName((kin::PoseId)i));
  // 姿态之间的过渡也要在范围内
  for (int a = 0; a < kin::POSE_COUNT; a++)
    for (int b = 0; b < kin::POSE_COUNT; b++)
      for (float t = 0; t <= 1.0f; t += 0.05f) checkPose(kin::lerp(kin::pose((kin::PoseId)a), kin::pose((kin::PoseId)b), t), "transition");

  // 4) 步态: 三档速度 x 前进/后退 x 转向
  float periods[3] = {0.8f, 0.6f, 0.45f};
  float strides[3] = {30.f, 45.f, 60.f};
  float maxHip = -999, minHip = 999, maxKnee = -999, minKnee = 999;
  for (int sp = 0; sp < 3; sp++)
    for (float dir : {1.0f, -1.0f})
      for (float turn : {-1.0f, -0.5f, 0.0f, 0.5f, 1.0f}) {
        kin::GaitParams g;
        g.period_s = periods[sp];
        g.stride_mm = strides[sp];
        g.dir = dir;
        g.turn = turn;
        for (float ph = 0; ph < 1.0f; ph += 0.01f) {
          kin::Pose p = kin::trot(g, ph, 1.0f);
          checkPose(p, "trot");
          for (int i = 0; i < 4; i++) {
            LegAngles a = kin::legIK(p.f[i], LEG_L1, LEG_L2);
            maxHip = fmaxf(maxHip, a.hip); minHip = fminf(minHip, a.hip);
            maxKnee = fmaxf(maxKnee, a.knee); minKnee = fminf(minKnee, a.knee);
          }
        }
      }
  printf("trot envelope: hip %.1f..%.1f deg, knee %.1f..%.1f deg\n", minHip, maxHip, minKnee, maxKnee);

  // 5) 对角步态: 任意时刻至少两只对角脚着地
  kin::GaitParams g;
  for (float ph = 0; ph < 1.0f; ph += 0.01f) {
    kin::Pose p = kin::trot(g, ph, 1.0f);
    int down = 0;
    for (int i = 0; i < 4; i++) down += (p.f[i].z <= -g.height_mm + 0.5f);
    CHECK(down >= 2, "phase %.2f only %d feet on ground", ph, down);
  }

  // 6) 导出一个步态周期, 供 Python 侧对照/绘图
  FILE* fp = fopen("gait_cycle.csv", "w");
  if (fp) {
    fprintf(fp, "phase,leg,x,z,hip,knee\n");
    for (float ph = 0; ph < 1.0f; ph += 0.02f) {
      kin::Pose p = kin::trot(g, ph, 1.0f);
      for (int i = 0; i < 4; i++) {
        LegAngles a = kin::legIK(p.f[i], LEG_L1, LEG_L2);
        fprintf(fp, "%.2f,%d,%.2f,%.2f,%.3f,%.3f\n", ph, i, p.f[i].x, p.f[i].z, a.hip, a.knee);
      }
    }
    fclose(fp);
  }

  printf(fails ? "%d FAILURES\n" : "ALL KINEMATICS TESTS PASSED\n", fails);
  return fails ? 1 : 0;
}
