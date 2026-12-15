// 运动学与步态 —— 纯 C++, 不依赖 Arduino, 可以在电脑上单元测试 (test/test_kinematics.cpp)
#pragma once
#include <stdint.h>

struct Foot {
  float x;  // 相对髋轴, 向前为正 (mm)
  float z;  // 相对髋轴, 向上为正, 站立时为负 (mm)
};

struct LegAngles {
  float hip;   // 度, 大腿相对竖直向下, 向前为正
  float knee;  // 度, 0 = 伸直, 膝盖向后弯为正
  bool ok;     // 目标是否可达 (不可达时已投影到工作空间边界)
};

namespace kin {

// 2 连杆逆解 (膝盖向后构型). 与 mechanical/robodog_cad.py 的 leg_ik() 公式相同
LegAngles legIK(Foot f, float L1, float L2);
Foot legFK(float hipDeg, float kneeDeg, float L1, float L2);

// 姿态: 四只脚 (FL, FR, RL, RR) 的目标位置
struct Pose {
  Foot f[4];
};
enum PoseId : uint8_t { POSE_STAND = 0, POSE_SIT, POSE_LIE, POSE_BOW, POSE_SIT_PAW, POSE_COUNT };
const Pose& pose(PoseId id);
const char* poseName(PoseId id);
int poseFromName(const char* name);  // -1 = 未知

// 平滑插值 (余弦缓动), t in [0,1]
Pose lerp(const Pose& a, const Pose& b, float t);

// ---------------- 对角小跑 (trot) 步态 ----------------
struct GaitParams {
  float period_s = 0.6f;     // 一个完整周期 (每条腿迈一步)
  float stride_mm = 40.0f;   // 步长 (足端相对髋轴前后行程)
  float lift_mm = 25.0f;     // 抬脚高度
  float height_mm = 105.0f;  // 机身高度
  float turn = 0.0f;         // -1 (原地右转) .. 0 (直行) .. +1 (原地左转)
  float dir = 1.0f;          // +1 前进, -1 后退
};

// 在相位 phase (0..1, 周期内) 下计算四只脚的位置. amp 为 0..1 的步幅系数 (用于起步/停止渐变)
Pose trot(const GaitParams& g, float phase, float amp);

}  // namespace kin
