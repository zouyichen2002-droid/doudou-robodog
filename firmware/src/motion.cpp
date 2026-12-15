#include "motion.h"

#include <Arduino.h>
#include <math.h>
#include <string.h>

#include "face.h"
#include "kinematics.h"

namespace motion {

using kin::Pose;

static QueueHandle_t cmdQ, evQ;
static SemaphoreHandle_t stMutex;
static Status st;
static volatile uint32_t lastHeartbeat = 0;

enum Trick : uint8_t { T_WAG = 0, T_NOD, T_SHAKE_HEAD, T_PAW, T_STRETCH, T_DANCE, T_COUNT };
static const char* TRICK_NAMES[T_COUNT] = {"wag_tail", "nod", "shake_head", "shake_paw", "stretch", "dance"};
static const float TRICK_DUR[T_COUNT] = {2.0f, 1.6f, 1.6f, 3.8f, 2.8f, 4.0f};

enum ActType : uint8_t { A_IDLE, A_TRANSITION, A_WALK, A_TRICK };

struct Action {
  ActType type = A_IDLE;
  uint32_t id = 0;
  char name[16] = "idle";
  float t = 0, dur = 0;
  Pose from, to;
  kin::PoseId toId = kin::POSE_STAND;
  bool silent = false;  // 内部过渡, 不发 done
  // walk
  kin::GaitParams g;
  float cycles = 0, cyc = 0, stopAt = -1;
  char stopMsg[40] = "";
  // trick
  uint8_t trick = 0;
};

static Action act;
static bool pendingWalk = false;
static Action walkAfter;          // 先站起来再走
static Pose cur;                  // 当前命令的足端位置
static kin::PoseId resting = kin::POSE_LIE;
static float headPan = 0, headTilt = 0, tail = 0;
static bool balanceOn = false, fallen = false, lowBatHandled = false;
static float balP = 0, balR = 0;
static uint32_t fallSince = 0, critSince = 0;
static bool lastTouch = false, obstacleReported = false, hbReported = false;

const char* trickNames() { return "wag_tail,nod,shake_head,shake_paw,stretch,dance"; }

static void emit(EvType t, uint32_t id, bool ok, const char* msg) {
  Event e{t, id, ok, ""};
  strncpy(e.msg, msg ? msg : "", sizeof e.msg - 1);
  xQueueSend(evQ, &e, 0);
}

static void finish(bool ok, const char* msg) {
  if (!act.silent && act.id) emit(EV_DONE, act.id, ok, msg);
  act.type = A_IDLE;
  act.id = 0;
  strcpy(act.name, "idle");
}

static void startTransition(kin::PoseId to, float dur, uint32_t id, const char* name, bool silent) {
  act.type = A_TRANSITION;
  act.id = id;
  act.silent = silent;
  strncpy(act.name, name, sizeof act.name - 1);
  act.t = 0;
  act.from = cur;
  act.to = kin::pose(to);
  act.toId = to;
  // 位移越大过渡越慢: 最大脚移动距离 / 160 mm/s, 至少 dur
  float maxd = 0;
  for (int i = 0; i < 4; i++)
    maxd = fmaxf(maxd, hypotf(act.to.f[i].x - cur.f[i].x, act.to.f[i].z - cur.f[i].z));
  act.dur = fmaxf(dur, maxd / 160.0f);
}

static void enableTorqueFrom(kin::PoseId p) {
  // 从"趴下"姿态上电: 舵机不知道当前位置, 选一个最接近自然瘫软的姿态
  cur = kin::pose(p);
  for (int i = 0; i < 4; i++) {
    LegAngles a = kin::legIK(cur.f[i], LEG_L1, LEG_L2);
    servos::setJoint(i * 2, a.hip);
    servos::setJoint(i * 2 + 1, a.knee);
  }
  servos::snapAll();
  servos::update(0);
  servos::setTorque(true);
  resting = p;
  fallen = false;
}

static bool standing() { return act.type == A_IDLE && resting == kin::POSE_STAND; }

static void startWalk(const Cmd& c) {
  Action w;
  w.type = A_WALK;
  w.id = c.id;
  strncpy(w.name, "walk", sizeof w.name - 1);
  int speed = (int)c.b;
  if (speed < 0) speed = 0;
  if (speed > 2) speed = 2;
  static const float P[3] = {0.8f, 0.6f, 0.45f}, S[3] = {30.f, 45.f, 60.f};
  w.g.period_s = P[speed];
  w.g.stride_mm = S[speed];
  w.g.dir = 1;
  w.g.turn = 0;
  const char* d = c.name;
  if (!strcmp(d, "backward")) w.g.dir = -1;
  else if (!strcmp(d, "left")) w.g.turn = 1;
  else if (!strcmp(d, "right")) w.g.turn = -1;
  else if (!strcmp(d, "forward_left")) w.g.turn = 0.5f;
  else if (!strcmp(d, "forward_right")) w.g.turn = -0.5f;
  w.cycles = constrain(c.a, 1.0f, 20.0f);
  w.cyc = 0;
  w.stopAt = -1;
  w.stopMsg[0] = 0;
  if (standing() || act.type == A_WALK) {
    act = w;
  } else {  // 先站起来
    walkAfter = w;
    pendingWalk = true;
    startTransition(kin::POSE_STAND, 0.6f, 0, "stand", true);
  }
}

static void requestStop(const char* why) {
  if (act.type == A_WALK) {
    if (act.stopAt < 0) {
      act.stopAt = act.cyc;
      strncpy(act.stopMsg, why, sizeof act.stopMsg - 1);
    }
  } else if (act.type != A_IDLE) {
    // 过渡/把戏: 冻结在当前位置
    finish(false, why);
    pendingWalk = false;
  }
}

static void handle(const Cmd& c) {
  const sensors::Data& s = sensors::get();
  switch (c.type) {
    case CMD_STOP:
      pendingWalk = false;
      requestStop("stopped");
      break;
    case CMD_TORQUE:
      if (c.flag) {
        if (!servos::torque()) enableTorqueFrom(kin::POSE_LIE);
      } else {
        servos::setTorque(false);
        act.type = A_IDLE;
      }
      break;
    case CMD_BALANCE:
      balanceOn = c.flag;
      break;
    case CMD_HEAD:
      headPan = c.a;
      headTilt = c.b;
      face::setLook((int8_t)(-c.a / 6), (int8_t)(-c.b / 4));
      if (c.id) emit(EV_DONE, c.id, true, "");
      break;
    case CMD_POSE: {
      int p = kin::poseFromName(c.name);
      if (p < 0) {
        emit(EV_DONE, c.id, false, "unknown pose");
        break;
      }
      if (!servos::torque()) {
        if (fallen && (fabsf(s.pitch) > 25 || fabsf(s.roll) > 25)) {
          emit(EV_DONE, c.id, false, "fallen, please put me upright");
          break;
        }
        enableTorqueFrom(kin::POSE_LIE);
      }
      pendingWalk = false;
      startTransition((kin::PoseId)p, 0.6f, c.id, c.name, false);
      break;
    }
    case CMD_WALK:
      if (!servos::torque() || fallen) {
        emit(EV_DONE, c.id, false, "motors off");
        break;
      }
      if (s.vbat > 3.0f && s.vbat < VBAT_WARN) {
        emit(EV_DONE, c.id, false, "battery low");
        break;
      }
      if (strcmp(c.name, "forward") == 0 && s.dist_mm > 0 && s.dist_mm < OBSTACLE_MM) {
        emit(EV_DONE, c.id, false, "obstacle ahead");
        break;
      }
      hbReported = false;
      obstacleReported = false;
      startWalk(c);
      break;
    case CMD_TRICK: {
      int t = -1;
      for (int i = 0; i < T_COUNT; i++)
        if (!strcmp(c.name, TRICK_NAMES[i])) t = i;
      if (t < 0) {
        emit(EV_DONE, c.id, false, "unknown trick");
        break;
      }
      if (!servos::torque()) enableTorqueFrom(kin::POSE_LIE);
      pendingWalk = false;
      act.type = A_TRICK;
      act.id = c.id;
      act.silent = false;
      act.trick = t;
      act.t = 0;
      act.dur = TRICK_DUR[t];
      act.from = cur;
      strncpy(act.name, c.name, sizeof act.name - 1);
      break;
    }
    case CMD_RAW:
      servos::setTorque(true);
      act.type = A_IDLE;
      servos::writeRaw((uint8_t)c.a, c.b);
      break;
    case CMD_OFFSET:
      servos::setOffset((uint8_t)c.a, c.b);
      break;
    case CMD_SAVE_OFFSETS:
      servos::saveOffsets();
      if (c.id) emit(EV_DONE, c.id, true, "saved");
      break;
  }
}

// 小把戏: 返回 true 表示结束. 输出脚位置/头/尾
static bool trickStep(float t, Pose& out, float& pan, float& tilt, float& tl) {
  const float TAU = 6.2831853f;
  const Pose& STAND = kin::pose(kin::POSE_STAND);
  const Pose& SIT = kin::pose(kin::POSE_SIT);
  const Pose& PAW = kin::pose(kin::POSE_SIT_PAW);
  const Pose& BOW = kin::pose(kin::POSE_BOW);
  out = act.from;
  switch (act.trick) {
    case T_WAG:
      tl = 35 * sinf(TAU * 3 * t);
      break;
    case T_NOD:
      tilt = -12 * sinf(TAU * 2 * t);
      break;
    case T_SHAKE_HEAD:
      pan = 25 * sinf(TAU * 2 * t);
      break;
    case T_PAW:
      if (t < 0.7f) out = kin::lerp(act.from, SIT, t / 0.7f);
      else if (t < 1.2f) out = kin::lerp(SIT, PAW, (t - 0.7f) / 0.5f);
      else if (t < 3.2f) {
        out = PAW;
        out.f[FR].z += 10 * sinf(TAU * 2 * (t - 1.2f));
        tl = 25 * sinf(TAU * 3 * t);
      } else out = kin::lerp(PAW, SIT, (t - 3.2f) / 0.6f);
      if (t >= act.dur) resting = kin::POSE_SIT;
      break;
    case T_STRETCH:
      if (t < 0.8f) out = kin::lerp(act.from, BOW, t / 0.8f);
      else if (t < 2.0f) {
        out = BOW;
        tl = 30 * sinf(TAU * 2.5f * t);
        tilt = 15;
      } else out = kin::lerp(BOW, STAND, (t - 2.0f) / 0.8f);
      if (t >= act.dur) resting = kin::POSE_STAND;
      break;
    case T_DANCE: {
      Pose base = (t < 0.6f) ? kin::lerp(act.from, STAND, t / 0.6f) : STAND;
      float k = t < 0.6f ? 0 : fminf(1.0f, fminf(t - 0.6f, act.dur - t) / 0.4f);
      out = base;
      float bob = 10 * k * sinf(TAU * 1.5f * t);
      float rock = 8 * k * sinf(TAU * 0.75f * t);
      for (int i = 0; i < 4; i++) out.f[i].z += bob + (i < 2 ? rock : -rock);
      tl = 35 * k * sinf(TAU * 3 * t);
      pan = 20 * k * sinf(TAU * 0.75f * t);
      if (t >= act.dur) resting = kin::POSE_STAND;
      break;
    }
  }
  return t >= act.dur;
}

static void controlTask(void*) {
  TickType_t lastWake = xTaskGetTickCount();
  const float dt = 1.0f / CONTROL_HZ;
  cur = kin::pose(kin::POSE_LIE);
  for (;;) {
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(1000 / CONTROL_HZ));
    uint32_t now = millis();
    sensors::update(dt);
    const sensors::Data& s = sensors::get();

    Cmd c;
    while (xQueueReceive(cmdQ, &c, 0) == pdTRUE) handle(c);

    // ---------------- 安全 ----------------
    bool tilted = fabsf(s.pitch) > TILT_FALL_DEG || fabsf(s.roll) > TILT_FALL_DEG;
    if (s.imu_ok && tilted && servos::torque()) {
      if (!fallSince) fallSince = now;
      if (now - fallSince > 200) {
        servos::setTorque(false);
        fallen = true;
        if (act.type != A_IDLE) finish(false, "fell over");
        pendingWalk = false;
        emit(EV_FALL, 0, false, "fell over, motors off");
        face::set(face::DIZZY);
      }
    } else {
      fallSince = 0;
    }
    if (s.vbat > 3.0f && s.vbat < VBAT_CRITICAL) {
      if (!critSince) critSince = now;
      if (now - critSince > 5000 && !lowBatHandled) {
        lowBatHandled = true;
        emit(EV_LOW_BATTERY, 0, false, "battery critical, lying down");
        startTransition(kin::POSE_LIE, 1.0f, 0, "lie", true);
        face::set(face::SLEEPY);
      }
    } else {
      critSince = 0;
      if (s.vbat > VBAT_WARN) lowBatHandled = false;
    }
    if (act.type == A_WALK) {
      bool fwd = act.g.dir > 0 && fabsf(act.g.turn) < 0.6f;
      if (fwd && s.dist_mm > 0 && s.dist_mm < OBSTACLE_MM && !obstacleReported) {
        obstacleReported = true;
        emit(EV_OBSTACLE, act.id, false, "obstacle ahead");
        requestStop("obstacle ahead");
      }
      if (now - lastHeartbeat > HEARTBEAT_TIMEOUT_MS && !hbReported) {
        hbReported = true;
        emit(EV_HEARTBEAT_LOST, act.id, false, "lost brain heartbeat");
        requestStop("heartbeat lost");
      }
    }
    // 摸头: 空闲时自己摇尾巴
    if (s.touch && !lastTouch) {
      emit(EV_TOUCH, 0, true, "head touched");
      if (act.type == A_IDLE && servos::torque()) {
        act.type = A_TRICK;
        act.id = 0;
        act.silent = true;
        act.trick = T_WAG;
        act.t = 0;
        act.dur = TRICK_DUR[T_WAG];
        act.from = cur;
        strcpy(act.name, "wag_tail");
        face::set(face::HAPPY);
      }
    }
    lastTouch = s.touch;

    // ---------------- 动作 ----------------
    float pan = headPan, tilt = headTilt, tl = 0;
    switch (act.type) {
      case A_IDLE:
        break;
      case A_TRANSITION:
        act.t += dt;
        cur = kin::lerp(act.from, act.to, act.t / act.dur);
        if (act.t >= act.dur) {
          resting = act.toId;
          finish(true, "");
          if (pendingWalk) {
            pendingWalk = false;
            act = walkAfter;
          }
        }
        break;
      case A_WALK: {
        act.cyc += dt / act.g.period_s;
        float amp = fminf(1.0f, fminf(act.cyc / 0.5f, (act.cycles - act.cyc) / 0.5f));
        if (act.stopAt >= 0) amp = fminf(amp, 1.0f - (act.cyc - act.stopAt) / 0.5f);
        if (amp <= 0 || act.cyc >= act.cycles) {
          cur = kin::pose(kin::POSE_STAND);
          resting = kin::POSE_STAND;
          finish(act.stopAt < 0, act.stopMsg);
        } else {
          float phase = act.cyc - floorf(act.cyc);
          cur = kin::trot(act.g, phase, amp);
          tl = 12 * sinf(6.2831853f * act.cyc);  // 走路时尾巴自然摆
        }
        break;
      }
      case A_TRICK: {
        Pose p;
        bool done = trickStep(act.t, p, pan, tilt, tl);
        act.t += dt;
        cur = p;
        if (done) {
          if (act.silent) face::set(face::NORMAL);
          finish(true, "");
        }
        break;
      }
    }

    // ---------------- 平衡 (仅静止站立时) ----------------
    Pose out = cur;
    if (balanceOn && standing() && s.imu_ok) {
      balP = constrain(balP + 1.5f * s.pitch * dt, -15.0f, 15.0f);
      balR = constrain(balR + 1.5f * s.roll * dt, -15.0f, 15.0f);
    } else {
      balP *= 0.95f;
      balR *= 0.95f;
    }
    for (int i = 0; i < 4; i++) {
      bool front = i < 2, left = (i == FL || i == RL);
      out.f[i].z += (front ? balP : -balP) + (left ? balR : -balR);
    }

    // ---------------- 输出到舵机 ----------------
    if (servos::torque()) {
      for (int i = 0; i < 4; i++) {
        LegAngles a = kin::legIK(out.f[i], LEG_L1, LEG_L2);
        servos::setJoint(i * 2, a.hip);
        servos::setJoint(i * 2 + 1, a.knee);
      }
      servos::setJoint(J_NECK_PAN, pan);
      servos::setJoint(J_NECK_TILT, tilt);
      servos::setJoint(J_TAIL, tl);
      servos::update(dt);
    }
    face::update(now);

    // ---------------- 状态快照 ----------------
    if (xSemaphoreTake(stMutex, 0) == pdTRUE) {
      strncpy(st.pose, kin::poseName(resting), sizeof st.pose - 1);
      strncpy(st.action, act.name, sizeof st.action - 1);
      st.action_id = act.id;
      st.busy = act.type != A_IDLE || pendingWalk;
      st.torque = servos::torque();
      st.balance = balanceOn;
      st.fallen = fallen;
      st.s = s;
      for (int j = 0; j < J_COUNT; j++) st.joints[j] = servos::joint(j);
      xSemaphoreGive(stMutex);
    }
  }
}

void begin() {
  cmdQ = xQueueCreate(16, sizeof(Cmd));
  evQ = xQueueCreate(32, sizeof(Event));
  stMutex = xSemaphoreCreateMutex();
  memset(&st, 0, sizeof st);
  strcpy(st.pose, "lie");
  strcpy(st.action, "idle");
  lastHeartbeat = millis();
  xTaskCreatePinnedToCore(controlTask, "control", 8192, nullptr, 4, nullptr, 1);
}

bool post(const Cmd& c) { return xQueueSend(cmdQ, &c, pdMS_TO_TICKS(20)) == pdTRUE; }
bool nextEvent(Event& e) { return xQueueReceive(evQ, &e, 0) == pdTRUE; }
Status status() {
  Status copy;
  xSemaphoreTake(stMutex, portMAX_DELAY);
  copy = st;
  xSemaphoreGive(stMutex);
  return copy;
}
void heartbeat() { lastHeartbeat = millis(); }

}  // namespace motion
