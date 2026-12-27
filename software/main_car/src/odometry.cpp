#include "odometry.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

static float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

float Odometry::normalizeDeg(float deg) {
  // 归一化到 (-180, 180]
  float d = fmodf(deg, 360.0f);
  if (d <= -180.0f) d += 360.0f;
  if (d > 180.0f) d -= 360.0f;
  return d;
}

Odometry::Odometry(const OdoConfig& cfg)
  : cfg_(cfg), x_(0), y_(0), heading_(0), dist_(0) {
  float circumference = (float)M_PI * cfg_.wheelDiameterM;
  metersPerCount_ = cfg_.encoderCountsPerRev > 0
      ? circumference / cfg_.encoderCountsPerRev : 0.0f;
}

void Odometry::reset() {
  x_ = y_ = heading_ = dist_ = 0.0f;
}

void Odometry::update(int32_t deltaLeft, int32_t deltaRight) {
  float dl = (float)deltaLeft * metersPerCount_;
  float dr = (float)deltaRight * metersPerCount_;
  float ds = (dl + dr) * 0.5f;                 // 本周期前进距离
  float dtheta = (dr - dl) / cfg_.wheelTrackM; // 差速转角，弧度（逆时针为正）

  // 以当前朝向积分到世界坐标（+x 为航向 0 的常规数学系内部表示）。
  // 对外 headingDeg 用赛题约定（+y=0 顺时针正），此处内部仍用弧度积分后转换。
  heading_ += dtheta;                          // rad
  x_ += ds * cosf(heading_);
  y_ += ds * sinf(heading_);
  dist_ += fabsf(ds);
}

void Odometry::setHeadingFromImu(float yawDeg) {
  // 赛题 yaw（+y=0 顺时针正）-> 内部数学角（+x=0 逆时针正）：
  // math = 90° - yaw。只校正朝向，不改位移。
  float mathDeg = 90.0f - yawDeg;
  heading_ = normalizeDeg(mathDeg) * (float)M_PI / 180.0f;
}

float Odometry::headingDeg() const {
  // 内部 heading_ 以弧度存储；对外按接口契约返回角度（数学角 +x=0 逆时针正，(-180,180]）。
  return normalizeDeg(heading_ * 180.0f / (float)M_PI);
}

YawHoldController::YawHoldController(const TurnConfig& cfg)
  : cfg_(cfg), settled_(false), timedOut_(false),
    settleMs_(0), elapsed_(0), error_(0) {}

void YawHoldController::reset() {
  settled_ = false;
  timedOut_ = false;
  settleMs_ = 0;
  elapsed_ = 0;
  error_ = 0;
}

YawHoldController::Duty YawHoldController::update(
    float yawNowDeg, float yawTargetDeg, uint32_t dtMs) {
  Duty out = {0.0f, 0.0f};
  if (settled_ || timedOut_) return out;

  elapsed_ += dtMs;
  float err = Odometry::normalizeDeg(yawTargetDeg - yawNowDeg);
  error_ = err;

  if (fabsf(err) <= cfg_.settleDeg) {
    settleMs_ += dtMs;
    if (settleMs_ >= cfg_.settleHoldMs) {
      settled_ = true;
      return out;
    }
  } else {
    settleMs_ = 0;
  }

  if (elapsed_ >= cfg_.timeoutMs) {
    timedOut_ = true;
    return out;
  }

  // 死区内不加控制，避免抖动；死区外按误差比例给差速。
  float duty = 0.0f;
  if (fabsf(err) > cfg_.deadbandDeg) {
    duty = clampf(cfg_.kp * err, -cfg_.maxDuty, cfg_.maxDuty);
  }
  // 原地旋转：err>0（目标顺时针）=> 右轮反转、左轮正转。
  out.left = duty;
  out.right = -duty;
  return out;
}
