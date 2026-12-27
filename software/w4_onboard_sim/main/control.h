#pragma once
#include <stdint.h>

// 纯算法层：不依赖 Arduino，便于在电脑上做仿真与单元测试。
// 偏差约定：灰度 error < 0 表示赛道偏左，> 0 表示赛道偏右。

struct PidConfig {
  float kp;
  float ki;
  float kd;
  float integralLimit;
  float outputLimit;
};

class PidController {
 public:
  explicit PidController(const PidConfig &cfg);
  void reset();
  float update(float error, float dt);
  float integral() const { return integral_; }
 private:
  PidConfig cfg_;
  float integral_ = 0.0f;
  float prevError_ = 0.0f;
  bool hasPrev_ = false;
};

struct DriveConfig {
  float targetSpeedMps;       // 目标线速度，赛题基础目标 0.20 m/s
  float wheelDiameterM;
  float wheelTrackM;
  float encoderCountsPerWheelRev;
  float speedFeedforwardDuty;
  float maxSteer;             // 归一化转向上限，0..1
  float lostLineTimeoutMs;
  PidConfig linePid;
  PidConfig speedPid;
};

struct DriveCommand {
  int leftDuty;
  int rightDuty;
  bool lineValid;
  bool edgeDetected;
  bool lostLine;
};

class LineFollowerController {
 public:
  explicit LineFollowerController(const DriveConfig &cfg);
  void reset();
  // leftCps/rightCps：左右编码器计数/秒，正值均表示前进。
  DriveCommand update(float lineError, float leftCps, float rightCps,
                      bool lineValid, bool edgeDetected, float dtMs);
  float steering() const { return steering_; }
  float leftTargetCps() const { return leftTargetCps_; }
  float rightTargetCps() const { return rightTargetCps_; }
 private:
  DriveConfig cfg_;
  PidController linePid_;
  PidController leftSpeedPid_;
  PidController rightSpeedPid_;
  float steering_ = 0.0f;
  float leftTargetCps_ = 0.0f;
  float rightTargetCps_ = 0.0f;
  float lostMs_ = 0.0f;
  static float clamp_(float v, float lo, float hi);
  static int dutyFromPid_(float pidOutput, float feedforward, int maxDuty);
};
