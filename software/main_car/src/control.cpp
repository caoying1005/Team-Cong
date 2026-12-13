#include "control.h"

PidController::PidController(const PidConfig &cfg) : cfg_(cfg) {}

void PidController::reset() {
  integral_ = 0.0f;
  prevError_ = 0.0f;
  hasPrev_ = false;
}

float PidController::update(float error, float dt) {
  if (dt <= 0.0f) return 0.0f;
  const float dts = dt * 0.001f;

  // 条件积分抗饱和：只有输出未顶到限幅时才继续累积。
  const float derivative = hasPrev_ ? (error - prevError_) / dts : 0.0f;
  const float candidateIntegral = integral_ + error * dts;
  const float candidate = cfg_.kp * error + cfg_.ki * candidateIntegral +
                          cfg_.kd * derivative;
  if (candidate > -cfg_.outputLimit && candidate < cfg_.outputLimit) {
    integral_ = candidateIntegral;
  }
  integral_ = integral_ > cfg_.integralLimit ? cfg_.integralLimit : integral_;
  integral_ = integral_ < -cfg_.integralLimit ? -cfg_.integralLimit : integral_;

  prevError_ = error;
  hasPrev_ = true;
  const float out = cfg_.kp * error + cfg_.ki * integral_ + cfg_.kd * derivative;
  return out > cfg_.outputLimit ? cfg_.outputLimit :
         out < -cfg_.outputLimit ? -cfg_.outputLimit : out;
}

LineFollowerController::LineFollowerController(const DriveConfig &cfg)
    : cfg_(cfg), linePid_(cfg.linePid),
      leftSpeedPid_(cfg.speedPid), rightSpeedPid_(cfg.speedPid) {}

float LineFollowerController::clamp_(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

void LineFollowerController::reset() {
  linePid_.reset();
  leftSpeedPid_.reset();
  rightSpeedPid_.reset();
  steering_ = 0.0f;
  leftTargetCps_ = 0.0f;
  rightTargetCps_ = 0.0f;
  lostMs_ = 0.0f;
}

int LineFollowerController::dutyFromPid_(float pidOutput, float feedforward,
                                         int maxDuty) {
  const int duty = (int)(feedforward + pidOutput + (pidOutput >= 0 ? 0.5f : -0.5f));
  return duty < 0 ? 0 : (duty > maxDuty ? maxDuty : duty);
}

DriveCommand LineFollowerController::update(float lineError, float leftCps,
                                            float rightCps, bool lineValid,
                                            bool edgeDetected, float dtMs) {
  DriveCommand cmd{0, 0, lineValid, edgeDetected, false};

  // 黑边线保护：宁可停车，也不能继续压线。
  if (edgeDetected) {
    reset();
    cmd.lostLine = true;
    return cmd;
  }

  if (!lineValid) {
    lostMs_ += dtMs;
    // 丢线期间短时按最后方向低速寻找；超过时限立即停车。
    if (lostMs_ >= cfg_.lostLineTimeoutMs) {
      reset();
      cmd.lostLine = true;
      return cmd;
    }
  } else {
    lostMs_ = 0.0f;
  }

  lineError = clamp_(lineError, -1.0f, 1.0f);
  steering_ = clamp_(linePid_.update(lineError, dtMs), -cfg_.maxSteer, cfg_.maxSteer);

  const float countsPerMetre = cfg_.encoderCountsPerWheelRev /
                               (3.14159265f * cfg_.wheelDiameterM);
  const float baseCps = cfg_.targetSpeedMps * countsPerMetre;
  // 偏差左负右正：赛道偏左时 steering<0，应左轮减速、右轮加速。
  leftTargetCps_ = baseCps * (1.0f + steering_);
  rightTargetCps_ = baseCps * (1.0f - steering_);

  const float leftCorrection = leftSpeedPid_.update(leftTargetCps_ - leftCps, dtMs);
  const float rightCorrection = rightSpeedPid_.update(rightTargetCps_ - rightCps, dtMs);
  cmd.leftDuty = dutyFromPid_(leftCorrection, cfg_.speedFeedforwardDuty, 255);
  cmd.rightDuty = dutyFromPid_(rightCorrection, cfg_.speedFeedforwardDuty, 255);
  return cmd;
}
