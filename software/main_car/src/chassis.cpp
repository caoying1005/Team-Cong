#include "chassis.h"
#include "config.h"
#include "control.h"
#include "hardware.h"
#include <Arduino.h>

namespace {
DriveConfig makeConfig() {
  PidConfig linePid{LINE_PID_KP, LINE_PID_KI, LINE_PID_KD, 1.0f, 1.0f};
  PidConfig speedPid{SPEED_PID_KP, SPEED_PID_KI, SPEED_PID_KD, 80.0f, 85.0f};
  return DriveConfig{TARGET_SPEED_MPS, WHEEL_DIAMETER_M, WHEEL_TRACK_M,
                     ENCODER_COUNTS_PER_REV, (float)SPEED_FF_DUTY,
                     LINE_MAX_STEER, (float)LOST_LINE_TIMEOUT_MS,
                     linePid, speedPid};
}
LineFollowerController follower(makeConfig());
}

void ChassisController::begin() {
  motorStop();
  lastMs_ = millis();
  lastEncL_ = (uint32_t)encoderLeft();
  lastEncR_ = (uint32_t)encoderRight();
  leftCps_ = rightCps_ = 0.0f;
  lostLine_ = false;
  follower.reset();
}

void ChassisController::stop() {
  motorStop();
  follower.reset();
  leftCps_ = rightCps_ = 0.0f;
  lostLine_ = false;
}

void ChassisController::update() {
#if HARDWARE_ENABLED
  const uint32_t now = millis();
  const uint32_t elapsed = now - lastMs_;
  if (elapsed < CONTROL_PERIOD_MS) return;
  lastMs_ = now;

  const int32_t encL = encoderLeft();
  const int32_t encR = encoderRight();
  const int32_t deltaL = encL - (int32_t)lastEncL_;
  const int32_t deltaR = encR - (int32_t)lastEncR_;
  lastEncL_ = (uint32_t)encL;
  lastEncR_ = (uint32_t)encR;
  leftCps_ = (float)deltaL * 1000.0f / elapsed;
  rightCps_ = (float)deltaR * 1000.0f / elapsed;

  GrayReading gray;
  if (!readGray(gray)) {
    stop();
    lostLine_ = true;
    return;
  }
  const DriveCommand cmd = follower.update((float)gray.error / 1000.0f,
                                            leftCps_, rightCps_,
                                            gray.lineValid, gray.blackDetected,
                                            (float)elapsed);
  lostLine_ = cmd.lostLine;
  motorSet(cmd.leftDuty, cmd.rightDuty);
#else
  stop();
#endif
}

float ChassisController::steering() const {
  return follower.steering();
}
