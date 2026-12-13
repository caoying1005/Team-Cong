#include "robot.h"
#include "config.h"
#include "io.h"

void Robot::begin() {
  state_ = ST_IDLE;
  t_start_ = 0;
  t_done_ = 0;
  t_limit_ = 0;
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);
  chassis_.begin();
}

bool Robot::canAccept() const {
  return state_ != ST_BUSY && state_ != ST_LINE_FOLLOW;
}

bool Robot::startLineFollowing() {
#if HARDWARE_ENABLED
  if (state_ == ST_BUSY) return false;
  chassis_.begin();
  state_ = ST_LINE_FOLLOW;
  t_start_ = millis();
  t_limit_ = T_GOTO_LIMIT_MS;
  return true;
#else
  return false;
#endif
}

void Robot::stopLineFollowing() {
  chassis_.stop();
  if (state_ == ST_LINE_FOLLOW) state_ = ST_IDLE;
}

bool Robot::start(const Command &cmd) {
  if (cmd.type == CMD_ERR || cmd.type == CMD_NONE) return false;
  if (state_ == ST_BUSY) return false;         // 忙：拒绝新指令（避免重入打乱时序）

  cmd_ = cmd;
  t_start_ = millis();
  switch (cmd.type) {
    case CMD_GOTO:   t_limit_ = T_GOTO_LIMIT_MS;   break;
    case CMD_NEXT:   t_limit_ = T_NEXT_LIMIT_MS;   break;
    case CMD_PATROL: t_limit_ = T_PATROL_LIMIT_MS; break;
    default: return false;
  }
  state_ = ST_BUSY;
  return true;
}

void Robot::update() {
  uint32_t now = millis();

  // ---- LED 状态指示（非阻塞）----
  // IDLE 慢闪 1 s / BUSY 快闪 0.2 s / DONE 常亮 0.5 s
  static uint32_t t_led = 0;
  static bool led_on = false;
  uint32_t period = 1000;
  if (state_ == ST_BUSY) period = 200;
  if (state_ == ST_DONE) {
    digitalWrite(PIN_LED, HIGH);
  } else if (now - t_led >= period) {
    t_led = now;
    led_on = !led_on;
    digitalWrite(PIN_LED, led_on ? HIGH : LOW);
  }

  // ---- 状态机推进 ----
  if (state_ == ST_LINE_FOLLOW) {
    chassis_.update();
    if (chassis_.lostLine() || now - t_start_ >= t_limit_) {
      stopLineFollowing();
      sendAck("READY");
    }
    return;
  }

  if (state_ == ST_BUSY) {
    // 真实阶段限时保护：超时强制结束，防止卡死
    if (now - t_start_ >= t_limit_) {
      finish_();
      return;
    }
    // 无硬件时用定时模拟动作完成；硬件到货后改由 runAction_ 里的实际条件触发
    if (now - t_start_ >= T_SIM_ACTION_MS) {
      finish_();
      return;
    }
  } else if (state_ == ST_DONE) {
    if (now - t_done_ >= T_DONE_HOLD_MS) {
      sendAck("READY");       // 回到待命
      state_ = ST_IDLE;
    }
  }
}

void Robot::finish_() {
  chassis_.stop();
  runAction_();               // 执行/打印本次动作（占位）
  state_ = ST_DONE;
  t_done_ = millis();
  sendAck("DONE");
}

void Robot::runAction_() {
  // ===== 真实驱动占位区 =====
  // 硬件到货后在这里调用：循线 PID / 里程计+IMU yaw 闭环 / 电机 PWM。
  // 目前无传感器，仅打印动作描述作为验证。
  Serial.print("[ACT] ");
  switch (cmd_.type) {
    case CMD_GOTO:
      Serial.print("GOTO Q");
      Serial.print(cmd_.node);
      Serial.print(" yaw=");
      Serial.print(cmd_.angle, 1);
      Serial.println(" deg");
      break;
    case CMD_NEXT:
      Serial.println("NEXT (pass J)");
      break;
    case CMD_PATROL:
      Serial.print("PATROL Q");
      Serial.println(cmd_.node);
      break;
    default:
      break;
  }
}
