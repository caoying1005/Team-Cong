#include "taskstate.h"

// 阶段序列中 timeoutMs 用赛题硬时限；保持/蜂鸣阶段用 1000 ms。
// targetNode/targetAngle 为占位，运行时由 setTarget 覆盖。
namespace MissionPlans {

// 基础① 自主巡线：起步蜂鸣 → 沿红线经 Q1–Q4 到 B → 停车蜂鸣 → 完成
const PhaseSpec BASIC_LINE[] = {
  {PhaseKind::PH_START_DELAY, 2000, 0, 0.0f},
  {PhaseKind::PH_LINE_TO_B,   90000, 0, 0.0f},
  {PhaseKind::PH_HOLD_BEEP,   1000, 0, 0.0f},
  {PhaseKind::PH_DONE,        0,    0, 0.0f}
};
const int BASIC_LINE_N = 4;

// 基础② 指令定位：A→C → 等指令 → 组1 GOTO/旋转/保持闪烁 → 返C → 组2 对角 → 返C → 经J → 到B → 完成
const PhaseSpec BASIC_COMMAND[] = {
  {PhaseKind::PH_LINE_A_TO_C,     30000, 0, 0.0f},
  {PhaseKind::PH_WAIT_COMMAND,    0,     0, 0.0f},
  {PhaseKind::PH_GOTO_NODE,       40000, 0, 0.0f},
  {PhaseKind::PH_ROTATE_TO_ANGLE, 5000,  0, 0.0f},
  {PhaseKind::PH_HOLD_BLINK,      1000,  0, 0.0f},
  {PhaseKind::PH_RETURN_C,        30000, 0, 0.0f},
  {PhaseKind::PH_WAIT_COMMAND,    0,     0, 0.0f},
  {PhaseKind::PH_GOTO_NODE,       40000, 0, 0.0f},
  {PhaseKind::PH_ROTATE_TO_ANGLE, 5000,  0, 0.0f},
  {PhaseKind::PH_HOLD_BLINK,      1000,  0, 0.0f},
  {PhaseKind::PH_RETURN_C,        30000, 0, 0.0f},
  {PhaseKind::PH_VIA_J,           30000, 0, 0.0f},
  {PhaseKind::PH_LINE_TO_B,       90000, 0, 0.0f},
  {PhaseKind::PH_HOLD_BEEP,       1000,  0, 0.0f},
  {PhaseKind::PH_DONE,            0,     0, 0.0f}
};
const int BASIC_COMMAND_N = 15;

// 提高② 巡逻：等指令 → 顺时针外环一圈 → 起点停车蜂鸣 → 经J(不经C) → 到B → 完成
const PhaseSpec ADV_PATROL[] = {
  {PhaseKind::PH_WAIT_COMMAND, 0,     0, 0.0f},
  {PhaseKind::PH_PATROL_LOOP,  90000, 0, 0.0f},
  {PhaseKind::PH_HOLD_BEEP,    1000,  0, 0.0f},
  {PhaseKind::PH_VIA_J,        30000, 0, 0.0f},
  {PhaseKind::PH_LINE_TO_B,    90000, 0, 0.0f},
  {PhaseKind::PH_HOLD_BEEP,    1000,  0, 0.0f},
  {PhaseKind::PH_DONE,         0,     0, 0.0f}
};
const int ADV_PATROL_N = 7;

}  // namespace MissionPlans

TaskStateMachine::TaskStateMachine()
  : phases_(nullptr), count_(0), idx_(0), elapsed_(0), total_(0),
    finished_(false), aborted_(false), timedOut_(false), ackOnce_(nullptr),
    targetNode_(0), targetAngle_(0.0f) {}

void TaskStateMachine::load(const PhaseSpec* phases, int count) {
  phases_ = phases;
  count_ = count;
  begin();
}

void TaskStateMachine::begin() {
  idx_ = 0;
  elapsed_ = 0;
  total_ = 0;
  finished_ = false;
  aborted_ = false;
  timedOut_ = false;
  // 首阶段若需回执（如起步/等待指令阶段）在此触发一次。
  ackOnce_ = (phases_ && count_ > 0) ? ackOnEnter_(phases_[0].kind) : nullptr;
}

PhaseKind TaskStateMachine::phase() const {
  if (aborted_) return PhaseKind::PH_ABORT;
  if (finished_) return PhaseKind::PH_DONE;
  if (!phases_ || count_ <= 0) return PhaseKind::PH_IDLE;
  return phases_[idx_].kind;
}

const char* TaskStateMachine::ackOnEnter_(PhaseKind k) const {
  switch (k) {
    case PhaseKind::PH_START_DELAY:  return "OK";
    case PhaseKind::PH_GOTO_NODE:    return "OK";
    case PhaseKind::PH_PATROL_LOOP:  return "OK";
    case PhaseKind::PH_DONE:         return "DONE";
    case PhaseKind::PH_ABORT:        return "ERR";
    default:                         return nullptr;
  }
}

void TaskStateMachine::setTarget(uint8_t node, float angle) {
  targetNode_ = node;
  targetAngle_ = angle;
}

void TaskStateMachine::abort_(bool timedOut) {
  aborted_ = true;
  finished_ = true;
  timedOut_ = timedOut;
  ackOnce_ = ackOnEnter_(PhaseKind::PH_ABORT);
}

void TaskStateMachine::advance_() {
  ++idx_;
  elapsed_ = 0;
  ackOnce_ = nullptr;
  if (idx_ >= count_) {
    finished_ = true;
    return;
  }
  PhaseKind next = phases_[idx_].kind;
  if (next == PhaseKind::PH_DONE) {
    finished_ = true;
    ackOnce_ = ackOnEnter_(PhaseKind::PH_DONE);  // DONE，随后由上层回 READY
  } else {
    const char* a = ackOnEnter_(next);
    if (a) ackOnce_ = a;
  }
}

void TaskStateMachine::skipToNext() {
  if (finished_ || !phases_) return;
  advance_();
}

TaskAction TaskStateMachine::tick(uint32_t dtMs, const TaskEvent& ev) {
  TaskAction out = {false, false, false, nullptr};

  // 完成/失败后不再驱动，回执只发一次。
  if (finished_ || aborted_) {
    if (ackOnce_) {
      out.ack = ackOnce_;
      ackOnce_ = nullptr;
    }
    return out;
  }
  if (!phases_ || count_ <= 0) return out;

  elapsed_ += dtMs;
  total_ += dtMs;

  const PhaseSpec& spec = phases_[idx_];
  const PhaseKind k = spec.kind;

  // 本周期默认动作：巡线/到点/巡逻阶段驱动；保持阶段停车。
  switch (k) {
    case PhaseKind::PH_START_DELAY:
      out.drive = false;
      out.beep = (elapsed_ < 1000);   // 起步蜂鸣约 1 s
      break;
    case PhaseKind::PH_LINE_A_TO_C:
    case PhaseKind::PH_GOTO_NODE:
    case PhaseKind::PH_RETURN_C:
    case PhaseKind::PH_VIA_J:
    case PhaseKind::PH_LINE_TO_B:
    case PhaseKind::PH_PATROL_LOOP:
      out.drive = true;
      break;
    case PhaseKind::PH_ROTATE_TO_ANGLE:
      out.drive = true;               // 原地差速旋转
      break;
    case PhaseKind::PH_HOLD_BLINK:
      out.drive = false;
      out.ledBlink = (elapsed_ < 1000);
      break;
    case PhaseKind::PH_HOLD_BEEP:
      out.drive = false;
      out.beep = (elapsed_ < 1000);
      break;
    case PhaseKind::PH_WAIT_COMMAND:
      out.drive = false;
      break;
    default:
      break;
  }

  // 一次性回执（进入阶段时产生）。
  if (ackOnce_) {
    out.ack = ackOnce_;
    ackOnce_ = nullptr;
  }

  // 压线记录：本阶段模型只做保护，不在此扣分（评分由赛后判读）。
  // 脱轨：视为失败。
  if (ev.lineLost) {
    abort_(false);
    out.drive = false;
    out.beep = false;
    out.ack = "ERR";
    return out;
  }

  // 阶段完成判定。
  bool completed = false;
  switch (k) {
    case PhaseKind::PH_START_DELAY:
    case PhaseKind::PH_HOLD_BLINK:
    case PhaseKind::PH_HOLD_BEEP:
      completed = (elapsed_ >= spec.timeoutMs);
      break;
    case PhaseKind::PH_WAIT_COMMAND:
      completed = ev.commandReceived;
      break;
    case PhaseKind::PH_GOTO_NODE:
    case PhaseKind::PH_LINE_A_TO_C:
    case PhaseKind::PH_RETURN_C:
    case PhaseKind::PH_VIA_J:
    case PhaseKind::PH_LINE_TO_B:
    case PhaseKind::PH_PATROL_LOOP:
      completed = ev.reachedNode;
      break;
    case PhaseKind::PH_ROTATE_TO_ANGLE:
      completed = ev.yawSettled;
      break;
    case PhaseKind::PH_DONE:
      finished_ = true;
      return out;
    default:
      break;
  }

  if (completed) {
    advance_();
    return out;  // 下一阶段从下一周期开始驱动
  }

  // 超时保护：时限到仍未完成则失败（WAIT_COMMAND/DONE 不设时限）。
  if (spec.timeoutMs > 0 && elapsed_ >= spec.timeoutMs) {
    abort_(true);
    out.drive = false;
    out.beep = false;
    out.ack = "ERR";
  }
  return out;
}
