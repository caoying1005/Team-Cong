#pragma once
#include <stdint.h>

// 任务状态机 v1 —— 纯算法层，不依赖 Arduino，便于在电脑上仿真验证时序。
// 用于把赛题三段任务的阶段序列、超时保护、脱轨保护和蜂鸣/LED/回执时序固化下来。
// 固件接入时由 robot.cpp 把本模块的输出 TaskAction 映射到真实驱动。
//
// 赛题时限（ms）：起步 2000、A→C 30000、GOTO 到位 40000、返 C 30000、
// 经 J 30000、巡线到 B 90000、巡逻一圈 90000、停车保持/蜂鸣 1000、全程 90000。

enum class PhaseKind {
  PH_IDLE = 0,
  PH_START_DELAY,      // 起步延时：2 s 内起步并蜂鸣约 1 s
  PH_LINE_A_TO_C,      // 沿红线从 A 到 C 待命（不蜂鸣）
  PH_WAIT_COMMAND,     // 等待蓝牙指令（由 commandReceived 事件推进）
  PH_GOTO_NODE,        // 沿田字道路到指定 P 节点（40 s）
  PH_ROTATE_TO_ANGLE,  // 原地旋转到目标角（+y 为 0° 顺时针正）
  PH_HOLD_BLINK,       // 停车保持 1 s + LED 闪烁 1 s（指令定位）
  PH_HOLD_BEEP,        // 停车保持 1 s + 蜂鸣 1 s（巡线/巡逻终点）
  PH_RETURN_C,         // 返回 C 并朝 +y 停车（30 s）
  PH_VIA_J,            // 经 J 点接入（30 s）
  PH_PATROL_LOOP,      // 顺时针外环一圈（90 s）
  PH_LINE_TO_B,        // 经 Q1–Q4 到 B 停车（90 s）
  PH_DONE,             // 任务完成
  PH_ABORT             // 超时/脱轨失败
};

// 单个阶段配置。timeoutMs=0 表示不按超时推进（由事件推进）。
struct PhaseSpec {
  PhaseKind kind;
  uint32_t timeoutMs;
  uint8_t targetNode;   // GOTO 目标节点 1..4，运行时可被 setTarget 覆盖
  float targetAngle;    // 目标角，运行时可被 setTarget 覆盖
};

// 一个控制周期的外部输入事件（由传感器/解析器提供）。
struct TaskEvent {
  bool reachedNode;     // 已到达当前阶段目标节点
  bool yawSettled;      // 原地旋转已收敛到目标角
  bool commandReceived; // 收到新的合法蓝牙指令
  bool lineLost;        // 脱线（持续丢失）
  bool edgeTouch;       // 触及黑边线（压线，记录但不立即失败）
};

// 一个控制周期的输出动作（由固件映射到电机/蜂鸣器/LED/蓝牙回执）。
struct TaskAction {
  bool drive;           // 本周期是否驱动电机推进当前阶段
  bool beep;            // 蜂鸣器开
  bool ledBlink;        // 车顶 LED 闪烁
  const char* ack;      // 非 null 表示本周期需发一次回执（OK/DONE/READY/ERR）
};

// 三段标准任务的阶段序列（供固件与仿真共用同一套定义）。
namespace MissionPlans {
extern const PhaseSpec BASIC_LINE[];      // 基础① 自主巡线
extern const int BASIC_LINE_N;
extern const PhaseSpec BASIC_COMMAND[];   // 基础② 指令定位（含两组 GOTO）
extern const int BASIC_COMMAND_N;
extern const PhaseSpec ADV_PATROL[];      // 提高② 巡逻
extern const int ADV_PATROL_N;
}

class TaskStateMachine {
 public:
  TaskStateMachine();

  // 装载阶段序列；指针需在任务运行期间保持有效（用静态表即可）。
  void load(const PhaseSpec* phases, int count);
  void begin();

  // 推进一个控制周期。dtMs 为本周期毫秒数，ev 为本周期事件。
  // 返回本周期应执行的动作。
  TaskAction tick(uint32_t dtMs, const TaskEvent& ev);

  // 裁判人工摆放后跳到下一阶段（不补记上一阶段移动分）。
  void skipToNext();

  // 运行时改写当前 GOTO/旋转阶段的目标（收到 GOTO 指令后调用）。
  void setTarget(uint8_t node, float angle);

  bool finished() const { return finished_; }
  bool aborted() const { return aborted_; }
  bool timedOut() const { return timedOut_; }
  PhaseKind phase() const;
  int phaseIndex() const { return idx_; }
  uint32_t phaseElapsedMs() const { return elapsed_; }
  uint32_t totalElapsedMs() const { return total_; }

 private:
  void advance_();
  void abort_(bool timedOut);
  const char* ackOnEnter_(PhaseKind k) const;

  const PhaseSpec* phases_;
  int count_;
  int idx_;
  uint32_t elapsed_;
  uint32_t total_;
  bool finished_;
  bool aborted_;
  bool timedOut_;
  const char* ackOnce_;
  uint8_t targetNode_;
  float targetAngle_;
};
