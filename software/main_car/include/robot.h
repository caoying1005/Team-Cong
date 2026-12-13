#pragma once
#include "command.h"
#include <Arduino.h>

// 任务状态机
enum RobotState {
  ST_IDLE = 0,   // 待命，已回 READY
  ST_BUSY,       // 执行中，已回 OK
  ST_DONE        // 完成，已回 DONE，等待回 READY
};

class Robot {
 public:
  void begin();
  bool canAccept() const;           // 当前是否可接受新指令（非 BUSY）
  bool start(const Command &cmd);   // 接受指令并启动任务；忙时拒绝
  void update();                    // 非阻塞推进，须在 loop 中反复调用
  RobotState state() const { return state_; }
 private:
  RobotState state_;
  Command cmd_;
  uint32_t t_start_;
  uint32_t t_done_;
  uint32_t t_limit_;
  void finish_();                   // 任务完成：回 DONE
  void runAction_();                // 真实驱动接口占位（硬件到货后填充）
};
