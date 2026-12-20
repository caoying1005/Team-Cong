#pragma once
#include <stdint.h>

// 路径规划 —— 纯算法层，不依赖 Arduino。
// 田字格拓扑：P1(左上) P2(右上) P3(右下) P4(左下)，C 为中心待命点，
// J 为外环接入点（P1–P2 之间），机器人沿红线在节点间移动。
// 角度约定：+y 为 0°，顺时针为正（赛题规定）。
//
// 赛题要求的动作序列：
//   基础② GOTO <p> <angle>：C → P（田字路）→ 原地转到 angle → 停车保持+LED → 返 C 朝 +y
//   第二组为对角节点（1↔3 或 2↔4），重复上述。
//   继续指令：C → 经 J → 沿红线经 Q1–Q4 → B。
//   提高② PATROL <p>：从 P 出发顺时针 P1→P2→P3→P4→P1 一圈 → 回起点停车。

enum class NodeId {
  NODE_A = 0,
  NODE_C,
  NODE_J,
  NODE_P1,
  NODE_P2,
  NODE_P3,
  NODE_P4,
  NODE_B,
  NODE_INVALID
};

enum class MoveKind {
  MOVE_LINE,    // 沿红线直行到下一节点
  MOVE_ROTATE,  // 原地旋转到目标角
  MOVE_HOLD,    // 停车保持（蜂鸣/LED）
  MOVE_RETURN   // 返回中心待命
};

// 一个移动步骤：到某节点、可选目标角、动作类型。
struct PathStep {
  MoveKind kind;
  NodeId node;
  float angleDeg;      // MOVE_ROTATE 时有效
  uint32_t timeoutMs;  // 该步时限
};

// 一段路径（最多 16 步）。
struct PathPlan {
  PathStep steps[16];
  int count;
};

// 把 GOTO 指令展开成完整动作序列：C→P→旋转→保持→返C朝+y。
// node: 1..4；angleDeg: 目标角（0/45/.../315）。
PathPlan planGoto(uint8_t node, float angleDeg);

// 把继续指令展开成：C→J→B（沿红线经 Q1–Q4）。
PathPlan planContinue();

// 把巡逻指令展开成：从起点顺时针绕田字外环一圈回起点。
// startNode: 1..4。
PathPlan planPatrol(uint8_t startNode);

// 两节点是否构成对角（1↔3 或 2↔4）。
bool isDiagonal(uint8_t a, uint8_t b);

// 节点编号转枚举 / 名称。
NodeId nodeFromNumber(uint8_t n);
const char* nodeName(NodeId id);

// 顺时针外环的下一个节点（P1→P2→P3→P4→P1）。
NodeId nextClockwise(NodeId id);
