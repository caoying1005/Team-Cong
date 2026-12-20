#include "pathplan.h"

// 时限来自赛题评分表（ms）：到节点 40000、旋转 5000、保持 1000、
// 返 C 30000、经 J 30000、到 B 90000、巡逻一圈 90000。
static const uint32_t T_GOTO_MS     = 40000;
static const uint32_t T_ROTATE_MS   = 5000;
static const uint32_t T_HOLD_MS     = 1000;
static const uint32_t T_RETURN_MS   = 30000;
static const uint32_t T_VIA_J_MS    = 30000;
static const uint32_t T_TO_B_MS     = 90000;
static const uint32_t T_PATROL_MS   = 90000;

static void push(PathPlan& p, MoveKind k, NodeId n, float a, uint32_t t) {
  if (p.count >= 16) return;
  p.steps[p.count++] = PathStep{k, n, a, t};
}

NodeId nodeFromNumber(uint8_t n) {
  switch (n) {
    case 1: return NodeId::NODE_P1;
    case 2: return NodeId::NODE_P2;
    case 3: return NodeId::NODE_P3;
    case 4: return NodeId::NODE_P4;
    default: return NodeId::NODE_INVALID;
  }
}

const char* nodeName(NodeId id) {
  switch (id) {
    case NodeId::NODE_A:  return "A";
    case NodeId::NODE_C:  return "C";
    case NodeId::NODE_J:  return "J";
    case NodeId::NODE_P1: return "P1";
    case NodeId::NODE_P2: return "P2";
    case NodeId::NODE_P3: return "P3";
    case NodeId::NODE_P4: return "P4";
    case NodeId::NODE_B:  return "B";
    default:              return "?";
  }
}

bool isDiagonal(uint8_t a, uint8_t b) {
  return (a == 1 && b == 3) || (a == 3 && b == 1) ||
         (a == 2 && b == 4) || (a == 4 && b == 2);
}

NodeId nextClockwise(NodeId id) {
  switch (id) {
    case NodeId::NODE_P1: return NodeId::NODE_P2;
    case NodeId::NODE_P2: return NodeId::NODE_P3;
    case NodeId::NODE_P3: return NodeId::NODE_P4;
    case NodeId::NODE_P4: return NodeId::NODE_P1;
    default:              return NodeId::NODE_INVALID;
  }
}

PathPlan planGoto(uint8_t node, float angleDeg) {
  PathPlan p = {{}, 0};
  NodeId target = nodeFromNumber(node);
  if (target == NodeId::NODE_INVALID) return p;

  push(p, MoveKind::MOVE_LINE,   target,     0.0f,    T_GOTO_MS);   // C → P
  push(p, MoveKind::MOVE_ROTATE, target,     angleDeg, T_ROTATE_MS); // 原地转到目标角
  push(p, MoveKind::MOVE_HOLD,   target,     angleDeg, T_HOLD_MS);   // 停 1 s + LED 闪烁
  push(p, MoveKind::MOVE_RETURN, NodeId::NODE_C, 0.0f, T_RETURN_MS); // 返 C 朝 +y
  return p;
}

PathPlan planContinue() {
  PathPlan p = {{}, 0};
  push(p, MoveKind::MOVE_LINE, NodeId::NODE_J, 0.0f, T_VIA_J_MS);  // C → J
  push(p, MoveKind::MOVE_LINE, NodeId::NODE_B, 0.0f, T_TO_B_MS);   // J → Q1–Q4 → B
  push(p, MoveKind::MOVE_HOLD, NodeId::NODE_B, 0.0f, T_HOLD_MS);   // 停 1 s + 蜂鸣
  return p;
}

PathPlan planPatrol(uint8_t startNode) {
  PathPlan p = {{}, 0};
  NodeId cur = nodeFromNumber(startNode);
  if (cur == NodeId::NODE_INVALID) return p;

  // 顺时针绕一圈：每到一个节点记录一次通过（不要求停车），最后回起点停车。
  for (int i = 0; i < 4; ++i) {
    cur = nextClockwise(cur);
    bool backToStart = (cur == nodeFromNumber(startNode));
    push(p, MoveKind::MOVE_LINE, cur, 0.0f, T_PATROL_MS);
    if (backToStart) {
      push(p, MoveKind::MOVE_HOLD, cur, 0.0f, T_HOLD_MS);
      break;
    }
  }
  return p;
}
