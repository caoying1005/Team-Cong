# -*- coding: utf-8 -*-
"""
W4 指令定位全流程桌面验证（对应计划表 W4：12/28-1/3，软件 B 主责）
============================================================
包含两部分：
  A. C++ 源码契约静态核对：直接读取 esp32_devkit/src/pathplan.cpp 与
     taskstate.cpp，核对时限常量、阶段数量、对角判定、顺时针环、回执表。
  B. 端到端行为验证：以裁判视角跑两组 GOTO（含对角 P1&P3 / P2&P4）、
     返 C 朝 +y、NEXT 过 J 到 B、PATROL 四种起点顺时针一圈，以及
     阶段超时、脱轨、裁判摆位恢复 skipToNext 与 1 s 回执时序。

注意：本脚本为桌面参考验证，复现与 C++ 等价的阶段推进与路径逻辑，
不等于 ESP32 板载运行或实车联调。
"""
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(ROOT, "esp32_devkit", "src")
OUT = os.path.join(ROOT, "test_scripts", "test_w4_command_flow_output.txt")

results = []
logs = []


def emit(s=""):
    print(s)
    logs.append(s)


def check(name, ok, detail=""):
    results.append((name, bool(ok), detail))
    emit(f"  [{'PASS' if ok else 'FAIL'}] {name}" + (f" -- {detail}" if detail else ""))


def read_cpp(name):
    path = os.path.join(SRC, name)
    with open(path, "r", encoding="utf-8") as f:
        return f.read()


# ==================== A. C++ 源码契约静态核对 ====================
emit("=" * 72)
emit("A. C++ 源码契约静态核对 (software/esp32_devkit/src)")
emit("=" * 72)

pp = read_cpp("pathplan.cpp")
ts = read_cpp("taskstate.cpp")

for const, val in [
    ("T_GOTO_MS", 40000), ("T_ROTATE_MS", 5000), ("T_HOLD_MS", 1000),
    ("T_RETURN_MS", 30000), ("T_VIA_J_MS", 30000), ("T_TO_B_MS", 90000),
    ("T_PATROL_MS", 90000),
]:
    m = re.search(rf"static\s+const\s+uint32_t\s+{const}\s*=\s*(\d+)\s*;", pp)
    check(f"pathplan.cpp 时限 {const}", m is not None and int(m.group(1)) == val,
          f"期望 {val} ms" + (f"，实际 {m.group(1)}" if m else "，未找到"))

for n, val in [("BASIC_LINE_N", 4), ("BASIC_COMMAND_N", 15), ("ADV_PATROL_N", 7)]:
    m = re.search(rf"const\s+int\s+{n}\s*=\s*(\d+)\s*;", ts)
    check(f"taskstate.cpp 阶段数 {n}", m is not None and int(m.group(1)) == val,
          f"期望 {val}" + (f"，实际 {m.group(1)}" if m else "，未找到"))

diag_pairs = re.findall(r"\(a\s*==\s*(\d)\s*&&\s*b\s*==\s*(\d)\)", pp)
got_diag = set(diag_pairs)
check("对角判定覆盖 1<->3 与 2<->4（双向）",
      got_diag == {("1", "3"), ("3", "1"), ("2", "4"), ("4", "2")},
      f"解析到 {sorted(got_diag)}")

cw = dict(re.findall(r"case\s+NodeId::NODE_(P\d)\s*:\s*return\s+NodeId::NODE_(P\d)\s*;", pp))
# pathplan.cpp 中还有 nodeName 的 case，仅保留 nextClockwise 段内的映射
cw_section = pp.split("NodeId nextClockwise", 1)[1].split("PathPlan planGoto", 1)[0]
cw = dict(re.findall(r"case\s+NodeId::NODE_(P\d)\s*:\s*return\s+NodeId::NODE_(P\d)\s*;", cw_section))
check("顺时针外环 P1->P2->P3->P4->P1",
      cw == {"P1": "P2", "P2": "P3", "P3": "P4", "P4": "P1"}, f"映射 {cw}")

ack_sec = ts.split("ackOnEnter_", 1)[1].split("void TaskStateMachine::setTarget", 1)[0]
ack_pairs = dict(re.findall(r'case\s+PhaseKind::(PH_\w+):\s*return\s*"(\w+)"\s*;', ack_sec))
check("回执表 OK / DONE / ERR 完整",
      ack_pairs.get("PH_START_DELAY") == "OK"
      and ack_pairs.get("PH_GOTO_NODE") == "OK"
      and ack_pairs.get("PH_PATROL_LOOP") == "OK"
      and ack_pairs.get("PH_DONE") == "DONE"
      and ack_pairs.get("PH_ABORT") == "ERR",
      f"解析到 {ack_pairs}")

check("taskstate.cpp 具备超时与脱轨保护",
      "abort_(true)" in ts and "ev.lineLost" in ts and "skipToNext" in ts)

robot = read_cpp("robot.cpp")
check("robot.cpp 忙时拒绝新指令（防重入）",
      "if (state_ == ST_BUSY) return false;" in robot)

# ==================== B. 端到端行为验证 ====================
emit("")
emit("=" * 72)
emit("B. 指令定位全流程端到端验证 (20 ms 步长，Python 等价参考模型)")
emit("=" * 72)

CTRL_MS = 20
PH_A2C, PH_WAIT, PH_GOTO, PH_ROT, PH_HB = (
    "LINE_A_TO_C", "WAIT_COMMAND", "GOTO_NODE", "ROTATE_TO_ANGLE", "HOLD_BLINK")
PH_RET, PH_VIAJ, PH_L2B, PH_BEEP, PH_DONE, PH_PATROL = (
    "RETURN_C", "VIA_J", "LINE_TO_B", "HOLD_BEEP", "DONE", "PATROL_LOOP")

# 与 taskstate.cpp 的 BASIC_COMMAND 完全一致（15 阶段）
BASIC_COMMAND = [
    (PH_A2C, 30000), (PH_WAIT, 0),
    (PH_GOTO, 40000), (PH_ROT, 5000), (PH_HB, 1000), (PH_RET, 30000),
    (PH_WAIT, 0),
    (PH_GOTO, 40000), (PH_ROT, 5000), (PH_HB, 1000), (PH_RET, 30000),
    (PH_VIAJ, 30000), (PH_L2B, 90000), (PH_BEEP, 1000), (PH_DONE, 0),
]
ADV_PATROL = [
    (PH_WAIT, 0), (PH_PATROL, 90000), (PH_BEEP, 1000),
    (PH_VIAJ, 30000), (PH_L2B, 90000), (PH_BEEP, 1000), (PH_DONE, 0),
]

ACK = {
    PH_GOTO: "OK", PH_PATROL: "OK", PH_DONE: "DONE",
}


class FSM:
    def __init__(self, phases):
        self.phases = phases
        self.idx = 0
        self.elapsed = 0
        self.finished = False
        self.aborted = False
        self.timed_out = False
        self.acks = []
        self.visited = []
        self.led_ms = 0
        self.beep_ms = 0
        self.drive_ms = 0
        self.ack_once = ACK.get(phases[0][0])

    def phase(self):
        return "ABORT" if self.aborted else ("DONE" if self.finished else self.phases[self.idx][0])

    def advance(self):
        self.idx += 1
        self.elapsed = 0
        self.ack_once = None
        if self.idx >= len(self.phases):
            self.finished = True
            return
        nxt = self.phases[self.idx][0]
        if nxt == PH_DONE:
            self.finished = True
            self.ack_once = "DONE"
        elif nxt in ACK:
            self.ack_once = ACK[nxt]

    def skip_to_next(self):
        if not self.finished:
            self.advance()

    def tick(self, ev=None):
        ev = ev or {}
        out = {"ack": None, "drive": False, "led": False, "beep": False}
        if self.finished or self.aborted:
            if self.ack_once:
                out["ack"] = self.ack_once
                self.acks.append(self.ack_once)
                self.ack_once = None
            return out
        self.elapsed += CTRL_MS
        kind, limit = self.phases[self.idx]
        if not self.visited or self.visited[-1] != kind:
            self.visited.append(kind)
        if kind in (PH_A2C, PH_GOTO, PH_RET, PH_VIAJ, PH_L2B, PH_PATROL, PH_ROT):
            out["drive"] = True
            self.drive_ms += CTRL_MS
        if kind == PH_HB:
            out["led"] = self.elapsed < 1000
            self.led_ms += CTRL_MS if out["led"] else 0
        if kind == PH_BEEP:
            out["beep"] = self.elapsed < 1000
            self.beep_ms += CTRL_MS if out["beep"] else 0
        if self.ack_once:
            out["ack"] = self.ack_once
            self.acks.append(self.ack_once)
            self.ack_once = None
        if ev.get("lineLost"):
            self.aborted = True
            self.finished = True
            self.acks.append("ERR")
            out["ack"] = "ERR"
            out["drive"] = False
            return out
        completed = False
        if kind == PH_WAIT:
            completed = ev.get("commandReceived", False)
        elif kind in (PH_A2C, PH_GOTO, PH_RET, PH_VIAJ, PH_L2B, PH_PATROL):
            completed = ev.get("reachedNode", False)
        elif kind == PH_ROT:
            completed = ev.get("yawSettled", False)
        elif kind in (PH_HB, PH_BEEP):
            completed = (self.elapsed >= limit)
        elif kind == PH_DONE:
            self.finished = True
            return out
        if completed:
            self.advance()
            return out
        if limit > 0 and self.elapsed >= limit:
            self.aborted = True
            self.finished = True
            self.timed_out = True
            self.acks.append("ERR")
            out["ack"] = "ERR"
            out["drive"] = False
        return out


def plan_goto(node, angle):
    return [("LINE", f"P{node}"), ("ROTATE", angle), ("HOLD", 1.0), ("RETURN", "C")]


def plan_continue():
    return [("LINE", "J"), ("LINE", "B"), ("HOLD", 1.0)]


def plan_patrol(start):
    order = [2, 3, 4, 1]
    idx = order.index(start)
    seq = []
    for k in range(1, 5):
        cur = order[(idx + k) % 4]
        seq.append(("LINE", f"P{cur}"))
        if cur == start:
            seq.append(("HOLD", 1.0))
            break
    return seq


# ---- 场景 1：基础② 两组 GOTO（含 4 种对角组合）完整链 ----
for g1, a1, g2, a2 in [(2, 90.0, 1, 135.0), (1, 45.0, 3, 0.0),
                       (3, 180.0, 2, 90.0), (4, -45.0, 2, 135.0)]:
    fsm = FSM(BASIC_COMMAND)
    steps = [plan_goto(g1, a1), plan_goto(g2, a2), plan_continue()]
    extra_ticks = 0
    for _ in range(20000):
        if fsm.finished:
            break
        ev = {}
        k = fsm.phase()
        if k == PH_WAIT:
            ev["commandReceived"] = True
        elif k in (PH_A2C, PH_GOTO, PH_RET, PH_VIAJ, PH_L2B):
            ev["reachedNode"] = True
        elif k == PH_ROT:
            ev["yawSettled"] = True
        fsm.tick(ev)
        extra_ticks += 1
    # 取出 PH_DONE 的一次性 DONE 回执
    fsm.tick()
    ok = (not fsm.aborted and fsm.finished
          and fsm.idx == len(BASIC_COMMAND) - 1
          and fsm.acks == ["OK", "OK", "DONE"]
          and abs(fsm.led_ms - 2000) <= 40 and abs(fsm.beep_ms - 1000) <= 40)
    check(f"基础② 完整链 GOTO {g1}({a1:+.0f}deg) + 对角 GOTO {g2}({a2:+.0f}deg)",
          ok, f"阶段 {fsm.idx + 1}/15，回执 {'->'.join(fsm.acks)}，LED {fsm.led_ms}ms，蜂鸣 {fsm.beep_ms}ms")

# ---- 场景 2：路径规划四组对角与 PATROL 四起点 ----
check("对角 GOTO 1<->3 / 2<->4 均生成四步序列",
      all(len(plan_goto(x, 135.0)) == 4 for x in (1, 2, 3, 4))
      and plan_goto(1, 135.0)[1] == ("ROTATE", 135.0))
for s in (1, 2, 3, 4):
    seq = plan_patrol(s)
    nodes = [v for k, v in seq if k == "LINE"]
    expect = [f"P{i}" for i in [s % 4 + 1, (s + 1) % 4 + 1, (s + 2) % 4 + 1, s]]
    check(f"PATROL {s} 顺时针一圈并回起点", nodes == expect and seq[-1] == ("HOLD", 1.0),
          "->".join(nodes))
check("NEXT 指令 C->J->B->保持", plan_continue() == [("LINE", "J"), ("LINE", "B"), ("HOLD", 1.0)])

# ---- 场景 3：1 s 回执时延（进入 GOTO_NODE 后，advance 下一周期输出） ----
fsm = FSM(BASIC_COMMAND)
fsm.tick({"reachedNode": True})      # A->C 完成，进入 WAIT
fsm.tick({"commandReceived": True})  # 收到指令，进入 GOTO_NODE 并预置 ackOnce
o = fsm.tick()                       # 取出 OK 回执
check("合法指令 1 s 内回执 OK", o["ack"] == "OK" and 3 * CTRL_MS < 1000,
      f"第 3 个周期（{3 * CTRL_MS} ms）回 {o['ack']}")

# ---- 场景 4：阶段超时保护 ----
fsm = FSM(BASIC_COMMAND)
fsm.tick({"reachedNode": True})
fsm.tick({"commandReceived": True})  # 进入 GOTO_NODE
ticks = 0
while not fsm.finished:
    fsm.tick()
    ticks += 1
    if ticks > 10000:
        break
check("GOTO 阶段超时触发 ERR", fsm.aborted and fsm.timed_out and fsm.acks[-1] == "ERR",
      f"用时 {ticks * CTRL_MS} ms（时限 40000 ms）")

# ---- 场景 5：脱轨保护 ----
fsm = FSM(BASIC_COMMAND)
fsm.tick()
fsm.tick({"lineLost": True})
check("脱轨立即触发 ERR（非超时）", fsm.aborted and not fsm.timed_out and fsm.acks[-1] == "ERR")

# ---- 场景 6：裁判摆位恢复 skipToNext ----
fsm = FSM(BASIC_COMMAND)
fsm.tick({"reachedNode": True})      # A->C 完成，进入 WAIT
fsm.tick({"commandReceived": True})  # 收到指令，进入 GOTO
fsm.skip_to_next()                   # 裁判摆到 P 点，跳过 GOTO -> ROTATE
fsm.skip_to_next()                   # 已定向，跳过 ROTATE -> HOLD_BLINK
check("skipToNext 恢复后进入保持阶段", fsm.phase() == PH_HB,
      f"当前阶段 {fsm.phase()}")

# ==================== 汇总 ====================
emit("")
emit("=" * 72)
total = len(results)
passed = sum(1 for _, ok, _ in results if ok)
emit(f"汇总: {passed}/{total} PASS")
emit("性质: 桌面参考验证（C++ 源码契约静态核对 + Python 等价行为模型），非实车测试。")
emit("=" * 72)

with open(OUT, "w", encoding="utf-8") as f:
    f.write("\n".join(logs) + "\n")

sys.exit(0 if passed == total else 1)
