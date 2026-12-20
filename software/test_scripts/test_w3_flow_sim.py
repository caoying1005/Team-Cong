# -*- coding: utf-8 -*-
"""
W3 任务流程仿真（对应计划表 W3：12/21-12/27，软件 B 核心）
============================================================
用 Python 复现 W3 新增的三个纯算法模块，验证状态机/时序与路径逻辑：

  1) 任务状态机 v1：基础① 起步→Q1-Q4→B 停蜂鸣 的阶段推进与时序
  2) 超时保护与脱轨保护：各阶段超时触发 ERR、脱轨立即失败
  3) 里程计 + yaw 原地定向闭环：45°/90°/180° 旋转收敛到 ±5° 误差表
  4) 路径规划：GOTO 对角、返 C 朝 +y、经 J 到 B、PATROL 顺时针一圈

模块对应关系（同名 C++ 实现在 software/esp32_devkit）：
  taskstate.h/.cpp  —— 状态机阶段机与三段标准任务序列
  odometry.h/.cpp   —— 差速里程计与 YawHoldController
  pathplan.h/.cpp   —— planGoto/planContinue/planPatrol

注意：本脚本复现同一组算法公式做行为验证，属于仿真，不等于实物联调或实车测试。
角度约定 +y 为 0°、顺时针为正；P1 左上 / P2 右上 / P3 右下 / P4 左下。
"""
import math
import sys

# ============================ 时间/角度常量 ============================
T_START = 2000
T_A_TO_C = 30000
T_GOTO = 40000
T_ROTATE = 5000
T_HOLD = 1000
T_RETURN = 30000
T_VIA_J = 30000
T_TO_B = 90000
T_PATROL = 90000
CTRL_MS = 20

results = []


def check(name, ok, detail=""):
    results.append((name, ok, detail))
    tag = "PASS" if ok else "FAIL"
    print(f"  [{tag}] {name}" + (f" — {detail}" if detail else ""))


def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def normalize_deg(deg):
    d = math.fmod(deg, 360.0)
    if d <= -180.0:
        d += 360.0
    if d > 180.0:
        d -= 360.0
    return d


# ============================ 1. 任务状态机 ============================
# PhaseKind 用字符串表示，与 C++ 枚举一一对应。
PH_START = "START_DELAY"
PH_A2C = "LINE_A_TO_C"
PH_WAIT = "WAIT_COMMAND"
PH_GOTO = "GOTO_NODE"
PH_ROTATE = "ROTATE_TO_ANGLE"
PH_HOLD_BLINK = "HOLD_BLINK"
PH_HOLD_BEEP = "HOLD_BEEP"
PH_RETURN = "RETURN_C"
PH_VIAJ = "VIA_J"
PH_PATROL = "PATROL_LOOP"
PH_LINE2B = "LINE_TO_B"
PH_DONE = "DONE"

# 三段标准任务序列：(kind, timeoutMs)
BASIC_LINE = [
    (PH_START, 2000), (PH_LINE2B, 90000), (PH_HOLD_BEEP, 1000), (PH_DONE, 0)
]
BASIC_COMMAND = [
    (PH_A2C, 30000), (PH_WAIT, 0),
    (PH_GOTO, 40000), (PH_ROTATE, 5000), (PH_HOLD_BLINK, 1000), (PH_RETURN, 30000),
    (PH_WAIT, 0),
    (PH_GOTO, 40000), (PH_ROTATE, 5000), (PH_HOLD_BLINK, 1000), (PH_RETURN, 30000),
    (PH_VIAJ, 30000), (PH_LINE2B, 90000), (PH_HOLD_BEEP, 1000), (PH_DONE, 0)
]
ADV_PATROL = [
    (PH_WAIT, 0), (PH_PATROL, 90000), (PH_HOLD_BEEP, 1000),
    (PH_VIAJ, 30000), (PH_LINE2B, 90000), (PH_HOLD_BEEP, 1000), (PH_DONE, 0)
]


class MissionMachine:
    """复现 taskstate.cpp 的阶段推进、超时/脱轨保护、回执时序。"""

    def __init__(self, phases):
        self.phases = phases
        self.reset()

    def reset(self):
        self.idx = 0
        self.elapsed = 0
        self.total = 0
        self.finished = False
        self.aborted = False
        self.timed_out = False
        self.ack_log = []
        self.beep_ms = 0
        self.led_ms = 0
        self.drive_ms = 0
        self.ack_once = self._ack_on_enter(self.phases[0][0]) if self.phases else None

    def phase(self):
        if self.aborted:
            return "ABORT"
        if self.finished:
            return PH_DONE
        return self.phases[self.idx][0]

    def _advance(self):
        self.idx += 1
        self.elapsed = 0
        self.ack_once = None
        if self.idx >= len(self.phases):
            self.finished = True
            return
        self.ack_once = self._ack_on_enter(self.phases[self.idx][0])

    def _ack_on_enter(self, k):
        return {PH_START: "OK", PH_GOTO: "OK", PH_PATROL: "OK", PH_DONE: "DONE"}.get(k)

    def _abort(self, timed_out, out):
        self.aborted = True
        self.finished = True
        self.timed_out = timed_out
        out["ack"] = "ERR"
        out["drive"] = False

    def tick(self, dt, ev):
        out = {"drive": False, "beep": False, "led": False, "ack": None}
        if self.finished or self.aborted:
            if self.ack_once:
                out["ack"] = self.ack_once
                self.ack_once = None
            return out
        self.elapsed += dt
        self.total += dt
        kind, timeout = self.phases[self.idx]

        if kind == PH_START:
            out["beep"] = self.elapsed < 1000
        elif kind in (PH_A2C, PH_GOTO, PH_RETURN, PH_VIAJ, PH_LINE2B, PH_PATROL, PH_ROTATE):
            out["drive"] = True
        elif kind == PH_HOLD_BLINK:
            out["led"] = self.elapsed < 1000
        elif kind == PH_HOLD_BEEP:
            out["beep"] = self.elapsed < 1000

        if out["drive"]:
            self.drive_ms += dt
        if out["beep"]:
            self.beep_ms += dt
        if out["led"]:
            self.led_ms += dt

        if self.ack_once:
            out["ack"] = self.ack_once
            self.ack_once = None

        # 脱轨保护
        if ev.get("line_lost"):
            self._abort(False, out)
            return out

        completed = False
        if kind in (PH_START, PH_HOLD_BLINK, PH_HOLD_BEEP):
            completed = self.elapsed >= timeout
        elif kind == PH_WAIT:
            completed = ev.get("cmd", False)
        elif kind in (PH_A2C, PH_GOTO, PH_RETURN, PH_VIAJ, PH_LINE2B, PH_PATROL):
            completed = ev.get("reached", False)
        elif kind == PH_ROTATE:
            completed = ev.get("yaw_settled", False)
        elif kind == PH_DONE:
            self.finished = True
            return out

        if completed:
            self._advance()
            return out
        if timeout > 0 and self.elapsed >= timeout:
            self._abort(True, out)
        return out


def run_machine(phases, events_by_phase, max_ms=200000):
    """按阶段喂事件推进；events_by_phase[kind] 返回该阶段的 (用时ms, ev)。
    返回状态机对象。"""
    m = MissionMachine(phases)
    events = dict(events_by_phase)
    guard = 0
    while not m.finished and guard < max_ms // CTRL_MS:
        guard += 1
        kind = m.phase()
        if kind in (PH_DONE, "ABORT"):
            break
        if kind in events:
            wait_ms, ev = events[kind]
            # 在本阶段内等待 wait_ms 后触发事件
            elapsed = 0
            reached = False
            while elapsed < wait_ms and not m.finished:
                a = m.tick(CTRL_MS, {})
                if a["ack"]:
                    m.ack_log.append(a["ack"])
                elapsed += CTRL_MS
            if not m.finished:
                a = m.tick(CTRL_MS, ev)
                if a["ack"]:
                    m.ack_log.append(a["ack"])
        else:
            a = m.tick(CTRL_MS, {})
            if a["ack"]:
                m.ack_log.append(a["ack"])
    return m


# ============================ 2. 里程计 + yaw 定向 ============================
class YawHold:
    """复现 YawHoldController：P 控制 + 死区 + 收敛保持 + 超时。"""

    def __init__(self, kp=2.2, deadband=0.5, settle_deg=5.0, settle_ms=300,
                 max_duty=1.0, timeout_ms=5000):
        self.kp = kp
        self.deadband = deadband
        self.settle_deg = settle_deg
        self.settle_ms = settle_ms
        self.max_duty = max_duty
        self.timeout_ms = timeout_ms
        self.reset()

    def reset(self):
        self.settled = False
        self.timed_out = False
        self.settle_acc = 0
        self.elapsed = 0
        self.error = 0.0

    def update(self, yaw_now, yaw_target, dt):
        if self.settled or self.timed_out:
            return 0.0, 0.0
        self.elapsed += dt
        err = normalize_deg(yaw_target - yaw_now)
        self.error = err
        if abs(err) <= self.settle_deg:
            self.settle_acc += dt
            if self.settle_acc >= self.settle_ms:
                self.settled = True
                return 0.0, 0.0
        else:
            self.settle_acc = 0
        if self.elapsed >= self.timeout_ms:
            self.timed_out = True
            return 0.0, 0.0
        duty = 0.0
        if abs(err) > self.deadband:
            duty = clamp(self.kp * err, -self.max_duty, self.max_duty)
        return duty, -duty  # 原地转：左右反向


def simulate_rotation(target, kp=2.2):
    """用一阶电机模型仿真原地旋转：占空比→角速度→yaw，返回(最终误差, 用时, 收敛?)."""
    yaw = 0.0
    yaw_rate = 0.0
    yh = YawHold(kp=kp)
    dt = CTRL_MS
    max_rate = 120.0  # deg/s 原地转最大角速度（估计，需实测）
    for _ in range(1000):
        dl, dr = yh.update(yaw, target, dt)
        duty = dl  # 左轮占空比作为转向指令
        target_rate = duty * max_rate
        yaw_rate += (target_rate - yaw_rate) * 0.3  # 一阶响应
        yaw = normalize_deg(yaw + yaw_rate * dt / 1000.0)
        if yh.settled or yh.timed_out:
            return normalize_deg(target - yaw), yh.elapsed, yh.settled
    return normalize_deg(target - yaw), yh.elapsed, False


class Odometry:
    """复现差速里程计：编码器增量→位移，IMU yaw 校正航向。"""

    def __init__(self, wheel_d=0.085, track=0.140, cpr=660):
        self.wheel_d = wheel_d
        self.track = track
        self.mpc = math.pi * wheel_d / cpr
        self.reset()

    def reset(self):
        self.x = self.y = self.dist = 0.0
        self.heading = 0.0  # 数学角 rad (+x=0)

    def update(self, dl_cnt, dr_cnt):
        dl = dl_cnt * self.mpc
        dr = dr_cnt * self.mpc
        ds = (dl + dr) / 2.0
        dtheta = (dr - dl) / self.track
        self.heading += dtheta
        self.x += ds * math.cos(self.heading)
        self.y += ds * math.sin(self.heading)
        self.dist += abs(ds)

    def set_yaw(self, yaw_deg):
        # 赛题 yaw (+y=0 顺时针) -> 数学角 (+x=0 逆时针): 90 - yaw
        self.heading = math.radians(normalize_deg(90.0 - yaw_deg))


# ============================ 3. 路径规划 ============================
P = {1: "P1", 2: "P2", 3: "P3", 4: "P4"}


def is_diagonal(a, b):
    return (a, b) in ((1, 3), (3, 1), (2, 4), (4, 2))


def plan_goto(node, angle):
    return [("LINE", P[node]), ("ROTATE", angle), ("HOLD", P[node]), ("RETURN", "C")]


def plan_continue():
    return [("LINE", "J"), ("LINE", "B"), ("HOLD", "B")]


def plan_patrol(start):
    order = [1, 2, 3, 4, 1]
    i = order.index(start)
    seq = order[i + 1:] + order[1:i + 1]  # 顺时针一圈回到起点
    steps = [("LINE", P[n]) for n in seq]
    steps.append(("HOLD", P[start]))
    return [s for s in steps if s[1] != "P0"]


# ============================ 测试 1：基础① 状态机 ============================
print("\n【测试 1】基础① 自主巡线状态机时序")
m = run_machine(BASIC_LINE, {
    PH_START: (2000, {}),
    PH_LINE2B: (12000, {"reached": True}),  # 仿真 2 m 约 10 s，取 12 s 到 B
    PH_HOLD_BEEP: (1000, {}),
})
ok_finish = m.finished and not m.aborted and m.phase() == PH_DONE
ok_time = abs(m.drive_ms - 12000) < 100
ok_beep = 1900 <= m.beep_ms <= 2200  # 起步 1 s + 终点 1 s ≈ 2 s
check("基础① 阶段推进到 DONE", ok_finish, f"总用时 {m.total/1000:.1f}s")
check("巡线驱动时长正确", ok_time, f"drive={m.drive_ms/1000:.1f}s")
check("起步+终点蜂鸣约 2 s", ok_beep, f"beep={m.beep_ms/1000:.1f}s")
check("回执顺序 OK→DONE", m.ack_log[:2] == ["OK", "DONE"], str(m.ack_log))

# ============================ 测试 2：超时与脱轨保护 ============================
print("\n【测试 2】超时保护与脱轨保护")
m_to = run_machine(BASIC_LINE, {
    PH_START: (2000, {}),
    PH_LINE2B: (95000, {}),  # 不发生 reached，等到 90 s 超时
}, max_ms=200000)
check("巡线超时触发 ERR", m_to.aborted and m_to.timed_out and "ERR" in m_to.ack_log,
      f"aborted={m_to.aborted} timedOut={m_to.timed_out}")

m_lost = MissionMachine(BASIC_LINE)
m_lost.tick(CTRL_MS, {})
a = m_lost.tick(CTRL_MS, {"line_lost": True})
check("脱轨立即失败并回 ERR", m_lost.aborted and not m_lost.timed_out and a["ack"] == "ERR")

# ============================ 测试 3：yaw 旋转误差表 ============================
print("\n【测试 3】yaw 原地定向（45°/90°/180°）")
rot_results = {}
for target in (45, 90, 180):
    err, used, settled = simulate_rotation(target)
    rot_results[target] = (err, used, settled)
    check(f"旋转 {target}° 收敛到 ±5°", settled and abs(err) <= 5.0,
          f"误差 {err:+.1f}°，用时 {used/1000:.2f}s")

# ============================ 测试 4：里程计 ============================
print("\n【测试 4】差速里程计")
odo = Odometry()
# 左右各 660 计数 = 各转 1 圈，直线前进 πD ≈ 0.267 m
odo.update(660, 660)
check("直线位移 ≈ πD", abs(odo.dist - math.pi * 0.085) < 0.005,
      f"dist={odo.dist:.3f}m")
odo2 = Odometry()
# 左 -330 右 +330：原地转，位移 0
odo2.update(-330, 330)
check("原地旋转路程为 0", abs(odo2.dist) < 1e-6, f"dist={odo2.dist:.6f}m")
odo2.set_yaw(0.0)
check("IMU yaw 校正航向=+x", abs(math.degrees(odo2.heading) - 90.0) < 1e-6,
      f"heading={math.degrees(odo2.heading):.1f}°")

# ============================ 测试 5：路径规划 ============================
print("\n【测试 5】路径规划")
g = plan_goto(1, 135.0)
check("GOTO 1 135° 序列 C→P1→转→保持→返C",
      [s[0] for s in g] == ["LINE", "ROTATE", "HOLD", "RETURN"]
      and g[0][1] == "P1" and g[1][1] == 135.0 and g[3][1] == "C",
      str(g))
c = plan_continue()
check("继续指令 J→B→保持", [s[1] for s in c] == ["J", "B", "B"], str(c))
for start in (1, 2, 3, 4):
    pat = plan_patrol(start)
    nodes = [s[1] for s in pat if s[0] == "LINE"]
    check(f"PATROL {start} 顺时针一圈回起点",
          len(nodes) == 4 and nodes[-1] == P[start],
          " → ".join(nodes))
check("对角判定 1↔3 / 2↔4", is_diagonal(1, 3) and is_diagonal(2, 4)
      and not is_diagonal(1, 2))

# ============================ 测试 6：指令定位完整链 ============================
print("\n【测试 6】基础② 指令定位完整链")
m2 = run_machine(BASIC_COMMAND, {
    PH_A2C: (10000, {"reached": True}),
    PH_WAIT: (0, {"cmd": True}),
    PH_GOTO: (8000, {"reached": True}),
    PH_ROTATE: (1000, {"yaw_settled": True}),
    PH_HOLD_BLINK: (1000, {}),
    PH_RETURN: (8000, {"reached": True}),
    PH_VIAJ: (5000, {"reached": True}),
    PH_LINE2B: (12000, {"reached": True}),
    PH_HOLD_BEEP: (1000, {}),
})
check("基础② 走完两组 GOTO 到 DONE", m2.finished and not m2.aborted,
      f"阶段 {m2.idx}/{len(BASIC_COMMAND)}")
ok_led = 1900 <= m2.led_ms <= 2200  # 两组各 1 s LED 闪烁
check("两组 LED 各闪 1 s", ok_led, f"led={m2.led_ms/1000:.1f}s")
check("两组各回 OK", m2.ack_log.count("OK") >= 2, str(m2.ack_log))

# ============================ 汇总 ============================
print("\n" + "=" * 56)
npass = sum(1 for _, ok, _ in results if ok)
ntotal = len(results)
print(f"总计：{npass}/{ntotal} 通过")
print("旋转误差表（仿真）：")
for t in (45, 90, 180):
    err, used, ok = rot_results[t]
    print(f"  {t}° → 误差 {err:+.1f}°，用时 {used/1000:.2f}s，{'收敛' if ok else '未收敛'}")
print("注：以上为 Python 行为仿真，验证状态机时序与算法逻辑，不等于实物联调/实车测试。")
if npass != ntotal:
    sys.exit(1)
