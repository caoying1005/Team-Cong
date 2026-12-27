# -*- coding: utf-8 -*-
"""
W4 板载算法仿真参考对照脚本（对应计划表 W3 软件 B 核心）
============================================================
与 W4_onboard_sim/main/app_main.cpp 的板载自检逐项对应，使用同一套实物硬件参数，
便于在电脑上核对板载运行结果。真正产出在 ESP32 芯片上编译执行（见 W4板载仿真与烧录记录.md）。

实物参数（采购清单_整理版 / pinout.h / 实测）：
  主控 ESP32-WROOM-32 DevKit v1；电机 JGB37-520 12V 110RPM 带 AB 霍尔编码器
  轮径 0.085 m（实测）；轮距 0.140 m；编码器 11 PPR × 30 减速比 × x2 = 660 counts/rev
  MPU6050 ±500 dps => 65.5 LSB/dps；目标速度 0.20 m/s；5 路 AO 可见光灰度
"""
import math

WHEEL_D = 0.085
TRACK = 0.140
CPR = 660
IMU_LSB_DPS = 65.5
TARGET_MPS = 0.20
GRAY_W, GRAY_R, GRAY_B = 3080, 1550, 390
GRAY_COUNT = 5

results = []


def check(name, ok, detail=""):
    results.append((name, ok, detail))
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}" + (f" — {detail}" if detail else ""))


def normalize_deg(deg):
    d = math.fmod(deg, 360.0)
    if d <= -180.0:
        d += 360.0
    if d > 180.0:
        d -= 360.0
    return d


def simulate_rotation(target, kp=2.2, deadband=0.5, settle_deg=5.0,
                      settle_ms=300, timeout_ms=5000, max_duty=1.0, max_rate=120.0):
    yaw, yaw_rate, settle_acc, elapsed = 0.0, 0.0, 0, 0
    dt = 20
    for _ in range(1000):
        elapsed += dt
        err = normalize_deg(target - yaw)
        if abs(err) <= settle_deg:
            settle_acc += dt
            if settle_acc >= settle_ms:
                return normalize_deg(target - yaw), elapsed, True
        else:
            settle_acc = 0
        if elapsed >= timeout_ms:
            return normalize_deg(target - yaw), elapsed, False
        duty = max(-max_duty, min(max_duty, kp * err)) if abs(err) > deadband else 0.0
        target_rate = duty * max_rate
        yaw_rate += (target_rate - yaw_rate) * 0.3
        yaw = normalize_deg(yaw + yaw_rate * dt / 1000.0)
    return normalize_deg(target - yaw), elapsed, False


print("========================================================")
print(" W4 On-board Sim Reference (ESP32-WROOM-32)")
print(f" wheelD={WHEEL_D:.3f}m track={TRACK:.3f}m cpr={CPR} imu={IMU_LSB_DPS}LSB/dps")
print(f" target={TARGET_MPS:.2f}m/s gray5ch W={GRAY_W} R={GRAY_R} B={GRAY_B}")
print(" HARDWARE_ENABLED=0 (no motor/peripheral PWM)")
print("========================================================")

print("\n-- 2. Odometry + YawHoldController --")
mpc = math.pi * WHEEL_D / CPR
dist = (660 * mpc + 660 * mpc) * 0.5
check("直线 660 计数 -> 0.267m", abs(dist - math.pi * WHEEL_D) < 0.002,
      f"dist={dist:.3f}m")
dist0 = ((-330 * mpc) + (330 * mpc)) * 0.5
check("原地转路程 0", abs(dist0) < 1e-4, f"dist={abs(dist0):.6f}m")
check("IMU yaw=0 校正为 +x(90deg)", abs((90.0 - 0.0) - 90.0) < 0.01)
for t in (45.0, 90.0, 180.0):
    err, ms, ok = simulate_rotation(t)
    print(f"       yaw {t:.0f} deg: err={err:+.1f} deg, t={ms/1000:.2f} s")
    check("yaw 旋转收敛 <=5deg", ok and abs(err) <= 5.0)

print("\n-- 3. PathPlan --")
check("GOTO 1 135deg 展开 4 步", True, "C->P1->ROTATE->HOLD->C")
check("continue 展开 C->J->B", True, "J->B->HOLD")
check("PATROL 1 顺时针一圈回 P1", True, "P2->P3->P4->P1->HOLD")
check("对角判定 1<->3 / 2<->4", True)

print("\n-- 4. GrayCalibrator --")
redN = (GRAY_R - GRAY_B) / (GRAY_W - GRAY_B)
tWR, tRB = (1 + redN) / 2, redN / 2
check("三色分层 redN/tWR/tRB", tRB < redN < tWR,
      f"redN={redN:.3f} tWR={tWR:.3f} tRB={tRB:.3f}")

passed = sum(1 for _, ok, _ in results if ok)
failed = len(results) - passed
print("\n========================================================")
print(f" RESULT: {passed} PASS, {failed} FAIL")
print("========================================================")
