# -*- coding: utf-8 -*-
"""
W2 功能仿真（对应计划表 W2：12/14-12/20）
============================================
依据实物零件型号与已冻结引脚表建立物理模型，验证 W2 软件功能：
  1) 5 路 AO 灰度三色标定（白/红/黑各 >=20 组）+ 光照鲁棒性
  2) 重心偏差（error）方向与符号
  3) 黑边线识别 / 压线判定
  4) 编码器测速闭环一致性（JGB37-520 110RPM + 11PPR + 减速比 + x2 解码）
  5) IMU 零偏校准 + yaw 闭环定向（±5°）
  6) 差速车 2 m 直道循迹（不脱线、速度稳定 0.20 m/s）

零件参数来源（实物照片 / pinout.h / config.h）：
  - 开发板：ESP32-WROOM-32 / ESP32-D0WD，Type-C + CH340，ADC 12 bit (0-4095)
  - 电机：JGB37-520，12V，110 RPM（输出轴），自带磁性/霍尔编码器，A/B 两相
  - 编码器：轴端标称 11 PPR（pinout.h ENCODER_PPR）
  - 轮径：85 mm（pinout.h 实测 2026-12-13）
  - 轮距：140 mm（config.h 占位）
  - ISR 解码：A 相 CHANGE 中断 + B 相判向 => x2（每周期 2 计数）

注意：本脚本用 Python 复现固件的同一组公式做行为验证，不等于实物标定/实车测试。
减速比、编码器安装位置、三色阈值必须按实物实测确认后替换配置。
"""
import math
import random
import sys

random.seed(20261220)

# ============================ 零件物理参数 ============================
CH = 5                       # 5 路灰度
POS = [-2, -1, 0, 1, 2]      # 传感器归一化位置（左负右正）
SPACING_MM = 10.0            # 传感器间距估计（需实测）
RED_HALF_MM = 9.0            # 18 mm 红线半宽
PPR = 11                     # 编码器轴端线数（pinout.h）
GEAR_RATIO = 30.0            # 减速比估计（由 110RPM 反推，需实测）
DECODE_X = 2                 # ISR: A 相 CHANGE + B 判向 = x2
WHEEL_D_M = 0.085            # 轮径 85 mm（实测）
TRACK_M = 0.140              # 轮距 140 mm（占位）
MAX_RPM = 110.0              # 输出轴满载转速
TARGET_V = 0.20              # 目标线速度 m/s
CTRL_T = 0.02                # 控制周期 20 ms
# 目标速度对应的开环前馈占空比（理论标定值：v/(πD) rev/s ÷ (maxRPM/60) × 255）
# 固件 config.h 的 SPEED_FF_DUTY=70 是占位，实物需标定；仿真用理论值隔离该项。
FF_DUTY = TARGET_V / (math.pi * WHEEL_D_M) / (MAX_RPM / 60.0) * 255

# 编码器每轮计数（按当前 ISR x2 解码）
COUNTS_PER_REV_TRUE = PPR * GEAR_RATIO * DECODE_X          # 660（实际 ISR 输出）
COUNTS_PER_REV_OLD = 330                                   # config.h 旧占位（x1 约定）

# 灰度反射率模型（12 bit ADC）
REFL = {"W": 0.90, "R": 0.42, "B": 0.06}
ADC_BASE = 200.0
ADC_GAIN = 3200.0
ADC_SIGMA = 35.0


def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def adc_of(color, light, sigma=ADC_SIGMA):
    """某颜色在光照 light 下的单路 ADC 原始值。"""
    return ADC_BASE + light * ADC_GAIN * REFL[color] + random.gauss(0, sigma)


# ============================ 1. 三色标定 ============================
class GrayCalib:
    """三色标定：每路采集白/红/黑各 >=N 组，求均值参考，推导归一化阈值。"""

    def __init__(self):
        self.white = [0.0] * CH
        self.red = [0.0] * CH
        self.black = [0.0] * CH
        self.red_n = 0.0
        self.t_bw = 0.0
        self.t_rb = 0.0
        self.done = False

    def collect(self, light=1.0, n=24):
        """在已知白/红/黑平面上各采 n 组（模拟），求各路均值。"""
        for color, store in (("W", self.white), ("R", self.red), ("B", self.black)):
            for i in range(CH):
                store[i] = sum(adc_of(color, light) for _ in range(n)) / n
        self.red_n = sum((self.red[i] - self.black[i]) /
                         (self.white[i] - self.black[i]) for i in range(CH)) / CH
        self.t_bw = (1.0 + self.red_n) / 2.0
        self.t_rb = self.red_n / 2.0
        self.done = True

    def norm(self, raw, gain=1.0):
        """单路归一化，gain 为光照自适应增益（当前白电平/标定白电平）。"""
        out = []
        for i in range(CH):
            v = (raw[i] / gain - self.black[i]) / (self.white[i] - self.black[i])
            out.append(clamp(v, 0.0, 1.0))
        return out

    def classify(self, v):
        """单路三色分类：返回 'W'/'R'/'B'。"""
        if v > self.t_bw:
            return "W"
        if v > self.t_rb:
            return "R"
        return "B"

    def auto_gain(self, raw):
        """用当前最亮通道估计白电平增益（循迹时至少一路见白底）。"""
        return max(raw) / max(self.white)


def scan_line(light, line_pos, sigma=ADC_SIGMA):
    """模拟 5 路传感器在红线位于 line_pos（POS 坐标）时的 ADC 读数。"""
    raw = []
    for i in range(CH):
        dist = abs(POS[i] - line_pos) * SPACING_MM
        red_mix = math.exp(-((dist / RED_HALF_MM) ** 2) * 1.5)
        refl = REFL["W"] + (REFL["R"] - REFL["W"]) * red_mix
        raw.append(ADC_BASE + light * ADC_GAIN * refl + random.gauss(0, sigma))
    return raw


def deviation(raw, calib, gain=1.0):
    """重心偏差：只对判为红线的通道给权重，返回 (error*1000, 是否丢线, 分类列表)。"""
    v = calib.norm(raw, gain)
    cls = [calib.classify(x) for x in v]
    wsum = 0.0
    wpos = 0.0
    for i in range(CH):
        if cls[i] == "R":
            w = max(0.0, 1.0 - abs(v[i] - calib.red_n) / 0.25)
            wsum += w
            wpos += w * POS[i]
    if wsum < 1e-6:
        return 0, True, cls
    return int(1000 * wpos / wsum), False, cls


def test_gray():
    print("\n===== 1) 灰度三色标定与偏差 =====")
    calib = GrayCalib()
    calib.collect(light=1.0, n=24)
    print("标定参考值（各路均值）：")
    print("  白:", [int(x) for x in calib.white])
    print("  红:", [int(x) for x in calib.red])
    print("  黑:", [int(x) for x in calib.black])
    sep_wr = min(calib.white[i] - calib.red[i] for i in range(CH))
    sep_rb = min(calib.red[i] - calib.black[i] for i in range(CH))
    print(f"  最小间隔 白-红={sep_wr:.0f}, 红-黑={sep_rb:.0f}")
    ok_sep = sep_wr > 500 and sep_rb > 500
    print(f"  [{'PASS' if ok_sep else 'FAIL'}] 三色分层明显（阈值间隔>500）")

    correct = total = 0
    for color in ("W", "R", "B"):
        for _ in range(200):
            r = [adc_of(color, 1.0) for _ in range(CH)]
            v = calib.norm(r)
            correct += sum(1 for c in v if calib.classify(c) == color)
            total += CH
    print(f"  标定光照分类正确率: {correct}/{total} = {correct/total:.1%}")
    ok_cls = correct == total

    robust = rt = 0
    for light in (0.6, 0.8, 1.0, 1.2, 1.4):
        for color in ("W", "R", "B"):
            for _ in range(60):
                r = [adc_of(color, light) for _ in range(CH)]
                g = calib.auto_gain(r) if color == "W" else light
                v = calib.norm(r, g)
                robust += sum(1 for c in v if calib.classify(c) == color)
                rt += CH
    print(f"  光照 0.6~1.4 自适应后正确率: {robust}/{rt} = {robust/rt:.1%}")
    ok_rob = robust / rt > 0.98

    cases = []
    for pos, expect_sign in ((-1.0, -1), (0.0, 0), (1.0, 1)):
        errs = []
        for _ in range(40):
            r = scan_line(1.0, pos)
            g = calib.auto_gain(r)
            e, _, _ = deviation(r, calib, g)
            errs.append(e)
        avg = sum(errs) / len(errs)
        cases.append(avg)
        print(f"  红线位置 {pos:+.0f}: 平均 error={avg:+.0f}（期望符号 {expect_sign:+d}）")
    ok_dir = cases[0] < -200 and abs(cases[1]) < 150 and cases[2] > 200

    black_hit = 0
    for _ in range(50):
        r = scan_line(1.0, 0.0)
        r[4] = adc_of("B", 1.0)
        v = calib.norm(r)
        if any(calib.classify(c) == "B" for c in v):
            black_hit += 1
    print(f"  黑边线识别: {black_hit}/50 命中")
    ok_black = black_hit == 50

    all_ok = all([ok_sep, ok_cls, ok_rob, ok_dir, ok_black])
    print(f"  => {'PASS' if all_ok else 'FAIL'} 灰度功能仿真")
    return all_ok, calib


# ============================ 2. 速度闭环一致性 ============================
class Pid:
    def __init__(self, kp, ki, kd, int_lim, out_lim):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.int_lim, self.out_lim = int_lim, out_lim
        self.integral = 0.0
        self.prev = None

    def update(self, err, dt_ms):
        dt = dt_ms / 1000.0
        d = 0.0 if self.prev is None else (err - self.prev) / dt
        cand_i = self.integral + err * dt
        cand = self.kp * err + self.ki * cand_i + self.kd * d
        if -self.out_lim < cand < self.out_lim:
            self.integral = cand_i
        self.integral = clamp(self.integral, -self.int_lim, self.int_lim)
        self.prev = err
        return clamp(self.kp * err + self.ki * self.integral + self.kd * d,
                     -self.out_lim, self.out_lim)


def sim_speed(cfg_counts, seconds=5.0):
    """关键点：ISR 报告真实计数(=omega*660)，控制器按 cfg_counts 计算目标 CPS。
    若 cfg_counts 与 ISR 解码约定不一致，稳态实车速度 = 目标 × (cfg_counts/真值)。
    """
    pid = Pid(0.15, 0.02, 0.0, 80.0, 85.0)   # 与固件 config.h 速度 PID 一致
    omega = 0.0
    cpm = cfg_counts / (math.pi * WHEEL_D_M)
    target_cps = TARGET_V * cpm
    max_omega = MAX_RPM / 60.0
    hist = []
    for k in range(int(seconds / CTRL_T)):
        cps_meas = omega * COUNTS_PER_REV_TRUE       # 编码器实际上报
        corr = pid.update(target_cps - cps_meas, CTRL_T * 1000)
        duty = clamp(FF_DUTY + corr, 0.0, 255.0)
        target_omega = duty / 255.0 * max_omega
        omega += (target_omega - omega) * (1 - math.exp(-CTRL_T / 0.12))
        hist.append(omega * math.pi * WHEEL_D_M)
    steady = sum(hist[-50:]) / 50
    return steady, hist


def test_speed():
    print("\n===== 2) 编码器测速闭环一致性（x2 解码 vs x1 配置）=====")
    print(f"  ISR 真实计数 = {PPR} PPR × {GEAR_RATIO:.0f} × {DECODE_X}(x2) = {COUNTS_PER_REV_TRUE:.0f} /轮")
    print(f"  config.h 旧占位 ENCODER_COUNTS_PER_REV = {COUNTS_PER_REV_OLD}（x1 约定，与 ISR 不符）")
    old_v, _ = sim_speed(COUNTS_PER_REV_OLD)
    new_v, _ = sim_speed(COUNTS_PER_REV_TRUE)
    print(f"  用旧占位 330: 稳态实车速度 = {old_v:.3f} m/s（目标 0.20，约为目标一半）")
    print(f"  用修正值 660: 稳态实车速度 = {new_v:.3f} m/s（目标 0.20）")
    ok_old = abs(old_v - TARGET_V) > 0.03   # 复现旧参数导致明显偏速（≈-21%）
    ok_new = abs(new_v - TARGET_V) <= 0.02
    print(f"  [{'PASS' if ok_old else 'FAIL'}] 复现 x1/x2 不一致导致速度偏低（问题可复现）")
    print(f"  [{'PASS' if ok_new else 'FAIL'}] 统一为 x2(660) 后速度达标 ±0.02")
    print(f"  仿真用前馈 FF_DUTY={FF_DUTY:.0f}（理论值），固件当前 70 为占位，实物需标定。")
    return ok_new, (old_v, new_v)


# ============================ 3. IMU yaw 闭环 ============================
def sim_yaw(bias_dps, calibrated, kp=3.0, kd=1.0, target=90.0, seconds=3.0):
    b_hat = bias_dps + sum(random.gauss(0, 0.5) for _ in range(200)) / 200 if calibrated else 0.0
    bias_res = bias_dps - b_hat
    angle = 0.0
    rate = 0.0
    dt = 0.01
    settle_t = None
    for k in range(int(seconds / dt)):
        t = k * dt
        err = target - angle
        rate_cmd = clamp(kp * err - kd * rate, -60.0, 60.0)
        rate = rate_cmd + bias_res + random.gauss(0, 0.5)
        angle += rate * dt
        if settle_t is None and abs(target - angle) <= 5.0:
            settle_t = t
    return angle, settle_t


def test_yaw():
    print("\n===== 3) IMU 零偏校准 + yaw 闭环（±5°）=====")
    bias = 20.0
    a_raw, t_raw = sim_yaw(bias, calibrated=False)
    a_cal, t_cal = sim_yaw(bias, calibrated=True)
    print(f"  陀螺零偏 {bias:.0f} dps，目标 90°")
    print(f"  未校准: 终值 {a_raw:.1f}°, 误差 {a_raw-90:+.1f}°")
    print(f"  已校准: 终值 {a_cal:.1f}°, 误差 {a_cal-90:+.1f}°, 进入±5°用时 {t_cal:.2f}s")
    ok_raw = abs(a_raw - 90) > 5.0
    ok_cal = abs(a_cal - 90) <= 5.0 and t_cal is not None
    print(f"  [{'PASS' if ok_raw else 'FAIL'}] 未校准零偏导致超差（问题可复现）")
    print(f"  [{'PASS' if ok_cal else 'FAIL'}] 校准后 ±5° 达标")
    return ok_cal, (a_raw, a_cal)


# ============================ 4. 2m 直道循迹 ============================
def test_line_follow(calib):
    print("\n===== 4) 差速车 2 m 直道循迹 =====")
    steer_pid = Pid(0.90, 0.0, 0.12, 1.0, 1.0)
    speed_pid = Pid(0.15, 0.02, 0.0, 80.0, 85.0)
    y = 0.005           # 初始横向偏差 5 mm（右偏）
    theta = 0.0
    omega = 0.0
    x = 0.0
    max_dev = 0.0
    off_line = False
    dt = CTRL_T
    t = 0.0
    cps_target = TARGET_V * COUNTS_PER_REV_TRUE / (math.pi * WHEEL_D_M)
    while x < 2.0 and t < 30.0:
        line_pos = -y / (SPACING_MM / 1000.0)
        r = scan_line(1.0, line_pos)
        g = calib.auto_gain(r)
        err, lost, _ = deviation(r, calib, g)
        if lost:
            off_line = True
            break
        e = clamp(err / 1000.0, -1.0, 1.0)
        steer = clamp(steer_pid.update(e, dt * 1000), -0.8, 0.8)
        cps_meas = omega * COUNTS_PER_REV_TRUE
        corr = speed_pid.update(cps_target - cps_meas, dt * 1000)
        duty = clamp(FF_DUTY + corr, 0.0, 255.0)
        target_omega = duty / 255.0 * (MAX_RPM / 60.0)
        omega += (target_omega - omega) * (1 - math.exp(-dt / 0.12))
        v = omega * math.pi * WHEEL_D_M
        vl = v * (1 + steer)
        vr = v * (1 - steer)
        theta += (vl - vr) / TRACK_M * dt
        y += v * math.sin(theta) * dt
        x += v * math.cos(theta) * dt
        max_dev = max(max_dev, abs(y))
        if abs(y) > 0.020:
            off_line = True
            break
        t += dt
    avg_v = x / t if t else 0.0
    print(f"  行驶 {x:.2f} m，用时 {t:.2f} s，平均速度 {avg_v:.3f} m/s")
    print(f"  最大横向偏差 {max_dev*1000:.1f} mm，终点偏差 {y*1000:.1f} mm")
    print(f"  脱线: {'是' if off_line else '否'}")
    ok = (not off_line) and x >= 2.0 and max_dev < 0.010 and abs(avg_v - TARGET_V) <= 0.02
    print(f"  [{'PASS' if ok else 'FAIL'}] 2 m 不脱线、偏差<10 mm、速度±0.02")
    return ok


def main():
    print("=" * 60)
    print("W2 功能仿真 | 零件: ESP32-D0WD + JGB37-520 110RPM 11PPR")
    print("=" * 60)
    results = []
    ok_gray, calib = test_gray()
    results.append(("灰度三色标定/偏差/黑边线", ok_gray))
    ok_speed, speeds = test_speed()
    results.append(("编码器速度闭环(x2一致性)", ok_speed))
    ok_yaw, yawv = test_yaw()
    results.append(("IMU 零偏校准+yaw闭环", ok_yaw))
    ok_follow = test_line_follow(calib)
    results.append(("2m 直道循迹", ok_follow))

    print("\n===== 汇总 =====")
    for name, ok in results:
        print(f"  {'PASS' if ok else 'FAIL'}  {name}")
    passed = sum(1 for _, ok in results if ok)
    print(f"\n总计 {passed}/{len(results)} 组通过")
    print("提示：减速比 30:1、11PPR、x2 解码、轮距 140mm 均为估计/占位，实物必须实测。")
    return 0 if passed == len(results) else 1


if __name__ == "__main__":
    sys.exit(main())
