"""W2 控制算法参考仿真测试。

说明：本机没有原生 C++ 编译器，因此用 Python 复现 control.cpp 的同一组
公式做行为验证；真正的固件由 PlatformIO 编译检查。实物 PID 参数仍须
在装车后通过编码器/灰度实测整定。
"""
import math


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class Pid:
    def __init__(self, kp, ki, kd, integral_limit, output_limit):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.integral_limit = integral_limit
        self.output_limit = output_limit
        self.integral = 0.0
        self.prev = None

    def update(self, error, dt_ms):
        dt = dt_ms / 1000.0
        derivative = 0.0 if self.prev is None else (error - self.prev) / dt
        candidate_integral = self.integral + error * dt
        candidate = self.kp * error + self.ki * candidate_integral + self.kd * derivative
        if -self.output_limit < candidate < self.output_limit:
            self.integral = candidate_integral
        self.integral = clamp(self.integral, -self.integral_limit, self.integral_limit)
        self.prev = error
        return clamp(self.kp * error + self.ki * self.integral + self.kd * derivative,
                     -self.output_limit, self.output_limit)


class LineFollower:
    def __init__(self):
        self.line_pid = Pid(0.90, 0.0, 0.12, 1.0, 1.0)
        self.speed_l = Pid(0.15, 0.02, 0.0, 80.0, 85.0)
        self.speed_r = Pid(0.15, 0.02, 0.0, 80.0, 85.0)
        self.lost_ms = 0.0
        self.reset()

    def reset(self):
        self.line_pid = Pid(0.90, 0.0, 0.12, 1.0, 1.0)
        self.speed_l = Pid(0.15, 0.02, 0.0, 80.0, 85.0)
        self.speed_r = Pid(0.15, 0.02, 0.0, 80.0, 85.0)
        self.lost_ms = 0.0

    @staticmethod
    def duty(pid_out, ff=70):
        return clamp(int(ff + pid_out + (0.5 if pid_out >= 0 else -0.5)), 0, 255)

    def update(self, error, left_cps, right_cps, line_valid=True, edge=False, dt=20.0):
        if edge:
            self.reset()
            return 0, 0, True
        if not line_valid:
            self.lost_ms += dt
            if self.lost_ms >= 300:
                self.reset()
                return 0, 0, True
        else:
            self.lost_ms = 0.0
        steer = clamp(self.line_pid.update(clamp(error, -1, 1), dt), -0.8, 0.8)
        base = 0.20 * 330 / (math.pi * 0.065)
        lt, rt = base * (1 + steer), base * (1 - steer)
        dl = self.duty(self.speed_l.update(lt - left_cps, dt))
        dr = self.duty(self.speed_r.update(rt - right_cps, dt))
        return dl, dr, False


def test_centered_straight():
    f = LineFollower()
    dl, dr, lost = f.update(0.0, 0.0, 0.0)
    assert not lost and dl == dr and 0 < dl <= 255
    print(f"PASS 直道居中：左右 PWM 对称，初值 {dl}/{dr}")


def test_steering_direction():
    f = LineFollower()
    dl, dr, _ = f.update(-0.5, 0.0, 0.0)
    assert dr > dl, (dl, dr)
    print(f"PASS 赛道偏左：右轮加速纠偏，PWM {dl}/{dr}")
    f = LineFollower()
    dl, dr, _ = f.update(0.5, 0.0, 0.0)
    assert dl > dr, (dl, dr)
    print(f"PASS 赛道偏右：左轮加速纠偏，PWM {dl}/{dr}")


def test_speed_feedback():
    f = LineFollower()
    slow = f.update(0.0, 0.0, 0.0)
    f = LineFollower()
    fast = f.update(0.0, 1000.0, 1000.0)
    assert slow[0] > fast[0] and slow[1] > fast[1]
    print(f"PASS 速度闭环：低速时 {slow[:2]} > 超速时 {fast[:2]}")


def test_edge_and_lost_protection():
    f = LineFollower()
    assert f.update(0.0, 100.0, 100.0, edge=True)[2]
    print("PASS 黑边线保护：立即停车并置丢失标志")
    f = LineFollower()
    assert not f.update(0.0, 100.0, 100.0, line_valid=False, dt=200)[2]
    assert f.update(0.0, 100.0, 100.0, line_valid=False, dt=200)[2]
    print("PASS 丢线超时：300 ms 后停车")


def test_pid_saturation():
    p = Pid(0.15, 0.02, 0.0, 80.0, 85.0)
    out = p.update(100000.0, 20.0)
    assert out == 85.0
    print("PASS PID 输出限幅：85")


if __name__ == "__main__":
    tests = [test_centered_straight, test_steering_direction, test_speed_feedback,
             test_edge_and_lost_protection, test_pid_saturation]
    for test in tests:
        test()
    print(f"汇总：{len(tests)}/{len(tests)} 通过")
