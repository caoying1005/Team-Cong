/*
 * Team-Cong 第04周（计划表 W3）板载算法仿真自检固件
 * 赛题：控制类 · 自主巡线与指令定位小车
 *
 * 作用：把 software/main_car 的纯算法 C++ 模块（taskstate / odometry /
 * pathplan / control / graycalib）在真实的 ESP32-WROOM-32 芯片上原生编译并运行，
 * 用实物硬件参数做行为自检，结果经 USB 串口 115200 打印。
 *
 * 安全：本固件不初始化任何电机/外设 PWM（HARDWARE_ENABLED=0 等价），
 * 仅板载 LED 闪烁指示，不驱动电机，可安全烧录到已接线的板子。
 *
 * 注意：板载运行的是算法层自检（等价 Python 参考仿真），
 * 不等同于传感器/电机实车联调；实车标定留待接线核对后推进。
 */
#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"

#include "config.h"
#include "taskstate.h"
#include "odometry.h"
#include "pathplan.h"
#include "control.h"
#include "graycalib.h"

namespace {
int g_pass = 0;
int g_fail = 0;

void report(const char* name, bool ok, const char* detail = "") {
  if (ok) ++g_pass; else ++g_fail;
  printf("[%s] %s%s%s\n", ok ? "PASS" : "FAIL", name,
         detail[0] ? " — " : "", detail);
}

const OdoConfig kOdoCfg = {
    WHEEL_DIAMETER_M,      // 0.085 m（实测轮径）
    WHEEL_TRACK_M,         // 0.140 m（轮距）
    (float)ENCODER_COUNTS_PER_REV,  // 660 counts/rev（11 PPR × 30 × 2）
    IMU_GYRO_LSB_DPS,      // 65.5 LSB/dps（MPU6050 ±500dps）
    IMU_YAW_SIGN           // -1.0
};
const TurnConfig kTurnCfg = {
    2.2f,    // kp
    0.5f,    // deadbandDeg
    5.0f,    // settleDeg
    300.0f,  // settleHoldMs
    1.0f,    // maxDuty
    5000.0f  // timeoutMs
};

// 一阶电机响应模型，复现 YawHoldController 的闭环旋转误差表
void simulateRotation(float target, float& errOut, uint32_t& msOut, bool& settledOut) {
  float yaw = 0.0f, yawRate = 0.0f;
  YawHoldController yh(kTurnCfg);
  const uint32_t dt = 20;
  const float maxRate = 120.0f;  // deg/s 原地转最大角速度（估计）
  for (int i = 0; i < 1000; ++i) {
    YawHoldController::Duty d = yh.update(yaw, target, dt);
    float targetRate = d.left * maxRate;
    yawRate += (targetRate - yawRate) * 0.3f;
    yaw = Odometry::normalizeDeg(yaw + yawRate * dt / 1000.0f);
    if (yh.settled() || yh.timedOut()) {
      errOut = Odometry::normalizeDeg(target - yaw);
      msOut = yh.elapsedMs();
      settledOut = yh.settled();
      return;
    }
  }
  errOut = Odometry::normalizeDeg(target - yaw);
  msOut = yh.elapsedMs();
  settledOut = false;
}

// ===================== 测试项 =====================
void testBanner() {
  printf("\n========================================================\n");
  printf(" Team-Cong W4 On-board Sim Self-Test (ESP32-WROOM-32)\n");
  printf(" wheelD=%.3fm track=%.3fm cpr=%d imu=%.1fLSB/dps\n",
         WHEEL_DIAMETER_M, WHEEL_TRACK_M, ENCODER_COUNTS_PER_REV, IMU_GYRO_LSB_DPS);
  printf(" target=%.2fm/s gray5ch white=%d red=%d black=%d\n",
         TARGET_SPEED_MPS, GRAY_WHITE_REF_DEFAULT, GRAY_RED_REF_DEFAULT,
         GRAY_BLACK_REF_DEFAULT);
  printf(" HARDWARE_ENABLED=0 (no motor/peripheral PWM)\n");
  printf("========================================================\n");
}

void testStateMachine() {
  printf("\n-- 1. TaskStateMachine BASIC_LINE --\n");
  TaskStateMachine m;
  m.load(MissionPlans::BASIC_LINE, MissionPlans::BASIC_LINE_N);
  // 起步 2000ms -> 巡线 12000ms 后 reachedNode -> 保持 1000ms -> DONE
  TaskEvent evNone = {false, false, false, false, false};
  TaskEvent evReached = {true, false, false, false, false};
  uint32_t beepMs = 0, driveMs = 0;
  const char* acks[8]; int nAck = 0;
  const uint32_t dt = 20;
  for (int i = 0; i < 3000 && !m.finished(); ++i) {
    PhaseKind k = m.phase();
    TaskEvent ev = evNone;
    if (k == PhaseKind::PH_LINE_TO_B && m.phaseElapsedMs() >= 12000) ev = evReached;
    TaskAction a = m.tick(dt, ev);
    if (a.ack && nAck < 8) acks[nAck++] = a.ack;
    if (a.beep) beepMs += dt;
    if (a.drive) driveMs += dt;
  }
  // 完成后再 tick 一次，取出进入 PH_DONE 时挂起的一次性 DONE 回执
  {
    TaskAction a = m.tick(dt, evNone);
    if (a.ack && nAck < 8) acks[nAck++] = a.ack;
  }
  report("BASIC_LINE 完成且非异常终止", m.finished() && !m.aborted());
  report("BASIC_LINE 回执 OK->DONE",
         nAck == 2 && acks[0][0] == 'O' && acks[1][0] == 'D');
  report("BASIC_LINE 蜂鸣 2.0s/驱动 12.0s",
         beepMs >= 1950 && beepMs <= 2050 && driveMs >= 11900 && driveMs <= 12200);

  // 超时保护
  TaskStateMachine m2;
  m2.load(MissionPlans::BASIC_LINE, MissionPlans::BASIC_LINE_N);
  for (int i = 0; i < 6000 && !m2.finished(); ++i) m2.tick(dt, evNone);
  report("巡线超时触发 ERR", m2.aborted() && m2.timedOut());
  // 脱轨保护
  TaskStateMachine m3;
  m3.load(MissionPlans::BASIC_LINE, MissionPlans::BASIC_LINE_N);
  TaskEvent evLost = {false, false, false, true, false};
  bool gotErr = false;
  for (int i = 0; i < 2000 && !m3.finished(); ++i) {
    TaskAction a = m3.tick(dt, (m3.phase() == PhaseKind::PH_LINE_TO_B) ? evLost : evNone);
    if (a.ack && a.ack[0] == 'E') gotErr = true;
  }
  report("脱轨立即失败 ERR", m3.aborted() && !m3.timedOut() && gotErr);
}

void testYawAndOdometry() {
  printf("\n-- 2. Odometry + YawHoldController --\n");
  // 里程计：左右各 660 计数（1 圈）
  Odometry odo(kOdoCfg);
  odo.update(660, 660);
  float expect = 3.14159265f * WHEEL_DIAMETER_M;
  report("直线 660 计数 -> 0.267m",
         odo.distanceM() > expect - 0.002f && odo.distanceM() < expect + 0.002f);
  // 原地转：左 -330 / 右 +330
  odo.reset();
  odo.update(-330, 330);
  report("原地转路程 0", odo.distanceM() < 1e-4f);
  // IMU 校正航向
  odo.setHeadingFromImu(0.0f);
  report("IMU yaw=0 校正为 +x(90deg)",
         fabsf(odo.headingDeg() - 90.0f) < 0.01f);

  // 45 / 90 / 180 旋转误差表
  const float targets[3] = {45.0f, 90.0f, 180.0f};
  for (int i = 0; i < 3; ++i) {
    float err = 0; uint32_t ms = 0; bool settled = false;
    simulateRotation(targets[i], err, ms, settled);
    printf("       yaw %.0f deg: err=%+.1f deg, t=%.2f s\n", targets[i], err, ms / 1000.0f);
    report("yaw 旋转收敛 <=5deg", settled && fabsf(err) <= 5.0f);
  }
}

void testPathPlan() {
  printf("\n-- 3. PathPlan --\n");
  PathPlan g = planGoto(1, 135.0f);
  report("GOTO 1 135deg 展开 4 步",
         g.count == 4 && g.steps[0].node == NodeId::NODE_P1 &&
         g.steps[1].kind == MoveKind::MOVE_ROTATE &&
         g.steps[3].node == NodeId::NODE_C);
  PathPlan c = planContinue();
  report("continue 展开 C->J->B",
         c.count == 3 && c.steps[0].node == NodeId::NODE_J &&
         c.steps[1].node == NodeId::NODE_B);
  PathPlan p = planPatrol(1);
  report("PATROL 1 顺时针一圈回 P1",
         p.count == 5 && p.steps[4].node == NodeId::NODE_P1);
  report("对角判定 1<->3 / 2<->4",
         isDiagonal(1,3) && isDiagonal(3,1) &&
         isDiagonal(2,4) && isDiagonal(4,2) &&
         !isDiagonal(1,2) && !isDiagonal(1,4));
}

void testGrayCalib() {
  printf("\n-- 4. GrayCalibrator --\n");
  GrayCalibrator cal;
  cal.reset();
  cal.beginSample();
  const uint16_t w[GRAY_COUNT] = {3080, 3080, 3080, 3080, 3080};
  const uint16_t r[GRAY_COUNT] = {1550, 1550, 1550, 1550, 1550};
  const uint16_t b[GRAY_COUNT] = {390, 390, 390, 390, 390};
  for (int i = 0; i < GRAY_CAL_SAMPLES; ++i) {
    cal.addWhite(w); cal.addRed(r); cal.addBlack(b);
  }
  cal.finish();
  report("三色标定完成", cal.calibrated());
  // 红线在中间（第 2 路，index=2）
  uint16_t mid[GRAY_COUNT] = {3080, 3080, 1550, 3080, 3080};
  bool lineValid = false, blackEdge = false;
  int16_t dev = cal.deviation(mid, lineValid, blackEdge);
  report("红线居中偏差 0 且未压线", lineValid && !blackEdge && dev == 0);
  // 红线在左 1 路（index=1 => POS=-1）
  uint16_t left[GRAY_COUNT] = {3080, 1550, 3080, 3080, 3080};
  int16_t devL = cal.deviation(left, lineValid, blackEdge);
  report("红线偏左偏差 <0", lineValid && devL < 0);
  // 压黑边线
  uint16_t edge[GRAY_COUNT] = {390, 1550, 3080, 3080, 3080};
  cal.deviation(edge, lineValid, blackEdge);
  report("黑边线识别", blackEdge);
}

void testBasicCommand() {
  printf("\n-- 5. BASIC_COMMAND 完整链 --\n");
  TaskStateMachine m;
  m.load(MissionPlans::BASIC_COMMAND, MissionPlans::BASIC_COMMAND_N);
  const uint32_t dt = 20;
  const char* acks[8]; int nAck = 0;
  uint32_t ledMs = 0;
  for (int i = 0; i < 12000 && !m.finished(); ++i) {
    PhaseKind k = m.phase();
    TaskEvent ev = {false, false, false, false, false};
    if (k == PhaseKind::PH_ROTATE_TO_ANGLE && m.phaseElapsedMs() >= 1000) ev.yawSettled = true;
    else if (k == PhaseKind::PH_WAIT_COMMAND && m.phaseElapsedMs() >= 200) ev.commandReceived = true;
    else if (k == PhaseKind::PH_GOTO_NODE && m.phaseElapsedMs() >= 2000) ev.reachedNode = true;
    else if (k == PhaseKind::PH_LINE_A_TO_C && m.phaseElapsedMs() >= 2000) ev.reachedNode = true;
    else if (k == PhaseKind::PH_RETURN_C && m.phaseElapsedMs() >= 2000) ev.reachedNode = true;
    else if (k == PhaseKind::PH_VIA_J && m.phaseElapsedMs() >= 2000) ev.reachedNode = true;
    else if (k == PhaseKind::PH_LINE_TO_B && m.phaseElapsedMs() >= 2000) ev.reachedNode = true;
    TaskAction a = m.tick(dt, ev);
    if (a.ack && nAck < 8) acks[nAck++] = a.ack;
    if (a.ledBlink) ledMs += dt;
  }
  {
    TaskEvent none = {false, false, false, false, false};
    TaskAction a = m.tick(dt, none);
    if (a.ack && nAck < 8) acks[nAck++] = a.ack;
  }
  report("BASIC_COMMAND 走完 15 阶段",
         m.finished() && !m.aborted() && m.phase() == PhaseKind::PH_DONE);
  report("BASIC_COMMAND LED 闪烁 2.0s",
         ledMs >= 1900 && ledMs <= 2100);
  report("BASIC_COMMAND 回执 OK->OK->DONE",
         nAck == 3 && acks[0][0]=='O' && acks[1][0]=='O' && acks[2][0]=='D');
}
}  // namespace

extern "C" void app_main(void) {
  gpio_config_t io = {};
  io.pin_bit_mask = (1ULL << PIN_LED);
  io.mode = GPIO_MODE_OUTPUT;
  gpio_config(&io);
  gpio_set_level((gpio_num_t)PIN_LED, 1);

  testBanner();
  testStateMachine();
  testYawAndOdometry();
  testPathPlan();
  testGrayCalib();
  testBasicCommand();

  printf("\n========================================================\n");
  printf(" RESULT: %d PASS, %d FAIL\n", g_pass, g_fail);
  printf("========================================================\n\n");

  // 完成指示：板载 LED 慢闪
  while (true) {
    gpio_set_level((gpio_num_t)PIN_LED, 0);
    vTaskDelay(pdMS_TO_TICKS(500));
    gpio_set_level((gpio_num_t)PIN_LED, 1);
    vTaskDelay(pdMS_TO_TICKS(500));
  }
}
