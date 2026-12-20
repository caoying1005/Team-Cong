#pragma once
#include <Arduino.h>
#include "pinout.h"   // GPIO 与轴端 PPR 的唯一真相源，避免两处重复定义

// ============================================================
// ESP32 DevKit —— 集中配置区
// 现场调参只改这里；与队友 docs/interface.md 保持同步
// ============================================================

// ---------- 蓝牙 ----------
#define BT_NAME            "TeamCong-Car"   // 手机蓝牙搜索到的名字

// ---------- 串口 ----------
#define BAUD_SERIAL        115200           // 与 platformio.ini / 手机助手一致

// 板载 LED（PIN_LED=2）定义在 pinout.h，此处不再重复。

// ---------- 驱动安全开关 ----------
// W1 默认 0：只验证 P0 蓝牙，不初始化任何外设。
// 到货并逐项核对接线/急停后，改为 1 才启用电机与传感器。
#define HARDWARE_ENABLED    0

// GPIO 集中在 pinout.h；此处不再重复定义，避免两处不一致。

// ---------- 时限（毫秒）----------
#define T_ACK_BUDGET_MS    1000     // 收到指令后 1 s 内必须回 OK（赛题硬指标）
#define T_GOTO_LIMIT_MS    30000    // GOTO 阶段限时 30 s
#define T_NEXT_LIMIT_MS    40000    // NEXT 阶段限时 40 s
#define T_PATROL_LIMIT_MS  90000    // PATROL 阶段限时 90 s
#define T_DONE_HOLD_MS     500      // DONE 保持后回 READY

// ---------- W2 编码器解码约定（实物：JGB37-520，轴端 11PPR，磁性 A/B 编码器）----------
// hardware.cpp 的 ISR 只在 A 相 CHANGE 中断、读 B 相判向 => 每周期计 2 次（x2 解码）。
// 因此每轮计数 = 轴端PPR × 减速比 × 2。旧值 330 是 x1 约定，与 ISR 不符，仿真显示会导致
// 实车速度偏低约 21%（见 docs/software/W2控制算法设计与仿真记录.md）。
// 减速比 30:1 为估值，编码器究竟装在轴端/输出轴必须实测确认后只改这三个宏。
#define ENCODER_GEAR_RATIO       30    // 减速比估计，实物实测后修改（ENCODER_PPR 见 pinout.h）
#define ENCODER_DECODE_X          2    // ISR x2 解码（A CHANGE + B 判向）
#define ENCODER_COUNTS_PER_REV  (ENCODER_PPR * ENCODER_GEAR_RATIO * ENCODER_DECODE_X)  // 660

// ---------- W2 循线与速度控制（初始参数，实物标定后调整）----------
#define CONTROL_PERIOD_MS          20
#define TARGET_SPEED_MPS        0.20f
#define WHEEL_DIAMETER_M       0.085f
#define WHEEL_TRACK_M          0.140f
#define SPEED_FF_DUTY             70  // 占位：目标速度对应的开环 PWM，实物标定

// ---------- W2 三色灰度标定（实物：5 路 AO 可见光）----------
// normalize: v=(raw-blackRef)/(whiteRef-blackRef)，红参考 redN 由标定自动求得。
// 每路白/红/黑各采 N 帧求均值；单路 v>tWR 判白，tRB<v<=tWR 判红，v<=tRB 判黑边线。
#define GRAY_CAL_SAMPLES          24   // 每色每路采样帧数（赛题要求 >=20）
#define GRAY_WHITE_REF_DEFAULT  3080   // 未标定时的占位白参考（上电默认、保险值）
#define GRAY_RED_REF_DEFAULT    1550   // 占位红参考
#define GRAY_BLACK_REF_DEFAULT   390   // 占位黑参考

// ---------- W2 IMU 零偏校准（实物：MPU6050 GY-521，±500dps）----------
// 上电静置采集陀螺零偏并积分 yaw；+y 为 0°、顺时针为正（赛题约定）。
#define IMU_CAL_SAMPLES          100   // 上电静置校零采样数
#define IMU_GYRO_LSB_DPS       65.5f   // ±500dps 灵敏度
#define IMU_YAW_SIGN            (-1.0f) // 陀螺 Z 轴与赛题顺时针正的符号关系，实物测定
#define IMU_YAW_DEADBAND_DPS     0.5f   // 零偏以下视为静止，抑制积分漂移
#define LINE_MAX_STEER          0.80f
#define LOST_LINE_TIMEOUT_MS     300
#define LINE_PID_KP             0.90f
#define LINE_PID_KI             0.00f
#define LINE_PID_KD             0.12f
#define SPEED_PID_KP            0.15f
#define SPEED_PID_KI            0.02f
#define SPEED_PID_KD            0.00f

// ---------- 模拟动作时长 ----------
// 无硬件时用来演示完整回执流程；真实动作改由传感器/编码器触发后删除。
#define T_SIM_ACTION_MS    2500

// ---------- 角度约定 ----------
// +y 方向为 0°，顺时针为正（赛题规定）。示例：GOTO 2 135
