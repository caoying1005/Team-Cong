#pragma once
#include <Arduino.h>

// ============================================================
// ESP32 DevKit —— 集中配置区
// 现场调参只改这里；与队友 docs/interface.md 保持同步
// ============================================================

// ---------- 蓝牙 ----------
#define BT_NAME            "TeamCong-Car"   // 手机蓝牙搜索到的名字

// ---------- 串口 ----------
#define BAUD_SERIAL        115200           // 与 platformio.ini / 手机助手一致

// ---------- 板载 LED（状态指示）----------
#define PIN_LED            2                // 板载 LED；不闪可试 5 或 13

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

// ---------- W2 循线与速度控制（初始参数，实物标定后调整）----------
#define CONTROL_PERIOD_MS          20
#define TARGET_SPEED_MPS        0.20f
#define WHEEL_DIAMETER_M       0.065f
#define WHEEL_TRACK_M          0.140f
#define ENCODER_COUNTS_PER_REV   330  // 占位：需按实际减速比/输出轴实测
#define SPEED_FF_DUTY             70  // 占位：目标速度对应的开环 PWM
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
