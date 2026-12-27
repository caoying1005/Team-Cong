#pragma once
#include "pinout.h"

// ============================================================
// 板载仿真专用 config.h 精简适配层（不依赖 Arduino.h）
// 数值与 software/main_car/include/config.h 保持完全一致，
// 仅保留 graycalib.cpp 与仿真所需的宏，供 ESP-IDF 原生编译。
// ============================================================

// ---------- W2 三色灰度标定（实物 5 路 AO 可见光）----------
#define GRAY_CAL_SAMPLES          24
#define GRAY_WHITE_REF_DEFAULT  3080
#define GRAY_RED_REF_DEFAULT    1550
#define GRAY_BLACK_REF_DEFAULT   390

// ---------- 实物硬件参数（采购清单_整理版 / pinout.h / 实测）----------
// 主控 ESP32-WROOM-32 DevKit v1；电机 JGB37-520 12V 110RPM 带 AB 霍尔编码器
// 主动轮 Ø85 mm（实测 2026-12-13）；轮距 0.140 m；减速比 30:1
// 轴端 11 PPR × 30 × x2 解码 = 660 counts/rev
// MPU6050 GY-521 ±500 dps => 65.5 LSB/dps；目标速度 0.20 m/s
#define ENCODER_PPR               11
#define ENCODER_GEAR_RATIO        30
#define ENCODER_DECODE_X           2
#define ENCODER_COUNTS_PER_REV   (ENCODER_PPR * ENCODER_GEAR_RATIO * ENCODER_DECODE_X)
#define WHEEL_DIAMETER_M       0.085f
#define WHEEL_TRACK_M          0.140f
#define TARGET_SPEED_MPS       0.20f
#define IMU_GYRO_LSB_DPS       65.5f
#define IMU_YAW_SIGN          (-1.0f)
