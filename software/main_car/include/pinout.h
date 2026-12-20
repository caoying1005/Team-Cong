#pragma once

// ============================================================
// W1 冻结 GPIO 契约 v1（ESP32-WROOM-32 DevKit v1）
// 与 docs/interface.md 同步。数字均为 ESP32 GPIO 编号，不是排针物理序号。
// 安全：HARDWARE_ENABLED=0 时完全不初始化电机/传感器。
// ============================================================

// 电机：TB6612FNG（逻辑高=前进）
#define PIN_MOTOR_L_PWM     25
#define PIN_MOTOR_L_DIR     27
#define PIN_MOTOR_R_PWM     26
#define PIN_MOTOR_R_DIR     16
#define PIN_MOTOR_STBY      23

// 编码器：A/B 两相，输入上拉，中断计数
#define PIN_ENC_L_A         18
#define PIN_ENC_L_B         19
#define PIN_ENC_R_A          4
#define PIN_ENC_R_B         13

// 5 路可见光灰度模拟输出：全部使用 ADC1
#define PIN_GRAY_1          32
#define PIN_GRAY_2          33
#define PIN_GRAY_3          34
#define PIN_GRAY_4          35
#define PIN_GRAY_5          39
#define GRAY_COUNT           5

// MPU6050：默认 I2C，AD0=低电平时地址 0x68
#define PIN_I2C_SDA         21
#define PIN_I2C_SCL         22
#define IMU_I2C_ADDR      0x68

// 电池分压采样（电阻分压后必须 <=3.3V），ADC1
#define PIN_BATTERY_ADC     36

// 指示与按键：低电平有效
#define PIN_LED             2   // 板载状态灯，沿用 P0
#define PIN_LED_EXT        14   // 车顶高亮可见 LED，串 220Ω
#define PIN_BUZZER         17   // 有源蜂鸣器
#define PIN_BUTTON_CAL      0   // BOOT 键兼一键标定；接 GND

// 驱动参数（W2 实测轮径/轮距/减速比后修改）
#define MOTOR_PWM_FREQ    20000
#define MOTOR_PWM_RES         8
#define MOTOR_MAX_DUTY      190  // 8 bit，保留 13% 余量
#define ENCODER_PPR          11  // 轴端标称线数，待客服/实测确认
#define WHEEL_DIAMETER_MM    85  // 实测轮径 85mm（2026-12-13）
