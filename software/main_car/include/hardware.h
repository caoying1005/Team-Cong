#pragma once
#include <stdint.h>
#include "pinout.h"

struct GrayReading {
  uint16_t raw[GRAY_COUNT];
  int16_t error;          // 归一化偏差：左负右正，0=居中
  bool lineValid;         // 是否看到红引导线（false=丢线）
  bool blackDetected;     // 压黑边线标志（三色标定判据）
};

struct ImuReading {
  int16_t accelX, accelY, accelZ;
  int16_t gyroX, gyroY, gyroZ;
  int16_t temperature;
  bool ok;
};

void hardwareInit();
void hardwareUpdate();                    // 非阻塞，主循环每周期调用
void motorSet(int left, int right);      // -255..255，负=后退，0=停止
void motorStop();
void hardwareBeep(uint16_t ms);
int32_t encoderLeft();
int32_t encoderRight();
bool readGray(GrayReading &out);
bool readImu(ImuReading &out);
uint16_t readBatteryMv();
void printHardwareSnapshot();

// ---- W2 三色标定控制（主循环/串口/按键调用）----
void grayCalBegin();                 // 开始标定：清零三色累加器
void grayCalAdd(uint8_t color);      // 采集一帧：0=白 1=红 2=黑（raw 来自当前传感器）
bool grayCalFinish();                // 求均值/阈值；样本不足返回 false
bool grayCalIsCalibrated();          // 是否已完成标定

// ---- W2 IMU 零偏校准与 yaw ----
void imuCalibrateZero();             // 上电静置求陀螺零偏（阻塞采样 N 次）
float imuYawDeg();                   // 当前 yaw（+y=0°，顺时针为正）
void imuResetYaw();
