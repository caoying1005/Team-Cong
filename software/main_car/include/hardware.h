#pragma once
#include <stdint.h>
#include "pinout.h"

struct GrayReading {
  uint16_t raw[GRAY_COUNT];
  int16_t error;          // 归一化偏差：左负右正，0=居中
  bool blackDetected;     // 简易黑边线标志，W2 标定后启用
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
