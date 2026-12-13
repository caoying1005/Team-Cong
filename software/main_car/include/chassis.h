#pragma once
#include <stdint.h>

// ESP32 实物封装：把灰度/编码器数据送入纯算法层，再输出左右 PWM。
class ChassisController {
 public:
  void begin();
  void update();                 // 主循环非阻塞调用，内部控制周期 20 ms
  void stop();
  bool lostLine() const { return lostLine_; }
  float steering() const;
  float leftSpeedCps() const { return leftCps_; }
  float rightSpeedCps() const { return rightCps_; }
 private:
  uint32_t lastMs_ = 0;
  uint32_t lastEncL_ = 0;
  uint32_t lastEncR_ = 0;
  float leftCps_ = 0.0f;
  float rightCps_ = 0.0f;
  bool lostLine_ = false;
};
