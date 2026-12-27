#pragma once
#include <stdint.h>

// 里程计 + yaw 原地定向 —— 纯算法层，不依赖 Arduino。
// 约定：+y 为 0°，顺时针为正（赛题规定）；角度单位 deg，统一归一化到 (-180, 180]。
// 左右轮编码器计数：正值均表示前进。

struct OdoConfig {
  float wheelDiameterM;          // 轮径，实物约 0.085 m
  float wheelTrackM;             // 轮距，实物约 0.140 m
  float encoderCountsPerRev;     // 每轮转计数（x2 解码后约 660，实物实测）
  float yawDegPerLsb;            // 陀螺灵敏度，MPU6050 ±500dps => 65.5
  float yawSign;                 // 陀螺 Z 轴与赛题顺时针正的符号关系（config: -1）
};

// 差速里程计：由左右轮累计脉冲推算位移与朝向。
// 注意：开环航向仅供短时估计，长时以 IMU yaw 为准（打滑/轮距误差会累积）。
class Odometry {
 public:
  explicit Odometry(const OdoConfig& cfg);
  void reset();
  // deltaLeft/deltaRight：本周期左右轮脉冲增量（有符号）。
  void update(int32_t deltaLeft, int32_t deltaRight);
  // 用 IMU yaw 闭环校正航向（陀螺短时更可信）。
  void setHeadingFromImu(float yawDeg);

  float xM() const { return x_; }
  float yM() const { return y_; }
  float headingDeg() const;                       // 角度制，归一化 (-180,180]
  float distanceM() const { return dist_; }        // 累计路程

  static float normalizeDeg(float deg);

 private:
  OdoConfig cfg_;
  float x_, y_, heading_, dist_;
  float metersPerCount_;

  Odometry() : cfg_(), x_(0), y_(0), heading_(0), dist_(0), metersPerCount_(0) {}
};

// 原地定向闭环：把当前 yaw 转到目标角并稳定停车。
// 只输出左右轮归一化差速占空比（-1..1），由上层映射到电机。
struct TurnConfig {
  float kp;                  // 比例增益（deg -> duty）
  float deadbandDeg;         // 死区，低于此角速度视为到位
  float settleDeg;           // 收敛判据：|误差| <= 该值
  float settleHoldMs;        // 连续保持在收敛区内的时间
  float maxDuty;             // 占空比幅值上限
  float timeoutMs;           // 单次旋转超时
};

class YawHoldController {
 public:
  explicit YawHoldController(const TurnConfig& cfg);
  void reset();
  // 输入当前 yaw（deg）与目标 yaw（deg），周期 dtMs。
  // 返回 {leftDuty, rightDuty}，正值前进；原地转时左右反向。
  struct Duty { float left, right; };
  Duty update(float yawNowDeg, float yawTargetDeg, uint32_t dtMs);
  bool settled() const { return settled_; }
  bool timedOut() const { return timedOut_; }
  uint32_t elapsedMs() const { return elapsed_; }
  float errorDeg() const { return error_; }

 private:
  TurnConfig cfg_;
  bool settled_, timedOut_;
  uint32_t settleMs_, elapsed_;
  float error_;

  YawHoldController() : cfg_(), settled_(false), timedOut_(false),
    settleMs_(0), elapsed_(0), error_(0) {}
};
