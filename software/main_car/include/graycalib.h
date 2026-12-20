#pragma once
#include <stdint.h>
#include "pinout.h"

// ============================================================
// W2 三色灰度标定（纯算法，不依赖 Arduino，便于电脑仿真）
// 实物：5 路 AO 可见光灰度；白/红/黑反射电压依次降低。
// 归一化 v=(raw-blackRef)/(whiteRef-blackRef)，redN 由标定求得。
//   单路 v>tWR         => 白
//   tRB < v <= tWR     => 红（引导线）
//   v <= tRB           => 黑边线（压线判定）
// 偏差约定：赛道偏左 error<0，偏右 error>0，居中 0（×1000 整数）。
// ============================================================

struct GrayRef {
  uint16_t white;
  uint16_t red;
  uint16_t black;
};

class GrayCalibrator {
 public:
  GrayCalibrator();

  void reset();                 // 载入占位参考，标定标志清零
  void beginSample();           // 开始一轮标定：清零累加器与计数
  void addWhite(const uint16_t raw[GRAY_COUNT]);
  void addRed(const uint16_t raw[GRAY_COUNT]);
  void addBlack(const uint16_t raw[GRAY_COUNT]);
  void finish();                // 求各路均值、redN、阈值；样本不足则回退默认

  bool calibrated() const { return calibrated_; }

  // 单路分类：0=白 1=红 2=黑（gain 由整帧 autoGain 求得后传入）
  int classify(uint16_t raw, uint8_t ch, float gain) const;

  // 光照自适应增益：当前最亮通道 / 标定白参考最大值
  float autoGain(const uint16_t raw[GRAY_COUNT]) const;

  // 重心偏差：lineValid=false 表示未看到红引导线（丢线），blackEdge=压黑边线
  int16_t deviation(const uint16_t raw[GRAY_COUNT], bool &lineValid,
                    bool &blackEdge) const;

  const GrayRef &ref(uint8_t ch) const { return refs_[ch]; }
  float redN() const { return redN_; }
  float tWR() const { return tWR_; }
  float tRB() const { return tRB_; }

 private:
  GrayRef refs_[GRAY_COUNT];
  float redN_;
  float tWR_;
  float tRB_;
  bool calibrated_;
  uint32_t cntW_, cntR_, cntB_;
  uint64_t sumW_[GRAY_COUNT], sumR_[GRAY_COUNT], sumB_[GRAY_COUNT];
};
