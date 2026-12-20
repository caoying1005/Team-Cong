#include "graycalib.h"
#include "config.h"
#include <math.h>   // fabsf

namespace {
inline float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}
// 传感器归一化位置（与仿真 POS 一致）：左负右正，5 路为 -2,-1,0,1,2
inline float chPos(uint8_t i) { return (float)((int)i - (GRAY_COUNT - 1) / 2); }
}

GrayCalibrator::GrayCalibrator() { reset(); }

void GrayCalibrator::reset() {
  for (uint8_t i = 0; i < GRAY_COUNT; ++i) {
    refs_[i].white = GRAY_WHITE_REF_DEFAULT;
    refs_[i].red   = GRAY_RED_REF_DEFAULT;
    refs_[i].black = GRAY_BLACK_REF_DEFAULT;
  }
  redN_ = 0.43f;   // 占位：约 (1550-390)/(3080-390)
  tWR_  = 0.715f;  // (1+redN)/2
  tRB_  = 0.215f;  // redN/2
  calibrated_ = false;
  beginSample();
}

void GrayCalibrator::beginSample() {
  cntW_ = cntR_ = cntB_ = 0;
  for (uint8_t i = 0; i < GRAY_COUNT; ++i) {
    sumW_[i] = sumR_[i] = sumB_[i] = 0;
  }
}

void GrayCalibrator::addWhite(const uint16_t raw[GRAY_COUNT]) {
  ++cntW_;
  for (uint8_t i = 0; i < GRAY_COUNT; ++i) sumW_[i] += raw[i];
}
void GrayCalibrator::addRed(const uint16_t raw[GRAY_COUNT]) {
  ++cntR_;
  for (uint8_t i = 0; i < GRAY_COUNT; ++i) sumR_[i] += raw[i];
}
void GrayCalibrator::addBlack(const uint16_t raw[GRAY_COUNT]) {
  ++cntB_;
  for (uint8_t i = 0; i < GRAY_COUNT; ++i) sumB_[i] += raw[i];
}

void GrayCalibrator::finish() {
  // 赛题要求每色 >=20 组；样本不足则保持占位值，不升级为“已标定”
  const uint32_t need = GRAY_CAL_SAMPLES;
  if (cntW_ < need || cntR_ < need || cntB_ < need) return;

  for (uint8_t i = 0; i < GRAY_COUNT; ++i) {
    refs_[i].white = (uint16_t)(sumW_[i] / cntW_);
    refs_[i].red   = (uint16_t)(sumR_[i] / cntR_);
    refs_[i].black = (uint16_t)(sumB_[i] / cntB_);
  }
  float acc = 0.0f;
  for (uint8_t i = 0; i < GRAY_COUNT; ++i) {
    float denom = (float)(refs_[i].white - refs_[i].black);
    if (denom < 1.0f) denom = 1.0f;
    acc += (float)(refs_[i].red - refs_[i].black) / denom;
  }
  redN_ = acc / GRAY_COUNT;
  tWR_  = (1.0f + redN_) * 0.5f;
  tRB_  = redN_ * 0.5f;
  calibrated_ = true;
}

float GrayCalibrator::autoGain(const uint16_t raw[GRAY_COUNT]) const {
  uint16_t mx = 0;
  float whiteMax = 1.0f;
  for (uint8_t i = 0; i < GRAY_COUNT; ++i) {
    if (raw[i] > mx) mx = raw[i];
    if (refs_[i].white > whiteMax) whiteMax = (float)refs_[i].white;
  }
  return (float)mx / whiteMax;
}

int GrayCalibrator::classify(uint16_t raw, uint8_t ch, float gain) const {
  float denom = (float)(refs_[ch].white - refs_[ch].black);
  if (denom < 1.0f) denom = 1.0f;
  float v = ((float)raw / gain - refs_[ch].black) / denom;
  v = clampf(v, 0.0f, 1.0f);
  if (v > tWR_) return 0;
  if (v > tRB_) return 1;
  return 2;
}

int16_t GrayCalibrator::deviation(const uint16_t raw[GRAY_COUNT],
                                  bool &lineValid, bool &blackEdge) const {
  const float gain = autoGain(raw);
  float wsum = 0.0f, wpos = 0.0f;
  lineValid = false;
  blackEdge = false;
  for (uint8_t i = 0; i < GRAY_COUNT; ++i) {
    float denom = (float)(refs_[i].white - refs_[i].black);
    if (denom < 1.0f) denom = 1.0f;
    float v = ((float)raw[i] / gain - refs_[i].black) / denom;
    v = clampf(v, 0.0f, 1.0f);
    if (v <= tRB_) { blackEdge = true; continue; }   // 黑边线不计入循线权重
    if (v > tWR_) continue;                          // 白底不计入
    // 红：按接近 redN 的程度给权重
    float w = 1.0f - fabsf(v - redN_) / 0.25f;
    if (w < 0.0f) w = 0.0f;
    wsum += w;
    wpos += w * chPos(i);
  }
  if (wsum < 1e-6f) return 0;   // 未看到红线：丢线
  lineValid = true;
  // POS 为 -2..2，与仿真一致：error = 1000 * Σ(w·POS)/Σw
  return (int16_t)clampf(1000.0f * wpos / wsum, -1000.0f, 1000.0f);
}
