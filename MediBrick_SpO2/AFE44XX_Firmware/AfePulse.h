#pragma once

#include <cstddef>
#include <cstdint>

struct AfeBeatResult {
  float irRatio = 0;
  float redRatio = 0;
  uint32_t intervalUs = 0;
};

class AfePulse {
public:
  void reset();
  bool update(uint32_t stamp, int32_t ir, int32_t red, uint32_t expectedPeriodUs, bool clipped);
  const AfeBeatResult* latest() const { return result_.intervalUs ? &result_ : nullptr; }

private:
  struct Channel {
    float dc = 0, smoothed = 0, ac = 0;
    float previous = 0, delta = 0, noise = 0;
    void seed(float value);
    void filter(float value, uint32_t elapsed);
    float noiseFloor() const;
  };

  struct Sample {
    uint32_t stamp;
    float ir, red, irDc, redDc;
  };

  static constexpr std::size_t historySize = 416;
  const Sample& sample(std::size_t age) const;
  void findTrough(const Sample& current);
  bool measureBeat(uint32_t now);

  Channel ir_, red_;
  Sample history_[historySize];
  std::size_t head_ = 0, count_ = 0;
  uint32_t lastInput_ = 0, lastProcessed_ = 0;
  bool initialized_ = false;
  float high_ = 0, low_ = 0, typicalDepth_ = 0;
  uint32_t lowStamp_ = 0, lastTrough_ = 0;
  bool falling_ = false, haveTrough_ = false;
  uint32_t measureEnd_ = 0, measureInterval_ = 0, searchUs_ = 0;
  AfeBeatResult result_;
};
