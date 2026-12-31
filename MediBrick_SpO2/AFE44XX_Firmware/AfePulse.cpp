#include "AfePulse.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace {
constexpr uint32_t processingPeriodUs = 10000;
constexpr uint32_t minIntervalUs = 200000;
constexpr uint32_t maxIntervalUs = 2200000;
constexpr uint32_t maxRedSearchUs = 40000;
constexpr float minSignalCounts = 16;
constexpr float shortPulseDepthFraction = 0.6f;
}

void AfePulse::Channel::seed(float value) {
  dc = previous = value;
  smoothed = ac = delta = noise = 0;
}

void AfePulse::Channel::filter(float value, uint32_t elapsed) {
  const float dt = static_cast<float>(elapsed);
  dc += dt / (2000000.0f + dt) * (value - dc);
  const float smoothing = dt / (10000.0f + dt);
  smoothed += smoothing * (value - dc - smoothed);
  ac += smoothing * (smoothed - ac);

  const float nextDelta = value - previous;
  noise += dt / (250000.0f + dt) * (std::fabs(nextDelta - delta) - noise);
  previous = value;
  delta = nextDelta;
}

float AfePulse::Channel::noiseFloor() const {
  return std::max(minSignalCounts, 2.0f * noise);
}

void AfePulse::reset() {
  initialized_ = falling_ = haveTrough_ = false;
  head_ = count_ = 0;
  typicalDepth_ = 0;
  measureInterval_ = 0;
  result_ = {};
}

bool AfePulse::update(uint32_t stamp, int32_t ir, int32_t red, uint32_t expectedPeriodUs, bool clipped) {
  if (clipped) {
    reset();
    return false;
  }
  const uint32_t elapsed = stamp - lastInput_;
  if (initialized_ && elapsed > 3 * expectedPeriodUs) reset();
  lastInput_ = stamp;
  if (!initialized_) {
    ir_.seed(ir);
    red_.seed(red);
    high_ = 0;
    lastProcessed_ = stamp;
    initialized_ = true;
    return false;
  }

  ir_.filter(ir, elapsed);
  red_.filter(red, elapsed);
  const uint32_t processElapsed = stamp - lastProcessed_;
  if (expectedPeriodUs < processingPeriodUs && processElapsed < processingPeriodUs) return false;
  // Keep the processing cadence anchored when the input period does not divide 10 ms.
  lastProcessed_ = stamp;
  if (expectedPeriodUs < processingPeriodUs) lastProcessed_ -= processElapsed % processingPeriodUs;

  const Sample current{stamp, ir_.ac, red_.ac, ir_.dc, red_.dc};
  history_[head_] = current;
  head_ = (head_ + 1) % historySize;
  count_ = std::min(count_ + 1, historySize);

  bool newBeat = false;
  if (measureInterval_ && stamp - measureEnd_ > searchUs_) {
    newBeat = measureBeat(stamp);
    measureInterval_ = 0;
  }
  findTrough(current);
  return newBeat;
}

const AfePulse::Sample& AfePulse::sample(std::size_t age) const {
  return history_[(head_ + historySize - 1 - age) % historySize];
}

void AfePulse::findTrough(const Sample& current) {
  if (haveTrough_ && current.stamp - lastTrough_ > maxIntervalUs + minIntervalUs) {
    haveTrough_ = false;
    typicalDepth_ = 0;
    result_ = {};
  }

  const float fall = std::max(ir_.noiseFloor(), 0.25f * typicalDepth_);
  if (!falling_) {
    high_ = std::max(high_, current.ir);
    if (high_ - current.ir >= fall) {
      falling_ = true;
      low_ = current.ir;
      lowStamp_ = current.stamp;
    }
    return;
  }
  if (current.ir < low_) {
    low_ = current.ir;
    lowStamp_ = current.stamp;
  }
  if (current.ir - low_ < fall) return;

  const float depth = high_ - low_;
  high_ = current.ir;
  falling_ = false;
  // Subtract the IR minima's DRDY timestamps to get the beat interval in
  // microseconds. Unsigned subtraction handles timer rollover.
  const uint32_t interval = lowStamp_ - lastTrough_;
  if (haveTrough_ && interval < minIntervalUs) {
    // Skip shallow secondary dips. A full-depth short pulse breaks the sequence
    // so consecutive fast pulses cannot be reported as one longer beat.
    if (depth >= shortPulseDepthFraction * typicalDepth_) {
      lastTrough_ = lowStamp_;
      measureInterval_ = 0;
      result_ = {};
    }
    return;
  }
  if (haveTrough_ && interval <= maxIntervalUs) {
    measureEnd_ = lowStamp_;
    measureInterval_ = interval;
    searchUs_ = std::min(maxRedSearchUs, interval / 8);
  } else result_ = {};
  lastTrough_ = lowStamp_;
  haveTrough_ = true;
  typicalDepth_ = typicalDepth_ ? typicalDepth_ + 0.25f * (depth - typicalDepth_) : depth;
}

bool AfePulse::measureBeat(uint32_t now) {
  result_ = {};
  const uint32_t endAge = now - measureEnd_;
  const uint32_t startAge = endAge + measureInterval_;
  if (count_ < 3 || now - sample(count_ - 1).stamp < startAge) return false;

  float irMax = -std::numeric_limits<float>::infinity(), irMin = 0;
  float irDc = 0, redDc = 0;
  uint32_t irMaxAge = 0;
  unsigned samples = 0;
  for (std::size_t index = 0; index < count_; ++index) {
    const auto& point = sample(index);
    const uint32_t age = now - point.stamp;
    if (age < endAge) continue;
    if (age > startAge) break;
    irDc += point.irDc;
    redDc += point.redDc;
    ++samples;
    if (age == endAge) irMin = point.ir;
    else if (age < startAge && point.ir > irMax) {
      irMax = point.ir;
      irMaxAge = age;
    }
  }
  if (samples < 3) return false;
  irDc /= samples;
  redDc /= samples;
  const float irAc = irMax - irMin;
  if (irAc < ir_.noiseFloor() || irDc <= minSignalCounts || redDc <= minSignalCounts) return false;

  float redMax = -std::numeric_limits<float>::infinity(), redMin = -redMax;
  uint32_t redMaxAge = 0, redMinAge = 0;
  for (std::size_t index = 1; index + 1 < count_; ++index) {
    const auto& point = sample(index);
    const uint32_t age = now - point.stamp;
    if (age > startAge) break;
    const float newer = sample(index - 1).red;
    const float older = sample(index + 1).red;
    if (age + searchUs_ >= irMaxAge && age <= irMaxAge + searchUs_ &&
        point.red >= newer && point.red >= older && point.red > redMax) {
      redMax = point.red;
      redMaxAge = age;
    }
    if (age + searchUs_ >= endAge && age <= endAge + searchUs_ &&
        point.red <= newer && point.red <= older && point.red < redMin) {
      redMin = point.red;
      redMinAge = age;
    }
  }
  const float redAc = redMax - redMin;
  if (redMaxAge <= redMinAge || redAc < red_.noiseFloor()) return false;
  result_.irRatio = irAc / irDc;
  result_.redRatio = redAc / redDc;
  result_.intervalUs = measureInterval_;
  return true;
}
