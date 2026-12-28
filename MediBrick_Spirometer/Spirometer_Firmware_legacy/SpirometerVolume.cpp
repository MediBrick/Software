#include "SpirometerVolume.h"

#include <cmath>

namespace {
constexpr float kStartSlm = 0.5f;
constexpr float kStopSlm = 0.3f;
constexpr float kDeadbandSlm = 0.1f;
constexpr uint32_t kQuietUs = 800000;
constexpr uint32_t kMaxGapUs = 20000;
constexpr double kUsPerMinute = 60000000.0;
}

void SpirometerVolume::arm() {
  cancel();
  state_ = State::Armed;
}

void SpirometerVolume::cancel() {
  state_ = State::Idle;
  havePrevious_ = false;
  quiet_ = false;
  inhaled_ = 0;
  exhaled_ = 0;
}

void SpirometerVolume::finish() {
  if (state_ == State::Measuring) state_ = State::Complete;
  else if (state_ == State::Armed) cancel();
}

void SpirometerVolume::interrupt() {
  if (state_ == State::Measuring) state_ = State::Interrupted;
  else if (state_ == State::Armed) cancel();
}

void SpirometerVolume::checkGap(uint32_t nowUs) {
  if (state_ == State::Measuring && nowUs - previousUs_ > kMaxGapUs) interrupt();
}

bool SpirometerVolume::hasVolume() const {
  return state_ == State::Measuring || state_ == State::Complete || state_ == State::Interrupted;
}

double SpirometerVolume::tidalStandardLiters() const {
  return inhaled_ > exhaled_ ? inhaled_ : exhaled_;
}

void SpirometerVolume::update(uint32_t timeUs, float flowSlm) {
  if (state_ != State::Armed && state_ != State::Measuring) return;

  const uint32_t deltaUs = timeUs - previousUs_;
  if (state_ == State::Measuring && deltaUs > kMaxGapUs) {
    interrupt();
    return;
  }
  const float magnitude = std::fabs(flowSlm);
  if (state_ == State::Armed && magnitude >= kStartSlm) state_ = State::Measuring;
  const float flow = magnitude <= kDeadbandSlm ? 0.0f : flowSlm;

  if (state_ == State::Measuring) {
    if (havePrevious_ && deltaUs <= kMaxGapUs) integrate(previousFlow_, flow, deltaUs);
    if (magnitude > kStopSlm) {
      quiet_ = false;
    } else if (!quiet_) {
      quiet_ = true;
      quietSinceUs_ = timeUs;
    } else if (timeUs - quietSinceUs_ >= kQuietUs) {
      finish();
    }
  }

  havePrevious_ = true;
  previousUs_ = timeUs;
  previousFlow_ = flow;
}

void SpirometerVolume::integrate(float from, float to, uint32_t deltaUs) {
  const double halfMinutes = static_cast<double>(deltaUs) / (2.0 * kUsPerMinute);
  // Preserve the original Spirometer orientation: positive is exhale, negative is inhale.
  if (from >= 0 && to >= 0) {
    exhaled_ += (from + to) * halfMinutes;
  } else if (from <= 0 && to <= 0) {
    inhaled_ -= (from + to) * halfMinutes;
  } else {
    // Split a linear segment at its zero crossing and integrate each triangle.
    const double positive = from > 0 ? from : to;
    const double negative = from < 0 ? -from : -to;
    const double span = positive + negative;
    exhaled_ += positive * positive / span * halfMinutes;
    inhaled_ += negative * negative / span * halfMinutes;
  }
}
