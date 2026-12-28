#include "SpirometerVolume.h"

#include <algorithm>
#include <cmath>

namespace {
constexpr float kDeadbandSlm = 0.1f;
constexpr uint32_t kPhaseConfirmUs = 20000;
constexpr uint32_t kMaxGapUs = 20000;
constexpr double kUsPerMinute = 60000000.0;
}

void SpirometerVolume::start() {
  if (state_ == State::Measuring) return;
  resetSegment();
  state_ = State::Measuring;
}

void SpirometerVolume::clear() {
  current_ = lastMaximum_ = lastMinimum_ = 0;
  hasBreath_ = false;
  resetSegment();
}

void SpirometerVolume::stop() {
  if (state_ == State::Measuring || state_ == State::Interrupted) state_ = State::Held;
}

void SpirometerVolume::interrupt() {
  if (state_ == State::Measuring) state_ = State::Interrupted;
}

void SpirometerVolume::checkGap(uint32_t nowUs) {
  if (state_ == State::Measuring && havePrevious_ && nowUs - previousUs_ > kMaxGapUs) interrupt();
}

SpirometerVolume::Reading SpirometerVolume::liters(double correctionFactor) const {
  return {current_ * correctionFactor, lastMaximum_ * correctionFactor, lastMinimum_ * correctionFactor,
          (lastMaximum_ - lastMinimum_) * correctionFactor, hasBreath_};
}

void SpirometerVolume::resetSegment() {
  havePrevious_ = false;
  phase_ = candidate_ = Phase::Quiet;
  haveInhale_ = false;
}

void SpirometerVolume::update(uint32_t timeUs, float flowSlm) {
  if (state_ != State::Measuring) return;
  const uint32_t deltaUs = timeUs - previousUs_;
  if (havePrevious_ && deltaUs > kMaxGapUs) {
    interrupt();
    return;
  }

  // The sensor stream uses positive exhalation. Lung volume rises on inhalation.
  const float flow = std::fabs(flowSlm) <= kDeadbandSlm ? 0.0f : -flowSlm;
  if (havePrevious_) integrate(previousFlow_, flow, deltaUs);
  const Phase direction = flow > 0 ? Phase::Inhale : flow < 0 ? Phase::Exhale : Phase::Quiet;
  updatePhase(direction, timeUs);
  havePrevious_ = true;
  previousUs_ = timeUs;
  previousFlow_ = flow;
}

void SpirometerVolume::integrate(float from, float to, uint32_t deltaUs) {
  const double halfMinutes = static_cast<double>(deltaUs) / (2.0 * kUsPerMinute);
  if ((from > 0 && to < 0) || (from < 0 && to > 0)) {
    const double beforeCrossing = std::fabs(from) / std::fabs(static_cast<double>(from) - to);
    trackExtreme(current_ + from * beforeCrossing * halfMinutes);
  }
  current_ += (static_cast<double>(from) + to) * halfMinutes;
  trackExtreme(current_);
}

void SpirometerVolume::trackExtreme(double volume) {
  if (phase_ == Phase::Inhale) phaseExtreme_ = std::max(phaseExtreme_, volume);
  if (phase_ == Phase::Exhale) phaseExtreme_ = std::min(phaseExtreme_, volume);
}

void SpirometerVolume::updatePhase(Phase direction, uint32_t timeUs) {
  // A quiet interval preserves the current phase and breaks an unconfirmed reversal.
  if (direction == Phase::Quiet || direction == phase_) {
    candidate_ = Phase::Quiet;
    return;
  }
  if (candidate_ != direction) {
    candidate_ = direction;
    candidateSinceUs_ = timeUs;
    return;
  }
  if (timeUs - candidateSinceUs_ < kPhaseConfirmUs) return;

  if (phase_ == Phase::Inhale) {
    inhaleMaximum_ = phaseExtreme_;
    haveInhale_ = true;
  } else if (phase_ == Phase::Exhale && haveInhale_) {
    lastMaximum_ = inhaleMaximum_;
    lastMinimum_ = phaseExtreme_;
    hasBreath_ = true;
    haveInhale_ = false;
  }
  phase_ = direction;
  phaseExtreme_ = current_;
  candidate_ = Phase::Quiet;
}
