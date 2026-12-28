#include "SpirometerFlow.h"

#include <Arduino.h>

namespace {
constexpr uint32_t kSampleMaxAgeUs = 100000;
constexpr uint32_t kRetryIntervalUs = 20000;
constexpr uint8_t kErrorsBeforeBackoff = 5;
}

void SpirometerFlow::readIdentity(TwoWire& wire) {
  stop();
  sensor_.begin(wire, kAddress);
  bound_ = true;
  identity_ = {};
  identity_.attempted = true;
  identity_.serialError = sensor_.readSerialNumber(identity_.serial);
  identity_.articleError = sensor_.readArticleNumber(identity_.article);
  identity_.calibrationError = sensor_.readFlowCalibration(identity_.scale, identity_.offset);
}

uint16_t SpirometerFlow::start(TwoWire& wire) {
  stop();
  if (!bound_ || (identity_.serialError && identity_.articleError)) readIdentity(wire);

  const uint16_t status = sensor_.startContinuousMeasurement();
  if (status == NoError) beginRun();
  else {
    stats_ = {};
    consecutiveErrors_ = 0;
    bound_ = false;
  }
  return status;
}

uint16_t SpirometerFlow::resumeAfterBusRestart(TwoWire& wire) {
  stop();
  // A controller restart leaves the powered sensor in continuous mode.
  // A valid frame confirms that it can resume without a new warm-up.
  float discarded;
  if (bound_ && sensor_.readMeasurement(discarded) == NoError) {
    beginRun();
    return NoError;
  }
  return start(wire);
}

void SpirometerFlow::beginRun() {
  stats_ = {};
  stats_.startedMs = millis();
  consecutiveErrors_ = 0;
  running_ = true;
}

void SpirometerFlow::stop() {
  running_ = false;
  polled_ = false;
  sampleValid_ = false;
}

void SpirometerFlow::powerLost() {
  stop();
  bound_ = false;
  identity_ = {};
}

const SpirometerFlow::Sample* SpirometerFlow::service() {
  if (!running_) return nullptr;
  const uint32_t now = micros();
  if (sampleValid_ && now - sample_.timeUs > kSampleMaxAgeUs) sampleValid_ = false;
  const uint32_t gap = now - lastPollUs_;
  const uint32_t interval = readBackoff() ? kRetryIntervalUs : kPollIntervalUs;
  if (polled_ && gap < interval) return nullptr;

  if (polled_ && gap > stats_.maxPollGapUs) stats_.maxPollGapUs = gap;
  polled_ = true;
  lastPollUs_ = now;
  float slm;
  const uint16_t status = sensor_.readMeasurement(slm);
  const uint32_t readUs = micros() - now;
  if (readUs > stats_.maxReadUs) stats_.maxReadUs = readUs;
  if (status) {
    ++stats_.errors;
    stats_.lastReadError = status;
    if (consecutiveErrors_ < kErrorsBeforeBackoff) ++consecutiveErrors_;
    return nullptr;
  }

  consecutiveErrors_ = 0;
  if (stats_.samples) {
    const uint32_t sampleGap = now - sample_.timeUs;
    if (sampleGap > stats_.maxSampleGapUs) stats_.maxSampleGapUs = sampleGap;
    if (sampleGap < 1000) ++stats_.sampleGaps[0];
    else if (sampleGap < 2000) ++stats_.sampleGaps[1];
    else if (sampleGap < 5000) ++stats_.sampleGaps[2];
    else if (sampleGap < 10000) ++stats_.sampleGaps[3];
    else if (sampleGap <= 20000) ++stats_.sampleGaps[4];
    else ++stats_.sampleGaps[5];
  }
  ++stats_.samples;
  stats_.lastSampleMs = millis();
  sample_.timeUs = now;
  sample_.slm = slm;
  sampleValid_ = true;
  return &sample_;
}

bool SpirometerFlow::readBackoff() const {
  return running_ && consecutiveErrors_ >= kErrorsBeforeBackoff;
}

const SpirometerFlow::Sample* SpirometerFlow::freshSample(uint32_t nowUs) const {
  return sampleValid_ && nowUs - sample_.timeUs <= kSampleMaxAgeUs ? &sample_ : nullptr;
}
