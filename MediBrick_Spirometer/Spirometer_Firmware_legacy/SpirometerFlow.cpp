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

  stats_ = {};
  consecutiveErrors_ = 0;
  const uint16_t status = sensor_.startContinuousMeasurement();
  running_ = status == NoError;
  if (!running_) bound_ = false;
  return status;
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
  const uint32_t interval = consecutiveErrors_ >= kErrorsBeforeBackoff ? kRetryIntervalUs : kPollIntervalUs;
  if (polled_ && gap < interval) return nullptr;

  if (polled_ && gap > stats_.maxPollGapUs) stats_.maxPollGapUs = gap;
  polled_ = true;
  lastPollUs_ = now;
  float slm;
  const uint16_t status = sensor_.readMeasurement(slm);
  if (status) {
    ++stats_.errors;
    stats_.lastReadError = status;
    if (consecutiveErrors_ < kErrorsBeforeBackoff) ++consecutiveErrors_;
    return nullptr;
  }

  consecutiveErrors_ = 0;
  ++stats_.samples;
  sample_.timeUs = now;
  sample_.slm = slm;
  sampleValid_ = true;
  return &sample_;
}

const SpirometerFlow::Sample* SpirometerFlow::freshSample(uint32_t nowUs) const {
  return sampleValid_ && nowUs - sample_.timeUs <= kSampleMaxAgeUs ? &sample_ : nullptr;
}
