#include "SpirometerPressure.h"

#include <Arduino.h>
#include <algorithm>

namespace {
constexpr uint32_t kSampleMaxAgeUs = 100000;
constexpr uint32_t kTareTimeoutUs = 2500000;
constexpr uint8_t kErrorsBeforeBackoff = 5;
}

bool SpirometerPressure::validAddress(uint8_t address) {
  return address >= UUtzinger_ELVH::addressForInterface('2') &&
         address <= UUtzinger_ELVH::addressForInterface('7') && (address & 0x0F) == 0x08;
}

bool SpirometerPressure::validTransfer(char transfer) {
  return transfer >= 'A' && transfer <= 'D';
}

int8_t SpirometerPressure::start(TwoWire& wire, uint8_t address, char transfer) {
  if (!validAddress(address) || !validTransfer(transfer)) return UUtzinger_ELVH::kInvalidConfiguration;

  constexpr UUtzinger_ELVH::TransferFunction functions[] = {
      UUtzinger_ELVH::TransferFunction::A, UUtzinger_ELVH::TransferFunction::B,
      UUtzinger_ELVH::TransferFunction::C, UUtzinger_ELVH::TransferFunction::D};
  const UUtzinger_ELVH::Configuration config{
      address, kPressureMinMbar, kPressureMaxMbar, functions[transfer - 'A']};
  const int8_t status = sensors_[active_ ^ 1].begin(wire, config);
  if (status != UUtzinger_ELVH::kOk) return status;
  if (address != activeAddress_ || transfer != activeTransfer_) clearTare();
  else cancelPendingTare();
  activeAddress_ = address;
  activeTransfer_ = transfer;
  active_ ^= 1;
  running_ = true;
  sampleValid_ = false;
  stats_ = {};
  stats_.startedMs = millis();
  consecutiveErrors_ = 0;
  lastPollUs_ = micros();
  polled_ = false;
  return UUtzinger_ELVH::kOk;
}

void SpirometerPressure::stop() {
  cancelPendingTare();
  running_ = false;
  sampleValid_ = false;
}

void SpirometerPressure::service() {
  if (!running_) return;
  const uint32_t now = micros();
  if (tare_.state == TareState::Collecting && now - tareStartedUs_ >= kTareTimeoutUs) cancelPendingTare();
  if (sampleValid_ && now - sample_.timeUs > kSampleMaxAgeUs) sampleValid_ = false;
  const uint32_t interval = readBackoff() ? kSampleMaxAgeUs : kPollIntervalUs;
  const uint32_t gap = now - lastPollUs_;
  if (gap < interval) return;
  if (polled_ && gap > stats_.maxPollGapUs) stats_.maxPollGapUs = gap;
  polled_ = true;
  lastPollUs_ = now;

  const int8_t status = sensors_[active_].readSample(sample_.reading);
  const uint32_t readUs = micros() - now;
  if (readUs > stats_.maxReadUs) stats_.maxReadUs = readUs;
  if (status == UUtzinger_ELVH::kOk) {
    if (stats_.samples) {
      const uint32_t sampleGap = now - sample_.timeUs;
      if (sampleGap > stats_.maxSampleGapUs) stats_.maxSampleGapUs = sampleGap;
    }
    sample_.timeUs = now;
    sampleValid_ = true;
    consecutiveErrors_ = 0;
    ++stats_.samples;
    stats_.lastSampleMs = millis();
    if (tare_.state == TareState::Collecting) addTareSample(sample_.reading.pressure);
  } else if (status == UUtzinger_ELVH::kNoNewData) {
    ++stats_.stale;
  } else {
    ++stats_.errors;
    stats_.lastError = status;
    if (consecutiveErrors_ < kErrorsBeforeBackoff) ++consecutiveErrors_;
  }
}

bool SpirometerPressure::readBackoff() const {
  return running_ && consecutiveErrors_ >= kErrorsBeforeBackoff;
}

const SpirometerPressure::Sample* SpirometerPressure::freshSample(uint32_t nowUs) const {
  return sampleValid_ && nowUs - sample_.timeUs <= kSampleMaxAgeUs ? &sample_ : nullptr;
}

bool SpirometerPressure::startTare(uint32_t nowUs) {
  if (!freshSample(nowUs)) return false;
  tare_ = {TareState::Collecting, tare_.zeroMbar};
  tareStartedUs_ = nowUs;
  tareSumMbar_ = 0;
  return true;
}

void SpirometerPressure::cancelPendingTare() {
  if (tare_.state == TareState::Collecting) tare_.state = TareState::Incomplete;
}

void SpirometerPressure::addTareSample(float mbar) {
  if (tare_.samples == 0) tare_.minMbar = tare_.maxMbar = mbar;
  else {
    tare_.minMbar = std::min(tare_.minMbar, mbar);
    tare_.maxMbar = std::max(tare_.maxMbar, mbar);
  }
  tareSumMbar_ += mbar;
  if (++tare_.samples == kTareSamples) {
    tare_.zeroMbar = tareSumMbar_ / kTareSamples;
    tare_.state = TareState::Applied;
  }
}
