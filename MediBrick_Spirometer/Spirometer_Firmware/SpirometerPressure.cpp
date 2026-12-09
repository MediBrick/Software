#include "SpirometerPressure.h"

#include <Arduino.h>

namespace {
constexpr uint32_t kPollIntervalUs = 10000;
constexpr uint32_t kSampleMaxAgeUs = 100000;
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
  const uint8_t candidate = active_ ^ 1;
  const int8_t result = sensors_[candidate].begin(wire, config);
  if (result != UUtzinger_ELVH::kOk) return result;

  active_ = candidate;
  running_ = true;
  sampleValid_ = false;
  stats_ = {};
  consecutiveErrors_ = 0;
  lastPollUs_ = micros();
  return UUtzinger_ELVH::kOk;
}

void SpirometerPressure::stop() {
  running_ = false;
  sampleValid_ = false;
}

void SpirometerPressure::service() {
  if (!running_) return;
  const uint32_t now = micros();
  if (sampleValid_ && now - sample_.timeUs > kSampleMaxAgeUs) sampleValid_ = false;
  const uint32_t interval = consecutiveErrors_ >= kErrorsBeforeBackoff ? kSampleMaxAgeUs : kPollIntervalUs;
  if (now - lastPollUs_ < interval) return;
  lastPollUs_ = now;

  const int8_t status = sensors_[active_].readSample(sample_.reading);
  if (status == UUtzinger_ELVH::kOk) {
    sample_.timeUs = now;
    sampleValid_ = true;
    consecutiveErrors_ = 0;
    ++stats_.samples;
  } else if (status == UUtzinger_ELVH::kNoNewData) {
    ++stats_.stale;
  } else {
    ++stats_.errors;
    stats_.lastError = status;
    if (consecutiveErrors_ < kErrorsBeforeBackoff) ++consecutiveErrors_;
  }
}

const SpirometerPressure::Sample* SpirometerPressure::freshSample(uint32_t nowUs) const {
  return sampleValid_ && nowUs - sample_.timeUs <= kSampleMaxAgeUs ? &sample_ : nullptr;
}
