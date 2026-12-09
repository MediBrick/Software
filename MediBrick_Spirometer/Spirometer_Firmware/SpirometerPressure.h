#pragma once

#include <UUtzinger_ELVH.h>

class SpirometerPressure {
public:
  static constexpr uint8_t kDefaultAddress = 0x28;
  static constexpr char kDefaultTransfer = 'A';
  static constexpr float kPressureMinMbar = -100.0f;
  static constexpr float kPressureMaxMbar = 100.0f;

  struct Sample {
    uint32_t timeUs = 0;
    UUtzinger_ELVH::Sample reading{};
  };

  struct Stats {
    uint32_t samples = 0;
    uint32_t stale = 0;
    uint32_t errors = 0;
    int8_t lastError = UUtzinger_ELVH::kOk;
  };

  static bool validAddress(uint8_t address);
  static bool validTransfer(char transfer);

  // Probe the requested settings before replacing an active configuration.
  int8_t start(TwoWire& wire, uint8_t address, char transfer);
  void stop();
  void service();
  bool running() const { return running_; }
  const Stats& stats() const { return stats_; }
  const Sample* freshSample(uint32_t nowUs) const;

private:
  UUtzinger_ELVH sensors_[2];
  uint8_t active_ = 0;
  Sample sample_{};
  Stats stats_{};
  uint32_t lastPollUs_ = 0;
  uint8_t consecutiveErrors_ = 0;
  bool running_ = false;
  bool sampleValid_ = false;
};
