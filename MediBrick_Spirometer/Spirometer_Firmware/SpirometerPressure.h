#pragma once

#include <UUtzinger_ELVH.h>

class SpirometerPressure {
public:
  static constexpr uint8_t kDefaultAddress = 0x28;
  static constexpr char kDefaultTransfer = 'A';
  static constexpr float kPressureMinMbar = -100.0f;
  static constexpr float kPressureMaxMbar = 100.0f;
  static constexpr uint32_t kPollIntervalUs = 10000;
  static constexpr uint16_t kTareSamples = 100;

  struct Sample {
    uint32_t timeUs = 0;
    UUtzinger_ELVH::Sample reading{};
  };

  struct Stats {
    uint32_t startedMs = 0;
    uint32_t lastSampleMs = 0;
    uint32_t samples = 0;
    uint32_t stale = 0;
    uint32_t errors = 0;
    uint32_t maxPollGapUs = 0;
    uint32_t maxSampleGapUs = 0;
    uint32_t maxReadUs = 0;
    int8_t lastError = UUtzinger_ELVH::kOk;
  };

  enum class TareState : uint8_t { Off, Collecting, Applied, Incomplete };
  struct Tare {
    TareState state = TareState::Off;
    float zeroMbar = 0;
    float minMbar = 0;
    float maxMbar = 0;
    uint16_t samples = 0;
  };

  static bool validAddress(uint8_t address);
  static bool validTransfer(char transfer);

  // Verify the requested settings before replacing an active configuration.
  int8_t start(TwoWire& wire, uint8_t address, char transfer);
  void stop();
  void service();
  bool running() const { return running_; }
  bool readBackoff() const;
  const Stats& stats() const { return stats_; }
  const Sample* freshSample(uint32_t nowUs) const;
  bool startTare(uint32_t nowUs);
  void clearTare() { tare_ = {}; }
  const Tare& tare() const { return tare_; }
  float pressureMbar(const Sample& sample) const { return sample.reading.pressure - tare_.zeroMbar; }

private:
  void cancelPendingTare();
  void addTareSample(float mbar);

  UUtzinger_ELVH sensors_[2];
  uint8_t active_ = 0;
  uint8_t activeAddress_ = 0;
  char activeTransfer_ = '\0';
  Sample sample_{};
  Stats stats_{};
  Tare tare_{};
  uint32_t tareStartedUs_ = 0;
  float tareSumMbar_ = 0;
  uint32_t lastPollUs_ = 0;
  uint8_t consecutiveErrors_ = 0;
  bool running_ = false;
  bool polled_ = false;
  bool sampleValid_ = false;
};
