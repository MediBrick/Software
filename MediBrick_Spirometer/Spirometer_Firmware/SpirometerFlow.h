#pragma once

#include <SensirionI2CSfm3300D.h>

class SpirometerFlow {
public:
  static constexpr uint8_t kAddress = SFM300_I2C_ADDRESS_0;
  static constexpr uint32_t kPollIntervalUs = 500;

  struct Identity {
    bool attempted = false;
    uint32_t serial = 0;
    uint32_t article = 0;
    uint16_t scale = 0;
    uint16_t offset = 0;
    uint16_t serialError = 0;
    uint16_t articleError = 0;
    uint16_t calibrationError = 0;
  };

  struct Sample {
    uint32_t timeUs = 0;
    float slm = 0;
  };

  struct Stats {
    uint32_t startedMs = 0;
    uint32_t lastSampleMs = 0;
    uint32_t samples = 0;
    uint32_t errors = 0;
    uint32_t maxPollGapUs = 0;
    uint32_t maxSampleGapUs = 0;
    uint32_t maxReadUs = 0;
    // Accepted-sample gaps: <1, <2, <5, <10, <=20, and >20 ms.
    uint32_t sampleGaps[6]{};
    uint16_t lastReadError = 0;
  };

  // All transactions run in the firmware foreground on the shared Wire bus.
  void readIdentity(TwoWire& wire);
  uint16_t start(TwoWire& wire);
  uint16_t resumeAfterBusRestart(TwoWire& wire);
  void stop();
  void powerLost();
  const Sample* service();
  bool running() const { return running_; }
  bool readBackoff() const;
  const Identity& identity() const { return identity_; }
  const Stats& stats() const { return stats_; }
  const Sample* freshSample(uint32_t nowUs) const;

private:
  void beginRun();
  SensirionI2CSfm3300D sensor_;
  Identity identity_{};
  Sample sample_{};
  Stats stats_{};
  uint32_t lastPollUs_ = 0;
  uint8_t consecutiveErrors_ = 0;
  bool bound_ = false;
  bool running_ = false;
  bool polled_ = false;
  bool sampleValid_ = false;
};
