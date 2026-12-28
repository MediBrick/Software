#pragma once

#include <stdint.h>

class SpirometerBatteryPolicy {
public:
  enum class PowerSource : uint8_t { Unknown, External, Battery };
  enum class StartupAction : uint8_t { Unqualified, WaitForReading, Run, Sleep };

  struct Reading {
    uint16_t millivolts = 0;
    uint32_t timeMs = 0;
    bool valid = false;
  };

  struct StartupDecision {
    StartupAction action;
    bool wakeLocked;
  };

  static constexpr uint16_t kShutdownMv = 3300;
  static constexpr uint16_t kRestartMv = 3500;
  static constexpr uint32_t kMaxSampleGapMs = 7500;
  static constexpr uint32_t kConfirmationMs = 20000;

  static StartupDecision startup(PowerSource power, Reading reading, uint32_t now, bool wakeLocked);
  bool shouldSleep(PowerSource power, Reading reading, uint32_t now, bool wakeInputReleased);

private:
  static bool fresh(Reading reading, uint32_t now);
  uint32_t firstLowMs_ = 0;
  uint32_t latestLowMs_ = 0;
  bool confirming_ = false;
};
