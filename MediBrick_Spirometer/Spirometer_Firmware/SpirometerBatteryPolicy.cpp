#include "SpirometerBatteryPolicy.h"

bool SpirometerBatteryPolicy::fresh(Reading reading, uint32_t now) {
  return reading.valid && now - reading.timeMs <= kMaxSampleGapMs;
}

SpirometerBatteryPolicy::StartupDecision SpirometerBatteryPolicy::startup(
    PowerSource power, Reading reading, uint32_t now, bool wakeLocked) {
  if (power == PowerSource::Unknown) return {StartupAction::Unqualified, wakeLocked};
  if (power == PowerSource::External) return {StartupAction::Run, wakeLocked};
  if (!fresh(reading, now)) return {StartupAction::WaitForReading, wakeLocked};
  if (reading.millivolts <= kShutdownMv || (wakeLocked && reading.millivolts < kRestartMv)) {
    return {StartupAction::Sleep, true};
  }
  return {StartupAction::Run, false};
}

bool SpirometerBatteryPolicy::shouldSleep(PowerSource power, Reading reading, uint32_t now,
                                          bool wakeInputReleased) {
  if (power != PowerSource::Battery || !fresh(reading, now) || reading.millivolts > kShutdownMv) {
    confirming_ = false;
    return false;
  }
  if (!confirming_ || reading.timeMs - latestLowMs_ > kMaxSampleGapMs) {
    firstLowMs_ = reading.timeMs;
    confirming_ = true;
  }
  latestLowMs_ = reading.timeMs;
  return latestLowMs_ - firstLowMs_ >= kConfirmationMs && wakeInputReleased;
}
