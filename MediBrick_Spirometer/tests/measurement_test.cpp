#include <algorithm>
#include <cassert>
#include <cmath>
#include <initializer_list>

#include "SpirometerBatteryPolicy.h"
#include "SpirometerFlow.h"
#include "SpirometerPressure.h"
#include "SpirometerVolume.h"

void testBatteryStartup() {
  using Policy = SpirometerBatteryPolicy;
  using Source = Policy::PowerSource;
  using Action = Policy::StartupAction;
  constexpr uint32_t now = 500;
  const auto unknown = Policy::startup(Source::Unknown, {3200, now, true}, now, true);
  assert(unknown.action == Action::Unqualified && unknown.wakeLocked);
  const auto usb = Policy::startup(Source::External, {}, now, true);
  assert(usb.action == Action::Run && usb.wakeLocked);
  const auto missing = Policy::startup(Source::Battery, {}, now, true);
  assert(missing.action == Action::WaitForReading && missing.wakeLocked);
  const auto cutoff = Policy::startup(Source::Battery, {3300, now, true}, now, false);
  assert(cutoff.action == Action::Sleep && cutoff.wakeLocked);
  assert(Policy::startup(Source::Battery, {3301, now, true}, now, false).action == Action::Run);
  assert(Policy::startup(Source::Battery, {3499, now, true}, now, true).action == Action::Sleep);
  const auto restart = Policy::startup(Source::Battery, {3500, now, true}, now, true);
  assert(restart.action == Action::Run && !restart.wakeLocked);
  const auto stale = Policy::startup(Source::Battery, {3600, now, true}, now + 7501, true);
  assert(stale.action == Action::WaitForReading && stale.wakeLocked);
}

void testBatteryConfirmation() {
  using Source = SpirometerBatteryPolicy::PowerSource;
  SpirometerBatteryPolicy policy;
  const uint32_t start = UINT32_MAX - 1000; // The window crosses millis() wrap.
  for (uint32_t offset : {0u, 5000u, 10000u, 15000u}) {
    const uint32_t at = start + offset;
    assert(!policy.shouldSleep(Source::Battery, {3300, at, true}, at, true));
  }
  const uint32_t end = start + 20000;
  assert(!policy.shouldSleep(Source::Battery, {3300, end, true}, end, false));
  assert(policy.shouldSleep(Source::Battery, {3300, end, true}, end + 1, true));
  assert(!policy.shouldSleep(Source::External, {3300, end, true}, end + 2, true));
  assert(!policy.shouldSleep(Source::Battery, {3300, end, true}, end + 3, true));
  assert(!policy.shouldSleep(Source::Battery, {3300, end + 7501, true}, end + 7501, true));
  assert(!policy.shouldSleep(Source::Battery, {3300, end + 7501, true}, end + 20000, true));
  const uint32_t next = end + 30000;
  assert(!policy.shouldSleep(Source::Battery, {3290, next, true}, next, true));
  assert(!policy.shouldSleep(Source::Battery, {3310, next + 5000, true}, next + 5000, true));
  assert(!policy.shouldSleep(Source::Battery, {3290, next + 10000, true}, next + 10000, true));
  assert(!policy.shouldSleep(Source::Battery, {}, next + 15000, true));
  assert(!policy.shouldSleep(Source::Battery, {3290, next + 20000, true}, next + 20000, true));
}

void testVolume() {
  SpirometerVolume volume;
  volume.start();
  volume.checkGap(500000);
  assert(volume.state() == SpirometerVolume::State::Measuring && !volume.liters(1).hasBreath);
  uint32_t timeUs = UINT32_MAX - 10000;
  const auto feed = [&](float flow, unsigned samples) {
    for (unsigned i = 0; i < samples; ++i, timeUs += 10000) volume.update(timeUs, flow);
  };
  feed(-60, 3);
  assert(std::fabs(volume.liters(1).current - 0.02) < 1e-9);
  feed(60, 4);
  assert(std::fabs(volume.liters(1).current + 0.01) < 1e-9);
  assert(!volume.liters(1).hasBreath);
  feed(-60, 3);
  const auto corrected = volume.liters(2.0);
  assert(corrected.hasBreath);
  assert(std::fabs(corrected.current - 0.02) < 1e-9);
  assert(std::fabs(corrected.maximum - 0.045) < 1e-9);
  assert(std::fabs(corrected.minimum + 0.025) < 1e-9);
  assert(std::fabs(corrected.tidal - 0.07) < 1e-9);

  feed(60, 1); // A brief reversal does not complete another phase.
  feed(0.1f, 100);
  assert(volume.state() == SpirometerVolume::State::Measuring);
  assert(volume.liters(2).tidal == corrected.tidal);
  feed(60, 5);
  feed(-60, 3);
  assert(std::fabs(volume.liters(2).tidal - 0.11) < 1e-9);

  volume.checkGap(timeUs + 10001u);
  assert(volume.state() == SpirometerVolume::State::Interrupted);
  const auto held = volume.liters(1);
  volume.stop();
  assert(volume.state() == SpirometerVolume::State::Held);
  feed(60, 1);
  timeUs += 1000000;
  volume.start();
  feed(60, 1); // The first new timestamp establishes a baseline without integrating the gap.
  assert(volume.liters(1).current == held.current && volume.liters(1).tidal == held.tidal);

  volume.clear();
  assert(volume.state() == SpirometerVolume::State::Measuring && !volume.liters(1).hasBreath);
  feed(0.25f, 2);
  assert(std::fabs(volume.liters(1).current + 0.25 / 6000.0) < 1e-9);
}

void testPressureTare() {
  using State = SpirometerPressure::TareState;
  TwoWire wire;
  SpirometerPressure pressure;
  testUs = UINT32_MAX - 250000;
  const auto sample = [&](float mbar) {
    UUtzinger_ELVH::testPressure = mbar;
    testUs += SpirometerPressure::kPollIntervalUs;
    pressure.service();
  };
  assert(!pressure.startTare(micros()));
  assert(pressure.start(wire, 0x28, 'A') == UUtzinger_ELVH::kOk);
  assert(!pressure.startTare(micros()));
  sample(-2);
  assert(pressure.startTare(micros()));
  // Start with the next accepted sample. Stale frames never enter the mean.
  UUtzinger_ELVH::readStatus = UUtzinger_ELVH::kNoNewData;
  sample(99);
  assert(pressure.tare().samples == 0);
  UUtzinger_ELVH::readStatus = UUtzinger_ELVH::kOk;
  for (uint16_t i = 0; i < pressure.kTareSamples; ++i) sample(i % 2 ? -0.35f : -0.39f);
  assert(pressure.tare().state == State::Applied);
  assert(std::fabs(pressure.tare().zeroMbar + 0.37f) < 0.00001f);
  const auto *reading = pressure.freshSample(micros());
  assert(reading && reading->reading.pressure == -0.35f && reading->reading.pressureCounts == 8169);
  assert(std::fabs(pressure.pressureMbar(*reading) - 0.02f) < 0.00001f);

  assert(pressure.startTare(micros()));
  testUs += 2500000;
  pressure.service();
  assert(pressure.tare().state == State::Incomplete);
  assert(std::fabs(pressure.tare().zeroMbar + 0.37f) < 0.00001f);
  assert(pressure.startTare(micros()));
  for (uint16_t i = 0; i < pressure.kTareSamples; ++i) sample(-0.4f);
  assert(std::fabs(pressure.tare().zeroMbar + 0.4f) < 0.00001f);
  pressure.stop();
  assert(pressure.start(wire, 0x28, 'A') == UUtzinger_ELVH::kOk);
  assert(pressure.tare().state == State::Applied);
  sample(-0.4f);
  pressure.clearTare();
  assert(pressure.pressureMbar(*pressure.freshSample(micros())) == -0.4f);
  assert(pressure.startTare(micros()));
  pressure.stop();
  assert(pressure.tare().state == State::Incomplete);
  assert(pressure.start(wire, 0x28, 'B') == UUtzinger_ELVH::kOk);
  assert(pressure.tare().state == State::Off);
}

void testFlowGaps() {
  TwoWire wire;
  SpirometerFlow flow;
  testUs = UINT32_MAX - 250;
  assert(flow.start(wire) == NoError);
  assert(flow.service());
  testUs += 250;
  assert(!flow.service()); // No poll until the 500 us target.
  testUs += 250;
  assert(flow.service()); // 500 us across micros() wrap.
  for (unsigned delta : {1000u, 2000u, 5000u, 10000u, 20001u}) {
    testUs += delta;
    assert(flow.service());
  }
  for (uint32_t count : flow.stats().sampleGaps) assert(count == 1);
  testUs += 500;
  flowStatus = 0x102;
  assert(!flow.service());
  testUs += 500;
  flowStatus = NoError;
  assert(flow.service());
  assert(flow.stats().sampleGaps[1] == 2);
  assert(flow.stats().samples == 8 && flow.stats().errors == 1 && flow.stats().maxSampleGapUs == 20001);
  assert(flow.start(wire) == NoError);
  for (uint32_t count : flow.stats().sampleGaps) assert(count == 0);
}

namespace {
constexpr uint32_t kBatteryFreshMs = 10000;
constexpr uint16_t kTransferTimeoutMs = 2;
constexpr size_t kDisplayChunkBytes = 12;
constexpr size_t kCaptureDisplayChunkBytes = 6;
#include "panel_timing.inc"

struct SpirometerPanel {
  void service(uint32_t nowMs, bool fastBus, bool volumeCaptureActive = false);
  struct {
    bool valid = false;
    uint32_t updatedMs = 0;
  } battery_;
  struct {
    uint16_t timeout = 5;
    uint16_t getTimeOut() const { return timeout; }
    void setTimeOut(uint16_t ms) { timeout = ms; }
  } wire_;
  SpirometerPanelTiming gaugeTiming_, displayTiming_;
  uint32_t gaugeAttemptUs = 0, displayAttemptUs = 0;
  size_t displayChunkBytes = 0;

  bool serviceBattery(uint32_t) {
    testUs += gaugeAttemptUs;
    return gaugeAttemptUs != 0;
  }
  bool serviceDisplay(uint32_t, size_t chunkBytes) {
    displayChunkBytes = chunkBytes;
    testUs += displayAttemptUs;
    return displayAttemptUs != 0;
  }
};

#include "panel_service.inc"

void testPanelTiming() {
  SpirometerPanel panel;
  testUs = UINT32_MAX - 100;
  panel.service(0, false);
  assert(panel.gaugeTiming_.attempts == 0 && panel.displayTiming_.attempts == 0);
  assert(panel.displayChunkBytes == 12);

  panel.gaugeAttemptUs = 250;
  panel.displayAttemptUs = 380;
  panel.displayChunkBytes = 0;
  panel.service(0, false, true);
  assert(micros() == 149 && panel.wire_.timeout == 5);
  assert(panel.gaugeTiming_.attempts == 1 && panel.gaugeTiming_.totalUs == 250);
  assert(panel.gaugeTiming_.maxUs == 250 && panel.displayTiming_.attempts == 0);
  assert(panel.displayChunkBytes == 0);

  panel.gaugeAttemptUs = 0;
  panel.service(0, false, true);
  assert(panel.displayChunkBytes == 6);
  panel.displayAttemptUs = 150;
  panel.service(0, true, true);
  assert(panel.displayChunkBytes == 12);
  assert(panel.displayTiming_.attempts == 2 && panel.displayTiming_.totalUs == 530);
  assert(panel.displayTiming_.maxUs == 380 && panel.gaugeTiming_.attempts == 1);

  panel.displayAttemptUs = 0;
  panel.service(0, true);
  assert(panel.displayTiming_.attempts == 2 && panel.gaugeTiming_.attempts == 1);
}
} // namespace

int main() {
  testBatteryStartup();
  testBatteryConfirmation();
  testVolume();
  testPressureTare();
  testFlowGaps();
  testPanelTiming();
}
