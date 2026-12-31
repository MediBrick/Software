#pragma once

#include <Arduino.h>

namespace EcgPanel {

constexpr uint32_t kBatteryFreshMs = 5000;
struct BatterySample {
  float rate = NAN;
  float percent = NAN;
  float voltage = NAN;
  uint32_t at = 0;
  bool valid = false;
};

struct PanelStatus {
  BatterySample battery;
  bool controllerReady = false;
  bool gaugeReady = false;
  bool oledReady = false;
  uint32_t clock = 100000;
  uint32_t recoveries = 0;
  uint32_t gaugeErrors = 0;
  uint32_t oledErrors = 0;
  uint32_t maxStepUs = 0;
  uint32_t frameBytes = 0;
  int gaugeError = 0;
  int oledError = 0;
};


PanelStatus panelSnapshot();
bool freshBattery(const BatterySample& sample, uint32_t now);
const char* batteryAvailability(const PanelStatus& panel, uint32_t now);
BatterySample readBatteryForPowerCheck();
bool startI2cController(uint32_t clock);
void applySettings(uint32_t clock, uint8_t contrast);
void requestRecovery(uint32_t clock);
bool startI2cTask();
bool stopI2cTask();
bool workerRunning();
bool workerNeedsRestart();
void cancelWorkerStop();
uint32_t shutDownBus();
void reopenBus(uint32_t clock);
bool enabled();
void enable(bool on);
void nextPage();
void publishDisplay(const char (&status)[4][22], const char (&details)[4][22]);

} // namespace EcgPanel
