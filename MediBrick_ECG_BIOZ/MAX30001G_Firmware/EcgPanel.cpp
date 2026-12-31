#include "EcgPanel.h"

#include <atomic>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <SparkFun_MAX1704x_Fuel_Gauge_Arduino_Library.h>

#include "../../Common/OledFrameTransfer.h"
#include "../../Common/PanelPages.h"

namespace EcgPanel {

namespace {
constexpr uint8_t SCREEN_ADDRESS = 0x3c;
constexpr uint32_t BATTERY_POLL_MS = 2000;
GFXcanvas1 display(128, 32);
uint8_t frame[MediBrickPanel::OledFrameTransfer::kBytes]{};
bool oledSeen = false;
MediBrickPanel::OledFrameTransfer frameTransfer;
portMUX_TYPE panelMux = portMUX_INITIALIZER_UNLOCKED;
PanelStatus panelStatus;
PanelStatus busStatus;
char panelLines[4][22]{};
char panelDetails[4][22]{};
std::atomic<bool> oledEnabled{true};
std::atomic<uint32_t> panelConfig{0};
std::atomic<uint32_t> requestedI2cClock{100000};
std::atomic<uint8_t> requestedContrast{0x8f};
std::atomic<uint32_t> i2cRecoveryGeneration{0};
std::atomic<uint8_t> displayPage{0};
std::atomic<bool> i2c_task_quit{false};
std::atomic<bool> i2c_task_done{true};

} // namespace

PanelStatus panelSnapshot() {
  portENTER_CRITICAL(&panelMux);
  const PanelStatus copy = panelStatus;
  portEXIT_CRITICAL(&panelMux);
  return copy;
}

void publishPanelStatus() {
  portENTER_CRITICAL(&panelMux);
  panelStatus = busStatus;
  portEXIT_CRITICAL(&panelMux);
}

bool freshBattery(const BatterySample& sample, uint32_t now) {
  return sample.valid && now - sample.at <= kBatteryFreshMs;
}

const char* batteryAvailability(const PanelStatus& panel, uint32_t now) {
  if (!panel.gaugeReady) return "Gauge unavailable";
  if (!freshBattery(panel.battery, now)) return "Battery stale";
  if (panel.battery.voltage < 2.5f) return "Battery absent";
  return nullptr;
}

int readGauge(uint8_t reg, uint16_t& value) {
  Wire.beginTransmission(0x36);
  Wire.write(reg);
  const int status = Wire.endTransmission(false);
  if (status) return status;
  const int received = Wire.requestFrom(0x36, 2);
  if (received != 2) return 100 + received;
  value = (Wire.read() << 8) | Wire.read();
  return 0;
}

int writeGauge(uint8_t reg, uint16_t value) {
  Wire.beginTransmission(0x36);
  Wire.write(reg);
  Wire.write(value >> 8);
  Wire.write(value & 0xff);
  return Wire.endTransmission();
}

int setGaugeSleep(bool sleep) {
  uint16_t config = 0;
  int result = readGauge(MAX17043_CONFIG, config);
  if (result) return result;
  if (sleep) {
    result = writeGauge(MAX17043_MODE, MAX17048_MODE_ENSLEEP);
    if (result) return result;
  }
  const uint16_t next = sleep ? config | MAX17043_CONFIG_SLEEP : config & ~MAX17043_CONFIG_SLEEP;
  if (next != config) result = writeGauge(MAX17043_CONFIG, next);
  return result;
}

int sendOled(uint8_t control, const uint8_t* bytes, size_t count) {
  Wire.beginTransmission(SCREEN_ADDRESS);
  Wire.write(control);
  const size_t queued = Wire.write(bytes, count);
  const int status = Wire.endTransmission();
  return queued == count ? status : 100 + queued;
}

int setOledPower(bool on) {
  const uint8_t enable[] = {0x8d, 0x14, 0x81, requestedContrast.load(), 0xaf};
  const uint8_t disable[] = {0xae, 0x8d, 0x10};
  return on ? sendOled(0, enable, sizeof(enable)) : sendOled(0, disable, sizeof(disable));
}

void reportOledFailure(int error) {
  ++busStatus.oledErrors;
  busStatus.oledError = error;
  busStatus.oledReady = false;
  frameTransfer.invalidate();
}

void reportGaugeFailure(int error) {
  ++busStatus.gaugeErrors;
  busStatus.gaugeError = error;
  busStatus.gaugeReady = false;
  busStatus.battery.valid = false;
}

bool initializeGauge() {
  uint16_t version = 0;
  const int error = readGauge(MAX17043_VERSION, version);
  if (error || !version || version == 0xffff) {
    reportGaugeFailure(error ? error : -1);
    return false;
  }
  const int wakeError = setGaugeSleep(false);
  if (wakeError) {
    reportGaugeFailure(wakeError);
    return false;
  }
  busStatus.gaugeReady = true;
  return true;
}

bool sampleGauge(BatterySample& sample) {
  uint16_t voltage = 0, percent = 0, rate = 0;
  int error = readGauge(MAX17043_VCELL, voltage);
  if (!error) error = readGauge(MAX17043_SOC, percent);
  if (!error) error = readGauge(MAX17048_CRATE, rate);
  if (error || voltage == 0xffff || percent == 0xffff) {
    reportGaugeFailure(error ? error : -2);
    return false;
  }
  sample = {static_cast<int16_t>(rate) * 0.208f, percent / 256.0f, voltage * 0.000078125f, millis(), true};
  return true;
}

void applySettings(uint32_t clock, uint8_t contrast) {
  requestedContrast.store(contrast);
  if (requestedI2cClock.exchange(clock) != clock) ++i2cRecoveryGeneration;
  ++panelConfig;
}

void requestRecovery(uint32_t clock) {
  requestedI2cClock.store(clock);
  ++i2cRecoveryGeneration;
}

bool enabled() { return oledEnabled.load(); }

void enable(bool on) {
  oledEnabled.store(on);
  ++panelConfig;
}

void nextPage() { displayPage.store((displayPage.load() + 1) % 3); }

void publishDisplay(const char (&status)[4][22], const char (&details)[4][22]) {
  portENTER_CRITICAL(&panelMux);
  memcpy(panelLines, status, sizeof(panelLines));
  memcpy(panelDetails, details, sizeof(panelDetails));
  portEXIT_CRITICAL(&panelMux);
}

BatterySample readBatteryForPowerCheck() {
  BatterySample sample;
  if (busStatus.gaugeReady || initializeGauge()) sampleGauge(sample);
  busStatus.battery = sample;
  publishPanelStatus();
  return sample;
}

void renderPanel(uint8_t page) {
  display.fillScreen(0);
  display.setTextColor(1);
  display.setTextSize(1);
  if (page == 2) {
    const auto& sample = busStatus.battery;
    MediBrickPanel::drawBatteryPage(display, MediBrickPanel::batteryPage(sample.percent, sample.voltage,
                                       sample.rate, batteryAvailability(busStatus, millis())));
  } else {
    char lines[4][22];
    portENTER_CRITICAL(&panelMux);
    memcpy(lines, page == 1 ? panelDetails : panelLines, sizeof(lines));
    portEXIT_CRITICAL(&panelMux);
    for (int row = 0; row < 4; ++row) {
      display.setCursor(0, row * 8);
      display.print(lines[row]);
    }
  }
  // GFXcanvas1 packs horizontal pixels. The controller writes vertical
  // eight-pixel pages in increasing column order.
  for (unsigned pageIndex = 0; pageIndex < 4; ++pageIndex) {
    for (unsigned column = 0; column < 128; ++column) {
      uint8_t pixels = 0;
      for (unsigned bit = 0; bit < 8; ++bit) {
        if (display.getPixel(column, pageIndex * 8 + bit)) pixels |= 1U << bit;
      }
      frame[pageIndex * 128 + column] = pixels;
    }
  }
  frameTransfer.queue();
}

bool startI2cController(uint32_t clock) {
  Wire.setTimeOut(3);
  busStatus.clock = clock;
  busStatus.controllerReady = Wire.begin(SDA, SCL, clock);
  return busStatus.controllerReady;
}

void i2cTask(void*) {
  uint32_t lastBatteryMs = 0, lastRenderMs = 0, oledRetryAt = 0;
  uint32_t recovery = i2cRecoveryGeneration.load();
  uint32_t config = UINT32_MAX;
  uint8_t page = UINT8_MAX;
  uint8_t oledInit = 0;
  uint8_t batteryStep = 0;
  uint16_t gaugeValues[3]{};
  while (!i2c_task_quit.load()) {
    const uint32_t started = micros();
    const uint32_t now = millis();
    const uint32_t nextRecovery = i2cRecoveryGeneration.load();
    if (recovery != nextRecovery) {
      recovery = nextRecovery;
      Wire.end();
      const bool opened = startI2cController(requestedI2cClock.load());
      ++busStatus.recoveries;
      busStatus.battery.valid = false;
      busStatus.gaugeReady = false;
      busStatus.oledReady = false;
      frameTransfer.invalidate();
      lastBatteryMs = 0;
      batteryStep = 0;
      oledRetryAt = 0;
      config = UINT32_MAX;
      oledInit = 0;
      if (!opened) {
        reportGaugeFailure(-3);
        reportOledFailure(-3);
      }
    } else if (batteryStep || !lastBatteryMs || now - lastBatteryMs >= BATTERY_POLL_MS) {
      if (!batteryStep) {
        lastBatteryMs = now;
        if (busStatus.gaugeReady || initializeGauge()) batteryStep = 1;
      } else {
        constexpr uint8_t registers[] = {MAX17043_VCELL, MAX17043_SOC, MAX17048_CRATE};
        const int error = readGauge(registers[batteryStep - 1], gaugeValues[batteryStep - 1]);
        if (error) {
          reportGaugeFailure(error);
          batteryStep = 0;
        } else if (++batteryStep == 4) {
          batteryStep = 0;
          if (gaugeValues[0] == 0xffff || gaugeValues[1] == 0xffff) reportGaugeFailure(-2);
          else busStatus.battery = {static_cast<int16_t>(gaugeValues[2]) * 0.208f,
                                   gaugeValues[1] / 256.0f, gaugeValues[0] * 0.000078125f, now, true};
        }
      }
    } else if ((!busStatus.oledReady || config != panelConfig.load()) &&
               (!oledRetryAt || static_cast<int32_t>(now - oledRetryAt) >= 0)) {
      int error = 0;
      if (!display.getBuffer()) error = -1;
      else if (!busStatus.oledReady && oledInit == 0) {
        const uint8_t geometry[] = {0xae, 0xd5, 0x80, 0xa8, 31, 0xd3, 0, 0x40,
                                    0x20, 0, 0xa1, 0xc8, 0xda, 0x02};
        error = sendOled(0, geometry, sizeof(geometry));
        if (!error) {
          oledSeen = true;
          oledInit = 1;
        }
      } else if (!busStatus.oledReady && oledInit == 1) {
        const uint8_t panelMode[] = {0xd9, 0xf1, 0xdb, 0x40, 0xa4, 0xa6, 0x2e};
        error = sendOled(0, panelMode, sizeof(panelMode));
        if (!error) oledInit = 2;
      } else {
        config = panelConfig.load();
        error = setOledPower(oledEnabled.load());
        if (!error) {
          busStatus.oledReady = true;
          frameTransfer.invalidate();
          page = UINT8_MAX;
          oledRetryAt = 0;
        }
      }
      if (error) {
        reportOledFailure(error);
        oledInit = 0;
        oledRetryAt = now + 2000;
      }
    } else if (busStatus.oledReady && oledEnabled.load()) {
      const uint8_t selected = displayPage.load();
      if (selected != page || (!frameTransfer.pending() && now - lastRenderMs >= 150)) {
        if (selected != page) frameTransfer.invalidate();
        page = selected;
        lastRenderMs = now;
        renderPanel(page);
      }
      int error = 0;
      const auto result = frameTransfer.service(frame, 32,
        [&](uint8_t control, const uint8_t* bytes, size_t count) {
          error = sendOled(control, bytes, count);
          return error == 0;
        });
      if (result == MediBrickPanel::OledFrameTransfer::Step::Failed) {
        reportOledFailure(error);
        oledInit = 0;
        oledRetryAt = now + 2000;
      }
    }
    const uint32_t elapsed = micros() - started;
    busStatus.frameBytes = frameTransfer.transferredBytes();
    busStatus.maxStepUs = max(busStatus.maxStepUs, elapsed);
    publishPanelStatus();
    vTaskDelay(1);
  }
  i2c_task_done.store(true);
  vTaskDelete(nullptr);
}

bool startI2cTask() {
  i2c_task_quit.store(false);
  i2c_task_done.store(false);
  if (xTaskCreatePinnedToCore(i2cTask, "ecg-i2c", 4096, nullptr, 1, nullptr, 0) == pdPASS) return true;
  i2c_task_done.store(true);
  return false;
}

bool stopI2cTask() {
  i2c_task_quit.store(true);
  const uint32_t start = millis();
  while (!i2c_task_done.load() && millis() - start < 250) delay(1);
  return i2c_task_done.load();
}


bool workerRunning() { return !i2c_task_done.load(); }
bool workerNeedsRestart() { return i2c_task_done.load() && !i2c_task_quit.load(); }
void cancelWorkerStop() { i2c_task_quit.store(false); }

// Called only after worker ownership has been released.
uint32_t shutDownBus() {
  uint32_t faults = 0;
  frameTransfer.cancel();
  if (oledSeen && setOledPower(false)) faults |= 1U << 1;
  if (busStatus.gaugeReady && setGaugeSleep(true)) faults |= 1U << 2;
  if (!Wire.end()) faults |= 1U << 5;
  pinMode(SDA, INPUT);
  pinMode(SCL, INPUT);
  return faults;
}

void reopenBus(uint32_t clock) {
  startI2cController(clock);
  busStatus.gaugeReady = false;
  busStatus.oledReady = false;
  frameTransfer.invalidate();
}

} // namespace EcgPanel
