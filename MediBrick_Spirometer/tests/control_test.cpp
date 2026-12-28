#include <algorithm>
#include <cassert>
#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "SpirometerBatteryPolicy.h"
#include "SpirometerVolume.h"

constexpr uint8_t LOG_LEVEL_INFO = 1, LOG_LEVEL_WARN = 2, LOG_LEVEL_ERROR = 3;
constexpr int HIGH = 1, LOW = 0, INPUT_PULLUP = 2, SDA = 3, SCL = 4;
constexpr int kBoostEnable = 12, kWakeButton = 9, ESP_SLEEP_WAKEUP_EXT0 = 2;
constexpr int PIN_I2C_POWER = 7, NEOPIXEL_POWER = 21;
using gpio_num_t = int;
constexpr uint16_t NoError = 0;
namespace UUtzinger_ELVH { constexpr int8_t kOk = 0; }
enum class Step { RestorePins, OpenBus, SampleBattery, Pressure, BoostOn, BoostOff, Flow, Ble };
std::vector<Step> steps;
uint32_t ticks = 0;
uint32_t millis() { return ticks; }
uint32_t micros() { return ticks * 1000; }
void delay(uint32_t ms) { ticks += ms; }
void delayMicroseconds(unsigned) {}
void pinMode(int, int) {}
int digitalRead(int) { return HIGH; }
void digitalWrite(int pin, int level) {
  assert(pin == kBoostEnable);
  steps.push_back(level ? Step::BoostOn : Step::BoostOff);
}
#define LOGW(...) do {} while (false)
#define LOGI(...) do {} while (false)
#define LOGE(...) do {} while (false)

struct Bus {
  bool closeOk = true, openOk = true, fastOk = true;
  uint32_t hz = 100000;
  uint32_t openedAtMs = 0;
  bool end() { return closeOk; }
  bool begin(int, int, uint32_t requested) {
    steps.push_back(Step::OpenBus);
    hz = requested;
    openedAtMs = millis();
    return openOk;
  }
  void setTimeOut(uint32_t) {}
  bool setClock(uint32_t requested) {
    if (requested == 400000 && !fastOk) return false;
    hz = requested;
    return true;
  }
  uint32_t getClock() { return hz; }
} Wire;

struct SpirometerPressure {
  static constexpr uint8_t kDefaultAddress = 0x28;
  static constexpr char kDefaultTransfer = 'A';
  static constexpr uint16_t kTareSamples = 100;
  static bool validAddress(uint8_t address) {
    return address >= 0x28 && address <= 0x78 && (address & 0x0f) == 8;
  }
  static bool validTransfer(char transfer) { return transfer >= 'A' && transfer <= 'D'; }
  int8_t probe(Bus &, uint8_t address, char) { return address == 0x28 && !failAll ? 0 : -2; }
  int8_t start(Bus &bus, uint8_t address, char transfer) {
    const int8_t result = probe(bus, address, transfer);
    if (!result) useProbedConfiguration();
    return result;
  }
  void useProbedConfiguration() { active = true; steps.push_back(Step::Pressure); }
  void stop() { active = false; }
  bool running() const { return active; }
  struct Sample { uint32_t timeUs = 200; struct { float pressure = -2.5f; } reading; } sample;
  const Sample *freshSample(uint32_t) { return active ? &sample : nullptr; }
  float pressureMbar(const Sample &sample) const { return sample.reading.pressure - zero; }
  bool startTare(uint32_t) { collecting = active; return collecting; }
  void clearTare() { zero = 0; collecting = false; }
  float zero = 0;
  bool collecting = false;
  bool active = false, failAll = false;
} pressureSensor;

struct Flow {
  unsigned startFailures = 0, attempts = 0;
  bool active = false;
  uint16_t start(Bus &) {
    steps.push_back(Step::Flow);
    active = attempts++ >= startFailures;
    return active ? 0 : 0x010e;
  }
  uint16_t resumeAfterBusRestart(Bus &bus) { return start(bus); }
  void readIdentity(Bus &) {}
  void stop() { active = false; }
  void powerLost() { stop(); }
  bool running() const { return active; }
  struct Sample { uint32_t timeUs = 100; float slm = 1.25f; } sample;
  const Sample *freshSample(uint32_t) { return active ? &sample : nullptr; }
} flowSensor;

struct SpirometerPanel {
  static constexpr uint8_t kDefaultContrast = 143;
  struct Reading { bool valid = false; float voltage = 4.1f; uint32_t updatedMs = 0; } reading;
  bool gauge = true, oled = true, canSample = true;
  void begin(uint32_t) {}
  void invalidateBus() { reading.valid = false; }
  bool hasGauge() { return gauge; }
  bool hasDisplay() { return oled; }
  bool setContrast(uint8_t) { return true; }
  void service(uint32_t now, bool) {
    if (canSample) reading = {true, 4.1f, now};
    if (now == 100) steps.push_back(Step::SampleBattery);
  }
  const Reading &battery() { return reading; }
  uint32_t batteryErrors() { return 0; }
  int8_t lastGaugeError() { return -1; }
  int8_t lastDisplayError() { return 2; }
} panel;

struct CommandReply {
  int level = 0;
  std::string message;
  std::string printed;
  template<class... Args> void diagnostic(int severity, const char *format, Args...) {
    level = severity;
    message = format;
  }
  template<class... Args> void printf(const char *format, Args... args) {
    char text[256];
    const int length = std::snprintf(text, sizeof(text), format, args...);
    assert(length >= 0 && static_cast<size_t>(length) < sizeof(text));
    message.assign(text, static_cast<size_t>(length));
    printed += message;
  }
  void println(const char *line) { message = std::string(line) + "\r\n"; }
  void printBleStats() {}
  void clear() {}
  template<class ...Args> void enqueue(Args &&...) {}
} commandReply;
using Print = CommandReply;

#include "constants.inc"
#include "profile.inc"
#include "clock_state.inc"
#include "bus_state.inc"
#include "modes.inc"

Settings settings;
Settings startupSettings;
SettingsRead readSettings(Settings &value) { value = startupSettings; return SettingsRead::Loaded; }
SpirometerVolume volumeCapture;
bool dataReporting = false, bleOn = false;
uint8_t usbStatusTicks = 0, bleStatusTicks = 0;
uint16_t flowStartError = 0;
uint32_t lastStatusMs = 0;

struct {
  SettingsRead settingsSource;
  SpirometerBatteryPolicy::StartupAction batteryStartup;
  MeasurementMode mode;
  uint32_t clockHz;
  uint16_t initialBatteryMv;
  bool wokeFromButton, gaugeReady, displayReady, bleRequested, bleReady;
  bool flowStarted, pressureStarted, measurementRequested;
} bootReport;
int sleepReport;
int wakeCause = 0;
int esp_sleep_get_wakeup_cause() { return wakeCause; }
void releaseSleepPin(gpio_num_t pin) {
  if (pin == SDA) steps.push_back(Step::RestorePins);
}
void restorePowerEnable(gpio_num_t pin, bool enabled) {
  if (pin == kBoostEnable) digitalWrite(pin, enabled ? HIGH : LOW);
  else assert(enabled && (pin == PIN_I2C_POWER || pin == NEOPIXEL_POWER));
}
void restoreWakeButton() {}
bool buttonRawPressed, buttonPressed, ignoreButtonRelease;
uint32_t buttonChangedMs;
struct SerialStub { void begin(uint32_t) {} } Serial;
struct OutputQueue {
  std::string bytes;
  void push(const char *text, size_t length) { bytes.append(text, length); }
  size_t available() const { return bytes.size(); }
} usbOutput, bleOutput;
constexpr size_t kWriteBytesPerPass = 256;
uint32_t usbRowsDropped = 0, bleRowsDropped = 0, formatLosses = 0;
bool usbSessionSeen = true;
bool usbDataEnabled() { return dataReporting && (settings.links.dataLinks & kDataUsb); }
bool bleDataEnabled() { return dataReporting && bleOn && (settings.links.dataLinks & kDataBle); }
#include "headers.inc"
#include "telemetry.inc"
int firmwareDiagnostics;
uint32_t usbReplyLosses;
void logSetOutput(int) {}
void logSetLevel(uint8_t) {}
void serialTrigger(uint32_t) {}
void startConfiguredBle() { steps.push_back(Step::Ble); bleOn = true; }
void printBootReport(CommandReply &) {}
void printFlowIdentity(CommandReply &) {}
void printPressureSettings(const Settings &, CommandReply &) {}
void printPressureStatus(CommandReply &) {}
void printPressureReading(CommandReply &) {}
const char *flowState() { return "test"; }
const char *pressureState() { return "test"; }
const char *volumeStateName() { return "test"; }
#include "volume_status.inc"
void servicePanel(uint32_t) {}
uint32_t i2cClockHz(const Settings &value) { return value.fastI2c ? 400000u : 100000u; }

#include "acquisition.inc"
#include "parse.inc"
#include "controls.inc"
#include "pressure_command.inc"

#include "profile_apply.inc"
#include "boot.inc"

enum NimBLETxPowerType { PWR_ADV, PWR_SCAN, PWR_CONN };
struct NimBLEDevice { static int getPower(NimBLETxPowerType) { return 0; } };
struct BleStub { int getMode() { return 3; } } ble;
bool bleChangePending = false;
int8_t activeBlePower = kBlePowerAuto;
char activeBleName[] = "test";
void printTransportStatus(CommandReply &, bool) {}
void printSettings(const Settings &, CommandReply &) {}
void scheduleBleChange(CommandSource) { bleChangePending = true; }
void rememberBleSettings() {}
const char *bleModeName(uint8_t) { return "test"; }
bool applyBlePower(int8_t) { return true; }
bool printableBleName(const char *name) { return *name != 0; }
size_t strlcpy(char *dest, const char *source, size_t capacity) {
  const size_t length = std::strlen(source);
  const size_t copied = length < capacity ? length : capacity - 1;
  std::memcpy(dest, source, copied);
  dest[copied] = '\0';
  return length;
}
bool saveSettings(const Settings &) { assert(false); return false; }
bool clearSettings() { assert(false); return false; }
void applyProfile(Settings, CommandSource, CommandReply &) { assert(false); }

#include "link_command.inc"
#include "profile_command.inc"

void reset(MeasurementMode mode, bool autostart) {
  steps.clear();
  ticks = 0;
  flowPowerEnabled = false;
  flowStartupRetries = 0;
  bootReport = {};
  panel = {};
  Wire = {};
  pressureSensor = {};
  flowSensor = {};
  volumeCapture = {};
  dataReporting = false;
  busReady = busClosePending = false;
  startupSettings = kDefaultSettings;
  startupSettings.mode = mode;
  startupSettings.autostart = autostart;
  wakeCause = 0;
  bleOn = false;
}

void checkBootAndRetry() {
  const std::vector<Step> idleBoot{Step::RestorePins, Step::BoostOn, Step::OpenBus, Step::SampleBattery};

  reset(MeasurementMode::Off, true);
  setup();
  assert(steps == idleBoot);
  assert(flowPowerEnabled && !measurementRequested && !bootReport.wokeFromButton);
  assert(Wire.openedAtMs >= kBoostSettleMs && Wire.openedAtMs >= kStemmaSettleMs);

  reset(MeasurementMode::Pressure, true);
  panel.oled = false;
  setup();
  assert((steps == std::vector<Step>{Step::RestorePins, Step::BoostOn, Step::OpenBus,
                                   Step::SampleBattery, Step::Pressure}));
  assert(flowPowerEnabled && pressureSensor.running() && !flowSensor.running() && !bootReport.displayReady);

  reset(MeasurementMode::Flow, true);
  setup();
  assert((steps == std::vector<Step>{Step::RestorePins, Step::BoostOn, Step::OpenBus,
                                   Step::SampleBattery, Step::Flow}));
  assert(flowSensor.running() && !pressureSensor.running());

  reset(MeasurementMode::Combined, false);
  wakeCause = ESP_SLEEP_WAKEUP_EXT0;
  startupSettings.fastI2c = true;
  setup();
  assert(steps == idleBoot);
  assert(flowPowerEnabled && !measurementRequested && !pressureSensor.running() && bootReport.wokeFromButton);
  assert(bootReport.clockHz == 400000 && bootReport.initialBatteryMv == 4100);

  reset(MeasurementMode::Combined, true);
  startupSettings.links.bleEnabled = true;
  flowSensor.startFailures = 1;
  setup();
  assert((steps == std::vector<Step>{Step::RestorePins, Step::BoostOn, Step::OpenBus,
              Step::SampleBattery, Step::Pressure, Step::Flow, Step::Ble}));
  assert(bootReport.initialBatteryMv == 4100 && !bootReport.flowStarted && pressureSensor.running());
  assert(bootReport.batteryStartup == SpirometerBatteryPolicy::StartupAction::Unqualified);
  assert(flowStartupRetries == 3);
  delay(999);
  serviceFlowStartupRetry();
  assert(flowSensor.attempts == 1);
  delay(1);
  serviceFlowStartupRetry();
  assert(flowSensor.attempts == 2 && flowSensor.running() && flowStartupRetries == 0);

  reset(MeasurementMode::Combined, true);
  flowSensor.startFailures = 100;
  setup();
  for (unsigned retry = 0; retry < 6; ++retry) {
    delay(kFlowStartupRetryMs);
    serviceFlowStartupRetry();
  }
  assert(flowSensor.attempts == 4 && flowStartupRetries == 0 && pressureSensor.running());
  assert(flowPowerEnabled);

  reset(MeasurementMode::Combined, true);
  flowSensor.startFailures = 1;
  setup();
  handleAcquisitionCommand("<", commandReply);
  delay(kFlowStartupRetryMs);
  serviceFlowStartupRetry();
  assert(flowSensor.attempts == 1 && flowStartupRetries == 0 && !measurementRequested && flowPowerEnabled);

  reset(MeasurementMode::Combined, true);
  panel.canSample = false;
  setup();
  assert(ticks == std::max(kStemmaSettleMs, kBoostSettleMs) + kInitialBatteryWaitMs);
  assert(bootReport.initialBatteryMv == 0 && flowSensor.running());

  reset(MeasurementMode::Combined, true);
  panel.gauge = false;
  setup();
  assert(!bootReport.gaugeReady && bootReport.flowStarted && bootReport.pressureStarted);

  reset(MeasurementMode::Combined, true);
  Wire.openOk = false;
  panel.gauge = panel.oled = false;
  setup();
  assert((steps == std::vector<Step>{Step::RestorePins, Step::BoostOn, Step::OpenBus}));
  assert(flowPowerEnabled && !busReady && !flowSensor.running() && !pressureSensor.running());
}

void checkControlsAndRecovery() {
  reset(MeasurementMode::Combined, false);
  setup();
  handleFlowPowerCommand("B0", commandReply);
  handleAcquisitionCommand(">", commandReply);
  assert(!flowPowerEnabled && !flowSensor.running() && pressureSensor.running());
  flowSensor.startFailures = 1;
  handleFlowPowerCommand("B1", commandReply);
  assert(commandReply.level == LOG_LEVEL_WARN && flowPowerEnabled && !flowSensor.running());
  handleAcquisitionCommand(">", commandReply);
  assert(flowPowerEnabled && flowSensor.running());
  handleFlowPowerCommand("B0", commandReply);
  assert(!flowPowerEnabled && !flowSensor.running() && pressureSensor.running());
  steps.clear();
  restorePeripheralPins();
  assert((steps == std::vector<Step>{Step::RestorePins, Step::BoostOff}));

  reset(MeasurementMode::Off, true);
  setup();
  flowSensor.startFailures = 1;
  handleModeCommand("m3", commandReply);
  assert(commandReply.level == LOG_LEVEL_WARN && settings.mode == MeasurementMode::Combined && flowPowerEnabled);
  assert(measurementRequested && pressureSensor.running() && !flowSensor.running());
  handleModeCommand("m3", commandReply);
  assert(flowSensor.running() && pressureSensor.running());

  handleModeCommand("m0", commandReply);
  assert(flowPowerEnabled && !flowSensor.running() && !pressureSensor.running());
  handleModeCommand("m3", commandReply);

  Wire.closeOk = false;
  restartSharedI2c(commandReply);
  assert(i2cRestart.result == I2cRestartResult::CloseFailed && !busReady && busClosePending);
  assert(!flowSensor.running() && !pressureSensor.running() && flowPowerEnabled);
  Wire.closeOk = true;
  panel.oled = false;
  restartSharedI2c(commandReply);
  assert(i2cRestart.result == I2cRestartResult::Reopened && busReady && !busClosePending);
  assert(flowSensor.running() && pressureSensor.running() && !i2cRestart.displayReady);

  handlePressureCommand("Qa0x38", commandReply);
  assert(commandReply.level == LOG_LEVEL_ERROR && settings.pressureAddress == 0x28 && pressureSensor.running());
  handlePressureCommand("Qa0x28junk", commandReply);
  assert(commandReply.level == LOG_LEVEL_ERROR && settings.pressureAddress == 0x28);
  handlePressureCommand("QtAA", commandReply);
  assert(commandReply.level == LOG_LEVEL_ERROR && settings.pressureTransfer == 'A');
  handlePressureCommand("Qz", commandReply);
  assert(pressureSensor.collecting && commandReply.level == LOG_LEVEL_INFO);
  handlePressureCommand("Qz0", commandReply);
  assert(!pressureSensor.collecting);
  pressureSensor.stop();
  handlePressureCommand("Qz", commandReply);
  assert(!pressureSensor.collecting && commandReply.level == LOG_LEVEL_ERROR);
  startPressureAcquisition();

  for (const char *value : {"Vc0", "Vc-1", "Vcnan", "Vcinf", "Vc1.2x", "Vc1e100"}) {
    handleVolumeCommand(value, commandReply);
    assert(commandReply.level == LOG_LEVEL_ERROR && settings.volumeFactor == 1.0f);
  }
  long value = 0;
  assert(parseInteger("255", 1, 255, value) && value == 255);
  for (const char *invalid : {"0", "256", "1.5", "1x", "100000000000000000000", ""}) {
    assert(!parseInteger(invalid, 1, 255, value));
  }

  settings = kDefaultSettings;
  const Settings before = settings;
  for (const char *retired : {"La2", "Lnold", "Lm1", "Lt0", "Lta"}) {
    handleLinkCommand(retired, commandReply, CommandSource::Usb);
    assert(commandReply.level == LOG_LEVEL_ERROR && std::memcmp(&before, &settings, sizeof(settings)) == 0);
  }
  handlePersistenceCommand("Pr1", commandReply, CommandSource::Usb);
  assert(commandReply.level == LOG_LEVEL_ERROR && std::memcmp(&before, &settings, sizeof(settings)) == 0);

  handleLinkCommand("Lsa4", commandReply, CommandSource::Usb);
  assert(settings.usbDecimation == 4 && settings.bleDecimation == 1);
  handleLinkCommand("Lba2.5", commandReply, CommandSource::Ble);
  assert(commandReply.level == LOG_LEVEL_ERROR && settings.bleDecimation == 1);

  Settings candidate = kDefaultSettings;
  candidate.fastI2c = true;
  Wire.fastOk = false;
  assert(!applyProfileClock(candidate) && !candidate.fastI2c && busReady);
  assert(clockSetupFailure.requestedHz == 400000 && clockSetupFailure.recoveredHz == 100000);
  candidate.pressureAddress = 0x38;
  assert(!applyProfilePressure(candidate, true) && candidate.pressureAddress == 0x28 && pressureSensor.running());
  assert(std::strcmp(pressureSetupFailure.outcome, "Factory configuration applied") == 0);
  candidate.pressureAddress = 0x38;
  pressureSensor.failAll = true;
  assert(!applyProfilePressure(candidate, true) && candidate.pressureAddress == 0x28 && pressureSensor.running());
  assert(std::strcmp(pressureSetupFailure.outcome, "Previous configuration kept") == 0);
}

void checkStreamingAndModeQuery() {
  reset(MeasurementMode::Combined, true);
  setup();
  lastStatusMs = ticks;
  usbOutput.bytes.clear();
  bleOutput.bytes.clear();
  usbStatusTicks = bleStatusTicks = 0;
  settings.links.dataLinks = kDataAll;
  settings.bleDecimation = 2;
  bleOn = true;
  delay(40);
  serviceStatusOutput();
  assert(usbOutput.bytes.empty() && bleOutput.bytes.empty());

  dataReporting = true;
  serviceStatusOutput();
  assert(usbOutput.bytes == "100,1.250,200,-2.500\r\n" && bleOutput.bytes.empty());
  constexpr char combinedHeader[] = "[#] SPIROMETER_FIELDS,flow_time_us(optional),flow_slm(optional),"
                                    "pressure_time_us(optional),pressure_mbar(optional)";
  printTelemetryHeaders(commandReply);
  assert(commandReply.message == std::string(combinedHeader) + "\r\n");
  handleModeCommand("m", commandReply);
  assert(commandReply.message.find("[#] Mode m3 ") == 0);
  assert(commandReply.message.substr(commandReply.message.size() - 2) == "\r\n");
  assert(settings.mode == MeasurementMode::Combined && measurementRequested && dataReporting);

  usbOutput.bytes.clear();
  settings.mode = MeasurementMode::Flow;
  delay(40);
  serviceStatusOutput();
  assert(usbOutput.bytes == "100,1.250\r\n" && bleOutput.bytes == usbOutput.bytes);
  printTelemetryHeaders(commandReply);
  assert(commandReply.message == "[#] SPIROMETER_FIELDS,flow_time_us,flow_slm\r\n");
  usbOutput.bytes.clear();
  settings.mode = MeasurementMode::Pressure;
  delay(40);
  serviceStatusOutput();
  assert(usbOutput.bytes == "200,-2.500\r\n");
  printTelemetryHeaders(commandReply);
  assert(commandReply.message == "[#] SPIROMETER_FIELDS,pressure_time_us,pressure_mbar\r\n");
  handleVolumeCommand("VS", commandReply);
  assert(commandReply.level == LOG_LEVEL_ERROR && volumeCapture.state() == SpirometerVolume::State::Idle);

  const std::string notice = "[#] No valid sensor data.\r\n";
  usbOutput.bytes.clear();
  bleOutput.bytes.clear();
  flowSensor.active = pressureSensor.active = false;
  delay(999);
  serviceStatusOutput();
  assert(usbOutput.bytes.empty() && bleOutput.bytes.empty());
  delay(1);
  serviceStatusOutput();
  assert(usbOutput.bytes == "[ERROR] No valid pressure data.\r\n" && bleOutput.bytes == usbOutput.bytes);

  flowSensor.startFailures = 100;
  handleModeCommand("m2", commandReply);
  assert(commandReply.level == LOG_LEVEL_ERROR && settings.mode == MeasurementMode::Flow);
  usbOutput.bytes.clear();
  delay(1000);
  serviceStatusOutput();
  assert(usbOutput.bytes == "[ERROR] No valid flow data.\r\n");

  pressureSensor.failAll = true;
  handleModeCommand("m1", commandReply);
  assert(commandReply.level == LOG_LEVEL_ERROR && settings.mode == MeasurementMode::Pressure);
  flowSensor.startFailures = 0;
  handleModeCommand("m3", commandReply);
  assert(commandReply.level == LOG_LEVEL_WARN && flowSensor.running() && !pressureSensor.running());
  usbOutput.bytes.clear();
  delay(40);
  serviceStatusOutput();
  assert(usbOutput.bytes == "100,1.250,,\r\n");
  flowSensor.active = false;
  pressureSensor.active = true;
  usbOutput.bytes.clear();
  delay(40);
  serviceStatusOutput();
  assert(usbOutput.bytes == ",,200,-2.500\r\n");

  usbOutput.bytes.assign(kWriteBytesPerPass - 1, 'x');
  bleOutput.bytes.clear();
  const auto droppedBefore = usbRowsDropped;
  measurementRequested = false;
  delay(1000);
  serviceStatusOutput();
  assert(usbRowsDropped == droppedBefore + 1 && usbOutput.available() == kWriteBytesPerPass - 1);
  assert(bleOutput.bytes == notice);
}

void checkVolumeStreaming() {
  reset(MeasurementMode::Flow, true);
  setup();
  lastStatusMs = ticks;
  dataReporting = true;
  usbOutput.bytes.clear();
  handleVolumeCommand("VS", commandReply);
  printTelemetryHeaders(commandReply);
  constexpr char volumeHeader[] = ",volume_l,max_inhaled_l(optional),min_exhaled_l(optional),tidal_l(optional)\r\n";
  assert(commandReply.message == std::string("[#] SPIROMETER_FIELDS,flow_time_us,flow_slm") + volumeHeader);
  delay(40);
  serviceStatusOutput();
  assert(usbOutput.bytes == "100,1.250,0,,,\r\n");

  handleModeCommand("m3", commandReply);
  handleVolumeCommand("Vc2", commandReply);
  printTelemetryHeaders(commandReply);
  assert(commandReply.message == std::string("[#] SPIROMETER_FIELDS,flow_time_us(optional),flow_slm(optional),"
                                             "pressure_time_us(optional),pressure_mbar(optional)") + volumeHeader);
  usbOutput.bytes.clear();
  for (float flow : {-6.0f, -6.0f, -6.0f, 6.0f, 6.0f, 6.0f, 6.0f, -6.0f, -6.0f, -6.0f}) {
    volumeCapture.update(micros(), flow);
    delay(10);
  }
  serviceStatusOutput();
  assert(usbOutput.bytes == "100,1.250,200,-2.500,0.002,0.0045,-0.0025,0.007\r\n");
  commandReply.printed.clear();
  handleVolumeCommand("V", commandReply);
  assert(commandReply.printed == "[#] Volume test. Correction factor Vc2.\n"
                                 "[#] Current 0.002 L.\n"
                                 "[#] Last breath max inhaled 0.0045 L, min exhaled -0.0025 L, tidal 0.007 L.\n");
  handleVolumeCommand("Vs", commandReply);
  assert(!settings.volumeEnabled && volumeCapture.state() == SpirometerVolume::State::Held);
  usbOutput.bytes.clear();
  delay(40);
  serviceStatusOutput();
  assert(usbOutput.bytes == "100,1.250,200,-2.500\r\n");
  handleVolumeCommand("V", commandReply);
  assert(commandReply.message.find("tidal 0.007 L") != std::string::npos);
  handleVolumeCommand("Vc", commandReply);
  assert(commandReply.message == "[#] Volume correction factor Vc2.\n");
  handleVolumeCommand("VS", commandReply);
  assert(settings.volumeEnabled && volumeCapture.liters(1).hasBreath);

  handleVolumeCommand("Vz", commandReply);
  printTelemetryHeaders(commandReply);
  assert(commandReply.message.find("volume_l") != std::string::npos);
  usbOutput.bytes.clear();
  delay(40);
  serviceStatusOutput();
  assert(usbOutput.bytes == "100,1.250,200,-2.500,0,,,\r\n");
  handleModeCommand("m0", commandReply);
  printTelemetryHeaders(commandReply);
  assert(commandReply.message == "[#] No telemetry fields in the current configuration.\r\n");
}

void checkSavedVolumeStartup() {
  reset(MeasurementMode::Combined, true);
  startupSettings.volumeEnabled = 1;
  flowSensor.startFailures = 1;
  setup();
  assert(volumeCapture.state() == SpirometerVolume::State::Idle && telemetryIncludesVolume());
  delay(kFlowStartupRetryMs);
  serviceFlowStartupRetry();
  assert(volumeCapture.state() == SpirometerVolume::State::Measuring && !dataReporting);

  reset(MeasurementMode::Flow, false);
  startupSettings.volumeEnabled = 1;
  setup();
  assert(!measurementRequested && volumeCapture.state() == SpirometerVolume::State::Idle);
  handleAcquisitionCommand(">", commandReply);
  assert(measurementRequested && volumeCapture.state() == SpirometerVolume::State::Measuring);

  reset(MeasurementMode::Pressure, true);
  startupSettings.volumeEnabled = 1;
  setup();
  assert(!telemetryIncludesVolume() && volumeCapture.state() == SpirometerVolume::State::Idle);
  handleModeCommand("m2", commandReply);
  assert(telemetryIncludesVolume() && volumeCapture.state() == SpirometerVolume::State::Measuring);
}

int main() {
  checkBootAndRetry();
  checkControlsAndRecovery();
  checkStreamingAndModeQuery();
  checkVolumeStreaming();
  checkSavedVolumeStartup();
}
