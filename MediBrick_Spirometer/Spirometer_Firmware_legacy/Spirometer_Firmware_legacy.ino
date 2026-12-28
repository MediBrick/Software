/*
 * MediBrick Spirometer firmware for the Adafruit Feather ESP32-S3.
 * Based on Activity v2 startup, front panel and serial command handling.
 * USB and BLE report signed air flow, differential pressure, and battery status.
 */

#include <Arduino.h>
#include <BLESerial.h>
#include <Linereader.h>
#include <Preferences.h>
#include <RingBuffer.h>
#include <logger.h>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <driver/gpio.h>
#include <driver/rtc_io.h>
#include <esp_sleep.h>

#include "SpirometerFlow.h"
#include "SpirometerPanel.h"
#include "SpirometerPressure.h"
#include "SpirometerVolume.h"

constexpr auto kWakeButton = GPIO_NUM_12;
constexpr auto kBoostEnable = GPIO_NUM_6;
constexpr uint32_t kDefaultSerialBaud = 500000;
constexpr uint32_t kMinSerialBaud = 9600;
constexpr uint32_t kMaxSerialBaud = 2000000;
constexpr uint32_t kStandardI2cHz = 100000;
constexpr uint32_t kFastI2cHz = 400000;
constexpr uint32_t kSerialTriggerSeconds = 0;
constexpr uint32_t kStatusIntervalMs = 1000;
constexpr uint32_t kSensorOutputIntervalMs = 40;
constexpr uint16_t kI2cTimeoutMs = 5;
constexpr uint8_t kDefaultSampleDecimation = 1;
constexpr size_t kBleNameMax = 24;
constexpr int8_t kBlePowerAuto = 127;
constexpr int8_t kBlePowerMin = -24;
constexpr int8_t kBlePowerMax = 9;
constexpr uint32_t kBleStallMs = 5000;
constexpr uint8_t kDataUsb = 1;
constexpr uint8_t kDataBle = 2;
constexpr uint8_t kDataAll = kDataUsb | kDataBle;
constexpr uint32_t kButtonDebounceMs = 50;
constexpr uint32_t kSleepHoldMs = 2000;
constexpr uint32_t kSleepNoticeMs = 250;
constexpr uint32_t kPanelRefreshMs = 200;

struct LinkSettings {
  uint8_t bleEnabled = 0;
  uint8_t bleMode = 3;
  int8_t blePower = kBlePowerAuto;
  uint8_t dataLinks = kDataUsb;
  uint8_t decimation = kDefaultSampleDecimation;
  uint8_t logLevel = LOG_LEVEL_INFO;
  char bleName[kBleNameMax + 1] = "MediBrickSpirometer";
};

enum class CommandSource { Usb, Ble };
enum class SettingsRead { Loaded, Missing, Invalid };
enum class MeasurementMode : uint8_t { Pressure = 1, Flow = 2, Combined = 3 };

struct Settings {
  uint8_t version = 3;
  LinkSettings links{};
  uint8_t autostart = 1;
  uint8_t fastI2c = 0;
  uint8_t reserved[2]{};
  uint32_t hostSerialBaud = kDefaultSerialBaud;
  uint8_t pressureAddress = SpirometerPressure::kDefaultAddress;
  char pressureTransfer = SpirometerPressure::kDefaultTransfer;
  uint8_t pressureReserved[2]{};
  MeasurementMode mode = MeasurementMode::Combined;
  uint8_t volumeReserved[3]{};
  float volumeFactor = 1.0f;
};

constexpr Settings kDefaultSettings{};
constexpr char kSettingsNamespace[] = "Spirometer";
constexpr char kSettingsKey[] = "settings";
constexpr size_t kV1SettingsBytes = 40;
constexpr size_t kV2SettingsBytes = 44;
static_assert(offsetof(Settings, hostSerialBaud) == 36 &&
              offsetof(Settings, pressureAddress) == kV1SettingsBytes &&
              offsetof(Settings, mode) == kV2SettingsBytes && offsetof(Settings, volumeFactor) == 48 &&
              sizeof(Settings) == 52,
              "Update the NVS schema when the settings layout changes.");

Settings settings;
SpirometerPanel panel(Wire);
SpirometerFlow flowSensor;
SpirometerPressure pressureSensor;
SpirometerVolume volumeCapture;
uint16_t flowStartError = NoError;
int8_t pressureStartError = UUtzinger_ELVH::kOk;
bool busReady = false;
bool measurementRequested = false;
bool flowPowerEnabled = true;
uint32_t lastStatusMs = 0;
uint8_t statusTicks = 0;

struct BootReport {
  SettingsRead settingsSource = SettingsRead::Missing;
  uint32_t clockHz = 0;
  bool wokeFromButton = false;
  bool displayReady = false;
  bool gaugeReady = false;
  bool bleRequested = false;
  bool bleReady = false;
  bool measurementRequested = false;
  bool flowStarted = false;
  bool pressureStarted = false;
  MeasurementMode mode = MeasurementMode::Combined;
};

BootReport bootReport;

const char *measurementModeName(MeasurementMode mode);
const char *measurementModeName(MeasurementMode mode) {
  switch (mode) {
    case MeasurementMode::Pressure: return "Pressure";
    case MeasurementMode::Flow: return "Flow";
    case MeasurementMode::Combined: return "Flow + pressure";
  }
  return "Unknown mode";
}

bool hasFlow(MeasurementMode mode);
bool hasFlow(MeasurementMode mode) { return mode != MeasurementMode::Pressure; }

bool hasPressure(MeasurementMode mode);
bool hasPressure(MeasurementMode mode) { return mode != MeasurementMode::Flow; }

const char *volumeStateName() {
  switch (volumeCapture.state()) {
    case SpirometerVolume::State::Idle: return "idle";
    case SpirometerVolume::State::Armed: return "armed";
    case SpirometerVolume::State::Measuring: return "measuring";
    case SpirometerVolume::State::Complete: return "complete";
    case SpirometerVolume::State::Interrupted: return "interrupted";
  }
  return "unknown";
}

uint32_t i2cClockHz(const Settings &s) {
  return s.fastI2c ? kFastI2cHz : kStandardI2cHz;
}

bool validBleName(const char *name) {
  const size_t length = strnlen(name, kBleNameMax + 1);
  if (length == 0 || length > kBleNameMax) return false;
  for (size_t i = 0; i < length; ++i) {
    if (name[i] < ' ' || name[i] > '~') return false;
  }
  return true;
}

bool validSettings(const Settings &s) {
  return s.version == kDefaultSettings.version && s.autostart <= 1 && s.fastI2c <= 1 &&
         s.mode >= MeasurementMode::Pressure && s.mode <= MeasurementMode::Combined &&
         std::isfinite(s.volumeFactor) && s.volumeFactor > 0 &&
         s.hostSerialBaud >= kMinSerialBaud && s.hostSerialBaud <= kMaxSerialBaud &&
         s.links.bleEnabled <= 1 && s.links.bleMode <= 3 &&
         (s.links.blePower == kBlePowerAuto ||
          (s.links.blePower >= kBlePowerMin && s.links.blePower <= kBlePowerMax)) &&
         (s.links.dataLinks & ~kDataAll) == 0 && s.links.decimation > 0 &&
         SpirometerPressure::validAddress(s.pressureAddress) && SpirometerPressure::validTransfer(s.pressureTransfer) &&
         s.links.logLevel <= LOG_LEVEL_NONE && validBleName(s.links.bleName);
}

SettingsRead readSettings(Settings &result) {
  Preferences prefs;
  if (!prefs.begin(kSettingsNamespace, true) || !prefs.isKey(kSettingsKey)) return SettingsRead::Missing;

  Settings stored = kDefaultSettings;
  const size_t length = prefs.getBytesLength(kSettingsKey);
  if ((length != kV1SettingsBytes && length != kV2SettingsBytes && length != sizeof(stored)) ||
      prefs.getBytes(kSettingsKey, &stored, length) != length) return SettingsRead::Invalid;

  // Older records leave the appended fields at defaults.
  const uint8_t expectedVersion = length == kV1SettingsBytes ? 1 : length == kV2SettingsBytes ? 2 : kDefaultSettings.version;
  if (stored.version != expectedVersion) return SettingsRead::Invalid;
  stored.version = kDefaultSettings.version;
  if (!validSettings(stored)) return SettingsRead::Invalid;

  result = stored;
  return SettingsRead::Loaded;
}

bool saveSettings(const Settings &s) {
  Preferences prefs;
  return prefs.begin(kSettingsNamespace, false) &&
         prefs.putBytes(kSettingsKey, &s, sizeof(s)) == sizeof(s);
}

bool clearSettings() {
  Preferences prefs;
  return prefs.begin(kSettingsNamespace, false) &&
         (!prefs.isKey(kSettingsKey) || prefs.remove(kSettingsKey));
}

constexpr char kFirmwareVersion[] = "v0.1.0";
constexpr char kHelpBorder[] = "===================================================================================";
constexpr char kHelpRows[][sizeof(kHelpBorder)] = {
    "| GENERAL COMMANDS                       | DATA AND START/STOP                    |",
    "|----------------------------------------|----------------------------------------|",
    "| ?: help screen                         | z: toggle data reporting on/off        |",
    "| s: show current settings               | zS / zs: USB reporting on / off        |",
    "| i: startup report and diagnostics      | zB / zb: BLE reporting on / off        |",
    "| x: reboot                              | zA / za: both links on / off           |",
    "| D12: tap for status or battery         | > / < / .: start, stop, toggle         |",
    "| D12: hold 2 s, release to sleep        | A: show acquisition status             |",
    "| D12: press to wake                     | A0 / A1: autostart off / on            |",
    "| B / B0 / B1: flow 5 V status/off/on    |                                        |",
    "|========================================|========================================|",
    "| PERSISTENCE                            | MEASUREMENT MODES                      |",
    "|----------------------------------------|----------------------------------------|",
    "| Ps: save NVS settings                  | m: show the active mode                |",
    "| Pl: load NVS settings                  | m1: pressure only                      |",
    "| Pd: show NVS settings                  | m2: flow only                          |",
    "| Pc: clear NVS settings                 | m3: flow and pressure (default)        |",
    "| Pr / Pr1: apply defaults               |                                        |",
    "|========================================|========================================|",
    "| ENGINEERING: ELVH PRESSURE SENSOR      | VOLUME MEASUREMENT SETTINGS            |",
    "|----------------------------------------|----------------------------------------|",
    "| Q: settings and live readings          | V: show capture status and result      |",
    "| Qa<address>: expected 7-bit address    | V1: arm a breath in m2 or m3           |",
    "|   Default: Qa0x28                      | V0: finish and hold the result         |",
    "| Qt<A-D>: select transfer function      | Vz: clear the capture and result       |",
    "|   Default: QtA                         | Vc<factor>: set correction (default 1) |",
    "|========================================|========================================|",
    "| ENGINEERING: LINKS AND LOG             | ENGINEERING: BLUETOOTH SERIAL          |",
    "|----------------------------------------|----------------------------------------|",
    "| La<n>: send every nth data row         | LB / Lb: start or stop BLE             |",
    "| Ls<baud>: host UART rate at boot       | Ln<name>: name for next BLE start      |",
    "| Li / LI: I2C 100 / 400 kHz             | Lm0 Fast, Lm1 LowPower                 |",
    "| l<0-5>: log level, debug to none       | Lm2 LongRange, Lm3 Balanced            |",
    "|                                        | Lt<dBm> / Lta: BLE power or auto       |",
    "|                                        | Lbs: BLE library statistics            |",
    "| Save settings with Ps to restore them at boot.                                  |",
    "===================================================================================",
};

// Include the title, its two borders, and CRLF on each line.
constexpr size_t kReplyBytes = (sizeof(kHelpRows) / sizeof(kHelpRows[0]) + 3) * (sizeof(kHelpBorder) + 1);
constexpr size_t kQueueBytes = 8192;
constexpr size_t kWriteBytesPerPass = 256;
static_assert(kReplyBytes < kQueueBytes / 2, "Leave room for telemetry alongside command replies.");

using OutputQueue = RingBuffer<char, kQueueBytes>;
OutputQueue usbOutput;
OutputQueue bleOutput;
BLESerial ble;
bool bleOn = false;
bool bleSubscribed = false;
bool dataReporting = false;
bool usbHeaderSent = false;
bool bleHeaderSent = false;
bool bleChangePending = false;
bool waitForBleReply = false;
uint32_t bleChangeAtMs = 0;
std::atomic<uint32_t> bleSessionChanges{0};
uint32_t handledBleSessionChanges = 0;
uint32_t bleRowsDropped = 0;
uint32_t bleStallRestarts = 0;
uint32_t usbRowsDropped = 0;

constexpr char kStatusHeader[] =
    "# time_ms,battery_valid,battery_v,battery_pct,battery_pct_per_hour,flow_valid,flow_time_us,flow_slm,"
    "pressure_valid,pressure_time_us,pressure_mbar,mode,volume_state,"
    "inhaled_std_l,exhaled_std_l,tidal_std_l,tidal_corrected_l,volume_factor\n";

bool usbDataEnabled() {
  return dataReporting && (settings.links.dataLinks & kDataUsb);
}

bool bleDataEnabled() {
  return dataReporting && (settings.links.dataLinks & kDataBle) && bleSubscribed && !bleChangePending;
}

size_t outputRoom(const OutputQueue &queue);
size_t outputRoom(const OutputQueue &queue) {
  return queue.capacity() - queue.available();
}

void serviceStatusLink(OutputQueue &queue, bool enabled, bool &headerSent, const char *row, size_t length,
                       uint32_t &dropped);
void serviceStatusLink(OutputQueue &queue, bool enabled, bool &headerSent, const char *row, size_t length,
                       uint32_t &dropped) {
  if (!enabled) {
    headerSent = false;
    return;
  }
  if (!headerSent && outputRoom(queue) >= kReplyBytes + sizeof(kStatusHeader) - 1) {
    queue.push(kStatusHeader, sizeof(kStatusHeader) - 1);
    headerSent = true;
  }
  if (length == 0) return;
  if (headerSent && outputRoom(queue) >= kReplyBytes + length) queue.push(row, length);
  else ++dropped;
}

void serviceStatusOutput() {
  const uint32_t now = millis();
  const uint32_t sampleTime = micros();
  const auto *flow = flowSensor.freshSample(sampleTime);
  const auto *pressure = pressureSensor.freshSample(sampleTime);
  const uint32_t interval = (flow || pressure) ? kSensorOutputIntervalMs : kStatusIntervalMs;
  char row[256]{};
  size_t length = 0;
  if (measurementRequested && dataReporting && now - lastStatusMs >= interval) {
    lastStatusMs = now;
    if (++statusTicks >= settings.links.decimation) {
      statusTicks = 0;
      const auto &battery = panel.battery();
      char batteryFields[48] = "0,,,";
      if (battery.valid) {
        snprintf(batteryFields, sizeof(batteryFields), "1,%.3f,%.2f,%.2f",
                 battery.voltage, battery.percent, battery.changePerHour);
      }
      char flowFields[40] = "0,,";
      if (flow) {
        snprintf(flowFields, sizeof(flowFields), "1,%lu,%.3f",
                 static_cast<unsigned long>(flow->timeUs), flow->slm);
      }
      char pressureFields[40] = "0,,";
      if (pressure) {
        snprintf(pressureFields, sizeof(pressureFields), "1,%lu,%.3f",
                 static_cast<unsigned long>(pressure->timeUs), pressure->reading.pressure);
      }
      char volumeFields[96] = ",,,";
      if (volumeCapture.hasVolume()) {
        const double tidal = volumeCapture.tidalStandardLiters();
        snprintf(volumeFields, sizeof(volumeFields), "%.6g,%.6g,%.6g,%.6g",
                 volumeCapture.inhaledStandardLiters(), volumeCapture.exhaledStandardLiters(),
                 tidal, tidal * settings.volumeFactor);
      }
      const int formatted = snprintf(row, sizeof(row), "%lu,%s,%s,%s,%u,%s,%s,%.6g\n",
                                     static_cast<unsigned long>(now), batteryFields, flowFields, pressureFields,
                                     static_cast<unsigned>(settings.mode), volumeStateName(),
                                     volumeFields, settings.volumeFactor);
      if (formatted > 0 && static_cast<size_t>(formatted) < sizeof(row)) length = formatted;
    }
  }
  serviceStatusLink(usbOutput, measurementRequested && usbDataEnabled() && Serial,
                    usbHeaderSent, row, length, usbRowsDropped);
  serviceStatusLink(bleOutput, measurementRequested && bleDataEnabled(),
                    bleHeaderSent, row, length, bleRowsDropped);
}

// Each transport keeps its own partial command and a bounded read budget.
constexpr size_t kCommandBufferSize = 128;
constexpr size_t kCommandBytesPerPass = 64;

using CommandReader = LineReader<kCommandBufferSize>;
CommandReader usbReader;
CommandReader bleReader;
bool rebootPending = false;
uint32_t rebootRequestedMs = 0;
bool sleepPending = false;
uint32_t sleepRequestedMs = 0;
bool reportingBeforeSleep = false;

// Build each reply before appending it. Stream also lets BLESerial format its
// library statistics into the same queue as ordinary command responses.
class CommandReply : public Stream
{
public:
    int available() override { return 0; }
    int read() override { return -1; }
    int peek() override { return -1; }
    void flush() override {}

    void clear() {
      used = 0;
      overflow = false;
    }

    size_t write(uint8_t byte) override { return write(&byte, 1); }

    size_t write(const uint8_t *data, size_t length) override {
      if (overflow || length > sizeof(buffer) - used) {
        overflow = true;
        return 0;
      }
      memcpy(buffer + used, data, length);
      used += length;
      return length;
    }

    void enqueue(OutputQueue &queue) const {
      constexpr char error[] = "# Command reply too long.\n";
      if (overflow) {
        queue.push(error, sizeof(error) - 1);
      } else {
        queue.push(buffer, used);
      }
    }

private:
    char buffer[kReplyBytes];
    size_t used = 0;
    bool overflow = false;
};

// The foreground loop serializes replies, so this buffer can be reused off-stack.
CommandReply commandReply;

// Each sink buffers complete USB comment records. Keep the BLE library
// callbacks separate from foreground firmware logs and command replies.
class DiagnosticQueue : public Print
{
public:
    size_t write(uint8_t byte) override { return write(&byte, 1); }

    size_t write(const uint8_t *data, size_t length) override {
      portENTER_CRITICAL(&lock);
      for (size_t i = 0; i < length; ++i) {
        if (data[i] == '\n') {
          if (!discard && used > 2) {
            line.text[used++] = '\n';
            line.length = used;
            if (!lines.push(line)) ++dropped;
          } else if (discard) {
            ++dropped;
          }
          used = 2;
          discard = false;
        } else if (data[i] != '\r') {
          if (used < sizeof(line.text) - 1) line.text[used++] = static_cast<char>(data[i]);
          else discard = true;
        }
      }
      portEXIT_CRITICAL(&lock);
      return length;
    }

    uint32_t droppedLines() {
      portENTER_CRITICAL(&lock);
      const uint32_t count = dropped;
      portEXIT_CRITICAL(&lock);
      return count;
    }

    void drain() {
      Line next;
      if (lines.peek(next) && outputRoom(usbOutput) >= kReplyBytes + next.length) {
        usbOutput.push(next.text, next.length);
        lines.consume();
      }
    }

private:
    struct Line {
      char text[300] = {'#', ' '};
      size_t length = 0;
    };
    Line line;
    size_t used = 2;
    bool discard = false;
    uint32_t dropped = 0;
    portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
    RingBuffer<Line, 8> lines;
};

DiagnosticQueue firmwareDiagnostics;
DiagnosticQueue bleDiagnostics;

const char *bleModeName(uint8_t mode) {
  static constexpr const char *names[] = {"Fast", "LowPower", "LongRange", "Balanced"};
  return names[mode];
}

void startBle() {
  if (bleOn) return;
  static constexpr BLESerial::Mode modes[] = {BLESerial::Mode::Fast, BLESerial::Mode::LowPower,
                                             BLESerial::Mode::LongRange, BLESerial::Mode::Balanced};
  ble.setPumpMode(BLESerial::PumpMode::Task);
  ble.setDiagnosticOutput(bleDiagnostics);
  ble.setOnClientDisconnect([](const std::string &, uint16_t) { ++bleSessionChanges; });
  ble.setOnSubscribeChanged([](bool subscribed) { if (!subscribed) ++bleSessionChanges; });
  bleOn = ble.begin(modes[settings.links.bleMode], settings.links.bleName, BLESerial::Security::None);
  if (bleOn) {
    if (settings.links.blePower != kBlePowerAuto) ble.setPower(settings.links.blePower, PWR_ALL);
    LOGI("BLE advertising as %s.", settings.links.bleName);
  } else {
    ble.end();
    LOGE("BLESerial start failed. USB is available.");
  }
}

void clearBleSession() {
  bleOutput.clear();
  bleReader.reset();
  bleHeaderSent = false;
}

void stopBle() {
  if (bleOn) ble.end();
  handledBleSessionChanges = bleSessionChanges.load();
  bleOn = false;
  bleSubscribed = false;
  clearBleSession();
}

void scheduleBleChange(CommandSource source) {
  bleChangePending = true;
  waitForBleReply = source == CommandSource::Ble;
  bleChangeAtMs = millis();
}

void serviceBleChange() {
  if (!bleChangePending) return;
  // Give the current BLE client's reply time to reach it before closing the
  // connection. A stalled client cannot postpone the change indefinitely.
  if (waitForBleReply && bleSubscribed && (bleOutput.available() || ble.getTxUsed()) &&
      millis() - bleChangeAtMs < 1000) return;
  bleChangePending = false;
  stopBle();
  if (settings.links.bleEnabled && !rebootPending && !sleepPending) startBle();
}

void refreshBleSession() {
  const uint32_t changes = bleSessionChanges.load();
  const bool subscribed = bleOn && ble.isSubscribed();
  if (changes != handledBleSessionChanges || (bleSubscribed && !subscribed)) {
    handledBleSessionChanges = changes;
    clearBleSession();
    if (bleOn) {
      for (size_t remaining = ble.getRxUsed(); remaining > 0 && ble.read() >= 0; --remaining) {}
      // BLESerial retains its TX ring across peer changes. Clear it through
      // a radio restart if the old peer left bytes that could reach the next.
      if (ble.getTxUsed() && !bleChangePending) scheduleBleChange(CommandSource::Usb);
    }
  }
  bleSubscribed = subscribed;
}

void checkBleProgress() {
  static uint32_t previousBytes = 0;
  static uint32_t progressAtMs = 0;
  if (!bleOn) return;
  const uint32_t now = millis();
  const uint32_t sent = ble.getBytesTx();
  // Measure backlog against the space actually available for telemetry.
  const size_t backlogThreshold = (bleOutput.capacity() - kReplyBytes) / 2;
  if (!bleDataEnabled() || sent != previousBytes || bleOutput.available() < backlogThreshold) {
    progressAtMs = now;
  } else if (now - progressAtMs >= kBleStallMs) {
    ++bleStallRestarts;
    progressAtMs = now;
    LOGW("BLE transmit stalled. Restarting advertising.");
    scheduleBleChange(CommandSource::Usb);
  }
  previousBytes = sent;
}

// Apply radio and logging changes independently of bus settings.
void applyLinkSettings(const LinkSettings &previous, CommandSource source) {
  const auto &next = settings.links;
  logSetLevel(next.logLevel);
  if (next.dataLinks == 0) dataReporting = false;
  const bool restart = bleOn && (next.bleMode != previous.bleMode ||
                                strcmp(next.bleName, previous.bleName) != 0 ||
                                (next.blePower == kBlePowerAuto && next.blePower != previous.blePower));
  if (restart || bleOn != static_cast<bool>(next.bleEnabled)) {
    scheduleBleChange(source);
  } else if (bleOn && next.blePower != previous.blePower) {
    ble.setPower(next.blePower, PWR_ALL);
  }
}

void printHelp() {
  LOGln("%s", kHelpBorder);
  LOGln("| %-56s %22s |", "MediBrick Spirometer Firmware", kFirmwareVersion);
  LOGln("%s", kHelpBorder);
  for (const auto &line : kHelpRows) LOGln("%s", line);
}

const char *bleState() {
  if (!bleOn) return "OFF";
  if (bleSubscribed) return "LINK";
  return ble.isConnected() ? "CONNECTED" : "READY";
}

const char *flowState() {
  if (!hasFlow(settings.mode)) return "off";
  if (!flowPowerEnabled) return "power off";
  if (!measurementRequested) return "paused";
  if (!busReady) return "I2C unavailable";
  if (!flowSensor.running()) return "start failed";
  return flowSensor.freshSample(micros()) ? "running" : "waiting for valid flow";
}

const char *pressureState() {
  if (!hasPressure(settings.mode)) return "off";
  if (!measurementRequested) return "paused";
  if (!busReady) return "I2C unavailable";
  if (!pressureSensor.running()) return "start failed";
  return pressureSensor.freshSample(micros()) ? "running" : "waiting for valid pressure";
}

void printPressureSettings(const Settings &s, Print &output) {
  output.printf("# ELVH range %.0f to %.0f mbar. Address Qa0x%02X. Transfer Qt%c.\n",
                SpirometerPressure::kPressureMinMbar, SpirometerPressure::kPressureMaxMbar,
                static_cast<unsigned>(s.pressureAddress), s.pressureTransfer);
}

void printPressureStatus(Print &output) {
  printPressureSettings(settings, output);
  const auto &stats = pressureSensor.stats();
  output.printf("# Pressure %s. Reads %lu, stale %lu, errors %lu, last error %d.\n",
                pressureState(), static_cast<unsigned long>(stats.samples), static_cast<unsigned long>(stats.stale),
                static_cast<unsigned long>(stats.errors), stats.lastError);
  if (pressureStartError != UUtzinger_ELVH::kOk) output.printf("# Pressure start error %d.\n", pressureStartError);
  const auto *sample = pressureSensor.freshSample(micros());
  if (sample) {
    output.printf("# Pressure %+.3f mbar, sensor temperature %.2f C, raw %u.\n",
                  sample->reading.pressure, sample->reading.temperature_C,
                  static_cast<unsigned>(sample->reading.pressureCounts));
  }
}

void printFlowIdentity(Print &output) {
  const auto &identity = flowSensor.identity();
  output.printf("# Flow sensor configured as SFM3300-D at 0x%02X.\n",
                static_cast<unsigned>(SpirometerFlow::kAddress));
  if (!identity.attempted) {
    output.println("# Flow sensor identity unavailable. I2C probe not run.");
    return;
  }
  if (identity.serialError) {
    output.printf("# Flow serial number unavailable (0x%04X).\n", static_cast<unsigned>(identity.serialError));
  } else {
    output.printf("# Flow serial number %lu.\n", static_cast<unsigned long>(identity.serial));
  }
  if (identity.articleError) {
    output.printf("# Flow article number unavailable (0x%04X).\n", static_cast<unsigned>(identity.articleError));
  } else {
    output.printf("# Flow article number %lu (0x%08lX).\n", static_cast<unsigned long>(identity.article),
                  static_cast<unsigned long>(identity.article));
  }
  if (identity.calibrationError) {
    output.printf("# Flow factory calibration unavailable (0x%04X).\n",
                  static_cast<unsigned>(identity.calibrationError));
  } else {
    output.printf("# Flow factory scale %u, offset %u.\n",
                  static_cast<unsigned>(identity.scale), static_cast<unsigned>(identity.offset));
  }
  output.println("# Active flow air scale 120 counts/slm, offset 32768 counts.");
}

void printVolumeStatus(Print &output) {
  output.printf("# Volume %s. Calibration Vc%.6g.\n", volumeStateName(), settings.volumeFactor);
  if (!volumeCapture.hasVolume()) return;
  const double tidal = volumeCapture.tidalStandardLiters();
  output.printf("# Inhaled %.6g std L, exhaled %.6g std L, tidal %.6g std L, corrected tidal %.6g L.\n",
                volumeCapture.inhaledStandardLiters(), volumeCapture.exhaledStandardLiters(),
                tidal, tidal * settings.volumeFactor);
}

void printSettings(const Settings &s, Print &output) {
  output.printf("# Mode m%u %s. Volume calibration Vc%.6g.\n",
                static_cast<unsigned>(s.mode), measurementModeName(s.mode), s.volumeFactor);
  output.printf("# Acquisition autostart A%u. UART Ls%lu. I2C %lu kHz (%s).\n",
                static_cast<unsigned>(s.autostart), static_cast<unsigned long>(s.hostSerialBaud),
                static_cast<unsigned long>(i2cClockHz(s) / 1000), s.fastI2c ? "LI" : "Li");
  output.printf("# Selected links USB %s, BLE %s. La%u, nominal %.3f sensor rows/s per link.\n",
                s.links.dataLinks & kDataUsb ? "on" : "off", s.links.dataLinks & kDataBle ? "on" : "off",
                static_cast<unsigned>(s.links.decimation), 1000.0 / kSensorOutputIntervalMs / s.links.decimation);
  printPressureSettings(s, output);
  output.printf("# BLE at boot %s, name %s, mode %s. Log level %u.\n",
                s.links.bleEnabled ? "on" : "off", s.links.bleName, bleModeName(s.links.bleMode),
                static_cast<unsigned>(s.links.logLevel));
  if (s.links.blePower == kBlePowerAuto) output.println("# BLE transmit power Lta (mode default).");
  else output.printf("# BLE transmit power Lt%d dBm.\n", s.links.blePower);
}

void printBootReport(Print &output) {
  const char *profile = bootReport.settingsSource == SettingsRead::Loaded ? "saved settings" :
                        bootReport.settingsSource == SettingsRead::Invalid ? "defaults (invalid saved settings)" :
                        "defaults";
  output.printf("# Spirometer %s startup from %s using %s.\n", kFirmwareVersion,
                bootReport.wokeFromButton ? "D12 wake" : "reset", profile);
  if (bootReport.clockHz) {
    output.printf("# I2C %lu kHz. OLED %s. MAX17048 %s.\n",
                  static_cast<unsigned long>(bootReport.clockHz / 1000),
                  bootReport.displayReady ? "ready" : "unavailable",
                  bootReport.gaugeReady ? "ready" : "unavailable");
  } else {
    output.println("# I2C setup failed at boot.");
  }
  output.printf("# Startup mode m%u %s. BLE %s. Flow %s. Pressure %s.\n",
                static_cast<unsigned>(bootReport.mode), measurementModeName(bootReport.mode),
                bootReport.bleReady ? "ready" : bootReport.bleRequested ? "failed" : "off",
                !hasFlow(bootReport.mode) ? "off" : bootReport.flowStarted ? "started" :
                    bootReport.measurementRequested ? "unavailable" : "paused",
                !hasPressure(bootReport.mode) ? "off" : bootReport.pressureStarted ? "started" :
                    bootReport.measurementRequested ? "unavailable" : "paused");
}

void printSystemInfo(Print &output) {
  printBootReport(output);
  printFlowIdentity(output);
  output.printf("# D6 flow supply %s.\n", flowPowerEnabled ? "on" : "off");
  output.printf("# Uptime %lu ms. USB %s. BLE %s. I2C %lu kHz.\n",
                static_cast<unsigned long>(millis()), Serial ? "ready" : "closed", bleState(),
                static_cast<unsigned long>(busReady ? Wire.getClock() / 1000 : 0));
  output.printf("# Flow %s. Reporting %s. USB drops %lu, BLE drops %lu, BLE stall restarts %lu.\n",
                flowState(), dataReporting ? "on" : "off",
                static_cast<unsigned long>(usbRowsDropped), static_cast<unsigned long>(bleRowsDropped),
                static_cast<unsigned long>(bleStallRestarts));
  const auto &flowStats = flowSensor.stats();
  output.printf("# Flow reads %lu, errors %lu, max poll gap %lu us, last read error 0x%04X.\n",
                static_cast<unsigned long>(flowStats.samples), static_cast<unsigned long>(flowStats.errors),
                static_cast<unsigned long>(flowStats.maxPollGapUs), static_cast<unsigned>(flowStats.lastReadError));
  if (flowStartError) output.printf("# Flow start error 0x%04X.\n", static_cast<unsigned>(flowStartError));
  printPressureStatus(output);
  printVolumeStatus(output);
  const auto &battery = panel.battery();
  if (battery.valid) {
    output.printf("# Battery %.2f V, %.1f%%, %+.2f%%/h.\n",
                  battery.voltage, battery.percent, battery.changePerHour);
  } else {
    output.printf("# Battery %s.\n", panel.hasGauge() ? "reading unavailable" : "gauge unavailable");
  }
  output.printf("# Panel errors battery %lu, OLED %lu, max I2C service %lu us.\n",
                static_cast<unsigned long>(panel.batteryErrors()),
                static_cast<unsigned long>(panel.displayErrors()),
                static_cast<unsigned long>(panel.maxServiceUs()));
  output.printf("# Dropped log lines firmware %lu, BLE %lu.\n",
                static_cast<unsigned long>(firmwareDiagnostics.droppedLines()),
                static_cast<unsigned long>(bleDiagnostics.droppedLines()));
}

bool configureBus(uint32_t clockHz) {
  if (busReady) return Wire.setClock(clockHz);
  busReady = Wire.begin(SDA, SCL, clockHz);
  if (busReady) {
    Wire.setTimeOut(kI2cTimeoutMs);
    panel.begin(clockHz);
  }
  return busReady;
}

void startFlowAcquisition() {
  if (!flowPowerEnabled) return;
  if (!busReady && !configureBus(i2cClockHz(settings))) return;
  flowStartError = flowSensor.start(Wire);
  if (flowStartError) {
    LOGW("SFM3300-D start failed (0x%04X). Send > to retry.", static_cast<unsigned>(flowStartError));
  }
}

void startPressureAcquisition() {
  if (!busReady && !configureBus(i2cClockHz(settings))) return;
  pressureSensor.stop();
  pressureStartError = pressureSensor.start(Wire, settings.pressureAddress, settings.pressureTransfer);
  if (pressureStartError != UUtzinger_ELVH::kOk) {
    LOGW("ELVH start failed (%d) at 0x%02X. Send > to retry.",
         pressureStartError, static_cast<unsigned>(settings.pressureAddress));
  }
}

void applyAcquisition(bool retryStale) {
  if (!measurementRequested || !hasFlow(settings.mode) || !flowPowerEnabled) {
    volumeCapture.interrupt();
    flowSensor.stop();
  } else if (!flowSensor.running() || (retryStale && !flowSensor.freshSample(micros()))) {
    volumeCapture.interrupt();
    if (flowSensor.running()) flowSensor.readIdentity(Wire);
    startFlowAcquisition();
  }

  if (!measurementRequested || !hasPressure(settings.mode)) {
    pressureSensor.stop();
  } else if (!pressureSensor.running() || (retryStale && !pressureSensor.freshSample(micros()))) {
    startPressureAcquisition();
  }
}

bool applyProfile(const Settings &next, Print &output, CommandSource source) {
  if ((!busReady || settings.fastI2c != next.fastI2c) && !configureBus(i2cClockHz(next))) {
    output.println("# I2C clock change failed. Settings were not changed.");
    return false;
  }
  const LinkSettings previous = settings.links;
  const bool pressureChanged = next.pressureAddress != settings.pressureAddress ||
                               next.pressureTransfer != settings.pressureTransfer;
  const bool modeChanged = next.mode != settings.mode;
  settings = next;
  if (pressureChanged) {
    pressureStartError = UUtzinger_ELVH::kOk;
    pressureSensor.stop();
  }
  if (modeChanged || pressureChanged) applyAcquisition(false);
  statusTicks = 0;
  applyLinkSettings(previous, source);
  return true;
}

bool parseInteger(const char *text, long minValue, long maxValue, long &value) {
  char *end = nullptr;
  errno = 0;
  const long parsed = strtol(text, &end, 10);
  if (end == text || *end != '\0' || errno == ERANGE || parsed < minValue || parsed > maxValue) return false;
  value = parsed;
  return true;
}

void handlePersistenceCommand(const char *command, Print &output, CommandSource source) {
  if (strcmp(command, "Ps") == 0) {
    output.println(saveSettings(settings) ? "# Settings saved." : "# Saving settings failed.");
  } else if (strcmp(command, "Pc") == 0) {
    output.println(clearSettings() ? "# Saved settings cleared." : "# Clearing saved settings failed.");
  } else if (strcmp(command, "Pr") == 0 || strcmp(command, "Pr1") == 0) {
    if (applyProfile(kDefaultSettings, output, source)) {
      output.println("# Default settings applied.");
      printSettings(settings, output);
    }
  } else if (strcmp(command, "Pd") == 0 || strcmp(command, "Pl") == 0) {
    Settings saved;
    const SettingsRead status = readSettings(saved);
    if (status == SettingsRead::Missing) {
      output.println("# No saved settings.");
    } else if (status == SettingsRead::Invalid) {
      output.println("# Saved settings are invalid or from an unsupported version.");
    } else if (command[1] == 'd') {
      output.println("# Saved settings.");
      printSettings(saved, output);
    } else if (applyProfile(saved, output, source)) {
      output.println("# Saved settings loaded.");
      printSettings(settings, output);
    }
  } else {
    output.println("# Use Ps, Pl, Pd, Pc, Pr or Pr1.");
  }
}
// Stethoscope link commands. A new device name is staged until the next
// radio start. Mode changes and automatic transmit power restart an active link.
void handleLinkCommand(const char *command, CommandReply &output, CommandSource source);
void handleLinkCommand(const char *command, CommandReply &output, CommandSource source) {
  auto &link = settings.links;
  long value;
  if (strcmp(command, "Lbs") == 0) {
    if (bleOn) ble.printStats(output);
    else output.println("# BLE is stopped.");
  } else if (strcmp(command, "LB") == 0 || strcmp(command, "Lb") == 0) {
    link.bleEnabled = command[1] == 'B';
    if (bleChangePending || bleOn != static_cast<bool>(link.bleEnabled)) scheduleBleChange(source);
    output.println(link.bleEnabled ? "# BLE start selected. Save with Ps for boot."
                                  : "# BLE stop selected. Save with Ps for boot.");
  } else if (strncmp(command, "Ln", 2) == 0) {
    const char *name = command + 2;
    while (*name == ' ' || *name == '\t') ++name;
    if (!validBleName(name)) {
      output.println("# Use Ln<name> with 1 to 24 printable ASCII characters.");
      return;
    }
    memcpy(link.bleName, name, strlen(name) + 1);
    output.printf("# BLE name %s. Lb then LB applies it. Ps saves it.\n", name);
  } else if (strncmp(command, "Lm", 2) == 0) {
    if (!parseInteger(command + 2, 0, 3, value)) {
      output.println("# Use Lm0 Fast, Lm1 LowPower, Lm2 LongRange, or Lm3 Balanced.");
      return;
    }
    link.bleMode = static_cast<uint8_t>(value);
    if (bleOn) scheduleBleChange(source);
    output.printf("# BLE mode %s. %s\n", bleModeName(link.bleMode), bleOn ? "BLE will restart." : "Save with Ps.");
  } else if (strncmp(command, "Lt", 2) == 0) {
    if (strcmp(command, "Lta") == 0) {
      link.blePower = kBlePowerAuto;
      if (bleOn) scheduleBleChange(source);
      output.println(bleOn ? "# BLE power set to mode default. BLE will restart."
                          : "# BLE power set to mode default. Save with Ps.");
    } else {
      if (!parseInteger(command + 2, kBlePowerMin, kBlePowerMax, value)) {
        output.println("# Use Lt<-24..9> in dBm or Lta for the mode default.");
        return;
      }
      link.blePower = static_cast<int8_t>(value);
      if (bleOn) ble.setPower(link.blePower, PWR_ALL);
      output.printf("# BLE power requested %d dBm. Save with Ps.\n", link.blePower);
    }
  } else if (strncmp(command, "La", 2) == 0) {
    if (!parseInteger(command + 2, 1, UINT8_MAX, value)) {
      output.println("# Use La<1..255> to set output decimation.");
      return;
    }
    link.decimation = static_cast<uint8_t>(value);
    statusTicks = 0;
    output.printf("# Output decimation %u, nominal %.3f sensor rows/s per link. Save with Ps.\n",
                  static_cast<unsigned>(link.decimation), 1000.0 / kSensorOutputIntervalMs / link.decimation);
  } else if (strncmp(command, "Ls", 2) == 0) {
    if (!parseInteger(command + 2, kMinSerialBaud, kMaxSerialBaud, value)) {
      output.println("# Use Ls<baud>, 9600 to 2000000.");
      return;
    }
    settings.hostSerialBaud = static_cast<uint32_t>(value);
    output.printf("# Host serial set to %lu baud for boot. Save with Ps.\n",
                  static_cast<unsigned long>(settings.hostSerialBaud));
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
    output.println("# Native USB CDC ignores the baud setting.");
#else
    output.println("# Reboot with x after saving, then reconnect at the new baud rate.");
#endif
  } else if (strcmp(command, "Li") == 0 || strcmp(command, "LI") == 0) {
    const bool fast = command[1] == 'I';
    const uint32_t clockHz = fast ? kFastI2cHz : kStandardI2cHz;
    if (!configureBus(clockHz)) {
      output.println("# I2C clock change failed. Send i for status.");
      return;
    }
    settings.fastI2c = fast;
    output.printf("# I2C clock set to %lu kHz. Save with Ps.\n", static_cast<unsigned long>(clockHz / 1000));
  } else {
    output.println("# Use LB, Lb, Lbs, Ln<name>, Lm<0..3>, Lt<dBm>, Lta, La<n>, Ls<baud>, Li or LI.");
  }
}

void handleDataCommand(const char *command, Print &output) {
  auto &mask = settings.links.dataLinks;
  if (command[1] != '\0' && command[2] != '\0') {
    output.println("# Use z, zs/zS for USB, zb/zB for BLE or za/zA for both.");
    return;
  }
  switch (command[1]) {
    case '\0':
      dataReporting = !dataReporting;
      if (dataReporting && mask == 0) mask = kDataAll;
      break;
    case 's': mask &= ~kDataUsb; break;
    case 'b': mask &= ~kDataBle; break;
    case 'a': mask = 0; break;
    case 'S': mask |= kDataUsb; dataReporting = true; break;
    case 'B': mask |= kDataBle; dataReporting = true; break;
    case 'A': mask = kDataAll; dataReporting = true; break;
    default:
      output.println("# Use z, zs/zS for USB, zb/zB for BLE or za/zA for both.");
      return;
  }
  if (mask == 0) dataReporting = false;
  output.printf("# Data reporting %s. USB %s, BLE %s.\n", dataReporting ? "on" : "off",
                usbDataEnabled() ? "on" : "off",
                dataReporting && (mask & kDataBle) ? "on" : "off");
}


void handlePressureCommand(const char *command, Print &output) {
  if (command[1] == '\0') {
    printPressureStatus(output);
    return;
  }

  uint8_t address = settings.pressureAddress;
  char transfer = settings.pressureTransfer;
  const char *value = command + 2;
  while (*value == ' ' || *value == '\t') ++value;
  if (command[1] == 'a') {
    const bool hex = value[0] == '0' && (value[1] == 'x' || value[1] == 'X');
    char *end = nullptr;
    errno = 0;
    const long parsed = strtol(value, &end, hex ? 16 : 10);
    if (end == value || *end != '\0' || errno == ERANGE || parsed < 0 || parsed > UINT8_MAX ||
        !SpirometerPressure::validAddress(static_cast<uint8_t>(parsed))) {
      output.println("# Use Qa<address> with 0x28, 0x38, 0x48, 0x58, 0x68, or 0x78 (7-bit).");
      return;
    }
    address = static_cast<uint8_t>(parsed);
  } else if (command[1] == 't') {
    if (!SpirometerPressure::validTransfer(*value) || value[1] != '\0') {
      output.println("# Use QtA, QtB, QtC, or QtD. Match the sensor's ordering code.");
      return;
    }
    transfer = *value;
  } else {
    output.println("# Use Q, Qa<address>, or Qt<A-D>.");
    return;
  }

  const bool applyLive = measurementRequested && hasPressure(settings.mode);
  if (applyLive) {
    if (!busReady && !configureBus(i2cClockHz(settings))) {
      output.println("# Pressure settings unchanged. I2C setup failed.");
      return;
    }
    const int8_t status = pressureSensor.start(Wire, address, transfer);
    if (status != UUtzinger_ELVH::kOk) {
      output.printf("# ELVH probe at 0x%02X failed (%d). Previous pressure settings kept.\n",
                    static_cast<unsigned>(address), status);
      return;
    }
  }

  settings.pressureAddress = address;
  settings.pressureTransfer = transfer;
  pressureStartError = UUtzinger_ELVH::kOk;
  printPressureSettings(settings, output);
  output.println(applyLive ? "# Pressure settings applied. Save with Ps."
                           : "# Pressure settings ready for next start. Save with Ps.");
}

void printAcquisitionStatus(Print &output) {
  output.printf("# Mode m%u %s. Flow %s. Pressure %s. Autostart A%u. Use z to control reporting.\n",
                static_cast<unsigned>(settings.mode), measurementModeName(settings.mode),
                flowState(), pressureState(), static_cast<unsigned>(settings.autostart));
}

void handleAcquisitionCommand(const char *command, Print &output) {
  if (strcmp(command, "A0") == 0 || strcmp(command, "A1") == 0) {
    settings.autostart = command[1] == '1';
    output.printf("# Autostart A%u. Save with Ps for next boot.\n", static_cast<unsigned>(settings.autostart));
    return;
  }
  if (strcmp(command, ">") == 0) measurementRequested = true;
  else if (strcmp(command, "<") == 0) measurementRequested = false;
  else if (strcmp(command, ".") == 0) measurementRequested = !measurementRequested;
  else if (strcmp(command, "A") != 0) {
    output.println("# Use A, A0, A1, >, < or .");
    return;
  }
  if (*command != 'A') {
    statusTicks = 0;
    applyAcquisition(true);
  }
  printAcquisitionStatus(output);
}

void handleModeCommand(const char *command, Print &output) {
  if (command[1] != '\0') {
    if (command[1] < '1' || command[1] > '3' || command[2] != '\0') {
      output.println("# Use m1 for pressure, m2 for flow, or m3 for both.");
      return;
    }
    settings.mode = static_cast<MeasurementMode>(command[1] - '0');
    measurementRequested = true;
    statusTicks = 0;
    applyAcquisition(false);
  }
  printAcquisitionStatus(output);
}

void handleVolumeCommand(const char *command, Print &output) {
  if (strcmp(command, "V1") == 0) {
    if (!hasFlow(settings.mode)) {
      output.println("# Volume needs flow. Select m2 or m3 first.");
      return;
    }
    if (!flowPowerEnabled) {
      output.println("# Volume needs flow power. Send B1 first.");
      return;
    }
    measurementRequested = true;
    applyAcquisition(true);
    if (!flowSensor.running()) {
      output.println("# Volume not armed. Flow sensor unavailable. Send i for status.");
      return;
    }
    volumeCapture.arm();
  } else if (strcmp(command, "V0") == 0) {
    volumeCapture.checkGap(micros());
    volumeCapture.finish();
  } else if (strcmp(command, "Vz") == 0) {
    volumeCapture.cancel();
  } else if (strncmp(command, "Vc", 2) == 0) {
    const char *value = command + 2;
    char *end = nullptr;
    errno = 0;
    const float factor = strtof(value, &end);
    if (end == value || *end != '\0' || errno == ERANGE || !std::isfinite(factor) || factor <= 0) {
      output.println("# Use Vc<positive calibration factor>, for example Vc1.02.");
      return;
    }
    settings.volumeFactor = factor;
    output.println("# Volume calibration set. Save with Ps.");
  } else if (strcmp(command, "V") != 0) {
    output.println("# Use V, V1 to arm, V0 to finish, Vz to clear, or Vc<factor> to calibrate.");
    return;
  }
  printVolumeStatus(output);
}

void handleFlowPowerCommand(const char *command, Print &output) {
  if (strcmp(command, "B0") == 0 && flowPowerEnabled) {
    volumeCapture.interrupt();
    flowSensor.powerLost();
    flowStartError = NoError;
    flowPowerEnabled = false;
    digitalWrite(kBoostEnable, LOW);
  } else if (strcmp(command, "B1") == 0 && !flowPowerEnabled) {
    digitalWrite(kBoostEnable, HIGH);
    flowPowerEnabled = true;
    if (measurementRequested && hasFlow(settings.mode)) startFlowAcquisition();
  } else if (strcmp(command, "B") != 0 && strcmp(command, "B0") != 0 && strcmp(command, "B1") != 0) {
    output.println("# Use B for flow power status, B0 for off, or B1 for on.");
    return;
  }
  output.printf("# D6 flow supply %s. Flow %s.\n", flowPowerEnabled ? "on" : "off", flowState());
}

void processCommand(const char *input, CommandReply &output, CommandSource source);
void processCommand(const char *input, CommandReply &output, CommandSource source) {
  while (*input == ' ' || *input == '\t') ++input;
  if (*input == '\0') return;

  if (input[1] == '\0') {
    switch (*input) {
      case '?': printHelp(); return;
      case 'i': printSystemInfo(output); return;
      case 's': printSettings(settings, output); return;
      case '>':
      case '<':
      case '.': handleAcquisitionCommand(input, output); return;
      case 'x':
        volumeCapture.interrupt();
        dataReporting = false;
        rebootPending = true;
        rebootRequestedMs = millis();
        if (bleOn || bleChangePending) scheduleBleChange(source);
        output.println("# Rebooting.");
        return;
    }
  }
  switch (*input) {
    case 'A': handleAcquisitionCommand(input, output); return;
    case 'B': handleFlowPowerCommand(input, output); return;
    case 'm': handleModeCommand(input, output); return;
    case 'V': handleVolumeCommand(input, output); return;
    case 'Q': handlePressureCommand(input, output); return;
    case 'z': handleDataCommand(input, output); return;
    case 'L': handleLinkCommand(input, output, source); return;
    case 'P': handlePersistenceCommand(input, output, source); return;
    case 'l': {
      long level;
      if (parseInteger(input + 1, 0, LOG_LEVEL_NONE, level)) {
        settings.links.logLevel = static_cast<uint8_t>(level);
        logSetLevel(settings.links.logLevel);
        output.printf("# Log level %u. Save with Ps.\n", static_cast<unsigned>(settings.links.logLevel));
      } else {
        output.println("# Use l<0..5> for debug through none.");
      }
      return;
    }
    default: output.println("# Unknown command. Send ? for help.");
  }
}

// A separate reader retains partial lines on each link. Reserve room for
// the whole reply before reading commands from that link.
void serviceCommands(Stream &stream, CommandReader &reader, OutputQueue &queue, CommandSource source);
void serviceCommands(Stream &stream, CommandReader &reader, OutputQueue &queue, CommandSource source) {
  if (outputRoom(queue) < kReplyBytes) return;
  char line[kCommandBufferSize];
  const auto result = reader.pollResult(stream, line, sizeof(line), kCommandBytesPerPass);
  if (result == CommandReader::Result::Pending) return;
  // A BLE peer can change while the reader is consuming its RX ring.
  if (source == CommandSource::Ble && bleSessionChanges.load() != handledBleSessionChanges) return;

  commandReply.clear();
  if (result == CommandReader::Result::Rejected) {
    commandReply.println("# Invalid or oversized command. Send ? for help.");
  } else {
    size_t length = strlen(line);
    while (length > 0 && (line[length - 1] == ' ' || line[length - 1] == '\t')) {
      --length;
    }
    if (length == 0) return;
    line[length] = '\0';
    Print &previous = logGetOutput();
    logSetOutput(commandReply);
    processCommand(line, commandReply, source);
    logSetOutput(previous);
  }
  commandReply.enqueue(queue);
}

// Hand off only the bytes USB has room for. A short write leaves the suffix queued.
void drainUsbOutput() {
  if (usbOutput.available() == 0 || !Serial) return;
  const int room = Serial.availableForWrite();
  if (room <= 0) return;
  char chunk[kWriteBytesPerPass];
  const size_t limit = min(static_cast<size_t>(room), sizeof(chunk));
  const size_t pending = usbOutput.peek(chunk, limit);
  if (pending == 0) return;
  const size_t sent = Serial.write(reinterpret_cast<const uint8_t *>(chunk), pending);
  usbOutput.consume(sent);
}

// Hand off only as many BLE bytes as the library can accept without waiting.
void drainBleOutput() {
  if (!bleOn) return;
  if (ble.getPumpMode() == BLESerial::PumpMode::Polling) ble.update();
  if (bleSessionChanges.load() != handledBleSessionChanges || !ble.writeReady()) return;
  char chunk[kWriteBytesPerPass];
  const size_t pending = bleOutput.peek(chunk, min(ble.writeAvailable(), sizeof(chunk)));
  if (pending != 0) {
    const size_t sent = ble.writeNonBlocking(reinterpret_cast<const uint8_t *>(chunk), pending);
    bleOutput.consume(sent);
  }
}

bool buttonRawPressed = false;
bool buttonPressed = false;
bool ignoreButtonRelease = false;
uint32_t buttonChangedMs = 0;
uint32_t buttonPressedMs = 0;
bool showBatteryPage = false;
bool panelTextDirty = true;
uint32_t panelRefreshMs = 0;

void refreshPanelText(uint32_t now) {
  SpirometerPanelText text{};
  auto &lines = text.lines;
  const auto &battery = panel.battery();
  if (sleepPending) {
    snprintf(lines[0], sizeof(lines[0]), "Going to sleep");
    snprintf(lines[1], sizeof(lines[1]), "Press D12 to wake");
  } else if (buttonPressed && buttonRawPressed && !ignoreButtonRelease &&
             now - buttonPressedMs >= kSleepHoldMs) {
    snprintf(lines[0], sizeof(lines[0]), "Release button");
    snprintf(lines[1], sizeof(lines[1]), "to go to sleep");
  } else if (showBatteryPage) {
    snprintf(lines[0], sizeof(lines[0]), "Battery");
    if (battery.valid) {
      snprintf(lines[1], sizeof(lines[1]), "%.0f%%   %.2f V", battery.percent, battery.voltage);
      snprintf(lines[2], sizeof(lines[2]), "%+.1f %%/h", battery.changePerHour);
      snprintf(lines[3], sizeof(lines[3]), "%s", battery.percent < 10.0f ? "LOW BATTERY" :
               battery.changePerHour > 0 ? "Charging" : battery.changePerHour < 0 ? "Discharging" : "Steady");
    } else {
      snprintf(lines[1], sizeof(lines[1]), "%s", panel.hasGauge() ? "No valid reading" : "Gauge unavailable");
    }
  } else if (hasFlow(settings.mode) && volumeCapture.state() != SpirometerVolume::State::Idle) {
    snprintf(lines[0], sizeof(lines[0]), "Volume %s", volumeStateName());
    if (volumeCapture.hasVolume()) {
      snprintf(lines[1], sizeof(lines[1]), "In %.3g std L", volumeCapture.inhaledStandardLiters());
      snprintf(lines[2], sizeof(lines[2]), "Out %.3g std L", volumeCapture.exhaledStandardLiters());
      snprintf(lines[3], sizeof(lines[3]), "Tidal %.3g L", volumeCapture.tidalStandardLiters() * settings.volumeFactor);
    } else {
      snprintf(lines[1], sizeof(lines[1]), "Waiting for breath");
    }
  } else {
    snprintf(lines[0], sizeof(lines[0]), "m%u %s", static_cast<unsigned>(settings.mode), measurementModeName(settings.mode));
    const auto *flow = flowSensor.freshSample(micros());
    if (flow) {
      snprintf(lines[1], sizeof(lines[1]), "Flow %+.1f slm", flow->slm);
    } else {
      snprintf(lines[1], sizeof(lines[1]), "Flow %s",
               !hasFlow(settings.mode) || !flowPowerEnabled ? "OFF" :
               measurementRequested ? (flowSensor.running() ? "WAIT" : "ERR") : "PAUSED");
    }
    const auto *pressure = pressureSensor.freshSample(micros());
    if (pressure) {
      snprintf(lines[2], sizeof(lines[2]), "Pressure %+.1f mbar", pressure->reading.pressure);
    } else {
      snprintf(lines[2], sizeof(lines[2]), "Pressure %s",
               !hasPressure(settings.mode) ? "OFF" : measurementRequested ? (pressureSensor.running() ? "WAIT" : "ERR") : "PAUSED");
    }
    const char *link = bleSubscribed ? "LINK" : bleOn ? "READY" : "OFF";
    if (battery.valid) {
      snprintf(lines[3], sizeof(lines[3]), "BAT %.0f%%  BLE %s", battery.percent, link);
    } else {
      snprintf(lines[3], sizeof(lines[3]), "BAT --  BLE %s", link);
    }
  }
  panel.show(text);
}

void servicePanel() {
  if (!busReady) return;
  const uint32_t now = millis();
  if (panelTextDirty || now - panelRefreshMs >= kPanelRefreshMs) {
    panelTextDirty = false;
    panelRefreshMs = now;
    refreshPanelText(now);
  }
  panel.service(now, settings.fastI2c);
}

void restoreAwakePins() {
  // Set the digital latch before switching the held RTC pin back to GPIO.
  gpio_set_level(kBoostEnable, flowPowerEnabled);
  rtc_gpio_hold_dis(kBoostEnable);
  rtc_gpio_deinit(kBoostEnable);
  pinMode(kBoostEnable, OUTPUT);
  digitalWrite(kBoostEnable, flowPowerEnabled ? HIGH : LOW);
  rtc_gpio_deinit(kWakeButton);
  pinMode(kWakeButton, INPUT_PULLUP);
}

void requestSleep() {
  volumeCapture.interrupt();
  sleepPending = true;
  panelTextDirty = true;
  sleepRequestedMs = millis();
  reportingBeforeSleep = dataReporting;
  dataReporting = false;
  if (bleOn || bleChangePending) scheduleBleChange(CommandSource::Usb);
  constexpr char message[] = "# Entering deep sleep. Press D12 to wake.\n";
  if (outputRoom(usbOutput) >= sizeof(message) - 1) usbOutput.push(message, sizeof(message) - 1);
}

// Ignore the first release if the button was held through startup or wake.
void serviceSleepButton() {
  const uint32_t now = millis();
  const bool pressed = digitalRead(kWakeButton) == LOW;
  if (pressed != buttonRawPressed) {
    buttonRawPressed = pressed;
    buttonChangedMs = now;
  }
  if (buttonRawPressed == buttonPressed || now - buttonChangedMs < kButtonDebounceMs) return;
  buttonPressed = buttonRawPressed;
  if (buttonPressed) {
    buttonPressedMs = buttonChangedMs;
  } else if (ignoreButtonRelease) {
    ignoreButtonRelease = false;
    panelTextDirty = true;
  } else if (!sleepPending && !rebootPending) {
    panelTextDirty = true;
    if (buttonChangedMs - buttonPressedMs >= kSleepHoldMs) requestSleep();
    else showBatteryPage = !showBatteryPage;
  }
}

bool armWakeButton() {
  return rtc_gpio_init(kWakeButton) == ESP_OK &&
         rtc_gpio_set_direction(kWakeButton, RTC_GPIO_MODE_INPUT_ONLY) == ESP_OK &&
         rtc_gpio_pullup_en(kWakeButton) == ESP_OK &&
         rtc_gpio_pulldown_dis(kWakeButton) == ESP_OK &&
         esp_sleep_enable_ext0_wakeup(kWakeButton, 0) == ESP_OK;
}

bool holdBoostOff() {
  return rtc_gpio_init(kBoostEnable) == ESP_OK &&
         rtc_gpio_set_level(kBoostEnable, 0) == ESP_OK &&
         rtc_gpio_set_direction(kBoostEnable, RTC_GPIO_MODE_OUTPUT_ONLY) == ESP_OK &&
         rtc_gpio_hold_en(kBoostEnable) == ESP_OK;
}

void serviceSleepShutdown() {
  if (!sleepPending || bleOn || bleChangePending || buttonPressed || buttonRawPressed ||
      millis() - sleepRequestedMs < kSleepNoticeMs) return;

  const bool armed = armWakeButton();
  if (armed && rtc_gpio_get_level(kWakeButton) != 0) {
    panel.setDisplayPower(false);
    flowSensor.powerLost();
    if (holdBoostOff() && rtc_gpio_get_level(kWakeButton) != 0) esp_deep_sleep_try_to_start();
  }

  // Return here if sleep is rejected or the button is pressed while arming.
  const bool buttonHeld = armed && rtc_gpio_get_level(kWakeButton) == 0;
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_EXT0);
  restoreAwakePins();
  panel.setDisplayPower(true);
  if (buttonHeld) return;

  sleepPending = false;
  panelTextDirty = true;
  dataReporting = reportingBeforeSleep;
  if (busReady && flowPowerEnabled && hasFlow(settings.mode) && !flowSensor.identity().attempted) {
    if (measurementRequested) startFlowAcquisition();
    else flowSensor.readIdentity(Wire);
  }
  if (settings.links.bleEnabled) scheduleBleChange(CommandSource::Usb);
  LOGE("Sleep cancelled. Could not enter deep sleep.");
}

// Give the operator time to open USB Serial before panel initialization.
// Drain the prompt while waiting so it can reach a terminal that opens late.
void serialTrigger(uint32_t seconds) {
  if (seconds == 0) return;
  char message[80];
  snprintf(message, sizeof(message), "# Press Enter to continue or wait %lu seconds.\n",
           static_cast<unsigned long>(seconds));
  const size_t length = strlen(message);
  usbOutput.push(message, length);
  const uint32_t startedMs = millis();
  while (millis() - startedMs < seconds * 1000UL) {
    drainUsbOutput();
    const int pending = Serial.available();
    if (pending > 0) {
      // Input used to continue startup is not a firmware command.
      for (int i = 0; i < pending; ++i) Serial.read();
      break;
    }
    delay(10);
  }
  // Before the banner, discard an unseen prompt. Preserve the suffix of a
  // partially transmitted prompt so the next boot message starts on its own line.
  if (usbOutput.available() == length) usbOutput.clear();
}


void setup() {
  restoreAwakePins();
  buttonRawPressed = buttonPressed = digitalRead(kWakeButton) == LOW;
  ignoreButtonRelease = buttonPressed;
  buttonChangedMs = millis();

  Settings saved;
  bootReport.settingsSource = readSettings(saved);
  if (bootReport.settingsSource == SettingsRead::Loaded) settings = saved;
  Serial.begin(settings.hostSerialBaud);
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);
#endif
  logSetOutput(firmwareDiagnostics);
  logSetLevel(settings.links.logLevel);
  serialTrigger(kSerialTriggerSeconds);
  constexpr char banner[] = "# MediBrick Spirometer firmware. Send ? for help.\n";
  usbOutput.push(banner, sizeof(banner) - 1);

  bootReport.wokeFromButton = esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_EXT0;
  delay(100); // Allow the boost rail and board to settle before accessing I2C.
  if (!configureBus(i2cClockHz(settings)) && settings.fastI2c && configureBus(kStandardI2cHz)) {
    settings.fastI2c = 0;
    LOGW("Could not start 400 kHz I2C. Using 100 kHz.");
  }
  if (bootReport.settingsSource == SettingsRead::Invalid) LOGW("Invalid saved settings. Using defaults.");
  if (!busReady) LOGE("I2C setup failed. USB and BLE remain available.");
  else {
    if (!panel.hasGauge()) LOGW("MAX17048 battery gauge unavailable.");
    if (!panel.hasDisplay()) LOGW("SSD1306 display unavailable.");
  }

  measurementRequested = settings.autostart;
  if (busReady) {
    if (measurementRequested) applyAcquisition(false);
    else if (hasFlow(settings.mode)) flowSensor.readIdentity(Wire);
  }
  lastStatusMs = millis();
  if (settings.links.bleEnabled) startBle();
  bootReport.clockHz = busReady ? Wire.getClock() : 0;
  bootReport.displayReady = panel.hasDisplay();
  bootReport.gaugeReady = panel.hasGauge();
  bootReport.bleRequested = settings.links.bleEnabled;
  bootReport.bleReady = bleOn;
  bootReport.measurementRequested = measurementRequested;
  bootReport.mode = settings.mode;
  bootReport.flowStarted = flowSensor.running();
  bootReport.pressureStarted = pressureSensor.running();

  commandReply.clear();
  printBootReport(commandReply);
  printFlowIdentity(commandReply);
  printPressureSettings(settings, commandReply);
  commandReply.enqueue(usbOutput);
  servicePanel();
}

void loop() {
  serviceSleepButton();
  if (!rebootPending && !sleepPending) {
    if (const auto *sample = flowSensor.service()) volumeCapture.update(sample->timeUs, sample->slm);
    volumeCapture.checkGap(micros());
    pressureSensor.service();
  }
  refreshBleSession();
  servicePanel();

  if (!rebootPending && !sleepPending) {
    serviceCommands(Serial, usbReader, usbOutput, CommandSource::Usb);
    if (!rebootPending && bleSubscribed && !bleChangePending &&
        bleSessionChanges.load() == handledBleSessionChanges) {
      serviceCommands(ble, bleReader, bleOutput, CommandSource::Ble);
    }
  }

  serviceStatusOutput();
  firmwareDiagnostics.drain();
  bleDiagnostics.drain();
  drainUsbOutput();
  drainBleOutput();
  checkBleProgress();
  serviceBleChange();
  serviceSleepShutdown();
  if (rebootPending && !bleOn && !bleChangePending &&
      millis() - rebootRequestedMs >= 250 && (!Serial || usbOutput.available() == 0 ||
                                             millis() - rebootRequestedMs >= 1000)) {
    ESP.restart();
  }
  if (flowSensor.running() && !rebootPending && !sleepPending) yield();
  else delay(1);
}
